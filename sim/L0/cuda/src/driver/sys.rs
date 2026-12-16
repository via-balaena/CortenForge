//! The driver's C interface, transcribed from `cuda.h`: the handle types, the
//! constants this crate passes, and a table of the functions it calls,
//! resolved from the driver library when it loads.
//!
//! Each function is named by the versioned symbol `cuda.h` maps it to (so
//! `cuMemAlloc` is `cuMemAlloc_v2`), and never by its per-thread
//! default-stream variant: this crate passes every stream explicitly.
//!
//! One exception: `cuEventElapsedTime`. CUDA 13's headers map it to
//! `cuEventElapsedTime_v2`, which first appeared in 12.8. The table takes the
//! original symbol, which drivers keep for programs built against older
//! headers, so that 12.4 stays the oldest driver this crate loads. It times
//! correctly on driver 621.47 (CUDA 13.5). Whatever `_v2` changes is
//! undocumented in the headers.
//!
//! The newest symbol in the table, `cuFuncGetParamInfo`, came with CUDA 12.4,
//! which is therefore the oldest driver this crate loads.

use std::ffi::{CStr, c_char, c_int, c_uint, c_void};

use libloading::Library;

use crate::Error;

/// A driver call's status: [`CUDA_SUCCESS`] or an error code.
pub type CUresult = c_int;
/// A device, by the driver's handle.
pub type CUdevice = c_int;
/// An address in the device's memory (the 64-bit `CUdeviceptr_v2`).
pub type CUdeviceptr = u64;
/// A context.
pub type CUcontext = *mut c_void;
/// A loaded module.
pub type CUmodule = *mut c_void;
/// A kernel in a loaded module.
pub type CUfunction = *mut c_void;
/// A stream.
pub type CUstream = *mut c_void;
/// An event.
pub type CUevent = *mut c_void;
/// A graph, as captured.
pub type CUgraph = *mut c_void;
/// A graph, instantiated to launch.
pub type CUgraphExec = *mut c_void;

/// The call succeeded.
pub const CUDA_SUCCESS: CUresult = 0;
/// An argument is out of range; `cuFuncGetParamInfo` returns it past the
/// last parameter.
pub const CUDA_ERROR_INVALID_VALUE: CUresult = 1;
/// The driver found no device.
pub const CUDA_ERROR_NO_DEVICE: CUresult = 100;

/// `CU_DEVICE_ATTRIBUTE_MULTIPROCESSOR_COUNT`.
pub const DEVICE_MULTIPROCESSORS: c_int = 16;
/// `CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR`.
pub const DEVICE_CAPABILITY_MAJOR: c_int = 75;
/// `CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MINOR`.
pub const DEVICE_CAPABILITY_MINOR: c_int = 76;

/// `CU_FUNC_ATTRIBUTE_MAX_THREADS_PER_BLOCK`.
pub const FUNCTION_MAX_THREADS: c_int = 0;
/// `CU_FUNC_ATTRIBUTE_LOCAL_SIZE_BYTES`: a thread's local memory, where the
/// registers it was refused spill to.
pub const FUNCTION_LOCAL_BYTES: c_int = 3;
/// `CU_FUNC_ATTRIBUTE_NUM_REGS`.
pub const FUNCTION_REGISTERS: c_int = 4;

/// `CU_JIT_ERROR_LOG_BUFFER`.
pub const JIT_ERROR_LOG: c_int = 5;
/// `CU_JIT_ERROR_LOG_BUFFER_SIZE_BYTES`.
pub const JIT_ERROR_LOG_BYTES: c_int = 6;

/// `CU_STREAM_NON_BLOCKING`: the stream does not wait on the legacy default
/// stream.
pub const STREAM_NON_BLOCKING: c_uint = 1;
/// `CU_EVENT_DEFAULT`: an event that records a time.
pub const EVENT_DEFAULT: c_uint = 0;
/// `CU_STREAM_CAPTURE_MODE_THREAD_LOCAL`: while a stream captures, a call
/// from its own thread that cannot be captured fails rather than running.
pub const CAPTURE_THREAD_LOCAL: c_int = 1;

/// The function table: one field a driver function, each with the signature
/// `cuda.h` declares for its symbol, all returning a [`CUresult`].
macro_rules! table {
    ($(
        $(#[$doc:meta])*
        $field:ident = $symbol:literal ($($arg:ident: $ty:ty),* $(,)?);
    )*) => {
        /// The driver functions this crate calls, resolved from the library.
        pub struct Api {
            $(
                $(#[$doc])*
                pub $field: unsafe extern "system" fn($($arg: $ty),*) -> CUresult,
            )*
            /// The library the functions live in. The table lives in a
            /// `static` and is never dropped, so the library stays loaded.
            _library: Library,
        }

        impl Api {
            /// Each function of the table from `library`, or the name of the
            /// first it lacks.
            fn resolve(library: Library) -> Result<Self, String> {
                $(
                    // SAFETY: the pointer type is the symbol's signature in
                    // cuda.h, as the table transcribes it.
                    let $field = unsafe {
                        library.get::<unsafe extern "system" fn($($arg: $ty),*) -> CUresult>(
                            concat!($symbol, "\0").as_bytes(),
                        )
                    }
                    .map(|symbol| *symbol)
                    .map_err(|e| format!("the driver has no `{}` ({e})", $symbol))?;
                )*
                Ok(Self { $($field,)* _library: library })
            }
        }
    };
}

table! {
    /// `cuInit`.
    init = "cuInit"(flags: c_uint);
    /// `cuDriverGetVersion`.
    driver_get_version = "cuDriverGetVersion"(version: *mut c_int);
    /// `cuGetErrorName`.
    get_error_name = "cuGetErrorName"(error: CUresult, text: *mut *const c_char);
    /// `cuGetErrorString`.
    get_error_string = "cuGetErrorString"(error: CUresult, text: *mut *const c_char);
    /// `cuDeviceGetCount`.
    device_get_count = "cuDeviceGetCount"(count: *mut c_int);
    /// `cuDeviceGet`.
    device_get = "cuDeviceGet"(device: *mut CUdevice, ordinal: c_int);
    /// `cuDeviceGetName`.
    device_get_name = "cuDeviceGetName"(name: *mut c_char, len: c_int, device: CUdevice);
    /// `cuDeviceGetAttribute`.
    device_get_attribute = "cuDeviceGetAttribute"(value: *mut c_int, attribute: c_int, device: CUdevice);
    /// `cuDeviceTotalMem`.
    device_total_mem = "cuDeviceTotalMem_v2"(bytes: *mut usize, device: CUdevice);
    /// `cuDevicePrimaryCtxRetain`.
    primary_ctx_retain = "cuDevicePrimaryCtxRetain"(context: *mut CUcontext, device: CUdevice);
    /// `cuDevicePrimaryCtxRelease`.
    primary_ctx_release = "cuDevicePrimaryCtxRelease_v2"(device: CUdevice);
    /// `cuCtxSetCurrent`. (Never `cuCtxSynchronize`: from any thread, it
    /// invalidates a capture open on another.)
    ctx_set_current = "cuCtxSetCurrent"(context: CUcontext);
    /// `cuModuleLoadDataEx`.
    module_load_data_ex = "cuModuleLoadDataEx"(
        module: *mut CUmodule,
        image: *const c_void,
        count: c_uint,
        options: *mut c_int,
        values: *mut *mut c_void,
    );
    /// `cuModuleUnload`.
    module_unload = "cuModuleUnload"(module: CUmodule);
    /// `cuModuleGetFunction`.
    module_get_function = "cuModuleGetFunction"(function: *mut CUfunction, module: CUmodule, name: *const c_char);
    /// `cuFuncGetAttribute`.
    func_get_attribute = "cuFuncGetAttribute"(value: *mut c_int, attribute: c_int, function: CUfunction);
    /// `cuFuncGetParamInfo` (CUDA 12.4).
    func_get_param_info = "cuFuncGetParamInfo"(
        function: CUfunction,
        index: usize,
        offset: *mut usize,
        size: *mut usize,
    );
    /// `cuMemAlloc`.
    mem_alloc = "cuMemAlloc_v2"(pointer: *mut CUdeviceptr, bytes: usize);
    /// `cuMemFree`.
    mem_free = "cuMemFree_v2"(pointer: CUdeviceptr);
    /// `cuMemGetInfo`.
    mem_get_info = "cuMemGetInfo_v2"(free: *mut usize, total: *mut usize);
    /// `cuMemcpyHtoDAsync`.
    memcpy_htod_async = "cuMemcpyHtoDAsync_v2"(
        destination: CUdeviceptr,
        source: *const c_void,
        bytes: usize,
        stream: CUstream,
    );
    /// `cuMemcpyDtoH`: synchronous, so the copy is complete when it returns,
    /// whatever kind of host memory it writes.
    memcpy_dtoh = "cuMemcpyDtoH_v2"(destination: *mut c_void, source: CUdeviceptr, bytes: usize);
    /// `cuMemcpyDtoDAsync`.
    memcpy_dtod_async = "cuMemcpyDtoDAsync_v2"(
        destination: CUdeviceptr,
        source: CUdeviceptr,
        bytes: usize,
        stream: CUstream,
    );
    /// `cuMemsetD8Async`.
    memset_d8_async = "cuMemsetD8Async"(destination: CUdeviceptr, value: u8, count: usize, stream: CUstream);
    /// `cuStreamCreate`.
    stream_create = "cuStreamCreate"(stream: *mut CUstream, flags: c_uint);
    /// `cuStreamDestroy`.
    stream_destroy = "cuStreamDestroy_v2"(stream: CUstream);
    /// `cuStreamSynchronize`.
    stream_synchronize = "cuStreamSynchronize"(stream: CUstream);
    /// `cuLaunchKernel`.
    launch_kernel = "cuLaunchKernel"(
        function: CUfunction,
        grid_x: c_uint,
        grid_y: c_uint,
        grid_z: c_uint,
        block_x: c_uint,
        block_y: c_uint,
        block_z: c_uint,
        shared_bytes: c_uint,
        stream: CUstream,
        params: *mut *mut c_void,
        extra: *mut *mut c_void,
    );
    /// `cuEventCreate`.
    event_create = "cuEventCreate"(event: *mut CUevent, flags: c_uint);
    /// `cuEventDestroy`.
    event_destroy = "cuEventDestroy_v2"(event: CUevent);
    /// `cuEventRecord`.
    event_record = "cuEventRecord"(event: CUevent, stream: CUstream);
    /// `cuEventSynchronize`.
    event_synchronize = "cuEventSynchronize"(event: CUevent);
    /// `cuEventElapsedTime`.
    event_elapsed_time = "cuEventElapsedTime"(milliseconds: *mut f32, start: CUevent, end: CUevent);
    /// `cuStreamBeginCapture`.
    stream_begin_capture = "cuStreamBeginCapture_v2"(stream: CUstream, mode: c_int);
    /// `cuStreamEndCapture`.
    stream_end_capture = "cuStreamEndCapture"(stream: CUstream, graph: *mut CUgraph);
    /// `cuGraphInstantiateWithFlags`.
    graph_instantiate = "cuGraphInstantiateWithFlags"(exec: *mut CUgraphExec, graph: CUgraph, flags: u64);
    /// `cuGraphDestroy`.
    graph_destroy = "cuGraphDestroy"(graph: CUgraph);
    /// `cuGraphExecDestroy`.
    graph_exec_destroy = "cuGraphExecDestroy"(exec: CUgraphExec);
    /// `cuGraphUpload`.
    graph_upload = "cuGraphUpload"(exec: CUgraphExec, stream: CUstream);
    /// `cuGraphLaunch`.
    graph_launch = "cuGraphLaunch"(exec: CUgraphExec, stream: CUstream);
}

/// The driver library's names, in the order they are tried.
#[cfg(windows)]
const LIBRARIES: [&str; 1] = ["nvcuda.dll"];
/// The driver library's names, in the order they are tried: the versioned
/// name the driver installs, then the development link some systems add.
#[cfg(not(windows))]
const LIBRARIES: [&str; 2] = ["libcuda.so.1", "libcuda.so"];

impl Api {
    /// The driver, loaded, resolved and initialised.
    ///
    /// [`Error::NoDriver`] when the library is missing or lacks a function,
    /// and [`Error::NoDevice`] when it loads but finds no device.
    pub fn load() -> Result<Self, Error> {
        let library = open_first(&LIBRARIES).map_err(Error::NoDriver)?;
        let api = Self::resolve(library).map_err(Error::NoDriver)?;
        // SAFETY: `cuInit` takes only its flags, which must be 0.
        match unsafe { (api.init)(0) } {
            CUDA_SUCCESS => Ok(api),
            CUDA_ERROR_NO_DEVICE => Err(Error::NoDevice {
                ordinal: 0,
                count: 0,
            }),
            code => {
                let (name, description) = describe(&api, code);
                Err(Error::NoDriver(format!(
                    "cuInit failed: {name}: {description}"
                )))
            }
        }
    }
}

/// The first of `names` that loads, or why none did.
pub fn open_first(names: &[&str]) -> Result<Library, String> {
    let mut failures = Vec::new();
    for name in names {
        match open(name) {
            Ok(library) => return Ok(library),
            Err(e) => failures.push(format!("{name}: {e}")),
        }
    }
    Err(failures.join("; "))
}

/// Load the library `name` from the system directory alone, so that a file
/// of that name beside the program or in the working directory is never
/// loaded in its place.
#[cfg(windows)]
fn open(name: &str) -> Result<Library, String> {
    use libloading::os::windows;
    // SAFETY: loading runs the library's initialiser; the only library loaded
    // here is NVIDIA's driver, from System32, and it is never unloaded.
    unsafe { windows::Library::load_with_flags(name, windows::LOAD_LIBRARY_SEARCH_SYSTEM32) }
        .map(Into::into)
        .map_err(|e| e.to_string())
}

/// NVIDIA ships no CUDA driver for current macOS, and macOS `dlopen(3)`
/// searches the current working directory for bare leaf names; refuse without
/// invoking `dlopen` so a planted `libcuda.so*` in cwd is never loaded.
#[cfg(target_os = "macos")]
fn open(_name: &str) -> Result<Library, String> {
    Err("CUDA driver is not supported on macOS".to_owned())
}

/// Load the library `name` through the dynamic loader's search path, where
/// the driver installs it.
#[cfg(not(any(windows, target_os = "macos")))]
fn open(name: &str) -> Result<Library, String> {
    // SAFETY: loading runs the library's initialiser; the only library loaded
    // here is NVIDIA's driver, and it is never unloaded.
    unsafe { Library::new(name) }.map_err(|e| e.to_string())
}

/// The driver's name for `code` and its description of it.
pub fn describe(api: &Api, code: CUresult) -> (String, String) {
    let text = |lookup: unsafe extern "system" fn(CUresult, *mut *const c_char) -> CUresult| {
        let mut text: *const c_char = std::ptr::null();
        // SAFETY: the driver writes one pointer, to a static string it owns.
        let found = unsafe { lookup(code, &raw mut text) };
        if found == CUDA_SUCCESS && !text.is_null() {
            // SAFETY: the pointer is to the driver's static, NUL-terminated
            // string, which lives as long as the library.
            unsafe { CStr::from_ptr(text) }
                .to_string_lossy()
                .into_owned()
        } else {
            format!("a code the driver does not know ({code})")
        }
    };
    (text(api.get_error_name), text(api.get_error_string))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_library_is_reported_by_each_name_tried() {
        let Err(why) = open_first(&["cf-no-such-driver-a", "cf-no-such-driver-b"]) else {
            unreachable!("no library has these names")
        };
        assert!(why.contains("cf-no-such-driver-a: "), "{why}");
        assert!(why.contains("; cf-no-such-driver-b: "), "{why}");
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn macos_refuses_without_dlopen() {
        let Err(Error::NoDriver(why)) = Api::load() else {
            unreachable!("macOS has no CUDA driver and must refuse before dlopen")
        };
        assert!(why.contains("macOS"), "{why}");
    }
}
