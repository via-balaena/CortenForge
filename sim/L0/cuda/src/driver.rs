//! NVIDIA's driver API, bound by hand: the driver, its devices, a context on
//! one, modules the driver's JIT compiles from PTX, device memory, streams,
//! events and graphs.
//!
//! # Loading
//!
//! The driver library is opened, and `cuInit` called, the first time anything
//! here needs it, once a process. On a machine without the driver, or with
//! one older than CUDA 12.4, every call returns [`Error::NoDriver`]; with the
//! driver but no device, [`Error::NoDevice`].
//!
//! # Contexts and threads
//!
//! A [`Context`] is a device's primary context, retained. Every handle made
//! from it (a [`Module`], [`Function`], [`DeviceBuffer`], [`Stream`],
//! [`Event`] or [`Graph`]) holds the context, so it is released only after
//! them all. The driver keeps one current context a thread; each call here
//! makes its own current first, so any handle may be used from any thread.
//!
//! # What is unsafe
//!
//! One thing: launching a kernel ([`Stream::launch`], [`Capture::launch`]).
//! Before each launch the arguments are checked against the kernel's
//! parameters, in number and in size, as the driver reports them. Nothing can
//! check what the kernel then does with them. A kernel that writes past a
//! buffer writes into whatever lies there, and where the device shares the
//! host's address space (Linux's HMM), that can be the host's memory. So the
//! caller vouches for the kernel's accesses. Everything else is safe:
//! - copies are checked for length. A copy into host memory is complete
//!   before it returns. A copy from host memory reads a copy the call owns,
//!   never the caller's slice, which therefore cannot be read once the call
//!   has returned, even on an error;
//! - nothing queued uses freed memory or code: the driver's free and unload
//!   wait for the work queued on every stream, and it frees a running graph
//!   when the graph completes;
//! - a [`Graph`] holds every buffer and module its launches use, so replaying
//!   it never reaches freed memory.
//!
//! # Captures and threads
//!
//! A graph is captured with `CU_STREAM_CAPTURE_MODE_THREAD_LOCAL`.
//!
//! **On the capture's own thread**, while it is open, the driver forbids
//! some calls: allocating, freeing, synchronizing, copying to or from the
//! host, and loading a module. A forbidden call breaks the capture, which
//! then fails at [`Capture::finish`]. A refused free also loses its memory
//! for good. A module load is worse: it succeeds and breaks the capture
//! anyway. (Measured: plan, M4 status.) So on such a thread this module
//! refuses those calls itself, with [`Error::CaptureOpen`], before the
//! driver sees them. Freeing and destroying are put off until the capture
//! ends instead.
//!
//! **Other threads** may make any call but one, a context-wide synchronize
//! (`cuCtxSynchronize`), which invalidates every open capture, so nothing
//! here makes it.

mod sys;

use std::cell::Cell;
use std::ffi::{CString, c_char, c_int, c_void};
use std::fmt;
use std::marker::PhantomData;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock, PoisonError};

use bytemuck::Pod;

use crate::Error;
use sys::{
    Api, CUcontext, CUdevice, CUdeviceptr, CUevent, CUfunction, CUgraph, CUgraphExec, CUmodule,
    CUresult, CUstream,
};

/// The driver, once loaded: the outcome is kept, so a machine without one
/// pays for looking once.
static DRIVER: OnceLock<Result<Api, Error>> = OnceLock::new();

/// The driver's functions, loading it on first use.
fn api() -> Result<&'static Api, Error> {
    DRIVER.get_or_init(Api::load).as_ref().map_err(Clone::clone)
}

/// `Ok` for success; otherwise the error, as the driver names and describes
/// it.
fn check(api: &Api, call: &'static str, code: CUresult) -> Result<(), Error> {
    if code == sys::CUDA_SUCCESS {
        Ok(())
    } else {
        let (name, description) = sys::describe(api, code);
        Err(Error::Driver {
            call,
            code,
            name,
            description,
        })
    }
}

/// A count or size the driver reports as a C `int`, which its contract
/// makes non-negative.
fn unsigned(call: &'static str, value: c_int) -> Result<u32, Error> {
    u32::try_from(value).map_err(|_| Error::Unexpected {
        call,
        value: i64::from(value),
    })
}

/// A log the JIT wrote into `buffer`: its text up to the first NUL.
fn log_text(buffer: &[u8]) -> String {
    let end = buffer.iter().position(|&b| b == 0).unwrap_or(buffer.len());
    String::from_utf8_lossy(&buffer[..end])
        .trim_end()
        .to_string()
}

/// A failed module load, as an error: the JIT's refusal when it wrote a log,
/// and otherwise the driver's error. A load also fails, with no log, on a
/// context a kernel's fault has already broken, which is no fault of the PTX.
fn load_error(code: CUresult, name: String, description: String, log: String) -> Error {
    if log.is_empty() {
        Error::Driver {
            call: "cuModuleLoadDataEx",
            code,
            name,
            description,
        }
    } else {
        Error::Jit { code, name, log }
    }
}

thread_local! {
    /// How many of this module's captures are open on this thread.
    static CAPTURES_OPEN: Cell<u32> = const { Cell::new(0) };
}

/// Whether this thread has a capture open.
fn capture_open() -> bool {
    CAPTURES_OPEN.with(Cell::get) > 0
}

/// Refuse `operation` on a thread with a capture open: the driver forbids it
/// there, and attempting it would break the capture.
fn refuse_while_capturing(operation: &'static str) -> Result<(), Error> {
    if capture_open() {
        Err(Error::CaptureOpen { operation })
    } else {
        Ok(())
    }
}

/// A handle to free or destroy, kept until no capture is open on the thread
/// that drops it. There the driver refuses the free, loses the memory for
/// good, and breaks the capture (demonstrated in review).
enum Deferred {
    Memory(CUdeviceptr),
    Module(CUmodule),
    Graph(CUgraphExec),
    Stream(CUstream),
    Event(CUevent),
}

// SAFETY: a driver handle may be freed or destroyed from any thread: the
// driver API is thread-safe, and the context is made current first.
unsafe impl Send for Deferred {}

impl Deferred {
    /// Free or destroy it, with its context current.
    ///
    /// Each of these waits for, or outlasts, the queued work still using the
    /// handle: a free and an unload wait for it, and a running graph, a
    /// stream or an event is released once its work is done.
    ///
    /// # Safety
    ///
    /// The handle is its context's, alive, and held by nothing else.
    // SAFETY: an unsafe fn; its callers keep the contract under `# Safety`.
    unsafe fn destroy(self, api: &Api) {
        // SAFETY: the caller's contract.
        unsafe {
            match self {
                Self::Memory(pointer) => (api.mem_free)(pointer),
                Self::Module(module) => (api.module_unload)(module),
                Self::Graph(exec) => (api.graph_exec_destroy)(exec),
                Self::Stream(stream) => (api.stream_destroy)(stream),
                Self::Event(event) => (api.event_destroy)(event),
            };
        }
    }
}

/// The bytes the JIT's error log may hold.
const LOG_BYTES: usize = 1 << 16;

/// More parameters than any kernel has: `cuFuncGetParamInfo` is asked about
/// each index in turn until it reports one past the last.
const MOST_PARAMETERS: usize = 8192;

/// A CUDA version: the newest the installed driver supports.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Version {
    /// The major version, as the 13 of 13.2.
    pub major: u32,
    /// The minor version, as the 2 of 13.2.
    pub minor: u32,
}

impl Version {
    /// A version from the driver's encoding, `1000 * major + 10 * minor`.
    #[must_use]
    pub const fn from_code(code: u32) -> Self {
        Self {
            major: code / 1000,
            minor: code % 1000 / 10,
        }
    }
}

impl fmt::Display for Version {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}.{}", self.major, self.minor)
    }
}

/// The newest CUDA version the installed driver supports.
///
/// # Errors
///
/// [`Error::NoDriver`] or [`Error::NoDevice`] when the driver is not usable;
/// [`Error::Driver`] when the call fails.
pub fn driver_version() -> Result<Version, Error> {
    let api = api()?;
    let mut code: c_int = 0;
    // SAFETY: the driver writes one int.
    let status = unsafe { (api.driver_get_version)(&raw mut code) };
    check(api, "cuDriverGetVersion", status)?;
    Ok(Version::from_code(unsigned("cuDriverGetVersion", code)?))
}

/// A device the driver sees.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device {
    ordinal: u32,
    handle: CUdevice,
}

impl Device {
    /// How many devices the driver sees.
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn count() -> Result<u32, Error> {
        let api = api()?;
        let mut count: c_int = 0;
        // SAFETY: the driver writes one int.
        let status = unsafe { (api.device_get_count)(&raw mut count) };
        check(api, "cuDeviceGetCount", status)?;
        unsigned("cuDeviceGetCount", count)
    }

    /// The device at `ordinal`, counting from 0 in the driver's order.
    ///
    /// # Errors
    ///
    /// [`Error::NoDevice`] when there are not that many; otherwise as
    /// [`driver_version`].
    pub fn get(ordinal: u32) -> Result<Self, Error> {
        let count = Self::count()?;
        let index = c_int::try_from(ordinal)
            .ok()
            .filter(|_| ordinal < count)
            .ok_or(Error::NoDevice { ordinal, count })?;
        let api = api()?;
        let mut handle: CUdevice = 0;
        // SAFETY: the driver writes one device handle; the ordinal is below
        // the count.
        let status = unsafe { (api.device_get)(&raw mut handle, index) };
        check(api, "cuDeviceGet", status)?;
        Ok(Self { ordinal, handle })
    }

    /// Its ordinal, as passed to [`Device::get`].
    #[must_use]
    pub const fn ordinal(self) -> u32 {
        self.ordinal
    }

    /// Its name, as `NVIDIA GeForce RTX 4070 Ti`.
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn name(self) -> Result<String, Error> {
        let api = api()?;
        let mut name = [0u8; 256];
        // Understating the buffer is safe; overstating it would not be.
        let len = c_int::try_from(name.len()).unwrap_or(0);
        // SAFETY: the driver writes at most `len` bytes, NUL included, into
        // a buffer of that many.
        let status =
            unsafe { (api.device_get_name)(name.as_mut_ptr().cast::<c_char>(), len, self.handle) };
        check(api, "cuDeviceGetName", status)?;
        Ok(log_text(&name))
    }

    fn attribute(self, attribute: c_int) -> Result<u32, Error> {
        let api = api()?;
        let mut value: c_int = 0;
        // SAFETY: the driver writes one int.
        let status = unsafe { (api.device_get_attribute)(&raw mut value, attribute, self.handle) };
        check(api, "cuDeviceGetAttribute", status)?;
        unsigned("cuDeviceGetAttribute", value)
    }

    /// Its compute capability, as `(8, 9)` for an Ada GPU: the PTX
    /// `.target` it runs (`sm_89`).
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn compute_capability(self) -> Result<(u32, u32), Error> {
        Ok((
            self.attribute(sys::DEVICE_CAPABILITY_MAJOR)?,
            self.attribute(sys::DEVICE_CAPABILITY_MINOR)?,
        ))
    }

    /// Its streaming multiprocessors.
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn multiprocessors(self) -> Result<u32, Error> {
        self.attribute(sys::DEVICE_MULTIPROCESSORS)
    }

    /// Its memory, in bytes.
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn total_memory(self) -> Result<usize, Error> {
        let api = api()?;
        let mut bytes = 0usize;
        // SAFETY: the driver writes one size.
        let status = unsafe { (api.device_total_mem)(&raw mut bytes, self.handle) };
        check(api, "cuDeviceTotalMem_v2", status)?;
        Ok(bytes)
    }
}

/// A device's primary context: where its modules, memory, streams and
/// graphs live.
///
/// Cloning shares the context. It is released when the last clone, and the
/// last handle made from it, is dropped.
#[derive(Clone)]
pub struct Context {
    inner: Arc<ContextInner>,
}

struct ContextInner {
    api: &'static Api,
    device: Device,
    handle: CUcontext,
    /// Handles dropped on a thread with a capture open, to free or destroy
    /// once that thread has none.
    deferred: Mutex<Vec<Deferred>>,
}

// SAFETY: a context may be used from any thread: the driver API is
// thread-safe, and every call here makes the context current first.
unsafe impl Send for ContextInner {}
// SAFETY: as for `Send`; the deferred handles change only under their lock.
unsafe impl Sync for ContextInner {}

impl ContextInner {
    /// Make this the calling thread's current context, as the calls after it
    /// need; the driver's functions.
    fn bind(&self) -> Result<&'static Api, Error> {
        let api = self.api;
        // SAFETY: the context is retained while `self` is alive.
        let status = unsafe { (api.ctx_set_current)(self.handle) };
        check(api, "cuCtxSetCurrent", status)?;
        Ok(api)
    }

    fn deferred(&self) -> MutexGuard<'_, Vec<Deferred>> {
        // A panic elsewhere while the lock was held leaves a list of handles,
        // which is still the list to destroy.
        self.deferred.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Free or destroy `item` now, with whatever an earlier drop put off;
    /// or, on a thread with a capture open, once the capture ends.
    fn destroy(&self, item: Deferred) {
        self.deferred().push(item);
        self.drain();
    }

    /// Free and destroy what was put off, unless this thread has a capture
    /// open. If the context cannot be made current, its handles go with it.
    fn drain(&self) {
        if capture_open() {
            return;
        }
        let items = std::mem::take(&mut *self.deferred());
        if items.is_empty() {
            return;
        }
        if let Ok(api) = self.bind() {
            for item in items {
                // SAFETY: each handle is this context's, and its owner was
                // dropped, so nothing else holds it.
                unsafe { item.destroy(api) };
            }
        }
    }
}

impl Drop for ContextInner {
    fn drop(&mut self) {
        // On a thread with a capture open, what is still put off stays so,
        // and is reclaimed with the context when nothing retains it.
        self.drain();
        let api = self.api;
        // SAFETY: no handle made from the context remains, since each held a
        // clone; the thread is left with no current context.
        unsafe {
            (api.primary_ctx_release)(self.device.handle);
            (api.ctx_set_current)(std::ptr::null_mut());
        }
    }
}

impl fmt::Debug for Context {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Context")
            .field("device", &self.inner.device.ordinal)
            .finish_non_exhaustive()
    }
}

impl Context {
    /// `device`'s primary context, retained.
    ///
    /// # Errors
    ///
    /// As [`driver_version`].
    pub fn new(device: Device) -> Result<Self, Error> {
        let api = api()?;
        let mut handle: CUcontext = std::ptr::null_mut();
        // SAFETY: the driver writes one context handle; the device came from
        // `cuDeviceGet`.
        let status = unsafe { (api.primary_ctx_retain)(&raw mut handle, device.handle) };
        check(api, "cuDevicePrimaryCtxRetain", status)?;
        Ok(Self {
            inner: Arc::new(ContextInner {
                api,
                device,
                handle,
                deferred: Mutex::new(Vec::new()),
            }),
        })
    }

    /// The first device's primary context.
    ///
    /// # Errors
    ///
    /// As [`Device::get`].
    pub fn first() -> Result<Self, Error> {
        Self::new(Device::get(0)?)
    }

    /// Its device.
    #[must_use]
    pub fn device(&self) -> Device {
        self.inner.device
    }

    /// Make this the calling thread's current context, as the calls after it
    /// need; the driver's functions.
    fn bind(&self) -> Result<&'static Api, Error> {
        self.inner.bind()
    }

    /// Have the driver's JIT compile `ptx` for this device, and load it.
    ///
    /// The JIT keeps what it compiles in the driver's cache on disk, so a
    /// module loaded before loads faster. Its registers and spills are the
    /// [`Function`]'s to report: the driver writes no info log for PTX.
    ///
    /// # Errors
    ///
    /// [`Error::Jit`] with the JIT's error log when it refuses the module;
    /// [`Error::Driver`] when the load fails without one, as it does on a
    /// context a kernel's fault has broken; [`Error::Nul`] when `ptx` contains
    /// a NUL; [`Error::CaptureOpen`] on a thread with a capture open.
    pub fn load_module(&self, ptx: &str) -> Result<Module, Error> {
        let source = CString::new(ptx).map_err(|_| Error::Nul("the PTX"))?;
        refuse_while_capturing("loading a module")?;
        let api = self.bind()?;
        let mut error = vec![0u8; LOG_BYTES];
        let mut options: [c_int; 2] = [sys::JIT_ERROR_LOG, sys::JIT_ERROR_LOG_BYTES];
        // Each option's value goes in a pointer-sized slot: the buffer by its
        // address, its size as the integer itself.
        let mut values: [*mut c_void; 2] = [
            error.as_mut_ptr().cast(),
            std::ptr::without_provenance_mut(error.len()),
        ];
        let mut handle: CUmodule = std::ptr::null_mut();
        // SAFETY: the source is NUL-terminated; the log buffer outlives the
        // call and is passed with its size; the driver writes one handle.
        let status = unsafe {
            (api.module_load_data_ex)(
                &raw mut handle,
                source.as_ptr().cast(),
                2,
                options.as_mut_ptr(),
                values.as_mut_ptr(),
            )
        };
        if status != sys::CUDA_SUCCESS {
            let (name, description) = sys::describe(api, status);
            return Err(load_error(status, name, description, log_text(&error)));
        }
        Ok(Module {
            inner: Arc::new(ModuleInner {
                context: self.clone(),
                handle,
            }),
        })
    }

    /// The device memory free now, in bytes, across every process using the
    /// device.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the call fails; [`Error::CaptureOpen`] on a
    /// thread with a capture open.
    pub fn free_memory(&self) -> Result<usize, Error> {
        refuse_while_capturing("reading the free memory")?;
        let api = self.bind()?;
        let (mut free, mut total) = (0usize, 0usize);
        // SAFETY: the driver writes two sizes.
        let status = unsafe { (api.mem_get_info)(&raw mut free, &raw mut total) };
        check(api, "cuMemGetInfo_v2", status)?;
        Ok(free)
    }

    /// A stream: a queue of work that runs in order, apart from any other
    /// stream's.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver cannot make one.
    pub fn stream(&self) -> Result<Stream, Error> {
        let api = self.bind()?;
        let mut handle: CUstream = std::ptr::null_mut();
        // SAFETY: the driver writes one stream handle.
        let status = unsafe { (api.stream_create)(&raw mut handle, sys::STREAM_NON_BLOCKING) };
        check(api, "cuStreamCreate", status)?;
        Ok(Stream {
            context: self.clone(),
            handle,
        })
    }

    /// An event, to record on a stream and time the work between two.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver cannot make one.
    pub fn event(&self) -> Result<Event, Error> {
        let api = self.bind()?;
        let mut handle: CUevent = std::ptr::null_mut();
        // SAFETY: the driver writes one event handle.
        let status = unsafe { (api.event_create)(&raw mut handle, sys::EVENT_DEFAULT) };
        check(api, "cuEventCreate", status)?;
        Ok(Event {
            context: self.clone(),
            handle,
        })
    }
}

/// A module: PTX the driver's JIT compiled for the context's device.
pub struct Module {
    inner: Arc<ModuleInner>,
}

struct ModuleInner {
    context: Context,
    handle: CUmodule,
}

// SAFETY: a module may be used from any thread, as its context may.
unsafe impl Send for ModuleInner {}
// SAFETY: as for `Send`; nothing here changes through a shared reference.
unsafe impl Sync for ModuleInner {}

impl Drop for ModuleInner {
    fn drop(&mut self) {
        // `cuModuleUnload` waits for the kernels still running from the
        // module (measured: plan, M4 status, and `tests/driver.rs`), as
        // `cuMemFree` does. No graph holds the module, since a graph holds
        // the modules it launches from.
        self.context.inner.destroy(Deferred::Module(self.handle));
    }
}

impl fmt::Debug for Module {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Module").finish_non_exhaustive()
    }
}

impl Module {
    /// The kernel `name` (a `.visible .entry`), with its parameters' sizes.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] (`CUDA_ERROR_NOT_FOUND`) when the module has no such
    /// kernel; [`Error::Nul`] when `name` contains a NUL.
    pub fn function(&self, name: &str) -> Result<Function, Error> {
        let c_name = CString::new(name).map_err(|_| Error::Nul("a kernel's name"))?;
        let api = self.inner.context.bind()?;
        let mut handle: CUfunction = std::ptr::null_mut();
        // SAFETY: the module is loaded; the name is NUL-terminated; the
        // driver writes one function handle.
        let status = unsafe {
            (api.module_get_function)(&raw mut handle, self.inner.handle, c_name.as_ptr())
        };
        check(api, "cuModuleGetFunction", status)?;
        let mut parameters = Vec::new();
        for index in 0..MOST_PARAMETERS {
            let (mut offset, mut size) = (0usize, 0usize);
            // SAFETY: the function is loaded; the driver writes two sizes.
            let status =
                unsafe { (api.func_get_param_info)(handle, index, &raw mut offset, &raw mut size) };
            if status == sys::CUDA_ERROR_INVALID_VALUE {
                return Ok(Function {
                    module: Arc::clone(&self.inner),
                    handle,
                    name: name.to_string(),
                    parameters,
                });
            }
            check(api, "cuFuncGetParamInfo", status)?;
            parameters.push(size);
        }
        Err(Error::Unexpected {
            call: "cuFuncGetParamInfo",
            value: i64::try_from(MOST_PARAMETERS).unwrap_or(i64::MAX),
        })
    }
}

/// A kernel in a loaded module. It holds the module, which stays loaded
/// while it lives.
#[derive(Clone)]
pub struct Function {
    module: Arc<ModuleInner>,
    handle: CUfunction,
    name: String,
    parameters: Vec<usize>,
}

// SAFETY: a function may be used from any thread, as its module may.
unsafe impl Send for Function {}
// SAFETY: as for `Send`; nothing here changes through a shared reference.
unsafe impl Sync for Function {}

impl fmt::Debug for Function {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Function")
            .field("name", &self.name)
            .field("parameters", &self.parameters)
            .finish_non_exhaustive()
    }
}

impl Function {
    /// Its name in the module.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The size in bytes of each of its parameters, in order: 8 for a
    /// pointer, 4 for an `f32`, `u32` or `s32`.
    #[must_use]
    pub fn parameter_sizes(&self) -> &[usize] {
        &self.parameters
    }

    fn attribute(&self, attribute: c_int) -> Result<u32, Error> {
        let api = self.module.context.bind()?;
        let mut value: c_int = 0;
        // SAFETY: the function's module is loaded; the driver writes one int.
        let status = unsafe { (api.func_get_attribute)(&raw mut value, attribute, self.handle) };
        check(api, "cuFuncGetAttribute", status)?;
        unsigned("cuFuncGetAttribute", value)
    }

    /// The registers a thread of it uses, as the JIT allotted them.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the call fails.
    pub fn registers(&self) -> Result<u32, Error> {
        self.attribute(sys::FUNCTION_REGISTERS)
    }

    /// The local memory a thread of it uses, in bytes: where registers it
    /// was refused spill to.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the call fails.
    pub fn local_bytes(&self) -> Result<u32, Error> {
        self.attribute(sys::FUNCTION_LOCAL_BYTES)
    }

    /// The most threads a block of it can have on this device.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the call fails.
    pub fn max_threads_per_block(&self) -> Result<u32, Error> {
        self.attribute(sys::FUNCTION_MAX_THREADS)
    }
}

/// A launch's shape: blocks in a grid, threads in a block, and the dynamic
/// shared memory each block gets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Grid {
    /// Blocks along x, y and z.
    pub blocks: [u32; 3],
    /// Threads in a block along x, y and z.
    pub threads: [u32; 3],
    /// Dynamic shared memory a block, in bytes.
    pub shared_bytes: u32,
}

impl Grid {
    /// A thread an item, `threads` to a block, in a line of blocks: the
    /// shape `sim-wgsl-gen`'s kernels take, each thread finding its item from
    /// its block and returning if that is past the count.
    ///
    /// Always at least one block, so a launch over no items is a launch that
    /// does nothing. With `threads` 0 the grid is empty, and a launch refuses
    /// it.
    #[must_use]
    pub const fn items(items: u32, threads: u32) -> Self {
        let blocks = if threads == 0 {
            0
        } else if items == 0 {
            1
        } else {
            items.div_ceil(threads)
        };
        Self {
            blocks: [blocks, 1, 1],
            threads: [threads, 1, 1],
            shared_bytes: 0,
        }
    }
}

/// One argument of a launch: a buffer, passed by its device address, or a
/// scalar, passed by value.
#[derive(Clone, Copy)]
pub struct Arg<'a>(ArgValue<'a>);

#[derive(Clone, Copy)]
enum ArgValue<'a> {
    Buffer(&'a Arc<Allocation>),
    U32(u32),
    I32(i32),
    F32(f32),
    F64(f64),
}

impl Arg<'_> {
    /// The bytes it takes in the kernel's parameters.
    #[must_use]
    pub const fn size(&self) -> usize {
        match self.0 {
            ArgValue::Buffer(_) => size_of::<CUdeviceptr>(),
            ArgValue::U32(_) => size_of::<u32>(),
            ArgValue::I32(_) => size_of::<i32>(),
            ArgValue::F32(_) => size_of::<f32>(),
            ArgValue::F64(_) => size_of::<f64>(),
        }
    }

    const fn kind(&self) -> &'static str {
        match self.0 {
            ArgValue::Buffer(_) => "a buffer",
            ArgValue::U32(_) => "a u32",
            ArgValue::I32(_) => "an i32",
            ArgValue::F32(_) => "an f32",
            ArgValue::F64(_) => "an f64",
        }
    }

    /// Where its value is, for the driver to copy into the kernel's
    /// parameters; valid while `self` is.
    fn pointer(&self) -> *mut c_void {
        match &self.0 {
            ArgValue::Buffer(allocation) => {
                std::ptr::from_ref(&allocation.pointer).cast_mut().cast()
            }
            ArgValue::U32(value) => std::ptr::from_ref(value).cast_mut().cast(),
            ArgValue::I32(value) => std::ptr::from_ref(value).cast_mut().cast(),
            ArgValue::F32(value) => std::ptr::from_ref(value).cast_mut().cast(),
            ArgValue::F64(value) => std::ptr::from_ref(value).cast_mut().cast(),
        }
    }
}

impl From<u32> for Arg<'_> {
    fn from(value: u32) -> Self {
        Self(ArgValue::U32(value))
    }
}

impl From<i32> for Arg<'_> {
    fn from(value: i32) -> Self {
        Self(ArgValue::I32(value))
    }
}

impl From<f32> for Arg<'_> {
    fn from(value: f32) -> Self {
        Self(ArgValue::F32(value))
    }
}

impl From<f64> for Arg<'_> {
    fn from(value: f64) -> Self {
        Self(ArgValue::F64(value))
    }
}

impl fmt::Debug for Arg<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0 {
            ArgValue::Buffer(allocation) => write!(f, "Buffer({:#x})", allocation.pointer),
            ArgValue::U32(value) => write!(f, "U32({value})"),
            ArgValue::I32(value) => write!(f, "I32({value})"),
            ArgValue::F32(value) => write!(f, "F32({value})"),
            ArgValue::F64(value) => write!(f, "F64({value})"),
        }
    }
}

/// Refuse a launch whose arguments do not match `parameters` (each one's
/// size, in order), or whose grid has an empty dimension.
fn check_launch(
    function: &str,
    parameters: &[usize],
    grid: Grid,
    args: &[Arg<'_>],
) -> Result<(), Error> {
    let refuse = |message: String| Error::Launch {
        function: function.to_string(),
        message,
    };
    if grid.blocks.contains(&0) || grid.threads.contains(&0) {
        return Err(refuse(format!("an empty grid, {grid:?}")));
    }
    if args.len() != parameters.len() {
        return Err(refuse(format!(
            "{} arguments for {} parameters",
            args.len(),
            parameters.len()
        )));
    }
    for (index, (arg, &size)) in args.iter().zip(parameters).enumerate() {
        if arg.size() != size {
            return Err(refuse(format!(
                "parameter {index} takes {size} bytes, and was given {} of {}",
                arg.kind(),
                arg.size()
            )));
        }
    }
    Ok(())
}

/// Memory on the device.
struct Allocation {
    context: Context,
    pointer: CUdeviceptr,
}

impl Drop for Allocation {
    fn drop(&mut self) {
        // `cuMemFree` waits for the work queued on every stream before it
        // frees: freeing so "causes GPU to synchronize across all executing
        // CUDA streams" (CUDA C++ Programming Guide, the stream-ordered
        // allocator), and a free under a running kernel returns when the
        // kernel does (measured: plan, M4 status, and `tests/driver.rs`). So
        // no queued work reaches freed memory, and no context-wide synchronize
        // is needed: that call would invalidate a capture open on another
        // thread.
        self.context.inner.destroy(Deferred::Memory(self.pointer));
    }
}

/// A buffer of `T`s in device memory.
///
/// It holds its memory through a shared handle, which a [`Graph`] whose
/// launches use the buffer holds too, so the memory outlives both.
pub struct DeviceBuffer<T> {
    allocation: Arc<Allocation>,
    len: usize,
    element: PhantomData<fn() -> T>,
}

impl<T> fmt::Debug for DeviceBuffer<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DeviceBuffer")
            .field("len", &self.len)
            .finish_non_exhaustive()
    }
}

impl<T> DeviceBuffer<T> {
    /// Its elements.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Whether it has none.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// It as a launch's argument: its device address.
    #[must_use]
    pub const fn arg(&self) -> Arg<'_> {
        Arg(ArgValue::Buffer(&self.allocation))
    }
}

/// Refuse a copy between `from` elements and `to`.
const fn same_length(from: usize, to: usize) -> Result<(), Error> {
    if from == to {
        Ok(())
    } else {
        Err(Error::Length { from, to })
    }
}

/// A stream: work queued on it runs in order.
pub struct Stream {
    context: Context,
    handle: CUstream,
}

// SAFETY: a stream may be used from any thread, as its context may.
unsafe impl Send for Stream {}
// SAFETY: as for `Send`; nothing here changes through a shared reference.
unsafe impl Sync for Stream {}

impl Drop for Stream {
    fn drop(&mut self) {
        // The driver releases the stream once its queued work is done.
        self.context.inner.destroy(Deferred::Stream(self.handle));
    }
}

impl fmt::Debug for Stream {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Stream").finish_non_exhaustive()
    }
}

impl Stream {
    /// Its context.
    #[must_use]
    pub const fn context(&self) -> &Context {
        &self.context
    }

    /// Wait until the work queued on it is done.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when it fails, as it does after a kernel faults;
    /// [`Error::CaptureOpen`] on a thread with a capture open.
    pub fn synchronize(&self) -> Result<(), Error> {
        refuse_while_capturing("waiting for a stream")?;
        let api = self.context.bind()?;
        // SAFETY: the stream is alive while `self` is.
        let status = unsafe { (api.stream_synchronize)(self.handle) };
        check(api, "cuStreamSynchronize", status)
    }

    /// Room for `len` `T`s, uninitialised.
    fn allocate<T: Pod>(&self, len: usize) -> Result<DeviceBuffer<T>, Error> {
        let bytes = len.checked_mul(size_of::<T>()).ok_or(Error::TooLarge {
            len,
            element: size_of::<T>(),
        })?;
        refuse_while_capturing("allocating device memory")?;
        let api = self.context.bind()?;
        let mut pointer: CUdeviceptr = 0;
        // SAFETY: the driver writes one device address. A buffer of no
        // elements still gets a byte, so that it has an address of its own.
        let status = unsafe { (api.mem_alloc)(&raw mut pointer, bytes.max(1)) };
        check(api, "cuMemAlloc_v2", status)?;
        Ok(DeviceBuffer {
            allocation: Arc::new(Allocation {
                context: self.context.clone(),
                pointer,
            }),
            len,
            element: PhantomData,
        })
    }

    /// A buffer holding `data`, written before this returns.
    ///
    /// # Errors
    ///
    /// [`Error::TooLarge`] when its bytes overflow a `usize`; [`Error::Driver`]
    /// when the allocation or the copy fails; [`Error::CaptureOpen`] on a
    /// thread with a capture open.
    pub fn upload<T: Pod>(&self, data: &[T]) -> Result<DeviceBuffer<T>, Error> {
        let mut buffer = self.allocate(data.len())?;
        self.write(&mut buffer, data)?;
        Ok(buffer)
    }

    /// A buffer of `len` zeros, zeroed in this stream's order.
    ///
    /// # Errors
    ///
    /// As [`Self::upload`].
    pub fn zeros<T: Pod>(&self, len: usize) -> Result<DeviceBuffer<T>, Error> {
        let mut buffer = self.allocate(len)?;
        self.zero(&mut buffer)?;
        Ok(buffer)
    }

    /// Copy `data` into `buffer` after the work queued before it, and wait
    /// for the copy.
    ///
    /// The device copies from a copy of `data` that this call owns, never
    /// from `data` itself. If the wait fails, the device may still be
    /// reading its source, and with page-locked memory it does: in review, a
    /// failed `write` was followed by the device taking what the caller wrote
    /// into its slice afterwards. So the call's own copy is freed only once
    /// the copy is known to be done, and is leaked otherwise.
    ///
    /// # Errors
    ///
    /// [`Error::Length`] when their lengths differ; [`Error::Driver`] when the
    /// copy fails; [`Error::CaptureOpen`] on a thread with a capture open.
    pub fn write<T: Pod>(&self, buffer: &mut DeviceBuffer<T>, data: &[T]) -> Result<(), Error> {
        same_length(data.len(), buffer.len)?;
        let bytes = size_of_val(data);
        if bytes == 0 {
            return Ok(());
        }
        refuse_while_capturing("writing to the device")?;
        let staging: Box<[u8]> = bytemuck::cast_slice(data).into();
        let api = self.context.bind()?;
        // SAFETY: the staging copy is `bytes` readable bytes, the allocation
        // holds as many, and the staging copy outlives the copy (below).
        let status = unsafe {
            (api.memcpy_htod_async)(
                buffer.allocation.pointer,
                staging.as_ptr().cast(),
                bytes,
                self.handle,
            )
        };
        check(api, "cuMemcpyHtoDAsync_v2", status)?;
        if let Err(e) = self.synchronize() {
            // The copy may still be reading the staging memory.
            std::mem::forget(staging);
            return Err(e);
        }
        Ok(())
    }

    /// `buffer`'s elements, after the work queued before this.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the copy fails, or queued work faulted;
    /// [`Error::CaptureOpen`] on a thread with a capture open.
    pub fn read<T: Pod>(&self, buffer: &DeviceBuffer<T>) -> Result<Vec<T>, Error> {
        let mut out = vec![T::zeroed(); buffer.len];
        self.read_into(buffer, &mut out)?;
        Ok(out)
    }

    /// [`Self::read`] into `out`.
    ///
    /// # Errors
    ///
    /// [`Error::Length`] when their lengths differ; otherwise as
    /// [`Self::read`].
    pub fn read_into<T: Pod>(&self, buffer: &DeviceBuffer<T>, out: &mut [T]) -> Result<(), Error> {
        same_length(buffer.len, out.len())?;
        let bytes = size_of_val(out);
        if bytes == 0 {
            return Ok(());
        }
        refuse_while_capturing("reading from the device")?;
        self.synchronize()?;
        let api = self.context.bind()?;
        // SAFETY: `out` is `bytes` writable bytes of a type any bytes are
        // valid as, and this copy is complete when it returns.
        let status =
            unsafe { (api.memcpy_dtoh)(out.as_mut_ptr().cast(), buffer.allocation.pointer, bytes) };
        check(api, "cuMemcpyDtoH_v2", status)
    }

    /// Copy `from` into `to`, queued.
    ///
    /// # Errors
    ///
    /// [`Error::Length`] when their lengths differ; [`Error::Driver`] when the
    /// driver refuses the copy.
    pub fn copy<T: Pod>(
        &self,
        from: &DeviceBuffer<T>,
        to: &mut DeviceBuffer<T>,
    ) -> Result<(), Error> {
        same_length(from.len, to.len)?;
        let bytes = from.len * size_of::<T>();
        if bytes == 0 {
            return Ok(());
        }
        let api = self.context.bind()?;
        // SAFETY: both allocations hold `bytes` bytes (their lengths match and
        // the product was checked when `from` was allocated).
        let status = unsafe {
            (api.memcpy_dtod_async)(
                to.allocation.pointer,
                from.allocation.pointer,
                bytes,
                self.handle,
            )
        };
        check(api, "cuMemcpyDtoDAsync_v2", status)
    }

    /// Zero `buffer`, queued.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver refuses it.
    pub fn zero<T: Pod>(&self, buffer: &mut DeviceBuffer<T>) -> Result<(), Error> {
        let bytes = buffer.len * size_of::<T>();
        if bytes == 0 {
            return Ok(());
        }
        let api = self.context.bind()?;
        // SAFETY: the allocation holds `bytes` bytes (the product was checked
        // when it was allocated).
        let status =
            unsafe { (api.memset_d8_async)(buffer.allocation.pointer, 0, bytes, self.handle) };
        check(api, "cuMemsetD8Async", status)
    }

    /// Launch `function` over `grid` with `args`, queued.
    ///
    /// # Errors
    ///
    /// [`Error::Launch`] when the arguments do not match the kernel's
    /// parameters in number or size, or the grid has an empty dimension;
    /// [`Error::Driver`] when the driver refuses the launch. A fault in the
    /// kernel is reported by the first call that waits for it.
    ///
    /// # Safety
    ///
    /// Every memory access the kernel makes, with these arguments and what
    /// the buffers hold when it runs, stays inside the buffers among them.
    /// The checks above match the arguments to the parameters; they cannot
    /// see what the kernel does with them.
    // SAFETY: an unsafe fn; its callers keep the contract under `# Safety`.
    pub unsafe fn launch(
        &self,
        function: &Function,
        grid: Grid,
        args: &[Arg<'_>],
    ) -> Result<(), Error> {
        check_launch(&function.name, &function.parameters, grid, args)?;
        let api = self.context.bind()?;
        let mut params: Vec<*mut c_void> = args.iter().map(Arg::pointer).collect();
        let ([gx, gy, gz], [bx, by, bz]) = (grid.blocks, grid.threads);
        // SAFETY: the arguments match the parameters in number and size, each
        // pointer is to a value alive through the call, and the caller vouches
        // for the kernel's accesses.
        let status = unsafe {
            (api.launch_kernel)(
                function.handle,
                gx,
                gy,
                gz,
                bx,
                by,
                bz,
                grid.shared_bytes,
                self.handle,
                params.as_mut_ptr(),
                std::ptr::null_mut(),
            )
        };
        check(api, "cuLaunchKernel", status)
    }

    /// Record `event` when the work queued before it is done.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver refuses it.
    pub fn record(&self, event: &Event) -> Result<(), Error> {
        let api = self.context.bind()?;
        // SAFETY: the event and the stream are alive while `self` and `event`
        // are.
        let status = unsafe { (api.event_record)(event.handle, self.handle) };
        check(api, "cuEventRecord", status)
    }

    /// Begin capturing a graph: until [`Capture::finish`], work queued
    /// through the capture is recorded, not run.
    ///
    /// While it is open, this thread is refused what the driver forbids it
    /// (see the module's documentation on captures).
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver cannot begin.
    pub fn capture(&mut self) -> Result<Capture<'_>, Error> {
        let api = self.context.bind()?;
        // SAFETY: the stream is not capturing: a capture borrows it mutably
        // and ends the capture when dropped.
        let status = unsafe { (api.stream_begin_capture)(self.handle, sys::CAPTURE_THREAD_LOCAL) };
        check(api, "cuStreamBeginCapture_v2", status)?;
        CAPTURES_OPEN.with(|open| open.set(open.get() + 1));
        Ok(Capture {
            stream: self,
            held: Vec::new(),
            open: true,
            failed: None,
            _thread: PhantomData,
        })
    }

    /// Have the device ready `graph` to launch from this stream, so that the
    /// first launch costs no more than the rest.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver refuses it.
    pub fn upload_graph(&self, graph: &Graph) -> Result<(), Error> {
        let api = self.context.bind()?;
        // SAFETY: the graph and the stream are alive while `graph` and `self`
        // are.
        let status = unsafe { (api.graph_upload)(graph.exec, self.handle) };
        check(api, "cuGraphUpload", status)
    }

    /// Launch `graph`, queued: its work runs as it was captured.
    ///
    /// Safe where a kernel launch is not: the captured launches' contract was
    /// kept when they were captured, and the graph holds what they use.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when the driver refuses it.
    pub fn launch_graph(&self, graph: &Graph) -> Result<(), Error> {
        let api = self.context.bind()?;
        // SAFETY: the graph holds every buffer and module its launches use,
        // and each launch's accesses were vouched for when it was captured.
        let status = unsafe { (api.graph_launch)(graph.exec, self.handle) };
        check(api, "cuGraphLaunch", status)
    }
}

/// What a graph's work uses, held so that it outlives the graph.
type Held = Arc<dyn Send + Sync>;

/// A graph being captured from a stream.
///
/// Launches, copies and fills queued through it are recorded, to be replayed
/// by the [`Graph`] that [`Capture::finish`] makes. If any recording fails,
/// `finish` makes no graph, rather than one missing that work. Dropped
/// unfinished, it ends the capture and discards what it recorded.
///
/// It stays on the thread that began it: outside the driver's relaxed mode,
/// only that thread may end a capture.
pub struct Capture<'s> {
    stream: &'s mut Stream,
    held: Vec<Held>,
    open: bool,
    /// The first recording that failed.
    failed: Option<Error>,
    /// Neither `Send` nor `Sync`, so it cannot leave its thread.
    _thread: PhantomData<*const ()>,
}

impl fmt::Debug for Capture<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Capture")
            .field("held", &self.held.len())
            .finish_non_exhaustive()
    }
}

impl Capture<'_> {
    /// Keep `outcome`'s error, if it is the first, so that [`Self::finish`]
    /// makes no graph; return `outcome`.
    fn record(&mut self, outcome: Result<(), Error>) -> Result<(), Error> {
        if let Err(e) = &outcome {
            self.failed.get_or_insert_with(|| e.clone());
        }
        outcome
    }

    /// Record [`Stream::launch`].
    ///
    /// # Errors
    ///
    /// As [`Stream::launch`]. A failure, whether this module refused the
    /// launch or the driver did, makes [`Self::finish`] fail too.
    ///
    /// # Safety
    ///
    /// As [`Stream::launch`], for every launch of the graph: each replays
    /// this launch with these arguments, over whatever the buffers hold then.
    // SAFETY: an unsafe fn; its callers keep the contract under `# Safety`.
    pub unsafe fn launch(
        &mut self,
        function: &Function,
        grid: Grid,
        args: &[Arg<'_>],
    ) -> Result<(), Error> {
        // SAFETY: the caller's contract, which covers every replay.
        let launched = unsafe { self.stream.launch(function, grid, args) };
        self.record(launched)?;
        self.held.push(Arc::clone(&function.module) as Held);
        for arg in args {
            if let ArgValue::Buffer(allocation) = arg.0 {
                self.held.push(Arc::clone(allocation) as Held);
            }
        }
        Ok(())
    }

    /// Record [`Stream::copy`].
    ///
    /// # Errors
    ///
    /// As [`Stream::copy`]; a failure makes [`Self::finish`] fail too.
    pub fn copy<T: Pod>(
        &mut self,
        from: &DeviceBuffer<T>,
        to: &mut DeviceBuffer<T>,
    ) -> Result<(), Error> {
        let copied = self.stream.copy(from, to);
        self.record(copied)?;
        self.held.push(Arc::clone(&from.allocation) as Held);
        self.held.push(Arc::clone(&to.allocation) as Held);
        Ok(())
    }

    /// Record [`Stream::zero`].
    ///
    /// # Errors
    ///
    /// As [`Stream::zero`]; a failure makes [`Self::finish`] fail too.
    pub fn zero<T: Pod>(&mut self, buffer: &mut DeviceBuffer<T>) -> Result<(), Error> {
        let zeroed = self.stream.zero(buffer);
        self.record(zeroed)?;
        self.held.push(Arc::clone(&buffer.allocation) as Held);
        Ok(())
    }

    /// End the capture, and instantiate what it recorded as a graph.
    ///
    /// # Errors
    ///
    /// [`Error::CaptureFailed`] when a recording failed, with its error;
    /// [`Error::Driver`] when the driver invalidated the capture or cannot
    /// instantiate it.
    pub fn finish(mut self) -> Result<Graph, Error> {
        let ended = self.end();
        self.stream.context.inner.drain();
        if let Some(first) = self.failed.take() {
            if let Ok(graph) = ended {
                self.discard(graph);
            }
            return Err(Error::CaptureFailed {
                first: Box::new(first),
            });
        }
        let graph = ended?;
        let api = self.stream.context.bind()?;
        let mut exec: CUgraphExec = std::ptr::null_mut();
        // SAFETY: the graph was just captured; the driver writes one handle.
        let status = unsafe { (api.graph_instantiate)(&raw mut exec, graph, 0) };
        self.discard(graph);
        check(api, "cuGraphInstantiateWithFlags", status)?;
        Ok(Graph {
            context: self.stream.context.clone(),
            exec,
            _held: std::mem::take(&mut self.held),
        })
    }

    /// End the capture: the graph it recorded.
    fn end(&mut self) -> Result<CUgraph, Error> {
        // Over for this module's bookkeeping, whatever the driver says, so
        // that a failure here cannot leave the thread refused for good.
        self.open = false;
        CAPTURES_OPEN.with(|open| open.set(open.get().saturating_sub(1)));
        let api = self.stream.context.bind()?;
        let mut graph: CUgraph = std::ptr::null_mut();
        // SAFETY: the stream is capturing, since `Stream::capture` began it
        // and only this ends it; the driver writes one graph handle.
        let status = unsafe { (api.stream_end_capture)(self.stream.handle, &raw mut graph) };
        check(api, "cuStreamEndCapture", status)?;
        Ok(graph)
    }

    /// Destroy a captured graph, once it is instantiated or no longer wanted.
    fn discard(&self, graph: CUgraph) {
        if let Ok(api) = self.stream.context.bind() {
            // SAFETY: the graph was captured here, and nothing else holds it;
            // an executable graph made from it does not need it.
            unsafe { (api.graph_destroy)(graph) };
        }
    }
}

impl Drop for Capture<'_> {
    fn drop(&mut self) {
        if !self.open {
            return;
        }
        if let Ok(graph) = self.end() {
            self.discard(graph);
        }
        self.stream.context.inner.drain();
    }
}

/// Captured work, instantiated: launched whole on a stream, as one call.
///
/// It holds every buffer and module its work uses, so they outlive it.
pub struct Graph {
    context: Context,
    exec: CUgraphExec,
    _held: Vec<Held>,
}

// SAFETY: an instantiated graph may be launched from any thread, as its
// context may be used from any.
unsafe impl Send for Graph {}
// SAFETY: as for `Send`; nothing here changes through a shared reference.
unsafe impl Sync for Graph {}

impl Drop for Graph {
    fn drop(&mut self) {
        // The driver frees an executable graph still running "asynchronously
        // on completion" (`cuGraphExecDestroy`); what it holds is released
        // after, and each allocation's free waits for the graph's kernels.
        self.context.inner.destroy(Deferred::Graph(self.exec));
    }
}

impl fmt::Debug for Graph {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Graph").finish_non_exhaustive()
    }
}

/// An event: recorded on a stream, it marks when the work queued before it
/// is done.
pub struct Event {
    context: Context,
    handle: CUevent,
}

// SAFETY: an event may be used from any thread, as its context may.
unsafe impl Send for Event {}
// SAFETY: as for `Send`; nothing here changes through a shared reference.
unsafe impl Sync for Event {}

impl Drop for Event {
    fn drop(&mut self) {
        // The driver releases the event once any pending record of it is done.
        self.context.inner.destroy(Deferred::Event(self.handle));
    }
}

impl fmt::Debug for Event {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Event").finish_non_exhaustive()
    }
}

impl Event {
    /// Wait until it has been reached.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when it fails, as it does after a kernel faults;
    /// [`Error::CaptureOpen`] on a thread with a capture open.
    pub fn synchronize(&self) -> Result<(), Error> {
        refuse_while_capturing("waiting for an event")?;
        let api = self.context.bind()?;
        // SAFETY: the event is alive while `self` is.
        let status = unsafe { (api.event_synchronize)(self.handle) };
        check(api, "cuEventSynchronize", status)
    }

    /// The seconds from this event to `end`, both recorded, once `end` is
    /// reached. The GPU's clock, to about half a microsecond.
    ///
    /// # Errors
    ///
    /// [`Error::Driver`] when either was never recorded, or they are in
    /// different contexts.
    pub fn seconds_to(&self, end: &Self) -> Result<f64, Error> {
        end.synchronize()?;
        let api = self.context.bind()?;
        let mut milliseconds = 0f32;
        // SAFETY: both events are alive; the driver writes one float.
        let status =
            unsafe { (api.event_elapsed_time)(&raw mut milliseconds, self.handle, end.handle) };
        check(api, "cuEventElapsedTime", status)?;
        Ok(f64::from(milliseconds) * 1e-3)
    }
}

#[cfg(test)]
#[allow(clippy::panic)]
mod tests {
    use super::*;

    /// The message of `check_launch`'s refusal.
    fn refusal(parameters: &[usize], grid: Grid, args: &[Arg<'_>]) -> String {
        match check_launch("k", parameters, grid, args) {
            Err(Error::Launch { function, message }) => {
                assert_eq!(function, "k");
                message
            }
            other => panic!("expected a refusal, got {other:?}"),
        }
    }

    #[test]
    fn a_line_of_blocks_covers_every_item_once_and_never_none() {
        assert_eq!(Grid::items(1000, 64).blocks, [16, 1, 1]);
        assert_eq!(Grid::items(1024, 64).blocks, [16, 1, 1]);
        assert_eq!(Grid::items(1025, 64).blocks, [17, 1, 1]);
        assert_eq!(Grid::items(1, 64).blocks, [1, 1, 1]);
        // No items: one block, whose threads all return at the guard.
        assert_eq!(Grid::items(0, 64).blocks, [1, 1, 1]);
        assert_eq!(
            Grid::items(u32::MAX, 64).blocks,
            [u32::MAX.div_ceil(64), 1, 1]
        );
        assert_eq!(Grid::items(1000, 64).threads, [64, 1, 1]);
        // No threads a block: an empty grid, which a launch refuses.
        let empty = Grid::items(1000, 0);
        assert_eq!((empty.blocks, empty.threads), ([0, 1, 1], [0, 1, 1]));
    }

    #[test]
    fn a_launch_is_refused_unless_its_arguments_fit_the_parameters() {
        let grid = Grid::items(10, 64);
        let args = [Arg::from(1.5f32), Arg::from(7u32)];
        assert_eq!(check_launch("k", &[4, 4], grid, &args), Ok(()));
        assert_eq!(refusal(&[4], grid, &args), "2 arguments for 1 parameters");
        assert_eq!(
            refusal(&[4, 4, 8], grid, &args),
            "2 arguments for 3 parameters"
        );
        // A scalar where the kernel takes a pointer.
        assert_eq!(
            refusal(&[8, 4], grid, &args),
            "parameter 0 takes 8 bytes, and was given an f32 of 4"
        );
        assert!(refusal(&[4, 4], Grid::items(10, 0), &args).starts_with("an empty grid"));
        let mut flat = grid;
        flat.blocks[2] = 0;
        assert!(refusal(&[4, 4], flat, &args).starts_with("an empty grid"));
    }

    #[test]
    fn scalars_take_their_own_bytes() {
        assert_eq!(Arg::from(1u32).size(), 4);
        assert_eq!(Arg::from(-1i32).size(), 4);
        assert_eq!(Arg::from(0.5f32).size(), 4);
        assert_eq!(Arg::from(0.5f64).size(), 8);
        assert_eq!(format!("{:?}", Arg::from(-3i32)), "I32(-3)");
        assert_eq!(format!("{:?}", Arg::from(-0.25f64)), "F64(-0.25)");
        // An f64 where the kernel takes an f32, and the reverse.
        let grid = Grid::items(1, 64);
        assert_eq!(
            refusal(&[4], grid, &[Arg::from(1.0f64)]),
            "parameter 0 takes 4 bytes, and was given an f64 of 8"
        );
        assert_eq!(
            refusal(&[8], grid, &[Arg::from(1.0f32)]),
            "parameter 0 takes 8 bytes, and was given an f32 of 4"
        );
    }

    #[test]
    fn versions_decode_as_the_driver_encodes_them() {
        assert_eq!(
            Version::from_code(13020),
            Version {
                major: 13,
                minor: 2
            }
        );
        assert_eq!(Version::from_code(12040).to_string(), "12.4");
        assert!(Version::from_code(12080) > Version::from_code(12040));
    }

    #[test]
    fn copies_between_different_lengths_are_refused() {
        assert_eq!(same_length(3, 3), Ok(()));
        assert_eq!(same_length(3, 4), Err(Error::Length { from: 3, to: 4 }));
    }

    #[test]
    fn a_load_failure_blames_the_ptx_only_when_the_jit_wrote_a_log() {
        let refused = load_error(
            218,
            "CUDA_ERROR_INVALID_PTX".into(),
            "a PTX JIT compilation failed".into(),
            "line 67: error".into(),
        );
        assert!(
            matches!(refused, Error::Jit { code: 218, .. }),
            "{refused:?}"
        );
        // A load on a context a fault has broken fails with no log.
        let broken = load_error(
            719,
            "CUDA_ERROR_LAUNCH_FAILED".into(),
            "unspecified launch failure".into(),
            String::new(),
        );
        assert_eq!(
            broken,
            Error::Driver {
                call: "cuModuleLoadDataEx",
                code: 719,
                name: "CUDA_ERROR_LAUNCH_FAILED".into(),
                description: "unspecified launch failure".into(),
            }
        );
    }

    #[test]
    fn a_jit_log_ends_at_its_nul() {
        assert_eq!(
            log_text(b"ptxas info: Used 12 registers\n\0garbage"),
            "ptxas info: Used 12 registers"
        );
        assert_eq!(log_text(b"no nul"), "no nul");
        assert_eq!(log_text(&[0u8; 8]), "");
    }
}
