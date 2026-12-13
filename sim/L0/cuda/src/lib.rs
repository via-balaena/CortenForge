//! NVIDIA's CUDA driver API for CortenForge, bound by hand and loaded at run
//! time: the way the PTX this repo generates gets onto an NVIDIA GPU.
//!
//! `sim-wgsl-gen` emits the soft executor's kernels as PTX, from the same
//! Rust the CPU executor runs (`docs/SOFT_CUDA_EXECUTOR_PLAN.md`). The
//! driver's JIT compiles PTX for the device in hand, so running it needs the
//! driver and nothing else: no CUDA toolkit, no NVRTC, at build time or at run
//! time. This crate is the driver's API, as much of it as that needs, in
//! [`driver`]: devices and their primary contexts, modules loaded from PTX
//! (with the JIT's error log when it refuses one), device memory, streams,
//! events, and graphs captured from a stream, which launch a step's kernels
//! as one call (the spike's Q4, `docs/SOFT_GPU_PTX_SPIKE_PLAN.md` §10b).
//!
//! On it, [`soft`] is `sim-soft-explicit`'s explicit executor, bit for bit
//! with its CPU executor at f32.
//!
//! # Without the driver
//!
//! Building needs nothing NVIDIA ships. The driver library (`nvcuda.dll`, or
//! `libcuda.so.1`) is opened on first use, and without it every call returns
//! [`Error::NoDriver`]. Tests that need a device skip without one, unless the
//! run sets [`test_support::REQUIRE_CUDA`].
//!
//! # Unsafe code
//!
//! The calls into the driver are in [`driver`], each with its `SAFETY`
//! argument. One operation is unsafe to callers, a kernel launch, because
//! nothing can check what a kernel does with the buffers it is given;
//! [`driver`]'s documentation says why the rest is safe. [`soft`] launches
//! its kernels, and vouches for each: its buffers are laid out for the
//! counts it launches over, and its kernels index the model's arrays as the
//! CPU executor does, at indices the model's and obstacle's checks keep in
//! range.

#![deny(clippy::unwrap_used, clippy::expect_used)]
#![deny(unsafe_code)]

// The bindings are the one place this crate calls foreign code; every unsafe
// block in them carries its SAFETY argument.
#[allow(unsafe_code)]
pub mod driver;
// The executor's kernel launches, each block with its SAFETY argument.
#[allow(unsafe_code)]
pub mod soft;
pub mod test_support;

pub use driver::{
    Arg, Capture, Context, Device, DeviceBuffer, Event, Function, Graph, Grid, Module, Stream,
    Version, driver_version,
};

/// What went wrong.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    /// The driver library could not be loaded, lacks a function this crate
    /// calls (it is older than CUDA 12.4), or failed to initialise.
    #[error("no CUDA driver: {0}")]
    NoDriver(String),
    /// The driver has no device at this ordinal.
    #[error("no CUDA device {ordinal}: the driver sees {count}")]
    NoDevice {
        /// The ordinal asked for.
        ordinal: u32,
        /// The devices the driver sees.
        count: u32,
    },
    /// A driver call failed.
    #[error("{call} failed: {name}: {description}")]
    Driver {
        /// The driver function.
        call: &'static str,
        /// Its `CUresult`.
        code: i32,
        /// The driver's name for the code, as `CUDA_ERROR_NOT_FOUND`.
        name: String,
        /// The driver's description of it.
        description: String,
    },
    /// The driver's JIT refused a module.
    #[error("the JIT refused the module: {name}\n{log}")]
    Jit {
        /// The `CUresult`, as `CUDA_ERROR_INVALID_PTX`'s 218.
        code: i32,
        /// The driver's name for it.
        name: String,
        /// The JIT's error log: what it refused, by line.
        log: String,
    },
    /// A launch's arguments do not fit the kernel's parameters, or its grid
    /// is empty.
    #[error("launching `{function}`: {message}")]
    Launch {
        /// The kernel.
        function: String,
        /// What does not fit.
        message: String,
    },
    /// A copy between a buffer and a slice, or two buffers, of different
    /// lengths.
    #[error("a copy of {from} elements into {to}")]
    Length {
        /// The elements copied from.
        from: usize,
        /// The elements copied into.
        to: usize,
    },
    /// A buffer whose bytes do not fit in a `usize`.
    #[error("{len} elements of {element} bytes are more bytes than a usize holds")]
    TooLarge {
        /// The elements asked for.
        len: usize,
        /// The bytes an element takes.
        element: usize,
    },
    /// An operation the driver forbids on a thread with a graph capture open,
    /// refused before it reached the driver, where it would break the capture.
    #[error("{operation} cannot run on a thread with a graph capture open")]
    CaptureOpen {
        /// What was refused, as `allocating device memory`.
        operation: &'static str,
    },
    /// A capture in which a recording failed: it makes no graph, rather than
    /// one missing that work.
    #[error("the capture made no graph, because a recording in it failed: {first}")]
    CaptureFailed {
        /// The first recording's error.
        first: Box<Self>,
    },
    /// A string for the driver contains a NUL byte.
    #[error("{0} contains a NUL byte")]
    Nul(&'static str),
    /// The driver returned a value its contract rules out.
    #[error("{call} returned {value}, outside its contract")]
    Unexpected {
        /// The driver function.
        call: &'static str,
        /// What it returned.
        value: i64,
    },
}

impl Error {
    /// Whether this says the machine has no usable driver or device, as
    /// opposed to a failure of a call: what a test may skip on.
    #[must_use]
    pub const fn is_unavailable(&self) -> bool {
        matches!(self, Self::NoDriver(_) | Self::NoDevice { .. })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_missing_driver_or_device_is_unavailable() {
        assert!(Error::NoDriver("nvcuda.dll: not found".into()).is_unavailable());
        assert!(
            Error::NoDevice {
                ordinal: 0,
                count: 0
            }
            .is_unavailable()
        );
        let failed = Error::Driver {
            call: "cuModuleGetFunction",
            code: 500,
            name: "CUDA_ERROR_NOT_FOUND".into(),
            description: "named symbol not found".into(),
        };
        assert!(!failed.is_unavailable());
        assert_eq!(
            failed.to_string(),
            "cuModuleGetFunction failed: CUDA_ERROR_NOT_FOUND: named symbol not found"
        );
        assert!(!Error::Length { from: 1, to: 2 }.is_unavailable());
    }
}
