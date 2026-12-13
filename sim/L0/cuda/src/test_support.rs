//! What a CUDA test does on a machine without NVIDIA's driver: one policy, in
//! one place, as `sim-gpu` has for machines without a GPU adapter.
//!
//! This crate's GPU tests run on a development machine with an NVIDIA GPU;
//! CI's runners have none, and test there only the code that never calls the
//! driver (`docs/SOFT_CUDA_EXECUTOR_PLAN.md` §2, decision 3). So a test skips
//! when the driver or a device is missing. But a skipped test reports `ok`,
//! and `sim-gpu` measured where that leads: a CI job that skipped every GPU
//! test and passed. A run that means to exercise the GPU says so by setting
//! [`REQUIRE_CUDA`], and then a missing driver fails the test.
//!
//! The variable is not `sim-gpu`'s `CF_REQUIRE_GPU`: CI sets that one on
//! runners whose GPU is a software Vulkan device, which have no CUDA.

use crate::{Context, Error};

/// The environment variable by which a run declares the driver and a device
/// must be present.
pub const REQUIRE_CUDA: &str = "CF_REQUIRE_CUDA";

/// What to do when there is no driver or device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NoDriver {
    /// Report the skip and go on: a machine without an NVIDIA GPU.
    Skip,
    /// Fail: a run that declared it needs one.
    Fail,
}

/// The policy, as a function of [`REQUIRE_CUDA`]'s value: unset, empty and
/// `0` skip; anything else fails.
#[must_use]
pub fn no_driver_action(require: Option<&str>) -> NoDriver {
    match require.map(str::trim) {
        None | Some("" | "0") => NoDriver::Skip,
        Some(_) => NoDriver::Fail,
    }
}

/// The action this run's environment sets.
#[must_use]
pub fn action_from_env() -> NoDriver {
    no_driver_action(std::env::var(REQUIRE_CUDA).ok().as_deref())
}

/// The first device's context for a test, or `None` when there is none and
/// the run allows skipping.
///
/// `suite` names the test in the skip line.
///
/// # Panics
///
/// As [`decide`].
#[must_use]
pub fn context_or_skip(suite: &str) -> Option<Context> {
    decide(suite, Context::first(), action_from_env())
}

/// What a test does with `made`, the thing it needs the driver for: goes on
/// with it, skips (`None`) when the machine has no driver or device and
/// `action` allows, or fails.
///
/// Separate from [`context_or_skip`] so the refusal can be tested on a
/// machine that has the driver.
///
/// # Panics
///
/// When there is no driver or device and `action` is [`NoDriver::Fail`],
/// and when `made` failed for any other reason.
// Panicking is the contract: this is test support, and a test harness
// reports a panic as the failure it is.
#[allow(clippy::panic)]
pub fn decide<T>(suite: &str, made: Result<T, Error>, action: NoDriver) -> Option<T> {
    match made {
        Ok(value) => Some(value),
        Err(e) if e.is_unavailable() => match action {
            NoDriver::Skip => {
                eprintln!("  Skipping {suite} (no CUDA): {e}");
                None
            }
            NoDriver::Fail => panic!(
                "{REQUIRE_CUDA} is set, so this run requires NVIDIA's driver and a device, but: \
                 {e}. Unset {REQUIRE_CUDA} to allow skipping."
            ),
        },
        Err(e) => panic!("{suite}: {e}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unset_empty_and_zero_skip_and_anything_else_fails() {
        assert_eq!(no_driver_action(None), NoDriver::Skip);
        assert_eq!(no_driver_action(Some("")), NoDriver::Skip);
        assert_eq!(no_driver_action(Some(" 0 ")), NoDriver::Skip);
        assert_eq!(no_driver_action(Some("1")), NoDriver::Fail);
        assert_eq!(no_driver_action(Some("yes")), NoDriver::Fail);
    }

    #[test]
    fn a_missing_driver_skips_when_allowed() {
        let missing = Err::<(), _>(Error::NoDriver("nvcuda.dll: not found".into()));
        assert_eq!(decide("suite", missing, NoDriver::Skip), None);
        let none = Err::<(), _>(Error::NoDevice {
            ordinal: 0,
            count: 0,
        });
        assert_eq!(decide("suite", none, NoDriver::Skip), None);
        assert_eq!(decide("suite", Ok(7), NoDriver::Fail), Some(7));
    }

    #[test]
    #[should_panic(expected = "CF_REQUIRE_CUDA is set")]
    fn a_missing_driver_fails_a_run_that_requires_one() {
        let missing = Err::<(), _>(Error::NoDriver("libcuda.so.1: not found".into()));
        let _ = decide("suite", missing, NoDriver::Fail);
    }

    #[test]
    #[should_panic(expected = "suite: cuCtxSetCurrent failed")]
    fn any_other_failure_fails_even_where_skipping_is_allowed() {
        let failed = Err::<(), _>(Error::Driver {
            call: "cuCtxSetCurrent",
            code: 201,
            name: "CUDA_ERROR_INVALID_CONTEXT".into(),
            description: "invalid device context".into(),
        });
        let _ = decide("suite", failed, NoDriver::Skip);
    }
}
