//! An actuator's and a sensor's history MuJoCo 3.5.0 loads and takes other
//! than it is written, refused (book L48's stricter rows; the parity rule's
//! "stricter": MuJoCo silently does other than the file asks). Each is a
//! registry row, `sim/L0/tests/assets/census/divergences.tsv`.

use sim_core::Model;

use crate::error::{ElementKind, Location, MjcfError, Result};

/// The relative tolerance of a delay against its buffer's span: a delay of
/// `nsample` timesteps written in decimal is longer than `nsample * timestep`
/// by a rounding, not by a step (book L48, Q19; no MuJoCo referent).
const SPAN_TOLERANCE: f64 = 1e-12;

/// The first actuator's, then the first sensor's, history MuJoCo 3.5.0 takes
/// other than written: a negative delay (`D-HISTORY-NEGATIVE-DELAY`: an
/// actuator with a buffer acts on its newest sample, a sensor reads its
/// current value); a sensor's interval with no buffer
/// (`D-HISTORY-INTERVAL-NO-BUFFER`: recomputed every step); a phase with no
/// period (`D-HISTORY-PHASE-NO-PERIOD`: ignored); a delay longer than its
/// buffer's `nsample` timesteps, an actuator's or a sensor's with no interval
/// (`D-HISTORY-DELAY-PAST-BUFFER`: read from the oldest sample). Within an
/// element, in that order. The caller runs it last, after the length ranges
/// and the init sleep, so every fault MuJoCo meets is named first.
#[allow(clippy::float_cmp)] // MuJoCo's tests: a period or phase of exactly 0 is none.
pub fn check_history(model: &Model) -> Result<()> {
    let past = |nsample: i32, delay: f64| {
        nsample > 0 && delay > f64::from(nsample) * model.timestep * (1.0 + SPAN_TOLERANCE)
    };
    for i in 0..model.nu {
        let (nsample, delay) = (model.actuator_nsample[i], model.actuator_delay[i]);
        let reason = if delay < 0.0 {
            negative_delay()
        } else if past(nsample, delay) {
            past_buffer(nsample, delay, model.timestep)
        } else {
            continue;
        };
        let at = Location::nth(ElementKind::Actuator, model.actuator_name[i].as_deref(), i);
        return Err(MjcfError::invalid_value("actuator", "delay", reason).at(at));
    }
    for i in 0..model.nsensor {
        let (nsample, delay) = (model.sensor_nsample[i], model.sensor_delay[i]);
        let (period, phase) = model.sensor_interval[i];
        let (attribute, reason) = if delay < 0.0 {
            ("delay", negative_delay())
        } else if period > 0.0 && nsample <= 0 {
            (
                "interval",
                "an interval with no history buffer (nsample must be > 0, registry \
                 D-HISTORY-INTERVAL-NO-BUFFER)"
                    .to_owned(),
            )
        } else if phase != 0.0 && period == 0.0 {
            (
                "interval",
                "a phase with no period (registry D-HISTORY-PHASE-NO-PERIOD)".to_owned(),
            )
        } else if period == 0.0 && past(nsample, delay) {
            ("delay", past_buffer(nsample, delay, model.timestep))
        } else {
            continue;
        };
        let at = Location::nth(ElementKind::Sensor, model.sensor_name[i].as_deref(), i);
        return Err(MjcfError::invalid_value("sensor", attribute, reason).at(at));
    }
    Ok(())
}

/// The words of a negative delay.
fn negative_delay() -> String {
    "a negative delay (registry D-HISTORY-NEGATIVE-DELAY)".to_owned()
}

/// The words of a delay past its buffer.
fn past_buffer(nsample: i32, delay: f64, timestep: f64) -> String {
    format!(
        "delay {delay} is longer than the history buffer, {nsample} samples of timestep \
         {timestep} (registry D-HISTORY-DELAY-PAST-BUFFER)"
    )
}
