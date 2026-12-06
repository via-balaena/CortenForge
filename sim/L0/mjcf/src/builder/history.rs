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
/// buffer's [`span_steps`] (`D-HISTORY-DELAY-PAST-BUFFER`: read from the
/// oldest sample); a negative `nsample` while any element has a buffer
/// (`D-HISTORY-NEGATIVE-NSAMPLE`: `mj_advance` skips only an `nsample` of 0,
/// so `mju_historyInsert` writes this element's sample through
/// `d->history − 1`). Within an element, in that order. The caller runs it
/// last, after the length ranges and the init sleep, so every fault MuJoCo
/// meets is named first.
#[allow(clippy::float_cmp)] // MuJoCo's tests: a period or phase of exactly 0 is none.
pub fn check_history(model: &Model) -> Result<()> {
    let past = |nsample: i32, period: f64, delay: f64| {
        nsample > 0
            && delay
                > span_steps(nsample, period, model.timestep)
                    * model.timestep
                    * (1.0 + SPAN_TOLERANCE)
    };
    let buffered = model
        .actuator_nsample
        .iter()
        .chain(&model.sensor_nsample)
        .any(|&n| n > 0);
    for i in 0..model.nu {
        let (nsample, delay) = (model.actuator_nsample[i], model.actuator_delay[i]);
        let (attribute, reason) = if delay < 0.0 {
            ("delay", negative_delay())
        } else if past(nsample, 0.0, delay) {
            ("delay", past_buffer(nsample, 0.0, delay, model.timestep))
        } else if nsample < 0 && buffered {
            ("nsample", negative_nsample())
        } else {
            continue;
        };
        let at = Location::nth(ElementKind::Actuator, model.actuator_name[i].as_deref(), i);
        return Err(MjcfError::invalid_value("actuator", attribute, reason).at(at));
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
        } else if past(nsample, period, delay) {
            ("delay", past_buffer(nsample, period, delay, model.timestep))
        } else if nsample < 0 && buffered {
            ("nsample", negative_nsample())
        } else {
            continue;
        };
        let at = Location::nth(ElementKind::Sensor, model.sensor_name[i].as_deref(), i);
        return Err(MjcfError::invalid_value("sensor", attribute, reason).at(at));
    }
    Ok(())
}

/// How many timesteps a buffer of `nsample` samples holds back, as MuJoCo
/// 3.5.0's reset and step lay it out (`engine_io.c`'s reset times,
/// `mj_advance`'s inserts): `1 + floor((nsample − 1) · max(period / timestep,
/// 1))`, `period` a sensor's interval period, 0 for an actuator or a sensor
/// with none (a sample every timestep, so `nsample`). The floor's argument
/// takes [`SPAN_TOLERANCE`], so a period written as a multiple of the
/// timestep counts as one. Measured on MuJoCo 3.5.0 (RL-12c1): of 400
/// generated documents, none within 0.004 of a timestep of their span, each
/// read against MuJoCo's own held sample times, every one longer than its
/// span read before the oldest sample at some step and none shorter did, but
/// at a step whose sample MuJoCo's clock took a step late or before any step
/// had filled the buffer; the fix-diff pass's exact emulation of MuJoCo's
/// reset and inserts gave this span as the oldest sample's least age in 3,000
/// of 3,000 configurations.
fn span_steps(nsample: i32, period: f64, timestep: f64) -> f64 {
    let steps = f64::from(nsample - 1) * (period / timestep).max(1.0);
    1.0 + (steps * (1.0 + SPAN_TOLERANCE)).floor()
}

/// The words of a negative delay.
fn negative_delay() -> String {
    "a negative delay (registry D-HISTORY-NEGATIVE-DELAY)".to_owned()
}

/// The words of a negative `nsample` beside a buffer.
fn negative_nsample() -> String {
    "a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE)".to_owned()
}

/// The words of a delay past its buffer: the buffer as written, and for an
/// interval sensor how many timesteps it spans.
fn past_buffer(nsample: i32, period: f64, delay: f64, timestep: f64) -> String {
    let buffer = if period > 0.0 {
        format!(
            "{nsample} samples at interval {period} of timestep {timestep}, spanning {}",
            match span_steps(nsample, period, timestep) {
                1.0 => "1 timestep".to_owned(),
                steps => format!("{steps} timesteps"),
            }
        )
    } else {
        format!("{nsample} samples of timestep {timestep}")
    };
    format!(
        "delay {delay} is longer than the history buffer, {buffer} (registry \
         D-HISTORY-DELAY-PAST-BUFFER)"
    )
}
