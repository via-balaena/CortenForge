//! An actuator's and a sensor's history MuJoCo 3.5.0 loads and takes other
//! than it is written, refused (book L48's stricter rows; the parity rule's
//! "stricter": MuJoCo silently does other than the file asks). Each is a
//! registry row, `sim/L0/tests/assets/census/divergences.tsv`.

use sim_core::{InterpolationType, Model};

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
/// buffer's [`span`] (`D-HISTORY-DELAY-PAST-BUFFER`: read from the oldest
/// sample); a negative `nsample` while any element has a buffer
/// (`D-HISTORY-NEGATIVE-NSAMPLE`: `mj_advance` skips only an `nsample` of 0,
/// so it inserts this element's sample at its address, −1). Within an
/// element, in that order. The caller runs it last,
/// after the length ranges and the init sleep, so every fault MuJoCo meets
/// is named first.
#[allow(clippy::float_cmp)] // MuJoCo's tests: a period or phase of exactly 0 is none.
pub fn check_history(model: &Model) -> Result<()> {
    let past = |nsample: i32, interp: InterpolationType, period: f64, delay: f64| {
        nsample > 0
            && delay > span(nsample, interp, period, model.timestep) * (1.0 + SPAN_TOLERANCE)
    };
    let buffered = model
        .actuator_nsample
        .iter()
        .chain(&model.sensor_nsample)
        .any(|&n| n > 0);
    for i in 0..model.nu {
        let (nsample, interp, delay) = (
            model.actuator_nsample[i],
            model.actuator_interp[i],
            model.actuator_delay[i],
        );
        let (attribute, reason) = if delay < 0.0 {
            ("delay", negative_delay())
        } else if past(nsample, interp, 0.0, delay) {
            (
                "delay",
                past_buffer(nsample, interp, 0.0, delay, model.timestep),
            )
        } else if nsample < 0 && buffered {
            ("nsample", negative_nsample())
        } else {
            continue;
        };
        let at = Location::nth(ElementKind::Actuator, model.actuator_name[i].as_deref(), i);
        return Err(MjcfError::invalid_value("actuator", attribute, reason).at(at));
    }
    for i in 0..model.nsensor {
        let (nsample, interp, delay) = (
            model.sensor_nsample[i],
            model.sensor_interp[i],
            model.sensor_delay[i],
        );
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
        } else if past(nsample, interp, period, delay) {
            (
                "delay",
                past_buffer(nsample, interp, period, delay, model.timestep),
            )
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

/// The longest delay a buffer of `nsample` samples holds, as MuJoCo 3.5.0
/// reads it: `timestep · (1 + floor((n − 1) · max(period / timestep, 1)))`,
/// where `n` is `nsample`, one fewer for cubic interpolation (its oldest
/// segment has no slope from a sample before it, `mju_historyRead`) but at
/// least 1, and `period` is a sensor's interval period, 0 for an actuator or
/// a sensor with none (one sample a timestep). The floor's argument takes
/// [`SPAN_TOLERANCE`], so a period written as a multiple of the timestep
/// counts as one. Measured on MuJoCo 3.5.0 (RL-12c1, against the same
/// element with 4,000 samples): every delay past it read otherwise; none
/// inside it did, but at a step whose sample MuJoCo's clock took a step late.
fn span(nsample: i32, interp: InterpolationType, period: f64, timestep: f64) -> f64 {
    let samples = if interp == InterpolationType::Cubic {
        (nsample - 1).max(1)
    } else {
        nsample
    };
    let steps = f64::from(samples - 1) * (period / timestep).max(1.0);
    timestep * (1.0 + (steps * (1.0 + SPAN_TOLERANCE)).floor())
}

/// The words of a negative delay.
fn negative_delay() -> String {
    "a negative delay (registry D-HISTORY-NEGATIVE-DELAY)".to_owned()
}

/// The words of a negative `nsample` beside a buffer.
fn negative_nsample() -> String {
    "a negative nsample beside a history buffer (registry D-HISTORY-NEGATIVE-NSAMPLE)".to_owned()
}

/// The words of a delay past its buffer: the buffer as written, and its span
/// where an interval or cubic interpolation makes it other than `nsample`
/// timesteps.
fn past_buffer(
    nsample: i32,
    interp: InterpolationType,
    period: f64,
    delay: f64,
    timestep: f64,
) -> String {
    let buffer = match (period > 0.0, interp == InterpolationType::Cubic) {
        (false, false) => format!("{nsample} samples of timestep {timestep}"),
        (false, true) => format!(
            "{nsample} samples of timestep {timestep} read by cubic interpolation, spanning {}",
            span(nsample, interp, period, timestep)
        ),
        (true, cubic) => format!(
            "{nsample} samples at interval {period} of timestep {timestep}{}, spanning {}",
            if cubic {
                " read by cubic interpolation"
            } else {
                ""
            },
            span(nsample, interp, period, timestep)
        ),
    };
    format!(
        "delay {delay} is longer than the history buffer, {buffer} (registry \
         D-HISTORY-DELAY-PAST-BUFFER)"
    )
}
