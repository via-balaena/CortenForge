//! `<actuator>` parsing.

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::cell::Cell;
use std::io::BufRead;

use crate::error::{MjcfError, Result};
use crate::keywords;

use crate::types::{MjcfActuator, MjcfActuatorType, Prefix};

use super::attrs::{Attrs, skip_element, unread_child};

/// Parse actuators element (`empty`: it closed itself, so it has none): its
/// actuators, and the first fault of MuJoCo 3.5.0's reader's transmission
/// checks ([`check_transmission`]) with the reader's position at it. MuJoCo's
/// reader stops there, so the section's rest is not read; the caller holds
/// the fault, as MuJoCo's reader reads other sections before the actuators
/// ([`super::parse_mujoco`]).
pub(super) fn parse_actuators<R: BufRead>(
    reader: &mut Reader<R>,
    empty: bool,
) -> Result<(Vec<MjcfActuator>, Option<(MjcfError, u64)>)> {
    let mut actuators = Vec::new();
    if empty {
        return Ok((actuators, None));
    }
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                let elem_name = String::from_utf8_lossy(e.name().as_ref()).to_string();
                if let Some(actuator_type) = MjcfActuatorType::from_str(&elem_name) {
                    let actuator = match parse_actuator_attrs(e, actuator_type)? {
                        Ok(actuator) => actuator,
                        Err(fault) => {
                            let at = reader.buffer_position();
                            skip_element(reader, elem_name.as_bytes(), child_empty)?;
                            skip_element(reader, b"actuator", false)?;
                            return Ok((actuators, Some((fault, at))));
                        }
                    };
                    // MuJoCo 3.5.0's schema gives an actuator no child but a
                    // plugin actuator's <config>, refused before.
                    skip_element(reader, elem_name.as_bytes(), child_empty)?;
                    actuators.push(actuator);
                } else {
                    // A kind this crate makes no actuator of (a plugin
                    // actuator, ledger L492): refused, not dropped.
                    if let Some(error) = unread_child("mujoco/actuator", e.name().as_ref()) {
                        return Err(error);
                    }
                    skip_element(reader, e.name().as_ref(), child_empty)?;
                }
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"actuator" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("actuator")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok((actuators, None))
}

/// An actuator's `actdim` is not read: the builder gives a stateful actuator
/// one activation, so a written count, which MuJoCo honours for `user`
/// dynamics, is refused rather than ignored.
pub(super) fn refuse_actdim(a: &Attrs) -> Result<()> {
    if a.has("actdim") {
        return Err(MjcfError::unsupported("an actuator's actdim"));
    }
    Ok(())
}

/// An `<intvelocity>`'s `actlimited`, refused as MuJoCo 3.5.0's schema refuses
/// it (`xml_native_reader.cc:189-196`, `:402-416`): its activation is always
/// limited. The schema refuses a document's other attributes a kind does not
/// take, and `reader_checks` a model's.
pub(super) fn refuse_intvelocity_actlimited(a: &Attrs) -> Result<()> {
    if a.element() == "intvelocity" && a.has("actlimited") {
        return Err(MjcfError::unknown_attribute("intvelocity", "actlimited"));
    }
    Ok(())
}

/// `gainprm` or `biasprm`: MuJoCo 3.5.0 reads up to ten (`mjNGAIN`,
/// `mjNBIAS`); sim-core stores nine. A tenth equal to MuJoCo's default, 0, is
/// read as unwritten; any other is refused on a `<general>` (D-GAINPRM-10),
/// and on another kind left to the schema, which refuses the attribute.
pub(super) fn gain_or_bias(a: &Attrs, name: &str) -> Result<Option<Prefix<9>>> {
    let Some(given) = a.prefix::<10>(name)? else {
        return Ok(None);
    };
    let given = given.given();
    if let [nine @ .., tenth] = given
        && given.len() == 10
    {
        if *tenth != 0.0 && a.element() == "general" {
            return Err(MjcfError::unsupported(format!(
                "a nonzero tenth {name} value on <{}>",
                a.element()
            )));
        }
        return Ok(Prefix::new(nine));
    }
    Ok(Prefix::new(given))
}

/// Parse an actuator element as MuJoCo 3.5.0's reader reads it
/// (`OneActuator`, `xml_native_reader.cc:2287-2515`): its name and class, the
/// attributes it reads before the targets ([`common_values`]), the targets
/// and their count, `cranklength`, then the slider-crank's and the site's
/// checks ([`check_transmission`]), then the rest ([`kind_values`]). A
/// transmission fault is returned apart (`Ok(Err(..))`): the caller holds it
/// ([`parse_actuators`]).
pub(super) fn parse_actuator_attrs(
    e: &BytesStart,
    actuator_type: MjcfActuatorType,
) -> Result<std::result::Result<MjcfActuator, MjcfError>> {
    let transmission = Cell::new(false);
    let read = Attrs::read_shared(
        e,
        &format!(
            "mujoco/actuator/{}",
            String::from_utf8_lossy(e.name().as_ref())
        ),
        |a| {
            let held = |fault: MjcfError| {
                transmission.set(true);
                fault
            };
            let mut actuator = MjcfActuator {
                actuator_type,
                ..Default::default()
            };
            actuator.name = a.string("name").unwrap_or_default();
            actuator.class = a.string("class");
            common_values(a, &mut actuator)?;
            actuator.joint = a.string("joint");
            actuator.jointinparent = a.string("jointinparent");
            actuator.tendon = a.string("tendon");
            actuator.cranksite = a.string("cranksite");
            actuator.site = a.string("site");
            actuator.body = a.string("body");
            let kind = transmission_kind(&actuator).map_err(held)?;
            actuator.cranklength = a.real("cranklength")?;
            actuator.slidersite = a.string("slidersite");
            actuator.refsite = a.string("refsite");
            check_transmission(&actuator, kind).map_err(held)?;
            kind_values(a, &mut actuator)?;
            Ok(actuator)
        },
    );
    match read {
        Err(fault) if transmission.get() => Ok(Err(fault)),
        read => read.map(Ok),
    }
}

/// An actuator's transmission as MuJoCo 3.5.0's reader takes it from the
/// targets written on the element (`xml_native_reader.cc:2309-2344`): none, or
/// the one of joint, jointinparent, tendon, cranksite (a slider-crank), site
/// and body; more than one refused in its words.
fn transmission_kind(actuator: &MjcfActuator) -> Result<Option<Transmission>> {
    let targets = [
        (actuator.joint.is_some(), Transmission::Other),
        (actuator.jointinparent.is_some(), Transmission::Other),
        (actuator.tendon.is_some(), Transmission::Other),
        (actuator.cranksite.is_some(), Transmission::SliderCrank),
        (actuator.site.is_some(), Transmission::Site),
        (actuator.body.is_some(), Transmission::Other),
    ];
    let mut written = targets.iter().filter(|(given, _)| *given);
    let transmission = written.next().map(|&(_, kind)| kind);
    if written.next().is_some() {
        return Err(MjcfError::invalid_model(
            "actuator can have at most one of transmission target",
        ));
    }
    Ok(transmission)
}

/// The checks MuJoCo 3.5.0's reader makes on an actuator element's
/// transmission `kind` once it has read `cranklength` and `slidersite`, then
/// `refsite` (`xml_native_reader.cc:2346-2365`), in its order and words:
/// `cranklength` or `slidersite` written on the element with a transmission
/// neither a slider-crank nor none; then `refsite` written with one neither a
/// site nor none. A class's values are not the element's, so MuJoCo's reader
/// does not check them.
fn check_transmission(actuator: &MjcfActuator, kind: Option<Transmission>) -> Result<()> {
    let crank = actuator.cranklength.is_some() || actuator.slidersite.is_some();
    if crank && !matches!(kind, None | Some(Transmission::SliderCrank)) {
        return Err(MjcfError::invalid_model(
            "cranklength and slidersite can only be used in slidercrank transmission",
        ));
    }
    if actuator.refsite.is_some() && !matches!(kind, None | Some(Transmission::Site)) {
        return Err(MjcfError::invalid_model(
            "refsite can only be used with site transmission",
        ));
    }
    Ok(())
}

/// The checks MuJoCo 3.5.0's reader makes on an actuator element's targets
/// ([`transmission_kind`], then [`check_transmission`]), for a model the
/// reader did not read (`validation`; ledger L505).
pub fn check_targets(actuator: &MjcfActuator) -> Result<()> {
    check_transmission(actuator, transmission_kind(actuator)?)
}

/// The kind of transmission [`check_transmission`] tells apart.
#[derive(Clone, Copy)]
enum Transmission {
    SliderCrank,
    Site,
    Other,
}

/// The values an actuator element writes, in a default class or not (MuJoCo
/// 3.5.0's default schema gives a class's element each of them, but no name,
/// class or target: `xml_native_reader.cc:184-207`), each `None` where not
/// written, every kind's read whatever the kind (the schema refuses one its
/// kind does not take, and `reader_checks` a model's); `ActuatorSpec::write`
/// holds every value's rule. In
/// MuJoCo's reader's order: [`common_values`], `cranklength`, then
/// [`kind_values`].
pub(super) fn actuator_values(a: &Attrs, actuator_type: MjcfActuatorType) -> Result<MjcfActuator> {
    let mut actuator = MjcfActuator {
        actuator_type,
        ..Default::default()
    };
    common_values(a, &mut actuator)?;
    actuator.cranklength = a.real("cranklength")?;
    kind_values(a, &mut actuator)?;
    Ok(actuator)
}

/// The values MuJoCo 3.5.0's reader reads on every actuator before its
/// targets, in its order (`xml_native_reader.cc:2290-2307`).
fn common_values(a: &Attrs, actuator: &mut MjcfActuator) -> Result<()> {
    actuator.group = a.int("group")?;
    actuator.nsample = a.int("nsample")?;
    actuator.interp = a.keyword_text("interp", keywords::interp)?;
    actuator.delay = a.real("delay")?;
    actuator.ctrllimited = a.tf_auto("ctrllimited")?;
    actuator.forcelimited = a.tf_auto("forcelimited")?;
    actuator.actlimited = a.tf_auto("actlimited")?;
    if let Some(pair) = a.array::<2>("ctrlrange")? {
        actuator.ctrlrange = Some(pair.into());
    }
    if let Some(pair) = a.array::<2>("forcerange")? {
        actuator.forcerange = Some(pair.into());
    }
    if let Some(pair) = a.array::<2>("actrange")? {
        actuator.actrange = Some(pair.into());
    }
    if let Some(pair) = a.array::<2>("lengthrange")? {
        actuator.lengthrange = Some(pair.into());
    }
    actuator.gear = a.prefix("gear")?;
    Ok(())
}

/// The values MuJoCo 3.5.0's reader reads after an actuator's transmission
/// (`xml_native_reader.cc:2367-2515`): each kind's own, then the user data.
/// Refused here are `actdim` and an intvelocity's `actlimited`.
fn kind_values(a: &Attrs, actuator: &mut MjcfActuator) -> Result<()> {
    refuse_actdim(a)?;
    actuator.kp = a.real("kp")?;
    actuator.kv = a.real("kv")?;
    actuator.dampratio = a.real("dampratio")?;
    refuse_intvelocity_actlimited(a)?;
    actuator.inheritrange = a.real("inheritrange")?;

    // A <general>'s own: its types (their keywords checked on a <general>
    // alone: the schema refuses another kind's), parameters and actearly
    // (`xml_native_reader.cc:2373-2391`), its types in MuJoCo's order
    // (`dyntype` `:2375`, `gaintype` `:2378`, `biastype` `:2381`).
    if actuator.actuator_type == MjcfActuatorType::General {
        actuator.dyntype = a.keyword_text("dyntype", keywords::dyn_type)?;
        actuator.gaintype = a.keyword_text("gaintype", keywords::gain_type)?;
        actuator.biastype = a.keyword_text("biastype", keywords::bias_type)?;
    } else {
        actuator.gaintype = a.string("gaintype");
        actuator.biastype = a.string("biastype");
        actuator.dyntype = a.string("dyntype");
    }
    actuator.gainprm = gain_or_bias(a, "gainprm")?;
    actuator.biasprm = gain_or_bias(a, "biasprm")?;
    actuator.dynprm = a.prefix("dynprm")?;
    actuator.actearly = a.boolean("actearly")?;
    actuator.tausmooth = a.real("tausmooth")?;

    // A cylinder's.
    actuator.area = a.real("area")?;
    actuator.diameter = a.real("diameter")?;
    // A muscle's `timeconst` is a pair [activation, deactivation]; every other
    // type's is one number (`xml_native_reader.cc` reads 2 and 1, exactly).
    if actuator.actuator_type == MjcfActuatorType::Muscle {
        actuator.muscle_timeconst = a.array::<2>("timeconst")?.map(Into::into);
    } else {
        actuator.timeconst = a.real("timeconst")?;
    }
    actuator.bias = a.array::<3>("bias")?;

    // A muscle's.
    actuator.range = a.array::<2>("range")?.map(Into::into);
    actuator.force = a.real("force")?;
    actuator.scale = a.real("scale")?;
    actuator.lmin = a.real("lmin")?;
    actuator.lmax = a.real("lmax")?;
    actuator.vmax = a.real("vmax")?;
    actuator.fpmax = a.real("fpmax")?;
    actuator.fvmax = a.real("fvmax")?;

    // An adhesion's.
    actuator.gain = a.real("gain")?;

    if let Some(user) = a.vector("user")? {
        actuator.user = user;
    }
    Ok(())
}
