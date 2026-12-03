//! `<option>`, `<compiler>`, `<size>`, `<statistic>`, `<visual>` and `<flag>`
//! parsing.

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use std::io::BufRead;

use crate::error::{Location, MjcfError, Result};
use crate::keywords;

use crate::types::{
    MjcfCompiler, MjcfConeType, MjcfFlag, MjcfIntegrator, MjcfJacobianType, MjcfModel, MjcfOption,
    MjcfSolverType, MjcfStatistic,
};

use sim_core::{LengthRangeMode, LengthRangeOpt};

use super::attrs::{Attrs, skip_element, unread_child};
use crate::error::ValueCount;

/// A `<statistic>`'s values read onto `statistic`, as MuJoCo 3.5.0's reader
/// reads them (`mjXReader::Statistic`, `xml_native_reader.cc`): `meaninertia`,
/// `meanmass`, `meansize`, `extent`, an `extent` not above zero refused
/// ("extent must be strictly positive"), then `center`; each it does not
/// write keeps its value, as MuJoCo's schema takes many `<statistic>`s and
/// its reader writes only what each writes (measured: `<statistic
/// extent="1"/><statistic extent="2"/>` has extent 2). A written
/// `meaninertia` is refused once the model is built
/// (`D-STATISTIC-MEANINERTIA`); the others have no effect.
pub(super) fn parse_statistic_attrs(e: &BytesStart, statistic: &mut MjcfStatistic) -> Result<()> {
    Attrs::read(e, "mujoco/statistic", |a| {
        let meaninertia = a.real("meaninertia")?;
        let meanmass = a.real("meanmass")?;
        let meansize = a.real("meansize")?;
        let extent = a.real("extent")?;
        if extent.is_some_and(|extent| extent <= 0.0) {
            return Err(MjcfError::invalid_value(
                "statistic",
                "extent",
                "extent must be strictly positive",
            ));
        }
        let center = a.vec3("center")?;
        statistic.meaninertia = meaninertia.or(statistic.meaninertia);
        statistic.meanmass = meanmass.or(statistic.meanmass);
        statistic.meansize = meansize.or(statistic.meansize);
        statistic.extent = extent.or(statistic.extent);
        statistic.center = center.or(statistic.center);
        Ok(())
    })
}

/// What the `<size>` elements read so far wrote of the arena's sizes, which
/// a later `<size>`'s `nstack` and `njmax` are checked against, as MuJoCo
/// 3.5.0's reader checks them against its spec's values.
pub(super) struct SizeSeen {
    /// Whether a `memory` other than the default is held: MuJoCo keeps the
    /// last size written (an `int64`, so 2^64 - 1 is its default, -1),
    /// and a written `-1` leaves it as it was.
    memory: bool,
    /// The last `nstack` written, -1 until one is.
    nstack: i32,
    /// The last `njmax` written, -1 until one is.
    njmax: i32,
}

impl Default for SizeSeen {
    fn default() -> Self {
        Self {
            memory: false,
            nstack: -1,
            njmax: -1,
        }
    }
}

/// A `<size>` element read onto `model` as MuJoCo 3.5.0's reader reads it
/// (`mjXReader::Size`, `xml_native_reader.cc:1279-1431`), in its order:
/// `memory` ([`memory_size`]), `nuserdata`, `nkey`, `nconmax` (below -1
/// refused), `nstack` and `njmax`, then each `nuser_` (below -1 refused,
/// `nuser_cam` included, which this crate keeps for a camera's user data and
/// makes no camera of, DT-126). An `nstack` or `njmax` is refused where the
/// one an earlier `<size>` wrote is below -1 (MuJoCo tests the value it holds
/// before it reads this one, `s->nstack`, so the first written below -1 is
/// not refused) and, but for -1, beside a `memory` held (`seen`). Every value
/// is an integer as `ReadAttrInt` reads one. Multiple `<size>` elements
/// merge, last writer winning per attribute; the parser keeps a refusal
/// until the document is read (`parse_mujoco`). The arena's sizes
/// (`memory`, `nconmax`, `nstack`, `njmax`) have no effect here (registry
/// `D-ARENA`), nor has `nuserdata`, a negative one refused once the model is
/// built, where MuJoCo makes its mjData (`D-USERDATA`).
pub(super) fn parse_size_attrs(
    e: &BytesStart,
    model: &mut MjcfModel,
    seen: &mut SizeSeen,
) -> Result<()> {
    Attrs::read(e, "mujoco/size", |a| {
        if let Some(text) = a.text("memory") {
            let size = memory_size(text)
                .ok_or_else(|| MjcfError::invalid_value("size", "memory", MEMORY_EXPECTED))?;
            if let Some(bytes) = size {
                seen.memory = bytes != u64::MAX;
            }
        }
        if let Some(n) = a.int("nuserdata")? {
            model.nuserdata = n;
        }
        if let Some(n) = a.int("nkey")? {
            model.nkey = n;
        }
        let at_least_minus_one = |name: &str| match a.int(name)? {
            Some(n) if n < -1 => Err(MjcfError::invalid_value(
                "size",
                name,
                format!("must be >= -1, got {n}"),
            )),
            value => Ok(value),
        };
        at_least_minus_one("nconmax")?;
        for (name, held) in [("nstack", &mut seen.nstack), ("njmax", &mut seen.njmax)] {
            let Some(n) = a.int(name)? else {
                continue;
            };
            if *held < -1 {
                return Err(MjcfError::invalid_value(
                    "size",
                    name,
                    format!("{name} must be >= -1 (an earlier <size> wrote {held})"),
                ));
            }
            if n != -1 && seen.memory {
                return Err(MjcfError::invalid_value(
                    "size",
                    name,
                    format!("either 'memory' and '{name}' attribute can be specified, not both"),
                ));
            }
            *held = n;
        }
        if let Some(val) = at_least_minus_one("nuser_body")? {
            model.nuser_body = val;
        }
        if let Some(val) = at_least_minus_one("nuser_jnt")? {
            model.nuser_jnt = val;
        }
        if let Some(val) = at_least_minus_one("nuser_geom")? {
            model.nuser_geom = val;
        }
        if let Some(val) = at_least_minus_one("nuser_site")? {
            model.nuser_site = val;
        }
        if let Some(val) = at_least_minus_one("nuser_cam")? {
            model.nuser_cam = val;
        }
        if let Some(val) = at_least_minus_one("nuser_tendon")? {
            model.nuser_tendon = val;
        }
        if let Some(val) = at_least_minus_one("nuser_actuator")? {
            model.nuser_actuator = val;
        }
        if let Some(val) = at_least_minus_one("nuser_sensor")? {
            model.nuser_sensor = val;
        }
        Ok(())
    })
}

/// How MuJoCo 3.5.0's reader reads one attribute of a `<visual>` child.
#[derive(Clone, Copy)]
enum Visual {
    /// One integer, as `ReadAttrInt` reads it.
    Int,
    /// A keyword of `bool_map`: exactly `false` or `true`.
    Bool,
    /// Exactly this many numbers, each a `float`.
    Real(usize),
}

/// Each `<visual>` child's attributes in the order MuJoCo 3.5.0's reader reads
/// them (`xml_native_reader.cc:3165-3276`), with how it reads each.
const VISUAL: [(&str, &[(&str, Visual)]); 6] = {
    use Visual::{Bool, Int, Real};
    [
        (
            "global",
            &[
                ("cameraid", Int),
                ("orthographic", Bool),
                ("fovy", Real(1)),
                ("ipd", Real(1)),
                ("azimuth", Real(1)),
                ("elevation", Real(1)),
                ("linewidth", Real(1)),
                ("glow", Real(1)),
                ("offwidth", Int),
                ("offheight", Int),
                ("realtime", Real(1)),
                ("ellipsoidinertia", Bool),
                ("bvactive", Bool),
            ],
        ),
        (
            "quality",
            &[
                ("shadowsize", Int),
                ("offsamples", Int),
                ("numslices", Int),
                ("numstacks", Int),
                ("numquads", Int),
            ],
        ),
        (
            "headlight",
            &[
                ("ambient", Real(3)),
                ("diffuse", Real(3)),
                ("specular", Real(3)),
                ("active", Int),
            ],
        ),
        (
            "map",
            &[
                ("stiffness", Real(1)),
                ("stiffnessrot", Real(1)),
                ("force", Real(1)),
                ("torque", Real(1)),
                ("alpha", Real(1)),
                ("fogstart", Real(1)),
                ("fogend", Real(1)),
                ("znear", Real(1)),
                ("zfar", Real(1)),
                ("haze", Real(1)),
                ("shadowclip", Real(1)),
                ("shadowscale", Real(1)),
                ("actuatortendon", Real(1)),
            ],
        ),
        (
            "scale",
            &[
                ("forcewidth", Real(1)),
                ("contactwidth", Real(1)),
                ("contactheight", Real(1)),
                ("connect", Real(1)),
                ("com", Real(1)),
                ("camera", Real(1)),
                ("light", Real(1)),
                ("selectpoint", Real(1)),
                ("jointlength", Real(1)),
                ("jointwidth", Real(1)),
                ("actuatorlength", Real(1)),
                ("actuatorwidth", Real(1)),
                ("framelength", Real(1)),
                ("framewidth", Real(1)),
                ("constraint", Real(1)),
                ("slidercrank", Real(1)),
                ("frustum", Real(1)),
            ],
        ),
        (
            "rgba",
            &[
                ("fog", Real(4)),
                ("haze", Real(4)),
                ("force", Real(4)),
                ("inertia", Real(4)),
                ("joint", Real(4)),
                ("actuator", Real(4)),
                ("actuatornegative", Real(4)),
                ("actuatorpositive", Real(4)),
                ("com", Real(4)),
                ("camera", Real(4)),
                ("light", Real(4)),
                ("selectpoint", Real(4)),
                ("connect", Real(4)),
                ("contactpoint", Real(4)),
                ("contactforce", Real(4)),
                ("contactfriction", Real(4)),
                ("contacttorque", Real(4)),
                ("contactgap", Real(4)),
                ("rangefinder", Real(4)),
                ("constraint", Real(4)),
                ("slidercrank", Real(4)),
                ("crankbroken", Real(4)),
                ("frustum", Real(4)),
                ("bv", Real(4)),
                ("bvactive", Real(4)),
            ],
        ),
    ]
};

/// A `<visual>` section read as MuJoCo 3.5.0's reader reads it
/// (`mjXReader::Visual`, `xml_native_reader.cc:3152-3283`): how a model is
/// drawn, which this crate does not draw (book L47's accepted-with-no-effect
/// kinds; registry `D-VISUAL`), each child's values read in MuJoCo's order,
/// types and counts ([`VISUAL`]) and dropped. A `realtime` not above 0 is
/// refused, and so is a `znear` not above 0, in MuJoCo's words, each where
/// MuJoCo checks it (a NaN passes both). The schema takes each child once per
/// section and any number of sections.
///
/// The section is read to its end whatever its children hold, so that the
/// document can be read on: its first fault, located by `locate_at` (a
/// reader position), is returned once its end is read (`Ok(Some(fault))`),
/// for the caller to name in MuJoCo's order of sections; `Err` is a fault
/// in the XML itself.
pub(super) fn parse_visual<R: BufRead>(
    reader: &mut Reader<R>,
    empty: bool,
    locate_at: &dyn Fn(u64) -> Location,
) -> Result<Option<MjcfError>> {
    if empty {
        return Ok(None);
    }
    let mut buf = Vec::new();
    let mut fault: Option<MjcfError> = None;
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                let tag = e.name().as_ref().to_vec();
                let child = String::from_utf8_lossy(&tag).into_owned();
                let read = match VISUAL.iter().find(|(name, _)| *name == child) {
                    Some((_, attributes)) => read_visual_child(e, &child, attributes).err(),
                    None => unread_child("mujoco/visual", &tag),
                };
                if let Some(error) = read
                    && fault.is_none()
                {
                    let at = locate_at(reader.buffer_position());
                    fault = Some(error.with_location_if_unknown(at));
                }
                skip_element(reader, &tag, child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"visual" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("visual")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(fault)
}

/// One `<visual>` child's attributes, read as [`parse_visual`] says.
fn read_visual_child(e: &BytesStart, child: &str, attributes: &[(&str, Visual)]) -> Result<()> {
    Attrs::read(e, &format!("mujoco/visual/{child}"), |a| {
        for &(name, how) in attributes {
            match how {
                Visual::Int => {
                    a.int(name)?;
                }
                Visual::Bool => {
                    a.boolean(name)?;
                }
                Visual::Real(count) => {
                    let Some(values) = a.vector(name)? else {
                        continue;
                    };
                    if values.len() != count {
                        return Err(a.wrong_count(name, ValueCount::Exactly(count), values.len()));
                    }
                    let message = match (child, name) {
                        ("global", "realtime") => "realtime must be greater than 0",
                        ("map", "znear") => "znear must be strictly positive",
                        _ => continue,
                    };
                    if values[0] <= 0.0 {
                        return Err(MjcfError::invalid_value(child, name, message));
                    }
                }
            }
        }
        Ok(())
    })
}

/// MuJoCo 3.5.0's words for a `memory` it cannot read.
const MEMORY_EXPECTED: &str = "unsigned integer with an optional suffix {K,M,G,T,P,E} is \
     expected in attribute 'memory' (or the size specified is too big)";

/// A `<size memory>` as MuJoCo 3.5.0's reader reads it
/// (`xml_native_reader.cc:1281-1365`): one word between spaces, which is
/// exactly `-1` (`Some(None)`: the default, nothing written), or an unsigned
/// integer as an `istream` reads one (a leading `+` taken, no `-`) with at
/// most one suffix letter `K` `M` `G` `T` `P` `E`, in either case, shifting
/// it by 10 to 60 bits (`Some(Some(bytes))`); `None` for anything else, or a
/// size past 64 bits (measured on each form: `1Z`, `abc`, `-5`, `-0`,
/// `1.5M`, `1MB`, `1 M`, `""`, `K`, `0x10`, `1e3` refused; `+1M`, ` 1M `,
/// `-1`, `1k`, `1024` read).
#[allow(clippy::option_option)] // the attribute's fault, its default, its size
fn memory_size(text: &str) -> Option<Option<u64>> {
    let mut words = text
        .split(super::attrs::is_c_space)
        .filter(|w| !w.is_empty());
    let word = words.next()?;
    if words.next().is_some() {
        return None;
    }
    if word == "-1" {
        return Some(None);
    }
    let unsigned = word.strip_prefix('+').unwrap_or(word);
    let digits = unsigned.len()
        - unsigned
            .trim_start_matches(|c: char| c.is_ascii_digit())
            .len();
    let (number, suffix) = unsigned.split_at(digits);
    let base: u64 = number.parse().ok()?;
    let shift = match suffix {
        "" => 0,
        "K" | "k" => 10,
        "M" | "m" => 20,
        "G" | "g" => 30,
        "T" | "t" => 40,
        "P" | "p" => 50,
        "E" | "e" => 60,
        _ => return None,
    };
    (base <= (u64::MAX << shift) >> shift).then_some(Some(base << shift))
}

/// An `<option>` element, read onto `option`: MuJoCo reads every `<option>`,
/// and the one `<flag>` it may hold, onto the same values, each setting only
/// what it writes (`xml_native_reader.cc`, the Option loop; a second `<flag>`
/// is a schema error, book L47's).
pub(super) fn parse_option<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    option: &mut MjcfOption,
    empty: bool,
) -> Result<()> {
    parse_option_attrs(start, option)?;
    if empty {
        return Ok(());
    }
    let mut buf = Vec::new();

    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                // Handle flag element
                if e.name().as_ref() == b"flag" {
                    parse_flag_attrs(e, &mut option.flag)?;
                } else if let Some(error) = unread_child("mujoco/option", e.name().as_ref()) {
                    return Err(error);
                }
                skip_element(reader, e.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"option" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("option")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }

    Ok(())
}

/// An `<option>`'s attributes, read onto `option`.
fn parse_option_attrs(e: &BytesStart, option: &mut MjcfOption) -> Result<()> {
    Attrs::read(e, "mujoco/option", |a| {
        // Core simulation
        if let Some(ts) = a.real("timestep")? {
            option.timestep = ts;
        }
        if let Some(integrator) = a.keyword("integrator", MjcfIntegrator::from_str)? {
            option.integrator = integrator;
        }

        // Solver configuration
        if let Some(solver) = a.keyword("solver", MjcfSolverType::from_str)? {
            option.solver = solver;
        }
        if let Some(iter) = a.int("iterations")? {
            option.iterations = iter.max(0) as usize;
        }
        if let Some(tol) = a.real("tolerance")? {
            option.tolerance = tol;
        }
        if let Some(ls_iter) = a.int("ls_iterations")? {
            option.ls_iterations = ls_iter.max(0) as usize;
        }
        if let Some(ls_tol) = a.real("ls_tolerance")? {
            option.ls_tolerance = ls_tol;
        }
        if let Some(noslip) = a.int("noslip_iterations")? {
            option.noslip_iterations = noslip.max(0) as usize;
        }
        if let Some(noslip_tol) = a.real("noslip_tolerance")? {
            option.noslip_tolerance = noslip_tol;
        }
        if let Some(ccd) = a.int("ccd_iterations")? {
            option.ccd_iterations = ccd.max(0) as usize;
        }
        if let Some(ccd_tol) = a.real("ccd_tolerance")? {
            option.ccd_tolerance = ccd_tol;
        }
        if let Some(sdf_iter) = a.int("sdf_iterations")? {
            option.sdf_iterations = sdf_iter.max(0) as usize;
        }
        if let Some(sdf_init) = a.int("sdf_initpoints")? {
            option.sdf_initpoints = sdf_init.max(0) as usize;
        }

        // Contact configuration
        if let Some(cone) = a.keyword("cone", MjcfConeType::from_str)? {
            option.cone = cone;
        }
        if let Some(jacobian) = a.keyword("jacobian", MjcfJacobianType::from_str)? {
            option.jacobian = jacobian;
        }
        if let Some(impratio) = a.real("impratio")? {
            option.impratio = impratio;
        }

        // Physics environment
        if let Some(grav) = a.vec3("gravity")? {
            option.gravity = grav;
        }
        if let Some(wind) = a.vec3("wind")? {
            option.wind = wind;
        }
        if let Some(magnetic) = a.vec3("magnetic")? {
            option.magnetic = magnetic;
        }
        if let Some(density) = a.real("density")? {
            option.density = density;
        }
        if let Some(viscosity) = a.real("viscosity")? {
            option.viscosity = viscosity;
        }

        // Overrides
        if let Some(o_margin) = a.real("o_margin")? {
            option.o_margin = o_margin;
        }
        // A later <option>'s prefix lies over an earlier one's values.
        if let Some(given) = a.prefix("o_solimp")? {
            option.o_solimp = Some(option.o_solimp.map_or(given, |was| given.over_prefix(&was)));
        }
        if let Some(given) = a.prefix("o_solref")? {
            option.o_solref = Some(option.o_solref.map_or(given, |was| given.over_prefix(&was)));
        }
        if let Some(given) = a.prefix("o_friction")? {
            option.o_friction = Some(
                option
                    .o_friction
                    .map_or(given, |was| given.over_prefix(&was)),
            );
        }

        // Sleep
        if let Some(st) = a.real("sleep_tolerance")? {
            option.sleep_tolerance = st;
        }

        // Per-group actuator disabling: up to 31 groups, each in 0..=30
        // (`xml_native_reader.cc` reads 31 with `exact = false` and refuses a
        // group outside that range).
        if let Some(groups) = a.int_vector("actuatorgroupdisable")? {
            if groups.len() > 31 {
                return Err(a.wrong_count(
                    "actuatorgroupdisable",
                    ValueCount::AtMost(31),
                    groups.len(),
                ));
            }
            for group in groups {
                let bit = u32::try_from(group)
                    .ok()
                    .filter(|bit| *bit <= 30)
                    .ok_or_else(|| {
                        MjcfError::invalid_value(
                            "option",
                            "actuatorgroupdisable",
                            format!("group {group} is not in 0..=30"),
                        )
                    })?;
                option.actuatorgroupdisable |= 1u32 << bit;
            }
        }

        Ok(())
    })
}

/// A `<compiler>`'s attributes, read onto `compiler`: MuJoCo reads every
/// `<compiler>` onto the same settings, each setting only what it writes.
/// A `<compiler>`: its attributes, then the `<lengthrange>` it may hold, onto
/// the same values, each setting only what it writes, so that a later
/// `<compiler>` lies over an earlier one as MuJoCo's reader reads them. Its
/// other children are skipped.
pub(super) fn parse_compiler<R: BufRead>(
    reader: &mut Reader<R>,
    start: &BytesStart,
    compiler: &mut MjcfCompiler,
    empty: bool,
) -> Result<()> {
    parse_compiler_attrs(start, compiler)?;
    if empty {
        return Ok(());
    }
    let mut buf = Vec::new();
    loop {
        match reader.read_event_into(&mut buf) {
            Ok(ref event @ (Event::Start(ref e) | Event::Empty(ref e))) => {
                let child_empty = matches!(event, Event::Empty(_));
                if e.name().as_ref() == b"lengthrange" {
                    parse_lengthrange_attrs(e, &mut compiler.lengthrange)?;
                } else if let Some(error) = unread_child("mujoco/compiler", e.name().as_ref()) {
                    return Err(error);
                }
                skip_element(reader, e.name().as_ref(), child_empty)?;
            }
            Ok(Event::End(ref e)) if e.name().as_ref() == b"compiler" => break,
            Ok(Event::Eof) => return Err(MjcfError::eof_in("compiler")),
            Ok(_) => {}
            Err(e) => return Err(MjcfError::xml(e)),
        }
        buf.clear();
    }
    Ok(())
}

/// A `<lengthrange>`'s ten attributes, as MuJoCo's reader reads them
/// (`xml_native_reader.cc:1154-1176`): `mode` from `none`, `muscle`,
/// `muscleuser` or `all`, the two flags each `false` or `true`, and one
/// number for each of the rest.
fn parse_lengthrange_attrs(e: &BytesStart, opt: &mut LengthRangeOpt) -> Result<()> {
    Attrs::read(e, "mujoco/compiler/lengthrange", |a| {
        if let Some(mode) = a.keyword("mode", |s| match s {
            "none" => Some(LengthRangeMode::None),
            "muscle" => Some(LengthRangeMode::Muscle),
            "muscleuser" => Some(LengthRangeMode::MuscleUser),
            "all" => Some(LengthRangeMode::All),
            _ => None,
        })? {
            opt.mode = mode;
        }
        for (name, flag) in [
            ("useexisting", &mut opt.useexisting),
            ("uselimit", &mut opt.uselimit),
        ] {
            if let Some(value) = a.boolean(name)? {
                *flag = value;
            }
        }
        for (name, value) in [
            ("accel", &mut opt.accel),
            ("maxforce", &mut opt.maxforce),
            ("timeconst", &mut opt.timeconst),
            ("timestep", &mut opt.timestep),
            ("inttotal", &mut opt.inttotal),
            ("interval", &mut opt.interval),
            ("tolrange", &mut opt.tolrange),
        ] {
            if let Some(x) = a.real(name)? {
                *value = x;
            }
        }
        Ok(())
    })
}

/// A `<compiler>`'s attributes, read onto `compiler`.
fn parse_compiler_attrs(e: &BytesStart, compiler: &mut MjcfCompiler) -> Result<()> {
    Attrs::read(e, "mujoco/compiler", |a| {
        // A1. angle — angular unit
        if let Some(angle) = a.keyword("angle", keywords::angle)? {
            compiler.angle = angle;
        }

        // A2. eulerseq — Euler rotation sequence: its length checked as
        // MuJoCo 3.5.0's reader checks it, in bytes
        // (`xml_native_reader.cc:1118-1122`); its letters where an euler is
        // resolved (`builder::orientation`; ledger L500).
        if let Some(seq) = a.text("eulerseq") {
            if seq.len() != 3 {
                return Err(MjcfError::invalid_value(
                    "compiler",
                    "eulerseq",
                    "euler format must have length 3",
                ));
            }
            seq.clone_into(&mut compiler.eulerseq);
        }

        // A3. assetdir / meshdir / texturedir — asset path resolution. MuJoCo
        // writes assetdir into meshdir and texturedir as it reads it, then reads
        // meshdir and texturedir over it (`xml_native_reader.cc`, Compiler), so a
        // later <compiler>'s assetdir lies over an earlier one's meshdir.
        if let Some(assetdir) = a.string("assetdir") {
            compiler.meshdir = Some(assetdir.clone());
            compiler.texturedir = Some(assetdir.clone());
            compiler.assetdir = Some(assetdir);
        }
        if let Some(meshdir) = a.string("meshdir") {
            compiler.meshdir = Some(meshdir);
        }
        if let Some(texturedir) = a.string("texturedir") {
            compiler.texturedir = Some(texturedir);
        }

        // A4. autolimits
        if let Some(autolimits) = a.boolean("autolimits")? {
            compiler.autolimits = autolimits;
        }

        // A5. inertiafromgeom
        if let Some(ifg) = a.keyword("inertiafromgeom", keywords::inertia_from_geom)? {
            compiler.inertiafromgeom = ifg;
        }
        // Exactly two integers, as MuJoCo's reader takes them (measured: one is
        // "not enough data", three "too much data", a fraction a bad format); a
        // range whose first end is above its second selects no geom.
        if let Some(range) = a.int_array::<2>("inertiagrouprange")? {
            compiler.inertiagrouprange = range;
        }

        // A6. boundmass / boundinertia
        if let Some(bm) = a.real("boundmass")? {
            compiler.boundmass = bm;
        }
        if let Some(bi) = a.real("boundinertia")? {
            compiler.boundinertia = bi;
        }

        // A7. balanceinertia
        if let Some(balance) = a.boolean("balanceinertia")? {
            compiler.balanceinertia = balance;
        }

        // A8. settotalmass
        if let Some(stm) = a.real("settotalmass")? {
            compiler.settotalmass = stm;
        }

        // A9. strippath
        if let Some(sp) = a.boolean("strippath")? {
            compiler.strippath = sp;
        }

        // A10. discardvisual
        if let Some(dv) = a.boolean("discardvisual")? {
            compiler.discardvisual = dv;
        }

        // A11. fusestatic
        if let Some(fs) = a.boolean("fusestatic")? {
            compiler.fusestatic = fs;
        }

        // A12. coordinate (deprecated — reject "global")
        if a.keyword("coordinate", keywords::coordinate_is_global)? == Some(true) {
            return Err(MjcfError::invalid_value(
                "compiler",
                "coordinate",
                "coordinate='global' was removed in MuJoCo 2.3.4",
            ));
        }

        if let Some(fitaabb) = a.boolean("fitaabb")? {
            compiler.fitaabb = fitaabb;
        }
        // Deferred attributes (stored but no behavior yet)
        if let Some(usethread) = a.boolean("usethread")? {
            compiler.usethread = usethread;
        }
        if let Some(alignfree) = a.boolean("alignfree")? {
            compiler.alignfree = alignfree;
        }
        // Whether MuJoCo writes the inertia it computes when it saves a
        // model, which this crate does not save: no effect; its keyword read
        // as MuJoCo's reader reads it, last (`xml_native_reader.cc:1150`;
        // ledger L315).
        a.boolean("saveinertial")?;

        Ok(())
    })
}

/// A `<flag>`'s attributes, read onto `flag`: each flag it does not write
/// keeps its value.
pub(super) fn parse_flag_attrs(e: &BytesStart, flag: &mut MjcfFlag) -> Result<()> {
    Attrs::read(e, "mujoco/option/flag", |a| {
        // Each flag is MuJoCo's `enable_map` keyword: exactly `disable` or
        // `enable`.
        let parse_flag = |name: &str, current: bool| -> Result<bool> {
            Ok(a.keyword(name, |s| match s {
                "disable" => Some(false),
                "enable" => Some(true),
                _ => None,
            })?
            .unwrap_or(current))
        };

        // Disable flags (true = enabled, false = disabled)
        flag.constraint = parse_flag("constraint", flag.constraint)?;
        flag.equality = parse_flag("equality", flag.equality)?;
        flag.frictionloss = parse_flag("frictionloss", flag.frictionloss)?;
        flag.limit = parse_flag("limit", flag.limit)?;
        flag.contact = parse_flag("contact", flag.contact)?;
        // MuJoCo 3.3.6+ split `passive` into independent `spring` + `damper`.
        flag.spring = parse_flag("spring", flag.spring)?;
        flag.damper = parse_flag("damper", flag.damper)?;
        flag.gravity = parse_flag("gravity", flag.gravity)?;
        flag.clampctrl = parse_flag("clampctrl", flag.clampctrl)?;
        flag.warmstart = parse_flag("warmstart", flag.warmstart)?;
        flag.filterparent = parse_flag("filterparent", flag.filterparent)?;
        flag.actuation = parse_flag("actuation", flag.actuation)?;
        flag.refsafe = parse_flag("refsafe", flag.refsafe)?;
        flag.sensor = parse_flag("sensor", flag.sensor)?;
        flag.midphase = parse_flag("midphase", flag.midphase)?;
        flag.nativeccd = parse_flag("nativeccd", flag.nativeccd)?;
        flag.eulerdamp = parse_flag("eulerdamp", flag.eulerdamp)?;
        flag.autoreset = parse_flag("autoreset", flag.autoreset)?;
        flag.island = parse_flag("island", flag.island)?;
        // Enable flags (false = disabled, true = enabled)
        flag.override_contacts = parse_flag("override", flag.override_contacts)?;
        flag.energy = parse_flag("energy", flag.energy)?;
        flag.fwdinv = parse_flag("fwdinv", flag.fwdinv)?;
        flag.invdiscrete = parse_flag("invdiscrete", flag.invdiscrete)?;
        flag.multiccd = parse_flag("multiccd", flag.multiccd)?;
        flag.sleep = parse_flag("sleep", flag.sleep)?;

        Ok(())
    })
}
