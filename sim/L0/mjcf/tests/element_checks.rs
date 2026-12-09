//! The checks MuJoCo 3.5.0's reader and compiler make on one element that
//! Rigid-loading RL-12c2 brings here (ledger L470, L477, L481, L486): an
//! actuator's transmission as the reader checks it (its targets' count, a
//! slider-crank's `cranklength` and `slidersite`, a site's `refsite`), in its
//! order — after the values it reads before the targets, before the rest, and
//! before a fault in a section it reads after the actuators — and a
//! slider-crank's base site and crank length as the compiler resolves them; a
//! frame sensor's `reftype` without a `refname`, its reference's unknown
//! name, and a reference of a type MuJoCo knows that is not a frame's; a
//! spatial tendon's path as `mjCTendon::Compile` checks it, in its order and
//! words, and a tendon's faults in its order: one tendon's all (its user
//! data, its path, its range, a spring length its class gives) before the
//! next's, and before an actuator's or a sensor's. And two rows stricter
//! than MuJoCo, which loads each: an unknown `reftype`
//! (`D-SENSOR-UNKNOWN-REFTYPE`) and a pulley of divisor 0
//! (`D-TENDON-PULLEY-DIVISOR-ZERO`). Each document measured on MuJoCo 3.5.0,
//! by path, in its own process (RL-12c2's start set, 2026-12-05; six
//! documents added after its hand mutants, four of its generated set and two
//! orders; and C3's: twelve orders, a flex, a skin and a plugin instance,
//! and the 41 of [`REFTYPES`]; and C4's: nineteen of a tendon's faults beside
//! another or alone, from its review's first round; and C5's: twenty-three of
//! an actuator's transmission fault or refsite beside another fault, from
//! the same round; and C6's: thirty-seven — an empty side site, refsite,
//! slider site, crank site or target as MuJoCo takes it, a slider-crank's
//! faults in its words and order, a path's faults in a second tendon and
//! before its references, an equality of each kind named as a reference, the
//! stricter rows' first and their order — and a model built in code, its
//! document measured, its checks read from MuJoCo's compiler; and C7's:
//! thirty-one from the fix-diff pass — an empty target beside a refsite or
//! before a later actuator's fault, a transmission fault before a later fault
//! MuJoCo's reader does not make, and branches no test reached; and C8's:
//! four of a tendon's fault before an actuator's empty target, from the
//! same pass's documents).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{MjcfActuator, load_model, model_from_mjcf, parse_mjcf_str};

/// `(what, document, MuJoCo 3.5.0's reason, this crate's error)`: MuJoCo
/// refuses each, and this crate names the same fault in its words.
const REFUSED: &[(&str, &str, &str, &str)] = &[
    (
        "joint and tendon",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general joint="h" tendon="t"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "jointinparent and body",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general jointinparent="h" body="b"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "cranksite and site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general cranksite="s0" slidersite="s1" site="s2"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "tendon cranklength",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general tendon="t" cranklength="0.1"/></actuator><sensor></sensor></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > general)",
    ),
    (
        "body refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general body="c" refsite="s0"/></actuator><sensor></sensor></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "no target cranklength",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general cranklength="0.1"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "no target refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general refsite="s0"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "two targets and cranklength",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" site="s0" cranklength="0.1"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "cranklength and refsite joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" cranklength="0.1" refsite="s0"/></actuator><sensor></sensor></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > general)",
    ),
    (
        "jointinparent refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general jointinparent="h" refsite="s0"/></actuator><sensor></sensor></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "second actuator refsite after first ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h"/><general joint="h" refsite="s0"/></actuator><sensor></sensor></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "refsite unknown on joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" refsite="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "reftype no refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="site"/></sensor></mujoco>"#,
        "required attribute missing: 'refname'",
        "required attribute missing: 'refname' on <sensor> (sensor #0)",
    ),
    (
        "refname no reftype",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><sensor><framepos objtype="site" objname="s0" refname="s1"/></sensor></mujoco>"#,
        "refname 's1' given but reftype is missing",
        "invalid refname on <sensor>: refname 's1' given but reftype is missing (sensor #0)",
    ),
    (
        "general joint cranklength",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><actuator><general joint="h" cranklength="0.1"/></actuator></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > general)",
    ),
    (
        "general joint refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><actuator><general joint="h" refsite="s0"/></actuator></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "general joint slidersite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><actuator><general joint="h" slidersite="s0"/></actuator></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > general)",
    ),
    (
        "framequat reftype no refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framequat objtype="site" objname="s0" reftype="body"/></sensor></mujoco>"#,
        "required attribute missing: 'refname'",
        "required attribute missing: 'refname' on <sensor> (sensor #0)",
    ),
    (
        "framexaxis reftype no refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framexaxis objtype="site" objname="s0" reftype="geom"/></sensor></mujoco>"#,
        "required attribute missing: 'refname'",
        "required attribute missing: 'refname' on <sensor> (sensor #0)",
    ),
    (
        "reftype unknown missing refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><frameangvel objtype="site" objname="s0" reftype="nonsense"/></sensor></mujoco>"#,
        "required attribute missing: 'refname'",
        "required attribute missing: 'refname' on <sensor> (sensor #0)",
    ),
    (
        "unknown reftype and later tendon fault",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/></spatial></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="s1"/></sensor></mujoco>"#,
        "tendon 't' (id = 0): site 0 is repeated",
        "tendon 't' (id = 0): site 0 is repeated (tendon 't')",
    ),
    (
        "no reftype no refname objname missing",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" reftype="body"/></sensor></mujoco>"#,
        "required attribute missing: 'objname'",
        "required attribute missing: 'objname' on <sensor> (sensor #0)",
    ),
    (
        "site repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): site 0 is repeated",
        "tendon 't' (id = 0): site 0 is repeated (tendon 't')",
    ),
    (
        "site next to pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><pulley divisor="2"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): site 0 needs a neighbor that is not a pulley",
        "tendon 't' (id = 0): site 0 needs a neighbor that is not a pulley (tendon 't')",
    ),
    (
        "ends with pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="2"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): path ends with pulley",
        "tendon 't' (id = 0): path ends with pulley (tendon 't')",
    ),
    (
        "consecutive pulleys",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="2"/><pulley divisor="2"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): consecutive pulleys (pos 3)",
        "tendon 't' (id = 0): consecutive pulleys (pos 3) (tendon 't')",
    ),
    (
        "geom first",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><geom geom="g"/><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): geom at pos 0 not bracketed by sites",
        "tendon 't' (id = 0): geom at pos 0 not bracketed by sites (tendon 't')",
    ),
    (
        "geom last",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><geom geom="g"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): geom at pos 2 not bracketed by sites",
        "tendon 't' (id = 0): geom at pos 2 not bracketed by sites (tendon 't')",
    ),
    (
        "geom then pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="g"/><pulley divisor="2"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): geom at pos 1 not bracketed by sites",
        "tendon 't' (id = 0): geom at pos 1 not bracketed by sites (tendon 't')",
    ),
    (
        "pulley then geom",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="2"/><geom geom="g"/><site site="s2"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): geom at pos 3 not bracketed by sites",
        "tendon 't' (id = 0): geom at pos 3 not bracketed by sites (tendon 't')",
    ),
    (
        "one site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "empty",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): path cannot be empty",
        "tendon 't' (id = 0): path cannot be empty (tendon 't')",
    ),
    (
        "zero width",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t" width="0"><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0) must have positive width",
        "tendon 't' (id = 0) must have positive width (tendon 't')",
    ),
    (
        "geom wrap armature",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t" armature="0.1"><site site="s0"/><geom geom="g"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): geom wrapping not supported by tendon armature",
        "tendon 't' (id = 0): geom wrapping not supported by tendon armature (tendon 't')",
    ),
    (
        "negative armature",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t" armature="-0.1"><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): tendon armature cannot be negative",
        "tendon 't' (id = 0): tendon armature cannot be negative (tendon 't')",
    ),
    (
        "repeated and ends pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/><pulley divisor="2"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): site 0 is repeated",
        "tendon 't' (id = 0): site 0 is repeated (tendon 't')",
    ),
    (
        "one site and pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><pulley divisor="2"/></spatial></tendon></mujoco>"#,
        "tendon 't' (id = 0): site 0 needs a neighbor that is not a pulley",
        "tendon 't' (id = 0): site 0 needs a neighbor that is not a pulley (tendon 't')",
    ),
    (
        "pulley divisor negative",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="-1"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
        "pulley has negative divisor in tendon 0, wrap 2",
        "pulley has negative divisor in tendon 0, wrap 2 (tendon 't')",
    ),
    (
        "second tendon negative divisor",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="a"><site site="s0"/><site site="s1"/></spatial><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="-1"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "pulley has negative divisor in tendon 1, wrap 2",
        "pulley has negative divisor in tendon 1, wrap 2 (tendon 't')",
    ),
    (
        "box geom wrap",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="gb"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "geom 'gb' in tendon 0, wrap 1 is not sphere or cylinder",
        "geom 'gb' in tendon 0, wrap 1 is not sphere or cylinder (tendon 't')",
    ),
    (
        "unknown site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="nosuch"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "site 'nosuch' not found in wrap 1",
        "site 'nosuch' not found in wrap 1 (tendon 't')",
    ),
    (
        "unknown geom",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="nosuch"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "geom 'nosuch' not found in tendon 0, wrap 1",
        "geom 'nosuch' not found in tendon 0, wrap 1 (tendon 't')",
    ),
    (
        "unknown sidesite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="g" sidesite="nosuch"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "side site 'nosuch' not found in tendon 0, wrap 1",
        "side site 'nosuch' not found in tendon 0, wrap 1 (tendon 't')",
    ),
    (
        "width zero and repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" width="0"><site site="s0"/><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0) must have positive width",
        "tendon 't' (id = 0) must have positive width (tendon 't')",
    ),
    (
        "unknown site and repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/><site site="nosuch"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "site 'nosuch' not found in wrap 2",
        "site 'nosuch' not found in wrap 2 (tendon 't')",
    ),
    (
        "negative divisor and repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/><pulley divisor="-1"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "pulley has negative divisor in tendon 0, wrap 2",
        "pulley has negative divisor in tendon 0, wrap 2 (tendon 't')",
    ),
    (
        "unnamed tendon repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial><site site="s0"/><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon '' (id = 0): site 0 is repeated",
        "tendon '' (id = 0): site 0 is repeated (tendon #0)",
    ),
    (
        "second tendon repeated",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="a"><site site="s0"/><site site="s1"/></spatial><spatial name="t"><site site="s1"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 1): site 0 is repeated",
        "tendon 't' (id = 1): site 0 is repeated (tendon 't')",
    ),
    (
        "a crank length of 0",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="fx"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general cranksite="s0" slidersite="s2"/></actuator><sensor></sensor><keyframe><key qpos="0 0 0 0 0"/></keyframe></mujoco>"#,
        "crank length must be positive in actuator '' (id = 0)",
        "crank length must be positive in actuator '' (id = 0) (actuator #0)",
    ),
    (
        "no target beside an unknown refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="fx"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general refsite="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "a cylinder's missing side site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="fx"><site site="s0"/><site site="s1"/></spatial><spatial name="t0"><site site="s3"/><geom geom="gc" sidesite="nosuch"/><pulley divisor="0"/></spatial><spatial name="t1"><site site="s2"/><geom geom="nosuch" sidesite="s2"/><pulley divisor="-1"/><site site="nosuch"/><geom geom="gb"/><geom geom="g"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "unknown wrap type in tendon 1, wrap 1",
        "unknown wrap type in tendon 1, wrap 1 (tendon 't0')",
    ),
    (
        "a path of only pulleys",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t0"><pulley divisor="0"/><pulley divisor="0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't0' (id = 0): no attached reference found",
        "tendon 't0' (id = 0): no attached reference found (tendon 't0')",
    ),
    (
        "divisor zero and lengthrange",
        r#"<mujoco model="m"><option timestep="0.002"/><worldbody><site name="s0" pos="0 0 1"/><site name="s2" pos="0 0.1 1"/><site name="s3" pos="0 0.2 1"/><body name="arm" pos="0 0 1"><joint name="h" type="hinge" axis="0 1 0" limited="true" range="-30 60"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03" mass="1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator><muscle tendon="t"/></actuator></mujoco>"#,
        "Invalid lengthrange (0, 0) in actuator 0",
        "Invalid lengthrange (0, 0) in actuator 0",
    ),
    (
        "a joint as a reference, then a keyframe's size",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="joint" refname="h"/></sensor><keyframe><key qpos="0 0 0"/></keyframe></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a tendon's width, then a joint as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial width="0"><site site="s0"/><site site="s1"/></spatial></tendon><sensor><framepos objtype="site" objname="s0" reftype="joint" refname="h"/></sensor></mujoco>"#,
        "tendon '' (id = 0) must have positive width",
        "tendon '' (id = 0) must have positive width (tendon #0)",
    ),
    (
        "an actuator's crank length, then a joint as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><actuator><general cranksite="s0" slidersite="s1" cranklength="0"/></actuator><sensor><framepos objtype="site" objname="s0" reftype="joint" refname="h"/></sensor></mujoco>"#,
        "crank length must be positive in actuator '' (id = 0)",
        "crank length must be positive in actuator '' (id = 0) (actuator #0)",
    ),
    (
        "an unknown reftype, then a joint as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="h"/><framepos objtype="site" objname="s0" reftype="joint" refname="h"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #1)",
    ),
    (
        "a joint as a reference, then an unknown reftype",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="joint" refname="h"/><framepos objtype="site" objname="s0" reftype="zzz" refname="h"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a light that is not there, then a keyframe's size",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="light" refname="nosuch"/></sensor><keyframe><key qpos="0 0 0"/></keyframe></mujoco>"#,
        "unrecognized name 'nosuch' of object",
        "unrecognized name 'nosuch' of object (sensor #0)",
    ),
    (
        "a tendon of one site, then a joint as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial><site site="s0"/></spatial></tendon><sensor><framepos objtype="site" objname="s0" reftype="joint" refname="h"/></sensor></mujoco>"#,
        "tendon '' (id = 0): spatial path must contain at least two objects",
        "tendon '' (id = 0): spatial path must contain at least two objects (tendon #0)",
    ),
    (
        "a tendon's width, then a sensor's unknown object",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial width="0"><site site="s0"/><site site="s1"/></spatial></tendon><sensor><framepos objtype="site" objname="nosuch"/></sensor></mujoco>"#,
        "tendon '' (id = 0) must have positive width",
        "tendon '' (id = 0) must have positive width (tendon #0)",
    ),
    (
        "a tendon's width, then a sensor's unknown reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial width="0"><site site="s0"/><site site="s1"/></spatial></tendon><sensor><framepos objtype="site" objname="s0" reftype="body" refname="nosuch"/></sensor></mujoco>"#,
        "tendon '' (id = 0) must have positive width",
        "tendon '' (id = 0) must have positive width (tendon #0)",
    ),
    (
        "a tendon's range, then a sensor's unknown object",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial limited="true" range="1 0"><site site="s0"/><site site="s1"/></spatial></tendon><sensor><framepos objtype="site" objname="nosuch"/></sensor></mujoco>"#,
        "invalid limits in tendon",
        "invalid range on <tendon>: invalid limits in tendon (tendon #0)",
    ),
    (
        "a flex as a reference",
        r#"<mujoco><asset><texture name="tx" type="2d" builtin="checker" width="8" height="8"/><material name="mt"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><hfield name="hf" nrow="2" ncol="2" size="1 1 1 1"/></asset><custom><numeric name="nu" data="1"/><text name="te" data="x"/><tuple name="tu"><element objtype="body" objname="b"/></tuple></custom><worldbody><light name="li"/><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body><body name="c" pos="1 0 0"><joint name="h2" type="hinge"/><geom name="g2" size=".1"/></body></worldbody><deformable><flex name="fl" dim="1" body="b c" vertex="0 0 0 0 0 0" element="0 1"/></deformable><contact><pair name="pa" geom1="g" geom2="g2"/><exclude name="ex" body1="b" body2="c"/></contact><equality><joint name="eq" joint1="h" joint2="h2"/></equality><tendon><fixed name="tn"><joint joint="h" coef="1"/></fixed></tendon><actuator><motor name="ac" joint="h"/></actuator><sensor><framepos name="se" objtype="site" objname="s0" reftype="flex" refname="fl"/><jointpos name="later" joint="h"/></sensor><keyframe><key name="ky"/></keyframe></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "a tendon's width, then an actuator with no target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial width="0"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general/></actuator></mujoco>"#,
        "tendon '' (id = 0) must have positive width",
        "tendon '' (id = 0) must have positive width (tendon #0)",
    ),
    (
        "a tendon of one site, then a slider-crank with no base site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body></worldbody><tendon><spatial><site site="s0"/></spatial></tendon><actuator><general cranksite="s0" cranklength="1"/></actuator></mujoco>"#,
        "tendon '' (id = 0): spatial path must contain at least two objects",
        "tendon '' (id = 0): spatial path must contain at least two objects (tendon #0)",
    ),
    (
        "a plugin instance as a reference",
        r#"<mujoco><extension><plugin plugin="mujoco.pid"><instance name="pl"><config key="kp" value="1"/></instance></plugin></extension><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="plugin" refname="pl"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a skin as a reference",
        r#"<mujoco><asset><texture name="tx" type="2d" builtin="checker" width="8" height="8"/><material name="mt"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><hfield name="hf" nrow="2" ncol="2" size="1 1 1 1"/></asset><custom><numeric name="nu" data="1"/><text name="te" data="x"/><tuple name="tu"><element objtype="body" objname="b"/></tuple></custom><worldbody><light name="li"/><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body><body name="c" pos="1 0 0"><joint name="h2" type="hinge"/><geom name="g2" size=".1"/></body></worldbody><deformable><skin name="sk" vertex="0 0 0 1 0 0 0 1 0" face="0 1 2"><bone body="b" bindpos="0 0 0" bindquat="1 0 0 0" vertid="0 1 2" vertweight="1 1 1"/></skin></deformable><contact><pair name="pa" geom1="g" geom2="g2"/><exclude name="ex" body1="b" body2="c"/></contact><equality><joint name="eq" joint1="h" joint2="h2"/></equality><tendon><fixed name="tn"><joint joint="h" coef="1"/></fixed></tendon><actuator><motor name="ac" joint="h"/></actuator><sensor><framepos name="se" objtype="site" objname="s0" reftype="skin" refname="sk"/><jointpos name="later" joint="h"/></sensor><keyframe><key name="ky"/></keyframe></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "a tendon of one site and a backwards range",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" limited="true" range="1 0"><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon of one site, then a later tendon's backwards range",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial><spatial name="u" limited="true" range="1 0"><site site="s0"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon's unknown site, then a later fixed tendon's backwards range",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="nosuch"/></spatial><fixed name="u" limited="true" range="1 0"><joint joint="h" coef="1"/></fixed></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "site 'nosuch' not found in wrap 1",
        "site 'nosuch' not found in wrap 1 (tendon 't')",
    ),
    (
        "a tendon of one site and a negative frictionloss",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" frictionloss="-1"><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon of one site, then an actuator's user data",
        r#"<mujoco><size nuser_actuator="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial></tendon><actuator><motor joint="h" user="1 2"/></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon of one site, then a later tendon's user data",
        r#"<mujoco><size nuser_tendon="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial><spatial name="u" user="1 2"><site site="s0"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon's unknown site, then an actuator's user data",
        r#"<mujoco><size nuser_actuator="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="nosuch"/></spatial></tendon><actuator><motor joint="h" user="1 2"/></actuator><sensor></sensor></mujoco>"#,
        "site 'nosuch' not found in wrap 1",
        "site 'nosuch' not found in wrap 1 (tendon 't')",
    ),
    (
        "a tendon's width, then a sensor's user data",
        r#"<mujoco><size nuser_sensor="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" width="0"><site site="s0"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor><jointpos joint="h" user="1 2"/></sensor></mujoco>"#,
        "tendon 't' (id = 0) must have positive width",
        "tendon 't' (id = 0) must have positive width (tendon 't')",
    ),
    (
        "a tendon's repeated site, then a sensor's user data",
        r#"<mujoco><size nuser_sensor="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s0"/></spatial></tendon><actuator></actuator><sensor><jointpos joint="h" user="1 2"/></sensor></mujoco>"#,
        "tendon 't' (id = 0): site 0 is repeated",
        "tendon 't' (id = 0): site 0 is repeated (tendon 't')",
    ),
    (
        "a tendon of one site, then a later fixed tendon's unknown joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial><fixed name="u"><joint joint="nosuch" coef="1"/></fixed></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon of one site, then a later fixed tendon with no joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial><fixed name="u"></fixed></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a tendon's backwards range and its class's backwards spring length",
        r#"<mujoco><default><tendon springlength="2 1"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" limited="true" range="1 0"><site site="s0"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "invalid limits in tendon",
        "invalid range on <tendon>: invalid limits in tendon (tendon 't')",
    ),
    (
        "a fixed tendon with no joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><fixed name="u"></fixed></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 'u' (id = 0): path cannot be empty",
        "tendon 'u' (id = 0): path cannot be empty (tendon 'u')",
    ),
    (
        "a class's backwards spring length, then a later tendon of one site",
        r#"<mujoco><default><default class="k"><tendon springlength="2 1"/></default></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" class="k"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "invalid springlength in tendon",
        "invalid springlength on <tendon>: invalid springlength in tendon (tendon 't')",
    ),
    (
        "a fixed tendon's backwards range, then an actuator's user data",
        r#"<mujoco><size nuser_actuator="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><fixed name="u" limited="true" range="1 0"><joint joint="h" coef="1"/></fixed></tendon><actuator><motor joint="h" user="1 2"/></actuator><sensor></sensor></mujoco>"#,
        "invalid limits in tendon",
        "invalid range on <tendon>: invalid limits in tendon (tendon 'u')",
    ),
    (
        "a tendon of one site, then a sensor's unknown object",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/></spatial></tendon><actuator></actuator><sensor><framepos objtype="site" objname="nosuch"/></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "an actuator's two targets, then a custom numeric's size",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><custom><numeric name="n" size="-1"/></custom></mujoco>"#,
        "custom field size must be between 1 and 500",
        "invalid size on <numeric>: custom field size must be between 1 and 500 (line 1: custom > numeric 'n')",
    ),
    (
        "an actuator's two targets, then a sensor's noise that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><sensor><jointpos joint="h" noise="x"/></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "an actuator's two targets, then a keyframe's qpos that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><keyframe><key qpos="x"/></keyframe></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "an actuator's two targets, then a later actuator's ctrlrange that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/><general joint="h2" ctrlrange="x"/></actuator></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "an actuator's two targets, then a tendon's unknown class",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><tendon><fixed class="nosuch" name="u"><joint joint="h" coef="1"/></fixed></tendon></mujoco>"#,
        "unknown default class name 'nosuch'",
        "unknown default class name 'nosuch' (line 1: tendon > fixed 'u')",
    ),
    (
        "two targets and a gainprm that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" body="c" gainprm="a"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "a refsite beside a joint and an unknown dyntype",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" refsite="s0" dyntype="bogus"/></actuator><sensor></sensor></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > general)",
    ),
    (
        "a position's two targets and a kv that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><position joint="h" site="s0" kv="x"/></actuator></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > position)",
    ),
    (
        "a crank length beside a joint and a kp that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><position joint="h" cranklength="1" kp="x"/></actuator><sensor></sensor></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > position)",
    ),
    (
        "two targets and a crank length that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" body="c" cranklength="x"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "two targets and user data that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" body="c" user="x"/></actuator><sensor></sensor></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > general)",
    ),
    (
        "two targets and an unknown class",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general class="nosuch" joint="h" body="c"/></actuator></mujoco>"#,
        "unknown default class name 'nosuch'",
        "unknown default class name 'nosuch' (line 1: actuator > general)",
    ),
    (
        "an empty slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="s0" slidersite="" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "missing base site for slider-crank '' (id = 0)",
        "missing base site for slider-crank '' (id = 0) (actuator #0)",
    ),
    (
        "an empty crank site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="" slidersite="s1" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty joint target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general joint=""/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty site target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general site=""/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty tendon target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general tendon=""/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty body target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general body=""/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty jointinparent target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general jointinparent=""/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an unknown crank site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="nosuch" slidersite="s1" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "transmission target 'nosuch' not found in actuator 0",
        "transmission target 'nosuch' not found in actuator 0 (actuator #0)",
    ),
    (
        "an empty crank site and slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="" slidersite="" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty side site, then a negative divisor",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><geom geom="g" sidesite=""/><site site="s1"/><pulley divisor="-1"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "pulley has negative divisor in tendon 0, wrap 3",
        "pulley has negative divisor in tendon 0, wrap 3 (tendon 't')",
    ),
    (
        "a named third actuator's unknown slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><motor joint="h"/><motor joint="h2"/><general name="sc" cranksite="s0" slidersite="nosuch" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "base site 'nosuch' not found for actuator 2",
        "base site 'nosuch' not found for actuator 2 (actuator 'sc')",
    ),
    (
        "an unnamed second actuator's slider-crank with no base site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><motor joint="h"/><general cranksite="s0" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "missing base site for slider-crank '' (id = 1)",
        "missing base site for slider-crank '' (id = 1) (actuator #1)",
    ),
    (
        "a named second actuator's crank length of 0",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><motor joint="h"/><general name="sc" cranksite="s0" slidersite="s1" cranklength="0"/></actuator><sensor></sensor></mujoco>"#,
        "crank length must be positive in actuator 'sc' (id = 1)",
        "crank length must be positive in actuator 'sc' (id = 1) (actuator 'sc')",
    ),
    (
        "a crank length of 0 and an unknown slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="s0" slidersite="nosuch" cranklength="0"/></actuator><sensor></sensor></mujoco>"#,
        "base site 'nosuch' not found for actuator 0",
        "base site 'nosuch' not found for actuator 0 (actuator #0)",
    ),
    (
        "an unknown crank site and a crank length of 0",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="nosuch" slidersite="s1" cranklength="0"/></actuator><sensor></sensor></mujoco>"#,
        "crank length must be positive in actuator '' (id = 0)",
        "crank length must be positive in actuator '' (id = 0) (actuator #0)",
    ),
    (
        "an unknown crank site and an unknown slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general cranksite="nosuch" slidersite="nosuch2" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "base site 'nosuch2' not found for actuator 0",
        "base site 'nosuch2' not found for actuator 0 (actuator #0)",
    ),
    (
        "a width of 0 and an unknown site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t" width="0"><site site="s0"/><site site="nosuch"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0) must have positive width",
        "tendon 't' (id = 0) must have positive width (tendon 't')",
    ),
    (
        "a path of one unknown site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="nosuch"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): spatial path must contain at least two objects",
        "tendon 't' (id = 0): spatial path must contain at least two objects (tendon 't')",
    ),
    (
        "a second tendon's unknown geom",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><geom geom="nosuch"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "geom 'nosuch' not found in tendon 1, wrap 1",
        "geom 'nosuch' not found in tendon 1, wrap 1 (tendon 'u')",
    ),
    (
        "a second tendon's box",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><geom geom="gb"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "geom 'gb' in tendon 1, wrap 1 is not sphere or cylinder",
        "geom 'gb' in tendon 1, wrap 1 is not sphere or cylinder (tendon 'u')",
    ),
    (
        "a second tendon's sphere with an unknown side site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><geom geom="g" sidesite="nosuch"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "side site 'nosuch' not found in tendon 1, wrap 1",
        "side site 'nosuch' not found in tendon 1, wrap 1 (tendon 'u')",
    ),
    (
        "a second tendon's negative divisor",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><site site="s1"/><pulley divisor="-1"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "pulley has negative divisor in tendon 1, wrap 2",
        "pulley has negative divisor in tendon 1, wrap 2 (tendon 'u')",
    ),
    (
        "a second tendon's cylinder with an unknown side site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s0"/><geom geom="gc" sidesite="nosuch"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "unknown wrap type in tendon 1, wrap 1",
        "unknown wrap type in tendon 1, wrap 1 (tendon 'u')",
    ),
    (
        "a negative armature and two pulleys in a row",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t" armature="-1"><site site="s0"/><site site="s1"/><pulley divisor="1"/><pulley divisor="1"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "tendon 't' (id = 0): tendon armature cannot be negative",
        "tendon 't' (id = 0): tendon armature cannot be negative (tendon 't')",
    ),
    (
        "a connect named as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality><connect name="eqc" body1="c" anchor="0 0 0"/></equality><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="equality" refname="eqc"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a weld named as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality><weld name="eqw" body1="c"/></equality><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="equality" refname="eqw"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a tendon equality named as a reference",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality><tendon name="eqt" tendon1="t" tendon2="u"/></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial><spatial name="u"><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="equality" refname="eqt"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "a flex equality named as a reference",
        r#"<mujoco><worldbody><flexcomp name="fc" type="grid" count="2 2 1" spacing="0.1 0.1 0.1" dim="2" mass="1"><contact contype="0" conaffinity="0"/></flexcomp><site name="s0"/></worldbody><equality><flex name="eqf" flex="fc"/></equality><sensor><framepos objtype="site" objname="s0" reftype="equality" refname="eqf"/></sensor></mujoco>"#,
        "reference frame object must be (x)body, geom, site or camera in sensor",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor #0)",
    ),
    (
        "an empty site target beside an unknown refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general site="" refsite="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty joint target, then a later actuator's unknown joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general joint=""/><motor joint="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty site target, then a later actuator's unknown site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general site=""/><general site="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty tendon target, then a later actuator's unknown joint",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general tendon=""/><motor joint="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty crank site beside an unknown slider site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general cranksite="" slidersite="nosuch" cranklength="1"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty body target, then a later actuator's unknown refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general body=""/><general site="s0" refsite="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "an empty jointinparent target, then a later actuator's unknown site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general jointinparent=""/><general site="nosuch"/></actuator><sensor></sensor></mujoco>"#,
        "missing transmission target for actuator",
        "missing transmission target for actuator (actuator #0)",
    ),
    (
        "two targets, then a tendon's own spring length that does not increase",
        r#"<mujoco><actuator><motor joint="j" site="s1"/></actuator><worldbody><body name="b"><joint name="j" type="slide"/><geom size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 0 -.1"/></body><site name="s0"/></worldbody><tendon><fixed springlength="2 1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > motor)",
    ),
    (
        "a crank length beside a joint, then a tendon's own spring length",
        r#"<mujoco><actuator><motor joint="j" slidersite="s1"/></actuator><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><tendon><fixed springlength="3 2"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > motor)",
    ),
    (
        "a refsite beside a joint, then a pair with no geom1",
        r#"<mujoco><actuator><motor joint="j" refsite="s1"/></actuator><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><contact><pair geom2="g"/></contact></mujoco>"#,
        "refsite can only be used with site transmission",
        "refsite can only be used with site transmission (line 1: actuator > motor)",
    ),
    (
        "two targets, then a tendon's stiffness that is not finite",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><tendon><fixed stiffness="nan"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > motor)",
    ),
    (
        "two targets, then a class's actdim",
        r#"<mujoco><actuator><motor joint="zz_j" site="zz_s"/></actuator><default><general actdim="1"/></default><worldbody/></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > motor)",
    ),
    (
        "two targets, then a later actuator section's fault",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><actuator><motor joint="j" cranklength="1"/></actuator></mujoco>"#,
        "actuator can have at most one of transmission target",
        "actuator can have at most one of transmission target (line 1: actuator > motor)",
    ),
    (
        "a crank length beside a joint, then a later actuator section's two targets",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" cranklength="1"/></actuator><actuator><motor joint="j" site="s1"/></actuator></mujoco>"#,
        "cranklength and slidersite can only be used in slidercrank transmission",
        "cranklength and slidersite can only be used in slidercrank transmission (line 1: actuator > motor)",
    ),
    (
        "two targets, then an extension's plugin with no name",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><extension><plugin/></extension></mujoco>"#,
        "required attribute missing: 'plugin'",
        "required attribute missing: 'plugin' on <plugin> (line 1: extension > plugin)",
    ),
    (
        "two targets, then an exclude with no body2",
        r#"<mujoco><actuator><motor joint="j" site="s1"/></actuator><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><contact><exclude body1="b"/></contact></mujoco>"#,
        "required attribute missing: 'body2'",
        "required attribute missing: 'body2' on <exclude> (line 1: contact > exclude)",
    ),
    (
        "a second actuator's unknown crank site",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><motor joint="h"/><general cranksite="nosuch" slidersite="s1" cranklength="1"/></actuator></mujoco>"#,
        "transmission target 'nosuch' not found in actuator 1",
        "transmission target 'nosuch' not found in actuator 1 (actuator #1)",
    ),
    (
        "a tendon's actuator force range, then an actuator's empty joint target",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 -.1"/></body><body name="b2" pos="1 0 0"><joint name="j2"/><geom size=".1" mass="1"/></body></worldbody><tendon><fixed name="t0" actuatorfrclimited="true" actuatorfrcrange="1 0"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor joint=""/></actuator></mujoco>"#,
        "invalid actuatorfrcrange in tendon",
        "invalid actuatorfrcrange on <tendon>: invalid actuatorfrcrange in tendon (tendon 't0')",
    ),
    (
        "a class's spring length, then an actuator's empty tendon target",
        r#"<mujoco><default><default class="cs"><tendon springlength="2 1"/></default></default><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 -.1"/></body><body name="b2" pos="1 0 0"><joint name="j2"/><geom size=".1" mass="1"/></body></worldbody><tendon><fixed name="t0" class="cs"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor tendon=""/></actuator></mujoco>"#,
        "invalid springlength in tendon",
        "invalid springlength on <tendon>: invalid springlength in tendon (tendon 't0')",
    ),
    (
        "a tendon of one site, then an actuator's empty tendon target",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 -.1"/></body><body name="b2" pos="1 0 0"><joint name="j2"/><geom size=".1" mass="1"/></body></worldbody><tendon><spatial name="t0" ><site site="s1"/></spatial></tendon><actuator><motor tendon=""/></actuator></mujoco>"#,
        "tendon 't0' (id = 0): spatial path must contain at least two objects",
        "tendon 't0' (id = 0): spatial path must contain at least two objects (tendon 't0')",
    ),
];

#[test]
fn an_elements_fault_is_refused_in_mujocos_words() {
    let mut missed = Vec::new();
    for &(what, xml, mujoco, expected) in REFUSED {
        match load_model(xml) {
            Err(e) if e.to_string() == expected && expected.contains(mujoco) => {}
            Err(e) => missed.push(format!("{what}: {e} (MuJoCo: {mujoco})")),
            Ok(_) => missed.push(format!("{what}: loads (MuJoCo: {mujoco})")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// A frame sensor's model with a reference of type `kind` named `name`: one
/// object of each type MuJoCo 3.5.0 knows that is not a frame's and that this
/// template can hold (a joint `h`, a light `li`, a mesh `me`, a height field
/// `hf`, a texture `tx`, a material `mt`, a contact pair `pa`, an exclusion
/// `ex`, an equality `eq`, a tendon `tn`, an actuator `ac`, a later sensor
/// `later`, a numeric `nu`, a text `te`, a tuple `tu`, a keyframe `ky`; no
/// flex, skin or plugin instance), and the sensor `se`.
fn reftype_document(kind: &str, name: &str) -> String {
    format!(
        r#"<mujoco><asset><texture name="tx" type="2d" builtin="checker" width="8" height="8"/><material name="mt"/><mesh name="me" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/><hfield name="hf" nrow="2" ncol="2" size="1 1 1 1"/></asset><custom><numeric name="nu" data="1"/><text name="te" data="x"/><tuple name="tu"><element objtype="body" objname="b"/></tuple></custom><worldbody><light name="li"/><body name="b"><joint name="h" type="hinge"/><geom name="g" size=".1"/><site name="s0"/><site name="s1" pos="0 0 1"/></body><body name="c" pos="1 0 0"><joint name="h2" type="hinge"/><geom name="g2" size=".1"/></body></worldbody><contact><pair name="pa" geom1="g" geom2="g2"/><exclude name="ex" body1="b" body2="c"/></contact><equality><joint name="eq" joint1="h" joint2="h2"/></equality><tendon><fixed name="tn"><joint joint="h" coef="1"/></fixed></tendon><actuator><motor name="ac" joint="h"/></actuator><sensor><framepos name="se" objtype="site" objname="s0" reftype="{kind}" refname="{name}"/><jointpos name="later" joint="h"/></sensor><keyframe><key name="ky"/></keyframe></mujoco>"#
    )
}

/// `(reftype, refname, this crate's error)`: each type MuJoCo 3.5.0 knows
/// that is not a frame's, naming an object the template holds (a dof has no
/// name, and the template no flex, skin or plugin instance) and naming none
/// (`nosuch`), and a sensor naming itself. MuJoCo's compiler looks the name
/// up among that type's objects, "unrecognized name '…' of object", then
/// refuses the type, "reference frame object must be (x)body, geom, site or
/// camera in sensor" (`user_objects.cc:7131-7150`); each measured on MuJoCo
/// (RL-12c2 C3). An unknown `reftype` it loads instead
/// (`D-SENSOR-UNKNOWN-REFTYPE`).
const REFTYPES: &[(&str, &str, &str)] = &[
    (
        "actuator",
        "ac",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "actuator",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    ("dof", "h", "unrecognized name 'h' of object (sensor 'se')"),
    (
        "dof",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "equality",
        "eq",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "equality",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "exclude",
        "ex",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "exclude",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "flex",
        "fl",
        "unrecognized name 'fl' of object (sensor 'se')",
    ),
    (
        "flex",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "hfield",
        "hf",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "hfield",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "joint",
        "h",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "joint",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "key",
        "ky",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "key",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "light",
        "li",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "light",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "material",
        "mt",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "material",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "mesh",
        "me",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "mesh",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "numeric",
        "nu",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "numeric",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "pair",
        "pa",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "pair",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "plugin",
        "pl",
        "unrecognized name 'pl' of object (sensor 'se')",
    ),
    (
        "plugin",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "sensor",
        "later",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "sensor",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "sensor",
        "se",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "skin",
        "sk",
        "unrecognized name 'sk' of object (sensor 'se')",
    ),
    (
        "skin",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "tendon",
        "tn",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "tendon",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "text",
        "te",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "text",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "texture",
        "tx",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "texture",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
    (
        "tuple",
        "tu",
        "reference frame object must be (x)body, geom, site or camera in sensor (sensor 'se')",
    ),
    (
        "tuple",
        "nosuch",
        "unrecognized name 'nosuch' of object (sensor 'se')",
    ),
];

#[test]
fn a_reference_of_a_type_that_is_not_a_frame_is_refused_in_mujocos_words() {
    let mut missed = Vec::new();
    for &(kind, name, expected) in REFTYPES {
        match load_model(&reftype_document(kind, name)) {
            Err(e) if e.to_string() == expected => {}
            Err(e) => missed.push(format!("{kind} {name}: {e}")),
            Ok(_) => missed.push(format!("{kind} {name}: loads")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document, this crate's error)`: MuJoCo 3.5.0 loads each and takes
/// it other than written — an unknown `reftype` it drops with its reference, a
/// pulley of divisor 0 it gives a length that is not finite; this crate refuses it,
/// naming the registry row, after every refusal MuJoCo makes.
const STRICTER: &[(&str, &str, &str)] = &[
    (
        "reftype unknown",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="invalid" refname="s1"/></sensor></mujoco>"#,
        "invalid reftype on <sensor>: unknown reftype \"invalid\", which MuJoCo 3.5.0 drops with its reference (registry D-SENSOR-UNKNOWN-REFTYPE)",
    ),
    (
        "reftype unknown empty refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="bogus" refname=""/></sensor></mujoco>"#,
        "invalid reftype on <sensor>: unknown reftype \"bogus\", which MuJoCo 3.5.0 drops with its reference (registry D-SENSOR-UNKNOWN-REFTYPE)",
    ),
    (
        "reftype unknown known refname",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framelinvel objtype="site" objname="s0" reftype="nonsense" refname="s1"/></sensor></mujoco>"#,
        "invalid reftype on <sensor>: unknown reftype \"nonsense\", which MuJoCo 3.5.0 drops with its reference (registry D-SENSOR-UNKNOWN-REFTYPE)",
    ),
    (
        "pulley divisor zero",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
        "invalid divisor on <pulley>: a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the tendon a length that is not finite (registry D-TENDON-PULLEY-DIVISOR-ZERO) (tendon 't')",
    ),
    (
        "two unknown reftypes, the first named",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator></actuator><sensor><framepos name="f0" objtype="site" objname="s0" reftype="aaa" refname="s1"/><framepos name="f1" objtype="site" objname="s0" reftype="bbb" refname="s1"/></sensor></mujoco>"#,
        "invalid reftype on <sensor>: unknown reftype \"aaa\", which MuJoCo 3.5.0 drops with its reference (registry D-SENSOR-UNKNOWN-REFTYPE)",
    ),
    (
        "two tendons with a pulley of divisor 0, the first named",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial><spatial name="u"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "invalid divisor on <pulley>: a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the tendon a length that is not finite (registry D-TENDON-PULLEY-DIVISOR-ZERO) (tendon 't')",
    ),
    (
        "an unknown reftype and a negative delay, the history first",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="s1"/><jointpos joint="h" nsample="2" delay="-0.01"/></sensor></mujoco>"#,
        "invalid delay on <sensor>: a negative delay (registry D-HISTORY-NEGATIVE-DELAY) (sensor #1)",
    ),
    (
        "a pulley of divisor 0 and an unknown reftype, the pulley first",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="s1"/></sensor></mujoco>"#,
        "invalid divisor on <pulley>: a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the tendon a length that is not finite (registry D-TENDON-PULLEY-DIVISOR-ZERO) (tendon 't')",
    ),
    (
        "two tendons of negative frictionloss, the first named",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><tendon><fixed name="ta" frictionloss="-1"><joint joint="j" coef="1"/></fixed><fixed name="tb" frictionloss="-2"><joint joint="j2" coef="1"/></fixed></tendon></mujoco>"#,
        "invalid frictionloss on <tendon>: negative frictionloss -1, which MuJoCo 3.5.0 loads and makes no friction row for (registry D-TENDON-FRICTIONLOSS) (tendon 'ta')",
    ),
    (
        "a negative frictionloss and a negative delay, the frictionloss first",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><tendon><fixed name="ta" frictionloss="-1"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor joint="j" delay="-1"/></actuator></mujoco>"#,
        "invalid frictionloss on <tendon>: negative frictionloss -1, which MuJoCo 3.5.0 loads and makes no friction row for (registry D-TENDON-FRICTIONLOSS) (tendon 'ta')",
    ),
    (
        "a negative frictionloss, then a later tendon's pulley of divisor 0, the pulley first",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><tendon><fixed name="ta" frictionloss="-1"><joint joint="j" coef="1"/></fixed><spatial name="tb"><site site="s1"/><site site="s2"/><pulley divisor="0"/><site site="s3"/><site site="s1"/></spatial></tendon></mujoco>"#,
        "invalid divisor on <pulley>: a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the tendon a length that is not finite (registry D-TENDON-PULLEY-DIVISOR-ZERO) (tendon 'tb')",
    ),
];

#[test]
fn what_mujoco_takes_otherwise_is_refused() {
    let mut missed = Vec::new();
    for &(what, xml, expected) in STRICTER {
        match load_model(xml) {
            Err(e) if e.to_string() == expected && expected.contains("(registry D-") => {}
            Err(e) => missed.push(format!("{what}: {e}")),
            Ok(_) => missed.push(format!("{what}: loads")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document, MuJoCo 3.5.0's reason, this crate's error)`: MuJoCo
/// refuses each for a fault this crate names in its own words (a keyframe's
/// size, a schema violation's, an init sleep's, a tendon's user data, a value
/// or keyword that does not read, an actuator's unknown site or refsite),
/// beside a fault this PR checks — so the stricter rows wait
/// for MuJoCo's fault, an attribute a class may not hold is refused before the
/// actuator's checks, a tendon's user data before its path and an actuator's
/// fault, and a section MuJoCo's reader reads first, or an actuator's value it
/// reads before the targets, before an actuator's transmission.
const ORDER: &[(&str, &str, &str, &str)] = &[
    (
        "class refsite joint",
        r#"<mujoco><default><general refsite="s0"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h"/></actuator><sensor></sensor></mujoco>"#,
        "Schema violation: unrecognized attribute: 'refsite'",
        "unrecognized attribute 'refsite' on <general> (line 1: default > general)",
    ),
    (
        "unknown reftype and keyframe",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="s1"/></sensor><keyframe><key qpos="0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 2, got 5",
        "invalid qpos on <key>: length 5 does not match 2 (key #0)",
    ),
    (
        "divisor zero and keyframe",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon><actuator></actuator><sensor></sensor><keyframe><key qpos="0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 2, got 5",
        "invalid qpos on <key>: length 5 does not match 2 (key #0)",
    ),
    (
        "divisor zero and init sleep",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="c" pos="2 0 1"><joint name="jc" axis="0 1 0" damping="0.1"/><geom type="sphere" size="0.05" mass="1"/><site name="s0"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/><site name="s3" pos="0 .1 .1"/></body></worldbody><tendon><spatial name="u"><site site="s0"/><site site="s1"/><pulley divisor="0"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "a tendon's user data, then a slider-crank with no base site",
        r#"<mujoco><size nuser_tendon="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" user="1 2"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><general cranksite="s2"/></actuator><sensor></sensor></mujoco>"#,
        "user has more values than nuser_tendon in tendon",
        "invalid user on <tendon>: user data exceeds nuser_tendon=1 (tendon 't')",
    ),
    (
        "a tendon's user data and its path of one site",
        r#"<mujoco><size nuser_tendon="1"/><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" user="1 2"><site site="s0"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
        "user has more values than nuser_tendon in tendon",
        "invalid user on <tendon>: user data exceeds nuser_tendon=1 (tendon 't')",
    ),
    (
        "a tendon's negative frictionloss, then a keyframe's size",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t" frictionloss="-1"><site site="s0"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor><keyframe><key qpos="0 0 0 0 0"/></keyframe></mujoco>"#,
        "keyframe '': invalid qpos size, expected 2, got 5",
        "invalid qpos on <key>: length 5 does not match 2 (key #0)",
    ),
    (
        "an actuator's two targets, then an option's timestep that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><option timestep="abc"/></mujoco>"#,
        "bad format in attribute 'timestep'",
        "bad number \"abc\" in attribute 'timestep' on <option> (line 1: option)",
    ),
    (
        "an actuator's two targets, then a tendon's limited keyword",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><tendon><fixed name="u" limited="maybe"><joint joint="h" coef="1"/></fixed></tendon></mujoco>"#,
        "invalid keyword: 'maybe'",
        "invalid keyword \"maybe\" in attribute 'limited' on <fixed> (line 1: tendon > fixed 'u')",
    ),
    (
        "a crank length beside a joint, then a compiler's angle keyword",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" cranklength="1"/></actuator><compiler angle="sideways"/></mujoco>"#,
        "invalid keyword: 'sideways'",
        "invalid keyword \"sideways\" in attribute 'angle' on <compiler> (line 1: compiler)",
    ),
    (
        "a refsite beside a joint, then a class's ctrlrange that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" refsite="s0"/></actuator><default><general ctrlrange="x"/></default></mujoco>"#,
        "bad format in attribute 'ctrlrange'",
        "bad number \"x\" in attribute 'ctrlrange' on <general> (line 1: default > general)",
    ),
    (
        "an actuator's two targets, then a texture's builtin keyword",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><asset><texture name="t" type="2d" builtin="nonsense" width="8" height="8"/></asset></mujoco>"#,
        "invalid keyword: 'nonsense'",
        "invalid keyword \"nonsense\" in attribute 'builtin' on <texture> (line 1: asset > texture 't')",
    ),
    (
        "an actuator's two targets, then an equality's polycoef that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><equality><joint joint1="h" polycoef="x"/></equality></mujoco>"#,
        "bad format in attribute 'polycoef'",
        "bad number \"x\" in attribute 'polycoef' on <joint> (line 1: equality > joint)",
    ),
    (
        "an actuator's two targets, then a size's njmax that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general joint="h" body="c"/></actuator><size njmax="x"/></mujoco>"#,
        "problem reading attribute 'njmax'",
        "bad number \"x\" in attribute 'njmax' on <size> (line 1: size)",
    ),
    (
        "two targets and a ctrlrange of one number",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" body="c" ctrlrange="1"/></actuator><sensor></sensor></mujoco>"#,
        "attribute 'ctrlrange' does not have enough data",
        "expected exactly 2 values, found 1 in attribute 'ctrlrange' on <general> (line 1: actuator > general)",
    ),
    (
        "a slider site beside a joint and a crank length that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" slidersite="s0" cranklength="x"/></actuator><sensor></sensor></mujoco>"#,
        "bad format in attribute 'cranklength'",
        "bad number \"x\" in attribute 'cranklength' on <general> (line 1: actuator > general)",
    ),
    (
        "two targets and a gear that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h" body="c" gear="x"/></actuator><sensor></sensor></mujoco>"#,
        "bad format in attribute 'gear'",
        "bad number \"x\" in attribute 'gear' on <general> (line 1: actuator > general)",
    ),
    (
        "an unknown site target and an unknown refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><actuator><general site="nosite" refsite="noref"/></actuator></mujoco>"#,
        "reference site 'noref' not found for actuator 0",
        "unknown site 'noref' (actuator #0)",
    ),
    (
        "an unknown reftype and an init sleep MuJoCo refuses",
        r#"<mujoco><option timestep="0.002"><flag sleep="enable"/></option><worldbody><geom type="plane" size="5 5 0.1"/><body name="a" pos="0 0 0.0995"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body><body name="b" pos="0 0 0.2985" sleep="init"><freejoint/><geom type="sphere" size="0.1" mass="1"/><site name="s0"/><site name="s1" pos="0 0 .1"/></body></worldbody><sensor><framepos objtype="site" objname="s0" reftype="zzz" refname="s1"/></sensor></mujoco>"#,
        "engine error: _resetData: 1 trees were marked as sleep='init' but only 0 could be slept.",
        "1 trees were marked as sleep='init' but only 0 could be slept. Body 'b' (id=2) is the root of the first tree that could not be slept.",
    ),
    (
        "an empty refsite and an unknown site target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general site="nosuch" refsite=""/></actuator><sensor></sensor></mujoco>"#,
        "transmission target 'nosuch' not found in actuator 0",
        "unknown site 'nosuch' (actuator #0)",
    ),
    (
        "an unknown joint target, then a later actuator's empty one",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><site site="s1"/></spatial></tendon><actuator><motor joint="nosuch"/><general joint=""/></actuator><sensor></sensor></mujoco>"#,
        "unknown transmission target 'nosuch' for actuator id = 0",
        "unknown joint 'nosuch' (actuator #0)",
    ),
    (
        "a fixed tendon's two unknown joints, the first named",
        r#"<mujoco><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><tendon><fixed><joint joint="nosuch1" coef="1"/><joint joint="nosuch2" coef="1"/></fixed></tendon></mujoco>"#,
        "joint 'nosuch1' not found in tendon 0, wrap 0",
        "unknown joint 'nosuch1' (tendon #0)",
    ),
    (
        "a size's nuser below -1, two targets, then a sensor's fault",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><size nuser_jnt="-2"/><actuator><motor joint="j" site="s1"/></actuator><sensor><jointpos joint="j" noise="x"/></sensor></mujoco>"#,
        "nuser_jnt must be >= -1",
        "invalid nuser_jnt on <size>: must be >= -1, got -2 (line 1: size)",
    ),
    (
        "two targets, then a statistic's extent that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><statistic extent="x"/></mujoco>"#,
        "bad format in attribute 'extent'",
        "bad number \"x\" in attribute 'extent' on <statistic> (line 1: statistic)",
    ),
    (
        "two targets, then a pair's condim that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><contact><pair geom1="g" geom2="g" condim="x"/></contact></mujoco>"#,
        "problem reading attribute 'condim'",
        "bad number \"x\" in attribute 'condim' on <pair> (line 1: contact > pair)",
    ),
    (
        "two targets, then a flex's dim that does not read",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><motor joint="j" site="s1"/></actuator><deformable><flex name="f" dim="x" body="b" vertex="0 0 0"/></deformable></mujoco>"#,
        "problem reading attribute 'dim'",
        "bad number \"x\" in attribute 'dim' on <flex> (line 1: deformable > flex 'f')",
    ),
    (
        "a kp and user data that do not read, the kp first",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1"/></body></worldbody><actuator><position joint="j" kp="x" user="y"/></actuator></mujoco>"#,
        "bad format in attribute 'kp'",
        "bad number \"x\" in attribute 'kp' on <position> (line 1: actuator > position)",
    ),
    (
        "a class's actlimited keyword and its actdim, the common value first",
        r#"<mujoco><default><default class="c"><general actlimited="bogus" actdim="x"/></default></default><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><actuator><motor joint="j" class="c"/></actuator></mujoco>"#,
        "invalid keyword: 'bogus'",
        "invalid keyword \"bogus\" in attribute 'actlimited' on <general> (line 1: default > default > general)",
    ),
    (
        "a ctrlrange and a gear that do not read, the ctrlrange first",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><actuator><motor joint="j" ctrlrange="x" gear="x"/></actuator></mujoco>"#,
        "bad format in attribute 'ctrlrange'",
        "bad number \"x\" in attribute 'ctrlrange' on <motor> (line 1: actuator > motor)",
    ),
    (
        "a ctrllimited keyword and a forcerange that does not read, the ctrllimited first",
        r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body></worldbody><actuator><motor joint="j" ctrllimited="bogus" forcerange="x"/></actuator></mujoco>"#,
        "invalid keyword: 'bogus'",
        "invalid keyword \"bogus\" in attribute 'ctrllimited' on <motor> (line 1: actuator > motor)",
    ),
    (
        "a tendon's user data, then an actuator's empty joint target",
        r#"<mujoco><size nuser_tendon="1"/><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 -.1"/></body><body name="b2" pos="1 0 0"><joint name="j2"/><geom size=".1" mass="1"/></body></worldbody><tendon><fixed name="t0" user="1 2"><joint joint="j" coef="1"/></fixed></tendon><actuator><motor joint=""/></actuator></mujoco>"#,
        "user has more values than nuser_tendon in tendon",
        "invalid user on <tendon>: user data exceeds nuser_tendon=1 (tendon 't0')",
    ),
];

#[test]
fn mujocos_fault_beside_these_checks_is_named_first() {
    let mut missed = Vec::new();
    for &(what, xml, mujoco, expected) in ORDER {
        match load_model(xml) {
            Err(e) if e.to_string() == expected => {}
            Err(e) => missed.push(format!("{what}: {e} (MuJoCo: {mujoco})")),
            Ok(_) => missed.push(format!("{what}: loads (MuJoCo: {mujoco})")),
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// `(what, document)`: MuJoCo 3.5.0 loads each.
const LOADS: &[(&str, &str)] = &[
    (
        "cranksite cranklength ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general cranksite="s0" slidersite="s1" cranklength="0.2"/></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "class cranklength joint",
        r#"<mujoco><default><general cranklength="0.1"/></default><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general joint="h"/></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "site refsite ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator><general site="s0" refsite="s1"/></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "general site refsite",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".1"/><site name="s0" pos="0 0 .2"/><site name="s1" pos="0 0 .4"/></body></worldbody><actuator><general site="s0" refsite="s1"/></actuator></mujoco>"#,
    ),
    (
        "reftype ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon></tendon><actuator></actuator><sensor><framepos objtype="site" objname="s0" reftype="site" refname="s1"/></sensor></mujoco>"#,
    ),
    (
        "starts with pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><pulley divisor="2"/><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
    ),
    (
        "two branches ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="2"/><site site="s2"/><site site="s3"/></spatial></tendon></mujoco>"#,
    ),
    (
        "site geom site ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="g"/><site site="s1"/></spatial></tendon></mujoco>"#,
    ),
    (
        "repeated across pulley",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/></body></worldbody><tendon><spatial name="t"><site site="s0"/><site site="s1"/><pulley divisor="2"/><site site="s1"/><site site="s2"/></spatial></tendon></mujoco>"#,
    ),
    (
        "cylinder wrap ok",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><spatial name="t"><site site="s0"/><geom geom="gc"/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "an empty side site on a sphere",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><geom geom="g" sidesite=""/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "an empty side site on a cylinder",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon><spatial name="t"><site site="s0"/><geom geom="gc" sidesite=""/><site site="s1"/></spatial></tendon><actuator></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "an empty refsite beside a site target",
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom name="g" type="sphere" size=".05" pos="0 0 .3"/><geom name="gc" type="cylinder" size=".05 .1" pos="0 0 .6"/><geom name="gb" type="box" size=".05 .05 .05" pos="0 0 .9"/><site name="s0" pos="0 0 .1"/><site name="s1" pos="0 0 .5"/><site name="s2" pos=".1 0 .5"/><site name="s3" pos=".2 0 .5"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><equality></equality><tendon></tendon><actuator><general site="s0" refsite=""/></actuator><sensor></sensor></mujoco>"#,
    ),
    (
        "a tendon's user data as long as nuser_tendon",
        r#"<mujoco><size nuser_tendon="1"/><worldbody><body name="b"><joint name="j" limited="true" range="-1 1"/><geom name="g" size=".1" mass="1"/><site name="s1" pos="0 0 .1"/><site name="s2" pos="0 .1 0"/></body><body name="b2" pos="1 0 0"><joint name="j2" type="slide"/><geom size=".1" mass="1"/><site name="s3"/></body></worldbody><tendon><fixed user="1"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
    ),
];

#[test]
fn what_mujoco_loads_loads() {
    let mut missed = Vec::new();
    for &(what, xml) in LOADS {
        if let Err(e) = load_model(xml) {
            missed.push(format!("{what}: {e}"));
        }
    }
    assert!(missed.is_empty(), "{}", missed.join("\n"));
}

/// A model built in code, which MuJoCo 3.5.0's spec takes with no reader: an
/// actuator's targets counted as its reader counts a document's (each of the
/// six; `validation.rs`), and a frame sensor's `reftype` with no `refname`
/// refused as its compiler refuses it where MuJoCo knows the type
/// (`user_objects.cc:7126-7130`; a document's is refused as it is read) and
/// as its reader refuses it where MuJoCo does not (ledger L505).
#[test]
fn a_model_built_in_code_has_its_targets_and_its_reference_checked() {
    let parsed = parse_mjcf_str(
        r#"<mujoco><worldbody><body name="b"><joint name="h" type="hinge"/><geom size=".05"/><site name="s0"/><body name="c" pos="0 0 1"><joint name="h2" type="hinge"/><geom size=".05"/></body></body></worldbody><tendon><fixed name="t"><joint joint="h" coef="1"/></fixed></tendon><actuator><general joint="h"/></actuator><sensor><framepos objtype="site" objname="s0"/></sensor></mujoco>"#,
    )
    .unwrap();
    assert!(model_from_mjcf(&parsed, None).is_ok());
    let targets: [(&str, fn(&mut MjcfActuator)); 5] = [
        ("jointinparent", |a| a.jointinparent = Some("h2".to_owned())),
        ("tendon", |a| a.tendon = Some("t".to_owned())),
        ("cranksite", |a| a.cranksite = Some("s0".to_owned())),
        ("site", |a| a.site = Some("s0".to_owned())),
        ("body", |a| a.body = Some("c".to_owned())),
    ];
    for (what, add) in targets {
        let mut model = parsed.clone();
        add(&mut model.actuators[0]);
        let error = model_from_mjcf(&model, None).unwrap_err().to_string();
        assert!(
            error.starts_with("actuator can have at most one of transmission target"),
            "{what}: {error}"
        );
    }
    let mut model = parsed.clone();
    model.sensors[0].reftype = Some("site".to_owned());
    let error = model_from_mjcf(&model, None).unwrap_err().to_string();
    assert!(
        error.starts_with("missing name of reference frame object in sensor"),
        "{error}"
    );
    // A type MuJoCo does not know, with no name: its spec loads it (measured
    // by RL-12c2's fix-diff pass through `MjSpec`); this crate refuses it as
    // its reader refuses a document's (ledger L505, registry D-CODE-BUILT).
    let mut model = parsed;
    model.sensors[0].reftype = Some("nonsense".to_owned());
    let error = model_from_mjcf(&model, None).unwrap_err().to_string();
    assert!(
        error.starts_with("required attribute missing: 'refname' on <sensor>"),
        "{error}"
    );
}
