//! The checks MuJoCo 3.5.0's reader and compiler make on one element that
//! Rigid-loading RL-12c2 brings here (ledger L470, L477, L481, L486): an
//! actuator's transmission as the reader checks it (its targets' count, a
//! slider-crank's `cranklength` and `slidersite`, a site's `refsite`) and a
//! slider-crank's base site and crank length as the compiler resolves them; a
//! frame sensor's `reftype` without a `refname`, and its reference's unknown
//! name; a spatial tendon's path as `mjCTendon::Compile` checks it, in its
//! order and words. And two rows stricter than MuJoCo, which loads each: an
//! unknown `reftype` (`D-SENSOR-UNKNOWN-REFTYPE`) and a pulley of divisor 0
//! (`D-TENDON-PULLEY-DIVISOR-ZERO`). Each document measured on MuJoCo 3.5.0,
//! by path, in its own process (RL-12c2's start set, 2026-12-05, and six
//! documents added after its hand mutants: four of its generated set, two
//! orders).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::load_model;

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

/// `(what, document, this crate's error)`: MuJoCo 3.5.0 loads each and takes
/// it other than written — an unknown `reftype` it drops with its reference, a
/// pulley of divisor 0 it gives an infinite length; this crate refuses it,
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
        "invalid divisor on <pulley>: a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the tendon an infinite length (registry D-TENDON-PULLEY-DIVISOR-ZERO) (tendon 't')",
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
/// size, a schema violation's), beside a fault this PR checks — so the
/// stricter rows wait for MuJoCo's fault, and an attribute a class may not
/// hold is refused before the actuator's checks.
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
