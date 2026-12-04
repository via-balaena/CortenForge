//! A class no `<default>` makes, named where MuJoCo 3.5.0's reader looks it
//! up (`mjXReader::GetClass`): before anything else of its element, and in
//! MuJoCo's section order — `<asset>`, `<contact>`, `<deformable>`,
//! `<equality>`, `<tendon>`, `<actuator>`, `<sensor>`, `<keyframe>`, the
//! `<worldbody>` last — so that of such a class and a fault this crate's
//! reader meets, the one MuJoCo's reader meets first is named (ledgers L353,
//! L506). Each document was measured on MuJoCo 3.5.0, each in its own process
//! (2026-12-04): it named the fault this crate names in each but the costs
//! listed.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{load_model, load_model_from_file, parse_mjcf_str};

/// A document, this crate's words for it, and MuJoCo 3.5.0's (measured): in
/// [`CASES`] they name the same fault, in [`COSTS`] another.
struct Case {
    name: &'static str,
    xml: &'static str,
    words: &'static str,
    mujoco: &'static str,
}

const CASES: &[Case] = &[
    Case {
        name: "l353_body_childclass",
        xml: r#"<mujoco><worldbody><body childclass="nope" pos="x"><geom size=".1"/></body></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > body)",
        mujoco: "unknown default childclass (Element 'body', line 1)",
    },
    Case {
        name: "l353_camera",
        xml: r#"<mujoco><worldbody><camera class="nope" fovy="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > camera)",
        mujoco: "unknown default class name 'nope' (Element 'camera', line 1)",
    },
    Case {
        name: "l353_equality",
        xml: r#"<mujoco><worldbody><body name="a"><geom size=".1"/></body><body name="b"><geom size=".1"/></body></worldbody><equality><connect class="nope" body1="a" body2="b" anchor="x"/></equality></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: equality > connect)",
        mujoco: "unknown default class name 'nope' (Element 'connect', line 1)",
    },
    Case {
        name: "l353_frame_childclass",
        xml: r#"<mujoco><worldbody><frame childclass="nope" pos="x"><geom size=".1"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame)",
        mujoco: "unknown default childclass (Element 'frame', line 1)",
    },
    Case {
        name: "l353_geom",
        xml: r#"<mujoco><worldbody><geom class="nope" size="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > geom)",
        mujoco: "unknown default class name 'nope' (Element 'geom', line 1)",
    },
    Case {
        name: "l353_geom_known_class",
        xml: r#"<mujoco><default><default class="k"/></default><worldbody><geom class="k" size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 1)",
    },
    Case {
        name: "l353_joint",
        xml: r#"<mujoco><worldbody><body><joint class="nope" range="x"/><geom size=".1"/></body></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > body > joint)",
        mujoco: "unknown default class name 'nope' (Element 'joint', line 1)",
    },
    Case {
        name: "l353_light",
        xml: r#"<mujoco><worldbody><light class="nope" dir="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > light)",
        mujoco: "unknown default class name 'nope' (Element 'light', line 1)",
    },
    Case {
        name: "l353_material",
        xml: r#"<mujoco><asset><material name="m" class="nope" rgba="x"/></asset><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: asset > material 'm')",
        mujoco: "unknown default class name 'nope' (Element 'material', line 1)",
    },
    Case {
        name: "l353_mesh",
        xml: r#"<mujoco><asset><mesh name="m" class="nope" scale="x" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/></asset><worldbody><geom size=".1"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: asset > mesh 'm')",
        mujoco: "unknown default class name 'nope' (Element 'mesh', line 1)",
    },
    Case {
        name: "l353_motor",
        xml: r#"<mujoco><worldbody><body><joint name="j"/><geom size=".1"/></body></worldbody><actuator><motor class="nope" joint="j" gear="x"/></actuator></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: actuator > motor)",
        mujoco: "unknown default class name 'nope' (Element 'motor', line 1)",
    },
    Case {
        name: "l353_pair",
        xml: r#"<mujoco><worldbody><geom name="a" size=".1"/><geom name="b" size=".1"/></worldbody><contact><pair class="nope" geom1="a" geom2="b" friction="x"/></contact></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: contact > pair)",
        mujoco: "unknown default class name 'nope' (Element 'pair', line 1)",
    },
    Case {
        name: "l353_ra_c5_composite_class_bad_type_bad",
        xml: r#"<mujoco><worldbody><frame><body><composite class="nope" type="bogus"/></body></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > body > composite)",
        mujoco: "unknown default class name 'nope' (Element 'composite', line 1)",
    },
    Case {
        name: "l353_ra_c5_flexcomp_class_bad_type_bad",
        xml: r#"<mujoco><worldbody><frame><body><flexcomp class="nope" type="bogus" name="f"/></body></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > body > flexcomp 'f')",
        mujoco: "unknown default class name 'nope' (Element 'flexcomp', line 1)",
    },
    Case {
        name: "l353_ra_c5_freejoint_class_bad_group_bad",
        xml: r#"<mujoco><worldbody><frame><body><freejoint class="nope" group="x"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > body > freejoint)",
        mujoco: "unknown default class name 'nope' (Element 'freejoint', line 1)",
    },
    Case {
        name: "l353_ra_c5_inertial_class_bad_mass_bad",
        xml: r#"<mujoco><worldbody><frame><body><inertial class="nope" pos="0 0 0" mass="x"/><geom size=".1"/></body></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > body > inertial)",
        mujoco: "unknown default class name 'nope' (Element 'inertial', line 1)",
    },
    Case {
        name: "l353_site",
        xml: r#"<mujoco><worldbody><site class="nope" size="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > site)",
        mujoco: "unknown default class name 'nope' (Element 'site', line 1)",
    },
    Case {
        name: "l353_tendon",
        xml: r#"<mujoco><worldbody><body><joint name="j"/><geom size=".1"/></body></worldbody><tendon><fixed class="nope" stiffness="x"><joint joint="j" coef="1"/></fixed></tendon></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: tendon > fixed)",
        mujoco: "unknown default class name 'nope' (Element 'fixed', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_body_then_frame_joint",
        xml: r#"<mujoco><worldbody><frame><body><freejoint/><geom size=".1"/></body><frame><inertial pos="0 0 0" mass="1"/></frame></frame></worldbody></mujoco>"#,
        words: "World body cannot have inertia (line 1: worldbody > frame > frame > inertial)",
        mujoco: "World body cannot have inertia (Element 'inertial', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_childclass_bad_joint",
        xml: r#"<mujoco><worldbody><frame childclass="nope"><joint/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame)",
        mujoco: "unknown default childclass (Element 'frame', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_frame_childclass_bad_joint",
        xml: r#"<mujoco><worldbody><frame><frame childclass="nope"><joint/></frame></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > frame)",
        mujoco: "unknown default childclass (Element 'frame', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_freejoint_class_bad",
        xml: r#"<mujoco><worldbody><frame><freejoint class="nope"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > freejoint)",
        mujoco: "unknown default class name 'nope' (Element 'freejoint', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_geom_class_bad_then_joint",
        xml: r#"<mujoco><worldbody><frame><geom class="nope" size=".1"/><joint/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > geom)",
        mujoco: "unknown default class name 'nope' (Element 'geom', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_inertial_class_bad",
        xml: r#"<mujoco><worldbody><frame><inertial class="nope" pos="0 0 0" mass="1"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > inertial)",
        mujoco: "unknown default class name 'nope' (Element 'inertial', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_inertial_then_joint",
        xml: r#"<mujoco><worldbody><frame><inertial pos="0 0 0" mass="1"/><joint/></frame></worldbody></mujoco>"#,
        words: "World body cannot have inertia (line 1: worldbody > frame > inertial)",
        mujoco: "World body cannot have inertia (Element 'inertial', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_joint_after_geom_fault",
        xml: r#"<mujoco><worldbody><frame><geom type="bogus"/><joint/></frame></worldbody></mujoco>"#,
        words: r#"invalid keyword "bogus" in attribute 'type' on <geom> (line 1: worldbody > frame > geom)"#,
        mujoco: "invalid keyword: 'bogus' (Element 'geom', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_frame_joint_class_bad",
        xml: r#"<mujoco><worldbody><frame><joint class="nope"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > joint)",
        mujoco: "unknown default class name 'nope' (Element 'joint', line 1)",
    },
    Case {
        name: "l506_ra_c6_world_joint_class_bad_direct",
        xml: r#"<mujoco><worldbody><joint class="nope"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > joint)",
        mujoco: "unknown default class name 'nope' (Element 'joint', line 1)",
    },
    Case {
        name: "l506_rw_N1_worldframe_joint_unknown_class",
        xml: r#"<mujoco><worldbody><frame><joint class="nope"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > joint)",
        mujoco: "unknown default class name 'nope' (Element 'joint', line 1)",
    },
    Case {
        name: "l506_rw_N2_worldframe_inertial_unknown_class",
        xml: r#"<mujoco><worldbody><frame><inertial class="nope" pos="0 0 0" mass="1" diaginertia="1 1 1"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > inertial)",
        mujoco: "unknown default class name 'nope' (Element 'inertial', line 1)",
    },
    Case {
        name: "l506_rw_N3_world_joint_unknown_class",
        xml: r#"<mujoco><worldbody><joint class="nope"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > joint)",
        mujoco: "unknown default class name 'nope' (Element 'joint', line 1)",
    },
    Case {
        name: "l506_rw_N4_worldframe_freejoint_unknown_class",
        xml: r#"<mujoco><worldbody><frame><freejoint class="nope"/></frame></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > frame > freejoint)",
        mujoco: "unknown default class name 'nope' (Element 'freejoint', line 1)",
    },
    Case {
        name: "h01_body_pos_bad_child_class",
        xml: r#"<mujoco>
<worldbody>
<body pos="x">
<geom class="nope" size=".1"/>
</body>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'pos' on <body> (line 3: worldbody > body)"#,
        mujoco: "bad format in attribute 'pos' (Element 'body', line 3)",
    },
    Case {
        name: "h02_frame_pos_bad_child_class",
        xml: r#"<mujoco>
<worldbody>
<frame pos="x">
<geom class="nope" size=".1"/>
</frame>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'pos' on <frame> (line 3: worldbody > frame)"#,
        mujoco: "bad format in attribute 'pos' (Element 'frame', line 3)",
    },
    Case {
        name: "h03_body_childclass_and_pos_bad",
        xml: r#"<mujoco>
<worldbody>
<body childclass="nope" pos="x">
<geom size=".1"/>
</body>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 3: worldbody > body)",
        mujoco: "unknown default childclass (Element 'body', line 3)",
    },
    Case {
        name: "h04_empty_class_then_fault",
        xml: r#"<mujoco>
<worldbody>
<geom class="" size="x"/>
</worldbody>
</mujoco>"#,
        words: "unknown default class name '' (line 3: worldbody > geom)",
        mujoco: "unknown default class name '' (Element 'geom', line 3)",
    },
    Case {
        name: "h05_main_class_then_fault",
        xml: r#"<mujoco>
<worldbody>
<geom class="main" size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 3: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 3)",
    },
    Case {
        name: "h06_main_toplevel_named",
        xml: r#"<mujoco>
<default class="main">
<geom size=".2"/>
</default>
<worldbody>
<geom class="main" size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 6: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 6)",
    },
    Case {
        name: "h07_toplevel_body_class_unread",
        xml: r#"<mujoco>
<body>
<geom class="nope" size=".1"/>
</body>
<worldbody>
<geom size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 6: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 6)",
    },
    Case {
        name: "h08_composite_child_class_in_frame",
        xml: r#"<mujoco>
<worldbody>
<frame>
<body name="b">
<composite type="cable" count="4 1 1" curve="s" size="1">
<geom class="nope" type="capsule" size=".01"/>
</composite>
</body>
</frame>
<geom size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 10: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 10)",
    },
    Case {
        name: "h09_nested_default_defines",
        xml: r#"<mujoco>
<default>
<default class="a">
<default class="b"/>
</default>
</default>
<worldbody>
<geom class="b" size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 8: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 8)",
    },
    Case {
        name: "h10_two_unknown_classes_order",
        xml: r#"<mujoco>
<worldbody>
<geom class="w1" size=".1"/>
</worldbody>
<actuator>
<motor class="a1" joint="j"/>
</actuator>
<sensor>
<jointpos joint="j" noise="x"/>
</sensor>
</mujoco>"#,
        words: "unknown default class name 'a1' (line 6: actuator > motor)",
        mujoco: "unknown default class name 'a1' (Element 'motor', line 6)",
    },
    Case {
        name: "h11_class_then_sensor_fault_world",
        xml: r#"<mujoco>
<sensor>
<jointpos joint="j" noise="x"/>
</sensor>
<worldbody>
<geom class="w1" size=".1"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'noise' on <jointpos> (line 3: sensor > jointpos)"#,
        mujoco: "bad format in attribute 'noise' (Element 'jointpos', line 3)",
    },
    Case {
        name: "h12_class_escaped",
        xml: r#"<mujoco>
<default>
<default class="a&amp;b"/>
</default>
<worldbody>
<geom class="a&amp;b" size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 6: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 6)",
    },
    Case {
        name: "h13_class_space_differs",
        xml: r#"<mujoco>
<default>
<default class="a"/>
</default>
<worldbody>
<geom class=" a" size="x"/>
</worldbody>
</mujoco>"#,
        words: "unknown default class name ' a' (line 6: worldbody > geom)",
        mujoco: "unknown default class name ' a' (Element 'geom', line 6)",
    },
    Case {
        name: "h14_replicate_childclass",
        xml: r#"<mujoco>
<worldbody>
<replicate count="2" offset="1 0 0" childclass="nope">
<geom size=".1"/>
</replicate>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 3: worldbody > replicate)",
        mujoco: "unknown default childclass (Element 'replicate', line 3)",
    },
    Case {
        name: "h15_default_child_class_attr",
        xml: r#"<mujoco>
<default>
<default class="a">
<geom size=".1"/>
</default>
</default>
<worldbody>
<geom class="a" size="x"/>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 8: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 8)",
    },
    Case {
        name: "h18_fault_after_class_in_body_children",
        xml: r#"<mujoco>
<worldbody>
<body>
<geom class="nope" size=".1"/>
<joint range="x"/>
</body>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 4: worldbody > body > geom)",
        mujoco: "unknown default class name 'nope' (Element 'geom', line 4)",
    },
    Case {
        name: "h19_fault_in_later_body_class_in_earlier",
        xml: r#"<mujoco>
<worldbody>
<body>
<geom class="nope" size=".1"/>
</body>
<body>
<geom size="x"/>
</body>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 4: worldbody > body > geom)",
        mujoco: "unknown default class name 'nope' (Element 'geom', line 4)",
    },
    Case {
        name: "h20_class_in_later_body_fault_earlier",
        xml: r#"<mujoco>
<worldbody>
<body>
<geom size="x"/>
</body>
<body>
<geom class="nope" size=".1"/>
</body>
</worldbody>
</mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 4: worldbody > body > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 4)",
    },
    Case {
        name: "h21_skin_class_in_deformable",
        xml: r#"<mujoco>
<deformable>
<skin class="nope" vertex="0 0 0" face="0 0 0"/>
</deformable>
<worldbody>
<geom size="x"/>
</worldbody>
</mujoco>"#,
        words: "unrecognized attribute 'class' on <skin> (line 3: deformable > skin)",
        mujoco: "Schema violation: unrecognized attribute: 'class' (Element 'skin', line 3)",
    },
    Case {
        name: "h22_frame_class_attr_in_frame",
        xml: r#"<mujoco>
<worldbody>
<frame>
<frame class="nope">
<geom size="x"/>
</frame>
</frame>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 4: worldbody > frame > frame)",
        mujoco: "unknown default class name 'nope' (Element 'frame', line 4)",
    },
    Case {
        name: "h23_body_class_attr_in_frame",
        xml: r#"<mujoco>
<worldbody>
<frame>
<body class="nope" pos="x">
<geom size=".1"/>
</body>
</frame>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 4: worldbody > frame > body)",
        mujoco: "unknown default class name 'nope' (Element 'body', line 4)",
    },
    Case {
        name: "h24_world_attr_and_class",
        xml: r#"<mujoco>
<asset>
<material name="m" class="nope"/>
</asset>
<worldbody name="w">
<geom size=".1"/>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 3: asset > material 'm')",
        mujoco: "unknown default class name 'nope' (Element 'material', line 3)",
    },
    Case {
        name: "h25_body_class_and_childclass",
        xml: r#"<mujoco>
<worldbody>
<frame>
<body class="a" childclass="b" pos="x">
<geom size=".1"/>
</body>
</frame>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'a' (line 4: worldbody > frame > body)",
        mujoco: "unknown default class name 'a' (Element 'body', line 4)",
    },
    Case {
        name: "h26_frame_class_and_childclass",
        xml: r#"<mujoco>
<worldbody>
<frame>
<frame class="a" childclass="b" pos="x">
<geom size=".1"/>
</frame>
</frame>
</worldbody>
</mujoco>"#,
        words: "unknown default class name 'a' (line 4: worldbody > frame > frame)",
        mujoco: "unknown default class name 'a' (Element 'frame', line 4)",
    },
    Case {
        name: "h27_size_then_class_then_fault",
        xml: r#"<mujoco>
<size memory="x"/>
<asset>
<mesh name="m" class="nope" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/>
</asset>
<worldbody>
<geom size="x"/>
</worldbody>
</mujoco>"#,
        words: "invalid memory on <size>: unsigned integer with an optional suffix {K,M,G,T,P,E} is expected in attribute 'memory' (or the size specified is too big) (line 2: size)",
        mujoco: "unsigned integer with an optional suffix {K,M,G,T,P,E} is expected in attribute 'memory' (or the size specified is too big) (Element 'size', line 2)",
    },
    Case {
        name: "h29_fault_then_class_adjacent",
        xml: r#"<mujoco><worldbody><geom size="x"/><geom class="nope" size=".1"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "bad format in attribute 'size' (Element 'geom', line 1)",
    },
    Case {
        name: "h30_body_fault_then_child_class_adjacent",
        xml: r#"<mujoco><worldbody><body pos="x"><geom class="nope" size=".1"/></body></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'pos' on <body> (line 1: worldbody > body)"#,
        mujoco: "bad format in attribute 'pos' (Element 'body', line 1)",
    },
    Case {
        name: "h31_actuator_fault_then_class_adjacent",
        xml: r#"<mujoco><actuator><motor joint="j" gear="x"/><motor class="nope" joint="j"/></actuator></mujoco>"#,
        words: r#"bad number "x" in attribute 'gear' on <motor> (line 1: actuator > motor)"#,
        mujoco: "bad format in attribute 'gear' (Element 'motor', line 1)",
    },
    Case {
        name: "d30_deformable_fault_asset_class_after",
        xml: r#"<mujoco><deformable><flex name="f" dim="x"/></deformable><asset><material name="m" class="nope"/></asset><worldbody/></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: asset > material 'm')",
        mujoco: "unknown default class name 'nope' (Element 'material', line 1)",
    },
    Case {
        name: "d31_deformable_fault_equality_class",
        xml: r#"<mujoco><equality><connect class="nope" body1="world" body2="world" anchor="0 0 0"/></equality><deformable><flex name="f" dim="x"/></deformable><worldbody/></mujoco>"#,
        words: r#"bad number "x" in attribute 'dim' on <flex> (line 1: deformable > flex 'f')"#,
        mujoco: "problem reading attribute 'dim' (Element 'flex', line 1)",
    },
    Case {
        name: "e1_asset_class_then_extension_fault",
        xml: r#"<mujoco><asset><material name="m" class="nope"/></asset><extension><plugin/></extension></mujoco>"#,
        words: "required attribute missing: 'plugin' on <plugin> (line 1: extension > plugin)",
        mujoco: "required attribute missing: 'plugin' (Element 'plugin', line 1)",
    },
    Case {
        name: "e2_extension_fault_then_asset_class",
        xml: r#"<mujoco><extension><plugin/></extension><asset><material name="m" class="nope"/></asset></mujoco>"#,
        words: "required attribute missing: 'plugin' on <plugin> (line 1: extension > plugin)",
        mujoco: "required attribute missing: 'plugin' (Element 'plugin', line 1)",
    },
    Case {
        name: "x_toplevel_empty_class_then_class",
        xml: r#"<mujoco><default class=""><geom size=".2"/></default><worldbody><geom class="nope" size=".1"/><geom size="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > geom)",
        mujoco: "unknown default class name 'nope' (Element 'geom', line 1)",
    },
    Case {
        name: "x_contact_class_then_deformable_fault",
        xml: r#"<mujoco><worldbody><geom name="g0" size=".1"/><geom name="g1" size=".1"/></worldbody><contact><pair class="nope" geom1="g0" geom2="g1"/></contact><deformable><flex name="f" dim="x" vertex="0 0 0" element="0"/></deformable></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: contact > pair)",
        mujoco: "unknown default class name 'nope' (Element 'pair', line 1)",
    },
    Case {
        name: "x_deformable_fault_then_contact_class",
        xml: r#"<mujoco><worldbody><geom name="g0" size=".1"/><geom name="g1" size=".1"/></worldbody><deformable><flex name="f" dim="x" vertex="0 0 0" element="0"/></deformable><contact><pair class="nope" geom1="g0" geom2="g1"/></contact></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: contact > pair)",
        mujoco: "unknown default class name 'nope' (Element 'pair', line 1)",
    },
];

const COSTS: &[Case] = &[
    Case {
        name: "h28_fault_then_visual_then_class",
        xml: r#"<mujoco>
<worldbody>
<geom size="x"/>
</worldbody>
<visual>
<global fovy="x"/>
</visual>
<asset>
<mesh name="m" class="nope" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/>
</asset>
</mujoco>"#,
        words: "unknown default class name 'nope' (line 9: asset > mesh 'm')",
        mujoco: "bad format in attribute 'fovy' (Element 'global', line 6)",
    },
    Case {
        name: "d9a_repeated_default_then_world_class",
        xml: r#"<mujoco><default><default class="a"/><default class="a"/></default><worldbody><geom class="nope" size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "repeated default class name (Element 'default', line 1)",
    },
    Case {
        name: "d9c_renamed_root_default_then_class",
        xml: r#"<mujoco><default class="x"/><worldbody><geom class="nope" size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "top-level default class 'main' cannot be renamed (Element 'default', line 1)",
    },
    Case {
        name: "d9d_empty_nested_default_then_class",
        xml: r#"<mujoco><default><default><geom size=".1"/></default></default><worldbody><geom class="nope" size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "empty class name (Element 'default', line 1)",
    },
    Case {
        name: "d9e_nested_main_default_then_class",
        xml: r#"<mujoco><default><default class="main"/></default><worldbody><geom class="nope" size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "repeated default class name (Element 'default', line 1)",
    },
    Case {
        name: "r1_replicate_count_bad_childclass",
        xml: r#"<mujoco><worldbody><replicate count="x" childclass="nope"><geom size=".1"/></replicate></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > replicate)",
        mujoco: "bad format in attribute 'count' (Element 'replicate', line 1)",
    },
    Case {
        name: "s1_sensor_class_and_geom_class",
        xml: r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom size=".1"/></body><geom class="nope" size=".1"/></worldbody><sensor><jointpos joint="j" class="nope2"/></sensor></mujoco>"#,
        words: "unknown default class name 'nope' (geom in body 'world')",
        mujoco: "Schema violation: unrecognized attribute: 'class' (Element 'jointpos', line 1)",
    },
    Case {
        name: "x_nested_empty_class_then_class",
        xml: r#"<mujoco><default><default class=""/></default><worldbody><geom class="nope" size=".1"/><geom size="x"/></worldbody></mujoco>"#,
        words: r#"bad number "x" in attribute 'size' on <geom> (line 1: worldbody > geom)"#,
        mujoco: "empty class name (Element 'default', line 1)",
    },
    Case {
        name: "h3_default_position_then_class",
        xml: r#"<mujoco><default><position kv="1" dampratio="1"/></default><worldbody><geom class="nope" size=".1"/><geom size="x"/></worldbody></mujoco>"#,
        words: "unknown default class name 'nope' (line 1: worldbody > geom)",
        mujoco: "kv and dampratio cannot both be defined (Element 'position', line 1)",
    },
    Case {
        name: "h7_cylinder_bias_and_sensor_class",
        xml: r#"<mujoco><worldbody><body name="b"><joint name="j"/><geom size=".1"/></body></worldbody><actuator><cylinder joint="j" bias="1 2 3"/></actuator><sensor><jointpos joint="j" class="nope"/></sensor></mujoco>"#,
        words: "invalid bias on <cylinder>: a cylinder's bias takes its first value only: the others must be 0 (actuator #0)",
        mujoco: "Schema violation: unrecognized attribute: 'class' (Element 'jointpos', line 1)",
    },
];

/// Each case through `parse_mjcf_str` (the parse alone), `load_model` (its
/// text) and `load_model_from_file` (the same text written to a file).
#[test]
fn each_document_names_the_fault_mujocos_reader_meets_first() {
    let dir = tempfile::tempdir().unwrap();
    let mut wrong = Vec::new();
    for case in CASES {
        let path = dir.path().join(format!("{}.xml", case.name));
        std::fs::write(&path, case.xml).unwrap();
        let read = [
            ("parse", parse_mjcf_str(case.xml).map(|_| ())),
            ("text", load_model(case.xml).map(|_| ())),
            ("file", load_model_from_file(&path).map(|_| ())),
        ];
        for (how, result) in read {
            match result {
                Err(e) if e.to_string() == case.words => {}
                Err(e) => wrong.push(format!("{} ({how}): {e}", case.name)),
                Ok(()) => wrong.push(format!("{} ({how}): read", case.name)),
            }
        }
        assert_eq!(
            case.words.starts_with("unknown default"),
            case.mujoco.starts_with("unknown default"),
            "{}",
            case.name
        );
        let (element, line) = mujocos_place(case.mujoco).unwrap();
        let here = case
            .words
            .rsplit_once(&format!("(line {line}: "))
            .map(|(_, p)| p);
        let last = here.and_then(|p| p.trim_end_matches(')').rsplit(" > ").next());
        assert!(
            last.is_some_and(|l| l == element || l.starts_with(&format!("{element} '"))),
            "{}: MuJoCo's element {element}, line {line}",
            case.name
        );
    }
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// The element and line MuJoCo 3.5.0's words name (`… (Element 'geom',
/// line 1)`).
fn mujocos_place(words: &str) -> Option<(&str, &str)> {
    let (_, rest) = words.rsplit_once("(Element '")?;
    let (element, line) = rest.split_once("', line ")?;
    Some((element, line.trim_end_matches(')')))
}

/// The costs, each refused for another fault than MuJoCo 3.5.0's: (h28) a
/// fault MuJoCo's reader meets in a section it reads before the class's,
/// written after a fault this crate's reader meets first in the document's
/// order, where this crate names the class MuJoCo looks up before that fault
/// (main named the fault its reader met; ledger L353: the sections' order);
/// (d9a, d9c–d9e) a `<default>` fault MuJoCo meets before it looks any class
/// up — a class made twice, a top-level `<default>` named other than `main`,
/// a nested one without a class or named `main` — which this crate meets
/// after the parse: the reader's fault is named, as at main; (r1) a
/// replicate's `count`, which MuJoCo reads before its `childclass` and this
/// crate does not read (it refuses `<replicate>`, D-REPLICATE); (s1, h7) a
/// sensor's class, which MuJoCo's schema refuses first and this crate takes
/// (D-SENSOR-DEFAULTS), looking it up after the body tree's and after a held
/// actuator's refusal, as at main; (`x_nested_empty_class_then_class`) a
/// nested `<default class="">`, one of d9's kind; (h3) a `<default>`'s
/// actuator its `mjs_setTo*` refuses, which MuJoCo meets reading its
/// `<default>`s and this crate after the parse: the class is named (fix-diff
/// FW-2).
/// Each loaded from its text (s1's parse reads it: the class is refused when
/// the model is built).
#[test]
fn each_cost_is_named_as_measured() {
    for case in COSTS {
        assert_eq!(
            load_model(case.xml).err().map(|e| e.to_string()).as_deref(),
            Some(case.words),
            "{}",
            case.name
        );
    }
    assert_eq!(COSTS.len(), 10);
}

/// An actuator MuJoCo 3.5.0's reader takes and this crate refuses (a
/// registered divergence; MuJoCo's compiler refuses the three muscles, their
/// joint unlimited), or one MuJoCo's reader refuses, with its words: its name,
/// its `<default>`, its element, and MuJoCo's refusal.
const ACTUATORS: &[(&str, &str, &str, Option<&str>)] = &[
    (
        "damperclasskv",
        r#"<default><default class="d"><damper kv="2"/></default></default>"#,
        r#"<damper class="d" joint="j" ctrlrange="0 1"/>"#,
        None,
    ),
    (
        "muscleneg",
        "",
        r#"<muscle joint="j" timeconst="-1 0.04"/>"#,
        None,
    ),
    (
        "intvelservo",
        "",
        r#"<intvelocity joint="j" kv="1" dampratio="1" actrange="-1 1"/>"#,
        None,
    ),
    ("cylbias", "", r#"<cylinder joint="j" bias="1 2 3"/>"#, None),
    (
        "musclesentinel",
        r#"<default><default class="m"><muscle range="1 2"/></default></default>"#,
        r#"<muscle class="m" joint="j"/>"#,
        None,
    ),
    (
        "musclenegforce",
        r#"<default><default class="f"><muscle force="5"/></default></default>"#,
        r#"<muscle class="f" joint="j" force="-1"/>"#,
        None,
    ),
    (
        "positionkvdr",
        "",
        r#"<position joint="j" kv="1" dampratio="1"/>"#,
        Some("kv and dampratio cannot both be defined"),
    ),
    (
        "damperkvneg",
        "",
        r#"<damper joint="j" kv="-1"/>"#,
        Some("damping coefficient cannot be negative"),
    ),
    (
        "damperctrlneg",
        "",
        r#"<damper joint="j" kv="1" ctrlrange="-1 0"/>"#,
        Some("damper control range cannot be negative"),
    ),
    (
        "intvelactrange",
        "",
        r#"<intvelocity joint="j" actrange="0 1" inheritrange="1"/>"#,
        Some("actrange and inheritrange cannot both be defined"),
    ),
];

/// A fault in the body tree MuJoCo 3.5.0 makes: an unknown class or
/// `childclass` (its reader's), a `fromto` of zero length (its compiler's).
const TREE: &[(&str, &str)] = &[
    ("geom", r#"<geom class="nope" size=".1"/>"#),
    ("site", r#"<site class="nope"/>"#),
    (
        "bodyjoint",
        r#"<body><joint class="nope"/><geom size=".1"/></body>"#,
    ),
    ("camera", r#"<camera class="nope"/>"#),
    ("light", r#"<light class="nope"/>"#),
    (
        "bodychildclass",
        r#"<body childclass="nope"><geom size=".1"/></body>"#,
    ),
    (
        "framechildclass",
        r#"<frame childclass="nope"><geom size=".1"/></frame>"#,
    ),
    ("worldframejoint", r#"<frame><joint class="nope"/></frame>"#),
    (
        "frameinertial",
        r#"<frame><body><inertial class="nope" pos="0 0 0" mass="1"/><geom size=".1"/></body></frame>"#,
    ),
    (
        "bodyfreejointinframe",
        r#"<frame><body><freejoint class="nope"/><geom size=".1"/></body></frame>"#,
    ),
    (
        "fromto0",
        r#"<geom type="capsule" fromto="0 0 0 0 0 0" size=".1"/>"#,
    ),
    (
        "sitefromto0",
        r#"<site type="capsule" fromto="0 0 0 0 0 0" size=".1"/>"#,
    ),
];

/// A document with the body tree's fault `tree`, after `defaults`, and
/// `actuator` in an `<actuator>` (review round 1 RA's set 3).
fn with_actuator(defaults: &str, tree: &str, actuator: Option<&str>) -> String {
    let actuator = actuator.map(|a| ["<actuator>", a, "</actuator>"].concat());
    [
        "<mujoco>",
        defaults,
        r#"<worldbody><body name="b"><joint name="j"/><geom size=".1"/></body>"#,
        tree,
        "</worldbody>",
        actuator.as_deref().unwrap_or(""),
        "</mujoco>",
    ]
    .concat()
}

/// A refusal this crate makes where MuJoCo 3.5.0's reader takes the actuator
/// comes after the body tree's faults MuJoCo makes: beside each, the tree's
/// fault is named as it is alone; a refusal MuJoCo's reader makes in the
/// `<actuator>`, which it reads before the `<worldbody>`, comes first — but
/// the cost: a world frame's `<joint>`, which this crate's reader refuses,
/// naming its class, before the actuator's refusal it makes after the parse
/// (ledger L353). Alone, each actuator is refused at it; of two refused this
/// crate's way, the first. Each document measured on MuJoCo 3.5.0,
/// 2026-12-04 (review round 1 RA, RW-1; the fix-diff pass FA, FW).
#[test]
fn a_refusal_this_crate_makes_where_mujoco_builds_the_actuator_comes_after_mujocos() {
    let (mut documents, mut costs, mut wrong) = (0, 0, Vec::new());
    for &(tree_name, tree) in TREE {
        let alone = load_model(&with_actuator("", tree, None))
            .err()
            .map(|e| e.to_string());
        assert!(alone.is_some(), "{tree_name} alone loads");
        for &(name, defaults, actuator, mujocos) in ACTUATORS {
            documents += 1;
            let got = load_model(&with_actuator(defaults, tree, Some(actuator)))
                .err()
                .map(|e| e.to_string());
            let cost = mujocos.is_some() && tree_name == "worldframejoint";
            costs += usize::from(cost);
            let named = match mujocos {
                Some(words) if !cost => got.as_deref().is_some_and(|e| e.contains(words)),
                _ => got == alone,
            };
            if !named {
                wrong.push(format!(
                    "{name} beside {tree_name}: {got:?}, alone {alone:?}"
                ));
            }
        }
    }
    for &(name, defaults, actuator, mujocos) in ACTUATORS {
        let got = load_model(&with_actuator(defaults, "", Some(actuator)))
            .err()
            .map(|e| e.to_string());
        let at_it = got.as_deref().is_some_and(|e| {
            e.ends_with("(actuator #0)") && mujocos.is_none_or(|words| e.contains(words))
        });
        if !at_it {
            wrong.push(format!("{name} alone: {got:?}"));
        }
    }
    let two = with_actuator(
        "",
        "",
        Some(r#"<cylinder joint="j" bias="1 2 3"/><cylinder joint="j" bias="1 0 5"/>"#),
    );
    let first = load_model(&two).err().map(|e| e.to_string());
    if !first
        .as_deref()
        .is_some_and(|e| e.ends_with("(actuator #0)"))
    {
        wrong.push(format!("two cylinders: {first:?}"));
    }
    assert_eq!((documents, costs), (120, 4));
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// An element of a two-fault document: its name in the document's name, its
/// section, and its lines.
type Element = (&'static str, &'static str, &'static [&'static str]);

/// An element with a class no `<default>` makes: its section, and its lines,
/// the class written on the line holding `class=`.
const CLASSED: &[Element] = &[
    (
        "mesh",
        "asset",
        &[r#"<mesh name="m_c" class="c_mesh" vertex="0 0 0 1 0 0 0 1 0 0 0 1"/>"#],
    ),
    (
        "material",
        "asset",
        &[r#"<material name="mat_c" class="c_material"/>"#],
    ),
    (
        "pair",
        "contact",
        &[r#"<pair class="c_pair" geom1="g0" geom2="g1"/>"#],
    ),
    (
        "connect",
        "equality",
        &[r#"<connect class="c_connect" body1="b0" body2="b1" anchor="0 0 0"/>"#],
    ),
    (
        "eqjoint",
        "equality",
        &[r#"<joint class="c_eqjoint" joint1="j0"/>"#],
    ),
    (
        "fixed",
        "tendon",
        &[
            r#"<fixed class="c_fixed">"#,
            r#"<joint joint="j0" coef="1"/>"#,
            "</fixed>",
        ],
    ),
    (
        "motor",
        "actuator",
        &[r#"<motor class="c_motor" joint="j0"/>"#],
    ),
    (
        "position",
        "actuator",
        &[r#"<position class="c_position" joint="j0"/>"#],
    ),
    (
        "wgeom",
        "worldbody",
        &[r#"<geom class="c_wgeom" size=".1"/>"#],
    ),
    (
        "bjoint",
        "worldbody",
        &[
            r#"<body name="bc">"#,
            r#"<joint class="c_bjoint"/>"#,
            r#"<geom size=".1"/>"#,
            "</body>",
        ],
    ),
    (
        "bsite",
        "worldbody",
        &[
            r#"<body name="bs">"#,
            r#"<site class="c_bsite"/>"#,
            r#"<geom size=".1"/>"#,
            "</body>",
        ],
    ),
    ("camera", "worldbody", &[r#"<camera class="c_camera"/>"#]),
    (
        "bchild",
        "worldbody",
        &[
            r#"<body name="bcc" childclass="c_bchild">"#,
            r#"<geom size=".1"/>"#,
            "</body>",
        ],
    ),
    (
        "fchild",
        "worldbody",
        &[
            r#"<frame childclass="c_fchild">"#,
            r#"<geom size=".1"/>"#,
            "</frame>",
        ],
    ),
    (
        "wjoint",
        "worldbody",
        &["<frame>", r#"<joint class="c_wjoint"/>"#, "</frame>"],
    ),
    (
        "inertial",
        "worldbody",
        &[
            "<frame>",
            r#"<body name="bi">"#,
            r#"<inertial class="c_inertial" pos="0 0 0" mass="1"/>"#,
            r#"<geom size=".1"/>"#,
            "</body>",
            "</frame>",
        ],
    ),
];

/// A fault MuJoCo 3.5.0's reader and this crate's meet: its section, and its
/// lines, the fault on the line holding `"x"` or `bogus`, or the world
/// frame's `<joint/>`. A section's own element for the sections written
/// whole ([`WHOLE`]).
const FAULTS: &[Element] = &[
    ("compiler", "compiler", &[r#"<compiler angle="bogus"/>"#]),
    ("option", "option", &[r#"<option timestep="x"/>"#]),
    ("size", "size", &[r#"<size memory="x"/>"#]),
    (
        "visual",
        "visual",
        &["<visual>", r#"<global fovy="x"/>"#, "</visual>"],
    ),
    ("statistic", "statistic", &[r#"<statistic extent="x"/>"#]),
    (
        "default",
        "default",
        &["<default>", r#"<geom size="x"/>"#, "</default>"],
    ),
    (
        "custom",
        "custom",
        &["<custom>", r#"<numeric name="n" data="x"/>"#, "</custom>"],
    ),
    (
        "material",
        "asset",
        &[r#"<material name="mat_f" rgba="x"/>"#],
    ),
    (
        "pair",
        "contact",
        &[r#"<pair geom1="g0" geom2="g1" friction="x"/>"#],
    ),
    (
        "connect",
        "equality",
        &[r#"<connect body1="b0" body2="b1" anchor="x"/>"#],
    ),
    (
        "fixed",
        "tendon",
        &[
            r#"<fixed stiffness="x">"#,
            r#"<joint joint="j0" coef="1"/>"#,
            "</fixed>",
        ],
    ),
    ("motor", "actuator", &[r#"<motor joint="j0" gear="x"/>"#]),
    ("sensor", "sensor", &[r#"<jointpos joint="j0" noise="x"/>"#]),
    ("key", "keyframe", &[r#"<key time="x"/>"#]),
    (
        "bgeom",
        "worldbody",
        &[r#"<body name="bf">"#, r#"<geom size="x"/>"#, "</body>"],
    ),
    ("wjoint", "worldbody", &["<frame>", "<joint/>", "</frame>"]),
];

/// The sections a fault's lines are whole.
const WHOLE: &[&str] = &[
    "compiler",
    "option",
    "size",
    "visual",
    "statistic",
    "default",
    "custom",
];

/// The sections in MuJoCo 3.5.0's reading order (`xml_native_reader.cc:990-1082`).
const MUJOCO_ORDER: &[&str] = &[
    "compiler",
    "option",
    "size",
    "visual",
    "statistic",
    "default",
    "extension",
    "custom",
    "asset",
    "contact",
    "deformable",
    "equality",
    "tendon",
    "actuator",
    "sensor",
    "keyframe",
    "worldbody",
];

/// The world body every document holds first in its `<worldbody>`.
const WORLD: &[&str] = &[
    r#"<body name="b0">"#,
    r#"<joint name="j0"/>"#,
    r#"<geom name="g0" size=".1"/>"#,
    "</body>",
    r#"<body name="b1" pos="1 0 0">"#,
    r#"<geom name="g1" size=".1"/>"#,
    "</body>",
];

/// A two-fault document: its text, its class's and its fault's elements, and
/// the lines of its class and its fault.
struct Pair {
    name: String,
    xml: String,
    class: Element,
    fault: Element,
    reverse: bool,
    class_first: bool,
    class_line: usize,
    fault_line: usize,
}

/// What a section holds while a document is written.
enum Item {
    Class,
    Fault,
    Default,
    Line(&'static str),
}

/// The class `class` beside the fault `fault`, written in MuJoCo's section
/// order or its reverse, the class first or the fault first where they share
/// a section; with `known`, the class made by a `<default>` (the fault's own
/// where it is one).
fn pair(class: Element, fault: Element, reverse: bool, class_first: bool, known: bool) -> Pair {
    let (cid, csec, clines) = class;
    let (fid, fsec, flines) = fault;
    let defined = format!(r#"<default class="c_{cid}"/>"#);
    let mut fault_lines: Vec<&str> = flines.to_vec();
    if known && fsec == "default" {
        fault_lines.insert(fault_lines.len() - 1, &defined);
    }
    let mut order: Vec<&str> = MUJOCO_ORDER
        .iter()
        .copied()
        .filter(|s| !["extension", "deformable"].contains(s))
        .collect();
    if reverse {
        order.reverse();
    }
    let mut lines = vec![r#"<mujoco model="p">"#.to_owned()];
    let (mut class_line, mut fault_line) = (0, 0);
    for section in order {
        let mut items: Vec<Item> = Vec::new();
        if section == "worldbody" {
            items.extend(WORLD.iter().map(|l| Item::Line(l)));
        }
        if section == csec && section == fsec {
            if class_first {
                items.extend([Item::Class, Item::Fault]);
            } else {
                items.extend([Item::Fault, Item::Class]);
            }
        } else if section == csec {
            items.push(Item::Class);
        } else if section == fsec {
            items.push(Item::Fault);
        }
        if known && fsec != "default" && section == "default" {
            items.push(Item::Default);
        }
        if items.is_empty() {
            continue;
        }
        let whole = WHOLE.contains(&section);
        if !whole {
            lines.push(format!("<{section}>"));
        }
        for item in items {
            match item {
                Item::Class => {
                    let at = clines.iter().position(|l| l.contains("class=")).unwrap();
                    class_line = lines.len() + 1 + at;
                    lines.extend(clines.iter().map(|l| (*l).to_owned()));
                }
                Item::Fault => {
                    let at = fault_lines
                        .iter()
                        .position(|l| {
                            l.contains(r#""x""#)
                                || l.contains("bogus")
                                || *l == "<joint/>"
                                || l.contains("class=")
                        })
                        .unwrap();
                    fault_line = lines.len() + 1 + at;
                    lines.extend(fault_lines.iter().map(|l| (*l).to_owned()));
                }
                Item::Default => {
                    lines.extend([
                        "<default>".to_owned(),
                        defined.clone(),
                        "</default>".to_owned(),
                    ]);
                }
                Item::Line(l) => lines.push(l.to_owned()),
            }
        }
        if !whole {
            lines.push(format!("</{section}>"));
        }
    }
    lines.push("</mujoco>".to_owned());
    let within = if csec == fsec {
        if class_first { "cf" } else { "fc" }
    } else {
        "--"
    };
    Pair {
        name: format!(
            "{}_{cid}__{fid}__{}_{within}",
            if known { "k" } else { "p" },
            if reverse { "rev" } else { "mj" }
        ),
        xml: lines.join("\n") + "\n",
        class,
        fault,
        reverse,
        class_first,
        class_line,
        fault_line,
    }
}

/// Every pair: each class beside each fault, in both section orders, both
/// ways round where they share a section.
fn pairs(known: bool) -> Vec<Pair> {
    let mut all = Vec::new();
    for &class in CLASSED {
        for &fault in FAULTS {
            let shared = class.1 == fault.1;
            for reverse in [false, true] {
                for class_first in [true, false] {
                    if class_first || shared {
                        all.push(pair(class, fault, reverse, class_first, known));
                    }
                }
            }
        }
    }
    all
}

/// A section's place in MuJoCo 3.5.0's reading order.
fn place(section: &str) -> usize {
    MUJOCO_ORDER.iter().position(|s| *s == section).unwrap()
}

/// What the parse and `load_model` each make of a pair: how it was read,
/// which of its faults the error names ([`named`]), and the error.
fn read(pair: &Pair) -> [(&'static str, &'static str, String); 2] {
    let error = |result: sim_mjcf::Result<()>| {
        result
            .err()
            .map_or_else(|| "reads".to_owned(), |e| e.to_string())
    };
    let parsed = error(parse_mjcf_str(&pair.xml).map(|_| ()));
    let loaded = error(load_model(&pair.xml).map(|_| ()));
    [
        ("parse", named(pair, &parsed), parsed),
        ("text", named(pair, &loaded), loaded),
    ]
}

/// Whether `error` names the class `c_<id>` written on line `line`.
fn names_class(error: &str, id: &str, line: usize) -> bool {
    error.starts_with(&format!(
        "unknown default class name 'c_{id}' (line {line}:"
    ))
}

/// Which of a pair's two faults an error names: its class by name and line,
/// its fault by line.
fn named(pair: &Pair, error: &str) -> &'static str {
    if names_class(error, pair.class.0, pair.class_line) {
        "class"
    } else if !error.starts_with("unknown default")
        && error.contains(&format!("(line {}:", pair.fault_line))
    {
        "fault"
    } else {
        "other"
    }
}

/// Of an unknown class and a fault both readers meet, the one MuJoCo 3.5.0's
/// reader meets first is named — the class where its section comes first in
/// MuJoCo's order or, in one section, where it is written first — but in the
/// costs: a world frame's `<joint>` with an unknown class written before a
/// section MuJoCo reads first, which this crate's reader, reading in the
/// document's order, meets first (the joint, at main; its class now), where
/// MuJoCo names the other section's fault (ledger L353: the sections' order).
#[test]
fn of_a_class_and_a_fault_the_one_mujocos_reader_meets_first_is_named() {
    let mut wrong = Vec::new();
    let mut costs = 0;
    let all = pairs(false);
    for pair in &all {
        let (csec, fsec) = (pair.class.1, pair.fault.1);
        let class_first = place(csec) < place(fsec) || (csec == fsec && pair.class_first);
        let cost = pair.class.0 == "wjoint" && pair.reverse && fsec != "worldbody";
        costs += usize::from(cost);
        let want = if class_first || cost {
            "class"
        } else {
            "fault"
        };
        for (how, got, error) in read(pair) {
            if got != want {
                wrong.push(format!(
                    "{} ({how}): want the {want}, got {error}",
                    pair.name
                ));
            }
        }
    }
    assert_eq!((all.len(), costs), (560, 14));
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// Of two classes no `<default>` makes, the one MuJoCo 3.5.0's reader looks
/// up first is named: the one whose section it reads first or, in one
/// section, the one written first — where the parse reads the document, when
/// the model is built, and where a world frame's `<joint>` (in 60 of the 480)
/// is refused by the reader, on its fault path — but the cost: a material
/// written before a mesh, whose class this crate looks up first, as it holds
/// meshes and materials apart (ledger L353).
#[test]
fn of_two_unknown_classes_the_one_mujocos_reader_meets_first_is_named() {
    let (mut documents, mut costs, mut wrong) = (0, 0, Vec::new());
    for &first in CLASSED {
        for &second in CLASSED.iter().filter(|c| c.0 != first.0) {
            for reverse in [false, true] {
                let both = pair(first, second, reverse, true, false);
                documents += 1;
                let cost = (first.0, second.0) == ("material", "mesh");
                costs += usize::from(cost);
                let id = if place(first.1) <= place(second.1) && !cost {
                    first.0
                } else {
                    second.0
                };
                let error = load_model(&both.xml).err().map(|e| e.to_string());
                let words = format!("unknown default class name 'c_{id}' (");
                if !error.as_deref().is_some_and(|e| e.starts_with(&words)) {
                    wrong.push(format!("{}: want c_{id}, got {error:?}", both.name));
                }
            }
        }
    }
    assert_eq!((documents, costs), (480, 2));
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// A class a `<default>` makes, written before or after its use, beside the
/// same faults: the fault is named, never the class (a world frame's
/// `<joint>`, a fault of its own whatever its class, left out).
#[test]
fn a_class_a_default_makes_is_not_named() {
    let mut wrong = Vec::new();
    let mut documents = 0;
    for pair in pairs(true).iter().filter(|p| p.class.0 != "wjoint") {
        documents += 1;
        for (how, got, error) in read(pair) {
            if got != "fault" {
                wrong.push(format!("{} ({how}): {error}", pair.name));
            }
        }
    }
    assert_eq!(documents, 524);
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// A class an included file's `<default>` makes is known when the main
/// file's elements are read, and an unknown class an included file writes is
/// named before a fault written after it: an element of the main file at its
/// line there (MuJoCo 3.5.0: line 4), one an included file holds at its
/// include's line (MuJoCo: line 0, its copy keeping none).
#[test]
fn a_class_an_included_file_makes_or_writes() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("inc")).unwrap();
    for (name, text) in [
        (
            "defaults.xml",
            "<mujoco>\n<default>\n<default class=\"k\"/>\n</default>\n</mujoco>\n",
        ),
        (
            "world.xml",
            "<mujoco>\n<worldbody>\n<geom class=\"nope\" size=\".1\"/>\n<geom size=\"x\"/>\n</worldbody>\n</mujoco>\n",
        ),
    ] {
        std::fs::write(dir.path().join("inc").join(name), text).unwrap();
    }
    for (main, words) in [
        (
            "<mujoco>\n<include file=\"inc/defaults.xml\"/>\n<worldbody>\n<geom class=\"k\" size=\"x\"/>\n</worldbody>\n</mujoco>\n",
            r#"bad number "x" in attribute 'size' on <geom> (line 4: worldbody > geom)"#,
        ),
        (
            "<mujoco>\n<worldbody>\n<geom size=\".1\"/>\n</worldbody>\n<include file=\"inc/world.xml\"/>\n</mujoco>\n",
            "unknown default class name 'nope' (line 5: worldbody > geom)",
        ),
    ] {
        let path = dir.path().join("main.xml");
        std::fs::write(&path, main).unwrap();
        let error = load_model_from_file(&path).err().map(|e| e.to_string());
        assert_eq!(error.as_deref(), Some(words), "{main}");
    }
}
