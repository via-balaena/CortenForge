//! What a refused document's error says: its variant, and where it was found.
//!
//! These match the error as code outside the crate must, with `{ .. }`.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{ElementKind, MjcfError, load_model, load_model_from_file};

#[test]
fn a_repeated_body_name_is_a_duplicate_name() {
    let err = load_model(
        r#"<mujoco>
            <worldbody>
                <body name="a"><geom size="0.1"/></body>
                <body name="a"><geom size="0.1"/></body>
            </worldbody>
        </mujoco>"#,
    )
    .unwrap_err();
    assert!(
        matches!(&err, MjcfError::DuplicateName { kind: ElementKind::Body, name, .. } if name == "a"),
        "{err}"
    );
}

/// A model path naming nothing, refused as MuJoCo 3.5.0's loader refuses it
/// (its words: `tests/file_bytes.rs`).
#[test]
fn a_missing_file_is_a_document_error_naming_it() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("missing.xml");
    let err = load_model_from_file(&path).unwrap_err();
    assert!(
        matches!(&err, MjcfError::Document { message, .. } if message.contains("missing.xml")),
        "{err}"
    );
}

#[test]
fn a_deprecated_composite_type_is_an_invalid_value_not_a_limitation() {
    let err = load_model(
        r#"<mujoco>
            <worldbody>
                <body><composite type="grid" count="3 3 1"><geom size="0.1"/></composite></body>
            </worldbody>
        </mujoco>"#,
    )
    .unwrap_err();
    assert!(
        !err.to_string().to_lowercase().contains("unsupported"),
        "a MuJoCo rule, not a limitation: {err}"
    );
    assert!(
        matches!(
            &err,
            MjcfError::InvalidValue { element, attribute, .. }
                if element == "composite" && attribute == "type"
        ),
        "{err}"
    );
}

#[test]
fn a_fixed_tendon_on_an_unknown_joint_is_an_undefined_reference() {
    let err = load_model(
        r#"<mujoco>
            <worldbody>
                <body><joint name="j" type="hinge"/><geom size="0.1"/></body>
            </worldbody>
            <tendon>
                <fixed name="t"><joint joint="nope" coef="1"/></fixed>
            </tendon>
        </mujoco>"#,
    )
    .unwrap_err();
    assert!(
        matches!(&err, MjcfError::UndefinedReference { kind: ElementKind::Joint, name, .. } if name == "nope"),
        "{err}"
    );
    assert!(err.to_string().contains("(tendon 't')"), "{err}");
}

#[test]
fn a_parse_error_names_its_line_and_element() {
    let err = load_model(
        "<mujoco>\n  <worldbody>\n    <body name=\"a\">\n      <geom size=\"0.1 x\"/>\n    </body>\n  </worldbody>\n</mujoco>",
    )
    .unwrap_err();
    let text = err.to_string();
    assert!(text.contains("line 4"), "{text}");
    assert!(text.contains("body 'a' > geom"), "{text}");
}

#[test]
fn a_build_error_names_an_unnamed_element_by_its_index() {
    let err = load_model(
        r#"<mujoco>
            <worldbody>
                <body><joint name="j" type="hinge"/><geom size="0.1"/></body>
            </worldbody>
            <actuator>
                <motor joint="j"/>
                <motor joint="nope"/>
            </actuator>
        </mujoco>"#,
    )
    .unwrap_err();
    let text = err.to_string();
    assert!(text.contains("actuator #1"), "{text}");
    assert!(text.contains("'nope'"), "{text}");
}

/// `xml`'s error, which must exist.
fn refusal(xml: &str) -> MjcfError {
    match load_model(xml) {
        Ok(_) => panic!("loaded: {xml}"),
        Err(err) => err,
    }
}

/// Asserts that `xml`'s error ends with the location `at`.
fn assert_located(xml: &str, at: &str) -> MjcfError {
    let err = refusal(xml);
    assert!(err.to_string().ends_with(at), "wanted {at}: {err}");
    err
}

#[test]
fn a_syntax_error_is_refused_in_mujocos_words_at_its_line() {
    // An unclosed quote on line 3: MuJoCo 3.5.0's words (measured).
    let err = refusal(
        "<mujoco>\n  <worldbody>\n    <body name=\"a>\n    </body>\n  </worldbody>\n</mujoco>",
    );
    assert!(matches!(err, MjcfError::XmlParse { .. }), "{err}");
    assert_eq!(
        err.to_string(),
        "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=3: XMLElement name=body"
    );
}

#[test]
fn a_build_error_in_a_sensor_equality_pair_or_exclude_names_it() {
    let bodies = r#"<worldbody>
            <body name="a"><joint name="j"/><geom name="g" size="0.1"/></body>
            <body name="b"><geom size="0.1"/></body>
        </worldbody>"#;
    let at = |section: &str, at: &str| {
        assert_located(&format!("<mujoco>{bodies}{section}</mujoco>"), at);
    };
    at(
        r#"<sensor><jointpos joint="j"/><jointpos joint="nope"/></sensor>"#,
        "(sensor #1)",
    );
    at(
        r#"<equality><connect name="c" body1="a" body2="nope" anchor="0 0 0"/></equality>"#,
        "(equality 'c')",
    );
    at(
        r#"<contact><pair geom1="g" geom2="nope"/></contact>"#,
        "(pair #0)",
    );
    let err = refusal(&format!(
        r#"<mujoco>{bodies}<contact><exclude body1="a" body2="b"/><exclude body1="a" body2="nope"/></contact></mujoco>"#
    ));
    assert!(
        matches!(&err, MjcfError::UndefinedReference { kind: ElementKind::Body, name, .. } if name == "nope"),
        "{err}"
    );
    assert!(err.to_string().ends_with("(exclude #1)"), "{err}");
}

#[test]
fn a_build_error_in_a_keyframe_names_it_by_its_tag() {
    assert_located(
        r#"<mujoco>
            <worldbody><body><joint/><geom size="0.1"/></body></worldbody>
            <keyframe><key name="k" qpos="1 2 3"/></keyframe>
        </mujoco>"#,
        "(key 'k')",
    );
}

/// A cable's geom is refused for its `fromto` where the composite makes it,
/// named as the geom and body the cable makes.
#[test]
fn a_cables_geom_is_named_by_the_cables_names() {
    assert_located(
        r#"<mujoco><worldbody><composite type="cable" count="5 1 1" size="1"><geom type="capsule" size="0.01"/></composite></worldbody></mujoco>"#,
        "(geom 'G0' in body 'B_first')",
    );
}

#[test]
fn an_element_without_a_name_is_named_by_its_body() {
    assert_located(
        r#"<mujoco><worldbody>
            <body name="b"><geom size="0.1"/><geom type="mesh" mesh="nope"/></body>
        </worldbody></mujoco>"#,
        "(geom #1 in body 'b')",
    );
    assert_located(
        r#"<mujoco><worldbody>
            <body name="b"><geom size="0.1"/><site type="sphere" fromto="0 0 0 0 0 1"/></body>
        </worldbody></mujoco>"#,
        "(site in body 'b')",
    );
    assert_located(
        r#"<mujoco><worldbody>
            <body name="b"><geom size="0.1"/><frame childclass="nope"/></body>
        </worldbody></mujoco>"#,
        "(frame in body 'b')",
    );
    assert_located(
        r#"<mujoco><worldbody>
            <body name="b"><joint name="j"/><joint name="j"/><geom size="0.1"/></body>
        </worldbody></mujoco>"#,
        "(joint 'j' in body 'b')",
    );
}

#[test]
fn a_tendons_bad_coefficient_names_its_joint_and_tendon() {
    // The reader refuses a written NaN first (D-NONFINITE); a model built in
    // code is checked when it is built, and that check names the joint and
    // the tendon.
    let mut mjcf = sim_mjcf::parse_mjcf_str(
        r#"<mujoco>
            <worldbody>
                <body><joint name="j0"/><joint name="j1"/><geom size="0.1"/></body>
            </worldbody>
            <tendon><fixed><joint joint="j0" coef="1"/><joint joint="j1" coef="1"/></fixed></tendon>
        </mujoco>"#,
    )
    .unwrap();
    mjcf.tendons[0].joints[1].1 = f64::NAN;
    let err = sim_mjcf::model_from_mjcf(&mjcf, None).unwrap_err();
    assert!(
        err.to_string().ends_with("(joint 'j1' in tendon #0)"),
        "{err}"
    );
    assert!(
        matches!(&err, MjcfError::NonFinite { attribute, .. } if attribute == "coef"),
        "{err}"
    );
}

#[test]
fn a_keyframe_or_an_inertial_built_in_code_is_checked_for_finite_numbers() {
    fn inertial(mjcf: &mut sim_mjcf::MjcfModel) -> &mut sim_mjcf::MjcfInertial {
        mjcf.worldbody.children[0].inertial.as_mut().unwrap()
    }
    // The reader refuses a written NaN (D-NONFINITE); a model built in code
    // is checked as the reader checks one, in its words (ledger L531).
    let built = || {
        sim_mjcf::parse_mjcf_str(
            r#"<mujoco>
                <worldbody>
                    <body><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>
                </worldbody>
                <keyframe><key time="0" qpos="0 0 0 1 0 0 0"/></keyframe>
            </mujoco>"#,
        )
        .unwrap()
    };
    let mut cases: Vec<(sim_mjcf::MjcfModel, &str, &str)> = Vec::new();
    let mut mjcf = built();
    mjcf.keyframes[0].time = f64::NAN;
    cases.push((mjcf, "key", "time"));
    let mut mjcf = built();
    mjcf.keyframes[0].qpos.as_mut().unwrap()[0] = f64::INFINITY;
    cases.push((mjcf, "key", "qpos"));
    let mut mjcf = built();
    inertial(&mut mjcf).mass = f64::NAN;
    cases.push((mjcf, "inertial", "mass"));
    let mut mjcf = built();
    inertial(&mut mjcf).diaginertia.as_mut().unwrap().y = f64::NAN;
    cases.push((mjcf, "inertial", "diaginertia"));
    for (mjcf, element, attribute) in &cases {
        let err = sim_mjcf::model_from_mjcf(mjcf, None).unwrap_err();
        assert!(
            matches!(&err, MjcfError::NonFinite { element: e, attribute: a, .. } if e == element && a == attribute),
            "{element} {attribute}: {err}"
        );
    }
}

/// A keyframe's `qpos` padded from a flexcomp point body's position past a
/// double's range is refused, naming the padded value: a class makes the
/// joints' type free, so a short key's pad for each point body's joint is
/// the body's position (`key_qpos_write`), and the point times the scale
/// overflows. MuJoCo 3.5.0 loads it, the body's position infinite, and both
/// load it without the key (registry `D-NONFINITE`; measured 2026-12-09,
/// review round 1).
#[test]
fn a_keyframe_padded_from_a_position_past_a_doubles_range_is_refused() {
    let doc = r#"<mujoco><default><joint type="free"/></default><worldbody><body name="h"><flexcomp name="f" type="direct" dim="1" point="0 0 0 1e308 0 0" element="0 1" scale="10 1 1" mass="1"><edge equality="false"/></flexcomp></body></worldbody><keyframe><key qpos="0"/></keyframe></mujoco>"#;
    assert_eq!(
        load_model(doc).unwrap_err().to_string(),
        "qpos[3] on <key> is not finite (inf) (key #0)"
    );
    let unpadded = doc.replace(r#"<keyframe><key qpos="0"/></keyframe>"#, "");
    assert!(load_model(&unpadded).is_ok());
}

#[test]
fn a_mocap_body_or_composite_error_names_its_element() {
    assert_located(
        r#"<mujoco><worldbody>
            <body name="a"><geom size="0.1"/><body name="m" mocap="true"><geom size="0.1"/></body></body>
        </worldbody></mujoco>"#,
        "(body 'm')",
    );
    assert_located(
        r#"<mujoco><worldbody>
            <body name="holder"><composite type="grid" count="3 3 1"><geom size="0.1"/></composite></body>
        </worldbody></mujoco>"#,
        "(body 'holder')",
    );
}

#[test]
fn a_height_field_built_in_code_without_its_rows_names_it() {
    // An elevation beside counts whose product does not match it is refused
    // first, as MuJoCo 3.5.0's compiler refuses the same field built through
    // its spec (measured: nrow 0, ncol 2 and four values), naming the field.
    let mut model = sim_mjcf::parse_mjcf_str(
        r#"<mujoco>
            <asset><hfield name="h" nrow="2" ncol="2" size="1 1 1 0.1" elevation="1 2 3 4"/></asset>
            <worldbody><geom type="hfield" hfield="h"/></worldbody>
        </mujoco>"#,
    )
    .unwrap();
    model.hfields[0].nrow = 0;
    let err = sim_mjcf::model_from_mjcf(&model, None).unwrap_err();
    assert_eq!(
        err.to_string(),
        "elevation data length must match nrow*ncol (hfield 'h')"
    );
    // Its length is checked before its sizes, as MuJoCo checks them.
    model.hfields[0].nrow = 2;
    model.hfields[0].size[2] = 0.0;
    model.hfields[0].elevation = Some(vec![1.0, 2.0, 3.0]);
    let err = sim_mjcf::model_from_mjcf(&model, None).unwrap_err();
    assert_eq!(
        err.to_string(),
        "elevation data length must match nrow*ncol (hfield 'h')"
    );
}

#[test]
fn a_height_field_built_in_code_with_a_nan_size_is_refused() {
    // MuJoCo 3.5.0's size check (`size <= 0`) passes a NaN; a geom on the
    // field is refused, as MuJoCo checks each geom's size once it is set
    // (`user_objects.cc:3772-3776`; each measured through MuJoCo's spec, a
    // NaN in any of the field's four sizes). A field no geom names MuJoCo
    // compiles; this crate refuses it, once the fields compile, in the words
    // its reader refuses a NaN written in (registry `D-NONFINITE`, ledger
    // L531): only a model built in code holds one.
    let mut model = sim_mjcf::parse_mjcf_str(
        r#"<mujoco>
            <asset><hfield name="h" nrow="2" ncol="2" size="1 1 1 0.1" elevation="1 2 3 4"/></asset>
            <worldbody><geom type="hfield" hfield="h"/></worldbody>
        </mujoco>"#,
    )
    .unwrap();
    for place in 0..4 {
        let mut model = model.clone();
        model.hfields[0].size[place] = f64::NAN;
        let err = sim_mjcf::model_from_mjcf(&model, None).unwrap_err();
        assert_eq!(
            err.to_string(),
            "nan size in geom (geom #0 in body 'world')",
            "size {place}"
        );
    }
    // A NaN before an infinity: MuJoCo meets the NaN, on the geom (measured
    // through its spec, "NaN inf"); the infinity is not named.
    let mut nan_inf = model.clone();
    nan_inf.hfields[0].size[..2].copy_from_slice(&[f64::NAN, f64::INFINITY]);
    let err = sim_mjcf::model_from_mjcf(&nan_inf, None).unwrap_err();
    assert_eq!(
        err.to_string(),
        "nan size in geom (geom #0 in body 'world')"
    );
    // The geom's own size, which the field sets, MuJoCo's compiler never
    // meets (its spec compiles it, measured): refused in the reader's words.
    let mut own = model.clone();
    own.worldbody.geoms[0].size = sim_mjcf::Prefix::new(&[f64::NAN]);
    let err = sim_mjcf::model_from_mjcf(&own, None).unwrap_err();
    assert_eq!(
        err.to_string(),
        "size on <geom> is not finite (NaN) (geom #0 in body 'world')"
    );
    model.hfields[0].size[0] = f64::NAN;
    model.worldbody.geoms.clear();
    let err = sim_mjcf::model_from_mjcf(&model, None).unwrap_err();
    assert_eq!(
        err.to_string(),
        "size on <hfield> is not finite (NaN) (hfield 'h')"
    );
}

#[test]
fn a_nan_sized_height_fields_geom_is_refused_in_mujocos_order() {
    // MuJoCo 3.5.0 checks a geom's size once it is set, after its condim
    // (`user_objects.cc:3651-3654`, `:3772`) and before a negative density
    // (`:3805-3807`), and before any later geom, body or site: the same
    // geom's condim is named first, the size before a negative density on a
    // moving body and before a later geom's orientation (each measured
    // through MuJoCo's spec).
    for (worldbody, words) in [
        (
            r#"<geom name="hg" type="hfield" hfield="h" condim="2"/>"#,
            "invalid condim in geom (geom 'hg' in body 'world')",
        ),
        (
            r#"<body pos="0 0 1"><joint/><geom name="hg" type="hfield" hfield="h" density="-1"/><geom size="0.1"/></body>"#,
            "nan size in geom (geom 'hg' in body #1)",
        ),
        (
            r#"<geom name="hg" type="hfield" hfield="h"/><geom size="0.1" axisangle="0 0 0 1"/>"#,
            "nan size in geom (geom 'hg' in body 'world')",
        ),
    ] {
        let err = nan_sized_field(worldbody, "").unwrap_err();
        assert_eq!(err.to_string(), words, "{worldbody}");
    }
}

#[test]
fn a_nan_sized_height_fields_geom_is_named_before_an_earlier_geoms_as_ledgered() {
    // MuJoCo names an earlier geom's condim or user data, each checked as
    // that geom is compiled (`user_objects.cc:3639-3655`); this crate checks
    // both once every geom is built and refuses the NaN as it builds the
    // height field's geom, so it names the NaN (ledger L353; each measured
    // through MuJoCo's spec).
    for (worldbody, size) in [
        (
            r#"<geom name="a" size="0.1" condim="2"/><geom name="hg" type="hfield" hfield="h"/>"#,
            "",
        ),
        (
            r#"<geom name="a" size="0.1" user="1 2"/><geom name="hg" type="hfield" hfield="h"/>"#,
            r#"<size nuser_geom="1"/>"#,
        ),
    ] {
        let err = nan_sized_field(worldbody, size).unwrap_err();
        assert_eq!(
            err.to_string(),
            "nan size in geom (geom 'hg' in body 'world')",
            "{worldbody}"
        );
    }
}

/// A document's model whose height field `h`, 2 × 2, has a first size that
/// is not a number, built in code from `worldbody` and `size` (a `<size>`
/// element or "").
fn nan_sized_field(worldbody: &str, size: &str) -> sim_mjcf::Result<sim_core::Model> {
    let mut model = sim_mjcf::parse_mjcf_str(&format!(
        r#"<mujoco>{size}<asset><hfield name="h" nrow="2" ncol="2" size="1 1 1 0.1" elevation="1 2 3 4"/></asset><worldbody>{worldbody}</worldbody></mujoco>"#
    ))
    .unwrap();
    model.hfields[0].size[0] = f64::NAN;
    sim_mjcf::model_from_mjcf(&model, None)
}

#[test]
fn a_sensor_built_in_code_with_no_object_beside_a_height_fields_fault_names_the_field() {
    // A model built in code has no reader: MuJoCo 3.5.0's spec names the
    // height field's fault, which its compiler meets before the sensors
    // (measured), and so does this crate, which meets the sensor's as it
    // builds the sensors; a document read names the sensor's first.
    let mut model = sim_mjcf::parse_mjcf_str(
        r#"<mujoco><asset><hfield name="h" size="1 1 0.5 0.1"/></asset><worldbody><geom name="hf" type="hfield" hfield="h"/><body name="b" pos="0 0 1"><joint name="j" type="hinge"/><geom name="g" size="0.1"/></body></worldbody><sensor><jointpos joint="j"/></sensor></mujoco>"#,
    )
    .unwrap();
    model.sensors[0].objname = None;
    let err = sim_mjcf::model_from_mjcf(&model, None).unwrap_err();
    assert_eq!(err.to_string(), "hfield not specified (hfield 'h')");
}

#[test]
fn an_actuator_error_raised_while_building_names_the_actuator() {
    // The reader refuses the keyword first; a model built in code reaches the
    // builder, which refuses it with the same words and names the actuator.
    let mut mjcf = sim_mjcf::parse_mjcf_str(
        r#"<mujoco>
            <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
            <actuator>
                <motor joint="j"/>
                <general joint="j"/>
            </actuator>
        </mujoco>"#,
    )
    .unwrap();
    mjcf.actuators[1].gaintype = Some("bogus".to_owned());
    let err = sim_mjcf::model_from_mjcf(&mjcf, None).unwrap_err();
    assert!(err.to_string().ends_with("(actuator #1)"), "{err}");
    assert!(
        matches!(&err, MjcfError::InvalidKeyword { attribute, value, .. }
            if attribute == "gaintype" && value == "bogus"),
        "{err}"
    );
}

#[test]
fn a_nan_option_or_spring_length_is_non_finite() {
    let err = refusal(r#"<mujoco><option gravity="0 0 nan"/><worldbody/></mujoco>"#);
    assert!(
        matches!(&err, MjcfError::NonFinite { element, attribute, .. }
            if element == "option" && attribute == "gravity"),
        "{err}"
    );
    let err = refusal(
        r#"<mujoco>
            <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
            <tendon><fixed springlength="nan"><joint joint="j" coef="1"/></fixed></tendon>
        </mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::NonFinite { element, attribute, .. }
            if element == "fixed" && attribute == "springlength"),
        "{err}"
    );
}

#[test]
fn a_reader_that_knows_its_attribute_names_it() {
    let err = refusal(
        r#"<mujoco><worldbody><body gravcomp="x"><geom size="0.1"/></body></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::BadNumber { element, attribute, value, .. }
            if element == "body" && attribute == "gravcomp" && value == "x"),
        "{err}"
    );
    let err = refusal(
        r#"<mujoco><worldbody><geom size="0.1" fluidshape="ellipsoid" fluidcoef="1 2 3 4 5 6"/></worldbody></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::WrongValueCount { element, attribute, found: 6, .. }
            if element == "geom" && attribute == "fluidcoef"),
        "{err}"
    );
    assert!(
        err.to_string()
            .contains("in attribute 'fluidcoef' on <geom>"),
        "{err}"
    );
    let err = refusal(
        r#"<mujoco><asset><hfield name="h" nrow="2" ncol="2" size="1 1 1"/></asset><worldbody/></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::WrongValueCount { element, attribute, found: 3, .. }
            if element == "hfield" && attribute == "size"),
        "{err}"
    );
}

#[test]
fn a_rule_on_an_elements_value_names_the_element_by_its_tag() {
    // nuser_jnt's errors are a <joint>'s, not a "jnt"'s.
    let err = refusal(
        r#"<mujoco>
            <size nuser_jnt="1"/>
            <worldbody><body><joint name="j" user="1 2"/><geom size="0.1"/></body></worldbody>
        </mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::InvalidValue { element, attribute, .. }
            if element == "joint" && attribute == "user"),
        "{err}"
    );
    // A muscle's parameter checks are on the <general> that names it.
    let err = refusal(
        r#"<mujoco>
            <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
            <actuator>
                <general joint="j" dyntype="hillmuscle" gaintype="hillmuscle" biastype="hillmuscle"
                         gainprm="1 1 1 1 0"/>
            </actuator>
        </mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::InvalidValue { element, attribute, .. }
            if element == "general" && attribute == "gainprm"),
        "{err}"
    );
}

#[test]
fn a_body_without_a_name_is_named_by_its_index() {
    // The world is body #0.
    assert_located(
        r#"<mujoco><worldbody>
            <body><geom size="0.1"/><geom type="mesh" mesh="nope"/></body>
        </worldbody></mujoco>"#,
        "(geom #1 in body #1)",
    );
    assert_located(
        r#"<mujoco><worldbody>
            <body><geom size="0.1"/><body mocap="true"><geom size="0.1"/></body></body>
        </worldbody></mujoco>"#,
        "(body #2)",
    );
}

#[test]
fn a_default_classs_fluidcoef_of_the_wrong_length_names_it() {
    let err = refusal(
        r#"<mujoco><default><geom fluidshape="ellipsoid" fluidcoef="1 2 3 4 5 6"/></default><worldbody/></mujoco>"#,
    );
    assert!(
        matches!(&err, MjcfError::WrongValueCount { element, attribute, found: 6, .. }
            if element == "geom" && attribute == "fluidcoef"),
        "{err}"
    );
}

#[test]
fn an_actuators_actdim_is_refused_as_not_read() {
    // MuJoCo 3.5.0 gives a user-dynamics actuator the written number of
    // activations; sim-mjcf gives every stateful actuator one.
    for xml in [
        r#"<mujoco>
            <worldbody><body><joint name="j"/><geom size="0.1"/></body></worldbody>
            <actuator><general joint="j" dyntype="user" actdim="2"/></actuator>
        </mujoco>"#,
        r#"<mujoco><default><general actdim="1"/></default><worldbody/></mujoco>"#,
    ] {
        let err = refusal(xml);
        assert!(
            matches!(&err, MjcfError::Unsupported { feature, .. } if feature.contains("actdim")),
            "{err}"
        );
    }
}

#[test]
fn a_syntax_error_in_a_document_with_includes_names_its_line() {
    // The document is read before its includes are expanded, as MuJoCo 3.5.0
    // reads it (measured: its words).
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(
        dir.path().join("part.xml"),
        r#"<mujoco><option timestep="0.01"/></mujoco>"#,
    )
    .unwrap();
    let path = dir.path().join("main.xml");
    std::fs::write(
        &path,
        "<mujoco>\n  <include file=\"part.xml\"/>\n  <worldbody>\n    <body name=\"a>\n    </body>\n  </worldbody>\n</mujoco>",
    )
    .unwrap();
    let err = load_model_from_file(&path).unwrap_err();
    assert!(matches!(err, MjcfError::XmlParse { .. }), "{err}");
    assert_eq!(
        err.to_string(),
        "XML parse error 7: Error=XML_ERROR_PARSING_ATTRIBUTE ErrorID=7 (0x7) Line number=4: XMLElement name=body"
    );
}

/// A rangefinder's `data` read as MuJoCo 3.5.0 reads it: words of its map,
/// none twice, in the map's order (MuJoCo's messages, but the word, which
/// MuJoCo prints as `(null)`). Any word but `dist` is not supported: sim-core
/// computes a distance only (D-RANGEFINDER-DATA, ledger L270), where the
/// parent loaded `data="dist normal"` with one value and MuJoCo's has four.
#[test]
fn a_rangefinders_data_is_read_as_mujoco_reads_it() {
    let doc = |data: &str| {
        format!(
            r#"<mujoco><worldbody><body><joint name="j" type="hinge"/><geom size="0.1"/><site name="s"/></body></worldbody>
<sensor><rangefinder site="s" data="{data}"/><jointpos joint="j"/></sensor></mujoco>"#
        )
    };
    for data in ["dist normal", "dir", "depth", "origin point"] {
        let err = load_model(&doc(data)).expect_err(data);
        assert!(
            matches!(err, MjcfError::Unsupported { .. }),
            "{data}: {err}"
        );
        assert!(err.to_string().contains(data), "{data}: {err}");
    }
    for (data, message) in [
        (
            "normal dist",
            "data attributes must be in order: dist, dir, origin, point, normal, depth",
        ),
        ("dist dist", "duplicate keyword: 'dist'"),
        ("bogus", "invalid keyword \"bogus\""),
    ] {
        let err = load_model(&doc(data)).expect_err(data).to_string();
        assert!(err.contains(message), "{data}: {err}");
    }
    for data in ["dist", ""] {
        let model = load_model(&doc(data)).expect(data);
        assert_eq!(model.sensor_dim, [1, 1], "{data}");
    }
    // MuJoCo checks the attachment before the data.
    let err = load_model(
        r#"<mujoco><worldbody><body><geom size="0.1"/></body></worldbody>
<sensor><rangefinder data="bogus"/></sensor></mujoco>"#,
    )
    .expect_err("no site")
    .to_string();
    assert!(
        err.contains("rangefinder requires exactly one of 'site' or 'camera'"),
        "{err}"
    );
}

/// A composite's or a flexcomp's child, which the reader reads after the
/// element's other children (in MuJoCo 3.5.0's order, whatever the
/// document's), is named at its own line and path, and a fault MuJoCo names
/// at the composite or the flexcomp at it (Rigid-loading PR RL-12a3d: a
/// joint's fault was named at the geom after it, an edge's at the contact).
#[test]
fn a_child_read_after_its_siblings_is_named_at_itself() {
    let cable = |children: &str| {
        format!(
            "<mujoco><worldbody>\n<composite type=\"cable\" count=\"4 1 1\" curve=\"s\" size=\"1\">\n{children}\n</composite></worldbody></mujoco>"
        )
    };
    let flexcomp = |children: &str| {
        format!(
            "<mujoco><worldbody>\n<flexcomp name=\"f\" type=\"grid\" count=\"2 2 1\" spacing=\".1 .1 .1\" dim=\"2\">\n{children}\n</flexcomp></worldbody></mujoco>"
        )
    };
    let geom = r#"<geom type="capsule" size=".01"/>"#;
    let limited = r#"type="cable" curve="s" count="4 1 1" size="1" initial="none" limited="false""#;
    for (xml, at) in [
        (
            cable(&format!("<joint damping=\"1\"/>\n{geom}")),
            "(line 3: worldbody > composite > joint)",
        ),
        (
            cable(&format!("{geom}\n<joint kind=\"main\" damping=\"x\"/>")),
            "(line 4: worldbody > composite > joint)",
        ),
        (
            cable(&format!("<skin group=\"9\"/>\n{geom}")),
            "(line 3: worldbody > composite > skin)",
        ),
        (
            cable(&format!(
                "<joint kind=\"main\"/>\n<joint kind=\"main\"/>\n{geom}"
            )),
            "(line 2: worldbody > composite)",
        ),
        (
            flexcomp("<edge equality=\"bogus\"/>\n<pin id=\"0\"/>\n<contact condim=\"3\"/>"),
            "(line 3: worldbody > flexcomp 'f' > edge)",
        ),
        (
            flexcomp("<pin id=\"x\"/>\n<contact condim=\"3\"/>"),
            "(line 3: worldbody > flexcomp 'f' > pin)",
        ),
        (
            flexcomp("<edge equality=\"true\"/>\n<elasticity elastic2d=\"stretch\"/>"),
            "(line 2: worldbody > flexcomp 'f')",
        ),
        // A child the composite does not take is named where the reader
        // meets it, the composite's own attribute at the composite.
        (
            cable(&format!(
                "<plugin plugin=\"mujoco.elasticity.cable\"/>\n{geom}"
            )),
            "(line 3: worldbody > composite > plugin)",
        ),
        // Of two, the first (fix-diff FA-4, its X24).
        (
            cable(&format!(
                "<plugin plugin=\"mujoco.elasticity.cable\"/>\n<plugin plugin=\"mujoco.elasticity.cable\"/>\n{geom}"
            )),
            "(line 3: worldbody > composite > plugin)",
        ),
        (
            format!(
                "<mujoco><worldbody><frame>\n<composite {limited}>\n<joint kind=\"main\" range=\"0 0.5\"/>\n{geom}\n</composite></frame></worldbody></mujoco>"
            ),
            "(line 2: worldbody > frame > composite)",
        ),
    ] {
        assert_located(&xml, at);
    }
}
