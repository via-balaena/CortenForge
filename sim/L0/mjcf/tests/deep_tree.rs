//! Deep documents and trees: loaded on the loader's own stack, refused past
//! the depths it takes, and walked without recursing.
//!
//! A file of its own, so a stack overflow aborts this binary only.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_mjcf::{
    MjcfBody, MjcfError, MjcfFrame, MjcfJoint, MjcfModel, load_model, load_model_from_file,
    model_from_mjcf, parse_mjcf_str, validate,
};

/// `n` bodies nested in the worldbody (the root `<mujoco>` at depth 1, the
/// worldbody at 2, body `k` at `2 + k`), each holding a `<geom/>` when
/// `geoms`; the innermost self-closing when `self_closing`.
fn nested_bodies(n: usize, geoms: bool, self_closing: bool) -> String {
    let mut xml = String::from("<mujoco><worldbody>");
    for k in 0..n {
        let last = k + 1 == n;
        if last && self_closing {
            xml.push_str("<body/>");
        } else {
            xml.push_str("<body>");
            if geoms {
                xml.push_str(r#"<geom size="0.1"/>"#);
            }
        }
    }
    for k in 0..n {
        if !(k == 0 && self_closing) {
            xml.push_str("</body>");
        }
    }
    xml.push_str("</worldbody></mujoco>");
    xml
}

#[test]
fn the_deepest_document_mujoco_loads_loads_from_a_small_thread() {
    // 496 nested bodies each with a geom: the deepest MuJoCo 3.5.0 loads. Its
    // parse alone took 3,327 KB of stack in this profile (research A4 §1.4).
    let xml = nested_bodies(496, true, false);
    let model = std::thread::Builder::new()
        .stack_size(256 << 10)
        .spawn(move || load_model(&xml).map(|m| m.nbody))
        .unwrap()
        .join()
        .unwrap();
    assert_eq!(model.unwrap(), 497);
}

/// MuJoCo 3.5.0's words for a document nested past its XML reader's limit
/// (measured).
const TOO_DEEP: &str = "XML parse error 18: Error=XML_ELEMENT_DEPTH_EXCEEDED ErrorID=18 (0x12) Line number=1: Element nesting is too deep.";

fn refusal(xml: &str) -> Option<String> {
    load_model(xml).err().map(|e| e.to_string())
}

#[test]
fn a_document_nests_as_deep_as_mujocos_reader_takes() {
    // Not self-closing: the innermost body at depth 498 loads, at 499 is
    // refused (measured, each of the four).
    assert_eq!(refusal(&nested_bodies(496, false, false)), None);
    assert_eq!(
        refusal(&nested_bodies(497, false, false)).as_deref(),
        Some(TOO_DEEP)
    );
    // Self-closing at depth 499 loads; one at 500 sits in a body at 499 that
    // is not self-closing, refused first.
    assert_eq!(refusal(&nested_bodies(497, false, true)), None);
    assert_eq!(
        refusal(&nested_bodies(498, false, true)).as_deref(),
        Some(TOO_DEEP)
    );
}

#[test]
fn a_chain_of_nested_includes_loads_from_a_small_thread() {
    // 1000 files, each including the next: the expansion recurses once per
    // file, on the loader's stack. The spliced document is shallow.
    let dir = tempfile::tempdir().unwrap();
    for k in 0..1000 {
        let inner = if k == 999 {
            r#"<worldbody><body><geom size="0.1"/></body></worldbody>"#.to_owned()
        } else {
            format!(r#"<include file="part{}.xml"/>"#, k + 1)
        };
        std::fs::write(
            dir.path().join(format!("part{k}.xml")),
            format!("<mujoco>{inner}</mujoco>"),
        )
        .unwrap();
    }
    let main = dir.path().join("main.xml");
    std::fs::write(&main, r#"<mujoco><include file="part0.xml"/></mujoco>"#).unwrap();
    let nbody = std::thread::Builder::new()
        .stack_size(256 << 10)
        .spawn(move || load_model_from_file(&main).map(|m| m.nbody))
        .unwrap()
        .join()
        .unwrap();
    assert_eq!(nbody.unwrap(), 2);
}

#[test]
fn the_depth_rule_reads_the_document_after_its_includes_are_spliced() {
    // 300 nested bodies, the innermost including a file of 300 more. MuJoCo
    // 3.5.0 checks each file and loads it (nbody 601, measured); the loader
    // checks the spliced document, 600 deep.
    let dir = tempfile::tempdir().unwrap();
    let part = format!(
        "<mujoco>{}{}</mujoco>",
        "<body>".repeat(300),
        "</body>".repeat(300)
    );
    std::fs::write(dir.path().join("deep_part.xml"), part).unwrap();
    let main = format!(
        r#"<mujoco><worldbody>{}<include file="deep_part.xml"/>{}</worldbody></mujoco>"#,
        "<body>".repeat(300),
        "</body>".repeat(300)
    );
    let path = dir.path().join("main.xml");
    std::fs::write(&path, main).unwrap();
    let err = load_model_from_file(&path).unwrap_err();
    assert!(
        matches!(err, MjcfError::TooDeep { limit: 498, .. }),
        "{err}"
    );
    // Located in the spliced document, at the element past the limit, as
    // main's quick-xml check located it (round 1 RW-1, RB-1).
    assert_eq!(
        err.to_string(),
        format!(
            "nested deeper than 498 (line 1: … >{})",
            " body >".repeat(7) + " body"
        ),
    );
}

/// A chain of `n` bodies built in code without recursing, the innermost
/// holding a joint "deep".
fn chain(n: usize) -> MjcfModel {
    let mut inner = MjcfBody::new(format!("b{}", n - 1))
        .with_joint(MjcfJoint::hinge("deep", nalgebra::Vector3::z()));
    for k in (0..n - 1).rev() {
        let mut outer = MjcfBody::new(format!("b{k}"));
        outer.children.push(inner);
        inner = outer;
    }
    MjcfModel::new("chain").with_body(inner)
}

/// `f` on a thread with a stack that holds a deep tree's clone and drop.
fn on_big_stack<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
    std::thread::Builder::new()
        .stack_size(256 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap()
}

#[test]
fn a_tree_built_in_code_deeper_than_4096_is_refused() {
    // 100,000 deep: past the limit, and too deep for the loader's own stack
    // to clone, so model_from_mjcf must refuse it before cloning (with the
    // guard moved after the clone, this binary aborts). Its walks fit, so
    // where validate's guard sits is not tested here.
    on_big_stack(|| {
        let model = chain(100_000);
        for err in [
            model_from_mjcf(&model, None).unwrap_err(),
            validate(&model).unwrap_err(),
        ] {
            assert!(
                matches!(err, MjcfError::TooDeep { limit: 4096, .. }),
                "{err}"
            );
        }
        // At the limit the depth guard passes (the worldbody's children at 1).
        assert!(validate(&chain(4096)).is_ok());
    });
}

#[test]
fn frames_count_toward_a_trees_depth() {
    // 5000 frames, each in the one before, in the worldbody: past 4096.
    on_big_stack(|| {
        let mut model = MjcfModel::new("m");
        let mut inner = MjcfFrame::default();
        for _ in 1..5000 {
            let mut outer = MjcfFrame::default();
            outer.frames.push(inner);
            inner = outer;
        }
        model.worldbody.frames.push(inner);
        let err = model_from_mjcf(&model, None).unwrap_err();
        assert!(
            matches!(err, MjcfError::TooDeep { limit: 4096, .. }),
            "{err}"
        );
    });
}

#[test]
fn a_lookup_finds_the_first_of_two_alike_names_depth_first() {
    // Built in code, two bodies named "x" and two joints named "j": the first
    // depth first is a's first child, not the one inside y.
    let model = MjcfModel::new("m").with_body(
        MjcfBody::new("a")
            .with_child(
                MjcfBody::new("x").with_joint(MjcfJoint::hinge("j", nalgebra::Vector3::z())),
            )
            .with_child(MjcfBody::new("y").with_child(
                MjcfBody::new("x").with_joint(MjcfJoint::hinge("j", nalgebra::Vector3::x())),
            )),
    );
    // The first hinges about z, the one inside y about x.
    let z = Some(nalgebra::Vector3::z());
    assert_eq!(model.body("x").unwrap().joints[0].axis, z);
    assert_eq!(model.joint("j").unwrap().axis, z);
}

#[test]
fn a_lookup_finds_the_first_of_two_alike_top_level_bodies() {
    // Two bodies named "x" directly in the worldbody, each with a joint "j":
    // the first written is found, as below the top.
    let model = MjcfModel::new("m")
        .with_body(MjcfBody::new("x").with_joint(MjcfJoint::hinge("j", nalgebra::Vector3::z())))
        .with_body(MjcfBody::new("x").with_joint(MjcfJoint::hinge("j", nalgebra::Vector3::x())));
    let z = Some(nalgebra::Vector3::z());
    assert_eq!(model.body("x").unwrap().joints[0].axis, z);
    assert_eq!(model.joint("j").unwrap().axis, z);
}

#[test]
fn a_body_and_a_joint_are_found_at_the_bottom_of_a_deep_tree_from_a_small_thread() {
    // Dropped on a big stack, searched from 256 KiB.
    on_big_stack(|| {
        let model = chain(100_000);
        std::thread::scope(|scope| {
            std::thread::Builder::new()
                .stack_size(256 << 10)
                .spawn_scoped(scope, || {
                    assert_eq!(
                        model.body("b99999").map(|b| b.name.as_str()),
                        Some("b99999")
                    );
                    assert_eq!(model.joint("deep").map(|j| j.name.as_str()), Some("deep"));
                    assert!(model.body("absent").is_none());
                })
                .unwrap()
                .join()
                .unwrap();
        });
    });
}

#[test]
fn all_bodies_lists_every_level_breadth_first() {
    let model = MjcfModel::new("m").with_body(
        MjcfBody::new("a")
            .with_child(MjcfBody::new("b").with_child(MjcfBody::new("c")))
            .with_child(MjcfBody::new("d")),
    );
    let names: Vec<&str> = model.all_bodies().iter().map(|b| b.name.as_str()).collect();
    assert_eq!(names, ["a", "b", "d", "c"]);
}

#[test]
fn a_wide_document_is_not_a_deep_one() {
    // 600 sibling bodies: more elements than the depth limit, none nested.
    let xml = format!(
        "<mujoco><worldbody>{}</worldbody></mujoco>",
        r#"<body><geom size="0.1"/></body>"#.repeat(600)
    );
    assert_eq!(load_model(&xml).unwrap().nbody, 601);
}

/// A body holding a cable of 4097 vertices, which make 4096 bodies.
const CABLE_OF_4096_BODIES: &str = r#"<mujoco>
            <worldbody>
                <body name="holder">
                    <composite type="cable" count="4097 1 1" curve="s" size="1 0 0">
                        <geom type="capsule" size="0.01"/>
                    </composite>
                </body>
            </worldbody>
        </mujoco>"#;

#[test]
fn a_cable_that_nests_past_4096_below_its_body_is_refused_after_expansion() {
    // 4097 vertices make 4096 bodies, each within the cable's own limit; in a
    // body they nest to 4097, refused by the tree guard once expanded.
    let err = load_model(CABLE_OF_4096_BODIES).unwrap_err();
    assert!(
        matches!(err, MjcfError::TooDeep { limit: 4096, .. }),
        "{err}"
    );
}

#[test]
fn a_cable_below_a_tree_at_the_depth_limit_is_refused_for_its_depth() {
    // A chain of 4095 bodies built in code, the innermost holding the cable:
    // 8191 levels, which expanding frames walks before the depth guard.
    let err = on_big_stack(|| {
        let cable = parse_mjcf_str(CABLE_OF_4096_BODIES)
            .unwrap()
            .worldbody
            .children
            .remove(0)
            .composites
            .remove(0);
        let mut inner = MjcfBody::new("b4094");
        inner.composites.push(cable);
        for k in (0..4094).rev() {
            let mut outer = MjcfBody::new(format!("b{k}"));
            outer.children.push(inner);
            inner = outer;
        }
        model_from_mjcf(&MjcfModel::new("deep").with_body(inner), None).unwrap_err()
    });
    assert!(
        matches!(err, MjcfError::TooDeep { limit: 4096, .. }),
        "{err}"
    );
}

#[test]
fn a_cable_too_long_to_nest_is_refused_before_it_is_built() {
    let err = load_model(
        r#"<mujoco>
            <worldbody>
                <body name="rope">
                    <composite type="cable" count="5000 1 1" size="1 0 0">
                        <geom type="capsule" size="0.01"/>
                    </composite>
                </body>
            </worldbody>
        </mujoco>"#,
    )
    .unwrap_err();
    assert!(
        matches!(err, MjcfError::TooDeep { limit: 4096, .. }),
        "{err}"
    );
    assert!(err.to_string().contains("(body 'rope')"), "{err}");
}

/// The depth error names the line tinyxml2 stood at when it met the limit,
/// past a start tag that spans lines (fix-diff FA-4; measured: MuJoCo 3.5.0
/// `Line number=995` for 498 bodies, each `<body` and its `>` two lines apart).
#[test]
fn the_depth_error_names_the_line_the_reader_stood_at() {
    let xml = format!(
        "<mujoco><worldbody>{}{}</worldbody></mujoco>",
        "<body\n\n>".repeat(498),
        "</body>".repeat(498)
    );
    assert_eq!(
        refusal(&xml).as_deref(),
        Some(
            "XML parse error 18: Error=XML_ELEMENT_DEPTH_EXCEEDED ErrorID=18 (0x12) Line number=995: Element nesting is too deep."
        )
    );
}
