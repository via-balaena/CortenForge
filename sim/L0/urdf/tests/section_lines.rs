//! A URDF's refusal of a `<mujoco>` section, of an element written twice and
//! of `<compiler>`'s `angle`, `eulerseq` and `discardvisual` names the URDF's
//! line, as MuJoCo 3.5.0 names it (ledger L464): a section's attribute at its
//! element's line, a tag over two lines at its first, an element written twice
//! at the first's. Each document was measured on MuJoCo 3.5.0, by path; the
//! line pinned here is read from its refusal (RL-12c5's start set, s01-s07 and
//! t01-t10, and `twin_s.py`'s documents, measured twice).

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_urdf::load_urdf_model;

/// What a document makes: a model, or a refusal naming a line (`None`: it
/// names none).
#[derive(Debug, PartialEq)]
enum Made {
    Loads,
    Refused(Option<usize>),
}

/// Each document, by its measured name, and what MuJoCo 3.5.0 makes of it.
const CASES: &[(&str, &str, Made)] = &[
    (
        "s01_one_line",
        "<robot name=\"r\"><mujoco><option timestep=\"x\"/></mujoco><link name=\"a\"><inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial></link></robot>",
        Made::Refused(Some(1)),
    ),
    (
        "s02_lines",
        "<robot name=\"r\">\n  <!-- one -->\n\n  <link name=\"a\">\n  </link>\n  <mujoco>\n    <compiler/>\n    <option timestep=\"x\"/>\n  </mujoco>\n</robot>\n",
        Made::Refused(Some(8)),
    ),
    (
        "s03_compiler_angle",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler angle=\"nope\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "s04_unknown_attribute",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option foo=\"1\"/>\n</mujoco>\n</robot>\n",
        Made::Loads,
    ),
    (
        "s05_tag_over_lines",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option\n  timestep=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "s06_crlf",
        "<robot name=\"r\">\r\n<link name=\"a\"/>\r\n<mujoco>\r\n\r\n<option timestep=\"x\"/>\r\n</mujoco>\r\n</robot>\r\n",
        Made::Refused(Some(5)),
    ),
    (
        "s07_second_section",
        "<robot name=\"r\">\n<mujoco>\n<compiler/>\n</mujoco>\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(2)),
    ),
    (
        "t01_flag_child",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"0.002\">\n\n<flag gravity=\"nope\"/>\n</option>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(6)),
    ),
    (
        "t02_size",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n\n<size memory=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(5)),
    ),
    (
        "t03_compiler_value",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler\n meshdir=\"m\"\n  inertiafromgeom=\"nope\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "t04_repeated_option",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"0.002\"/>\n\n<option timestep=\"0.003\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "t05_option_line_one",
        "<robot name=\"r\"><link name=\"a\"/><mujoco><option timestep=\"-x\"/></mujoco></robot>\n",
        Made::Refused(Some(1)),
    ),
    (
        "t06_section_after_link_lines",
        "<robot name=\"r\">\n<link name=\"a\">\n<inertial>\n<mass value=\"1\"/>\n<inertia ixx=\"1\" iyy=\"1\" izz=\"1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/>\n</inertial>\n</link>\n<mujoco><option timestep=\"x\"/></mujoco>\n</robot>\n",
        Made::Refused(Some(8)),
    ),
    (
        "t07_compiler_angle_one_line",
        "<robot name=\"r\"><link name=\"a\"/><mujoco><compiler angle=\"nope\"/></mujoco></robot>",
        Made::Refused(Some(1)),
    ),
    (
        "t08_repeated_compiler",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler/>\n<compiler/>\n</mujoco>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "t09_three_sections",
        "<robot name=\"r\">\n<mujoco/>\n<link name=\"a\"/>\n<mujoco/>\n\n<mujoco/>\n</robot>\n",
        Made::Refused(Some(2)),
    ),
    (
        "t10_option_unknown_flag_attr",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option>\n<flag nope=\"enable\"/>\n</option>\n</mujoco>\n</robot>\n",
        Made::Loads,
    ),
    (
        "inertial_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(Some(3)),
    ),
    (
        "origin_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<link name=\"c\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<joint name=\"j\" type=\"revolute\">\n  <parent link=\"a\"/>\n  <child link=\"c\"/>\n  <origin xyz=\"0 0 1\"/>\n\n  <origin xyz=\"0 0 2\"/>\n  <limit lower=\"-1\" upper=\"1\" effort=\"1\" velocity=\"1\"/>\n</joint>\n</robot>\n",
        Made::Refused(Some(11)),
    ),
    (
        "limit_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<link name=\"c\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<joint name=\"j\" type=\"revolute\">\n  <parent link=\"a\"/>\n  <child link=\"c\"/>\n  <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/>\n  <limit lower=\"-1\" upper=\"1\" effort=\"1\" velocity=\"1\"/>\n</joint>\n</robot>\n",
        Made::Refused(Some(11)),
    ),
    (
        "angle",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler angle=\"x\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "eulerseq",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler eulerseq=\"xy\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "discardvisual",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler discardvisual=\"maybe\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(Some(4)),
    ),
    (
        "angle_two_lines",
        "<robot name=\"r\">\n<mujoco>\n  <compiler\n    angle=\"x\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(Some(3)),
    ),
];

/// The line a refusal names: its first `(line N`.
fn line_named(words: &str) -> Option<usize> {
    let at = words.find("(line ")? + "(line ".len();
    let digits: String = words[at..]
        .chars()
        .take_while(char::is_ascii_digit)
        .collect();
    digits.parse().ok()
}

#[test]
fn a_urdf_refusal_names_the_line_mujoco_names() {
    let wrong: Vec<String> = CASES
        .iter()
        .filter_map(|(case, text, want)| {
            let (got, words) = match load_urdf_model(text) {
                Ok(_) => (Made::Loads, String::new()),
                Err(e) => {
                    let words = e.to_string();
                    (Made::Refused(line_named(&words)), words)
                }
            };
            (got != *want).then(|| format!("{case}: {got:?} ({words}), MuJoCo {want:?}"))
        })
        .collect();
    assert!(
        wrong.is_empty(),
        "{} of {}:\n{}",
        wrong.len(),
        CASES.len(),
        wrong.join("\n")
    );
}
