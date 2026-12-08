//! A URDF's refusal of a `<mujoco>` section, of an element written twice and
//! of `<compiler>`'s `angle`, `eulerseq` and `discardvisual` names the URDF's
//! line, as MuJoCo 3.5.0 names it (ledger L464): a section's attribute at its
//! element's line, a tag over two lines at its first, an element written twice
//! at the first's. Each document was measured on MuJoCo 3.5.0, by path; the
//! line and the element pinned here are read from its refusal ("Element 'X',
//! line N"; RL-12c5's start set, s01-s07 and t01-t10, and `twin_s.py`'s
//! documents, measured twice), and this crate's from the last element of the
//! path its words name.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use sim_urdf::load_urdf_model;

/// What a document makes: a model, or a refusal naming a line and the
/// element there (`Unplaced`: a refusal that names neither).
#[derive(Debug, PartialEq)]
enum Made<'a> {
    Loads,
    Refused(usize, &'a str),
    Unplaced,
}

/// Each document, by its measured name, and what MuJoCo 3.5.0 makes of it.
const CASES: &[(&str, &str, Made<'static>)] = &[
    (
        "s01_one_line",
        "<robot name=\"r\"><mujoco><option timestep=\"x\"/></mujoco><link name=\"a\"><inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial></link></robot>",
        Made::Refused(1, "option"),
    ),
    (
        "s02_lines",
        "<robot name=\"r\">\n  <!-- one -->\n\n  <link name=\"a\">\n  </link>\n  <mujoco>\n    <compiler/>\n    <option timestep=\"x\"/>\n  </mujoco>\n</robot>\n",
        Made::Refused(8, "option"),
    ),
    (
        "s03_compiler_angle",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler angle=\"nope\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "s04_unknown_attribute",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option foo=\"1\"/>\n</mujoco>\n</robot>\n",
        Made::Loads,
    ),
    (
        "s05_tag_over_lines",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option\n  timestep=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(4, "option"),
    ),
    (
        "s06_crlf",
        "<robot name=\"r\">\r\n<link name=\"a\"/>\r\n<mujoco>\r\n\r\n<option timestep=\"x\"/>\r\n</mujoco>\r\n</robot>\r\n",
        Made::Refused(5, "option"),
    ),
    (
        "s07_second_section",
        "<robot name=\"r\">\n<mujoco>\n<compiler/>\n</mujoco>\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(2, "mujoco"),
    ),
    (
        "t01_flag_child",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"0.002\">\n\n<flag gravity=\"nope\"/>\n</option>\n</mujoco>\n</robot>\n",
        Made::Refused(6, "flag"),
    ),
    (
        "t02_size",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n\n<size memory=\"x\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(5, "size"),
    ),
    (
        "t03_compiler_value",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler\n meshdir=\"m\"\n  inertiafromgeom=\"nope\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "t04_repeated_option",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option timestep=\"0.002\"/>\n\n<option timestep=\"0.003\"/>\n</mujoco>\n</robot>\n",
        Made::Refused(4, "option"),
    ),
    (
        "t05_option_line_one",
        "<robot name=\"r\"><link name=\"a\"/><mujoco><option timestep=\"-x\"/></mujoco></robot>\n",
        Made::Refused(1, "option"),
    ),
    (
        "t06_section_after_link_lines",
        "<robot name=\"r\">\n<link name=\"a\">\n<inertial>\n<mass value=\"1\"/>\n<inertia ixx=\"1\" iyy=\"1\" izz=\"1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/>\n</inertial>\n</link>\n<mujoco><option timestep=\"x\"/></mujoco>\n</robot>\n",
        Made::Refused(8, "option"),
    ),
    (
        "t07_compiler_angle_one_line",
        "<robot name=\"r\"><link name=\"a\"/><mujoco><compiler angle=\"nope\"/></mujoco></robot>",
        Made::Refused(1, "compiler"),
    ),
    (
        "t08_repeated_compiler",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<compiler/>\n<compiler/>\n</mujoco>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "t09_three_sections",
        "<robot name=\"r\">\n<mujoco/>\n<link name=\"a\"/>\n<mujoco/>\n\n<mujoco/>\n</robot>\n",
        Made::Refused(2, "mujoco"),
    ),
    (
        "t10_option_unknown_flag_attr",
        "<robot name=\"r\">\n<link name=\"a\"/>\n<mujoco>\n<option>\n<flag nope=\"enable\"/>\n</option>\n</mujoco>\n</robot>\n",
        Made::Loads,
    ),
    (
        "inertial_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(3, "inertial"),
    ),
    (
        "origin_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<link name=\"c\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<joint name=\"j\" type=\"revolute\">\n  <parent link=\"a\"/>\n  <child link=\"c\"/>\n  <origin xyz=\"0 0 1\"/>\n\n  <origin xyz=\"0 0 2\"/>\n  <limit lower=\"-1\" upper=\"1\" effort=\"1\" velocity=\"1\"/>\n</joint>\n</robot>\n",
        Made::Refused(11, "origin"),
    ),
    (
        "limit_twice",
        "<robot name=\"r\">\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<link name=\"c\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n<joint name=\"j\" type=\"revolute\">\n  <parent link=\"a\"/>\n  <child link=\"c\"/>\n  <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/>\n  <limit lower=\"-1\" upper=\"1\" effort=\"1\" velocity=\"1\"/>\n</joint>\n</robot>\n",
        Made::Refused(11, "limit"),
    ),
    (
        "angle",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler angle=\"x\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "eulerseq",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler eulerseq=\"xy\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "discardvisual",
        "<robot name=\"r\">\n<mujoco>\n\n  <compiler discardvisual=\"maybe\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(4, "compiler"),
    ),
    (
        "angle_two_lines",
        "<robot name=\"r\">\n<mujoco>\n  <compiler\n    angle=\"x\"/>\n</mujoco>\n<link name=\"a\">\n  <inertial><mass value=\"1\"/><inertia ixx=\"0.1\" iyy=\"0.1\" izz=\"0.1\" ixy=\"0\" ixz=\"0\" iyz=\"0\"/></inertial>\n</link>\n</robot>\n",
        Made::Refused(3, "compiler"),
    ),
];

/// The line a refusal names and the element there: from its first
/// `(line N: … > element …)`, the last element of that path.
fn placed(words: &str) -> Made<'_> {
    let Some(at) = words.find("(line ") else {
        return Made::Unplaced;
    };
    let rest = &words[at + "(line ".len()..];
    let digits = rest.chars().take_while(char::is_ascii_digit).count();
    let (Ok(line), Some(path)) = (rest[..digits].parse(), rest[digits..].strip_prefix(": ")) else {
        return Made::Unplaced;
    };
    let path = &path[..path.find(')').unwrap_or(path.len())];
    let last = path.rsplit(" > ").next().unwrap_or(path);
    Made::Refused(line, last.split(' ').next().unwrap_or(last))
}

#[test]
fn a_urdf_refusal_names_the_line_mujoco_names() {
    let wrong: Vec<String> = CASES
        .iter()
        .filter_map(|(case, text, want)| {
            let words = load_urdf_model(text).err().map(|e| e.to_string());
            let got = words.as_deref().map_or(Made::Loads, placed);
            (got != *want).then(|| {
                let words = words.as_deref().unwrap_or("");
                format!("{case}: {got:?} ({words}), MuJoCo {want:?}")
            })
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
