//! MJCF XML generation from a validated mechanism.
//!
//! Converts a [`super::Mechanism`] into a MuJoCo-compatible MJCF XML string.
//! The generated XML is self-contained: mesh vertex/face data is embedded
//! inline in `<mesh>` asset elements (no external files).
//!
//! # Body hierarchy
//!
//! The kinematic tree is derived from joint parent/child relationships:
//! - The **root part** (appears as joint parent but never as child) becomes
//!   the top-level `<body>` under `<worldbody>`.
//! - Each child part nests inside its parent's `<body>`.
//! - Joints are placed on the child body (MJCF convention).
//!
//! # MJCF element mapping
//!
//! | cf-design type | MJCF element |
//! |---------------|-------------|
//! | [`Part`](super::Part) | `<body>` + `<geom type="mesh">` + `<mesh>` asset |
//! | [`JointDef`](super::JointDef) (Revolute) | `<joint type="hinge">` |
//! | [`JointDef`](super::JointDef) (Prismatic) | `<joint type="slide">` |
//! | [`JointDef`](super::JointDef) (Ball) | `<joint type="ball">` |
//! | [`JointDef`](super::JointDef) (Free) | `<freejoint>` |
//! | [`JointDef`](super::JointDef) (Fixed) | **nothing** — a jointless body is welded to its parent |
//! | [`LinkageDef`](super::LinkageDef) (Ball) | `<equality><connect>` — a loop the tree cannot hold |
//! | Collision excludes | `<contact><exclude body1="..." body2="..."/>` |
//! | [`TendonDef`](super::TendonDef) | `<spatial>` tendon with `<site>` waypoints |
//! | [`ActuatorDef`](super::ActuatorDef) (Motor) | `<general>` actuator (`tendon` or `joint`) |
//! | [`ActuatorDef`](super::ActuatorDef) (Muscle) | `<muscle>` actuator (`tendon` or `joint`) |
//! | [`ActuatorDef`](super::ActuatorDef) (Velocity) | `<velocity>` actuator (`tendon` or `joint`) |

// `String::write_fmt` is infallible — `let _ = write!(string, ...)` is correct.
#![allow(clippy::let_underscore_must_use)]

use std::collections::HashMap;
use std::fmt::Write as _;

use super::actuator::{ActuatorKind, ActuatorTarget};
use super::builder::{Mechanism, MechanismError};
use super::joint::{JointDef, JointKind};
use super::linkage::LinkageKind;
use super::model_builder::{
    GEOM_SOLIMP, GEOM_SOLREF, LINKAGE_SOLIMP, LINKAGE_SOLREF, compute_geom_offset,
};
use super::part::Part;
use super::tendon::TendonDef;

// ── Public entry point ──────────────────────────────────────────────────

/// Generate MJCF XML from a validated mechanism.
///
/// Each part is meshed at the given `resolution` via
/// [`Solid::mesh`](crate::Solid::mesh). The generated XML embeds vertex/face
/// data inline in `<mesh>` asset elements.
///
/// # Panics
///
/// Panics if `resolution` is not positive and finite.
pub(super) fn generate(mechanism: &Mechanism, resolution: f64) -> Result<String, MechanismError> {
    assert!(
        resolution > 0.0 && resolution.is_finite(),
        "MJCF resolution must be positive and finite, got {resolution}"
    );

    let mut xml = String::new();

    let _ = writeln!(xml, "<mujoco model=\"{}\">", esc(mechanism.name()));
    let _ = writeln!(xml, "  <compiler angle=\"radian\"/>");
    // ⚠ The geometry is in MILLIMETRES and MuJoCo's defaults are for metres:
    // gravity -9.81, timestep 0.002 s. Without this the same assembly falls a
    // thousand times too slowly through the file, and once gravity is right
    // the default timestep cannot resolve mm-scale contact — measured, the
    // solve saturates and returns one constant force for every geometry.
    // `to_model` sets both; two paths out of one `Mechanism` have to agree.
    let _ = writeln!(
        xml,
        "  <option timestep=\"{}\" gravity=\"0 0 {}\"/>",
        mechanism.timestep(),
        super::model_builder::GRAVITY_MM_PER_S2
    );

    write_assets(&mut xml, mechanism, resolution)?;
    write_worldbody(&mut xml, mechanism);
    write_contact(&mut xml, mechanism);
    write_equality(&mut xml, mechanism);
    write_tendons(&mut xml, mechanism);
    write_actuators(&mut xml, mechanism);

    let _ = write!(xml, "</mujoco>");
    // No trailing newline — caller can add one if desired.
    Ok(xml)
}

// ── XML helpers ─────────────────────────────────────────────────────────

/// Space-separate a numeric attribute, MJCF's spelling for a vector.
fn join(v: &[f64]) -> String {
    v.iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(" ")
}

/// Escape XML special characters in attribute values.
fn esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

// ── Asset section ───────────────────────────────────────────────────────

/// Fewest vertices MuJoCo will accept in a `<mesh>`.
///
/// ⚠ Below this it refuses the WHOLE FILE — *"at least 4 vertices required"* —
/// so one thin part takes the assembly with it.
const MIN_MESH_VERTICES: usize = 4;

/// How far the per-part resolution may be refined chasing those vertices.
///
/// A part still empty at a sixteenth of what was asked for has a feature that
/// fine, and wants saying so rather than halving until it runs out of memory.
const MAX_MESH_REFINEMENTS: u32 = 4;

fn write_assets(
    xml: &mut String,
    mechanism: &Mechanism,
    resolution: f64,
) -> Result<(), MechanismError> {
    let parts = mechanism.parts();
    if parts.is_empty() {
        return Ok(());
    }

    let _ = writeln!(xml, "  <asset>");
    for part in parts {
        // ⚠⚠ A single resolution cannot serve an assembly that spans scales.
        // Measured on cf-trike at the 20 mm its own model uses: **10 of 34
        // parts mesh to ZERO vertices** — the frame spine, both towers, the
        // tie rod, the seat pan — and MuJoCo then refuses the entire file.
        // This used to emit them anyway and return a `String`, so there was no
        // channel to say so; a cf-trike test comment carried the knowledge
        // instead, which is no use to a caller who has not read it.
        //
        // ★ Refined only until the mesh LOADS, not until it is accurate. Those
        // are different targets and only the first is this function's business
        // — a part's mass and inertia are written explicitly below, so they no
        // longer ride on how finely it happened to mesh.
        let mut tol = resolution;
        let mut mesh = part.solid().mesh(tol);
        let mut refinements = 0;
        while mesh.geometry.vertices.len() < MIN_MESH_VERTICES && refinements < MAX_MESH_REFINEMENTS
        {
            tol /= 2.0;
            refinements += 1;
            mesh = part.solid().mesh(tol);
        }
        if mesh.geometry.vertices.len() < MIN_MESH_VERTICES {
            return Err(MechanismError::PartMeshesTooCoarse {
                part: part.name().to_owned(),
                requested_mm: resolution,
                finest_mm: tol,
            });
        }

        let _ = write!(xml, "    <mesh name=\"{}_mesh\"", esc(part.name()));

        // Inline vertex data: flat x y z triplets.
        if !mesh.geometry.vertices.is_empty() {
            let _ = write!(xml, " vertex=\"");
            for (i, v) in mesh.geometry.vertices.iter().enumerate() {
                if i > 0 {
                    let _ = write!(xml, " ");
                }
                let _ = write!(xml, "{} {} {}", v.x, v.y, v.z);
            }
            let _ = write!(xml, "\"");
        }

        // Inline face data: flat index triplets.
        if !mesh.geometry.faces.is_empty() {
            let _ = write!(xml, " face=\"");
            for (i, f) in mesh.geometry.faces.iter().enumerate() {
                if i > 0 {
                    let _ = write!(xml, " ");
                }
                let _ = write!(xml, "{} {} {}", f[0], f[1], f[2]);
            }
            let _ = write!(xml, "\"");
        }

        let _ = writeln!(xml, "/>");
    }
    let _ = writeln!(xml, "  </asset>");
    Ok(())
}

// ── Worldbody ───────────────────────────────────────────────────────────

fn write_worldbody(xml: &mut String, mechanism: &Mechanism) {
    let _ = writeln!(xml, "  <worldbody>");

    let parts = mechanism.parts();
    if parts.is_empty() {
        let _ = writeln!(xml, "  </worldbody>");
        return;
    }

    // Build lookups.
    let part_by_name: HashMap<&str, &Part> = parts.iter().map(|p| (p.name(), p)).collect();

    // child_part → parent_part (first joint wins for degenerate cases).
    let mut child_parent: HashMap<&str, &str> = HashMap::new();
    // child_part → [joints attached to it].
    let mut joints_on: HashMap<&str, Vec<&JointDef>> = HashMap::new();

    for joint in mechanism.joints() {
        child_parent
            .entry(joint.child())
            .or_insert_with(|| joint.parent());
        joints_on.entry(joint.child()).or_default().push(joint);
    }

    // parent → [children], preserving part declaration order.
    let mut children_of: HashMap<&str, Vec<&str>> = HashMap::new();
    for part in parts {
        if let Some(&parent) = child_parent.get(part.name()) {
            children_of.entry(parent).or_default().push(part.name());
        }
    }

    // Roots: parts that are never a child, or whose parent is "world".
    //
    // ⚠ The second clause is not decoration. `"world"` is the documented way
    // to anchor a base (`builder.rs`, and `model_builder.rs` spells this rule
    // the same way). Without it, a mechanism that names it has no root at all
    // here, and the whole worldbody comes out empty while `to_model` builds
    // every body — two paths, one assembly, and only one of them a machine.
    let roots: Vec<&str> = parts
        .iter()
        .map(Part::name)
        .filter(|n| matches!(child_parent.get(n), None | Some(&"world")))
        .collect();

    // Site map: part_name → [(site_name, [x, y, z])].
    let sites = build_site_map(mechanism.tendons());

    let mass_cell_mm = mechanism.mass_cell_size();
    for root in &roots {
        if let Some(part) = part_by_name.get(root) {
            write_body(
                xml,
                part,
                &part_by_name,
                &joints_on,
                &children_of,
                &sites,
                mass_cell_mm,
                2,
            );
        }
    }

    let _ = writeln!(xml, "  </worldbody>");
}

/// Build `part_name → Vec<(site_name, [x, y, z])>` from tendon waypoints.
fn build_site_map(tendons: &[TendonDef]) -> HashMap<&str, Vec<(String, [f64; 3])>> {
    let mut map: HashMap<&str, Vec<(String, [f64; 3])>> = HashMap::new();
    for tendon in tendons {
        for (i, wp) in tendon.waypoints().iter().enumerate() {
            let name = format!("{}_s{i}", tendon.name());
            let pos = [wp.position().x, wp.position().y, wp.position().z];
            map.entry(wp.part()).or_default().push((name, pos));
        }
    }
    map
}

/// Recursively write a `<body>` element and its child subtree.
// Argument list mirrors the physical-simulation equation signature.
#[allow(clippy::too_many_arguments)]
fn write_body(
    xml: &mut String,
    part: &Part,
    part_by_name: &HashMap<&str, &Part>,
    joints_on: &HashMap<&str, Vec<&JointDef>>,
    children_of: &HashMap<&str, Vec<&str>>,
    sites: &HashMap<&str, Vec<(String, [f64; 3])>>,
    mass_cell_mm: f64,
    indent: usize,
) {
    let pad = " ".repeat(indent);

    // Child bodies get their position from the first joint's anchor.
    // In MuJoCo, <body pos="x y z"> sets the body's position relative
    // to its parent when qpos=0. The joint anchor IS this position.
    if let Some(jlist) = joints_on.get(part.name()) {
        if let Some(first_joint) = jlist.first() {
            let a = first_joint.anchor();
            let _ = writeln!(
                xml,
                "{pad}<body name=\"{}\" pos=\"{} {} {}\">",
                esc(part.name()),
                a.x,
                a.y,
                a.z,
            );
        } else {
            let _ = writeln!(xml, "{pad}<body name=\"{}\">", esc(part.name()));
        }
    } else {
        // Root body: no joint, positioned at parent origin.
        let _ = writeln!(xml, "{pad}<body name=\"{}\">", esc(part.name()));
    }

    // Joints (present only when this part is a child body).
    // body_anchor is the first joint's anchor (used for body pos and joint pos offset).
    let body_anchor = joints_on
        .get(part.name())
        .and_then(|jlist| jlist.first())
        .map_or_else(nalgebra::Point3::origin, |j| *j.anchor());

    if let Some(jlist) = joints_on.get(part.name()) {
        for joint in jlist {
            write_joint(xml, joint, &body_anchor, indent + 2);
        }
    }

    // ⚠⚠ The inertial properties are STATED, not left to be re-derived from
    // the mesh. MuJoCo computes mass as density x mesh volume, so a part that
    // meshes coarsely gets a mass to match: measured on cf-trike's frame
    // spine, a 3 mm mesh holds **1.08 kg** where the part is **3.40**, because
    // a 2 mm wall cannot survive a 3 mm cell. That made the exported vehicle's
    // mass an artefact of a rendering parameter.
    //
    // These are the same numbers `to_model` uses — one `mass_properties` call,
    // integrated at `mechanism.mass_cell_size()` (default 1 mm), which agrees
    // with cf-trike's closed-form volumes to ~0.1% at every cell size tried. `fullinertia` is MuJoCo's
    // `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz]` about the centre of mass, which is the
    // order and the sign convention `MassProperties` already uses.
    //
    // ★ With these present the mesh is collision and visual geometry only, so
    // `resolution` stops being a claim about the vehicle's mass.
    let geom_offset_for_inertia = compute_geom_offset(part, joints_on);
    if let Some(mp) =
        super::mass::mass_properties(part.solid(), part.material().density, mass_cell_mm)
    {
        let com = geom_offset_for_inertia + mp.center_of_mass.coords;
        let _ = writeln!(
            xml,
            "{pad}  <inertial pos=\"{} {} {}\" mass=\"{}\" fullinertia=\"{}\"/>",
            com.x,
            com.y,
            com.z,
            mp.mass,
            join(&mp.inertia),
        );
    }

    // Geom referencing the mesh asset, with material density for mass computation.
    // For child bodies, offset the geom so the part extends outward from the joint
    // (away from parent body) rather than being centered on it.
    // ⚠ MuJoCo computes mass as density × volume in the MODEL's length units,
    // and this model is millimetres. `Material::density` is kg/m³, so it needs
    // the same mm³→m³ bridge `mass_properties` applies — without it the
    // trike's 215 kg loaded into real MuJoCo as 5.6e11 kg.
    let density = part.material().density * super::mass::MM3_TO_M3;
    let geom_offset = compute_geom_offset(part, joints_on);
    if geom_offset.norm() > 1e-10 {
        let _ = writeln!(
            xml,
            "{pad}  <geom type=\"mesh\" mesh=\"{}_mesh\" density=\"{density}\" \
             solref=\"{} {}\" solimp=\"{}\" pos=\"{} {} {}\"/>",
            esc(part.name()),
            GEOM_SOLREF[0],
            GEOM_SOLREF[1],
            join(&GEOM_SOLIMP),
            geom_offset.x,
            geom_offset.y,
            geom_offset.z,
        );
    } else {
        let _ = writeln!(
            xml,
            "{pad}  <geom type=\"mesh\" mesh=\"{}_mesh\" density=\"{density}\" \
             solref=\"{} {}\" solimp=\"{}\"/>",
            esc(part.name()),
            GEOM_SOLREF[0],
            GEOM_SOLREF[1],
            join(&GEOM_SOLIMP)
        );
    }

    // Tendon waypoint sites on this body.
    if let Some(slist) = sites.get(part.name()) {
        for (name, pos) in slist {
            let _ = writeln!(
                xml,
                "{pad}  <site name=\"{name}\" pos=\"{} {} {}\"/>",
                pos[0], pos[1], pos[2]
            );
        }
    }

    // Nested child bodies.
    if let Some(kids) = children_of.get(part.name()) {
        for kid in kids {
            if let Some(child_part) = part_by_name.get(kid) {
                write_body(
                    xml,
                    child_part,
                    part_by_name,
                    joints_on,
                    children_of,
                    sites,
                    mass_cell_mm,
                    indent + 2,
                );
            }
        }
    }

    let _ = writeln!(xml, "{pad}</body>");
}
/// Write a single `<joint>` or `<freejoint>` element.
///
/// `body_anchor` is the body's position in parent frame (from the first joint).
/// Joint `pos` is emitted in body-local coordinates: `joint.anchor() - body_anchor`.
fn write_joint(
    xml: &mut String,
    joint: &JointDef,
    body_anchor: &nalgebra::Point3<f64>,
    indent: usize,
) {
    let pad = " ".repeat(indent);

    let type_str = match joint.kind() {
        JointKind::Revolute => "hinge",
        JointKind::Prismatic => "slide",
        JointKind::Ball => "ball",
        JointKind::Free => {
            let _ = writeln!(xml, "{pad}<freejoint name=\"{}\"/>", esc(joint.name()));
            return;
        }
        // A weld is spelled by the absence of a joint element: MuJoCo attaches
        // a jointless body rigidly to its parent.
        JointKind::Fixed => return,
    };

    let _ = write!(
        xml,
        "{pad}<joint name=\"{}\" type=\"{type_str}\"",
        esc(joint.name())
    );

    // Joint position in body-local frame (body is already at the first joint's anchor).
    let p = joint.anchor();
    let local = p - body_anchor;
    if local.norm() > 1e-10 {
        let _ = write!(xml, " pos=\"{} {} {}\"", local.x, local.y, local.z);
    }

    // Axis (hinge and slide only — ball joints have no axis in MJCF).
    if matches!(joint.kind(), JointKind::Revolute | JointKind::Prismatic) {
        let a = joint.axis();
        let _ = write!(xml, " axis=\"{} {} {}\"", a.x, a.y, a.z);
    }

    // Range constraint.
    if let Some((lo, hi)) = joint.range() {
        let _ = write!(xml, " range=\"{lo} {hi}\" limited=\"true\"");
    }

    // Spring-damper properties (from FlexZone splitting or manual override).
    if let Some(k) = joint.stiffness() {
        let _ = write!(xml, " stiffness=\"{k}\"");
    }
    if let Some(c) = joint.damping() {
        let _ = write!(xml, " damping=\"{c}\"");
    }

    let _ = writeln!(xml, "/>");
}

// ── Contact exclusions ──────────────────────────────────────────────────

/// Write `<contact><exclude .../></contact>` for declared collision-excluded pairs.
fn write_contact(xml: &mut String, mechanism: &Mechanism) {
    if mechanism.collision_excludes().is_empty() {
        return;
    }
    let _ = writeln!(xml, "  <contact>");
    for (body1, body2) in mechanism.collision_excludes() {
        let _ = writeln!(
            xml,
            "    <exclude body1=\"{}\" body2=\"{}\"/>",
            esc(body1),
            esc(body2)
        );
    }
    let _ = writeln!(xml, "  </contact>");
}

// ── Tendons ─────────────────────────────────────────────────────────────

/// Write `<equality>` for the mechanism's linkages.
///
/// MJCF's `<connect>` takes one anchor, in body1's frame, and derives the
/// other from the reference pose — the same contract
/// [`LinkageDef`](super::LinkageDef) has, so
/// the anchor passes straight through.
fn write_equality(xml: &mut String, mechanism: &Mechanism) {
    if mechanism.linkages().is_empty() {
        return;
    }
    let _ = writeln!(xml, "  <equality>");
    for linkage in mechanism.linkages() {
        match linkage.kind() {
            LinkageKind::Ball => {
                let a = linkage.anchor();
                let _ = writeln!(
                    xml,
                    "    <connect name=\"{}\" body1=\"{}\" body2=\"{}\" \
                     anchor=\"{} {} {}\" solimp=\"{}\" solref=\"{}\"/>",
                    esc(linkage.name()),
                    esc(linkage.a()),
                    esc(linkage.b()),
                    a.x,
                    a.y,
                    a.z,
                    join(&LINKAGE_SOLIMP),
                    join(&LINKAGE_SOLREF)
                );
            }
        }
    }
    let _ = writeln!(xml, "  </equality>");
}

fn write_tendons(xml: &mut String, mechanism: &Mechanism) {
    if mechanism.tendons().is_empty() {
        return;
    }

    let _ = writeln!(xml, "  <tendon>");
    for tendon in mechanism.tendons() {
        let _ = write!(xml, "    <spatial name=\"{}\"", esc(tendon.name()));

        if let Some(k) = tendon.stiffness() {
            let _ = write!(xml, " stiffness=\"{k}\"");
        }
        if let Some(d) = tendon.damping() {
            let _ = write!(xml, " damping=\"{d}\"");
        }

        let _ = writeln!(xml, ">");

        for (i, _) in tendon.waypoints().iter().enumerate() {
            let _ = writeln!(xml, "      <site site=\"{}_s{i}\"/>", tendon.name());
        }

        let _ = writeln!(xml, "    </spatial>");
    }
    let _ = writeln!(xml, "  </tendon>");
}

// ── Actuators ───────────────────────────────────────────────────────────

fn write_actuators(xml: &mut String, mechanism: &Mechanism) {
    if mechanism.actuators().is_empty() {
        return;
    }

    let _ = writeln!(xml, "  <actuator>");
    for act in mechanism.actuators() {
        let tag = match act.kind() {
            ActuatorKind::Motor => "general",
            ActuatorKind::Muscle => "muscle",
            ActuatorKind::Velocity => "velocity",
        };

        let (target_attr, target_name) = match act.target() {
            ActuatorTarget::Tendon(name) => ("tendon", name.as_str()),
            ActuatorTarget::Joint(name) => ("joint", name.as_str()),
        };

        let _ = write!(
            xml,
            "    <{tag} name=\"{}\" {target_attr}=\"{}\"",
            esc(act.name()),
            esc(target_name)
        );

        if act.kind() == ActuatorKind::Velocity {
            let kv = act.velocity_gain().unwrap_or(1.0);
            let _ = write!(xml, " kv=\"{kv}\"");
        }

        let (flo, fhi) = act.force_range();
        let _ = write!(xml, " forcerange=\"{flo} {fhi}\"");

        if let Some((clo, chi)) = act.ctrl_range() {
            let _ = write!(xml, " ctrlrange=\"{clo} {chi}\"");

            // For Motor and Muscle, compute gear so ctrl spans the full force range.
            // For Velocity, keep gear = 1 so ctrl stays directly in velocity units.
            if act.kind() != ActuatorKind::Velocity {
                let max_ctrl = chi.abs().max(clo.abs());
                if max_ctrl > 1e-10 {
                    let max_force = fhi.abs().max(flo.abs());
                    let gear = max_force / max_ctrl;
                    if (gear - 1.0).abs() > 1e-10 {
                        let _ = write!(xml, " gear=\"{gear}\"");
                    }
                }
            }
        }

        let _ = writeln!(xml, "/>");
    }
    let _ = writeln!(xml, "  </actuator>");
}

// ── Tests ───────────────────────────────────────────────────────────────

#[cfg(test)]
#[allow(clippy::unwrap_used)]
mod tests {
    use nalgebra::{Point3, Vector3};

    use crate::{
        ActuatorDef, ActuatorKind, JointDef, JointKind, LinkageDef, LinkageKind, Material,
        Mechanism, Part, Solid, TendonDef, TendonWaypoint,
    };

    // ── Helpers ─────────────────────────────────────────────────────

    fn pla() -> Material {
        Material::new("PLA", 1250.0)
    }

    fn sphere_part(name: &str) -> Part {
        Part::new(name, Solid::sphere(5.0), pla())
    }

    fn cuboid_part(name: &str) -> Part {
        Part::new(name, Solid::cuboid(Vector3::new(5.0, 5.0, 5.0)), pla())
    }

    /// Build a minimal two-part mechanism (palm + finger, one revolute joint).
    fn two_part_mechanism() -> Mechanism {
        Mechanism::builder("two_part")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(JointDef::new(
                "knuckle",
                "palm",
                "finger",
                JointKind::Revolute,
                Point3::new(5.0, 0.0, 0.0),
                Vector3::x(),
            ))
            .build()
    }

    // Use coarse resolution for fast tests.
    const RES: f64 = 2.0;

    // ── 1. Single part ──────────────────────────────────────────────

    /// The file states the same mass as the model, at any resolution.
    ///
    /// ⚠⚠ It did not. MuJoCo derives mass from `density x mesh volume`, so a
    /// part that meshed coarsely got a mass to match — cf-trike's frame spine
    /// held **1.08 kg** at a 3 mm mesh where the part is **3.40**, because a
    /// 2 mm wall cannot survive a 3 mm cell. The exported vehicle's mass was
    /// an artefact of a rendering parameter, and at 20 mm — the resolution its
    /// own model uses — 10 of 34 parts meshed to nothing and MuJoCo refused
    /// the file outright.
    ///
    /// ★ Both halves are asserted here: the coarse export must still LOAD-able
    /// (non-degenerate meshes) and must state the FINE export's mass.
    ///
    /// ⛔ The tube is load-bearing. A chunky solid meshes accurately at any
    /// cell and would agree by luck; this asserts below that the coarse mesh
    /// really does lose most of the volume, so a regression cannot hide behind
    /// a geometry that never had a thin wall.
    #[test]
    fn the_exported_mass_does_not_depend_on_the_mesh_resolution() {
        // A thin-walled tube: 20 mm across, 1.5 mm wall.
        let tube = Solid::cylinder(10.0, 60.0).subtract(Solid::cylinder(8.5, 61.0));
        let mechanism = Mechanism::builder("tube")
            .part(Part::new(
                "tube",
                tube.clone(),
                Material::new("steel", 7850.0),
            ))
            .build();

        let mass_in = |xml: &str| -> f64 {
            let at = xml.find("mass=\"").unwrap();
            let rest = &xml[at + 6..];
            let end = rest.find('"').unwrap();
            rest[..end].parse().unwrap()
        };

        let coarse = mechanism.to_mjcf(8.0).unwrap();
        let fine = mechanism.to_mjcf(0.5).unwrap();
        let model = mechanism.to_model(2.0, 2.0).unwrap();

        // ⛔ Non-degenerate: the coarse MESH must actually be wrong, or this
        // proves nothing about stating the mass independently of it.
        let vol = |tol: f64| {
            let m = tube.mesh(tol).geometry;
            m.faces
                .iter()
                .map(|f| {
                    let (a, b, c) = (
                        m.vertices[f[0] as usize].coords,
                        m.vertices[f[1] as usize].coords,
                        m.vertices[f[2] as usize].coords,
                    );
                    a.dot(&b.cross(&c))
                })
                .sum::<f64>()
                / 6.0
        };
        let (coarse_vol, fine_vol) = (vol(8.0), vol(0.5));
        assert!(
            coarse_vol < 0.5 * fine_vol,
            "the coarse mesh holds {coarse_vol} against {fine_vol} — this \
             geometry does not lose enough volume to detect the defect"
        );

        let stated = mass_in(&coarse);
        assert!(
            (stated - mass_in(&fine)).abs() < 1e-9,
            "the file states {stated} kg at 8 mm and {} at 0.5 mm — the mass \
             is riding on the mesh",
            mass_in(&fine)
        );
        assert!(
            (stated - model.body_mass[1]).abs() < 1e-9,
            "the file states {stated} kg and the model holds {} — two paths \
             out of one mechanism have to agree",
            model.body_mass[1]
        );
    }

    #[test]
    fn single_part_mjcf() {
        let m = Mechanism::builder("solo").part(sphere_part("ball")).build();

        let xml = m.to_mjcf(RES).unwrap();

        assert!(xml.contains("<mujoco model=\"solo\">"));
        assert!(xml.contains("<compiler angle=\"radian\"/>"));
        assert!(xml.contains("<asset>"));
        assert!(xml.contains("<mesh name=\"ball_mesh\""));
        assert!(xml.contains("</asset>"));
        assert!(xml.contains("<worldbody>"));
        assert!(xml.contains("<body name=\"ball\">"));
        // ⚠ 1250 kg/m³ → 1.25e-6 kg/mm³. This asserted the raw 1250 and so
        // PINNED the units bug: the file it was guarding gave MuJoCo a mass
        // 1e9 too large, and the assertion passed the whole time.
        assert!(xml.contains("<geom type=\"mesh\" mesh=\"ball_mesh\" density=\"0.00000125\""));
        // ⚠ The mm-scale contact parameters travel with the geom. Without
        // them the file inherits MuJoCo's m-scale defaults, and a correctly
        // light body then diverges rather than resting.
        assert!(xml.contains("solref=\"0.005 1\""));
        assert!(xml.contains("</body>"));
        assert!(xml.contains("</worldbody>"));
        assert!(xml.contains("</mujoco>"));
        // No tendon or actuator sections.
        assert!(!xml.contains("<tendon>"));
        assert!(!xml.contains("<actuator>"));
    }

    // ── 2. Two-part hierarchy ───────────────────────────────────────

    #[test]
    fn two_part_mjcf_structure() {
        let xml = two_part_mechanism().to_mjcf(RES).unwrap();

        // Palm is root (never a child).
        assert!(xml.contains("<body name=\"palm\">"));
        // Finger is nested inside palm.
        assert!(xml.contains("<body name=\"finger\""));
        // Joint is on the child body (finger), not on palm.
        assert!(xml.contains("<joint name=\"knuckle\" type=\"hinge\""));

        // Verify nesting: palm opens before finger, finger closes before palm.
        let palm_open = xml.find("<body name=\"palm\">").unwrap();
        let finger_open = xml.find("<body name=\"finger\"").unwrap();
        let finger_close = xml[finger_open..].find("</body>").unwrap() + finger_open;
        let palm_close = xml[finger_close + 1..].find("</body>").unwrap() + finger_close + 1;
        assert!(palm_open < finger_open);
        assert!(finger_open < finger_close);
        assert!(finger_close < palm_close);
    }

    // ── 3. Joint type mapping ───────────────────────────────────────

    #[test]
    fn joint_types_mapped() {
        let cases = [
            (JointKind::Revolute, "hinge"),
            (JointKind::Prismatic, "slide"),
            (JointKind::Ball, "ball"),
        ];

        for (kind, expected_type) in cases {
            let m = Mechanism::builder("jtest")
                .part(sphere_part("a"))
                .part(sphere_part("b"))
                .joint(JointDef::new(
                    "j",
                    "a",
                    "b",
                    kind,
                    Point3::origin(),
                    Vector3::z(),
                ))
                .build();

            let xml = m.to_mjcf(RES).unwrap();
            assert!(
                xml.contains(&format!("type=\"{expected_type}\"")),
                "expected type=\"{expected_type}\" for {kind:?}, got:\n{xml}"
            );
        }
    }

    #[test]
    fn a_weld_emits_no_joint_element() {
        let m = Mechanism::builder("weld_test")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "weld",
                "a",
                "b",
                JointKind::Fixed,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::z(),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(
            !xml.contains("<joint"),
            "a weld must emit no <joint> element, got:\n{xml}"
        );
        assert!(
            !xml.contains("<freejoint"),
            "a weld is not a free joint, got:\n{xml}"
        );
        assert!(
            !xml.contains("name=\"weld\""),
            "the weld's name must not appear as a joint, got:\n{xml}"
        );
        // ⚠ The body must still exist and still be placed — a weld attaches,
        // it does not delete.
        assert!(xml.contains("name=\"b\""), "welded body missing:\n{xml}");
    }

    /// A linkage must survive into the XML, or an exported model quietly
    /// loses the loop it was built to close.
    #[test]
    fn a_linkage_becomes_an_equality_constraint() {
        let m = Mechanism::builder("loop")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .linkage(LinkageDef::new(
                "coupler",
                "a",
                "b",
                LinkageKind::Ball,
                Point3::new(1.0, -2.0, 3.0),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(xml.contains("<equality>"), "no equality block:\n{xml}");
        assert!(
            xml.contains("<connect name=\"coupler\" body1=\"a\" body2=\"b\" anchor=\"1 -2 3\""),
            "the connect is wrong or missing:\n{xml}"
        );
    }

    /// A part anchored to `"world"` is a top-level body, not nothing at all.
    ///
    /// ⚠ `"world"` is a parent name, not a part, so a root that names it *is*
    /// a child in the joint list. Filtering roots on "never a child" dropped
    /// it, and with it every body hanging beneath — the trike exported 28
    /// mesh assets into an empty `<worldbody>`, and nothing said so, because
    /// no test here anchored anything to the world.
    #[test]
    fn a_part_anchored_to_the_world_is_a_top_level_body() {
        let m = Mechanism::builder("anchored")
            .part(sphere_part("base"))
            .part(sphere_part("arm"))
            .joint(JointDef::new(
                "to_world",
                "world",
                "base",
                JointKind::Free,
                Point3::new(0.0, 0.0, 7.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "elbow",
                "base",
                "arm",
                JointKind::Revolute,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        for name in ["base", "arm"] {
            assert!(
                xml.contains(&format!("<body name=\"{name}\"")),
                "{name} is missing from the worldbody:\n{xml}"
            );
        }
        assert!(xml.contains("<freejoint"), "the base lost its free joint");
    }

    /// The file places geometry inside a body where the model does.
    ///
    /// ⚠ `compute_geom_offset` used to exist twice, once per path, and the
    /// copies had drifted: `Fixed` and `Free` were exempted from bbox
    /// alignment on the model side only. A welded part therefore sat 100 mm
    /// away in the exported file, and every body-level check agreed, because
    /// the bodies were right and only the geometry inside them was not.
    ///
    /// There is one implementation now. This is what keeps it that way.
    #[test]
    fn the_file_places_geometry_where_the_model_does() {
        for kind in [JointKind::Fixed, JointKind::Free, JointKind::Revolute] {
            // MuJoCo only permits a free joint on a top-level body (parented to `"world"`).
            let parent = if kind == JointKind::Free {
                "world"
            } else {
                "base"
            };
            let m = Mechanism::builder("g")
                .part(sphere_part("base"))
                .part(Part::new(
                    "arm",
                    Solid::cuboid(nalgebra::Vector3::new(100.0, 5.0, 5.0)),
                    Material::new("steel", 7850.0),
                ))
                .joint(JointDef::new(
                    "base_weld",
                    "world",
                    "base",
                    JointKind::Fixed,
                    Point3::origin(),
                    Vector3::z(),
                ))
                .joint(JointDef::new(
                    "j",
                    parent,
                    "arm",
                    kind,
                    Point3::new(40.0, 0.0, 0.0),
                    Vector3::y(),
                ))
                .build();

            let model = m.to_model(4.0, 4.0).unwrap();
            let xml = m.to_mjcf(4.0).unwrap();

            let line = xml.lines().find(|l| l.contains("mesh=\"arm_mesh\""));
            assert!(line.is_some(), "no geom for arm:\n{xml}");
            let in_file = line.unwrap().find("pos=\"").map_or([0.0; 3], |i| {
                let r = &line.unwrap()[i + 5..];
                let v: Vec<f64> = r[..r.find('"').unwrap()]
                    .split_whitespace()
                    .map(|x| x.parse().unwrap())
                    .collect();
                [v[0], v[1], v[2]]
            });

            let arm_body = sim_bridge::body_id(&model, "arm").unwrap();
            let gid = model
                .geom_bodyid
                .iter()
                .position(|&b| usize::try_from(b).ok() == Some(arm_body));
            assert!(gid.is_some(), "the model has no geom on arm");
            let in_model = sim_bridge::geom_pos(&model, gid.unwrap());

            for (k, want) in [in_model.x, in_model.y, in_model.z].iter().enumerate() {
                assert!(
                    (in_file[k] - want).abs() < 1e-9,
                    "with a {kind:?} joint the file puts the geometry at \
                     {in_file:?} and the model at [{}, {}, {}]",
                    in_model.x,
                    in_model.y,
                    in_model.z
                );
            }
        }
    }

    /// The file's body tree is the model's body tree.
    ///
    /// Both paths turn one mechanism into a set of placed bodies, and this
    /// branch found them disagreeing once, with an export that had no bodies
    /// at all. Body *count* alone would have caught that; parentage and world
    /// position are what a consumer of the file actually relies on.
    ///
    /// ⚠ Bodies only. Where the *geometry* sits inside each body is a separate
    /// axis, pinned by `the_file_places_geometry_where_the_model_does`.
    ///
    /// The fixture has depth and siblings — a two-body one cannot tell a
    /// nesting bug from a flat list.
    #[test]
    fn the_body_tree_matches_the_model() {
        let m = Mechanism::builder("tree")
            .part(sphere_part("base"))
            .part(sphere_part("arm"))
            .part(sphere_part("hand"))
            .part(sphere_part("bracket"))
            .joint(JointDef::new(
                "to_world",
                "world",
                "base",
                JointKind::Free,
                Point3::new(0.0, 0.0, 7.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "shoulder",
                "base",
                "arm",
                JointKind::Revolute,
                Point3::new(3.0, -1.0, 0.0),
                Vector3::y(),
            ))
            .joint(JointDef::new(
                "wrist",
                "arm",
                "hand",
                JointKind::Revolute,
                Point3::new(0.0, 4.0, -2.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "weld",
                "base",
                "bracket",
                JointKind::Fixed,
                Point3::new(-5.0, 0.0, 1.0),
                Vector3::z(),
            ))
            .build();

        let model = m.to_model(2.0, 2.0).unwrap();
        let want = model_tree(&model);
        let got = file_tree(&m.to_mjcf(RES).unwrap());

        assert_eq!(
            got.len(),
            want.len(),
            "the file and the model hold different bodies"
        );
        for (name, (at, parent)) in &got {
            let entry = want.get(name);
            assert!(entry.is_some(), "{name} is in the file but not the model");
            let (wanted_at, wanted_parent) = entry.unwrap();
            assert_eq!(
                parent, wanted_parent,
                "{name} hangs off {parent} in the file and {wanted_parent} in the model"
            );
            for k in 0..3 {
                assert!(
                    (at[k] - wanted_at[k]).abs() < 1e-9,
                    "{name} is at {at:?} in the file and {wanted_at:?} in the model"
                );
            }
        }
    }

    type Placed = std::collections::HashMap<String, ([f64; 3], String)>;

    /// World position and parent name of every body the model holds.
    fn model_tree(model: &mujoco::MjModel) -> Placed {
        let mut out = Placed::new();
        for b in 1..sim_bridge::dim(model.nbody) {
            let (mut at, mut i) = (Vector3::zeros(), b);
            while i != 0 {
                at += sim_bridge::body_pos(model, i);
                i = usize::try_from(model.body_parentid[i]).unwrap_or(0);
            }
            let parent = usize::try_from(model.body_parentid[b]).unwrap_or(0);
            let parent_name = if parent == 0 {
                "world".to_owned()
            } else {
                sim_bridge::body_name(model, parent)
                    .unwrap_or_default()
                    .to_owned()
            };
            out.insert(
                sim_bridge::body_name(model, b)
                    .unwrap_or_default()
                    .to_owned(),
                ([at.x, at.y, at.z], parent_name),
            );
        }
        out
    }

    /// The same, read back out of the XML by walking its nesting.
    fn file_tree(xml: &str) -> Placed {
        let mut out = Placed::new();
        let mut stack: Vec<(String, [f64; 3])> = vec![("world".to_owned(), [0.0; 3])];
        for line in xml.lines() {
            let s = line.trim();
            if s == "</body>" {
                stack.pop();
                continue;
            }
            let Some(rest) = s.strip_prefix("<body name=\"") else {
                continue;
            };
            let name = rest[..rest.find('"').unwrap()].to_owned();
            let pos = s.find("pos=\"").map_or([0.0; 3], |i| {
                let r = &s[i + 5..];
                let v: Vec<f64> = r[..r.find('"').unwrap()]
                    .split_whitespace()
                    .map(|x| x.parse().unwrap())
                    .collect();
                [v[0], v[1], v[2]]
            });
            let (parent_name, parent_at) = stack.last().unwrap().clone();
            let at = [
                parent_at[0] + pos[0],
                parent_at[1] + pos[1],
                parent_at[2] + pos[2],
            ];
            out.insert(name.clone(), (at, parent_name));
            stack.push((name, at));
        }
        out
    }

    /// An equality names bodies the same file defines.
    ///
    /// A constraint between names that are not in the document is not a soft
    /// constraint — it is an unloadable file. Reading the trike's export is
    /// what turned this up, so it is the artifact checking itself.
    #[test]
    fn an_equality_names_bodies_the_file_defines() {
        let m = Mechanism::builder("anchored loop")
            .part(sphere_part("base"))
            .part(sphere_part("arm"))
            .joint(JointDef::new(
                "to_world",
                "world",
                "base",
                JointKind::Free,
                Point3::new(0.0, 0.0, 7.0),
                Vector3::z(),
            ))
            .joint(JointDef::new(
                "elbow",
                "base",
                "arm",
                JointKind::Revolute,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .linkage(LinkageDef::new(
                "tie",
                "arm",
                "base",
                LinkageKind::Ball,
                Point3::new(1.0, 0.0, 0.0),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        let defined: Vec<&str> = xml
            .match_indices("<body name=\"")
            .map(|(i, pat)| {
                let rest = &xml[i + pat.len()..];
                &rest[..rest.find('"').unwrap()]
            })
            .collect();

        let found = xml
            .lines()
            .find(|l| l.trim_start().starts_with("<connect "));
        assert!(found.is_some(), "no connect element:\n{xml}");
        let connect = found.unwrap();
        for attr in ["body1=\"", "body2=\""] {
            let rest = &connect[connect.find(attr).unwrap() + attr.len()..];
            let named = &rest[..rest.find('"').unwrap()];
            assert!(
                defined.contains(&named),
                "the constraint names {named}, which the file never defines; \
                 bodies present: {defined:?}"
            );
        }
    }

    /// The file and the model describe the **same** constraint.
    ///
    /// ⚠ Two paths build a linkage — `to_model` fills `eq_solimp`, `to_mjcf`
    /// writes an attribute — and only one of them was made stiff at first.
    /// A `<connect>` with no `solimp` is not neutral: MuJoCo supplies its
    /// contact default, which is the setting measured at 32.9 mm of drift.
    /// So this compares the two paths rather than restating a literal.
    #[test]
    fn the_file_and_the_model_agree_on_how_stiff_a_linkage_is() {
        let m = Mechanism::builder("loop")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .linkage(LinkageDef::new(
                "coupler",
                "a",
                "b",
                LinkageKind::Ball,
                Point3::new(1.0, -2.0, 3.0),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        let model = m.to_model(2.0, 2.0).unwrap();

        // ⚠ Spelled out rather than calling the writer's own `join`: an
        // oracle that shares the formatter agrees with it by construction.
        let solimp = format!(
            "solimp=\"{} {} {} {} {}\"",
            model.eq_solimp[0],
            model.eq_solimp[1],
            model.eq_solimp[2],
            model.eq_solimp[3],
            model.eq_solimp[4]
        );
        let solref = format!("solref=\"{} {}\"", model.eq_solref[0], model.eq_solref[1]);

        // ⚠ On the element, not in the sheet. Asking whether the *document*
        // contains these numbers passes with them written into a comment,
        // which is to say it passes with the constraint left soft.
        let found = xml
            .lines()
            .find(|l| l.trim_start().starts_with("<connect "));
        assert!(found.is_some(), "no connect element:\n{xml}");
        let connect = found.unwrap();
        assert!(
            connect.contains(&solimp) && connect.contains(&solref),
            "the exported file would be solved differently from the model it \
             came from: wanted {solimp} {solref} on\n{connect}"
        );
    }

    #[test]
    fn a_mechanism_without_linkages_emits_no_equality_block() {
        let m = Mechanism::builder("plain")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::new(3.0, 0.0, 0.0),
                Vector3::y(),
            ))
            .build();
        let xml = m.to_mjcf(RES).unwrap();
        assert!(
            !xml.contains("<equality>"),
            "an empty equality block is noise:\n{xml}"
        );
    }

    /// A weld emits no `<joint>`, but the body it attaches must still be
    /// placed: MuJoCo positions a child body by `<body pos>`, which comes from
    /// the first joint's anchor whatever kind that joint is. Nothing checked
    /// that the weld path preserved it.
    #[test]
    fn a_welded_body_keeps_its_pose_in_mjcf() {
        let m = Mechanism::builder("weld_pose")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "weld",
                "a",
                "b",
                JointKind::Fixed,
                Point3::new(3.0, -4.0, 5.0),
                Vector3::z(),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(
            xml.contains("<body name=\"b\" pos=\"3 -4 5\">"),
            "the welded body must keep the weld's anchor as its pose, got:\n{xml}"
        );
    }

    #[test]
    fn joint_type_free_mapped() {
        let m = Mechanism::builder("free_test")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(JointDef::new(
                "fj",
                "a",
                "b",
                JointKind::Free,
                Point3::origin(),
                Vector3::z(),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(
            xml.contains("<freejoint name=\"fj\"/>"),
            "expected <freejoint>, got:\n{xml}"
        );
    }

    // ── 4. Joint range ──────────────────────────────────────────────

    #[test]
    fn joint_range_emitted() {
        let m = Mechanism::builder("ranged")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(
                JointDef::new(
                    "j",
                    "a",
                    "b",
                    JointKind::Revolute,
                    Point3::origin(),
                    Vector3::z(),
                )
                .with_range(-1.5, 1.5),
            )
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(xml.contains("range=\"-1.5 1.5\""), "missing range attr");
        assert!(xml.contains("limited=\"true\""), "missing limited attr");
    }

    #[test]
    fn joint_without_range_has_no_limited() {
        let xml = two_part_mechanism().to_mjcf(RES).unwrap();
        assert!(!xml.contains("limited="), "unexpected limited attr");
        assert!(!xml.contains("range="), "unexpected range attr");
    }

    // ── 5. Tendon sites on bodies ───────────────────────────────────

    #[test]
    fn tendon_sites_on_bodies() {
        let m = Mechanism::builder("tendon_test")
            .part(cuboid_part("palm"))
            .part(cuboid_part("finger"))
            .joint(JointDef::new(
                "j",
                "palm",
                "finger",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .tendon(TendonDef::new(
                "flex",
                vec![
                    TendonWaypoint::new("palm", Point3::new(1.0, 2.0, 3.0)),
                    TendonWaypoint::new("palm", Point3::new(1.0, 4.0, 3.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 1.0, 0.0)),
                    TendonWaypoint::new("finger", Point3::new(0.0, 5.0, 0.0)),
                ],
                1.0,
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();

        // Sites on palm body.
        assert!(xml.contains("site name=\"flex_s0\" pos=\"1 2 3\""));
        assert!(xml.contains("site name=\"flex_s1\" pos=\"1 4 3\""));
        // Sites on finger body.
        assert!(xml.contains("site name=\"flex_s2\" pos=\"0 1 0\""));
        assert!(xml.contains("site name=\"flex_s3\" pos=\"0 5 0\""));

        // Palm sites should appear inside the palm body (before finger body opens).
        let palm_open = xml.find("<body name=\"palm\">").unwrap();
        let finger_open = xml.find("<body name=\"finger\"").unwrap();
        let s0_pos = xml.find("flex_s0").unwrap();
        let s2_pos = xml.find("flex_s2").unwrap();
        assert!(
            s0_pos > palm_open && s0_pos < finger_open,
            "s0 not in palm body"
        );
        assert!(s2_pos > finger_open, "s2 not in finger body");
    }

    // ── 6. Tendon spatial element ───────────────────────────────────

    #[test]
    fn tendon_spatial_element() {
        let m = Mechanism::builder("t")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .tendon(
                TendonDef::new(
                    "cable",
                    vec![
                        TendonWaypoint::new("a", Point3::origin()),
                        TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                    ],
                    0.5,
                )
                .with_stiffness(200.0)
                .with_damping(10.0),
            )
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(xml.contains("<tendon>"));
        assert!(xml.contains("<spatial name=\"cable\""));
        assert!(xml.contains("stiffness=\"200\""));
        assert!(xml.contains("damping=\"10\""));
        assert!(xml.contains("<site site=\"cable_s0\"/>"));
        assert!(xml.contains("<site site=\"cable_s1\"/>"));
        assert!(xml.contains("</spatial>"));
        assert!(xml.contains("</tendon>"));
    }

    // ── 7. Actuator motor ───────────────────────────────────────────

    #[test]
    fn actuator_motor() {
        let m = Mechanism::builder("act")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .tendon(TendonDef::new(
                "t",
                vec![
                    TendonWaypoint::new("a", Point3::origin()),
                    TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                ],
                0.5,
            ))
            .actuator(
                ActuatorDef::new("motor_1", "t", ActuatorKind::Motor, (-50.0, 50.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(xml.contains("<actuator>"));
        assert!(xml.contains("<general name=\"motor_1\" tendon=\"t\""));
        assert!(xml.contains("forcerange=\"-50 50\""));
        assert!(xml.contains("ctrlrange=\"-1 1\""));
        assert!(xml.contains("gear=\"50\""), "expected gear=50 in:\n{xml}");
        assert!(xml.contains("</actuator>"));
    }

    // ── 8. Actuator muscle ──────────────────────────────────────────

    #[test]
    fn actuator_muscle() {
        let m = Mechanism::builder("musc")
            .part(cuboid_part("a"))
            .part(cuboid_part("b"))
            .joint(JointDef::new(
                "j",
                "a",
                "b",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .tendon(TendonDef::new(
                "t",
                vec![
                    TendonWaypoint::new("a", Point3::origin()),
                    TendonWaypoint::new("b", Point3::new(0.0, 5.0, 0.0)),
                ],
                0.5,
            ))
            .actuator(ActuatorDef::new(
                "bicep",
                "t",
                ActuatorKind::Muscle,
                (0.0, 200.0),
            ))
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(xml.contains("<muscle name=\"bicep\" tendon=\"t\""));
        assert!(xml.contains("forcerange=\"0 200\""));
        // No ctrl_range set → attribute absent.
        assert!(!xml.contains("ctrlrange="));
    }

    // ── 9. Bio-gripper round trip ───────────────────────────────────

    #[test]
    fn bio_gripper_round_trip() {
        let palm = Solid::cuboid(Vector3::new(18.0, 22.0, 4.0));
        let finger = Solid::capsule(3.0, 12.0);
        let mat = pla();

        let m = Mechanism::builder("bio_gripper")
            .part(Part::new("palm", palm, mat.clone()))
            .part(Part::new("finger_1", finger.clone(), mat.clone()))
            .part(Part::new("finger_2", finger, mat))
            .joint(
                JointDef::new(
                    "knuckle_1",
                    "palm",
                    "finger_1",
                    JointKind::Revolute,
                    Point3::new(10.0, 20.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.1, 1.8),
            )
            .joint(
                JointDef::new(
                    "knuckle_2",
                    "palm",
                    "finger_2",
                    JointKind::Revolute,
                    Point3::new(-10.0, 20.0, 0.0),
                    Vector3::x(),
                )
                .with_range(-0.1, 1.8),
            )
            .tendon(
                TendonDef::new(
                    "flexor_1",
                    vec![
                        TendonWaypoint::new("palm", Point3::new(8.0, -10.0, 0.0)),
                        TendonWaypoint::new("palm", Point3::new(8.0, 18.0, 0.0)),
                        TendonWaypoint::new("finger_1", Point3::new(0.0, 5.0, 0.0)),
                        TendonWaypoint::new("finger_1", Point3::new(0.0, 20.0, 0.0)),
                    ],
                    1.5,
                )
                .with_stiffness(100.0)
                .with_damping(5.0),
            )
            .actuator(
                ActuatorDef::new("motor_1", "flexor_1", ActuatorKind::Motor, (-50.0, 50.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .build();

        let xml = m.to_mjcf(RES).unwrap();

        // ── Structural checks ───────────────────────────────────────
        // 3 bodies.
        assert!(xml.contains("<body name=\"palm\">"));
        assert!(xml.contains("<body name=\"finger_1\""));
        assert!(xml.contains("<body name=\"finger_2\""));

        // 3 mesh assets.
        assert!(xml.contains("<mesh name=\"palm_mesh\""));
        assert!(xml.contains("<mesh name=\"finger_1_mesh\""));
        assert!(xml.contains("<mesh name=\"finger_2_mesh\""));

        // 2 joints on child bodies.
        assert!(xml.contains("<joint name=\"knuckle_1\" type=\"hinge\""));
        assert!(xml.contains("<joint name=\"knuckle_2\" type=\"hinge\""));

        // 1 spatial tendon with 4 site refs.
        assert!(xml.contains("<spatial name=\"flexor_1\""));
        assert!(xml.contains("<site site=\"flexor_1_s0\"/>"));
        assert!(xml.contains("<site site=\"flexor_1_s1\"/>"));
        assert!(xml.contains("<site site=\"flexor_1_s2\"/>"));
        assert!(xml.contains("<site site=\"flexor_1_s3\"/>"));

        // 4 site declarations on bodies.
        assert!(xml.contains("site name=\"flexor_1_s0\""));
        assert!(xml.contains("site name=\"flexor_1_s3\""));

        // 1 actuator.
        assert!(xml.contains("<general name=\"motor_1\" tendon=\"flexor_1\""));

        // Palm is root → finger bodies nested inside.
        let palm_pos = xml.find("<body name=\"palm\">").unwrap();
        let f1_pos = xml.find("<body name=\"finger_1\"").unwrap();
        let f2_pos = xml.find("<body name=\"finger_2\"").unwrap();
        assert!(palm_pos < f1_pos);
        assert!(palm_pos < f2_pos);
    }

    // ── 9b. Stiffness/damping on joints ─────────────────────────────

    #[test]
    fn joint_stiffness_damping_emitted() {
        let m = Mechanism::builder("sd")
            .part(sphere_part("a"))
            .part(sphere_part("b"))
            .joint(
                JointDef::new(
                    "j",
                    "a",
                    "b",
                    JointKind::Revolute,
                    Point3::origin(),
                    Vector3::z(),
                )
                .with_stiffness(1000.0)
                .with_damping(10.0),
            )
            .build();

        let xml = m.to_mjcf(RES).unwrap();
        assert!(
            xml.contains("stiffness=\"1000\""),
            "missing stiffness attr in:\n{xml}"
        );
        assert!(
            xml.contains("damping=\"10\""),
            "missing damping attr in:\n{xml}"
        );
    }

    #[test]
    fn joint_without_stiffness_damping_omits_attrs() {
        let xml = two_part_mechanism().to_mjcf(RES).unwrap();
        // No joints have stiffness/damping set → attributes absent.
        assert!(
            !xml.contains("stiffness="),
            "unexpected stiffness attr in:\n{xml}"
        );
        // Note: "damping=" could appear in tendon elements, but two_part_mechanism
        // has no tendons.
        assert!(
            !xml.contains("damping="),
            "unexpected damping attr in:\n{xml}"
        );
    }

    // ── 10. Mesh data embedded ──────────────────────────────────────

    #[test]
    fn mesh_data_embedded() {
        let m = Mechanism::builder("mesh_test")
            .part(sphere_part("ball"))
            .build();

        let xml = m.to_mjcf(RES).unwrap();

        // The mesh element should have vertex and face data.
        assert!(xml.contains("vertex=\""), "missing vertex data");
        assert!(xml.contains("face=\""), "missing face data");

        // Extract the vertex attribute to verify it has actual coordinates.
        let mesh_line = xml
            .lines()
            .find(|l| l.contains("<mesh name=\"ball_mesh\""))
            .unwrap();
        assert!(
            mesh_line.contains("vertex=\""),
            "mesh element missing vertex attr"
        );
        assert!(
            mesh_line.contains("face=\""),
            "mesh element missing face attr"
        );
    }

    // ── 11. XML well-formed ─────────────────────────────────────────

    #[test]
    fn xml_well_formed() {
        let m = two_part_mechanism();
        let xml = m.to_mjcf(RES).unwrap();

        // Verify matching open/close tags for all structural elements.
        let tag_pairs = [
            ("<mujoco", "</mujoco>"),
            ("<asset>", "</asset>"),
            ("<worldbody>", "</worldbody>"),
        ];
        for (open, close) in tag_pairs {
            let open_count = xml.matches(open).count();
            let close_count = xml.matches(close).count();
            assert_eq!(
                open_count, close_count,
                "mismatched {open} / {close}: {open_count} opens vs {close_count} closes"
            );
        }

        // Each <body> has a matching </body>.
        let body_opens = xml.matches("<body ").count();
        let body_closes = xml.matches("</body>").count();
        assert_eq!(
            body_opens, body_closes,
            "mismatched <body> / </body>: {body_opens} vs {body_closes}"
        );

        // Self-closing tags are well-formed.
        assert!(xml.contains("/>"), "expected self-closing tags");
        // No unclosed non-self-closing tags (basic check: every < has a matching >).
        assert_eq!(
            xml.matches('<').count(),
            xml.matches('>').count(),
            "mismatched < and > counts"
        );
    }

    // ── 12. Collision excludes, timestep, mass_cell_size, joint velocity ─

    #[test]
    fn mjcf_emits_excludes_timestep_and_joint_velocity() {
        let m = Mechanism::builder("knobs_mjcf")
            .part(Part::new(
                "base",
                Solid::cuboid(Vector3::new(8.0, 8.0, 8.0)),
                pla(),
            ))
            .part(Part::new("rotor", Solid::cylinder(6.0, 4.0), pla()))
            .joint(JointDef::new(
                "axle",
                "base",
                "rotor",
                JointKind::Revolute,
                Point3::origin(),
                Vector3::z(),
            ))
            .actuator(
                ActuatorDef::joint_velocity("spin", "axle", 25.0, (-500.0, 500.0))
                    .with_ctrl_range(-10.0, 10.0),
            )
            .actuator(
                ActuatorDef::on_joint("torque", "axle", ActuatorKind::Motor, (-200.0, 200.0))
                    .with_ctrl_range(-1.0, 1.0),
            )
            .exclude_collision("base", "rotor")
            .timestep(0.002)
            .mass_cell_size(2.0)
            .build();

        let xml = m.to_mjcf(RES).unwrap();

        assert!(
            xml.contains("<option timestep=\"0.002\" gravity=\"0 0 -9810\"/>"),
            "missing custom timestep in:\n{xml}"
        );
        assert!(
            xml.contains("<contact>\n    <exclude body1=\"base\" body2=\"rotor\"/>\n  </contact>"),
            "missing <contact><exclude> in:\n{xml}"
        );

        let vel_line = xml
            .lines()
            .find(|l| l.contains("<velocity name=\"spin\""))
            .unwrap();
        assert!(vel_line.contains("joint=\"axle\""), "vel line: {vel_line}");
        assert!(vel_line.contains("kv=\"25\""), "vel line: {vel_line}");
        assert!(
            vel_line.contains("forcerange=\"-500 500\""),
            "vel line: {vel_line}"
        );
        assert!(
            vel_line.contains("ctrlrange=\"-10 10\""),
            "vel line: {vel_line}"
        );
        assert!(
            !vel_line.contains("gear="),
            "velocity actuator must not rescale gear: {vel_line}"
        );

        let motor_line = xml
            .lines()
            .find(|l| l.contains("<general name=\"torque\""))
            .unwrap();
        assert!(
            motor_line.contains("joint=\"axle\""),
            "motor line: {motor_line}"
        );
        assert!(
            motor_line.contains("gear=\"200\""),
            "motor line: {motor_line}"
        );

        // Must parse cleanly into a valid MjModel via pure-Rust MuJoCo compiler.
        let model = mujoco::load_model_xml_str(&xml, None).unwrap();
        assert_eq!(model.nexclude, 1);
        assert_eq!(model.nactuator, 2);
        assert!((model.opt.timestep - 0.002).abs() < 1e-12);
    }
}
