//! Canonical joint × topology and contact conformance fixtures for CPU/GPU
//! differential testing.
//!
//! All fixtures are valid MuJoCo 4.1+ models compiled through `mujoco` and
//! equipped with non-degenerate operating points `(qpos, qvel)` so every
//! kinematic, Coriolis, damping, and contact-constraint term is live.

use std::fmt::Write as _;

use mujoco::{MjContact, MjData, MjModel, SolverType};
use nalgebra::{UnitQuaternion, Vector3};

use crate::views::dim;

/// One dynamics conformance case: a compiled [`MjModel`] plus a non-degenerate
/// `(qpos, qvel)` operating point.
pub struct ConformanceCase {
    /// Stable case label (used in test failure messages).
    pub name: &'static str,
    /// Compiled model under test.
    pub model: MjModel,
    /// Generalized position operating point (length `model.nq`).
    pub qpos: Vec<f64>,
    /// Generalized velocity operating point (length `model.nv`).
    pub qvel: Vec<f64>,
}

/// One engine-independent contact captured from CPU collision for identical
/// injection into GPU constraint-stage buffers.
#[derive(Debug, Clone)]
pub struct ContactSpec {
    /// World-space contact position.
    pub pos: [f64; 3],
    /// World-space unit normal (`geom1 → geom2`).
    pub normal: [f64; 3],
    /// Penetration depth (positive when overlapping).
    pub depth: f64,
    /// Combined sliding friction coefficient (`friction[0]`).
    pub mu: f64,
    /// Combined torsional friction coefficient (`friction[2]`).
    pub mu_torsion: f64,
    /// Contact dimension (`1`, `3`, or `4`).
    pub condim: usize,
    /// First geom index.
    pub geom1: usize,
    /// Second geom index.
    pub geom2: usize,
}

impl ContactSpec {
    /// Capture a CPU-generated [`MjContact`] between two geoms (`None` for flex
    /// contacts whose geom index is negative).
    #[must_use]
    pub fn from_contact(c: &MjContact) -> Option<Self> {
        let geom1 = usize::try_from(c.geom[0]).ok()?;
        let geom2 = usize::try_from(c.geom[1]).ok()?;
        let condim = usize::try_from(c.dim).ok()?;
        Some(Self {
            pos: c.pos,
            normal: [c.frame[0], c.frame[1], c.frame[2]],
            depth: -c.dist,
            mu: c.friction[0],
            mu_torsion: c.friction[2],
            condim,
            geom1,
            geom2,
        })
    }
}

/// A contact conformance case: a free rigid body resting on a ground plane.
#[derive(Debug, Clone)]
pub struct ContactConformanceCase {
    /// Stable case label.
    pub name: &'static str,
    /// Compiled model under test.
    pub model: MjModel,
    /// Generalized position operating point (length `model.nq`).
    pub qpos: Vec<f64>,
    /// Generalized velocity operating point (length `model.nv`).
    pub qvel: Vec<f64>,
}

/// CPU reference outputs for the constraint stage plus the generated contacts.
#[derive(Debug, Clone)]
pub struct ConstraintOracle {
    /// Number of assembled constraint rows (`data.nefc`).
    pub n_rows: usize,
    /// Per-row constraint diagonal `D = 1/R`.
    pub efc_d: Vec<f64>,
    /// Per-row reference acceleration.
    pub efc_aref: Vec<f64>,
    /// Post-solve generalized acceleration (length `nv`).
    pub qacc: Vec<f64>,
    /// Post-solve constraint force in joint space (length `nv`).
    pub qfrc_constraint: Vec<f64>,
    /// CPU-generated contacts for identical GPU injection.
    pub contacts: Vec<ContactSpec>,
}

/// One step of a frozen-contact resting rollout on the CPU oracle.
#[derive(Debug, Clone)]
pub struct RolloutStep {
    /// Generalized position after this step (length `nq`).
    pub qpos: Vec<f64>,
    /// Generalized velocity after this step (length `nv`).
    pub qvel: Vec<f64>,
    /// Constraint force in joint space after this step (length `nv`).
    pub qfrc_constraint: Vec<f64>,
}

// Static compile-time-verified fixture XML helper.
#[allow(clippy::expect_used)]
fn compile_xml(xml: &str) -> MjModel {
    mujoco::load_model_xml_str(xml, None).expect("conformance fixture XML must compile")
}

/// Normalized quaternion `[w, x, y, z]` tilted away from identity.
fn tilted_quat() -> [f64; 4] {
    let q = UnitQuaternion::from_euler_angles(0.3, -0.25, 0.4);
    let c = q.coords;
    [c.w, c.x, c.y, c.z]
}

fn axes() -> [Vector3<f64>; 3] {
    [
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(1.0, 0.3, 0.0).normalize(),
        Vector3::new(0.2, 1.0, 0.1).normalize(),
    ]
}

fn link_inertial_xml(len: f64) -> String {
    let mass = 0.4;
    let it = mass * len * len / 12.0;
    format!(
        r#"<inertial pos="0.05 0.03 {}" mass="{mass}" diaginertia="{it} {} {}"/>"#,
        -len,
        0.7 * it,
        0.45 * it,
    )
}

fn fmt_vec3(v: Vector3<f64>) -> String {
    format!("{} {} {}", v.x, v.y, v.z)
}

fn wrap_world(name: &str, opts: &str, body_xml: &str, extra_xml: &str) -> MjModel {
    compile_xml(&format!(
        r#"<mujoco model="{name}">
  <compiler angle="radian" boundmass="0" boundinertia="0"/>
  <option {opts}/>
  <worldbody>
{body_xml}
  </worldbody>
{extra_xml}
</mujoco>"#
    ))
}

fn damp_model(model: &mut MjModel, damping: f64) {
    if damping > 0.0 {
        model.dof_damping.fill(damping);
        let mut d = mujoco::make_data(model);
        mujoco::set_const(model, &mut d);
    }
}

fn single_body_cases(ax: &[Vector3<f64>; 3], l: f64, cases: &mut Vec<ConformanceCase>) {
    let inert = link_inertial_xml(l);
    let opts = r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#;
    let q = tilted_quat();

    cases.push(ConformanceCase {
        name: "hinge_single",
        model: wrap_world(
            "hinge_single",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/><{}/></body>"#,
                fmt_vec3(ax[0]),
                inert.trim_start_matches('<').trim_end_matches("/>")
            ),
            "",
        ),
        qpos: vec![0.3],
        qvel: vec![0.8],
    });
    cases.push(ConformanceCase {
        name: "hinge_offset_pivot",
        model: wrap_world(
            "hinge_offset_pivot",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" pos="0.08 -0.05 0.06" axis="{}"/>{inert}</body>"#,
                fmt_vec3(ax[1]),
            ),
            "",
        ),
        qpos: vec![0.3],
        qvel: vec![0.8],
    });
    cases.push(ConformanceCase {
        name: "slide_single",
        model: wrap_world(
            "slide_single",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="s0" type="slide" axis="{}"/>{inert}</body>"#,
                fmt_vec3(ax[1]),
            ),
            "",
        ),
        qpos: vec![0.2],
        qvel: vec![0.7],
    });
    cases.push(ConformanceCase {
        name: "ball_root",
        model: wrap_world(
            "ball_root",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="ball0" type="ball"/>{inert}</body>"#
            ),
            "",
        ),
        qpos: q.to_vec(),
        qvel: vec![0.5, -0.3, 0.7],
    });
    cases.push(ConformanceCase {
        name: "ball_offset_pivot",
        model: wrap_world(
            "ball_offset_pivot",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="ball0" type="ball" pos="0.08 -0.05 0.06"/>{inert}</body>"#
            ),
            "",
        ),
        qpos: q.to_vec(),
        qvel: vec![0.5, -0.3, 0.7],
    });
    cases.push(ConformanceCase {
        name: "free_root_tumbling",
        model: wrap_world(
            "free_root_tumbling",
            opts,
            &format!(r#"    <body name="l0" pos="0 0 0"><freejoint name="free0"/>{inert}</body>"#),
            "",
        ),
        qpos: vec![0.1, -0.2, 0.3, q[0], q[1], q[2], q[3]],
        qvel: vec![0.6, -0.4, 0.5, 0.5, -0.3, 0.7],
    });
}

fn chain_and_tree_cases(ax: &[Vector3<f64>; 3], l: f64, cases: &mut Vec<ConformanceCase>) {
    let inert = link_inertial_xml(l);
    let opts = r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#;
    let q = tilted_quat();

    for (name, spatial, n) in [
        ("hinge2_parallel", false, 2_usize),
        ("hinge2_spatial", true, 2),
        ("hinge3_spatial", true, 3),
    ] {
        let mut body_xml = String::new();
        for i in 0..n {
            let pos = if i == 0 {
                "0 0 0".to_owned()
            } else {
                format!("0 0 {}", -l)
            };
            let axis = if spatial { ax[i] } else { ax[0] };
            writeln!(
                body_xml,
                r#"    <body name="l{i}" pos="{pos}"><joint name="h{i}" type="hinge" axis="{}"/>{inert}"#,
                fmt_vec3(axis),
            )
            .ok();
        }
        for _ in 0..n {
            body_xml.push_str("    </body>\n");
        }
        cases.push(ConformanceCase {
            name,
            model: wrap_world(name, opts, &body_xml, ""),
            qpos: vec![0.3, -0.4, 0.25][..n].to_vec(),
            qvel: vec![0.9, -1.2, 0.7][..n].to_vec(),
        });
    }

    cases.push(ConformanceCase {
        name: "hinge_then_ball",
        model: wrap_world(
            "hinge_then_ball",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}
      <body name="l1" pos="0 0 {}"><joint name="ball1" type="ball"/>{inert}</body>
    </body>"#,
                fmt_vec3(ax[1]),
                -l,
            ),
            "",
        ),
        qpos: vec![0.3, q[0], q[1], q[2], q[3]],
        qvel: vec![0.9, 0.5, -0.3, 0.7],
    });

    cases.push(ConformanceCase {
        name: "hinge_then_ball_offset",
        model: wrap_world(
            "hinge_then_ball_offset",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}
      <body name="l1" pos="0 0 {}"><joint name="ball1" type="ball" pos="0.06 -0.04 0.09"/>{inert}</body>
    </body>"#,
                fmt_vec3(ax[1]),
                -l,
            ),
            "",
        ),
        qpos: vec![0.3, q[0], q[1], q[2], q[3]],
        qvel: vec![0.9, 0.5, -0.3, 0.7],
    });
}

fn multi_joint_and_branch_cases(ax: &[Vector3<f64>; 3], l: f64, cases: &mut Vec<ConformanceCase>) {
    let inert = link_inertial_xml(l);
    let opts = r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#;
    let q = tilted_quat();

    cases.push(ConformanceCase {
        name: "multi_joint_body",
        model: wrap_world(
            "multi_joint_body",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0">
      <joint name="h0" type="hinge" axis="{}"/>
      <joint name="h1" type="hinge" axis="{}"/>
      {inert}
    </body>"#,
                fmt_vec3(ax[1]),
                fmt_vec3(ax[2]),
            ),
            "",
        ),
        qpos: vec![0.3, -0.35],
        qvel: vec![0.8, -0.6],
    });

    cases.push(ConformanceCase {
        name: "multi_joint_with_ball_offset",
        model: wrap_world(
            "multi_joint_with_ball_offset",
            opts,
            &format!(
                r#"    <body name="l0" pos="0.1 -0.05 0.2">
      <joint name="h0" type="hinge" pos="0 0.02 -0.03" axis="{}"/>
      <joint name="s1" type="slide" pos="0.01 0 0.04" axis="{}"/>
      <joint name="b2" type="ball" pos="-0.04 0.06 0.05"/>
      {inert}
    </body>"#,
                fmt_vec3(ax[1]),
                fmt_vec3(ax[2]),
            ),
            "",
        ),
        qpos: vec![0.35, 0.12, q[0], q[1], q[2], q[3]],
        qvel: vec![0.7, -0.4, 0.5, -0.3, 0.6],
    });

    cases.push(ConformanceCase {
        name: "branched_hinge",
        model: wrap_world(
            "branched_hinge",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}
      <body name="l1" pos="0 0 {}"><joint name="h1" type="hinge" axis="{}"/>{inert}</body>
      <body name="l2" pos="0.1 0 {}"><joint name="h2" type="hinge" axis="{}"/>{inert}</body>
    </body>"#,
                fmt_vec3(ax[0]),
                -l,
                fmt_vec3(ax[1]),
                -l,
                fmt_vec3(ax[2]),
            ),
            "",
        ),
        qpos: vec![0.3, -0.4, 0.25],
        qvel: vec![0.9, -1.2, 0.7],
    });

    cases.push(ConformanceCase {
        name: "slide_then_hinge",
        model: wrap_world(
            "slide_then_hinge",
            opts,
            &format!(
                r#"    <body name="l0" pos="0 0 0"><joint name="s0" type="slide" axis="{}"/>{inert}
      <body name="l1" pos="0 0 {}"><joint name="h1" type="hinge" axis="{}"/>{inert}</body>
    </body>"#,
                fmt_vec3(ax[1]),
                -l,
                fmt_vec3(ax[2]),
            ),
            "",
        ),
        qpos: vec![0.2, -0.35],
        qvel: vec![0.7, -0.6],
    });
}

fn tendon_case(ax: &[Vector3<f64>; 3], l: f64) -> ConformanceCase {
    let inert = link_inertial_xml(l);
    let opts = r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#;
    let extra = concat!(
        "  <tendon><spatial name=\"spring_tendon\" stiffness=\"50\" springlength=\"0 0\">",
        "<site site=\"anchor\"/><site site=\"tip\"/></spatial></tendon>",
    );
    ConformanceCase {
        name: "spatial_tendon_spring",
        model: wrap_world(
            "spatial_tendon_spring",
            opts,
            &format!(
                r#"    <site name="anchor" pos="0.3 0.05 0.1" size="0.01"/>
    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}
      <site name="tip" pos="0 0 {}" size="0.01"/>
    </body>"#,
                fmt_vec3(ax[1]),
                -l,
            ),
            extra,
        ),
        qpos: vec![0.4],
        qvel: vec![0.6],
    }
}

/// Build the full joint × topology dynamics conformance matrix.
///
/// Includes single-body roots (`hinge`, `hinge_offset_pivot`, `slide`, `ball`,
/// `ball_offset_pivot`, `free`), serial hinge chains, non-root ball joints
/// (centered and offset), multi-joint bodies (including an offset ball anchor),
/// branched trees, mixed slide→hinge chains, and a spatial-tendon spring case
/// (which GPU suites filter out by name).
#[must_use]
pub fn dynamics_conformance_matrix() -> Vec<ConformanceCase> {
    let ax = axes();
    let l = 0.4;
    let mut cases = Vec::new();
    single_body_cases(&ax, l, &mut cases);
    chain_and_tree_cases(&ax, l, &mut cases);
    multi_joint_and_branch_cases(&ax, l, &mut cases);
    cases.push(tendon_case(&ax, l));
    cases
}

/// Build the damped-integration conformance matrix (`damping = 2.0`,
/// `stiffness = 0`) for comparing multi-step implicit Euler damping solves.
#[must_use]
pub fn damped_conformance_matrix() -> Vec<ConformanceCase> {
    const D: f64 = 2.0;
    let ax = axes();
    let l = 0.4;
    let inert = link_inertial_xml(l);
    let opts = r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#;
    let q = tilted_quat();

    let mut cases = Vec::new();
    let mut push_damped = |name: &'static str, body_xml: String, qpos: Vec<f64>, qvel: Vec<f64>| {
        let mut model = wrap_world(name, opts, &body_xml, "");
        damp_model(&mut model, D);
        cases.push(ConformanceCase {
            name,
            model,
            qpos,
            qvel,
        });
    };

    push_damped(
        "hinge_single_damped",
        format!(
            r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}</body>"#,
            fmt_vec3(ax[0]),
        ),
        vec![0.3],
        vec![0.8],
    );
    push_damped(
        "slide_single_damped",
        format!(
            r#"    <body name="l0" pos="0 0 0"><joint name="s0" type="slide" axis="{}"/>{inert}</body>"#,
            fmt_vec3(ax[1]),
        ),
        vec![0.2],
        vec![0.7],
    );
    push_damped(
        "ball_root_damped",
        format!(
            r#"    <body name="l0" pos="0 0 0"><joint name="ball0" type="ball"/>{inert}</body>"#
        ),
        q.to_vec(),
        vec![0.5, -0.3, 0.7],
    );
    push_damped(
        "free_tumbling_damped",
        format!(r#"    <body name="l0" pos="0 0 0"><freejoint name="free0"/>{inert}</body>"#),
        vec![0.1, -0.2, 0.3, q[0], q[1], q[2], q[3]],
        vec![0.6, -0.4, 0.5, 0.5, -0.3, 0.7],
    );
    push_damped(
        "hinge3_spatial_damped",
        format!(
            r#"    <body name="l0" pos="0 0 0"><joint name="h0" type="hinge" axis="{}"/>{inert}
      <body name="l1" pos="0 0 {}"><joint name="h1" type="hinge" axis="{}"/>{inert}
        <body name="l2" pos="0 0 {}"><joint name="h2" type="hinge" axis="{}"/>{inert}</body>
      </body>
    </body>"#,
            fmt_vec3(ax[0]),
            -l,
            fmt_vec3(ax[1]),
            -l,
            fmt_vec3(ax[2]),
        ),
        vec![0.3, -0.4, 0.25],
        vec![0.9, -1.2, 0.7],
    );
    push_damped(
        "multi_joint_body_damped",
        format!(
            r#"    <body name="l0" pos="0 0 0">
      <joint name="h0" type="hinge" axis="{}"/>
      <joint name="h1" type="hinge" axis="{}"/>
      {inert}
    </body>"#,
            fmt_vec3(ax[1]),
            fmt_vec3(ax[2]),
        ),
        vec![0.3, -0.35],
        vec![0.8, -0.6],
    );

    cases
}

/// Two-body hinged chains near `MJ_MINVAL` (`1e-12`, `1e-14`, `1e-16`) testing
/// subtree-CoM normalization threshold parity.
#[must_use]
pub fn light_subtree_cases() -> Vec<ConformanceCase> {
    [
        ("light_subtree", 1e-12_f64),
        ("light_subtree_1e-14", 1e-14),
        ("light_subtree_1e-16", 1e-16),
    ]
    .into_iter()
    .map(|(name, tiny)| {
        // MuJoCo's XML compiler rejects moving-body mass <= MJ_MINVAL (1e-15);
        // compile above threshold and scale mass/inertia directly for the
        // sub-MJ_MINVAL case so `com_pos`'s MJ_MINVAL branch is still exercised.
        let compile_mass = tiny.max(1e-12);
        let body_xml = format!(
            r#"    <body name="a" pos="0 0 0">
      <joint name="ha" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 0" mass="{compile_mass:e}" diaginertia="{compile_mass:e} {compile_mass:e} {compile_mass:e}"/>
      <body name="b" pos="0.6 0 0">
        <joint name="hb" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 0" mass="{compile_mass:e}" diaginertia="{compile_mass:e} {compile_mass:e} {compile_mass:e}"/>
      </body>
    </body>"#
        );
        let mut model = wrap_world(
            name,
            r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#,
            &body_xml,
            "",
        );
        if tiny < compile_mass {
            for b in 1..dim(model.nbody) {
                model.body_mass[b] = tiny;
                model.body_inertia[3 * b] = tiny;
                model.body_inertia[3 * b + 1] = tiny;
                model.body_inertia[3 * b + 2] = tiny;
            }
            let mut d = mujoco::make_data(&model);
            mujoco::set_const(&mut model, &mut d);
        }
        ConformanceCase {
            name,
            model,
            qpos: vec![0.3, -0.4],
            qvel: vec![0.5, 0.2],
        }
    })
    .collect()
}

/// A simple body with two orthogonal slides along X and Y (`dof_simplenum > 0`,
/// uncoupled diagonal `qM` using `dof_M0`).
#[must_use]
pub fn two_slides_case() -> ConformanceCase {
    let model = wrap_world(
        "two_slides",
        r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#,
        r#"    <body name="slider" pos="0 0 0">
      <joint name="s0" type="slide" axis="1 0 0"/>
      <joint name="s1" type="slide" axis="0 1 0"/>
      <inertial pos="0 0 0" mass="1.1" diaginertia="0.1 0.2 0.3"/>
    </body>"#,
        "",
    );
    ConformanceCase {
        name: "two_slides",
        model,
        qpos: vec![0.2, -0.1],
        qvel: vec![0.7, -0.3],
    }
}

/// Two kinematic trees under world: a 2-link hinge chain and a free body with a
/// welded child.
#[must_use]
pub fn two_trees_case() -> ConformanceCase {
    let l = 0.4;
    let inert = link_inertial_xml(l);
    let q = tilted_quat();
    let model = wrap_world(
        "two_trees",
        r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler""#,
        &format!(
            r#"    <body name="a0" pos="0 0 0"><joint name="h0" type="hinge" axis="0 1 0"/>{inert}
      <body name="a1" pos="0 0 {}"><joint name="h1" type="hinge" axis="1 0 0"/>{inert}</body>
    </body>
    <body name="b0" pos="1.5 0 0"><freejoint name="free0"/>{inert}
      <body name="b1" pos="0 0.2 {}">{inert}</body>
    </body>"#,
            -l, -l,
        ),
        "",
    );
    ConformanceCase {
        name: "two_trees",
        model,
        qpos: vec![0.4, -0.3, 1.5, 0.1, -0.2, q[0], q[1], q[2], q[3]],
        qvel: vec![0.6, -0.8, 0.3, -0.2, 0.5, 0.9, -0.4, 0.7],
    }
}

// Fixture XML builder takes the full geom, joint, friction, and solver configuration.
#[allow(clippy::too_many_arguments)]
fn contact_fixture_custom(
    name: &'static str,
    condim: i32,
    mu: f64,
    mu_torsion: f64,
    impratio: f64,
    spheres: &[[f64; 3]],
    mass: f64,
    damping: f64,
    qpos_z_offset: f64,
) -> ContactConformanceCase {
    const RADIUS: f64 = 0.1;
    const ORIGIN_Z: f64 = 0.08;

    let it = 0.02 * mass;
    let mut sphere_xml = String::new();
    for (idx, p) in spheres.iter().enumerate() {
        writeln!(
            sphere_xml,
            r#"      <geom name="puck_geom_{idx}" type="sphere" pos="{} {} {}" size="{RADIUS}" condim="{condim}" friction="{mu} {mu_torsion} 0.0001"/>"#,
            p[0], p[1], p[2],
        )
        .ok();
    }

    let opts = format!(
        r#"timestep="0.002" gravity="0 0 -9.81" integrator="Euler" solver="Newton" cone="pyramidal" impratio="{impratio}" iterations="100""#
    );
    let body_xml = format!(
        r#"    <geom name="ground" type="plane" size="40 40 0.1" condim="{condim}" friction="{mu} {mu_torsion} 0.0001"/>
    <body name="puck" pos="0 0 {ORIGIN_Z}">
      <freejoint name="free"/>
      <inertial pos="0 0 0" mass="{mass}" diaginertia="{it} {} {}"/>
{sphere_xml}    </body>"#,
        1.3 * it,
        0.7 * it,
    );
    let mut model = wrap_world(name, &opts, &body_xml, "");
    damp_model(&mut model, damping);

    ContactConformanceCase {
        name,
        model,
        qpos: vec![0.0, 0.0, ORIGIN_Z + qpos_z_offset, 1.0, 0.0, 0.0, 0.0],
        qvel: vec![0.3, -0.2, -0.5, 0.1, 0.05, -0.08],
    }
}

/// Build the contact/constraint conformance matrix (`condim` 1, 3, 3-2pt, 4).
#[must_use]
pub fn contact_conformance_matrix() -> Vec<ContactConformanceCase> {
    vec![
        contact_fixture_custom(
            "contact_normal_only",
            1,
            0.0,
            0.005,
            1.0,
            &[[0.0, 0.0, 0.0]],
            1.0,
            0.0,
            0.0,
        ),
        contact_fixture_custom(
            "contact_pyramidal",
            3,
            0.8,
            0.005,
            2.0,
            &[[0.0, 0.0, 0.0]],
            1.0,
            0.0,
            0.0,
        ),
        contact_fixture_custom(
            "contact_pyramidal_2pt",
            3,
            0.8,
            0.005,
            2.0,
            &[[-0.15, 0.0, 0.0], [0.15, 0.0, 0.0]],
            1.0,
            0.0,
            0.0,
        ),
        contact_fixture_custom(
            "contact_torsional",
            4,
            0.8,
            0.3,
            2.0,
            &[[0.0, 0.0, 0.0]],
            1.0,
            0.0,
            0.0,
        ),
    ]
}

/// Pyramidal contact puck with uniform joint damping (`d = 2.0`).
#[must_use]
pub fn contact_damped_case() -> ContactConformanceCase {
    contact_fixture_custom(
        "contact_pyramidal_damped",
        3,
        0.8,
        0.005,
        2.0,
        &[[0.0, 0.0, 0.0]],
        1.0,
        2.0,
        0.0,
    )
}

/// Contact whose lever arm from the body origin is `2e-6` off the normal
/// (within `1e-6` of its 3.09 m length).
#[must_use]
pub fn contact_lever_arm_case() -> ContactConformanceCase {
    contact_fixture_custom(
        "contact_lever_arm",
        1,
        0.0,
        0.005,
        1.0,
        &[[2e-6, 0.0, -3.0]],
        1.0,
        0.0,
        3.0,
    )
}

/// Pyramidal contact whose facet `R` falls below `MJ_MINVAL` (`~5e-17`) on CPU.
#[must_use]
pub fn contact_tiny_facet_case() -> ContactConformanceCase {
    contact_fixture_custom(
        "contact_tiny_facet",
        3,
        1e-5,
        0.005,
        2.0,
        &[[0.0, 0.0, 0.0]],
        1e5,
        0.0,
        0.0,
    )
}

fn newton_converged(model: &MjModel, data: &MjData) -> bool {
    if model.opt.solver != SolverType::Newton as i32 {
        return false;
    }
    if data.nefc <= 0 {
        return true;
    }
    let tol = model.opt.tolerance;
    let n_islands = usize::try_from(data.nisland.max(1))
        .unwrap_or(1)
        .min(data.solver_niter.len());
    let stride = data.solver.len() / data.solver_niter.len().max(1);
    let max_iter = model.opt.iterations;
    (0..n_islands).all(|isl| {
        let niter = data.solver_niter[isl];
        if niter < max_iter {
            return true;
        }
        let stat_idx = isl * stride + usize::try_from((niter - 1).max(0)).unwrap_or(0);
        data.solver
            .get(stat_idx)
            .is_some_and(|s| s.improvement < tol || s.gradient < tol)
    })
}

/// Compute the CPU reference outputs for a contact conformance case via
/// `mujoco::forward`, capturing the analytic contacts for identical GPU injection.
///
/// # Panics
/// Panics if Newton fails to converge on the canonical fixture.
#[must_use]
// Test-fixture helper intentionally panics if a canonical conformance fixture fails to converge.
#[allow(clippy::panic)]
pub fn contact_constraint_oracle(case: &ContactConformanceCase) -> ConstraintOracle {
    let model = &case.model;
    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.copy_from_slice(&case.qvel);
    mujoco::forward(model, &mut data);

    assert!(
        newton_converged(model, &data),
        "contact oracle did not converge via Newton on fixture '{}'",
        case.name
    );

    let nefc = usize::try_from(data.nefc.max(0)).unwrap_or(0);
    let ncon = usize::try_from(data.ncon.max(0)).unwrap_or(0);
    let nv = dim(model.nv);

    ConstraintOracle {
        n_rows: nefc,
        efc_d: data.efc_D[..nefc].to_vec(),
        efc_aref: data.efc_aref[..nefc].to_vec(),
        qacc: data.qacc[..nv].to_vec(),
        qfrc_constraint: data.qfrc_constraint[..nv].to_vec(),
        contacts: data.contact[..ncon]
            .iter()
            .filter_map(ContactSpec::from_contact)
            .collect(),
    }
}

/// Compute the CPU reference for a multi-step frozen-contact resting rollout.
///
/// Captures the resting analytic contact set once, then re-injects that exact
/// contact set on every step between `mujoco::step1` and `mujoco::step2` so
/// collision-layer differences cannot confound solver/integrator drift checks.
///
/// # Panics
/// Panics if Newton fails to converge on any step of the canonical fixture.
#[must_use]
// Test-fixture helper intentionally panics if a canonical conformance fixture fails to converge.
#[allow(clippy::panic)]
pub fn contact_rollout_oracle(
    case: &ContactConformanceCase,
    nsteps: usize,
) -> (Vec<ContactSpec>, Vec<RolloutStep>) {
    let model = &case.model;
    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.fill(0.0);
    mujoco::forward(model, &mut data);

    let frozen_ncon = data.ncon;
    let ncon_usize = usize::try_from(frozen_ncon.max(0)).unwrap_or(0);
    let frozen_contacts: Vec<MjContact> = data.contact[..ncon_usize].to_vec();
    let specs: Vec<ContactSpec> = frozen_contacts
        .iter()
        .filter_map(ContactSpec::from_contact)
        .collect();

    let nq = dim(model.nq);
    let nv = dim(model.nv);
    let mut steps = Vec::with_capacity(nsteps);

    for _ in 0..nsteps {
        mujoco::step1(model, &mut data);
        data.contact.clear();
        data.contact.extend_from_slice(&frozen_contacts);
        data.ncon = frozen_ncon;
        mujoco::constraint::make_constraint(model, &mut data);
        mujoco::island::island(model, &mut data);
        mujoco::constraint::project_constraint(model, &mut data);
        mujoco::constraint::velocity_constraint(model, &mut data);
        mujoco::constraint::reference_constraint(model, &mut data);
        mujoco::step2(model, &mut data);

        assert!(
            newton_converged(model, &data),
            "rollout oracle did not converge via Newton on fixture '{}'",
            case.name
        );

        steps.push(RolloutStep {
            qpos: data.qpos[..nq].to_vec(),
            qvel: data.qvel[..nv].to_vec(),
            qfrc_constraint: data.qfrc_constraint[..nv].to_vec(),
        });
    }

    (specs, steps)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use crate::validation::{max_abs_or_nan, max_or_nan};
    use crate::views::{body_xipos, dense_mass_matrix, efc_jacobian_row};

    #[test]
    fn dynamics_and_damped_matrices_compile_and_forward() {
        for case in dynamics_conformance_matrix()
            .into_iter()
            .chain(damped_conformance_matrix())
        {
            assert_eq!(
                case.qpos.len(),
                dim(case.model.nq),
                "{}: qpos len",
                case.name
            );
            assert_eq!(
                case.qvel.len(),
                dim(case.model.nv),
                "{}: qvel len",
                case.name
            );
            let mut data = mujoco::make_data(&case.model);
            data.qpos.copy_from_slice(&case.qpos);
            data.qvel.copy_from_slice(&case.qvel);
            mujoco::forward(&case.model, &mut data);
            assert!(
                data.qacc.iter().all(|v| v.is_finite()),
                "{}: non-finite qacc",
                case.name
            );
        }
        for case in damped_conformance_matrix() {
            assert!(
                case.model.dof_damping.iter().any(|&d| d > 0.0),
                "{}: expected nonzero damping",
                case.name
            );
        }
    }

    #[test]
    fn contact_oracles_and_rollouts_engage_and_converge() {
        let expected = [
            ("contact_normal_only", 1_usize, 1_usize),
            ("contact_pyramidal", 1, 4),
            ("contact_pyramidal_2pt", 2, 8),
            ("contact_torsional", 1, 6),
        ];
        for case in contact_conformance_matrix() {
            let oracle = contact_constraint_oracle(&case);
            let (_, want_c, want_r) = expected
                .iter()
                .find(|(n, _, _)| *n == case.name)
                .copied()
                .expect("known case");
            assert_eq!(oracle.contacts.len(), want_c, "{}: ncon", case.name);
            assert_eq!(oracle.n_rows, want_r, "{}: nefc", case.name);
            assert!(
                oracle.qfrc_constraint[2].abs() > 1e-6,
                "{}: zero force",
                case.name
            );
            assert!(oracle.efc_d.iter().all(|&d| d > 0.0));

            let (frozen, steps) = contact_rollout_oracle(&case, 20);
            assert_eq!(frozen.len(), want_c);
            assert_eq!(steps.len(), 20);
            assert!(
                steps
                    .iter()
                    .all(|s| max_abs_or_nan(&s.qfrc_constraint) > 1e-6)
            );
        }

        let damped = contact_damped_case();
        let (_, d_steps) = contact_rollout_oracle(&damped, 200);
        let undamped = contact_fixture_custom(
            "contact_pyramidal_undamped",
            3,
            0.8,
            0.005,
            2.0,
            &[[0.0, 0.0, 0.0]],
            1.0,
            0.0,
            0.0,
        );
        let (_, u_steps) = contact_rollout_oracle(&undamped, 200);
        let max_diff = d_steps
            .iter()
            .zip(&u_steps)
            .flat_map(|(a, b)| a.qvel.iter().zip(&b.qvel).map(|(x, y)| (x - y).abs()))
            .fold(0.0_f64, max_or_nan);
        assert!(max_diff > 5e-4, "damping diff too small: {max_diff:e}");
    }

    #[test]
    fn special_rule_fixtures_satisfy_their_invariants() {
        let forward_case = |case: &ConformanceCase| {
            let mut data = mujoco::make_data(&case.model);
            data.qpos.copy_from_slice(&case.qpos);
            data.qvel.copy_from_slice(&case.qvel);
            mujoco::forward(&case.model, &mut data);
            data
        };

        let light = light_subtree_cases();
        for (idx, case) in light.iter().enumerate() {
            let data = forward_case(case);
            let com1 = Vector3::new(
                data.subtree_com[3],
                data.subtree_com[4],
                data.subtree_com[5],
            );
            let off = (com1 - body_xipos(&data, 1)).norm();
            if idx < 2 {
                assert!(off > 0.25, "{}: off={off}", case.name);
            } else {
                assert_eq!(
                    off, 0.0,
                    "{}: expected body xipos below MJ_MINVAL",
                    case.name
                );
            }
        }

        let slides = two_slides_case();
        assert!(slides.model.dof_simplenum.iter().all(|&n| n > 0));
        let data = forward_case(&slides);
        let qm = dense_mass_matrix(&slides.model, &data);
        assert_eq!((qm[(0, 1)], qm[(1, 0)]), (0.0, 0.0));

        let trees = two_trees_case();
        let data = forward_case(&trees);
        assert!(data.qfrc_bias.iter().all(|v| v.is_finite()));

        let lever = contact_lever_arm_case();
        let mut data = mujoco::make_data(&lever.model);
        data.qpos.copy_from_slice(&lever.qpos);
        data.qvel.copy_from_slice(&lever.qvel);
        mujoco::forward(&lever.model, &mut data);
        assert_eq!(data.nefc, 1);
        let j0 = efc_jacobian_row(&lever.model, &data, 0);
        assert!(j0[4].abs() > 1e-6, "expected off-normal lever arm: {j0:?}");

        let tiny = contact_tiny_facet_case();
        let mut data = mujoco::make_data(&tiny.model);
        data.qpos.copy_from_slice(&tiny.qpos);
        data.qvel.copy_from_slice(&tiny.qvel);
        mujoco::forward(&tiny.model, &mut data);
        assert_eq!(data.nefc, 4);
        assert!(
            data.efc_R[..4].iter().all(|&r| r > 1e-17 && r < 1e-16),
            "expected facet R in (1e-17, 1e-16), got {:?}",
            &data.efc_R[..4]
        );
    }
}
