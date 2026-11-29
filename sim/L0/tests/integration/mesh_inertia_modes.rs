//! Acceptance tests for §43 Mesh Inertia Modes (Spec B).
//!
//! Tests T1–T19 from the spec, covering:
//! - Default mode is legacy, MuJoCo 3.5.0's (T1)
//! - Shell mesh inertia: unit cube (T2), explicit mass override (T3)
//! - Primitive shell formulas: sphere (T4), box (T5), cylinder (T6),
//!   capsule (T7), ellipsoid (T8)
//! - Convex mode on non-convex mesh (T9)
//! - Legacy mode (T10)
//! - shellinertia rejected on mesh geom (T11)
//! - Default class inheritance for mesh inertia (T12)
//! - Ellipsoid solid volume fix (T13)
//! - exactmeshinertia deprecation (T14)
//! - Existing exact tests regression (T15 — covered by exactmeshinertia.rs)
//! - Degenerate mesh + shell mode (T16)
//! - Mixed shell/solid body (T17)
//! - Exact mode rejects misoriented mesh (T18)
//! - Default class inheritance for shellinertia (T19)

use approx::assert_relative_eq;
use sim_mjcf::load_model;

/// Unit cube mesh vertices and faces for reuse across tests.
/// Cube centered at origin, edge length 1.0 (vertices at ±0.5).
const CUBE_VERTICES: &str = "-0.5 -0.5 -0.5  0.5 -0.5 -0.5  0.5 0.5 -0.5  -0.5 0.5 -0.5  \
     -0.5 -0.5  0.5  0.5 -0.5  0.5  0.5 0.5  0.5  -0.5 0.5  0.5";
const CUBE_FACES: &str =
    "0 2 1  0 3 2  4 5 6  4 6 7  0 1 5  0 5 4  2 3 7  2 7 6  0 4 7  0 7 3  1 2 6  1 6 5";

/// L-shape mesh for non-convex inertia tests.
/// An actual L-shape: bottom bar (0,0,0)→(3,1,1) + left column (0,1,0)→(1,3,1).
/// Exact volume = 3 + 2 = 5. Convex hull = bounding box (0,0,0)→(3,3,1), volume 9.
const L_SHAPE_VERTICES: &str = "\
    0 0 0  3 0 0  3 1 0  1 1 0  1 3 0  0 3 0  \
    0 0 1  3 0 1  3 1 1  1 1 1  1 3 1  0 3 1";
const L_SHAPE_FACES: &str = "\
    0 2 1  0 3 2  0 4 3  0 5 4  \
    6 7 8  6 8 9  6 9 10  6 10 11  \
    0 1 7  0 7 6  1 2 8  1 8 7  \
    2 3 9  2 9 8  3 4 10  3 10 9  \
    4 5 11  4 11 10  5 0 6  5 6 11";

/// Reversed winding cube for misorientation tests.
const REVERSED_CUBE_FACES: &str =
    "0 1 2  0 2 3  4 6 5  4 7 6  0 5 1  0 4 5  2 7 3  2 6 7  0 7 4  0 3 7  1 6 2  1 5 6";

// ============================================================================
// T1: Default mode is legacy, MuJoCo 3.5.0's → AC1
// ============================================================================

#[test]
fn t1_default_mode_is_legacy() {
    // The L-shape with no `inertia` attribute: a cube cannot tell the modes
    // apart (every one but shell gives it 1000), the L-shape can (convex
    // 7000, exact 5000, legacy 5322.547508988188).
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="lshape" vertex="{L_SHAPE_VERTICES}" face="{L_SHAPE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="lshape" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    // MuJoCo 3.5.0's, printed by the census's unfused oracle: t10's.
    assert_eq!(model.body_mass[1], 5322.547508988188);
    assert_eq!(
        <[f64; 3]>::from(model.body_inertia[1]),
        [7454.608707160513, 5978.479712378018, 2341.7170790146465]
    );
}

// ============================================================================
// T2: Shell mesh inertia — unit cube → AC2, AC16
// ============================================================================

#[test]
fn t2_shell_mesh_inertia_unit_cube() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="cube" inertia="shell" vertex="{CUBE_VERTICES}" face="{CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="cube" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    // Shell: mass = density × surface_area = 1000 × 6.0 = 6000
    assert_relative_eq!(model.body_mass[1], 6000.0, epsilon = 1e-6);
    assert_relative_eq!(model.body_inertia[1].x, 1666.667, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].y, 1666.667, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].z, 1666.667, epsilon = 1.0);
}

// ============================================================================
// T3: Shell mesh inertia — explicit mass override → AC3
// ============================================================================

#[test]
fn t3_shell_mesh_explicit_mass_override() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="cube" inertia="shell" vertex="{CUBE_VERTICES}" face="{CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="cube" mass="5.0"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    assert_relative_eq!(model.body_mass[1], 5.0, epsilon = 1e-6);
    // Shell inertia scaled by mass/area = 5.0/6.0
    assert_relative_eq!(model.body_inertia[1].x, 1.389, epsilon = 0.01);
    assert_relative_eq!(model.body_inertia[1].y, 1.389, epsilon = 0.01);
    assert_relative_eq!(model.body_inertia[1].z, 1.389, epsilon = 0.01);
}

// ============================================================================
// T4: Sphere shell → AC4
// ============================================================================

#[test]
fn t4_sphere_shell_inertia() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="sphere" size="1" density="1000" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // SA = 4πr² = 12566.37, mass = 1000 × 4π = 12566.37
    // I = 2/3 × m × r² = 8377.58
    assert_relative_eq!(model.body_mass[1], 12566.37, epsilon = 0.1);
    assert_relative_eq!(model.body_inertia[1].x, 8377.58, epsilon = 0.1);
    assert_relative_eq!(model.body_inertia[1].y, 8377.58, epsilon = 0.1);
    assert_relative_eq!(model.body_inertia[1].z, 8377.58, epsilon = 0.1);
}

// ============================================================================
// T5: Box shell → AC5
// ============================================================================

#[test]
fn t5_box_shell_inertia() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="box" size="1 2 3" density="1000" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // SA = 8(ab + ac + bc) = 8(2+3+6) = 88, mass = 88000
    assert_relative_eq!(model.body_mass[1], 88000.0, epsilon = 1e-6);
    assert_relative_eq!(model.body_inertia[1].x, 541333.33, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].y, 421333.33, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].z, 242666.67, epsilon = 1.0);
}

// ============================================================================
// T6: Cylinder shell → AC6
// ============================================================================

#[test]
fn t6_cylinder_shell_inertia() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="cylinder" size="1 2" density="1000" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // SA = 2πrh + 2πr² = 2π(4) + 2π(1) = 10π ≈ 31415.93
    assert_relative_eq!(model.body_mass[1], 31415.93, epsilon = 0.1);
    assert_relative_eq!(model.body_inertia[1].x, 72780.23, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].y, 72780.23, epsilon = 1.0);
    assert_relative_eq!(model.body_inertia[1].z, 28274.33, epsilon = 1.0);
}

// ============================================================================
// T7: Capsule shell → AC7
// ============================================================================

#[test]
fn t7_capsule_shell_inertia() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="capsule" size="1 2" density="1000" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // SA = 2πrh + 4πr² = 2π(4) + 4π = 12π ≈ 37699.11
    assert_relative_eq!(model.body_mass[1], 37699.11, epsilon = 0.1);
    assert_relative_eq!(model.body_inertia[1].x, 129852.50, epsilon = 2.0);
    assert_relative_eq!(model.body_inertia[1].y, 129852.50, epsilon = 2.0);
    assert_relative_eq!(model.body_inertia[1].z, 33510.32, epsilon = 1.0);
}

// ============================================================================
// T8: Ellipsoid shell → AC8
// ============================================================================

#[test]
fn t8_ellipsoid_shell_inertia() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="ellipsoid" size="1 2 3" density="1000" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // MuJoCo 3.5.0's, on the census's unfused oracle (2026-11-23; book
    // Rigid-loading L40): bit for bit on macOS arm64, within 1e-9 relative
    // elsewhere, the mass coming from `pow`.
    let mujoco: [f64; 4] = [
        48971.9333337173,
        180751.03343200684,
        140683.07421875,
        81026.34167098999,
    ];
    let inertia = model.body_inertia[1];
    for (ours, theirs) in [model.body_mass[1], inertia.x, inertia.y, inertia.z]
        .into_iter()
        .zip(mujoco)
    {
        if cfg!(all(target_os = "macos", target_arch = "aarch64")) {
            assert_eq!(
                ours.to_bits(),
                theirs.to_bits(),
                "{ours} vs MuJoCo's {theirs}"
            );
        } else {
            assert_relative_eq!(ours, theirs, max_relative = 1e-9);
        }
    }
}

// ============================================================================
// T9: Convex mode on non-convex mesh → AC9
// ============================================================================

#[test]
fn t9_convex_mode_non_convex_mesh() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="lshape" inertia="convex" vertex="{L_SHAPE_VERTICES}" face="{L_SHAPE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="lshape" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    // MuJoCo 3.5.0's mass (density × the hull's volume, a pentagonal prism
    // of 7.0) and its principal moments, in its order (`eig3`, decreasing),
    // printed by the census's unfused oracle on macOS arm64: this crate's to
    // the bit there, over qhull's hull as MuJoCo makes it, and within 1e-12
    // of their size elsewhere.
    let bitwise = cfg!(all(target_os = "macos", target_arch = "aarch64"));
    let same = |ours: f64, mujoco: f64| {
        if bitwise {
            !ours.is_nan() && ours.to_bits() == mujoco.to_bits()
        } else {
            (ours - mujoco).abs() <= 1e-12 * mujoco.abs()
        }
    };
    assert!(
        same(model.body_mass[1], 7000.0),
        "mass {}",
        model.body_mass[1]
    );
    let mujoco: [f64; 3] = [9039.682539682539, 6666.666666666664, 3539.6825396825384];
    for (ours, mujoco) in model.body_inertia[1].iter().zip(mujoco) {
        assert!(same(*ours, mujoco), "{ours} / {mujoco}");
    }
}

// ============================================================================
// T10: Legacy mode → AC10
// ============================================================================

#[test]
fn t10_legacy_mode() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="lshape" inertia="legacy" vertex="{L_SHAPE_VERTICES}" face="{L_SHAPE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="lshape" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    // MuJoCo 3.5.0's, printed by the census's unfused oracle. Its mass is the
    // density times the volume of pyramids apexed at the L-shape's centre of
    // mass, (1.121, 1.121, 0.5): four of the twenty have a negative volume,
    // which legacy counts positive, so the mass exceeds 5000.
    assert_eq!(model.body_mass[1], 5322.547508988188);
    // The principal moments in MuJoCo's order (`eig3`, decreasing).
    assert_eq!(
        <[f64; 3]>::from(model.body_inertia[1]),
        [7454.608707160513, 5978.479712378018, 2341.7170790146465]
    );
}

// ============================================================================
// T11: shellinertia rejected on mesh geom → AC11
// ============================================================================

#[test]
fn t11_shellinertia_rejected_on_mesh_geom() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="cube" vertex="{CUBE_VERTICES}" face="{CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="cube" shellinertia="true"/>
  </body></worldbody>
</mujoco>"#
    );
    let result = load_model(&mjcf);
    assert!(result.is_err());
    assert!(result.unwrap_err().to_string().contains("for mesh geoms"));
}

// ============================================================================
// T12: Default class inheritance → AC12
// ============================================================================

#[test]
fn t12_default_class_inheritance_mesh_inertia() {
    let mjcf = format!(
        r#"<mujoco>
  <default><mesh inertia="shell"/></default>
  <asset><mesh name="cube" vertex="{CUBE_VERTICES}" face="{CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="cube" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let model = load_model(&mjcf).unwrap();
    // Shell inherited: mass = density × SA = 1000 × 6.0 = 6000
    assert_relative_eq!(model.body_mass[1], 6000.0, epsilon = 1e-6);
}

// ============================================================================
// T13: Ellipsoid solid volume fix → AC13
// ============================================================================

#[test]
fn t13_ellipsoid_solid_volume_fix() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="ellipsoid" size="1 2 3" density="1000"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // V = 4/3 × π × 1 × 2 × 3 = 8π ≈ 25132.74
    let expected = 1000.0 * (4.0 / 3.0) * std::f64::consts::PI * 1.0 * 2.0 * 3.0;
    assert_relative_eq!(model.body_mass[1], expected, epsilon = 0.1);
}

// ============================================================================
// T14: exactmeshinertia refused → AC14
// ============================================================================

/// `exactmeshinertia`, which MuJoCo 3.5.0's schema refuses, is refused.
#[test]
fn t14_exactmeshinertia_is_refused() {
    let mjcf = format!(
        r#"<mujoco>
  <compiler exactmeshinertia="true"/>
  <asset><mesh name="cube" vertex="{CUBE_VERTICES}" face="{CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="cube" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let err = load_model(&mjcf).expect_err("refused").to_string();
    assert!(
        err.starts_with("unrecognized attribute 'exactmeshinertia' on <compiler>"),
        "{err}"
    );
}

// ============================================================================
// T16: Degenerate mesh shell mode (edge case)
// ============================================================================

/// A flat (zero-volume) mesh under `shell`, its vertices in the z = 0 plane.
/// Where its geom collides MuJoCo 3.5.0 makes its convex hull, which qhull
/// refuses ("qhull error"); where it does not, no hull is made and it loads,
/// its mass its area's: MuJoCo's 1000.
#[test]
fn t16_degenerate_mesh_shell() {
    let mjcf = r#"<mujoco>
  <asset><mesh name="flat" inertia="shell"
    vertex="0 0 0  1 0 0  1 1 0  0 1 0"
    face="0 1 2  0 2 3"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="flat" density="1000"/>
  </body></worldbody>
</mujoco>"#;
    let err = load_model(mjcf).unwrap_err().to_string();
    assert!(err.contains("mesh 'flat': qhull error"), "{err}");

    let no_collision = r#"<mujoco>
  <asset><mesh name="flat" inertia="shell"
    vertex="0 0 0  1 0 0  1 1 0  0 1 0"
    face="0 1 2  0 2 3"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="flat" density="1000" contype="0" conaffinity="0"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(no_collision).unwrap();
    assert_eq!(model.body_mass[1], 1000.0);
}

// ============================================================================
// T17: Mixed shell/solid body (edge case)
// ============================================================================

#[test]
fn t17_mixed_shell_solid_body() {
    let mjcf = r#"<mujoco>
  <worldbody><body>
    <geom type="sphere" size="1" density="1000"/>
    <geom type="sphere" size="1" density="1000" shellinertia="true" pos="3 0 0"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // Solid sphere mass = 4/3 π r³ × 1000 ≈ 4188.79
    // Shell sphere mass = 4π r² × 1000 ≈ 12566.37
    let solid_mass = (4.0 / 3.0) * std::f64::consts::PI * 1000.0;
    let shell_mass = 4.0 * std::f64::consts::PI * 1000.0;
    assert_relative_eq!(model.body_mass[1], solid_mass + shell_mass, epsilon = 0.1);
}

// ============================================================================
// T18: Exact mode rejects misoriented mesh → AC17
// ============================================================================

#[test]
fn t18_exact_mode_rejects_misoriented_mesh() {
    let mjcf = format!(
        r#"<mujoco>
  <asset><mesh name="rev" inertia="exact" vertex="{CUBE_VERTICES}" face="{REVERSED_CUBE_FACES}"/></asset>
  <worldbody><body>
    <geom type="mesh" mesh="rev" density="1000"/>
  </body></worldbody>
</mujoco>"#
    );
    let result = load_model(&mjcf);
    // Reversed winding produces negative volume. Exact mode must reject.
    // MuJoCo ref: "mesh volume is negative (misoriented triangles)"
    assert!(result.is_err(), "exact mode must reject misoriented mesh");
    assert!(
        result
            .unwrap_err()
            .to_string()
            .contains("mesh volume is negative"),
        "error must mention 'mesh volume is negative'"
    );
}

// ============================================================================
// T19: Default class inheritance for shellinertia → AC18
// ============================================================================

#[test]
fn t19_default_class_inheritance_shellinertia() {
    let mjcf = r#"<mujoco>
  <default><geom shellinertia="true"/></default>
  <worldbody><body>
    <geom type="sphere" size="1" density="1000"/>
  </body></worldbody>
</mujoco>"#;
    let model = load_model(mjcf).unwrap();
    // Shell mass = ρ × 4πr² = 12566.37 (not solid 4188.79)
    assert_relative_eq!(model.body_mass[1], 12566.37, epsilon = 0.1);
}
