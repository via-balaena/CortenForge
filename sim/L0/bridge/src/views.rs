//! Ergonomic `nalgebra` and [`sim_types::Pose`] views over flat `SoA`
//! [`mujoco::MjModel`] and [`mujoco::MjData`] arrays.

use mujoco::{MjData, MjModel, MjSize, ObjType};
use nalgebra::{
    DMatrix, DVectorView, DVectorViewMut, Matrix3, Point3, Quaternion, Rotation3, UnitQuaternion,
    Vector3,
};
use sim_types::Pose;

/// Convert a non-negative [`MjSize`] (`i64`) dimension to `usize`, saturating
/// negative values to `0`.
#[inline]
#[must_use]
pub fn dim(n: MjSize) -> usize {
    usize::try_from(n.max(0)).unwrap_or(0)
}

/// Convert a MuJoCo quaternion `[w, x, y, z]` to a [`UnitQuaternion<f64>`].
///
/// Falls back to [`UnitQuaternion::identity()`] if the input has near-zero norm.
#[inline]
#[must_use]
pub fn quat_from_mj(q: [f64; 4]) -> UnitQuaternion<f64> {
    let raw = Quaternion::new(q[0], q[1], q[2], q[3]);
    if raw.norm_squared() > 1e-30 {
        UnitQuaternion::new_normalize(raw)
    } else {
        UnitQuaternion::identity()
    }
}

/// Convert a [`UnitQuaternion<f64>`] to a MuJoCo quaternion `[w, x, y, z]`.
#[inline]
#[must_use]
pub fn quat_to_mj(q: &UnitQuaternion<f64>) -> [f64; 4] {
    let inner = q.quaternion();
    [inner.w, inner.i, inner.j, inner.k]
}

/// Convert a MuJoCo row-major 3×3 rotation matrix `[m00, m01, ..., m22]` into a
/// `nalgebra::Matrix3<f64>`.
#[inline]
#[must_use]
pub fn mat3_from_mj(m: [f64; 9]) -> Matrix3<f64> {
    Matrix3::from_row_slice(&m)
}

/// Convert a MuJoCo row-major 3×3 rotation matrix into a [`UnitQuaternion<f64>`].
#[inline]
#[must_use]
pub fn quat_from_mat3(m: [f64; 9]) -> UnitQuaternion<f64> {
    let rot = Rotation3::from_matrix_unchecked(mat3_from_mj(m));
    UnitQuaternion::from_rotation_matrix(&rot)
}

#[inline]
fn vec3_from_flat(slice: &[f64], index: usize) -> Vector3<f64> {
    let base = 3 * index;
    Vector3::new(slice[base], slice[base + 1], slice[base + 2])
}

#[inline]
fn quat_from_flat(slice: &[f64], index: usize) -> UnitQuaternion<f64> {
    let base = 4 * index;
    quat_from_mj([
        slice[base],
        slice[base + 1],
        slice[base + 2],
        slice[base + 3],
    ])
}

#[inline]
fn mat3_from_flat(slice: &[f64], index: usize) -> Matrix3<f64> {
    let base = 9 * index;
    mat3_from_mj([
        slice[base],
        slice[base + 1],
        slice[base + 2],
        slice[base + 3],
        slice[base + 4],
        slice[base + 5],
        slice[base + 6],
        slice[base + 7],
        slice[base + 8],
    ])
}

// ── Body / Geom / Site / Mocap Views ────────────────────────────────────────

/// World position of `body` (`data.xpos[3*body..3*body+3]`).
///
/// # Panics
/// Panics if `3 * body + 2 >= data.xpos.len()`.
#[inline]
#[must_use]
pub fn body_xpos(data: &MjData, body: usize) -> Vector3<f64> {
    vec3_from_flat(&data.xpos, body)
}

/// World inertial `CoM` position of `body` (`data.xipos[3*body..3*body+3]`).
///
/// # Panics
/// Panics if `3 * body + 2 >= data.xipos.len()`.
#[inline]
#[must_use]
pub fn body_xipos(data: &MjData, body: usize) -> Vector3<f64> {
    vec3_from_flat(&data.xipos, body)
}

/// World orientation of `body` (`data.xquat[4*body..4*body+4]`).
///
/// # Panics
/// Panics if `4 * body + 3 >= data.xquat.len()`.
#[inline]
#[must_use]
pub fn body_xquat(data: &MjData, body: usize) -> UnitQuaternion<f64> {
    quat_from_flat(&data.xquat, body)
}

/// World 3×3 rotation matrix of `body` (`data.xmat[9*body..9*body+9]`).
///
/// # Panics
/// Panics if `9 * body + 8 >= data.xmat.len()`.
#[inline]
#[must_use]
pub fn xmat_mat3(data: &MjData, body: usize) -> Matrix3<f64> {
    mat3_from_flat(&data.xmat, body)
}

/// World [`Pose`] of `body` (`xpos` + `xquat`).
///
/// # Panics
/// Panics if `body` is out of bounds for `data.xpos` or `data.xquat`.
#[inline]
#[must_use]
pub fn body_pose(data: &MjData, body: usize) -> Pose {
    Pose::from_position_rotation(Point3::from(body_xpos(data, body)), body_xquat(data, body))
}

/// World position of `geom` (`data.geom_xpos[3*geom..3*geom+3]`).
///
/// # Panics
/// Panics if `3 * geom + 2 >= data.geom_xpos.len()`.
#[inline]
#[must_use]
pub fn geom_xpos(data: &MjData, geom: usize) -> Vector3<f64> {
    vec3_from_flat(&data.geom_xpos, geom)
}

/// World 3×3 rotation matrix of `geom` (`data.geom_xmat[9*geom..9*geom+9]`).
///
/// # Panics
/// Panics if `9 * geom + 8 >= data.geom_xmat.len()`.
#[inline]
#[must_use]
pub fn geom_xmat(data: &MjData, geom: usize) -> Matrix3<f64> {
    mat3_from_flat(&data.geom_xmat, geom)
}

/// World orientation of `geom` derived from `data.geom_xmat`.
///
/// # Panics
/// Panics if `9 * geom + 8 >= data.geom_xmat.len()`.
#[inline]
#[must_use]
pub fn geom_xquat(data: &MjData, geom: usize) -> UnitQuaternion<f64> {
    let base = 9 * geom;
    quat_from_mat3([
        data.geom_xmat[base],
        data.geom_xmat[base + 1],
        data.geom_xmat[base + 2],
        data.geom_xmat[base + 3],
        data.geom_xmat[base + 4],
        data.geom_xmat[base + 5],
        data.geom_xmat[base + 6],
        data.geom_xmat[base + 7],
        data.geom_xmat[base + 8],
    ])
}

/// World [`Pose`] of `geom` (`geom_xpos` + `geom_xmat`).
///
/// # Panics
/// Panics if `geom` is out of bounds for `data.geom_xpos` or `data.geom_xmat`.
#[inline]
#[must_use]
pub fn geom_pose(data: &MjData, geom: usize) -> Pose {
    Pose::from_position_rotation(Point3::from(geom_xpos(data, geom)), geom_xquat(data, geom))
}

/// World position of `site` (`data.site_xpos[3*site..3*site+3]`).
///
/// # Panics
/// Panics if `3 * site + 2 >= data.site_xpos.len()`.
#[inline]
#[must_use]
pub fn site_xpos(data: &MjData, site: usize) -> Vector3<f64> {
    vec3_from_flat(&data.site_xpos, site)
}

/// World 3×3 rotation matrix of `site` (`data.site_xmat[9*site..9*site+9]`).
///
/// # Panics
/// Panics if `9 * site + 8 >= data.site_xmat.len()`.
#[inline]
#[must_use]
pub fn site_xmat(data: &MjData, site: usize) -> Matrix3<f64> {
    mat3_from_flat(&data.site_xmat, site)
}

/// World [`Pose`] of `site` (`site_xpos` + `site_xmat`).
///
/// # Panics
/// Panics if `site` is out of bounds for `data.site_xpos` or `data.site_xmat`.
#[inline]
#[must_use]
pub fn site_pose(data: &MjData, site: usize) -> Pose {
    let base = 9 * site;
    let rot = quat_from_mat3([
        data.site_xmat[base],
        data.site_xmat[base + 1],
        data.site_xmat[base + 2],
        data.site_xmat[base + 3],
        data.site_xmat[base + 4],
        data.site_xmat[base + 5],
        data.site_xmat[base + 6],
        data.site_xmat[base + 7],
        data.site_xmat[base + 8],
    ]);
    Pose::from_position_rotation(Point3::from(site_xpos(data, site)), rot)
}

/// World position of mocap body `mocap_id`.
///
/// # Panics
/// Panics if `3 * mocap_id + 2 >= data.mocap_pos.len()`.
#[inline]
#[must_use]
pub fn mocap_pos(data: &MjData, mocap_id: usize) -> Vector3<f64> {
    vec3_from_flat(&data.mocap_pos, mocap_id)
}

/// World orientation of mocap body `mocap_id`.
///
/// # Panics
/// Panics if `4 * mocap_id + 3 >= data.mocap_quat.len()`.
#[inline]
#[must_use]
pub fn mocap_quat(data: &MjData, mocap_id: usize) -> UnitQuaternion<f64> {
    quat_from_flat(&data.mocap_quat, mocap_id)
}

/// Write a [`Pose`] into mocap body `mocap_id` (`mocap_pos` and `mocap_quat`).
///
/// # Panics
/// Panics if `mocap_id` is out of bounds for `data.mocap_pos` or `data.mocap_quat`.
#[inline]
pub fn set_mocap_pose(data: &mut MjData, mocap_id: usize, pose: &Pose) {
    let p_base = 3 * mocap_id;
    data.mocap_pos[p_base] = pose.position.x;
    data.mocap_pos[p_base + 1] = pose.position.y;
    data.mocap_pos[p_base + 2] = pose.position.z;
    let q = quat_to_mj(&pose.rotation);
    let q_base = 4 * mocap_id;
    data.mocap_quat[q_base..q_base + 4].copy_from_slice(&q);
}

// ── State Vector & Mass Matrix Views ────────────────────────────────────────

/// Zero-copy `nalgebra` view over `data.qpos`.
#[inline]
#[must_use]
pub fn qpos_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.qpos, data.qpos.len())
}

/// Zero-copy mutable `nalgebra` view over `data.qpos`.
#[inline]
#[must_use]
pub fn qpos_vec_mut(data: &mut MjData) -> DVectorViewMut<'_, f64> {
    let len = data.qpos.len();
    DVectorViewMut::from_slice(&mut data.qpos, len)
}

/// Zero-copy `nalgebra` view over `data.qvel`.
#[inline]
#[must_use]
pub fn qvel_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.qvel, data.qvel.len())
}

/// Zero-copy mutable `nalgebra` view over `data.qvel`.
#[inline]
#[must_use]
pub fn qvel_vec_mut(data: &mut MjData) -> DVectorViewMut<'_, f64> {
    let len = data.qvel.len();
    DVectorViewMut::from_slice(&mut data.qvel, len)
}

/// Zero-copy `nalgebra` view over `data.qacc`.
#[inline]
#[must_use]
pub fn qacc_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.qacc, data.qacc.len())
}

/// Zero-copy `nalgebra` view over `data.ctrl`.
#[inline]
#[must_use]
pub fn ctrl_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.ctrl, data.ctrl.len())
}

/// Zero-copy `nalgebra` view over `data.qfrc_passive`.
#[inline]
#[must_use]
pub fn qfrc_passive_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.qfrc_passive, data.qfrc_passive.len())
}

/// Zero-copy `nalgebra` view over `data.qfrc_applied`.
#[inline]
#[must_use]
pub fn qfrc_applied_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.qfrc_applied, data.qfrc_applied.len())
}

/// Zero-copy `nalgebra` view over `data.sensordata`.
#[inline]
#[must_use]
pub fn sensordata_vec(data: &MjData) -> DVectorView<'_, f64> {
    DVectorView::from_slice(&data.sensordata, data.sensordata.len())
}

/// Slice of `data.sensordata` belonging to `sensor_id`, or `None` if out of bounds.
#[inline]
#[must_use]
pub fn sensor_slice<'a>(model: &MjModel, data: &'a MjData, sensor_id: usize) -> Option<&'a [f64]> {
    let adr = usize::try_from(*model.sensor_adr.get(sensor_id)?).ok()?;
    let n = usize::try_from(*model.sensor_dim.get(sensor_id)?).ok()?;
    data.sensordata.get(adr..adr + n)
}

/// Expand the sparse mass matrix `data.M` into a dense symmetric `nv × nv`
/// `nalgebra::DMatrix<f64>` via `mujoco::support::full_m`.
#[must_use]
pub fn dense_mass_matrix(model: &MjModel, data: &MjData) -> DMatrix<f64> {
    let nv = dim(model.nv);
    let mut flat = vec![0.0; nv * nv];
    if nv > 0 {
        mujoco::support::full_m(model, data, &mut flat);
    }
    DMatrix::from_row_slice(nv, nv, &flat)
}

/// Total mechanical energy (`potential + kinetic`, `data.energy[0] + data.energy[1]`).
#[inline]
#[must_use]
pub fn total_energy(data: &MjData) -> f64 {
    data.energy[0] + data.energy[1]
}

/// Sum of all body masses in `model` (excluding the world body at index 0).
#[must_use]
pub fn total_mass(model: &MjModel) -> f64 {
    model.body_mass.iter().skip(1).sum()
}

// ── Name Lookup Helpers ─────────────────────────────────────────────────────

/// Look up an object ID by `(obj_type, name)`.
#[inline]
#[must_use]
pub fn name2id(model: &MjModel, obj_type: ObjType, name: &str) -> Option<usize> {
    model.name2id(obj_type, name)
}

/// Look up an object name by `(obj_type, id)`.
#[inline]
#[must_use]
pub fn id2name(model: &MjModel, obj_type: ObjType, id: usize) -> Option<&str> {
    model.id2name(obj_type, id)
}

/// Look up a body index by name.
#[inline]
#[must_use]
pub fn body_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Body, name)
}

/// Look up a joint index by name.
#[inline]
#[must_use]
pub fn joint_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Joint, name)
}

/// Look up a geom index by name.
#[inline]
#[must_use]
pub fn geom_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Geom, name)
}

/// Look up a site index by name.
#[inline]
#[must_use]
pub fn site_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Site, name)
}

/// Look up a tendon index by name.
#[inline]
#[must_use]
pub fn tendon_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Tendon, name)
}

/// Look up an actuator index by name.
#[inline]
#[must_use]
pub fn actuator_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Actuator, name)
}

/// Look up a sensor index by name.
#[inline]
#[must_use]
pub fn sensor_id(model: &MjModel, name: &str) -> Option<usize> {
    model.name2id(ObjType::Sensor, name)
}

/// Look up a body's name by index.
#[inline]
#[must_use]
pub fn body_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Body, id)
}

/// Look up a joint's name by index.
#[inline]
#[must_use]
pub fn joint_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Joint, id)
}

/// Look up a geom's name by index.
#[inline]
#[must_use]
pub fn geom_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Geom, id)
}

/// Look up a site's name by index.
#[inline]
#[must_use]
pub fn site_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Site, id)
}

/// Look up an actuator's name by index.
#[inline]
#[must_use]
pub fn actuator_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Actuator, id)
}

/// Look up a sensor's name by index.
#[inline]
#[must_use]
pub fn sensor_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Sensor, id)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    const SAMPLE_XML: &str = r#"
<mujoco model="views_test">
  <option timestep="0.01" gravity="0 0 -9.81">
    <flag energy="enable"/>
  </option>
  <worldbody>
    <body name="target" mocap="true" pos="0.5 0.25 0.75">
      <geom name="target_geom" type="sphere" size="0.05" mass="0" contype="0" conaffinity="0"/>
    </body>
    <body name="link" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <inertial pos="0 0 -0.25" mass="2.0" diaginertia="0.05 0.05 0.01"/>
      <geom name="rod" type="capsule" fromto="0 0 0 0 0 -0.5" size="0.04"/>
      <site name="tip" pos="0 0 -0.5" size="0.01"/>
    </body>
  </worldbody>
  <tendon>
    <fixed name="t0">
      <joint joint="hinge" coef="1"/>
    </fixed>
  </tendon>
  <actuator>
    <motor name="m0" joint="hinge" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="s_pos" joint="hinge"/>
  </sensor>
</mujoco>
"#;

    #[test]
    fn quat_and_mat3_roundtrip() {
        let q = UnitQuaternion::from_euler_angles(0.2, -0.4, 0.7);
        let mj = quat_to_mj(&q);
        let back = quat_from_mj(mj);
        assert_relative_eq!(q.angle_to(&back), 0.0, epsilon = 1e-12);

        // Zero quaternion falls back to identity.
        assert_eq!(quat_from_mj([0.0; 4]), UnitQuaternion::identity());

        let m = q.to_rotation_matrix();
        let flat = [
            m[(0, 0)],
            m[(0, 1)],
            m[(0, 2)],
            m[(1, 0)],
            m[(1, 1)],
            m[(1, 2)],
            m[(2, 0)],
            m[(2, 1)],
            m[(2, 2)],
        ];
        assert_relative_eq!(mat3_from_mj(flat), *m.matrix(), epsilon = 1e-12);
        let from_m = quat_from_mat3(flat);
        assert_relative_eq!(q.angle_to(&from_m), 0.0, epsilon = 1e-12);
    }

    #[test]
    fn views_and_lookups_on_compiled_model() {
        let model = mujoco::load_model_xml_str(SAMPLE_XML, None).expect("compile sample xml");
        let mut data = mujoco::make_data(&model);

        let b_link = body_id(&model, "link").expect("link body");
        let j_hinge = joint_id(&model, "hinge").expect("hinge joint");
        let g_rod = geom_id(&model, "rod").expect("rod geom");
        let s_tip = site_id(&model, "tip").expect("tip site");
        let t_0 = tendon_id(&model, "t0").expect("t0 tendon");
        let a_0 = actuator_id(&model, "m0").expect("m0 actuator");
        let sens_0 = sensor_id(&model, "s_pos").expect("s_pos sensor");

        assert_eq!(body_name(&model, b_link), Some("link"));
        assert_eq!(joint_name(&model, j_hinge), Some("hinge"));
        assert_eq!(geom_name(&model, g_rod), Some("rod"));
        assert_eq!(site_name(&model, s_tip), Some("tip"));
        assert_eq!(id2name(&model, ObjType::Tendon, t_0), Some("t0"));
        assert_eq!(name2id(&model, ObjType::Actuator, "m0"), Some(a_0));
        assert_eq!(actuator_name(&model, a_0), Some("m0"));
        assert_eq!(sensor_name(&model, sens_0), Some("s_pos"));

        qpos_vec_mut(&mut data)[0] = 0.3;
        qvel_vec_mut(&mut data)[0] = -0.2;
        data.ctrl[0] = 0.5;
        mujoco::forward(&model, &mut data);

        assert_relative_eq!(qpos_vec(&data)[0], 0.3, epsilon = 1e-12);
        assert_relative_eq!(qvel_vec(&data)[0], -0.2, epsilon = 1e-12);
        assert_relative_eq!(ctrl_vec(&data)[0], 0.5, epsilon = 1e-12);
        assert_eq!(qacc_vec(&data).len(), 1);
        assert_eq!(qfrc_passive_vec(&data).len(), 1);
        assert_eq!(qfrc_applied_vec(&data).len(), 1);
        assert_eq!(sensordata_vec(&data).len(), 1);
        assert_relative_eq!(
            sensor_slice(&model, &data, sens_0).expect("sensor slice")[0],
            0.3,
            epsilon = 1e-12
        );
        assert!(sensor_slice(&model, &data, 99).is_none());

        assert_relative_eq!(body_xpos(&data, b_link), Vector3::new(0.0, 0.0, 1.0));
        assert!(body_xipos(&data, b_link).z < 1.0);
        let bp = body_pose(&data, b_link);
        assert_relative_eq!(bp.position.coords, Vector3::new(0.0, 0.0, 1.0));
        assert_relative_eq!(xmat_mat3(&data, b_link).determinant(), 1.0, epsilon = 1e-12);
        let gp = geom_pose(&data, g_rod);
        assert!(gp.position.z < 1.0);
        assert_relative_eq!(geom_xmat(&data, g_rod).determinant(), 1.0, epsilon = 1e-12);
        let sp = site_pose(&data, s_tip);
        assert!(sp.position.z < 1.0);
        assert_relative_eq!(site_xmat(&data, s_tip).determinant(), 1.0, epsilon = 1e-12);

        // Mocap read/write
        let new_pose = Pose::from_position_rotation(
            Point3::new(1.0, 2.0, 3.0),
            UnitQuaternion::from_euler_angles(0.0, 0.0, 0.5),
        );
        set_mocap_pose(&mut data, 0, &new_pose);
        assert_relative_eq!(mocap_pos(&data, 0), Vector3::new(1.0, 2.0, 3.0));
        assert_relative_eq!(
            mocap_quat(&data, 0).angle_to(&new_pose.rotation),
            0.0,
            epsilon = 1e-12
        );

        // Dense mass matrix & energy/mass helpers
        let m_dense = dense_mass_matrix(&model, &data);
        assert_eq!(m_dense.nrows(), 1);
        assert_eq!(m_dense.ncols(), 1);
        // Parallel axis theorem: I_yy + m * d^2 = 0.05 + 2.0 * 0.25^2 = 0.175
        assert_relative_eq!(m_dense[(0, 0)], 0.175, epsilon = 1e-12);
        assert!(total_energy(&data).is_finite());
        assert_relative_eq!(total_mass(&model), 2.0, epsilon = 1e-12);
        assert_eq!(dim(-5), 0);
        assert_eq!(dim(model.nv), 1);
    }
}
