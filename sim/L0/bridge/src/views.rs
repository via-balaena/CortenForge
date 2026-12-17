//! Ergonomic `nalgebra` and [`sim_types::Pose`] views over flat `SoA`
//! [`mujoco::MjModel`] and [`mujoco::MjData`] arrays.

use std::ops::Range;
use std::sync::Arc;

use mujoco::{DisableFlags, EnableFlags, GeomType, MjData, MjModel, MjSize, ObjType, SameFrame};
use nalgebra::{
    DMatrix, DVectorView, DVectorViewMut, Matrix3, Point3, Quaternion, Rotation3, UnitQuaternion,
    Vector3,
};
use sim_types::Pose;

use crate::sdf::{PhysicsShape, attach_physics_shape};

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
const fn vec3_from_flat(slice: &[f64], index: usize) -> Vector3<f64> {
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

/// Alias for [`xmat_mat3`]: world 3×3 rotation matrix of `body`.
///
/// # Panics
/// Panics if `9 * body + 8 >= data.xmat.len()`.
#[inline]
#[must_use]
pub fn body_xmat(data: &MjData, body: usize) -> Matrix3<f64> {
    mat3_from_flat(&data.xmat, body)
}

/// World 3×3 rotation matrix of `body`'s inertial frame (`data.ximat[9*body..9*body+9]`).
///
/// # Panics
/// Panics if `9 * body + 8 >= data.ximat.len()`.
#[inline]
#[must_use]
pub fn body_ximat(data: &MjData, body: usize) -> Matrix3<f64> {
    mat3_from_flat(&data.ximat, body)
}

/// Model-local position of `body` relative to its parent (`model.body_pos`).
///
/// # Panics
/// Panics if `3 * body + 2 >= model.body_pos.len()`.
#[inline]
#[must_use]
pub fn body_pos(model: &MjModel, body: usize) -> Vector3<f64> {
    vec3_from_flat(&model.body_pos, body)
}

/// Model-local orientation of `body` relative to its parent (`model.body_quat`).
///
/// # Panics
/// Panics if `4 * body + 3 >= model.body_quat.len()`.
#[inline]
#[must_use]
pub fn body_quat(model: &MjModel, body: usize) -> UnitQuaternion<f64> {
    quat_from_flat(&model.body_quat, body)
}

/// Model-local inertial `CoM` offset of `body` (`model.body_ipos`).
///
/// # Panics
/// Panics if `3 * body + 2 >= model.body_ipos.len()`.
#[inline]
#[must_use]
pub fn body_ipos(model: &MjModel, body: usize) -> Vector3<f64> {
    vec3_from_flat(&model.body_ipos, body)
}

/// Model-local principal inertia orientation of `body` (`model.body_iquat`).
///
/// # Panics
/// Panics if `4 * body + 3 >= model.body_iquat.len()`.
#[inline]
#[must_use]
pub fn body_iquat(model: &MjModel, body: usize) -> UnitQuaternion<f64> {
    quat_from_flat(&model.body_iquat, body)
}

/// Principal inertia diagonal of `body` (`model.body_inertia`).
///
/// # Panics
/// Panics if `3 * body + 2 >= model.body_inertia.len()`.
#[inline]
#[must_use]
pub fn body_inertia(model: &MjModel, body: usize) -> Vector3<f64> {
    vec3_from_flat(&model.body_inertia, body)
}

/// Model-local position offset of `geom` relative to its body (`model.geom_pos`).
///
/// # Panics
/// Panics if `3 * geom + 2 >= model.geom_pos.len()`.
#[inline]
#[must_use]
pub fn geom_pos(model: &MjModel, geom: usize) -> Vector3<f64> {
    vec3_from_flat(&model.geom_pos, geom)
}

/// Friction coefficients `[slide, spin, roll]` of `geom` (`model.geom_friction`).
///
/// # Panics
/// Panics if `3 * geom + 2 >= model.geom_friction.len()`.
#[inline]
#[must_use]
pub fn geom_friction(model: &MjModel, geom: usize) -> Vector3<f64> {
    vec3_from_flat(&model.geom_friction, geom)
}

/// Set friction coefficients `[slide, spin, roll]` on `geom`.
///
/// # Panics
/// Panics if `3 * geom + 2 >= model.geom_friction.len()`.
#[inline]
pub fn set_geom_friction(model: &mut MjModel, geom: usize, friction: Vector3<f64>) {
    let base = 3 * geom;
    model.geom_friction[base] = friction.x;
    model.geom_friction[base + 1] = friction.y;
    model.geom_friction[base + 2] = friction.z;
}

/// World-frame `(angular, linear)` velocity of `body`'s center of mass (`xipos`).
///
/// Wraps `mujoco::core_util::object_velocity(model, data, ObjType::Body, body, false)`.
#[inline]
#[must_use]
pub fn body_com_velocity(
    model: &MjModel,
    data: &MjData,
    body: usize,
) -> (Vector3<f64>, Vector3<f64>) {
    let vel = mujoco::core_util::object_velocity(model, data, ObjType::Body, body, false)
        .unwrap_or([0.0; 6]);
    (
        Vector3::new(vel[0], vel[1], vel[2]),
        Vector3::new(vel[3], vel[4], vel[5]),
    )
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

/// Read entry `(tendon, dof)` from the sparse CSR tendon Jacobian `data.ten_J`.
///
/// Returns `0.0` when `(tendon, dof)` is structurally absent from the row or out
/// of bounds.
#[must_use]
pub fn tendon_jacobian_entry(model: &MjModel, data: &MjData, tendon: usize, dof: usize) -> f64 {
    let Some(&nnz_i32) = model.ten_J_rownnz.get(tendon) else {
        return 0.0;
    };
    let Some(&adr_i32) = model.ten_J_rowadr.get(tendon) else {
        return 0.0;
    };
    let (Ok(nnz), Ok(adr)) = (usize::try_from(nnz_i32), usize::try_from(adr_i32)) else {
        return 0.0;
    };
    let Ok(target_dof) = i32::try_from(dof) else {
        return 0.0;
    };
    for k in 0..nnz {
        if model.ten_J_colind.get(adr + k) == Some(&target_dof) {
            return data.ten_J.get(adr + k).copied().unwrap_or(0.0);
        }
    }
    0.0
}

/// Expand row `tendon` of the sparse CSR tendon Jacobian `data.ten_J` into a
/// dense vector of length `model.nv`.
#[must_use]
pub fn tendon_jacobian_row(model: &MjModel, data: &MjData, tendon: usize) -> Vec<f64> {
    let nv = dim(model.nv);
    let mut row = vec![0.0; nv];
    let Some(&nnz_i32) = model.ten_J_rownnz.get(tendon) else {
        return row;
    };
    let Some(&adr_i32) = model.ten_J_rowadr.get(tendon) else {
        return row;
    };
    let (Ok(nnz), Ok(adr)) = (usize::try_from(nnz_i32), usize::try_from(adr_i32)) else {
        return row;
    };
    for k in 0..nnz {
        if let Some(&col_i32) = model.ten_J_colind.get(adr + k)
            && let Ok(col) = usize::try_from(col_i32)
            && col < nv
        {
            row[col] = data.ten_J.get(adr + k).copied().unwrap_or(0.0);
        }
    }
    row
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

/// Look up an equality constraint's name by index.
#[inline]
#[must_use]
pub fn eq_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Equality, id)
}

/// Look up a tendon's name by index.
#[inline]
#[must_use]
pub fn tendon_name(model: &MjModel, id: usize) -> Option<&str> {
    model.id2name(ObjType::Tendon, id)
}

// ── Ground Plane Helper ─────────────────────────────────────────────────────

/// Dense constraint Jacobian row `row` (length `model.nv`), handling both
/// MuJoCo's dense layout (`!is_sparse(model)`) and sparse CSR layout
/// (`is_sparse(model)`).
///
/// Returns an all-zero vector of length `model.nv` if `row` is out of bounds.
#[must_use]
pub fn efc_jacobian_row(model: &MjModel, data: &MjData, row: usize) -> Vec<f64> {
    let nv = dim(model.nv);
    let mut dense = vec![0.0; nv];
    if !mujoco::core_util::is_sparse(model) {
        let start = row.saturating_mul(nv);
        if let Some(slice) = data.efc_J.get(start..start.saturating_add(nv)) {
            dense.copy_from_slice(slice);
        }
        return dense;
    }
    let Some(&nnz_i32) = data.efc_J_rownnz.get(row) else {
        return dense;
    };
    let Some(&adr_i32) = data.efc_J_rowadr.get(row) else {
        return dense;
    };
    let Ok(nnz) = usize::try_from(nnz_i32) else {
        return dense;
    };
    let Ok(adr) = usize::try_from(adr_i32) else {
        return dense;
    };
    for k in 0..nnz {
        if let (Some(&col_i32), Some(&val)) =
            (data.efc_J_colind.get(adr + k), data.efc_J.get(adr + k))
            && let Ok(col) = usize::try_from(col_i32)
            && col < nv
        {
            dense[col] = val;
        }
    }
    dense
}

/// Add an infinite ground plane geom at `z = 0` on the world body (`body 0`).
///
/// Updates `ngeom`, all `geom_*` arrays, world geom tracking, name tables, and
/// recomputes `SCGROUP_FIXED` derived bounds.
pub fn add_ground_plane(model: &mut MjModel) {
    add_ground_plane_at(model, 0.0);
}

/// Add an infinite ground plane geom at height `z` on the world body (`body 0`).
///
/// Returns the new geom index.
pub fn add_ground_plane_at(model: &mut MjModel, z: f64) -> usize {
    let name: &[u8] = if model.name2id(ObjType::Geom, "ground").is_none() {
        b"ground\0"
    } else {
        b"\0"
    };
    let idx = insert_geom_on_body(
        model,
        0,
        GeomType::Plane,
        [0.0, 0.0, z],
        [1.0, 0.0, 0.0, 0.0],
        [40.0, 40.0, 0.1],
        0.0,
        [0.5, 0.5, 0.5, 0.3],
        name,
    );
    let mut data = mujoco::make_data(model);
    mujoco::set_const_groups(model, &mut data, mujoco::SCGROUP_FIXED);
    idx
}

/// Append an SDF geom carrying a [`PhysicsShape`] onto `body_id` of an already
/// compiled [`MjModel`].
///
/// Sets conservative `geom_size` from `shape.bounds()`, registers a
/// [`crate::sdf::CsgSdfPlugin`], and refreshes `SCGROUP_FIXED` bounds.
/// Returns `None` if `body_id >= model.nbody`.
#[must_use]
pub fn add_sdf_geom_on_body(
    model: &mut MjModel,
    body_id: usize,
    pos: [f64; 3],
    quat: [f64; 4],
    shape: Arc<dyn PhysicsShape>,
    margin: f64,
) -> Option<usize> {
    if body_id >= dim(model.nbody) {
        return None;
    }
    let bounds = shape.bounds();
    let size = [
        bounds.min.x.abs().max(bounds.max.x.abs()),
        bounds.min.y.abs().max(bounds.max.y.abs()),
        bounds.min.z.abs().max(bounds.max.z.abs()),
    ];
    let idx = insert_geom_on_body(
        model,
        body_id,
        GeomType::Sdf,
        pos,
        quat,
        size,
        margin,
        [0.7, 0.3, 0.3, 1.0],
        b"\0",
    );
    attach_physics_shape(model, idx, shape)?;
    Some(idx)
}

// Direct field initializer for appending a geom slot into `MjModel`'s flat SoA arrays.
#[allow(clippy::too_many_arguments)]
fn insert_geom_on_body(
    model: &mut MjModel,
    body_id: usize,
    geom_type: GeomType,
    pos: [f64; 3],
    quat: [f64; 4],
    size: [f64; 3],
    margin: f64,
    rgba: [f32; 4],
    name_bytes: &[u8],
) -> usize {
    let old_ngeom = dim(model.ngeom);
    let body_num = usize::try_from(model.body_geomnum[body_id].max(0)).unwrap_or(0);
    let insert_idx = if body_num == 0 {
        old_ngeom
    } else {
        usize::try_from(model.body_geomadr[body_id].max(0)).unwrap_or(0) + body_num
    };

    let insert_slice = |vec: &mut Vec<f64>, stride: usize, vals: &[f64]| {
        let p = insert_idx * stride;
        vec.splice(p..p, vals.iter().copied());
    };
    let insert_f32_slice = |vec: &mut Vec<f32>, stride: usize, vals: &[f32]| {
        let p = insert_idx * stride;
        vec.splice(p..p, vals.iter().copied());
    };

    model.ngeom += 1;
    model.geom_type.insert(insert_idx, geom_type as i32);
    model.geom_contype.insert(insert_idx, 1);
    model.geom_conaffinity.insert(insert_idx, 1);
    model.geom_condim.insert(insert_idx, 3);
    let body_i32 = i32::try_from(body_id).unwrap_or(0);
    model.geom_bodyid.insert(insert_idx, body_i32);
    model.geom_dataid.insert(insert_idx, -1);
    model.geom_matid.insert(insert_idx, -1);
    model.geom_group.insert(insert_idx, 0);
    model.geom_priority.insert(insert_idx, 0);
    model.geom_plugin.insert(insert_idx, -1);
    let is_identity_pose =
        pos.map(f64::to_bits) == [0; 3] && quat.map(f64::to_bits) == [1.0_f64.to_bits(), 0, 0, 0];
    let same_frame = if is_identity_pose {
        SameFrame::Body as u8
    } else {
        SameFrame::None as u8
    };
    model.geom_sameframe.insert(insert_idx, same_frame);
    model.geom_castshadow.insert(insert_idx, true);
    insert_slice(&mut model.geom_solref, 2, &mujoco::default_solref());
    insert_slice(&mut model.geom_solimp, 5, &mujoco::default_solimp());
    insert_slice(&mut model.geom_size, 3, &size);
    insert_slice(&mut model.geom_aabb, 6, &[0.0; 6]);
    model.geom_rbound.insert(insert_idx, 0.0);
    insert_slice(&mut model.geom_pos, 3, &pos);
    insert_slice(&mut model.geom_quat, 4, &quat);
    insert_slice(&mut model.geom_friction, 3, &[1.0, 0.005, 0.0001]);
    model.geom_margin.insert(insert_idx, margin);
    model.geom_gap.insert(insert_idx, 0.0);
    insert_slice(&mut model.geom_surfacevel, 6, &[0.0; 6]);
    model.geom_adhesion.insert(insert_idx, 0.0);
    insert_slice(&mut model.geom_fluid, 12, &[0.0; 12]);
    let nuser = dim(model.nuser_geom);
    if nuser > 0 {
        let zeros = vec![0.0; nuser];
        insert_slice(&mut model.geom_user, nuser, &zeros);
    }
    insert_f32_slice(&mut model.geom_rgba, 4, &rgba);

    let insert_i32 = i32::try_from(insert_idx).unwrap_or(i32::MAX);
    if insert_idx < old_ngeom {
        for b in 0..dim(model.nbody) {
            if b != body_id && model.body_geomnum[b] > 0 && model.body_geomadr[b] >= insert_i32 {
                model.body_geomadr[b] += 1;
            }
        }
        for p in 0..dim(model.npair) {
            if model.pair_geom1[p] >= insert_i32 {
                model.pair_geom1[p] += 1;
            }
            if model.pair_geom2[p] >= insert_i32 {
                model.pair_geom2[p] += 1;
            }
        }
        for b in 0..dim(model.nbody) {
            if b == body_id {
                continue;
            }
            let bvh_num = usize::try_from(model.body_bvhnum[b].max(0)).unwrap_or(0);
            if bvh_num > 0 {
                let bvh_adr = usize::try_from(model.body_bvhadr[b].max(0)).unwrap_or(0);
                for node in bvh_adr..bvh_adr + bvh_num {
                    if model.bvh_nodeid[node] >= insert_i32 {
                        model.bvh_nodeid[node] += 1;
                    }
                }
            }
        }
    }

    if body_num == 0 {
        model.body_geomadr[body_id] = insert_i32;
    }
    model.body_geomnum[body_id] += 1;
    // Invalidate this body's BVH so broadphase/midphase checks all its geoms directly.
    model.body_bvhadr[body_id] = -1;
    model.body_bvhnum[body_id] = 0;

    let name_adr = i32::try_from(model.names.len()).unwrap_or(0);
    model.names.extend_from_slice(name_bytes);
    model.nnames = MjSize::try_from(model.names.len()).unwrap_or(0);
    model.name_geomadr.insert(insert_idx, name_adr);
    rebuild_names_map(model);
    insert_idx
}

/// Contiguous range of joint indices owned by `body` (empty for world or fixed bodies).
#[inline]
#[must_use]
pub fn body_jnt_range(model: &MjModel, body: usize) -> Range<usize> {
    let Some(&adr) = model.body_jntadr.get(body) else {
        return 0..0;
    };
    let Some(&num) = model.body_jntnum.get(body) else {
        return 0..0;
    };
    if adr < 0 || num <= 0 {
        return 0..0;
    }
    let start = usize::try_from(adr).unwrap_or(0);
    let len = usize::try_from(num).unwrap_or(0);
    start..start + len
}

/// Ordered list of all joint indices along the kinematic chain from world to `body`
/// (root-most ancestor first, `body`'s own joints last).
#[must_use]
pub fn body_ancestor_joints(model: &MjModel, body: usize) -> Vec<usize> {
    let mut chain_bodies = Vec::new();
    let mut cur = body;
    while cur > 0 && cur < model.body_parentid.len() {
        chain_bodies.push(cur);
        let parent = model.body_parentid[cur];
        if parent <= 0 || usize::try_from(parent).ok() == Some(cur) {
            break;
        }
        cur = usize::try_from(parent).unwrap_or(0);
    }
    chain_bodies.reverse();
    let mut joints = Vec::new();
    for b in chain_bodies {
        joints.extend(body_jnt_range(model, b));
    }
    joints
}

/// Return `true` if `jnt` belongs to `body` or any ancestor body of `body`.
#[must_use]
pub fn is_ancestor_joint(model: &MjModel, body: usize, jnt: usize) -> bool {
    let Some(&jbody) = model.jnt_bodyid.get(jnt) else {
        return false;
    };
    let Ok(target_body) = usize::try_from(jbody) else {
        return false;
    };
    let mut cur = body;
    while cur > 0 && cur < model.body_parentid.len() {
        if cur == target_body {
            return true;
        }
        let parent = model.body_parentid[cur];
        if parent <= 0 || usize::try_from(parent).ok() == Some(cur) {
            break;
        }
        cur = usize::try_from(parent).unwrap_or(0);
    }
    false
}

/// Local joint axis vector for joint `jnt` (`model.jnt_axis[3*jnt..3*jnt+3]`).
#[inline]
#[must_use]
pub fn joint_axis(model: &MjModel, jnt: usize) -> Vector3<f64> {
    vec3_from_flat(&model.jnt_axis, jnt)
}

/// Local joint anchor position for joint `jnt` (`model.jnt_pos[3*jnt..3*jnt+3]`).
#[inline]
#[must_use]
pub fn joint_pos(model: &MjModel, jnt: usize) -> Vector3<f64> {
    vec3_from_flat(&model.jnt_pos, jnt)
}

/// Write an external spatial wrench (`force`, `torque`) in world frame at `body`'s COM
/// into `data.xfrc_applied` (MuJoCo's `[fx, fy, fz, tx, ty, tz]` layout).
#[inline]
pub fn set_body_xfrc(data: &mut MjData, body: usize, force: Vector3<f64>, torque: Vector3<f64>) {
    if let Some(slot) = data.xfrc_applied.get_mut(6 * body..6 * body + 6) {
        slot[0] = force.x;
        slot[1] = force.y;
        slot[2] = force.z;
        slot[3] = torque.x;
        slot[4] = torque.y;
        slot[5] = torque.z;
    }
}

/// Read `(force, torque)` from `data.xfrc_applied` for `body`.
#[inline]
#[must_use]
pub fn body_xfrc(data: &MjData, body: usize) -> (Vector3<f64>, Vector3<f64>) {
    data.xfrc_applied.get(6 * body..6 * body + 6).map_or_else(
        || (Vector3::zeros(), Vector3::zeros()),
        |s| {
            (
                Vector3::new(s[0], s[1], s[2]),
                Vector3::new(s[3], s[4], s[5]),
            )
        },
    )
}

/// Compute the `6 × nv` world-frame spatial Jacobian of a point rigidly attached to
/// `body`: rows `0..3` angular (`jacr`), rows `3..6` linear (`jacp`).
#[must_use]
pub fn jac_point(
    model: &MjModel,
    data: &MjData,
    body: usize,
    point: &Vector3<f64>,
) -> DMatrix<f64> {
    let nv = dim(model.nv);
    let mut out = DMatrix::zeros(6, nv);
    if nv == 0 {
        return out;
    }
    let mut lin_jac = vec![0.0; 3 * nv];
    let mut ang_jac = vec![0.0; 3 * nv];
    let pt = [point.x, point.y, point.z];
    mujoco::core_util::jac(
        model,
        data,
        Some(&mut lin_jac),
        Some(&mut ang_jac),
        &pt,
        body,
    );
    for row in 0..3 {
        for col in 0..nv {
            out[(row, col)] = ang_jac[row * nv + col];
            out[(row + 3, col)] = lin_jac[row * nv + col];
        }
    }
    out
}

/// Compute translational and rotational Jacobians `(jacp, jacr)` (`3 × nv` each)
/// at site `site` via `mujoco::core_util::jac_site`.
#[must_use]
pub fn jac_site(model: &MjModel, data: &MjData, site: usize) -> (DMatrix<f64>, DMatrix<f64>) {
    let nv = dim(model.nv);
    let mut pos_jac = DMatrix::zeros(3, nv);
    let mut rot_jac = DMatrix::zeros(3, nv);
    if nv == 0 {
        return (pos_jac, rot_jac);
    }
    let mut lin = vec![0.0; 3 * nv];
    let mut ang = vec![0.0; 3 * nv];
    mujoco::core_util::jac_site(model, data, Some(&mut lin), Some(&mut ang), site);
    for row in 0..3 {
        for col in 0..nv {
            pos_jac[(row, col)] = lin[row * nv + col];
            rot_jac[(row, col)] = ang[row * nv + col];
        }
    }
    (pos_jac, rot_jac)
}

/// Return whether MuJoCo's implicit Euler damping (`eulerdamp`) applies.
///
/// True when neither `DisableFlags::EULERDAMP` nor `DisableFlags::DAMPER` is
/// set and at least one awake DOF has strictly positive `dof_damping`.
#[must_use]
pub fn eulerdamp_applies(model: &MjModel, data: &MjData) -> bool {
    let disabled = DisableFlags::from_bits_retain(model.opt.disableflags.cast_unsigned());
    if disabled.contains(DisableFlags::EULERDAMP) || disabled.contains(DisableFlags::DAMPER) {
        return false;
    }
    let enabled = EnableFlags::from_bits_retain(model.opt.enableflags.cast_unsigned());
    let nv = dim(model.nv);
    let nv_awake = usize::try_from(data.nv_awake.max(0)).unwrap_or(0);
    if enabled.contains(EnableFlags::SLEEP) && nv_awake < nv {
        data.dof_awake_ind
            .iter()
            .take(nv_awake)
            .filter_map(|&idx| usize::try_from(idx).ok())
            .any(|i| model.dof_damping.get(i).copied().unwrap_or(0.0) > 0.0)
    } else {
        model.dof_damping.iter().any(|&d| d > 0.0)
    }
}

/// Recompute derived model constants (`mujoco::set_const`) on a scratch `MjData`
/// after mutating inertial or joint parameters in place.
pub fn refresh_model_const(model: &mut MjModel) {
    let mut scratch = mujoco::make_data(model);
    mujoco::set_const(model, &mut scratch);
}

/// Contiguous range of geom indices owned by `body`.
#[inline]
#[must_use]
pub fn body_geom_range(model: &MjModel, body: usize) -> Range<usize> {
    let Some(&adr) = model.body_geomadr.get(body) else {
        return 0..0;
    };
    let Some(&num) = model.body_geomnum.get(body) else {
        return 0..0;
    };
    if adr < 0 || num <= 0 {
        return 0..0;
    }
    let start = usize::try_from(adr).unwrap_or(0);
    let len = usize::try_from(num).unwrap_or(0);
    start..start + len
}

/// Geom size parameters (`model.geom_size[3*geom..3*geom+3]`) as a `Vector3<f64>`.
#[inline]
#[must_use]
pub fn geom_size(model: &MjModel, geom: usize) -> Vector3<f64> {
    model
        .geom_size
        .get(3 * geom..3 * geom + 3)
        .map_or_else(Vector3::zeros, |s| Vector3::new(s[0], s[1], s[2]))
}

/// Subtree center of mass of `body` (`data.subtree_com[3*body..3*body+3]`).
#[inline]
#[must_use]
pub fn subtree_com(data: &MjData, body: usize) -> Vector3<f64> {
    data.subtree_com
        .get(3 * body..3 * body + 3)
        .map_or_else(Vector3::zeros, |s| Vector3::new(s[0], s[1], s[2]))
}

/// World-frame spatial tendon wrap point (`data.wrap_xpos[3*idx..3*idx+3]`).
#[inline]
#[must_use]
pub fn wrap_xpos(data: &MjData, idx: usize) -> Vector3<f64> {
    data.wrap_xpos
        .get(3 * idx..3 * idx + 3)
        .map_or_else(Vector3::zeros, |s| Vector3::new(s[0], s[1], s[2]))
}

/// Extract a compiled MuJoCo mesh asset (`mesh_id`) into a [`cf_geometry::IndexedMesh`].
///
/// Returns `None` if `mesh_id` is out of bounds or has invalid address tables.
#[must_use]
pub fn mesh_indexed(model: &MjModel, mesh_id: usize) -> Option<cf_geometry::IndexedMesh> {
    let vadr = usize::try_from(*model.mesh_vertadr.get(mesh_id)?).ok()?;
    let vnum = usize::try_from(*model.mesh_vertnum.get(mesh_id)?).ok()?;
    let fadr = usize::try_from(*model.mesh_faceadr.get(mesh_id)?).ok()?;
    let fnum = usize::try_from(*model.mesh_facenum.get(mesh_id)?).ok()?;

    let v_slice = model.mesh_vert.get(3 * vadr..3 * (vadr + vnum))?;
    let f_slice = model.mesh_face.get(3 * fadr..3 * (fadr + fnum))?;

    let vertices = v_slice
        .as_chunks::<3>()
        .0
        .iter()
        .map(|c| nalgebra::Point3::new(f64::from(c[0]), f64::from(c[1]), f64::from(c[2])))
        .collect();
    let faces = f_slice
        .as_chunks::<3>()
        .0
        .iter()
        .filter_map(|c| {
            let a = u32::try_from(c[0]).ok()?;
            let b = u32::try_from(c[1]).ok()?;
            let d = u32::try_from(c[2]).ok()?;
            Some([a, b, d])
        })
        .collect();

    Some(cf_geometry::IndexedMesh { vertices, faces })
}

/// Peak isometric force `F0` of a MuJoCo muscle actuator (`mju_muscleGain` convention).
///
/// Uses `gainprm[2]` when non-negative, or scales `gainprm[3] / acc0.max(1e-15)`
/// when `gainprm[2] < 0` (auto-scaled muscle force).
#[inline]
#[must_use]
pub fn muscle_f0(gainprm: &[f64], acc0: f64) -> f64 {
    let force = gainprm.get(2).copied().unwrap_or(0.0);
    if force < 0.0 {
        let scale = gainprm.get(3).copied().unwrap_or(0.0);
        scale / acc0.max(1e-15)
    } else {
        force
    }
}

/// Rebuild `model.names_map` and `model.nnames_map` after mutating a `name_*adr` table.
fn rebuild_names_map(model: &mut MjModel) {
    let tables: [&[i32]; 23] = [
        &model.name_bodyadr,
        &model.name_jntadr,
        &model.name_geomadr,
        &model.name_siteadr,
        &model.name_camadr,
        &model.name_lightadr,
        &model.name_flexadr,
        &model.name_meshadr,
        &model.name_skinadr,
        &model.name_hfieldadr,
        &model.name_texadr,
        &model.name_matadr,
        &model.name_pairadr,
        &model.name_excludeadr,
        &model.name_eqadr,
        &model.name_tendonadr,
        &model.name_actuatoradr,
        &model.name_sensoradr,
        &model.name_numericadr,
        &model.name_textadr,
        &model.name_tupleadr,
        &model.name_keyadr,
        &model.name_pluginadr,
    ];
    let total_slots: usize = tables.iter().map(|t| 2 * t.len()).sum();
    let mut map = vec![-1_i32; total_slots];
    let mut map_adr = 0_usize;
    for table in tables {
        let num_slots = 2 * table.len();
        if num_slots > 0 {
            for (idx, &adr) in table.iter().enumerate() {
                let Ok(start) = usize::try_from(adr) else {
                    continue;
                };
                let Some(tail) = model.names.get(start..) else {
                    continue;
                };
                let end = tail.iter().position(|&b| b == 0).unwrap_or(tail.len());
                let name = &tail[..end];
                if name.is_empty() {
                    continue;
                }
                let slot_u64 = mujoco::types::hash_string(name, num_slots as u64);
                let mut slot = usize::try_from(slot_u64).unwrap_or(0) % num_slots;
                while map[map_adr + slot] >= 0 {
                    slot = (slot + 1) % num_slots;
                }
                map[map_adr + slot] = i32::try_from(idx).unwrap_or(-1);
            }
            map_adr += num_slots;
        }
    }
    model.nnames_map = MjSize::try_from(map.len()).unwrap_or(0);
    model.names_map = map;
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

    #[test]
    fn ground_plane_and_tendon_jacobian_views() {
        let mut model = mujoco::load_model_xml_str(SAMPLE_XML, None).expect("compile sample xml");
        let mut data = mujoco::make_data(&model);
        let b_link = body_id(&model, "link").expect("link body");
        let g_rod = geom_id(&model, "rod").expect("rod geom");
        let t_0 = tendon_id(&model, "t0").expect("t0 tendon");

        qpos_vec_mut(&mut data)[0] = 0.3;
        qvel_vec_mut(&mut data)[0] = -0.2;
        mujoco::forward(&model, &mut data);

        let before = model.ngeom;
        add_ground_plane(&mut model);
        assert_eq!(model.ngeom, before + 1);
        let gid = geom_id(&model, "ground").expect("ground plane registered in name map");
        assert_eq!(model.geom_type[gid], GeomType::Plane as i32);
        let (ang, lin) = body_com_velocity(&model, &data, b_link);
        assert!(ang.norm() > 0.0 && lin.norm() > 0.0);
        assert_relative_eq!(body_pos(&model, b_link), Vector3::new(0.0, 0.0, 1.0));
        assert_relative_eq!(body_quat(&model, b_link).angle(), 0.0, epsilon = 1e-12);
        assert_relative_eq!(body_inertia(&model, b_link), Vector3::new(0.05, 0.05, 0.01));
        assert_relative_eq!(
            body_ximat(&data, b_link).determinant(),
            1.0,
            epsilon = 1e-12
        );
        assert_eq!(tendon_name(&model, t_0), Some("t0"));
        assert!(eq_name(&model, 0).is_none());
        let j_row = tendon_jacobian_row(&model, &data, t_0);
        assert_eq!(j_row.len(), 1);
        assert_relative_eq!(
            tendon_jacobian_entry(&model, &data, t_0, 0),
            j_row[0],
            epsilon = 1e-12
        );
        assert_relative_eq!(
            tendon_jacobian_entry(&model, &data, 99, 0),
            0.0,
            epsilon = 1e-12
        );
        assert_relative_eq!(body_ipos(&model, b_link), Vector3::new(0.0, 0.0, -0.25));
        assert_relative_eq!(body_iquat(&model, b_link).angle(), 0.0, epsilon = 1e-12);
        assert!(geom_pos(&model, g_rod).z <= 0.0);
        set_geom_friction(&mut model, g_rod, Vector3::new(0.2, 0.01, 0.001));
        assert_relative_eq!(
            geom_friction(&model, g_rod),
            Vector3::new(0.2, 0.01, 0.001),
            epsilon = 1e-12
        );
    }
}
