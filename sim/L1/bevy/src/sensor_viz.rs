//! Auto-discovery sensor visualization using Bevy gizmos.
//!
//! Replaces the old manual-push `SensorVisualData` / `SensorVisualType` API with
//! an auto-discovery system that reads directly from `Model` / `Data`.
//!
//! # Architecture
//!
//! 1. `update_sensor_visualization` — reads `PhysicsModel` + `PhysicsData`,
//!    builds a `Vec<SensorVizEntry>` with world-frame gizmo descriptions.
//! 2. `draw_sensor_gizmos` — renders each entry via Bevy Gizmos API.
//!
//! All 38 `MjSensorType` variants are mapped to one of six gizmo kinds
//! (`Frame`, `Arrow`, `Highlight`, `Ray`, `DistanceLine`, `HudOnly`).

#![allow(clippy::needless_pass_by_value)] // Bevy system parameters
#![allow(clippy::cast_possible_truncation)] // f64 -> f32 intentional for Bevy
#![allow(clippy::module_name_repetitions)]

use bevy::prelude::*;
use mujoco::{MjData, MjModel, ObjType, SensorType};
use nalgebra::{Matrix3, Vector3};
use sim_bridge::{
    body_ximat, body_xipos, body_xmat, body_xpos, dim, geom_xmat, geom_xpos, sensor_name,
    sensor_slice, site_xmat, site_xpos, subtree_com,
};

use crate::convert::{quat_from_physics_matrix, vec3_from_vector};
use crate::model_data::{PhysicsData, PhysicsModel};
use crate::resources::ViewerConfig;

// ============================================================================
// Types
// ============================================================================

/// What to draw for a sensor reading.
#[derive(Debug, Clone)]
pub enum SensorGizmo {
    /// RGB coordinate frame at a site (Accelerometer, Gyro, `BallQuat`, `FrameQuat`).
    Frame {
        /// World-space position.
        position: Vector3<f64>,
        /// 3×3 rotation matrix (columns = world-frame axes).
        orientation: Matrix3<f64>,
    },
    /// Arrow from an origin in a direction.
    /// `direction` is in **world frame** (pre-rotated by the update system).
    Arrow {
        /// World-space origin.
        origin: Vector3<f64>,
        /// World-frame direction (magnitude = value magnitude × scale).
        direction: Vector3<f64>,
        /// Arrow color.
        color: Color,
    },
    /// Scalar highlight (Touch — sphere that glows when active).
    Highlight {
        /// World-space position.
        position: Vector3<f64>,
        /// 0.0 = inactive, 1.0 = max.
        intensity: f64,
    },
    /// Ray with hit point (Rangefinder).
    Ray {
        /// World-space origin.
        origin: Vector3<f64>,
        /// World-frame direction (unit vector).
        direction: Vector3<f64>,
        /// Measured distance.
        distance: f64,
    },
    /// Distance line between two points (`GeomDist`, `GeomFromTo`).
    DistanceLine {
        /// First world-space point.
        from: Vector3<f64>,
        /// Second world-space point.
        to: Vector3<f64>,
        /// Signed distance between the two.
        distance: f64,
    },
    /// No gizmo — scalar sensors displayed only on HUD.
    HudOnly,
}

/// One sensor's visualization state for a single frame.
#[derive(Debug, Clone)]
pub struct SensorVizEntry {
    /// Index into `model.sensor_*` arrays.
    pub sensor_id: usize,
    /// Human-readable name (from `model.sensor_name`).
    pub name: String,
    /// The sensor's type enum.
    pub sensor_type: SensorType,
    /// What to draw.
    pub gizmo: SensorGizmo,
    /// Raw sensor data this frame.
    pub value: Vec<f64>,
}

/// Auto-populated sensor visualization resource.
///
/// Cleared and rebuilt each frame by [`update_sensor_visualization`].
#[derive(Resource, Default)]
pub struct SensorVisualization {
    entries: Vec<SensorVizEntry>,
}

impl SensorVisualization {
    /// Get all sensor viz entries.
    #[must_use]
    pub fn entries(&self) -> &[SensorVizEntry] {
        &self.entries
    }

    /// Check if empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Number of sensors.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }
}

// ============================================================================
// Systems
// ============================================================================

/// Reads `Model` sensor metadata + `Data.sensordata`, populates
/// [`SensorVisualization`] with world-frame gizmos.
pub fn update_sensor_visualization(
    model: Res<PhysicsModel>,
    data: Res<PhysicsData>,
    config: Res<ViewerConfig>,
    mut viz: ResMut<SensorVisualization>,
) {
    if !config.show_sensors {
        viz.entries.clear();
        return;
    }

    let nsensor = dim(model.nsensor);
    viz.entries.clear();
    viz.entries.reserve(nsensor);

    for sensor_id in 0..nsensor {
        let value = sensor_slice(&model, &data, sensor_id)
            .unwrap_or(&[])
            .to_vec();
        let gizmo = sensor_type_to_gizmo(&model, &data, sensor_id, &value);
        let sensor_type =
            SensorType::try_from(model.sensor_type[sensor_id]).unwrap_or(SensorType::User);
        viz.entries.push(SensorVizEntry {
            sensor_id,
            name: sensor_name(&model, sensor_id)
                .unwrap_or_default()
                .to_owned(),
            sensor_type,
            gizmo,
            value,
        });
    }
}

/// Renders each [`SensorVizEntry`] via Bevy Gizmos.
pub fn draw_sensor_gizmos(
    mut gizmos: Gizmos,
    viz: Res<SensorVisualization>,
    config: Res<ViewerConfig>,
) {
    if !config.show_sensors {
        return;
    }

    for entry in viz.entries() {
        match &entry.gizmo {
            SensorGizmo::Frame {
                position,
                orientation,
            } => {
                let pos = vec3_from_vector(position);
                let rot = quat_from_physics_matrix(orientation);
                let axis_len = config.sensor_axis_length;

                let x = rot * Vec3::X * axis_len;
                let y = rot * Vec3::Y * axis_len;
                let z = rot * Vec3::Z * axis_len;

                gizmos.arrow(pos, pos + x, Color::srgb(1.0, 0.0, 0.0));
                gizmos.arrow(pos, pos + y, Color::srgb(0.0, 1.0, 0.0));
                gizmos.arrow(pos, pos + z, Color::srgb(0.0, 0.0, 1.0));

                gizmos.sphere(
                    Isometry3d::from_translation(pos),
                    config.sensor_axis_length * 0.15,
                    config.colors.sensor_imu,
                );
            }
            SensorGizmo::Arrow {
                origin,
                direction,
                color,
            } => {
                let start = vec3_from_vector(origin);
                let dir = vec3_from_vector(direction) * config.sensor_force_scale;
                if dir.length() > 0.001 {
                    gizmos.arrow(start, start + dir, *color);
                }
                gizmos.sphere(
                    Isometry3d::from_translation(start),
                    config.sensor_axis_length * 0.08,
                    *color,
                );
            }
            SensorGizmo::Highlight {
                position,
                intensity,
            } => {
                let pos = vec3_from_vector(position);
                let t = intensity.clamp(0.0, 1.0) as f32;
                let color = if t > 0.01 {
                    config.colors.sensor_touch_active
                } else {
                    config.colors.sensor_touch_active.with_alpha(0.3)
                };
                let radius = config.sensor_axis_length * (0.1 + 0.1 * t);
                gizmos.sphere(Isometry3d::from_translation(pos), radius, color);
            }
            SensorGizmo::Ray {
                origin,
                direction,
                distance,
            } => {
                let start = vec3_from_vector(origin);
                let dir = vec3_from_vector(direction);
                let end = start + dir * (*distance as f32);

                gizmos.line(start, end, config.colors.sensor_imu.with_alpha(0.6));
                gizmos.sphere(
                    Isometry3d::from_translation(end),
                    config.sensor_axis_length * 0.08,
                    config.colors.sensor_imu,
                );
            }
            SensorGizmo::DistanceLine { from, to, .. } => {
                let a = vec3_from_vector(from);
                let b = vec3_from_vector(to);
                gizmos.line(a, b, config.colors.sensor_force_torque);
                gizmos.sphere(
                    Isometry3d::from_translation(a),
                    config.sensor_axis_length * 0.06,
                    config.colors.sensor_force_torque,
                );
                gizmos.sphere(
                    Isometry3d::from_translation(b),
                    config.sensor_axis_length * 0.06,
                    config.colors.sensor_force_torque,
                );
            }
            SensorGizmo::HudOnly => {}
        }
    }
}

// ============================================================================
// Mapping
// ============================================================================

/// Map a sensor to its gizmo representation.
///
/// Handles local-frame → world-frame rotation for site-attached sensors,
/// world-frame passthrough for Frame* sensors, and dual-object geometry for
/// GeomDist/GeomNormal/GeomFromTo.
#[must_use]
// Procedural glue code; natural breakpoints are few.
#[allow(clippy::too_many_lines)]
pub fn sensor_type_to_gizmo(
    model: &MjModel,
    data: &MjData,
    sensor_id: usize,
    value: &[f64],
) -> SensorGizmo {
    let Ok(stype) = SensorType::try_from(model.sensor_type[sensor_id]) else {
        return SensorGizmo::HudOnly;
    };
    let objid = usize::try_from(model.sensor_objid[sensor_id]).unwrap_or(0);
    let njnt = dim(model.njnt);

    match stype {
        // ── Frame gizmos (local-frame sensors) ──────────────────────────
        SensorType::Accelerometer | SensorType::Gyro => {
            // Site-attached, reading in site local frame → show site frame
            let site_id = objid;
            let pos = site_position(data, site_id);
            let mat = site_rotation(data, site_id);
            SensorGizmo::Frame {
                position: pos,
                orientation: mat,
            }
        }

        SensorType::BallQuat => {
            // 4D quaternion → rotation matrix, displayed at joint body position
            if value.len() >= 4 {
                let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                    value[0], value[1], value[2], value[3],
                ));
                let body_id = if objid < njnt {
                    usize::try_from(model.jnt_bodyid[objid]).unwrap_or(0)
                } else {
                    0
                };
                SensorGizmo::Frame {
                    position: body_position(data, body_id),
                    orientation: *q.to_rotation_matrix().matrix(),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::FrameQuat => {
            // 4D quaternion from frame sensor
            if value.len() >= 4 {
                let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
                    value[0], value[1], value[2], value[3],
                ));
                let pos = object_position(model, data, sensor_id);
                SensorGizmo::Frame {
                    position: pos,
                    orientation: *q.to_rotation_matrix().matrix(),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── Arrow gizmos (local-frame → rotate by site_xmat) ───────────
        SensorType::Force | SensorType::Torque => {
            if value.len() >= 3 {
                let local = Vector3::new(value[0], value[1], value[2]);
                let site_id = objid;
                let world = site_rotation(data, site_id) * local;
                let color = Color::srgb(0.8, 0.4, 0.8); // sensor_force_torque
                SensorGizmo::Arrow {
                    origin: site_position(data, site_id),
                    direction: world,
                    color,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::Velocimeter => {
            if value.len() >= 3 {
                let local = Vector3::new(value[0], value[1], value[2]);
                let site_id = objid;
                let world = site_rotation(data, site_id) * local;
                SensorGizmo::Arrow {
                    origin: site_position(data, site_id),
                    direction: world,
                    color: Color::srgb(0.2, 0.8, 1.0),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::Magnetometer => {
            if value.len() >= 3 {
                let local = Vector3::new(value[0], value[1], value[2]);
                let site_id = objid;
                let world = site_rotation(data, site_id) * local;
                SensorGizmo::Arrow {
                    origin: site_position(data, site_id),
                    direction: world,
                    color: Color::srgb(0.8, 0.0, 0.8),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::BallAngVel => {
            // Angular velocity of ball joint, in joint local frame
            if value.len() >= 3 {
                let local = Vector3::new(value[0], value[1], value[2]);
                let body_id = if objid < njnt {
                    usize::try_from(model.jnt_bodyid[objid]).unwrap_or(0)
                } else {
                    0
                };
                let world = body_rotation(data, body_id) * local;
                SensorGizmo::Arrow {
                    origin: body_position(data, body_id),
                    direction: world,
                    color: Color::srgb(1.0, 0.2, 0.8),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── Arrow gizmos (world-frame or relative-frame) ───────────────
        SensorType::FrameLinVel
        | SensorType::FrameAngVel
        | SensorType::FrameLinAcc
        | SensorType::FrameAngAcc => {
            if value.len() >= 3 {
                let raw = Vector3::new(value[0], value[1], value[2]);
                let world = frame_sensor_to_world(model, data, sensor_id, raw);
                let pos = object_position(model, data, sensor_id);
                let color = match stype {
                    SensorType::FrameLinVel | SensorType::FrameLinAcc => Color::srgb(0.2, 0.8, 1.0),
                    _ => Color::srgb(1.0, 0.2, 0.8),
                };
                SensorGizmo::Arrow {
                    origin: pos,
                    direction: world,
                    color,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::FrameXAxis | SensorType::FrameYAxis | SensorType::FrameZAxis => {
            if value.len() >= 3 {
                // World-frame direction vector
                let dir = Vector3::new(value[0], value[1], value[2]);
                let pos = object_position(model, data, sensor_id);
                let color = match stype {
                    SensorType::FrameXAxis => Color::srgb(1.0, 0.0, 0.0),
                    SensorType::FrameYAxis => Color::srgb(0.0, 1.0, 0.0),
                    _ => Color::srgb(0.0, 0.0, 1.0),
                };
                SensorGizmo::Arrow {
                    origin: pos,
                    direction: dir,
                    color,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── Arrow gizmos (subtree sensors — world vectors at COM) ──────
        SensorType::SubtreeLinVel | SensorType::SubtreeAngMom => {
            if value.len() >= 3 {
                let dir = Vector3::new(value[0], value[1], value[2]);
                let body_id = objid;
                let com = subtree_com(data, body_id);
                let color = match stype {
                    SensorType::SubtreeLinVel => Color::srgb(0.2, 0.8, 1.0),
                    _ => Color::srgb(1.0, 0.2, 0.8),
                };
                SensorGizmo::Arrow {
                    origin: com,
                    direction: dir,
                    color,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── Highlight gizmo (Touch) ────────────────────────────────────
        SensorType::Touch => {
            let site_id = objid;
            let intensity = if value.is_empty() {
                0.0
            } else {
                value[0].abs()
            };
            // Normalize: typical touch forces are 0-100N, map to 0-1
            let normalized = (intensity / 100.0).min(1.0);
            SensorGizmo::Highlight {
                position: site_position(data, site_id),
                intensity: normalized,
            }
        }

        // ── Highlight gizmo (FramePos, SubtreeCom — world position) ───
        SensorType::FramePos | SensorType::SubtreeCom => {
            if value.len() >= 3 {
                SensorGizmo::Highlight {
                    position: Vector3::new(value[0], value[1], value[2]),
                    intensity: 0.5,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── Ray gizmo (Rangefinder) ────────────────────────────────────
        SensorType::Rangefinder => {
            let site_id = objid;
            let pos = site_position(data, site_id);
            let mat = site_rotation(data, site_id);
            // Rangefinder shoots along site Z-axis (local)
            let world_dir = mat * Vector3::z();
            let dist = if value.is_empty() { 0.0 } else { value[0] };
            SensorGizmo::Ray {
                origin: pos,
                direction: world_dir,
                distance: dist.max(0.0),
            }
        }

        // ── DistanceLine gizmo (dual-object geometry sensors) ──────────
        SensorType::GeomDist => {
            // Scalar distance; endpoints from geom centers
            let geom1 = objid;
            let geom2 = usize::try_from(model.sensor_refid[sensor_id]).unwrap_or(0);
            let p1 = geom_position(data, geom1);
            let p2 = geom_position(data, geom2);
            let dist = if value.is_empty() { 0.0 } else { value[0] };
            SensorGizmo::DistanceLine {
                from: p1,
                to: p2,
                distance: dist,
            }
        }

        SensorType::GeomFromTo => {
            // 6D: from_xyz + to_xyz in world coords
            if value.len() >= 6 {
                let from = Vector3::new(value[0], value[1], value[2]);
                let to = Vector3::new(value[3], value[4], value[5]);
                let dist = (to - from).norm();
                SensorGizmo::DistanceLine {
                    from,
                    to,
                    distance: dist,
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        SensorType::GeomNormal => {
            // 3D world-frame normal at nearest point
            if value.len() >= 3 {
                let normal = Vector3::new(value[0], value[1], value[2]);
                // Position: midpoint between the two geoms
                let geom1 = objid;
                let geom2 = usize::try_from(model.sensor_refid[sensor_id]).unwrap_or(0);
                let p1 = geom_position(data, geom1);
                let p2 = geom_position(data, geom2);
                let midpoint = (p1 + p2) * 0.5;
                SensorGizmo::Arrow {
                    origin: midpoint,
                    direction: normal,
                    color: Color::srgb(0.2, 1.0, 0.2),
                }
            } else {
                SensorGizmo::HudOnly
            }
        }

        // ── HudOnly (scalar and aggregate sensors) ─────────────────────
        SensorType::CamProjection
        | SensorType::JointPos
        | SensorType::JointVel
        | SensorType::TendonPos
        | SensorType::TendonVel
        | SensorType::ActuatorPos
        | SensorType::ActuatorVel
        | SensorType::ActuatorFrc
        | SensorType::JointActFrc
        | SensorType::TendonActFrc
        | SensorType::JointLimitPos
        | SensorType::JointLimitVel
        | SensorType::JointLimitFrc
        | SensorType::TendonLimitPos
        | SensorType::TendonLimitVel
        | SensorType::TendonLimitFrc
        | SensorType::InsideSite
        | SensorType::Contact
        | SensorType::EPotential
        | SensorType::EKinetic
        | SensorType::Clock
        | SensorType::Tactile
        | SensorType::User
        | SensorType::Plugin => SensorGizmo::HudOnly,
    }
}

// ============================================================================
// Helpers
// ============================================================================

/// Get body position in world frame.
fn body_position(data: &MjData, body_id: usize) -> Vector3<f64> {
    if body_id < data.xpos.len() / 3 {
        body_xpos(data, body_id)
    } else {
        Vector3::zeros()
    }
}

/// Get body rotation matrix in world frame.
fn body_rotation(data: &MjData, body_id: usize) -> Matrix3<f64> {
    if body_id < data.xmat.len() / 9 {
        body_xmat(data, body_id)
    } else {
        Matrix3::identity()
    }
}

/// Get site position in world frame.
fn site_position(data: &MjData, site_id: usize) -> Vector3<f64> {
    if site_id < data.site_xpos.len() / 3 {
        site_xpos(data, site_id)
    } else {
        Vector3::zeros()
    }
}

/// Get site rotation matrix in world frame.
fn site_rotation(data: &MjData, site_id: usize) -> Matrix3<f64> {
    if site_id < data.site_xmat.len() / 9 {
        site_xmat(data, site_id)
    } else {
        Matrix3::identity()
    }
}

/// Get geom position in world frame.
fn geom_position(data: &MjData, geom_id: usize) -> Vector3<f64> {
    if geom_id < data.geom_xpos.len() / 3 {
        geom_xpos(data, geom_id)
    } else {
        Vector3::zeros()
    }
}

/// Get the world-frame position for the object a sensor is attached to.
fn object_position(model: &MjModel, data: &MjData, sensor_id: usize) -> Vector3<f64> {
    let Ok(objtype) = ObjType::try_from(model.sensor_objtype[sensor_id]) else {
        return Vector3::zeros();
    };
    let objid = usize::try_from(model.sensor_objid[sensor_id]).unwrap_or(0);
    object_xpos(data, objtype, objid)
}

/// Look up world-frame position for an (objtype, objid) pair.
fn object_xpos(data: &MjData, objtype: ObjType, objid: usize) -> Vector3<f64> {
    match objtype {
        ObjType::Body => {
            if objid < data.xipos.len() / 3 {
                body_xipos(data, objid)
            } else {
                Vector3::zeros()
            }
        }
        ObjType::XBody => body_position(data, objid),
        ObjType::Geom => geom_position(data, objid),
        ObjType::Site => site_position(data, objid),
        _ => Vector3::zeros(),
    }
}

/// Look up world-frame rotation matrix for an (objtype, objid) pair.
fn object_xmat(data: &MjData, objtype: ObjType, objid: usize) -> Matrix3<f64> {
    match objtype {
        ObjType::Body => {
            if objid < data.ximat.len() / 9 {
                body_ximat(data, objid)
            } else {
                Matrix3::identity()
            }
        }
        ObjType::XBody => body_rotation(data, objid),
        ObjType::Geom => {
            if objid < data.geom_xmat.len() / 9 {
                geom_xmat(data, objid)
            } else {
                Matrix3::identity()
            }
        }
        ObjType::Site => site_rotation(data, objid),
        _ => Matrix3::identity(),
    }
}

/// Convert a Frame* sensor reading to world frame.
///
/// - If `sensor_reftype == Unknown` → already world-frame, return as-is.
/// - Otherwise → reading is in reference object's frame, rotate by ref xmat.
fn frame_sensor_to_world(
    model: &MjModel,
    data: &MjData,
    sensor_id: usize,
    raw: Vector3<f64>,
) -> Vector3<f64> {
    let reftype = ObjType::try_from(model.sensor_reftype[sensor_id]).unwrap_or(ObjType::Unknown);
    if reftype == ObjType::Unknown {
        // World-frame: no rotation needed
        raw
    } else {
        // Relative-frame: rotate by reference object's world rotation
        let refid = usize::try_from(model.sensor_refid[sensor_id]).unwrap_or(0);
        let ref_mat = object_xmat(data, reftype, refid);
        ref_mat * raw
    }
}

// ============================================================================
// Tests
// ============================================================================

#[cfg(test)]
#[allow(clippy::float_cmp, clippy::panic, clippy::expect_used)]
mod tests {
    use super::*;

    /// Build a minimal `MjModel` + `MjData` for testing sensor viz.
    fn test_model_data(sensor_types: &[SensorType]) -> (MjModel, MjData) {
        let mut model = sim_bridge::load_xml(
            r#"<mujoco><worldbody>
                <site name="test_site" pos="1 2 3" size="0.01"/>
                <geom name="test_geom" type="sphere" size="0.1"/>
            </worldbody></mujoco>"#,
        )
        .expect("sensor viz fixture xml");

        let mut data = mujoco::make_data(&model);
        mujoco::forward(&model, &mut data);

        let nsensor = sensor_types.len();
        let mut adr = Vec::with_capacity(nsensor);
        let mut dims = Vec::with_capacity(nsensor);
        let mut total = 0usize;
        for &stype in sensor_types {
            adr.push(i32::try_from(total).unwrap_or(0));
            let sdim = sensor_dim(stype);
            dims.push(i32::try_from(sdim).unwrap_or(1));
            total += sdim;
        }

        model.nsensor = i64::try_from(nsensor).unwrap_or(0);
        model.nsensordata = i64::try_from(total).unwrap_or(0);
        model.sensor_type = sensor_types.iter().map(|&t| t as i32).collect();
        model.sensor_adr = adr;
        model.sensor_dim = dims;
        model.sensor_objtype = vec![ObjType::Site as i32; nsensor];
        model.sensor_objid = vec![0; nsensor];
        model.sensor_reftype = vec![ObjType::Unknown as i32; nsensor];
        model.sensor_refid = vec![-1; nsensor];
        model.name_sensoradr = vec![0; nsensor];
        data.sensordata = vec![1.0; total];

        (model, data)
    }

    /// Return the expected sensor dimension for a given type.
    fn sensor_dim(stype: SensorType) -> usize {
        match stype {
            SensorType::Accelerometer
            | SensorType::Velocimeter
            | SensorType::Gyro
            | SensorType::Force
            | SensorType::Torque
            | SensorType::Magnetometer
            | SensorType::BallAngVel
            | SensorType::FramePos
            | SensorType::FrameXAxis
            | SensorType::FrameYAxis
            | SensorType::FrameZAxis
            | SensorType::FrameLinVel
            | SensorType::FrameAngVel
            | SensorType::FrameLinAcc
            | SensorType::FrameAngAcc
            | SensorType::SubtreeCom
            | SensorType::SubtreeLinVel
            | SensorType::SubtreeAngMom
            | SensorType::GeomNormal => 3,

            SensorType::BallQuat | SensorType::FrameQuat => 4,
            SensorType::GeomFromTo => 6,
            _ => 1,
        }
    }

    #[test]
    fn sensor_type_to_gizmo_all_types_no_panic() {
        let all_types = [
            SensorType::Touch,
            SensorType::Accelerometer,
            SensorType::Velocimeter,
            SensorType::Gyro,
            SensorType::Force,
            SensorType::Torque,
            SensorType::Magnetometer,
            SensorType::Rangefinder,
            SensorType::JointPos,
            SensorType::JointVel,
            SensorType::BallQuat,
            SensorType::BallAngVel,
            SensorType::TendonPos,
            SensorType::TendonVel,
            SensorType::ActuatorPos,
            SensorType::ActuatorVel,
            SensorType::ActuatorFrc,
            SensorType::JointLimitFrc,
            SensorType::TendonLimitFrc,
            SensorType::FramePos,
            SensorType::FrameQuat,
            SensorType::FrameXAxis,
            SensorType::FrameYAxis,
            SensorType::FrameZAxis,
            SensorType::FrameLinVel,
            SensorType::FrameAngVel,
            SensorType::FrameLinAcc,
            SensorType::FrameAngAcc,
            SensorType::SubtreeCom,
            SensorType::SubtreeLinVel,
            SensorType::SubtreeAngMom,
            SensorType::Clock,
            SensorType::JointActFrc,
            SensorType::TendonActFrc,
            SensorType::GeomDist,
            SensorType::GeomNormal,
            SensorType::GeomFromTo,
            SensorType::User,
            SensorType::Plugin,
        ];

        // Test each type individually to get clear failure messages
        for &stype in &all_types {
            let (model, data) = test_model_data(&[stype]);
            let value = sensor_slice(&model, &data, 0).unwrap_or(&[]).to_vec();
            let _gizmo = sensor_type_to_gizmo(&model, &data, 0, &value);
        }
    }

    #[test]
    fn local_frame_sensors_produce_rotated_arrows() {
        // 90° rotation about Z (row-major 3×3): X→Y, Y→-X
        let rot_z_90 = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];

        let (model, mut data) = test_model_data(&[SensorType::Force]);
        data.site_xmat[0..9].copy_from_slice(&rot_z_90);
        // Force sensor value: [1, 0, 0] in local frame
        data.sensordata = vec![1.0, 0.0, 0.0];

        let value = sensor_slice(&model, &data, 0).unwrap_or(&[]).to_vec();
        let gizmo = sensor_type_to_gizmo(&model, &data, 0, &value);

        match gizmo {
            SensorGizmo::Arrow { direction, .. } => {
                // Local [1,0,0] rotated by 90° about Z → world [0,1,0]
                assert!(
                    (direction.x).abs() < 1e-10,
                    "x should be ~0, got {}",
                    direction.x
                );
                assert!(
                    (direction.y - 1.0).abs() < 1e-10,
                    "y should be ~1, got {}",
                    direction.y
                );
                assert!(
                    (direction.z).abs() < 1e-10,
                    "z should be ~0, got {}",
                    direction.z
                );
            }
            other => panic!("Expected Arrow, got {other:?}"),
        }
    }

    #[test]
    fn world_frame_sensors_produce_unrotated_arrows() {
        let (model, mut data) = test_model_data(&[SensorType::FrameLinVel]);
        // reftype = Unknown means world-frame — reading should pass through unrotated
        data.sensordata = vec![1.0, 2.0, 3.0];

        let value = sensor_slice(&model, &data, 0).unwrap_or(&[]).to_vec();
        let gizmo = sensor_type_to_gizmo(&model, &data, 0, &value);

        match gizmo {
            SensorGizmo::Arrow { direction, .. } => {
                assert!((direction.x - 1.0).abs() < 1e-10);
                assert!((direction.y - 2.0).abs() < 1e-10);
                assert!((direction.z - 3.0).abs() < 1e-10);
            }
            other => panic!("Expected Arrow, got {other:?}"),
        }
    }

    #[test]
    fn model_with_multiple_sensors_populates_viz() {
        let types = [
            SensorType::Accelerometer,
            SensorType::Touch,
            SensorType::Rangefinder,
            SensorType::Force,
            SensorType::FrameLinVel,
            SensorType::JointPos,
        ];
        let (model, data) = test_model_data(&types);

        let mut entries = Vec::new();
        for sensor_id in 0..dim(model.nsensor) {
            let value = sensor_slice(&model, &data, sensor_id)
                .unwrap_or(&[])
                .to_vec();
            let gizmo = sensor_type_to_gizmo(&model, &data, sensor_id, &value);
            let sensor_type =
                SensorType::try_from(model.sensor_type[sensor_id]).unwrap_or(SensorType::User);
            entries.push(SensorVizEntry {
                sensor_id,
                name: sensor_name(&model, sensor_id)
                    .unwrap_or_default()
                    .to_owned(),
                sensor_type,
                gizmo,
                value,
            });
        }

        assert_eq!(entries.len(), 6);
        // Check gizmo types match expectations
        assert!(matches!(entries[0].gizmo, SensorGizmo::Frame { .. })); // Accelerometer
        assert!(matches!(entries[1].gizmo, SensorGizmo::Highlight { .. })); // Touch
        assert!(matches!(entries[2].gizmo, SensorGizmo::Ray { .. })); // Rangefinder
        assert!(matches!(entries[3].gizmo, SensorGizmo::Arrow { .. })); // Force
        assert!(matches!(entries[4].gizmo, SensorGizmo::Arrow { .. })); // FrameLinVel
        assert!(matches!(entries[5].gizmo, SensorGizmo::HudOnly)); // JointPos
    }

    #[test]
    fn relative_frame_sensor_rotated_by_ref() {
        // FrameLinVel with reftype = Body → reading in ref body's frame
        let (mut model, mut data) = test_model_data(&[SensorType::FrameLinVel]);
        model.sensor_reftype = vec![ObjType::Body as i32];
        model.sensor_refid = vec![0];
        // 90° rotation about Z on the ref body (row-major 3×3)
        let rot_z_90 = [0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        data.ximat[0..9].copy_from_slice(&rot_z_90);
        data.sensordata = vec![1.0, 0.0, 0.0];

        let value = sensor_slice(&model, &data, 0).unwrap_or(&[]).to_vec();
        let gizmo = sensor_type_to_gizmo(&model, &data, 0, &value);

        match gizmo {
            SensorGizmo::Arrow { direction, .. } => {
                assert!((direction.x).abs() < 1e-10);
                assert!((direction.y - 1.0).abs() < 1e-10);
                assert!((direction.z).abs() < 1e-10);
            }
            other => panic!("Expected Arrow, got {other:?}"),
        }
    }
}
