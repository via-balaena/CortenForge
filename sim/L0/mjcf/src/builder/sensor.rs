//! Sensor processing.
//!
//! Converts MJCF `<sensor>` elements into the 17 pipeline sensor arrays.
//! Handles object resolution (joint, tendon, actuator, site, body, geom)
//! and sensor type/datatype mapping.

use sim_core::types::MjSensorDataKind;
use sim_core::{
    GeomType, InterpolationType, MjJointType, MjObjectType, MjSensorDataType, MjSensorType,
};
use tracing::warn;

use std::borrow::Cow;
use std::collections::{HashMap, HashSet};

use super::ModelBuilder;
use super::limits::MAX_SAMPLES;
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::keywords;
use crate::parser::OBJECT_TYPES;
use crate::types::{EqualityKind, MjcfModel, MjcfSensor, MjcfSensorType};

impl ModelBuilder {
    /// MuJoCo 3.5.0's checks of a sensor this crate did not make before
    /// Rigid-loading PRs RL-6b, RL-7d and RL-12b, sensor by sensor, each
    /// sensor's in `mjCSensor::Compile`'s order (`user_objects.cc:7286-7632`):
    /// a negative noise ('negative noise in sensor'), a negative cutoff; of
    /// its history (`:7310-7328`), a positive phase, a phase not greater than
    /// minus a positive period, more than 2^24 samples (a negative interval
    /// and a delay with no buffer are checked as the sensor is read, where
    /// main checked them: review RW-1, RA-1); then its object: a joint
    /// position or velocity on a joint neither slide nor hinge, a ball
    /// quaternion or angular velocity on a joint not ball (`:7391-7439`; a
    /// joint actuator force's, as it is read), a joint or
    /// tendon limit force on a joint or tendon that is not limited, a geom
    /// distance, normal or segment naming a height-field geom, then a cutoff
    /// on a quaternion, or on an axis other than a geom normal's. The caller
    /// runs it after every check this crate makes before building the model,
    /// after the actuators' and before the free joint's, as MuJoCo compiles
    /// sensors after actuators.
    pub(crate) fn check_sensors(&self) -> Result<()> {
        let height_field = |kind: MjObjectType, id: usize| {
            kind == MjObjectType::Geom && self.geom_type[id] == GeomType::Hfield
        };
        for (i, &kind) in self.sensor_type.iter().enumerate() {
            let (objid, cutoff) = (self.sensor_objid[i], self.sensor_cutoff[i]);
            let (period, phase) = self.sensor_interval[i];
            let nsample = self.sensor_nsample[i];
            // A joint sensor's object is a joint (`resolve_sensor_object`).
            let joint_not = |types: &[MjJointType]| !types.contains(&self.jnt_type[objid]);
            let words: Cow<'static, str> = if self.sensor_noise[i] < 0.0 {
                "negative noise in sensor".into()
            } else if cutoff < 0.0 {
                "negative cutoff in sensor".into()
            } else if phase > 0.0 {
                "positive phase in sensor".into()
            } else if period > 0.0 && phase <= -period {
                "phase must be greater than -period in sensor".into()
            } else if nsample > MAX_SAMPLES {
                format!("at most 2^24 samples in sensor history buffer, got {nsample}").into()
            } else if matches!(kind, MjSensorType::JointPos | MjSensorType::JointVel)
                && joint_not(&[MjJointType::Slide, MjJointType::Hinge])
            {
                "joint must be slide or hinge in sensor".into()
            } else if matches!(kind, MjSensorType::BallQuat | MjSensorType::BallAngVel)
                && joint_not(&[MjJointType::Ball])
            {
                "joint must be ball in sensor".into()
            } else if kind == MjSensorType::JointLimitFrc && !self.jnt_limited[objid] {
                "joint must be limited in sensor".into()
            } else if kind == MjSensorType::TendonLimitFrc && !self.tendon_limited[objid] {
                "tendon must be limited in sensor".into()
            } else if matches!(
                kind,
                MjSensorType::GeomDist | MjSensorType::GeomNormal | MjSensorType::GeomFromTo
            ) && (height_field(self.sensor_objtype[i], objid)
                || height_field(self.sensor_reftype[i], self.sensor_refid[i]))
            {
                "height fields are not supported in geom distance sensors".into()
            } else if cutoff > 0.0
                && (kind.data_kind() == MjSensorDataKind::Quaternion
                    || (kind.data_kind() == MjSensorDataKind::Axis
                        && kind != MjSensorType::GeomNormal))
            {
                "cutoff applied to axis or quaternion datatype in sensor".into()
            } else {
                continue;
            };
            return Err(MjcfError::invalid_model(words).at(Location::nth(
                ElementKind::Sensor,
                self.sensor_name_list[i].as_deref(),
                i,
            )));
        }
        Ok(())
    }

    /// Process sensor definitions from MJCF.
    ///
    /// Converts `MjcfSensor` objects into the 17 pipeline sensor arrays.
    /// Must be called AFTER all bodies, joints, tendons, and actuators are processed
    /// (requires name→id lookups for object resolution).
    pub(crate) fn process_sensors(&mut self, sensors: &[MjcfSensor]) -> Result<()> {
        let mut adr = 0usize;
        for (i, mjcf_sensor) in sensors.iter().enumerate() {
            self.process_sensor(mjcf_sensor, &mut adr).map_err(|e| {
                e.with_location_if_unknown(Location::nth(
                    ElementKind::Sensor,
                    Some(&mjcf_sensor.name),
                    i,
                ))
            })?;
        }
        self.nsensor = self.sensor_type.len();
        self.nsensordata = adr;
        Ok(())
    }

    /// One sensor's entries, its data at `adr`, which it advances by its size.
    fn process_sensor(&mut self, mjcf_sensor: &MjcfSensor, adr: &mut usize) -> Result<()> {
        let Some(sensor_type) = convert_sensor_type(mjcf_sensor.sensor_type) else {
            // Unknown sensor type — skip with log
            warn!(
                "Skipping unsupported sensor type '{:?}' (sensor '{}')",
                mjcf_sensor.sensor_type, mjcf_sensor.name,
            );
            return Ok(());
        };
        if sensor_type == MjSensorType::User {
            user_sensor_read_checks(
                mjcf_sensor.objtype.as_deref(),
                mjcf_sensor.objname.as_deref(),
                mjcf_sensor.dim,
                mjcf_sensor.needstage.as_deref(),
                mjcf_sensor.datatype.as_deref(),
            )?;
        }

        // Dual-object sensors (GeomDist/Normal/FromTo) use geom1/body1 + geom2/body2
        // instead of the standard objname/refname resolution path.
        let (objtype, objid, reftype, refid) = if matches!(
            sensor_type,
            MjSensorType::GeomDist | MjSensorType::GeomNormal | MjSensorType::GeomFromTo
        ) {
            let (ot, oi) = self.resolve_dual_object_side(
                mjcf_sensor.geom1.as_deref(),
                mjcf_sensor.body1.as_deref(),
                "1",
            )?;
            let (rt, ri) = self.resolve_dual_object_side(
                mjcf_sensor.geom2.as_deref(),
                mjcf_sensor.body2.as_deref(),
                "2",
            )?;
            // Self-distance rejection: same geom on both sides
            if ot == MjObjectType::Geom && rt == MjObjectType::Geom && oi == ri {
                return Err(MjcfError::invalid_model(
                    "distance sensor: 1st body/geom must be different from 2nd body/geom",
                ));
            }
            if ot == MjObjectType::Body && rt == MjObjectType::Body && oi == ri {
                return Err(MjcfError::invalid_model(
                    "distance sensor: 1st body/geom must be different from 2nd body/geom",
                ));
            }
            (ot, oi, rt, ri)
        } else {
            let (ot, oi) = self.resolve_sensor_object(
                sensor_type,
                mjcf_sensor.objname.as_deref(),
                mjcf_sensor.objtype.as_deref(),
            )?;
            let (rt, ri) = self.resolve_reference_object(
                mjcf_sensor.reftype.as_deref(),
                mjcf_sensor.refname.as_deref(),
            )?;
            (ot, oi, rt, ri)
        };
        // A user sensor's object is resolved before its dimension is checked,
        // as MuJoCo's `mjCSensor::Compile` orders them.
        let (dim, datatype) = if sensor_type == MjSensorType::User {
            user_sensor_layout(mjcf_sensor)?
        } else {
            (sensor_type.dim(), sensor_datatype(sensor_type))
        };

        // Parse interp keyword → InterpolationType (mirrors actuator.rs)
        let interp = match &mjcf_sensor.interp {
            Some(s) => keywords::interp(s)
                .ok_or_else(|| MjcfError::invalid_keyword("sensor", "interp", s))?,
            None => InterpolationType::Zoh,
        };

        // Its history as written. A negative interval, then a delay with no
        // buffer, MuJoCo's checks (`user_objects.cc:7305-7323`), made as the
        // sensor is read, where main made them: a later element's fault is met
        // after them, as MuJoCo compiles each sensor whole before the next
        // (review RW-1, RA-1); `check_sensors` makes the ones added since.
        let nsample = mjcf_sensor.nsample.unwrap_or(0);
        let delay = mjcf_sensor.delay.unwrap_or(0.0);
        let interval = mjcf_sensor.interval.unwrap_or((0.0, 0.0));
        if interval.0 < 0.0 {
            return Err(MjcfError::invalid_value(
                "sensor",
                "interval",
                "negative interval in sensor",
            ));
        }
        if delay > 0.0 && nsample <= 0 {
            return Err(MjcfError::invalid_value(
                "sensor",
                "delay",
                "setting delay > 0 without a history buffer",
            ));
        }

        self.sensor_type.push(sensor_type);
        self.sensor_datatype.push(datatype);
        self.sensor_objtype.push(objtype);
        self.sensor_objid.push(objid);
        self.sensor_reftype.push(reftype);
        self.sensor_refid.push(refid);
        self.sensor_adr.push(*adr);
        self.sensor_dim.push(dim);
        self.sensor_noise.push(mjcf_sensor.noise.unwrap_or(0.0));
        self.sensor_cutoff.push(mjcf_sensor.cutoff.unwrap_or(0.0));
        let sensor_id = self.sensor_name_list.len();
        self.sensor_name_list.push(if mjcf_sensor.name.is_empty() {
            None
        } else {
            self.sensor_name_to_id
                .insert(mjcf_sensor.name.clone(), sensor_id);
            Some(mjcf_sensor.name.clone())
        });
        self.sensor_nsample.push(nsample);
        self.sensor_interp.push(interp);
        self.sensor_delay.push(delay);
        self.sensor_interval.push(interval);
        self.sensor_user_raw.push(mjcf_sensor.user.clone());

        *adr += dim;
        Ok(())
    }

    /// A user sensor's object, as MuJoCo 3.5.0's `ResolveReferences` takes
    /// it (measured): none when neither `objtype` nor `objname` is written
    /// (`user_sensor_read_checks` refuses one without the other); else the
    /// object of that name of one of `mju_str2Type`'s types. An empty name
    /// and a dof, which MuJoCo keeps no names of, are refused with its
    /// messages. A type sim-core keeps no object of is not supported
    /// (D-USER-SENSOR), whether or not the name exists; a word that is no
    /// type, which MuJoCo leaves an unknown object with no id, is refused
    /// (D-USER-SENSOR-OBJTYPE).
    fn resolve_user_object(
        &self,
        objtype: Option<&str>,
        objname: Option<&str>,
    ) -> Result<(MjObjectType, usize)> {
        let (Some(objtype), Some(name)) = (objtype, objname) else {
            return Ok((MjObjectType::None, usize::MAX));
        };
        let refuse = |reason: String| MjcfError::invalid_value("user", "objname", reason);
        let (kind, names, object) = match objtype {
            "body" => (ElementKind::Body, &self.body_name_to_id, MjObjectType::Body),
            "xbody" => (
                ElementKind::Body,
                &self.body_name_to_id,
                MjObjectType::XBody,
            ),
            "joint" => (
                ElementKind::Joint,
                &self.joint_name_to_id,
                MjObjectType::Joint,
            ),
            "geom" => (ElementKind::Geom, &self.geom_name_to_id, MjObjectType::Geom),
            "site" => (ElementKind::Site, &self.site_name_to_id, MjObjectType::Site),
            "tendon" => (
                ElementKind::Tendon,
                &self.tendon_name_to_id,
                MjObjectType::Tendon,
            ),
            "actuator" => (
                ElementKind::Actuator,
                &self.actuator_name_to_id,
                MjObjectType::Actuator,
            ),
            // MuJoCo finds no object of a dof by name (`user_model.cc:854-877`).
            "dof" => {
                return Err(refuse(format!(
                    "unrecognized name '{name}' of sensorized object"
                )));
            }
            "camera" | "light" | "flex" | "mesh" | "skin" | "hfield" | "texture" | "material"
            | "pair" | "exclude" | "equality" | "sensor" | "numeric" | "text" | "tuple" | "key"
            | "plugin" => {
                return Err(MjcfError::unsupported(format!(
                    "a user sensor on a {objtype}"
                )));
            }
            other => return Err(MjcfError::invalid_keyword("user", "objtype", other)),
        };
        if name.is_empty() {
            return Err(refuse("missing name of sensorized object in sensor".into()));
        }
        let id = *names
            .get(name)
            .ok_or_else(|| MjcfError::undefined(kind, name))?;
        Ok((object, id))
    }

    /// Returns (MjObjectType, objid) for a given sensor type and MJCF objname.
    ///
    /// `objtype_str` is the explicit `objtype` attribute from MJCF. Frame and
    /// user sensors honor it, and a rangefinder the parser gives `camera`
    /// for its camera; any other kind ignores it (a document cannot give one:
    /// the schema check refuses it).
    fn resolve_sensor_object(
        &mut self,
        sensor_type: MjSensorType,
        objname: Option<&str>,
        objtype_str: Option<&str>,
    ) -> Result<(MjObjectType, usize)> {
        if sensor_type == MjSensorType::User {
            return self.resolve_user_object(objtype_str, objname);
        }
        // A clock has no object reference
        if sensor_type == MjSensorType::Clock {
            return Ok((MjObjectType::None, usize::MAX));
        }

        let name = objname.ok_or_else(|| MjcfError::missing_attribute("sensor", "objname"))?;
        // MuJoCo's compiler refuses an empty name of a type it knows before
        // it refuses a name it does not find (`user_objects.cc:7097-7101`);
        // another type is refused as one (`invalid_keyword` below).
        if name.is_empty() && objtype_str.is_none_or(|t| OBJECT_TYPES.contains(&t)) {
            return Err(MjcfError::invalid_model(
                "missing name of sensorized object in sensor",
            ));
        }

        match sensor_type {
            // Joint sensors: objname is a joint name
            MjSensorType::JointPos
            | MjSensorType::JointVel
            | MjSensorType::BallQuat
            | MjSensorType::BallAngVel
            | MjSensorType::JointLimitFrc => {
                let id = *self
                    .joint_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Joint, name))?;
                Ok((MjObjectType::Joint, id))
            }

            // Tendon sensors: objname is a tendon name
            MjSensorType::TendonPos
            | MjSensorType::TendonVel
            | MjSensorType::TendonLimitFrc
            | MjSensorType::TendonActuatorFrc => {
                let id = *self
                    .tendon_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Tendon, name))?;
                Ok((MjObjectType::Tendon, id))
            }

            // Actuator sensors: objname is an actuator name
            MjSensorType::ActuatorPos | MjSensorType::ActuatorVel | MjSensorType::ActuatorFrc => {
                let id = *self
                    .actuator_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Actuator, name))?;
                Ok((MjObjectType::Actuator, id))
            }

            // A rangefinder on a camera, which MuJoCo makes a depth image of
            // the camera's pixels (`engine_sensor.c:483-549`): sim-core keeps
            // no camera (D-CAMERA). A camera the model does not hold is
            // MuJoCo's fault; one it holds is refused after the keyframes
            // ([`Self::camera_sensor_fault`]), the sensor built meanwhile on
            // the world body.
            MjSensorType::Rangefinder if objtype_str == Some("camera") => {
                if !self.camera_names.contains(name) {
                    return Err(MjcfError::invalid_model(format!(
                        "unrecognized name '{name}' of sensorized object"
                    )));
                }
                self.camera_sensor_fault.get_or_insert_with(|| {
                    MjcfError::unsupported(
                        "a rangefinder on a camera (registry D-RANGEFINDER-CAMERA)",
                    )
                });
                Ok((MjObjectType::XBody, 0))
            }

            // Site-attached sensors: objname is a site name
            MjSensorType::Accelerometer
            | MjSensorType::Velocimeter
            | MjSensorType::Gyro
            | MjSensorType::Force
            | MjSensorType::Torque
            | MjSensorType::Magnetometer
            | MjSensorType::Rangefinder => {
                let id = *self
                    .site_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Site, name))?;
                Ok((MjObjectType::Site, id))
            }

            // Touch: always site-based (MuJoCo: sensor_objtype = mjOBJ_SITE).
            MjSensorType::Touch => {
                let site_id = *self
                    .site_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Site, name))?;
                // MuJoCo 3.5.0 compiles a touch sensor on a site of type sdf and
                // can stop on it with a fatal error while running
                // (`mju_rayGeom`, measured): refused here (`D-SITE-SDF-TOUCH`).
                if self.site_type.get(site_id) == Some(&GeomType::Sdf) {
                    return Err(MjcfError::invalid_value(
                        "touch",
                        "site",
                        "a touch sensor's site of type sdf, which MuJoCo 3.5.0 can stop on while running",
                    ));
                }
                Ok((MjObjectType::Site, site_id))
            }

            // Frame sensors: use explicit objtype if provided, else infer from name
            MjSensorType::FramePos
            | MjSensorType::FrameQuat
            | MjSensorType::FrameXAxis
            | MjSensorType::FrameYAxis
            | MjSensorType::FrameZAxis
            | MjSensorType::FrameLinVel
            | MjSensorType::FrameAngVel
            | MjSensorType::FrameLinAcc
            | MjSensorType::FrameAngAcc => {
                if let Some(ot) = objtype_str {
                    // Explicit objtype attribute — dispatch directly
                    match ot {
                        "site" => {
                            let id = *self
                                .site_name_to_id
                                .get(name)
                                .ok_or_else(|| MjcfError::undefined(ElementKind::Site, name))?;
                            Ok((MjObjectType::Site, id))
                        }
                        "body" => {
                            let id = *self
                                .body_name_to_id
                                .get(name)
                                .ok_or_else(|| MjcfError::undefined(ElementKind::Body, name))?;
                            Ok((MjObjectType::Body, id))
                        }
                        "xbody" => {
                            let id = *self
                                .body_name_to_id
                                .get(name)
                                .ok_or_else(|| MjcfError::undefined(ElementKind::Body, name))?;
                            Ok((MjObjectType::XBody, id))
                        }
                        "geom" => {
                            let id = *self
                                .geom_name_to_id
                                .get(name)
                                .ok_or_else(|| MjcfError::undefined(ElementKind::Geom, name))?;
                            Ok((MjObjectType::Geom, id))
                        }
                        // sim-core keeps no camera (D-CAMERA), whose pose
                        // MuJoCo's frame sensors read (`engine_sensor.c:112-114`):
                        // a camera the model does not hold is MuJoCo's
                        // fault, one it holds is refused after the keyframes
                        // ([`Self::camera_sensor_fault`]), the sensor built
                        // meanwhile on the world body, never on another
                        // object of the camera's name.
                        "camera" => {
                            if !self.camera_names.contains(name) {
                                return Err(MjcfError::invalid_model(format!(
                                    "unrecognized name '{name}' of sensorized object"
                                )));
                            }
                            self.camera_sensor_fault.get_or_insert_with(|| {
                                MjcfError::unsupported(
                                    "a frame sensor of a camera (registry D-FRAME-SENSOR-CAMERA)",
                                )
                            });
                            Ok((MjObjectType::XBody, 0))
                        }
                        other => Err(MjcfError::invalid_keyword("sensor", "objtype", other)),
                    }
                } else {
                    // No explicit objtype — infer from name lookup
                    // Priority: site → body (as XBody) → geom
                    self.resolve_frame_sensor_by_name(name)
                }
            }

            // JointActuatorFrc: objname is a joint name, slide or hinge, as
            // main checked it here (MuJoCo's words, `user_objects.cc:7391-7402`)
            MjSensorType::JointActuatorFrc => {
                let id = *self
                    .joint_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Joint, name))?;
                if !matches!(self.jnt_type[id], MjJointType::Hinge | MjJointType::Slide) {
                    return Err(MjcfError::invalid_model(
                        "joint must be slide or hinge in sensor",
                    ));
                }
                Ok((MjObjectType::Joint, id))
            }

            // Subtree sensors: objname is a body name
            MjSensorType::SubtreeCom
            | MjSensorType::SubtreeLinVel
            | MjSensorType::SubtreeAngMom => {
                let id = *self
                    .body_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Body, name))?;
                Ok((MjObjectType::Body, id))
            }

            // GeomDist/GeomNormal/GeomFromTo handled in process_sensors() via
            // resolve_dual_object_side() — they never reach resolve_sensor_object().
            MjSensorType::GeomDist | MjSensorType::GeomNormal | MjSensorType::GeomFromTo => {
                unreachable!("geom distance sensors use dual-object resolution")
            }

            // Clock, User, and Plugin handled above (early return)
            MjSensorType::Clock | MjSensorType::User | MjSensorType::Plugin => unreachable!(),
        }
    }

    /// A frame sensor's object found by its `objname` alone, as this crate
    /// reads a frame sensor written with no `objtype` (registry
    /// D-FRAME-SENSOR-OBJTYPE; MuJoCo 3.5.0 requires one): a site of the name,
    /// then a body (its xbody, the body's frame), then a geom.
    fn resolve_frame_sensor_by_name(&self, name: &str) -> Result<(MjObjectType, usize)> {
        if let Some(&id) = self.site_name_to_id.get(name) {
            Ok((MjObjectType::Site, id))
        } else if let Some(&id) = self.body_name_to_id.get(name) {
            Ok((MjObjectType::XBody, id))
        } else if let Some(&id) = self.geom_name_to_id.get(name) {
            Ok((MjObjectType::Geom, id))
        } else {
            Err(MjcfError::invalid_value(
                "sensor",
                "objname",
                format!("unknown object '{name}'"),
            ))
        }
    }

    /// Resolve one side of a dual-object sensor (geom1/body1 or geom2/body2).
    ///
    /// Exactly one of geom_name or body_name must be Some (validated by parser).
    /// Returns (MjObjectType::Geom, id) or (MjObjectType::Body, id).
    fn resolve_dual_object_side(
        &self,
        geom_name: Option<&str>,
        body_name: Option<&str>,
        side: &str,
    ) -> Result<(MjObjectType, usize)> {
        // An empty name, refused before a name not found, as any sensor's is
        // (`user_objects.cc:7097-7130`): the first side is its object, the
        // second its reference frame.
        if geom_name.xor(body_name).is_some_and(str::is_empty) {
            return Err(MjcfError::invalid_model(if side == "1" {
                "missing name of sensorized object in sensor"
            } else {
                "missing name of reference frame object in sensor"
            }));
        }
        match (geom_name, body_name) {
            (Some(name), None) => {
                let id = *self
                    .geom_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Geom, name))?;
                Ok((MjObjectType::Geom, id))
            }
            (None, Some(name)) => {
                let id = *self
                    .body_name_to_id
                    .get(name)
                    .ok_or_else(|| MjcfError::undefined(ElementKind::Body, name))?;
                Ok((MjObjectType::Body, id))
            }
            _ => Err(MjcfError::invalid_model(format!(
                "distance sensor: exactly one of (geom{side}, body{side}) must be specified"
            ))),
        }
    }

    /// Resolve reftype/refname to (MjObjectType, refid).
    ///
    /// Resolution rules: both absent → (None, `usize::MAX`), MuJoCo's -1, no
    /// transform; a `reftype`
    /// with no `refname` — a document's refused earlier, as MuJoCo 3.5.0's
    /// reader refuses it ([`sensor_read_fault`]), a model built in code's
    /// refused here: of a type MuJoCo knows as its compiler refuses it, of
    /// one it does not, which its spec cannot hold, as its reader does
    /// (ledger L505); a `refname` with no
    /// `reftype` refused, as MuJoCo's reader refuses it; both present →
    /// dispatch on the `reftype`, look up the `refname`. An unknown `reftype`
    /// MuJoCo loads and drops the reference with (`mju_str2Type`'s unknown
    /// type: `sensor_reftype` 0, `sensor_refid` −1, measured RL-12c2): kept as
    /// [`Self::reftype_fault`] and refused after every refusal MuJoCo makes
    /// (`D-SENSOR-UNKNOWN-REFTYPE`, stricter), the sensor built meanwhile with
    /// no reference.
    fn resolve_reference_object(
        &mut self,
        reftype_str: Option<&str>,
        refname: Option<&str>,
    ) -> Result<(MjObjectType, usize)> {
        let Some(name) = refname else {
            // As MuJoCo's compiler refuses a missing name (`user_objects.cc:
            // 7126-7130`).
            if reftype_str.is_some_and(|t| OBJECT_TYPES.contains(&t)) {
                return Err(MjcfError::invalid_model(
                    "missing name of reference frame object in sensor",
                ));
            }
            if reftype_str.is_some() {
                return Err(MjcfError::missing_attribute("sensor", "refname"));
            }
            return Ok((MjObjectType::None, usize::MAX));
        };
        // As an object's (`user_objects.cc:7126-7130`).
        if name.is_empty() && reftype_str.is_some_and(|t| OBJECT_TYPES.contains(&t)) {
            return Err(MjcfError::invalid_model(
                "missing name of reference frame object in sensor",
            ));
        }

        match reftype_str {
            Some("site") => {
                let id = *self
                    .site_name_to_id
                    .get(name)
                    .ok_or_else(|| unrecognized(name))?;
                Ok((MjObjectType::Site, id))
            }
            Some("body") => {
                let id = *self
                    .body_name_to_id
                    .get(name)
                    .ok_or_else(|| unrecognized(name))?;
                Ok((MjObjectType::Body, id))
            }
            Some("xbody") => {
                let id = *self
                    .body_name_to_id
                    .get(name)
                    .ok_or_else(|| unrecognized(name))?;
                Ok((MjObjectType::XBody, id))
            }
            Some("geom") => {
                let id = *self
                    .geom_name_to_id
                    .get(name)
                    .ok_or_else(|| unrecognized(name))?;
                Ok((MjObjectType::Geom, id))
            }
            // As a frame sensor of a camera is: MuJoCo's fault where the
            // model holds no such camera, else refused after the keyframes,
            // not dropped (`engine_sensor.c:138-140`; D-FRAME-SENSOR-CAMERA).
            Some("camera") => {
                if !self.camera_names.contains(name) {
                    return Err(MjcfError::invalid_model(format!(
                        "unrecognized name '{name}' of object"
                    )));
                }
                self.camera_sensor_fault.get_or_insert_with(|| {
                    MjcfError::unsupported(
                        "a frame sensor in a camera's frame (registry D-FRAME-SENSOR-CAMERA)",
                    )
                });
                Ok((MjObjectType::None, usize::MAX))
            }
            // A type MuJoCo knows that is not a frame's: its compiler looks the
            // name up among that type's objects, then refuses the type
            // (`user_objects.cc:7131-7150`). A dof has no name.
            Some(kind) if OBJECT_TYPES.contains(&kind) => {
                let found = match kind {
                    "mesh" => self.mesh_name_to_id.contains_key(name),
                    "hfield" => self.hfield_name_to_id.contains_key(name),
                    _ => self
                        .reference_names
                        .get(kind)
                        .is_some_and(|names| names.contains(name)),
                };
                Err(if found {
                    MjcfError::invalid_model(
                        "reference frame object must be (x)body, geom, site or camera in sensor",
                    )
                } else {
                    unrecognized(name)
                })
            }
            Some(other) => {
                self.reftype_fault.get_or_insert_with(|| {
                    MjcfError::invalid_value(
                        "sensor",
                        "reftype",
                        format!(
                            "unknown reftype \"{other}\", which MuJoCo 3.5.0 drops with its \
                             reference (registry D-SENSOR-UNKNOWN-REFTYPE)"
                        ),
                    )
                });
                Ok((MjObjectType::None, usize::MAX))
            }
            // As MuJoCo's reader refuses it (`xml_native_reader.cc:4213-4214`).
            None => Err(MjcfError::invalid_value(
                "sensor",
                "refname",
                format!("refname '{name}' given but reftype is missing"),
            )),
        }
    }
}

/// Four of the faults MuJoCo 3.5.0's reader meets reading a sensor's
/// objects, before its compiler checks anything: a sensor naming no object,
/// a distance, normal or fromto sensor whose side names other than one of a
/// geom and a body (`xml_native_reader.cc:4318-4329`), a `reftype` without a
/// `refname` (`:4210-4212`, whatever the type) and a `refname` without a
/// `reftype` (`:4213-4214`). In the words and at the place
/// [`ModelBuilder::process_sensors`] gives each as it resolves the names, but
/// the `reftype` without a `refname`, which it refuses in MuJoCo's compiler's
/// words ("missing name of reference frame object in sensor") for a type
/// MuJoCo knows. A read document's is named right after the front end
/// (`model_from_mjcf_unwrapped`); a model built in code's as its sensors are
/// built.
pub fn sensor_read_fault(sensor: &MjcfSensor) -> Option<MjcfError> {
    let kind = convert_sensor_type(sensor.sensor_type)?;
    if matches!(
        kind,
        MjSensorType::GeomDist | MjSensorType::GeomNormal | MjSensorType::GeomFromTo
    ) {
        return [
            (&sensor.geom1, &sensor.body1, "1"),
            (&sensor.geom2, &sensor.body2, "2"),
        ]
        .into_iter()
        .find(|(geom, body, _)| geom.is_some() == body.is_some())
        .map(|(_, _, side)| {
            MjcfError::invalid_model(format!(
                "distance sensor: exactly one of (geom{side}, body{side}) must be specified"
            ))
        });
    }
    // A rangefinder's site or camera the parser checks as MuJoCo's reader
    // does (`xml_native_reader.cc:4097-4101`).
    let objectless = [
        MjSensorType::User,
        MjSensorType::Clock,
        MjSensorType::Rangefinder,
    ];
    if !objectless.contains(&kind) && sensor.objname.is_none() {
        return Some(MjcfError::missing_attribute("sensor", "objname"));
    }
    match (&sensor.refname, &sensor.reftype) {
        (None, Some(_)) => Some(MjcfError::missing_attribute("sensor", "refname")),
        (Some(name), None) => Some(MjcfError::invalid_value(
            "sensor",
            "refname",
            format!("refname '{name}' given but reftype is missing"),
        )),
        _ => None,
    }
}

/// The names of `model`'s objects of each type MuJoCo 3.5.0 knows that is
/// not a frame's and has a name (`OBJECT_TYPES` but the body, xbody, geom,
/// site and camera; a dof has none, and a mesh's and a height field's the
/// builder keeps, with those their files give): the joints and lights of the
/// tree, the flexes, skins, textures, materials, contact pairs, exclusions,
/// equalities, tendons, actuators, sensors, numerics, texts, tuples,
/// keyframes and plugin instances. A frame sensor's `refname` is looked up
/// in its `reftype`'s, as MuJoCo's compiler looks it up.
pub fn reference_names(model: &MjcfModel) -> HashMap<&'static str, HashSet<String>> {
    let mut names: HashMap<&'static str, HashSet<String>> = HashMap::new();
    let mut add = |kind: &'static str, name: &str| {
        if !name.is_empty() {
            names.entry(kind).or_default().insert(name.to_owned());
        }
    };
    let mut bodies = vec![&model.worldbody];
    while let Some(body) = bodies.pop() {
        for joint in &body.joints {
            add("joint", &joint.name);
        }
        for light in &body.lights {
            add("light", &light.name);
        }
        bodies.extend(&body.children);
    }
    for flex in &model.flex {
        add("flex", &flex.name);
    }
    for skin in &model.skins {
        add("skin", &skin.name);
    }
    for texture in &model.textures {
        add("texture", &texture.name);
    }
    for material in &model.materials {
        add("material", &material.name);
    }
    for pair in &model.contact.pairs {
        add("pair", pair.name.as_deref().unwrap_or(""));
    }
    for exclude in &model.contact.excludes {
        add("exclude", exclude.name.as_deref().unwrap_or(""));
    }
    let equality = &model.equality;
    for &(kind, idx) in &equality.order {
        let name = match kind {
            EqualityKind::Connect => equality.connects[idx].name.as_deref(),
            EqualityKind::Weld => equality.welds[idx].name.as_deref(),
            EqualityKind::Joint => equality.joints[idx].name.as_deref(),
            EqualityKind::Distance => equality.distances[idx].name.as_deref(),
            EqualityKind::Tendon => equality.tendons[idx].name.as_deref(),
            EqualityKind::Flex => equality.flexes[idx].name.as_deref(),
        };
        add("equality", name.unwrap_or(""));
    }
    for tendon in &model.tendons {
        add("tendon", &tendon.name);
    }
    for actuator in &model.actuators {
        add("actuator", &actuator.name);
    }
    for sensor in &model.sensors {
        add("sensor", &sensor.name);
    }
    for numeric in &model.numerics {
        add("numeric", &numeric.name);
    }
    for text in &model.texts {
        add("text", &text.name);
    }
    for tuple in &model.tuples {
        add("tuple", &tuple.name);
    }
    for key in &model.keyframes {
        add("key", &key.name);
    }
    for plugin in model.extensions.iter().flat_map(|e| &e.plugins) {
        for instance in &plugin.instances {
            add("plugin", &instance.name);
        }
    }
    names
}

/// A reference frame object's name the model holds no such object of, in
/// MuJoCo 3.5.0's words (as for a camera's, above).
fn unrecognized(name: &str) -> MjcfError {
    MjcfError::invalid_model(format!("unrecognized name '{name}' of object"))
}

/// Map `MjcfSensorType` to pipeline `MjSensorType`.
/// All standard sensor types are mapped; returns `Some(...)` for every variant.
fn convert_sensor_type(mjcf: MjcfSensorType) -> Option<MjSensorType> {
    match mjcf {
        MjcfSensorType::Jointpos => Some(MjSensorType::JointPos),
        MjcfSensorType::Jointvel => Some(MjSensorType::JointVel),
        MjcfSensorType::Ballquat => Some(MjSensorType::BallQuat),
        MjcfSensorType::Ballangvel => Some(MjSensorType::BallAngVel),
        MjcfSensorType::Tendonpos => Some(MjSensorType::TendonPos),
        MjcfSensorType::Tendonvel => Some(MjSensorType::TendonVel),
        MjcfSensorType::Actuatorpos => Some(MjSensorType::ActuatorPos),
        MjcfSensorType::Actuatorvel => Some(MjSensorType::ActuatorVel),
        MjcfSensorType::Actuatorfrc => Some(MjSensorType::ActuatorFrc),
        MjcfSensorType::Framepos => Some(MjSensorType::FramePos),
        MjcfSensorType::Framequat => Some(MjSensorType::FrameQuat),
        MjcfSensorType::Framexaxis => Some(MjSensorType::FrameXAxis),
        MjcfSensorType::Frameyaxis => Some(MjSensorType::FrameYAxis),
        MjcfSensorType::Framezaxis => Some(MjSensorType::FrameZAxis),
        MjcfSensorType::Framelinvel => Some(MjSensorType::FrameLinVel),
        MjcfSensorType::Frameangvel => Some(MjSensorType::FrameAngVel),
        MjcfSensorType::Framelinacc => Some(MjSensorType::FrameLinAcc),
        MjcfSensorType::Frameangacc => Some(MjSensorType::FrameAngAcc),
        MjcfSensorType::Touch => Some(MjSensorType::Touch),
        MjcfSensorType::Force => Some(MjSensorType::Force),
        MjcfSensorType::Torque => Some(MjSensorType::Torque),
        MjcfSensorType::Accelerometer => Some(MjSensorType::Accelerometer),
        MjcfSensorType::Gyro => Some(MjSensorType::Gyro),
        MjcfSensorType::Velocimeter => Some(MjSensorType::Velocimeter),
        MjcfSensorType::Magnetometer => Some(MjSensorType::Magnetometer),
        MjcfSensorType::Rangefinder => Some(MjSensorType::Rangefinder),
        MjcfSensorType::Subtreecom => Some(MjSensorType::SubtreeCom),
        MjcfSensorType::Subtreelinvel => Some(MjSensorType::SubtreeLinVel),
        MjcfSensorType::Subtreeangmom => Some(MjSensorType::SubtreeAngMom),
        MjcfSensorType::User => Some(MjSensorType::User),
        MjcfSensorType::Jointlimitfrc => Some(MjSensorType::JointLimitFrc),
        MjcfSensorType::Tendonlimitfrc => Some(MjSensorType::TendonLimitFrc),
        MjcfSensorType::Clock => Some(MjSensorType::Clock),
        MjcfSensorType::Jointactuatorfrc => Some(MjSensorType::JointActuatorFrc),
        MjcfSensorType::Tendonactuatorfrc => Some(MjSensorType::TendonActuatorFrc),
        MjcfSensorType::Distance => Some(MjSensorType::GeomDist),
        MjcfSensorType::Normal => Some(MjSensorType::GeomNormal),
        MjcfSensorType::Fromto => Some(MjSensorType::GeomFromTo),
    }
}

/// A user sensor's attributes checked as MuJoCo 3.5.0's reader checks them,
/// in its order (`xml_native_reader.cc:4419-4438`, measured): `objtype` and
/// `objname` written together, `dim` written, then the `needstage` and
/// `datatype` words (`stage_map`, `datatype_map`). The parser checks a parsed
/// sensor, the build one built in code.
pub fn user_sensor_read_checks(
    objtype: Option<&str>,
    objname: Option<&str>,
    dim: Option<i32>,
    needstage: Option<&str>,
    datatype: Option<&str>,
) -> Result<()> {
    match (objtype, objname) {
        (Some(t), None) => {
            return Err(MjcfError::invalid_value(
                "user",
                "objtype",
                format!("objtype '{t}' given but objname is missing"),
            ));
        }
        (None, Some(n)) => {
            return Err(MjcfError::invalid_value(
                "user",
                "objname",
                format!("objname '{n}' given but objtype is missing"),
            ));
        }
        _ => {}
    }
    if dim.is_none() {
        return Err(MjcfError::missing_attribute("user", "dim"));
    }
    if let Some(word) = needstage.filter(|w| keywords::sensor_stage(w).is_none()) {
        return Err(MjcfError::invalid_keyword("user", "needstage", word));
    }
    if let Some(word) = datatype.filter(|w| keywords::sensor_data_kind(w).is_none()) {
        return Err(MjcfError::invalid_keyword("user", "datatype", word));
    }
    Ok(())
}

/// A user sensor's number of values and its stage, its object resolved, as
/// MuJoCo 3.5.0's `mjCSensor::Compile` checks them in its order (measured):
/// `dim` not negative, 0 included; an `axis` of 3 values and a `quaternion`
/// of 4 (`user_objects.cc:7582-7590`); `needstage` `pos`, `vel` or `acc`
/// (the default). Then what sim-core cannot make is not supported
/// (D-USER-SENSOR): a `needstage` of `none`, which it has no stage for, and
/// a `datatype` other than `real`, which it does not keep per sensor.
fn user_sensor_layout(sensor: &MjcfSensor) -> Result<(usize, MjSensorDataType)> {
    let dim = sensor
        .dim
        .ok_or_else(|| MjcfError::missing_attribute("user", "dim"))?;
    let dim = usize::try_from(dim).map_err(|_| {
        MjcfError::invalid_value("user", "dim", "sensor dim must be non-negative in sensor")
    })?;
    let kind = sensor.datatype.as_deref().unwrap_or("real");
    for (word, needs, name) in [("axis", 3, "AXIS"), ("quaternion", 4, "QUATERNION")] {
        if kind == word && dim != needs {
            return Err(MjcfError::invalid_value(
                "user",
                "dim",
                format!("datatype {name} requires dim={needs} in sensor"),
            ));
        }
    }
    let stage = match sensor.needstage.as_deref().unwrap_or("acc") {
        "pos" => MjSensorDataType::Position,
        "vel" => MjSensorDataType::Velocity,
        "acc" => MjSensorDataType::Acceleration,
        "none" => {
            return Err(MjcfError::unsupported("a user sensor's needstage \"none\""));
        }
        other => return Err(MjcfError::invalid_keyword("user", "needstage", other)),
    };
    match kind {
        "real" => {}
        "positive" | "axis" | "quaternion" => {
            return Err(MjcfError::unsupported(format!(
                "a user sensor's datatype \"{kind}\""
            )));
        }
        other => return Err(MjcfError::invalid_keyword("user", "datatype", other)),
    }
    Ok((dim, stage))
}

/// Determine which evaluation stage processes a given sensor type.
fn sensor_datatype(t: MjSensorType) -> MjSensorDataType {
    match t {
        // Position stage (evaluated in mj_sensor_pos, after FK)
        MjSensorType::JointPos
        | MjSensorType::BallQuat
        | MjSensorType::TendonPos
        | MjSensorType::ActuatorPos
        | MjSensorType::FramePos
        | MjSensorType::FrameQuat
        | MjSensorType::FrameXAxis
        | MjSensorType::FrameYAxis
        | MjSensorType::FrameZAxis
        | MjSensorType::SubtreeCom
        | MjSensorType::Rangefinder
        | MjSensorType::Magnetometer
        | MjSensorType::Clock
        | MjSensorType::GeomDist
        | MjSensorType::GeomNormal
        | MjSensorType::GeomFromTo => MjSensorDataType::Position,

        // Velocity stage (evaluated in mj_sensor_vel, after velocity FK)
        MjSensorType::JointVel
        | MjSensorType::BallAngVel
        | MjSensorType::TendonVel
        | MjSensorType::ActuatorVel
        | MjSensorType::Gyro
        | MjSensorType::Velocimeter
        | MjSensorType::FrameLinVel
        | MjSensorType::FrameAngVel
        | MjSensorType::SubtreeLinVel
        | MjSensorType::SubtreeAngMom => MjSensorDataType::Velocity,

        // Acceleration stage (evaluated in mj_sensor_acc, after constraint solver).
        // User sensors also default to acceleration (evaluated last).
        MjSensorType::Accelerometer
        | MjSensorType::Force
        | MjSensorType::Torque
        | MjSensorType::Touch
        | MjSensorType::ActuatorFrc
        | MjSensorType::JointLimitFrc
        | MjSensorType::TendonLimitFrc
        | MjSensorType::FrameLinAcc
        | MjSensorType::FrameAngAcc
        | MjSensorType::JointActuatorFrc
        | MjSensorType::TendonActuatorFrc
        | MjSensorType::User
        | MjSensorType::Plugin => MjSensorDataType::Acceleration,
    }
}
