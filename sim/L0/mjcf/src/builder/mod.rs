//! MJCF-to-Model builder — top-level orchestration.
//!
//! Converts parsed [`MjcfModel`] into a physics-ready [`Model`] (sim-core).
//! Sub-modules handle individual MJCF element types (geom, joint, body, etc.);
//! this module defines the [`ModelBuilder`] struct, the public entry points
//! ([`model_from_mjcf`], [`load_model`], [`load_model_from_file`]), and the
//! orchestration sequence that wires everything together.

pub mod actuator;
pub mod asset;
pub mod body;
mod build;
mod composite;
pub mod contact;
mod discard;
pub mod eig3;
pub mod equality;
mod fit;
pub mod flex;
mod flexcomp;
pub mod fluid;
pub mod frame;
mod fuse;
pub mod geom;
mod history;
mod init;
mod items;
pub mod joint;
mod limits;
pub mod mass;
pub mod mesh;
mod mesh_file;
mod obj;
pub mod orientation;
mod png;
mod resolve;
mod select;
pub mod sensor;
mod skin;
mod sleep;
pub mod tendon;
pub mod texture;
mod tuple;
mod view;

use nalgebra::{DVector, UnitQuaternion, Vector3};
use sim_core::{
    ActuatorDynamics, ActuatorTransmission, BiasType, ContactPair, DISABLE_ACTUATION,
    DISABLE_AUTORESET, DISABLE_CLAMPCTRL, DISABLE_CONSTRAINT, DISABLE_CONTACT, DISABLE_DAMPER,
    DISABLE_EQUALITY, DISABLE_EULERDAMP, DISABLE_FILTERPARENT, DISABLE_FRICTIONLOSS,
    DISABLE_GRAVITY, DISABLE_ISLAND, DISABLE_LIMIT, DISABLE_MIDPHASE, DISABLE_NATIVECCD,
    DISABLE_REFSAFE, DISABLE_SENSOR, DISABLE_SPRING, DISABLE_WARMSTART, ENABLE_ENERGY,
    ENABLE_FWDINV, ENABLE_INVDISCRETE, ENABLE_MULTICCD, ENABLE_OVERRIDE, ENABLE_SLEEP,
    EqualityType, FlexBendingType, FlexSelfCollide, GainType, GeomType, Integrator,
    InterpolationType, JacobianType, Keyframe, MjJointType, MjObjectType, MjSensorDataType,
    MjSensorType, Model, SleepPolicy, SolverType, TendonType, WrapType,
};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use crate::actuator_spec::ActuatorSpec;
use crate::defaults::DefaultResolver;
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{
    MjcfCompiler, MjcfConeType, MjcfIntegrator, MjcfJacobianType, MjcfJointType, MjcfKeyframe,
    MjcfModel, MjcfOption, MjcfSolverType, Prefix,
};

use self::frame::expand_frames;

/// Default solref parameters [timeconst, dampratio] (MuJoCo defaults).
///
/// - timeconst = 0.02s: 50 Hz natural frequency
/// - dampratio = 1.0: critical damping
pub const DEFAULT_SOLREF: [f64; 2] = [0.02, 1.0];

/// Default solimp parameters `[d0, d_width, width, midpoint, power]` (MuJoCo defaults).
///
/// - d0 = 0.9: initial impedance (close to rigid)
/// - d_width = 0.95: impedance at full penetration
/// - width = 0.001: penetration depth at which impedance transitions
/// - midpoint = 0.5, power = 2.0: sigmoid transition shape
pub const DEFAULT_SOLIMP: [f64; 5] = [0.9, 0.95, 0.001, 0.5, 2.0];

/// The values written over `base`: an attribute MuJoCo reads with `exact =
/// false` keeps `base`'s values past the ones written.
fn written_over<const N: usize>(written: Option<Prefix<N>>, base: [f64; N]) -> [f64; N] {
    written.map_or(base, |written| written.over(base))
}

/// The fault named of a skin's or height field's (`hfield`) and `later`, met
/// building an element MuJoCo 3.5.0 compiles after the height fields: the
/// tree's (`tree`: its user data's, else its checks'), else the skin's or
/// height field's, which MuJoCo meets first; without one, `later`, where
/// MuJoCo can name the tree's. MuJoCo meets the tree's user data and checks
/// body by body, so of those two this crate can name another too (ledger
/// L353).
fn named_first(tree: Option<MjcfError>, hfield: Option<MjcfError>, later: MjcfError) -> MjcfError {
    match hfield {
        Some(hfield) => tree.unwrap_or(hfield),
        None => later,
    }
}

/// The object of a kind a reference names, as MuJoCo 3.5.0's compiler finds
/// it (`FindObject`, `user_model.cc:1577-1582`, `findobject`, `:1531-1550`):
/// its map files every object of the kind under its name, an unnamed one
/// under "", a later one over an earlier (`ProcessList_`, `:4436`), so ""
/// names the last unnamed object of `names`, and none where the kind has
/// none; another name, the object `ids` files under it.
pub fn find_object(
    ids: &HashMap<String, usize>,
    names: &[Option<String>],
    name: &str,
) -> Option<usize> {
    if name.is_empty() {
        names
            .iter()
            .rposition(|n| n.as_deref().is_none_or(str::is_empty))
    } else {
        ids.get(name).copied()
    }
}

/// What MuJoCo 3.5.0 pads a keyframe's short fields with
/// ([`ModelBuilder::key_qpos_writes`] folded, [`ModelBuilder::key_mocap_pad`]).
struct KeyPads {
    qpos: Vec<f64>,
    mocap: Vec<([f64; 3], [f64; 4])>,
}

/// `field`, written shorter than `len`, padded as MuJoCo's `ExpandKeyframe`
/// pads it (`user_model.cc:4754-4797`): from where it ends, by `pad`'s
/// values for the places of size `group` it does not wholly write.
fn padded(field: &[f64], len: usize, group: usize, pad: impl Fn(usize) -> f64) -> Vec<f64> {
    let mut v = field.to_vec();
    if v.len() < len {
        let from = v.len() / group * group;
        v.resize(len, 0.0);
        for (i, value) in v.iter_mut().enumerate().skip(from) {
            *value = pad(i);
        }
    }
    v
}

// Resolve an `MjcfKeyframe` into a `Keyframe` with model-validated dimensions.
//
// Validates lengths, a padded value's finiteness, and fills missing fields
// with model defaults; a field written shorter than the model's is padded
// first, as MuJoCo pads it (ledger L499).
fn resolve_keyframe(mjcf_kf: &MjcfKeyframe, model: &Model, pads: &KeyPads) -> Result<Keyframe> {
    let written = mjcf_kf;
    let mjcf_kf = &MjcfKeyframe {
        qpos: written
            .qpos
            .as_deref()
            .map(|v| padded(v, model.nq, 1, |i| pads.qpos[i])),
        qvel: written
            .qvel
            .as_deref()
            .map(|v| padded(v, model.nv, 1, |_| 0.0)),
        act: written
            .act
            .as_deref()
            .map(|v| padded(v, model.na, 1, |_| 0.0)),
        ctrl: written
            .ctrl
            .as_deref()
            .map(|v| padded(v, model.nu, 1, |_| 0.0)),
        mpos: written
            .mpos
            .as_deref()
            .map(|v| padded(v, 3 * model.nmocap, 3, |i| pads.mocap[i / 3].0[i % 3])),
        mquat: written
            .mquat
            .as_deref()
            .map(|v| padded(v, 4 * model.nmocap, 4, |i| pads.mocap[i / 4].1[i % 4])),
        ..written.clone()
    };
    // Helper: validate length and finiteness for a float array field (a
    // written value is refused before, by the reader's checks; a padded
    // one is its pad's, `KeyPads`).
    let validate_field =
        |field: &Option<Vec<f64>>, field_name: &str, expected_len: usize| -> Result<()> {
            if let Some(ref v) = *field {
                if v.len() != expected_len {
                    return Err(MjcfError::invalid_value(
                        "key",
                        field_name,
                        format!("length {} does not match {expected_len}", v.len()),
                    ));
                }
                if let Some(pos) = v.iter().position(|x| !x.is_finite()) {
                    return Err(MjcfError::non_finite(
                        "key",
                        format!("{field_name}[{pos}]"),
                        v[pos],
                    ));
                }
            }
            Ok(())
        };

    validate_field(&mjcf_kf.qpos, "qpos", model.nq)?;
    validate_field(&mjcf_kf.qvel, "qvel", model.nv)?;
    validate_field(&mjcf_kf.act, "act", model.na)?;
    validate_field(&mjcf_kf.ctrl, "ctrl", model.nu)?;
    validate_field(&mjcf_kf.mpos, "mpos", 3 * model.nmocap)?;
    validate_field(&mjcf_kf.mquat, "mquat", 4 * model.nmocap)?;

    // Build resolved keyframe with model defaults for missing fields
    let mut qpos = match mjcf_kf.qpos {
        Some(ref v) => DVector::from_vec(v.clone()),
        None => model.qpos0.clone(),
    };
    // Each ball and free joint's quaternion made unit as MuJoCo 3.5.0's
    // compiler makes a keyframe's: `mjuu_normvec` (`user_model.cc:3896-3901`),
    // then `mj_normalizeQuat` (`:5121-5123`).
    for (j, kind) in model.jnt_type.iter().enumerate() {
        let adr = match kind {
            MjJointType::Ball => model.jnt_qpos_adr[j],
            MjJointType::Free => model.jnt_qpos_adr[j] + 3,
            MjJointType::Hinge | MjJointType::Slide => continue,
        };
        let mut q = [qpos[adr], qpos[adr + 1], qpos[adr + 2], qpos[adr + 3]];
        orientation::normvec(&mut q);
        orientation::normalize4(&mut q);
        qpos.as_mut_slice()[adr..adr + 4].copy_from_slice(&q);
    }
    let qvel = match mjcf_kf.qvel {
        Some(ref v) => DVector::from_vec(v.clone()),
        None => DVector::zeros(model.nv),
    };
    let act = match mjcf_kf.act {
        Some(ref v) => DVector::from_vec(v.clone()),
        None => DVector::zeros(model.na),
    };
    let ctrl = match mjcf_kf.ctrl {
        Some(ref v) => DVector::from_vec(v.clone()),
        None => DVector::zeros(model.nu),
    };

    // Mocap positions: reshape flat array into Vec<Vector3<f64>>
    let mpos = match mjcf_kf.mpos {
        Some(ref v) => v
            .chunks_exact(3)
            .map(|c| Vector3::new(c[0], c[1], c[2]))
            .collect(),
        None => (0..model.nbody)
            .filter_map(|i| model.body_mocapid[i].map(|_| model.body_pos[i]))
            .collect(),
    };

    // Mocap quaternions, each made unit by `mjuu_normvec` as MuJoCo 3.5.0's
    // compiler makes a keyframe's (`user_model.cc:3904-3906`).
    let mquat = match mjcf_kf.mquat {
        Some(ref v) => v
            .chunks_exact(4)
            .map(|c| {
                let mut q = [c[0], c[1], c[2], c[3]];
                orientation::normvec(&mut q);
                UnitQuaternion::new_unchecked(nalgebra::Quaternion::new(q[0], q[1], q[2], q[3]))
            })
            .collect(),
        None => (0..model.nbody)
            .filter_map(|i| model.body_mocapid[i].map(|_| model.body_quat[i]))
            .collect(),
    };

    Ok(Keyframe {
        name: mjcf_kf.name.clone(),
        time: mjcf_kf.time,
        qpos,
        qvel,
        act,
        ctrl,
        mpos,
        mquat,
    })
}

/// Convert a parsed [`MjcfModel`] into a physics [`Model`].
///
/// This is the primary entry point for Model-based MJCF loading. It builds
/// all Model arrays in a single tree traversal, resolves keyframes, and
/// validates mocap body constraints.
///
/// An [`MjcfModel`] built in code or read from `.mjb` has not passed the
/// attribute reader: the reader's checks of a value the model holds, each
/// number's among them, are made in the reader's words (`reader_checks`),
/// first but for those its module docs list as made later, a number MuJoCo
/// 3.5.0's compiler checks itself among them, in its words; the census
/// registry's D-CODE-BUILT lists what MuJoCo's spec compiles and this
/// refuses.
///
/// Of two faults, a sensor's fault MuJoCo's reader meets (a
/// sensor naming no object, a `refname` without a `reftype`, a distance
/// sensor's side naming other than one of a geom and a body) is named as
/// the sensors are built, after a height field's or the tree's. A document
/// [`load_model`] or [`load_model_from_file`] reads names it right after the
/// front end, as MuJoCo's reader meets it, so a document parsed with
/// [`crate::parse_mjcf_str`] and built here can name the other of the two.
///
/// # Arguments
///
/// * `mjcf` - The parsed MJCF model
/// * `base_path` - Base directory for resolving a relative asset file's
///   path (`builder::asset`). If `None`, a relative file is found from the
///   process's working directory, as MuJoCo 3.5.0 finds one for a model
///   loaded from text. For embedded vertex data, this parameter is ignored.
///
/// # Example
///
/// ```ignore
/// use sim_mjcf::{parse_mjcf_str, model_from_mjcf};
///
/// let mjcf = parse_mjcf_str(r#"
///     <mujoco>
///         <worldbody>
///             <body name="pendulum" pos="0 0 1">
///                 <joint type="hinge" axis="0 1 0"/>
///                 <geom type="capsule" size="0.05 0.5"/>
///             </body>
///         </worldbody>
///     </mujoco>
/// "#)?;
///
/// let model = model_from_mjcf(&mjcf, None)?;
/// let mut data = model.make_data();
/// data.step(&model).expect("step failed");
/// ```
pub fn model_from_mjcf(mjcf: &MjcfModel, base_path: Option<&Path>) -> Result<Model> {
    crate::stack::on_large_stack(|| model_from_mjcf_unwrapped(mjcf, base_path, false))
}

/// [`model_from_mjcf`]'s work, on the caller's stack; `read` where the
/// model is a document [`load_model`] or [`load_model_from_file`] read.
fn model_from_mjcf_unwrapped(
    mjcf: &MjcfModel,
    base_path: Option<&Path>,
    read: bool,
) -> Result<Model> {
    // Before anything walks or clones the tree, whoever built it.
    crate::validation::check_tree_depth(&mjcf.worldbody)?;
    // The reader's checks of the values the model holds, on a model built in
    // code or read from `.mjb` as on one read (ledger L505).
    crate::reader_checks::check(mjcf)?;

    let FrontEnd {
        mjcf,
        resolver,
        actuators,
        flexcomp_refusal,
        cable_joints,
        ..
    } = front_end(mjcf, base_path)?;

    // A read document's sensor fault MuJoCo 3.5.0's reader meets
    // ([`sensor::sensor_read_fault`]), named before every fault MuJoCo's
    // compiler meets once the document is read, and after the front end's,
    // some of which MuJoCo's reader meets after the sensors (ledger L353). A
    // model built in code, which MuJoCo's spec takes with no reader, meets
    // three of them as its sensors are built
    // ([`ModelBuilder::process_sensors`]), and a `reftype` of a type MuJoCo
    // knows with no `refname` in its compiler's words.
    if read
        && let Some(fault) = mjcf.sensors.iter().enumerate().find_map(|(i, s)| {
            sensor::sensor_read_fault(s).map(|e| {
                e.with_location_if_unknown(Location::nth(ElementKind::Sensor, Some(&s.name), i))
            })
        })
    {
        return Err(fault);
    }

    // This crate's refusal of a negative `<inertial>` mass or moment, which
    // MuJoCo raises to its bounds (`D-INERTIAL-NEGATIVE`), on every body the
    // document writes, returned after the keyframes.
    let negative_inertial = crate::validation::negative_inertial_fault(&mjcf);

    // The meshes MuJoCo makes an octree for, marked before it discards
    // visual geoms.
    let needsdf = mesh::meshes_needing_an_octree(&mjcf);
    // What `discardvisual` keeps, read before fusion moves anything; the
    // visual geoms and meshes are deleted once every element is built and
    // checked (`discard`).
    let referenced = mjcf
        .compiler
        .discardvisual
        .then(|| discard::Referenced::of(&mjcf));
    // This crate's refusals of a mesh with a `<plugin>` and of a geom of type
    // `sdf` with one, whose mesh or field MuJoCo makes from the plugin
    // (`D-MESH-PLUGIN`, `D-GEOM-SDF-PLUGIN`), of what `discardvisual` keeps,
    // returned after the keyframes.
    let mesh_plugin = mesh::plugin_fault(&mjcf, referenced.as_ref());
    let sdf_plugin = geom::sdf_plugin_fault(&mjcf, referenced.as_ref());
    // The references `fusestatic` keeps a body for, read before the builder.
    let fuse_references = mjcf
        .compiler
        .fusestatic
        .then(|| fuse::FuseReferences::of(&mjcf));

    let mut builder = ModelBuilder::new();
    builder.resolver = resolver;
    builder.cable_joints = cable_joints;
    builder.compiler = mjcf.compiler.clone();
    builder.nuser_tendon = usize::try_from(mjcf.nuser_tendon).ok();

    // Set model name
    builder.name.clone_from(&mjcf.name);

    // Set global options
    builder.set_options(&mjcf.option);

    // Process mesh assets FIRST (before geoms can reference them), each with
    // its convex hull and its octree where MuJoCo makes them.
    let needhull = mesh::meshes_needing_a_hull(&mjcf);
    for mesh in &mjcf.meshes {
        if mesh.plugin {
            // One with no file that no geom names, which `discardvisual`
            // deletes: MuJoCo makes it from its plugin, refusing a scale other
            // than 1 (`user_mesh.cc:367-370`), and deletes it; it is not built.
            if mesh.file.is_none()
                && referenced
                    .as_ref()
                    .is_some_and(|r| !r.names_mesh(&mesh.name))
            {
                if mesh.scale.is_some_and(|s| s != Vector3::new(1.0, 1.0, 1.0)) {
                    return Err(MjcfError::invalid_model(format!(
                        "attribute scale is not compatible with SDFs in mesh '{}'",
                        mesh.name
                    )));
                }
                continue;
            }
            // One with no vertices of its own, which only its plugin makes:
            // refused now, as it cannot be built (`D-MESH-PLUGIN`).
            if mesh.file.is_none() && mesh.vertex.as_ref().is_none_or(Vec::is_empty) {
                return Err(mesh::plugin_error(mesh));
            }
        }
        builder.process_mesh(
            mesh,
            base_path,
            needhull.contains(&mesh.name),
            needsdf.contains(&mesh.name),
        )?;
    }

    // Process hfield assets (before geoms can reference them)
    for hfield in &mjcf.hfields {
        builder.process_hfield(hfield)?;
    }

    // The materials the model keeps, none where `discardvisual` deletes them
    // (`user_model.cc:4891-4896`), each with its colour (MuJoCo's default
    // `1 1 1 1`), and the mesh's each geom of a mesh naming none takes.
    if !mjcf.compiler.discardvisual {
        for (id, material) in mjcf.materials.iter().enumerate() {
            builder.material_ids.insert(material.name.clone(), id);
            builder.mat_rgba.push(material.rgba.unwrap_or([1.0; 4]));
        }
    }
    builder.mesh_materials = mjcf
        .meshes
        .iter()
        .filter_map(|m| {
            Some((
                m.name.clone(),
                m.material.clone().filter(|n| !n.is_empty())?,
            ))
        })
        .collect();

    // Process worldbody's own geoms and sites (attached to body 0)
    // These must be processed BEFORE child bodies so geom indices are correct
    builder.process_worldbody_geoms_and_sites(&mjcf.worldbody)?;

    // Recursively process body tree starting from worldbody children.
    // World body (body 0) has no DOFs, so parent_last_dof is None.
    for child in &mjcf.worldbody.children {
        builder.process_body(child, 0, None)?;
    }
    // Each element of the tree sized, bounded and checked before
    // `fusestatic` fuses any body, as MuJoCo sizes its user data first
    // (`SetNuser`, `user_model.cc:4926`) and compiles every body before it
    // fuses (`:4931-4938`). The user data's refusal is returned where this
    // crate checks user data, below, and the bodies' and the cameras' and
    // lights' (`view::camera_light_fault`) with the checks RL-6a added; a sum
    // of inertias refused as the bodies fuse comes after both. Of two faults,
    // this crate can name another than MuJoCo, which checks each body's user
    // data, cameras and lights in its turn (ledger L353).
    let tree_user = builder.finalize_tree_user_data(&mjcf);
    builder.apply_mass_pipeline(1);
    let textures: HashSet<&str> = mjcf.textures.iter().map(|t| t.name.as_str()).collect();
    let tree_fault = builder.check_bodies(0).err().or_else(|| {
        view::camera_light_fault(
            &mjcf.worldbody,
            &builder.body_name_to_id,
            &textures,
            &mjcf.compiler,
            mjcf.nuser_cam,
        )
    });
    if let Some(references) = &fuse_references
        && let Err(fault) = builder.fuse_static(references)
    {
        return Err(tree_user.err().or(tree_fault).unwrap_or(fault));
    }
    // The bodies made after the tree from here: the stand-ins of a
    // flexcomp's pinned points (`create_flex_stand_in`).
    let tree_end = builder.body_parent.len();

    // Each skin checked and each height field compiled now, the first fault
    // held: MuJoCo 3.5.0 compiles the skins, then the height fields
    // (`user_model.cc:4949-4950`), before the excludes, equalities, tendons,
    // actuators and sensors (`:4954-4958`), so a fault met building one of
    // those below gives way to the skin's or the height field's
    // ([`named_first`]); theirs alone is returned in the late block. A fault
    // `validation` finds, before any skin, does not (ledger L353).
    let materials: HashSet<&str> = mjcf.materials.iter().map(|m| m.name.as_str()).collect();
    let skin_fault = skin::check_skins(
        &mjcf.skins,
        &mjcf.compiler,
        base_path,
        // An empty name names an unnamed body, as MuJoCo's name map holds
        // one (`user_model.cc:4436`; review RA-3).
        |name| find_object(&builder.body_name_to_id, &builder.body_name, name).is_some(),
        |name| materials.contains(name),
    )
    .err();
    let hfield_fault = builder.compile_hfields(&mjcf.hfields, base_path).err();
    let hfield_fault = skin_fault.or(hfield_fault);

    // Process tendons (must be before actuators, since actuators may reference
    // tendons); their faults are held for `check_tendons`.
    builder.process_tendons(&mjcf.tendons);

    // Process actuators
    for (i, (actuator, spec)) in mjcf.actuators.iter().zip(&actuators).enumerate() {
        if let Err(e) = builder.process_actuator(actuator, spec) {
            let e = e.with_location_if_unknown(Location::nth(
                ElementKind::Actuator,
                Some(&actuator.name),
                i,
            ));
            // MuJoCo 3.5.0 compiles the tendons before the actuators and
            // sensors: a tendon's fault first.
            let e = builder.tendon_fault_or(e);
            return Err(named_first(tree_user.err().or(tree_fault), hfield_fault, e));
        }
    }

    // Process equality constraints (must be after bodies and joints)
    if let Err(e) = builder.process_equality_constraints(&mjcf.equality, &mjcf.flex) {
        return Err(named_first(tree_user.err().or(tree_fault), hfield_fault, e));
    }

    // Process sensors (must be after bodies, joints, tendons, actuators), the
    // tree's cameras named for a frame sensor of one
    let mut cameras = vec![&mjcf.worldbody];
    while let Some(body) = cameras.pop() {
        let named = body.cameras.iter().filter(|c| !c.name.is_empty());
        builder.camera_names.extend(named.map(|c| c.name.clone()));
        cameras.extend(&body.children);
    }
    builder.reference_names = sensor::reference_names(&mjcf);
    if let Err(e) = builder.process_sensors(&mjcf.sensors) {
        // A tendon's fault first, as for an actuator's (above).
        let e = builder.tendon_fault_or(e);
        return Err(named_first(tree_user.err().or(tree_fault), hfield_fault, e));
    }

    // Process contact pairs and excludes (must be after body tree for name-to-id maps)
    if let Err(e) = builder.process_contact(&mjcf.contact) {
        return Err(named_first(tree_user.err().or(tree_fault), hfield_fault, e));
    }

    // Process flex deformable bodies (before the mass pipeline, so that a
    // flexcomp's vertex bodies are bounded as every body is), each
    // material looked up among the document's
    builder.material_names = mjcf.materials.iter().map(|m| m.name.clone()).collect();
    // A flex's fault gives way to the tree's, which MuJoCo meets compiling
    // the bodies before the flexes (`user_model.cc:4933-4948`; review RA-5).
    if let Err(e) = builder.process_flex_bodies(&mjcf.flex) {
        return Err(tree_user.err().or(tree_fault).unwrap_or(e));
    }
    builder.process_flexcomp_equalities(&mjcf.flex);

    // Each body made after the tree: its boundmass and boundinertia, then a
    // mass or moment still negative, then its moments' triangle
    builder.apply_mass_pipeline(tree_end);

    // Finalize user data: the tree's refusal; then the elements made after
    // the tree padded to its widths, the tendons', actuators' and sensors'
    // resolved, validated and padded
    let tree_user = tree_user?;
    if let Err(e) = builder.finalize_user_data(&mjcf, tree_user) {
        // A tendon's user data MuJoCo checks as it compiles the tendon, before
        // its path, and an actuator's or a sensor's after every tendon: a
        // tendon's fault first, its user data's among them.
        let e = builder.tendon_fault_or(e);
        return Err(named_first(tree_fault, hfield_fault, e));
    }

    // MuJoCo 3.5.0's checks this crate did not make before Rigid-loading PR
    // RL-6a and the PRs after it (book L19-L22, L25, L31, L32; a sensor's
    // noise, cutoff and height field, ledger L197, L199, L391), after every
    // check above, so that a document refused before they existed is refused
    // for the same fault (MuJoCo orders some of them before checks above).
    // Among themselves in MuJoCo's order: each body's inertia, geoms and
    // joints, a bending flex's thickness, a skin's or the height fields'
    // fault (checked after fusestatic, above; `user_model.cc:4948-4950`
    // compiles the flexes, then the skins, then the height fields), the
    // equalities (each in turn: a flex
    // equality's flex, a joint equality's joints since RL-10d), the tendons,
    // the actuators, the sensors, the tuples (since RL-12a3c), the sites' and
    // tendons' materials and the
    // materials' textures (`IndexAssets` once every element is compiled),
    // a moving body's mass and inertia, then the free joint below the world's
    // children, as MuJoCo's `CopyTree` refuses it. An automatic range that
    // does not increase is refused after the keyframes (`D-AUTO-RANGE`).
    if let Some(fault) = tree_fault {
        return Err(fault);
    }
    builder.check_bodies(tree_end)?;
    flex::check_flex_bending_thickness(&mjcf.flex)?;
    if let Some(fault) = hfield_fault {
        return Err(fault);
    }
    builder.check_equalities()?;
    builder.check_tendons()?;
    builder.check_actuators()?;
    builder.check_sensors()?;
    tuple::check_numerics_and_texts(&mjcf)?;
    builder.check_tuples(&mjcf)?;
    crate::validation::check_late_asset_references(&mjcf)?;
    builder.check_moving_body_mass()?;
    builder.check_free_joints_on_top_level()?;
    let automatic = builder.automatic_range_fault();
    let flex_equality = builder.flex_equality_fault.take();
    let camera_sensor = builder.camera_sensor_fault.take();
    let reftype_fault = builder.reftype_fault.take();
    let pulley_divisor_fault = builder.pulley_divisor_fault.take();
    // Of the flexcomps refused after the keyframes, the first in document
    // order (flex order), whichever stage found it; the type refused when made
    // (gmsh) has been named before any of them.
    let flexcomp_refusal = match (flexcomp_refusal, builder.flexcomp_fault.take()) {
        (Some((a, ea)), Some((b, eb))) => Some(if a <= b { ea } else { eb }),
        (front, built) => front.or(built).map(|(_, e)| e),
    };
    let negative_inertial = negative_inertial.or_else(|| builder.kept_negative_inertial.take());
    builder.apply_settotalmass();
    builder.sync_flex_vertex_masses();
    // `discardvisual`'s deletions, after every element has been built and
    // checked, as MuJoCo's `IndexAssets` makes them (`user_model.cc:4976`).
    let discard_sdf_plugin = referenced
        .as_ref()
        .and_then(|referenced| builder.discard_visual(referenced));

    // Build final model
    let body_sleep_policy = builder.body_sleep_policy.clone();
    let mut qpos_pad = vec![0.0; builder.qpos0_values.len()];
    for (adr, values) in std::mem::take(&mut builder.key_qpos_writes) {
        for (slot, value) in qpos_pad.iter_mut().skip(adr).zip(values) {
            *slot = value;
        }
    }
    let pads = KeyPads {
        qpos: qpos_pad,
        mocap: std::mem::take(&mut builder.key_mocap_pad),
    };
    let mut model = builder.build()?;
    // Each body's `sleep` policy, refused on a body that is not a moving
    // tree's first, as MuJoCo's `CopyTree` numbers the trees after the checks
    // above and before the keyframes.
    sleep::apply_body_sleep_policies(&mut model, &body_sleep_policy)?;

    // Process keyframes (after build, so nq/nv/na/nu/nmocap are finalized).
    // Collect into a temporary Vec first — calling resolve_keyframe(&model)
    // borrows model immutably, which conflicts with model.keyframes.push()
    // (mutable borrow). Collecting then assigning avoids the overlap.
    // `<size nkey>`: MuJoCo 3.5.0 adds unnamed keyframes, each an empty
    // `<key/>`'s, after the written ones (`user_model.cc:4858-4861`).
    let empty = MjcfKeyframe::default();
    let added = usize::try_from(mjcf.nkey)
        .unwrap_or(0)
        .saturating_sub(mjcf.keyframes.len());
    model.keyframes = mjcf
        .keyframes
        .iter()
        .chain(std::iter::repeat_n(&empty, added))
        .enumerate()
        .map(|(i, kf)| {
            resolve_keyframe(kf, &model, &pads).map_err(|e| {
                e.with_location_if_unknown(Location::nth(ElementKind::Keyframe, Some(&kf.name), i))
            })
        })
        .collect::<Result<Vec<_>>>()?;
    model.nkeyframe = model.keyframes.len();
    model.keyframe_name_to_id = model
        .keyframes
        .iter()
        .enumerate()
        .filter(|(_, kf)| !kf.name.is_empty())
        .map(|(i, kf)| (kf.name.clone(), i))
        .collect();

    // A negative `<size nuserdata>`, refused where MuJoCo 3.5.0 makes its
    // mjData, after the keyframes and before `mj_setConst`'s checks ("could
    // not create mjData", `mj_makeRawData`, `user_model.cc:5113-5116`;
    // measured, beside a tendon's sleep policy below).
    if mjcf.nuserdata < 0 {
        return Err(MjcfError::invalid_value(
            "size",
            "nuserdata",
            format!(
                "could not create mjData: must be >= 0, got {}",
                mjcf.nuserdata
            ),
        ));
    }
    // An explicit `allowed` or `init` on a tree a coupling tendon reaches,
    // refused as `mj_setConst` refuses it, after the keyframes and before
    // the refusals below, which MuJoCo does not make.
    sleep::check_tendon_sleep_policies(&model)?;

    // The refusals this crate makes and MuJoCo does not, after the
    // keyframes: a slide after a ball, a fixed tendon's negative armature,
    // an automatic range that does not increase (`D-AUTO-RANGE`, which
    // MuJoCo leaves unlimited), what sim-core cannot do that MuJoCo does:
    // `<flag nativeccd="disable">` (`D-NATIVECCD`), a written `<statistic
    // meaninertia>` (`D-STATISTIC-MEANINERTIA`); an `<inertial>`'s negative
    // mass or moment
    // (`D-INERTIAL-NEGATIVE`, which MuJoCo raises to its bounds), the first
    // body-level flexcomp in document order of a form sim-core does not take
    // or with a `<plugin>` (a radial or interpolated dof, a vertex body in a
    // moving or turned holding body, a pinned point on a moving one;
    // `D-FLEXCOMP-FORM`, `D-FLEXCOMP-PLUGIN`), which MuJoCo loads, the first
    // mesh, then the first geom of type `sdf`, with a `<plugin>`
    // (`D-MESH-PLUGIN`, `D-GEOM-SDF-PLUGIN`), which MuJoCo makes from the
    // plugin, a flex
    // vertex equality (`D-FLEX-VERT-EQUALITY`), which MuJoCo makes, a flex's
    // condim outside 1 to 6 (`D-FLEX-CONDIM-RANGE`, which MuJoCo loads), a
    // flex's stretching or a dim-3 flex's Young's modulus (`D-FLEX-MEMBRANE`,
    // `D-FLEX-TET-ELASTICITY`, which MuJoCo computes), an edge of three
    // triangles in a flex that bends (`D-FLEX-BEND-NONMANIFOLD`), a frame sensor of a
    // camera or in a camera's frame (`D-FRAME-SENSOR-CAMERA`, which MuJoCo
    // makes), a rangefinder on a camera (`D-RANGEFINDER-CAMERA`, which
    // MuJoCo makes); every check above has taken MuJoCo's value.
    joint::check_ball_then_slide(&model)?;
    tendon::check_fixed_tendon_armature(&model)?;
    if let Some(error) = automatic {
        return Err(error);
    }
    if !mjcf.option.flag.nativeccd {
        return Err(MjcfError::unsupported(
            "<flag nativeccd=\"disable\">: libccd's collision is not ported (registry \
             D-NATIVECCD)",
        ));
    }
    if mjcf.statistic.meaninertia.is_some() {
        return Err(MjcfError::unsupported(
            "a written <statistic meaninertia>: sim-core computes its own (registry \
             D-STATISTIC-MEANINERTIA)",
        ));
    }
    if let Some(error) = negative_inertial {
        return Err(error);
    }
    if let Some(error) = flexcomp_refusal {
        return Err(error);
    }
    if let Some(error) = mesh_plugin {
        return Err(error);
    }
    // The geom a reference written "" binds, which only the discard finds,
    // after those the tree shows kept.
    if let Some(error) = sdf_plugin.or(discard_sdf_plugin) {
        return Err(error);
    }
    if let Some(error) = flex_equality {
        return Err(error);
    }
    if let Some(error) = camera_sensor {
        return Err(error);
    }
    flex::check_flex_condims(&mjcf.flex)?;
    flex::check_flex_elasticity(&mjcf.flex)?;

    // Each actuator's length range, as MuJoCo's compiler computes it after
    // `mj_setConst` (`user_model.cc:5132`), with every tendon's length at
    // `qpos0` made: on a model this crate takes, so where a document also
    // holds one of the refusals above this crate names that one (ledger
    // L353). The run steps the model, so a joint layout or a range
    // `try_make_data` refuses skips it, as the derivations in `build` do.
    if model.check_joint_layout().is_ok() && model.check_ranges().is_ok() {
        model
            .set_length_range(&mjcf.compiler.lengthrange)
            .map_err(MjcfError::length_range)?;
    }

    // With sleep enabled, the `init` trees put to sleep, as MuJoCo's compiler
    // puts them last: after the length ranges, so after this crate's own
    // refusals above (ledger L353).
    sleep::check_init_sleep(&model)?;

    // What MuJoCo loads and takes other than written, last: after every
    // refusal MuJoCo makes, the length ranges' and the init sleep's included,
    // by kind, in MuJoCo's compile order of the kinds' elements — a tendon's
    // pulley of divisor 0, then a tendon's negative frictionloss (the first
    // tendon of each kind, not tendon by tendon), then each actuator's and
    // sensor's history, then a frame sensor's unknown `reftype`.
    if let Some(error) = pulley_divisor_fault {
        return Err(error);
    }
    tendon::check_frictionloss(&model)?;

    // A history MuJoCo takes other than written (a negative delay, an interval
    // with no buffer, a phase with no period, a delay past the buffer, a
    // negative nsample beside a buffer: `D-HISTORY-*`), last: after every
    // refusal MuJoCo makes, the length ranges' and the init sleep's included
    // (review RW-2).
    history::check_history(&model)?;
    if let Some(error) = reftype_fault {
        return Err(error);
    }

    Ok(model)
}

/// The model as the loader checks it ([`front_end`]).
pub struct FrontEnd {
    /// A clone of the model with every element but its actuators given its
    /// class, its frames and composites expanded, its assets named.
    pub mjcf: MjcfModel,
    /// Its classes.
    pub resolver: DefaultResolver,
    /// Each actuator's class written by the actuator, in order.
    pub actuators: Vec<ActuatorSpec>,
    /// What validation found.
    pub checked: crate::validation::ValidationResult,
    /// The first body-level flexcomp's `<plugin>` refusal, for after the
    /// keyframes, with its flex's id.
    pub flexcomp_refusal: Option<(usize, MjcfError)>,
    /// The joints a cable makes ([`ModelBuilder::cable_joints`]).
    pub cable_joints: HashMap<String, MjcfJointType>,
}

/// The model as the loader checks it: its meshes' and height fields' written
/// names ([`mesh::check_written_names`]), then a clone of `mjcf` with its
/// meshes and height fields named ([`mesh::name_assets`]), every element but
/// its actuators given its class (each actuator's class, as the actuator
/// writes it, returned beside it), its frames and composites expanded, every
/// other name checked (`names::check_names`), its meshes' written counts
/// checked ([`mesh::check_written_counts`]), then validated
/// (`validate_resolved`), before the compiler passes remove any
/// element. A mesh flexcomp's file is read as it
/// is made, from `base_path`, the model's directory, where its path is
/// relative. The caller has checked the tree's depth.
pub fn front_end(mjcf: &MjcfModel, base_path: Option<&Path>) -> Result<FrontEnd> {
    // A model built in code: a parsed `<size>`'s are refused while parsing.
    crate::validation::check_user_sizes(mjcf)?;
    // MuJoCo 3.5.0's compiler's first check (`TryCompile`,
    // `user_model.cc:4834-4837`), before its names: a joint in the world body.
    // `parser::body` refuses one as it reads a document; a model built in code
    // or read from `.mjb` meets it here. Nothing the front end makes adds one:
    // a frame holds no joint (`items`), and a composite's and a flexcomp's
    // joints are their own bodies'.
    if !mjcf.worldbody.joints.is_empty() {
        return Err(MjcfError::invalid_model("joint found in world body"));
    }
    mesh::check_written_names(mjcf)?;
    let mut mjcf = mjcf.clone();
    // The meshes' and height fields' names from their files, where this crate
    // checked them before Rigid-loading PR RL-9d (ledger L353).
    mesh::name_assets(&mut mjcf)?;

    // Each element's class, before frames, composites and the compiler
    // passes move or make elements, as MuJoCo applies it when it reads one.
    let resolver = DefaultResolver::from_model(&mjcf)?;
    let actuators = resolve::apply_defaults(&mut mjcf, &resolver)?;

    // Expand <composite> elements where they are written, in a body or a
    // frame, as MuJoCo makes one when it reads it: a composite in a frame
    // becomes one of the frame's bodies, which the frame then composes.
    // Before discardvisual/fusestatic, which need to see the expanded bodies.
    // Each body-level flexcomp is made in the same walk, as MuJoCo's reader
    // makes it, and put in its place once the frames are composed.
    let composites =
        composite::expand_composites(&mut mjcf.worldbody, &resolver, &mjcf.compiler, base_path)?;
    let made_flexcomps = composites.flexcomps;
    mjcf.contact.excludes.extend(composites.excludes);
    // The skins the cables of boxes make and the text every cable makes,
    // after the written ones, as MuJoCo adds them reading `<worldbody>`,
    // which it reads last.
    mjcf.skins.extend(composites.skins);
    mjcf.texts.extend(composites.texts);
    let cable_joints = composites.cable_joints;

    // Expand <frame> elements: compose transforms into children (a geom keeps its frame, which
    // `process_geom` composes last), lift onto parent bodies.
    // This must run BEFORE discardvisual/fusestatic so that geoms/sites inside frames are
    // visible to those passes. MuJoCo gives a frame's elements to its body as it reads
    // them (`mjs_setFrame`, `xml_native_reader.cc:3584`, `:3774`) and composes the frame
    // when it compiles it (`user_objects.cc:2728-2747`).
    // A frame's name, which expanding drops, is kept for the name check.
    let frame_names = crate::names::frame_names(&mjcf.worldbody);
    expand_frames(&mut mjcf.worldbody, &mjcf.compiler)?;
    // The flexcomps' bodies in their places, their flexes after every
    // `<deformable>` flex (MuJoCo reads `<worldbody>` last).
    let placed = flexcomp::place_flexcomps(&mut mjcf.worldbody, made_flexcomps);
    let first_flexcomp = mjcf.flex.len();
    mjcf.flex.extend(placed.flexes);
    crate::validation::check_tree_depth(&mjcf.worldbody)?;
    // Every other name, composites' and frames' included, where this crate
    // checked them before RL-9d; then the meshes' written counts, which it
    // checks since RL-9d (ledger L353).
    crate::names::check_names(&mjcf, &frame_names)?;
    mesh::check_written_counts(&mjcf.meshes)?;

    // Every reference and value check, on the model as resolved and
    // expanded, before fusion or discarding hides an element (MuJoCo 3.5.0
    // checks names before either, measured).
    let checked = crate::validation::validate_resolved(&mjcf, base_path)?;
    Ok(FrontEnd {
        mjcf,
        resolver,
        actuators,
        checked,
        flexcomp_refusal: placed.refusal.map(|(k, e)| (first_flexcomp + k, e)),
        cable_joints,
    })
}

/// Parse MJCF XML and convert directly to Model.
///
/// The text is read as MuJoCo 3.5.0 reads a model loaded from text
/// (`from_xml_string`): as a model file named `model_.xml` in the process's
/// working directory, from which a relative asset file and an `<include>`
/// are found ([`crate::parse_mjcf_str`], and [`model_from_mjcf`] with no
/// `base_path`). An `<include>`, and an asset's `file`, may open a file
/// anywhere the process may read — by an absolute path, or through `..` — as
/// MuJoCo's do.
pub fn load_model(xml: &str) -> Result<Model> {
    crate::stack::on_large_stack(|| {
        let mjcf = parse_model_text(xml)?;
        model_from_mjcf_unwrapped(&mjcf, None, true)
    })
}

/// A model's text parsed as MuJoCo 3.5.0 parses a model loaded from text
/// (`from_xml_string`, `MjSpec.from_string`): as a model file named
/// `model_.xml` in the process's working directory ([`parse_model`]).
///
/// # Errors
///
/// What MuJoCo's XML reader refuses ([`crate::xml::read`]); otherwise as
/// [`parse_model`].
pub fn parse_model_text(xml: &str) -> Result<MjcfModel> {
    let read = crate::xml::read(xml)?;
    parse_model(xml, &read, crate::include::Source::Text)
}

/// A model's text parsed as MuJoCo 3.5.0 parses it: `xml` the text, `read`
/// what MuJoCo's XML reader made of it, `source` its file or the text given;
/// its root checked, its
/// `<include>`s expanded ([`crate::include`]), a root `mujoco` in another
/// case refused, the spliced document held to the reader's depth limit
/// (registry D-INCLUDE-DEPTH), then parsed.
///
/// # Errors
///
/// A root MuJoCo's loader refuses, an include it refuses (in its words), a
/// spliced document nested too deep, or what the parser refuses.
pub fn parse_model(
    xml: &str,
    read: &crate::xml::XmlRead,
    source: crate::include::Source<'_>,
) -> Result<MjcfModel> {
    crate::parser::check_root(read)?;
    let expanded_xml = crate::include::expand_includes(read.text(), xml, source)?;
    // A root `mujoco` in another case, refused once the includes are in,
    // as MuJoCo's schema refuses it, before this crate's depth rule for the
    // spliced document (D-INCLUDE-DEPTH) is met.
    if let Some(name) = read.root().filter(|name| *name != "mujoco") {
        return Err(crate::parser::other_case_root(&expanded_xml, name));
    }
    // The spliced document is held to the reader's depth limit whole,
    // where MuJoCo holds each file to it (registry D-INCLUDE-DEPTH).
    let spliced = crate::xml::read(&expanded_xml).map_err(|e| {
        if e.is_depth_exceeded() {
            MjcfError::too_deep(SPLICED_DEPTH_LIMIT)
                .at(crate::parser::locate_element(&expanded_xml, e.offset()))
        } else {
            e.into()
        }
    })?;
    crate::parser::parse_read(spliced.text())
}

/// The deepest an element that is not self-closing nests in a document
/// spliced from its `<include>`s, the root at 1: MuJoCo 3.5.0's XML reader's
/// limit for one file ([`crate::xml`]), which this crate applies to the
/// spliced document (registry D-INCLUDE-DEPTH).
const SPLICED_DEPTH_LIMIT: usize = 498;

/// Load Model from an MJCF file path.
///
/// Resolves a relative asset file's path from the model file's directory.
/// The file and each included file are read as bytes, as MuJoCo 3.5.0 reads
/// them ([`crate::xml::read_bytes`]): a byte that is not UTF-8 where MuJoCo's
/// XML reader drops it (a comment, …) is read past; one in a tag is refused
/// (registry D-XML-NOT-UTF8): [`MjcfError::NotUtf8`] in the model's file,
/// [`MjcfError::Include`] at the `<include>` of an included one.
///
/// # Arguments
///
/// * `path` - Path to the MJCF XML file
///
/// # Example
///
/// ```ignore
/// use sim_mjcf::load_model_from_file;
///
/// let model = load_model_from_file("models/humanoid.xml")?;
/// let mut data = model.make_data();
/// data.step(&model).expect("step failed");
/// ```
pub fn load_model_from_file<P: AsRef<Path>>(path: P) -> Result<Model> {
    let path = path.as_ref();
    let ModelFile { bytes, dir } = read_model_file(path)?;
    crate::stack::on_large_stack(|| {
        // The document is read as MuJoCo's XML reader reads it, then parsed
        // with its <include>s expanded, on the loader's stack: the expansion
        // recurses once per nested include.
        let (xml, read) = crate::xml::read_bytes(bytes)?;
        let mjcf = parse_model(&xml, &read, crate::include::Source::File(path))?;
        model_from_mjcf_unwrapped(&mjcf, Some(dir.as_path()), true)
    })
}

/// A model's file as MuJoCo 3.5.0's loader reads it ([`read_model_file`]).
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct ModelFile {
    /// Its bytes, one at least.
    pub bytes: Vec<u8>,
    /// The directory a relative asset or included file is found from: the
    /// path's, reduced as text (`""`, the working directory, for a file
    /// named alone).
    pub dir: PathBuf,
}

/// A model's file, MJCF or URDF, opened and read as MuJoCo 3.5.0's loader
/// opens and reads it (`ParseXML`, `xml.cc:322-370`).
///
/// It is opened by its path reduced as text, so `lnk/../x.xml` is `x.xml`
/// whatever `lnk` links to (`VFS::Open`, `user_vfs.cc:151-152`), and read to
/// its size (`FileToMemory`, `user_util.cc:1118-1175`: no byte from a file
/// of more than `i32::MAX` bytes, a directory or a device whose size reads
/// 0). A path
/// that is not UTF-8 is opened as given. [`load_model_from_file`] and
/// sim-urdf's `load_urdf_model_from_file` read their file so.
///
/// # Errors
///
/// [`MjcfError::Document`] in MuJoCo's words, the path as given: "ParseXML:
/// Error opening file '…'" where the reduced path names nothing (`stat`
/// fails: `OpenFile`, `user_vfs.cc:50-62`; `mju_openResource`,
/// `user_resource.cc:62`), "ParseXML: empty file '…'" where no byte is read
/// (`xml.cc:353`).
pub fn read_model_file(path: impl AsRef<Path>) -> Result<ModelFile> {
    let path = path.as_ref();
    let reduced = path.to_str().map(asset::path_reduce);
    let opened = reduced.as_deref().map_or(path, Path::new);
    if std::fs::metadata(opened).is_err() {
        return Err(MjcfError::document(format!(
            "ParseXML: Error opening file '{}'",
            path.display()
        )));
    }
    let bytes = asset::read_asset(opened);
    if bytes.is_empty() {
        return Err(MjcfError::document(format!(
            "ParseXML: empty file '{}'",
            path.display()
        )));
    }
    // The directory the file is opened from (review FA-5: `a\x.xml`).
    let dir = match reduced {
        Some(reduced) => {
            let cut = reduced.rfind(['/', '\\']).map_or(0, |at| at + 1);
            PathBuf::from(&reduced[..cut])
        }
        None => path.parent().map(Path::to_path_buf).unwrap_or_default(),
    };
    Ok(ModelFile { bytes, dir })
}

/// Builder for constructing Model from MJCF.
#[allow(non_snake_case)] // flexedge_J_* matches MuJoCo naming convention
pub struct ModelBuilder {
    // Model name
    pub(crate) name: String,

    // The model's classes, for the joint type a joint's class gives, which a
    // keyframe's padding reads (`key_qpos_write`); every parsed element has
    // its class already (`resolve::apply_defaults`).
    pub(crate) resolver: DefaultResolver,

    // Compiler settings (controls angle conversion, euler sequence, etc.)
    pub(crate) compiler: MjcfCompiler,

    // Dimensions (computed during building)
    pub(crate) nq: usize,
    pub(crate) nv: usize,

    // Body arrays
    pub(crate) body_parent: Vec<usize>,
    pub(crate) body_rootid: Vec<usize>,
    /// Each body's first joint, as a running address: a body with none holds
    /// the index the next joint takes, where the model holds `None`
    /// (`addressed`).
    pub(crate) body_jnt_adr: Vec<usize>,
    pub(crate) body_jnt_num: Vec<usize>,
    /// Each body's first dof, as `body_jnt_adr` holds its first joint.
    pub(crate) body_dof_adr: Vec<usize>,
    pub(crate) body_dof_num: Vec<usize>,
    /// Each body's first geom, as `body_jnt_adr` holds its first joint.
    pub(crate) body_geom_adr: Vec<usize>,
    pub(crate) body_geom_num: Vec<usize>,
    pub(crate) body_pos: Vec<Vector3<f64>>,
    pub(crate) body_quat: Vec<UnitQuaternion<f64>>,
    pub(crate) body_ipos: Vec<Vector3<f64>>,
    pub(crate) body_iquat: Vec<UnitQuaternion<f64>>,
    pub(crate) body_mass: Vec<f64>,
    pub(crate) body_inertia: Vec<Vector3<f64>>,
    pub(crate) body_name: Vec<Option<String>>,
    pub(crate) body_mocapid: Vec<Option<usize>>,
    /// Per-body sleep policy from MJCF `sleep` attribute (None = default Auto).
    pub(crate) body_sleep_policy: Vec<Option<SleepPolicy>>,
    /// Per-body gravity compensation factor (0=none, 1=full).
    pub(crate) body_gravcomp: Vec<f64>,
    /// Per body, what MuJoCo 3.5.0's compiler refuses in it
    /// ([`Self::check_bodies`]).
    pub(crate) body_faults: Vec<body::BodyFaults>,
    /// Under `inertiafromgeom="true"`, `D-INERTIAL-NEGATIVE`'s refusal of
    /// the first body whose negative `<inertial>` MuJoCo keeps, none of its
    /// geoms being selected; returned after the keyframes.
    pub(crate) kept_negative_inertial: Option<MjcfError>,
    pub(crate) nmocap: usize,

    // Joint arrays
    pub(crate) jnt_type: Vec<MjJointType>,
    pub(crate) jnt_body: Vec<usize>,
    pub(crate) jnt_qpos_adr: Vec<usize>,
    pub(crate) jnt_dof_adr: Vec<usize>,
    pub(crate) jnt_pos: Vec<Vector3<f64>>,
    pub(crate) jnt_axis: Vec<Vector3<f64>>,
    /// Whether each joint's written axis was too small to make unit, which
    /// `check_body_joints` refuses.
    pub(crate) jnt_axis_too_small: Vec<bool>,
    pub(crate) jnt_limited: Vec<bool>,
    /// Each joint's first `limited`/`range` fault, which `check_body_joints`
    /// refuses.
    pub(crate) jnt_limit_fault: Vec<Option<limits::LimitFault>>,
    /// Whether MuJoCo limits each joint's actuator force, its range as
    /// written (`0 0` when unwritten), and its first fault, which
    /// `check_body_joints` refuses.
    pub(crate) jnt_actfrc_limited: Vec<bool>,
    pub(crate) jnt_actfrc_range: Vec<(f64, f64)>,
    pub(crate) jnt_actfrc_fault: Vec<Option<limits::LimitFault>>,
    /// Each joint's range as MuJoCo compiles it: `0 0` when unwritten, and in
    /// radians only for a limited hinge or ball in degrees
    /// (`user_objects.cc:2906-2924`).
    pub(crate) jnt_range: Vec<(f64, f64)>,
    pub(crate) jnt_stiffness: Vec<f64>,
    /// Each joint's `springdamper` (time constant, damping ratio), `0 0`
    /// when unwritten, which `build` gives `Model::auto_spring_damper`.
    pub(crate) jnt_springdamper: Vec<[f64; 2]>,
    pub(crate) jnt_springref: Vec<f64>,
    pub(crate) jnt_damping: Vec<f64>,
    pub(crate) jnt_solref: Vec<[f64; 2]>,
    pub(crate) jnt_solimp: Vec<[f64; 5]>,
    pub(crate) jnt_name: Vec<Option<String>>,
    /// Visualization group per joint (0–5).
    pub(crate) jnt_group: Vec<i32>,
    /// Per-joint: gravcomp routes through qfrc_actuator instead of qfrc_passive.
    pub(crate) jnt_actgravcomp: Vec<bool>,
    /// Joint limit activation margin.
    pub(crate) jnt_margin: Vec<f64>,

    // DOF arrays
    pub(crate) dof_body: Vec<usize>,
    pub(crate) dof_jnt: Vec<usize>,
    pub(crate) dof_parent: Vec<Option<usize>>,
    pub(crate) dof_armature: Vec<f64>,
    pub(crate) dof_damping: Vec<f64>,
    pub(crate) dof_frictionloss: Vec<f64>,
    pub(crate) dof_solref: Vec<[f64; 2]>,
    pub(crate) dof_solimp: Vec<[f64; 5]>,

    // Geom arrays
    pub(crate) geom_type: Vec<GeomType>,
    pub(crate) geom_body: Vec<usize>,
    pub(crate) geom_pos: Vec<Vector3<f64>>,
    pub(crate) geom_quat: Vec<UnitQuaternion<f64>>,
    pub(crate) geom_size: Vec<Vector3<f64>>,
    pub(crate) geom_friction: Vec<Vector3<f64>>,
    pub(crate) geom_condim: Vec<i32>,
    /// Whether each geom is a mesh or SDF geom with `shellinertia`, which
    /// `check_bodies` refuses in MuJoCo's order.
    pub(crate) geom_shellinertia_on_mesh: Vec<bool>,
    /// Whether each geom is an SDF geom that names no mesh, which
    /// `check_bodies` refuses in MuJoCo's order.
    pub(crate) geom_sdf_names_no_mesh: Vec<bool>,
    /// Whether each geom is an SDF geom with a `<plugin>`, which this crate
    /// refuses where `discardvisual` keeps it (registry D-GEOM-SDF-PLUGIN).
    pub(crate) geom_sdf_plugin: Vec<bool>,
    /// The mesh each geom names, of any type, which `discardvisual` keeps
    /// with the geom a reference written "" binds.
    pub(crate) geom_mesh_named: Vec<Option<String>>,
    pub(crate) geom_contype: Vec<u32>,
    pub(crate) geom_conaffinity: Vec<u32>,
    pub(crate) geom_name: Vec<Option<String>>,
    /// Mesh index for each geom: a mesh geom's mesh, an SDF geom's where it
    /// names one, and a fitted primitive's; `None` for any other geom.
    pub(crate) geom_mesh: Vec<Option<usize>>,
    /// Solver reference parameters for each geom [timeconst, dampratio].
    pub(crate) geom_solref: Vec<[f64; 2]>,
    /// Solver impedance parameters for each geom [d0, d_width, width, midpoint, power].
    pub(crate) geom_solimp: Vec<[f64; 5]>,
    /// Contact priority per geom (MuJoCo mj_contactParam).
    pub(crate) geom_priority: Vec<i32>,
    /// Solver mixing weight per geom (MuJoCo mj_contactParam).
    pub(crate) geom_solmix: Vec<f64>,
    /// Contact margin per geom (broadphase + narrow-phase activation distance).
    pub(crate) geom_margin: Vec<f64>,
    /// Contact gap per geom (buffer zone within margin).
    pub(crate) geom_gap: Vec<f64>,
    /// Visualization group per geom (0–5).
    pub(crate) geom_group: Vec<i32>,
    /// RGBA color per geom [r, g, b, a].
    pub(crate) geom_rgba: Vec<[f64; 4]>,
    /// The material each geom takes ([`Model::geom_matid`]).
    pub(crate) geom_matid: Vec<Option<usize>>,
    /// Each material's colour ([`Model::mat_rgba`]).
    pub(crate) mat_rgba: Vec<[f64; 4]>,
    /// The index of each material the model keeps, by name: none where
    /// `discardvisual` deletes them.
    pub(crate) material_ids: HashMap<String, usize>,
    /// The material each mesh names, which a geom of it naming none takes.
    pub(crate) mesh_materials: HashMap<String, String>,
    /// Fluid interaction data per geom: 12 elements matching MuJoCo's `geom_fluid`.
    /// See §40 spec for layout: [interaction_coef, C_blunt, C_slender, C_ang, C_K, C_M,
    /// `virtual_mass[3]`, `virtual_inertia[3]`].
    pub(crate) geom_fluid: Vec<[f64; 12]>,

    // Mesh arrays (built from MJCF <asset><mesh> elements)
    /// Name-to-index lookup for mesh assets.
    pub(crate) mesh_name_to_id: HashMap<String, usize>,
    /// Mesh names (for Model).
    pub(crate) mesh_name: Vec<String>,
    /// Triangle mesh data with prebuilt BVH (Arc for cheap cloning).
    pub(crate) mesh_data: Vec<Arc<sim_core::mesh::TriangleMeshData>>,
    /// Each mesh's mass properties, computed once as it is built
    /// ([`mesh::mesh_mass_properties`]).
    pub(crate) mesh_props: Vec<mesh::MeshProps>,

    // Height field arrays (built from MJCF <asset><hfield> elements)
    /// Name-to-index lookup for hfield assets.
    pub(crate) hfield_name_to_id: HashMap<String, usize>,
    /// Hfield names (for Model).
    pub(crate) hfield_name: Vec<String>,
    /// Height field terrain data (Arc for cheap cloning).
    pub(crate) hfield_data: Vec<Arc<sim_core::HeightFieldData>>,
    /// Original MuJoCo size [x, y, z_top, z_bottom] per hfield asset.
    pub(crate) hfield_size: Vec<[f64; 4]>,
    /// Hfield index per geom (like geom_mesh).
    pub(crate) geom_hfield: Vec<Option<usize>>,
    /// SDF shape index per geom (like geom_mesh). Always `None` from MJCF: a
    /// shape of its own is given in code.
    pub(crate) geom_sdf: Vec<Option<usize>>,

    // Site arrays
    pub(crate) site_body: Vec<usize>,
    pub(crate) site_type: Vec<GeomType>,
    pub(crate) site_pos: Vec<Vector3<f64>>,
    pub(crate) site_quat: Vec<UnitQuaternion<f64>>,
    pub(crate) site_size: Vec<Vector3<f64>>,
    pub(crate) site_name: Vec<Option<String>>,
    /// Visualization group per site (0–5).
    pub(crate) site_group: Vec<i32>,
    /// RGBA color per site [r, g, b, a].
    pub(crate) site_rgba: Vec<[f64; 4]>,

    // World frame tracking (for free joint qpos0 initialization)
    // Stores accumulated world positions during tree traversal
    pub(crate) body_world_pos: Vec<Vector3<f64>>,
    pub(crate) body_world_quat: Vec<UnitQuaternion<f64>>,

    // Actuator arrays
    pub(crate) actuator_trntype: Vec<ActuatorTransmission>,
    pub(crate) actuator_dyntype: Vec<ActuatorDynamics>,
    pub(crate) actuator_trnid: Vec<[usize; 2]>,
    pub(crate) actuator_gear: Vec<[f64; 6]>,
    pub(crate) actuator_ctrllimited: Vec<bool>,
    pub(crate) actuator_ctrlrange: Vec<(f64, f64)>,
    pub(crate) actuator_forcelimited: Vec<bool>,
    pub(crate) actuator_forcerange: Vec<(f64, f64)>,
    pub(crate) actuator_name: Vec<Option<String>>,
    /// Each actuator's first activation, as `body_jnt_adr` holds a body's
    /// first joint.
    pub(crate) actuator_act_adr: Vec<usize>,
    pub(crate) actuator_act_num: Vec<usize>,
    pub(crate) actuator_gaintype: Vec<GainType>,
    pub(crate) actuator_biastype: Vec<BiasType>,
    pub(crate) actuator_dynprm: Vec<[f64; 10]>,
    pub(crate) actuator_gainprm: Vec<[f64; 9]>,
    pub(crate) actuator_biasprm: Vec<[f64; 9]>,
    pub(crate) actuator_lengthrange: Vec<(f64, f64)>,
    pub(crate) actuator_acc0: Vec<f64>,
    pub(crate) actuator_actlimited: Vec<bool>,
    pub(crate) actuator_actrange: Vec<(f64, f64)>,
    /// Each actuator's first fault in its ranges and muscle parameters, which
    /// `check_actuators` refuses.
    pub(crate) actuator_fault: Vec<Option<limits::ActuatorFault>>,
    /// Each actuator's first pair whose automatic range does not increase
    /// (`D-AUTO-RANGE`), refused after the keyframes.
    pub(crate) actuator_automatic: Vec<Option<limits::Pair>>,
    pub(crate) actuator_actearly: Vec<bool>,
    pub(crate) actuator_cranklength: Vec<f64>,
    pub(crate) actuator_nsample: Vec<i32>,
    pub(crate) actuator_interp: Vec<InterpolationType>,
    pub(crate) actuator_delay: Vec<f64>,

    // Total activation states (sum of actuator_act_num)
    pub(crate) na: usize,

    // Options
    pub(crate) timestep: f64,
    pub(crate) gravity: Vector3<f64>,
    pub(crate) wind: Vector3<f64>,
    pub(crate) magnetic: Vector3<f64>,
    pub(crate) density: f64,
    pub(crate) viscosity: f64,
    pub(crate) solver_iterations: usize,
    pub(crate) solver_tolerance: f64,
    pub(crate) impratio: f64,
    pub(crate) regularization: f64,
    pub(crate) friction_smoothing: f64,
    pub(crate) cone: u8,
    pub(crate) jacobian: JacobianType,
    pub(crate) ls_iterations: usize,
    pub(crate) ls_tolerance: f64,
    pub(crate) noslip_iterations: usize,
    pub(crate) noslip_tolerance: f64,
    pub(crate) disableflags: u32,
    pub(crate) enableflags: u32,
    pub(crate) disableactuator: u32,
    pub(crate) actuator_group: Vec<i32>,
    pub(crate) o_margin: f64,
    pub(crate) o_solref: [f64; 2],
    pub(crate) o_solimp: [f64; 5],
    pub(crate) o_friction: [f64; 5],
    pub(crate) integrator: Integrator,
    pub(crate) solver_type: SolverType,
    pub(crate) sleep_tolerance: f64,
    pub(crate) ccd_iterations: usize,
    pub(crate) ccd_tolerance: f64,
    pub(crate) sdf_iterations: usize,
    pub(crate) sdf_initpoints: usize,
    pub(crate) sdf_maxcontact: usize,

    // qpos0 values (built as we process joints)
    pub(crate) qpos0_values: Vec<f64>,
    /// Per joint, in order, its first qpos address and what MuJoCo 3.5.0
    /// writes from it into a keyframe's short `qpos` padding
    /// ([`Self::key_qpos_write`]); a write may run past the joint's own
    /// places, and a later joint's overwrites it.
    pub(crate) key_qpos_writes: Vec<(usize, Vec<f64>)>,
    /// The joints a cable makes, which take no class of the document's,
    /// each with the type a short keyframe's `qpos` is padded by
    /// ([`composite::Composites::cable_joints`]).
    pub(crate) cable_joints: HashMap<String, MjcfJointType>,
    /// Per mocap body, what MuJoCo pads a keyframe's short `mpos` and
    /// `mquat` with: its `pos` and `quat` as written, before any frame
    /// composes into them (`ExpandKeyframe`, `user_model.cc:4772-4797`).
    pub(crate) key_mocap_pad: Vec<([f64; 3], [f64; 4])>,
    // qpos_spring values (built as we process joints; per-DOF spring reference)
    pub(crate) qpos_spring_values: Vec<f64>,

    // Name to index lookups (for actuator wiring)
    pub(crate) joint_name_to_id: HashMap<String, usize>,
    pub(crate) body_name_to_id: HashMap<String, usize>,
    pub(crate) site_name_to_id: HashMap<String, usize>,
    pub(crate) geom_name_to_id: HashMap<String, usize>,

    // Actuator name lookup (for sensor wiring)
    pub(crate) actuator_name_to_id: HashMap<String, usize>,

    // Sensor/equality name lookup (§59)
    pub(crate) sensor_name_to_id: HashMap<String, usize>,
    pub(crate) eq_name_to_id: HashMap<String, usize>,
    /// Each document flex equality, for [`Self::check_equalities`].
    pub(crate) flex_equalities: Vec<equality::FlexEqualityRef>,
    /// The first flex equality, in index order, that MuJoCo makes and this
    /// crate refuses after the keyframes: a vertex equality (registry
    /// `D-FLEX-VERT-EQUALITY`).
    pub(crate) flex_equality_fault: Option<MjcfError>,
    /// The first flexcomp flex sim-core does not take (rule (c)), built with
    /// every vertex fixed and refused after the keyframes, with its flex id.
    pub(crate) flexcomp_fault: Option<(usize, MjcfError)>,
    /// The model's cameras' names, which a frame sensor's `objname` or
    /// `refname` names where its type is `camera`.
    pub(crate) camera_names: HashSet<String>,
    /// The model's materials' names, which a flex's `material` names.
    pub(crate) material_names: HashSet<String>,
    /// The first frame sensor of a camera, or in a camera's frame, or
    /// rangefinder on a camera, which MuJoCo makes and this crate refuses
    /// after the keyframes (`D-FRAME-SENSOR-CAMERA`, `D-RANGEFINDER-CAMERA`).
    pub(crate) camera_sensor_fault: Option<MjcfError>,
    /// The first frame sensor's unknown `reftype`, which MuJoCo loads and drops
    /// the reference with: refused last (`D-SENSOR-UNKNOWN-REFTYPE`).
    pub(crate) reftype_fault: Option<MjcfError>,
    /// The names of the model's objects of each type MuJoCo knows that is not
    /// a frame's but a mesh and a height field (`sensor::reference_names`),
    /// which a frame sensor's `refname` is looked up in where its `reftype`
    /// names that type; a mesh's and a height field's are the builder's maps'.
    pub(crate) reference_names: HashMap<&'static str, HashSet<String>>,
    /// The first spatial tendon's pulley of divisor 0, which MuJoCo loads and
    /// gives a length that is not finite: refused last
    /// (`D-TENDON-PULLEY-DIVISOR-ZERO`).
    pub(crate) pulley_divisor_fault: Option<MjcfError>,
    /// The jointless bodies made for pinned flexcomp points, in id order:
    /// MuJoCo has no such body, so the mass pipeline's bounds skip them.
    pub(crate) flex_stand_ins: Vec<usize>,

    // Tendon arrays (populated by process_tendons)
    pub(crate) tendon_name_to_id: HashMap<String, usize>,
    pub(crate) tendon_type: Vec<TendonType>,
    /// Each tendon's range as MuJoCo compiles it: `0 0` when unwritten.
    pub(crate) tendon_range: Vec<(f64, f64)>,
    pub(crate) tendon_limited: Vec<bool>,
    /// Each tendon's first `limited`/`range` fault, which `check_tendons`
    /// refuses.
    pub(crate) tendon_limit_fault: Vec<Option<limits::LimitFault>>,
    /// Whether MuJoCo limits each tendon's actuator force, its range as
    /// written (`0 0` when unwritten), and its first fault, which
    /// `check_tendons` refuses.
    pub(crate) tendon_actfrc_limited: Vec<bool>,
    pub(crate) tendon_actfrc_range: Vec<(f64, f64)>,
    pub(crate) tendon_actfrc_fault: Vec<Option<limits::LimitFault>>,
    pub(crate) tendon_stiffness: Vec<f64>,
    pub(crate) tendon_damping: Vec<f64>,
    pub(crate) tendon_armature: Vec<f64>,
    /// Each tendon's first path fault as MuJoCo's tendon compile meets it, a
    /// spatial tendon's ([`Self::spatial_path`]), named by
    /// [`Self::check_tendons`].
    pub(crate) tendon_path_fault: Vec<Option<MjcfError>>,
    pub(crate) tendon_frictionloss: Vec<f64>,
    pub(crate) tendon_solref_fri: Vec<[f64; 2]>,
    pub(crate) tendon_solimp_fri: Vec<[f64; 5]>,
    pub(crate) tendon_lengthspring: Vec<[f64; 2]>,
    pub(crate) tendon_length0: Vec<f64>,
    pub(crate) tendon_name: Vec<Option<String>>,
    pub(crate) tendon_solref_lim: Vec<[f64; 2]>,
    pub(crate) tendon_solimp_lim: Vec<[f64; 5]>,
    pub(crate) tendon_margin: Vec<f64>,
    pub(crate) tendon_num: Vec<usize>,
    pub(crate) tendon_adr: Vec<usize>,
    /// Visualization group per tendon (0–5).
    pub(crate) tendon_group: Vec<i32>,
    /// RGBA color per tendon [r, g, b, a].
    pub(crate) tendon_rgba: Vec<[f64; 4]>,
    pub(crate) wrap_type: Vec<WrapType>,
    pub(crate) wrap_objid: Vec<usize>,
    pub(crate) wrap_prm: Vec<f64>,
    pub(crate) wrap_sidesite: Vec<usize>,

    // Equality constraint arrays
    pub(crate) eq_type: Vec<EqualityType>,
    pub(crate) eq_obj1id: Vec<usize>,
    pub(crate) eq_obj2id: Vec<usize>,
    pub(crate) eq_objtype: Vec<MjObjectType>,
    pub(crate) eq_data: Vec<[f64; 11]>,
    pub(crate) eq_active: Vec<bool>,
    pub(crate) eq_solimp: Vec<[f64; 5]>,
    pub(crate) eq_solref: Vec<[f64; 2]>,
    pub(crate) eq_name: Vec<Option<String>>,

    // Sensor accumulation fields (populated by process_sensors)
    pub(crate) sensor_type: Vec<MjSensorType>,
    pub(crate) sensor_datatype: Vec<MjSensorDataType>,
    pub(crate) sensor_objtype: Vec<MjObjectType>,
    pub(crate) sensor_objid: Vec<usize>,
    pub(crate) sensor_reftype: Vec<MjObjectType>,
    pub(crate) sensor_refid: Vec<usize>,
    pub(crate) sensor_adr: Vec<usize>,
    pub(crate) sensor_dim: Vec<usize>,
    pub(crate) sensor_noise: Vec<f64>,
    pub(crate) sensor_cutoff: Vec<f64>,
    pub(crate) sensor_nsample: Vec<i32>,
    pub(crate) sensor_interp: Vec<InterpolationType>,
    pub(crate) sensor_delay: Vec<f64>,
    pub(crate) sensor_interval: Vec<(f64, f64)>,
    pub(crate) sensor_name_list: Vec<Option<String>>,
    pub(crate) nsensor: usize,
    pub(crate) nsensordata: usize,

    // Contact pairs / excludes (populated by process_contact)
    pub(crate) contact_pairs: Vec<ContactPair>,
    pub(crate) contact_pair_set: HashSet<(usize, usize)>,
    pub(crate) contact_excludes: Vec<(usize, usize)>,

    // Flex deformable body arrays (populated by process_flex_bodies)
    pub(crate) nflex: usize,
    pub(crate) nflexvert: usize,
    pub(crate) nflexedge: usize,
    pub(crate) nflexelem: usize,
    pub(crate) nflexhinge: usize,
    pub(crate) flex_name: Vec<Option<String>>,
    pub(crate) flex_dim: Vec<usize>,
    pub(crate) flex_vertadr: Vec<usize>,
    pub(crate) flex_vertnum: Vec<usize>,
    pub(crate) flex_damping: Vec<f64>,
    pub(crate) flex_friction: Vec<Vector3<f64>>,
    pub(crate) flex_condim: Vec<i32>,
    pub(crate) flex_margin: Vec<f64>,
    pub(crate) flex_gap: Vec<f64>,
    pub(crate) flex_radius: Vec<f64>,
    pub(crate) flex_priority: Vec<i32>,
    pub(crate) flex_solmix: Vec<f64>,
    pub(crate) flex_solref: Vec<[f64; 2]>,
    pub(crate) flex_solimp: Vec<[f64; 5]>,
    pub(crate) flex_bend_stiffness: Vec<f64>,
    pub(crate) flex_bend_damping: Vec<f64>,
    pub(crate) flex_young: Vec<f64>,
    pub(crate) flex_poisson: Vec<f64>,
    pub(crate) flex_thickness: Vec<f64>,
    pub(crate) flex_group: Vec<i32>,
    pub(crate) flex_rigid: Vec<bool>,
    pub(crate) flex_contype: Vec<u32>,
    pub(crate) flex_conaffinity: Vec<u32>,
    pub(crate) flex_selfcollide: Vec<FlexSelfCollide>,
    pub(crate) flex_internal: Vec<bool>,
    pub(crate) flex_activelayers: Vec<i32>,
    pub(crate) flex_passive: Vec<bool>,
    pub(crate) flex_edgestiffness: Vec<f64>,
    pub(crate) flex_edgedamping: Vec<f64>,
    pub(crate) flexvert_qposadr: Vec<usize>,
    pub(crate) flexvert_dofadr: Vec<usize>,
    pub(crate) flexvert_mass: Vec<f64>,
    pub(crate) flexvert_invmass: Vec<f64>,
    pub(crate) flexvert_radius: Vec<f64>,
    pub(crate) flexvert_flexid: Vec<usize>,
    pub(crate) flexvert_bodyid: Vec<usize>,
    pub(crate) flexvert_initial_pos: Vec<Vector3<f64>>,
    pub(crate) flexedge_vert: Vec<[usize; 2]>,
    pub(crate) flexedge_length0: Vec<f64>,
    pub(crate) flexedge_flexid: Vec<usize>,
    pub(crate) flexedge_rigid: Vec<bool>,
    pub(crate) flexedge_flap: Vec<[i32; 2]>,
    pub(crate) flex_bending: Vec<f64>,
    pub(crate) flex_bending_type: Vec<FlexBendingType>,
    pub(crate) flexedge_J_rownnz: Vec<usize>,
    pub(crate) flexedge_J_rowadr: Vec<usize>,
    pub(crate) flexedge_J_colind: Vec<usize>,
    pub(crate) flexelem_data: Vec<usize>,
    pub(crate) flexelem_dataadr: Vec<usize>,
    pub(crate) flexelem_datanum: Vec<usize>,
    pub(crate) flexelem_volume0: Vec<f64>,
    pub(crate) flexelem_flexid: Vec<usize>,
    pub(crate) flexhinge_vert: Vec<[usize; 4]>,
    pub(crate) flexhinge_angle0: Vec<f64>,
    pub(crate) flexhinge_flexid: Vec<usize>,

    // Per-element user data accumulation (§55, Spec C)
    pub(crate) body_user_raw: Vec<Vec<f64>>,
    pub(crate) geom_user_raw: Vec<Vec<f64>>,
    /// The bodies', joints', geoms', sites', tendons', actuators' and
    /// sensors' user data widths, the model's `nuser_*`: `<size>`'s count
    /// where written, kept where no object of the kind exists, else the
    /// longest array, as MuJoCo's `SetNuser` sizes them
    /// (`user_model.cc:1832-1878`, called at `:4926`) before the bodies
    /// compile (`:4933`) and before `fusestatic` fuses any (`:4937`); set by
    /// [`Self::finalize_user_data`].
    pub(crate) user_widths: [usize; 7],
    pub(crate) jnt_user_raw: Vec<Vec<f64>>,
    pub(crate) site_user_raw: Vec<Vec<f64>>,
    pub(crate) tendon_user_raw: Vec<Vec<f64>>,
    /// The tendons' user data width as written (`nuser_tendon`; `None` for
    /// -1, the longest), which [`Self::check_tendons`] holds each tendon's
    /// user data to.
    pub(crate) nuser_tendon: Option<usize>,
    pub(crate) actuator_user_raw: Vec<Vec<f64>>,
    pub(crate) sensor_user_raw: Vec<Vec<f64>>,
}

impl ModelBuilder {
    fn set_options(&mut self, option: &MjcfOption) {
        self.timestep = option.timestep;
        self.gravity = option.gravity;
        self.solver_iterations = option.iterations;
        self.solver_tolerance = option.tolerance;
        self.impratio = option.impratio;
        self.regularization = option.regularization;
        self.friction_smoothing = option.friction_smoothing;
        self.integrator = match option.integrator {
            MjcfIntegrator::Euler => Integrator::Euler,
            MjcfIntegrator::RK4 => Integrator::RungeKutta4,
            MjcfIntegrator::Implicit => Integrator::Implicit,
            MjcfIntegrator::ImplicitFast => Integrator::ImplicitFast,
            MjcfIntegrator::ImplicitSpringDamper => Integrator::ImplicitSpringDamper,
        };
        self.solver_type = match option.solver {
            MjcfSolverType::PGS => SolverType::PGS,
            MjcfSolverType::CG => SolverType::CG,
            MjcfSolverType::Newton => SolverType::Newton,
        };
        self.ls_iterations = option.ls_iterations;
        self.ls_tolerance = option.ls_tolerance;
        self.noslip_iterations = option.noslip_iterations;
        self.noslip_tolerance = option.noslip_tolerance;
        self.cone = match option.cone {
            MjcfConeType::Pyramidal => 0,
            MjcfConeType::Elliptic => 1,
        };
        self.jacobian = match option.jacobian {
            MjcfJacobianType::Dense => JacobianType::Dense,
            MjcfJacobianType::Sparse => JacobianType::Sparse,
            MjcfJacobianType::Auto => JacobianType::Auto,
        };
        self.magnetic = option.magnetic;
        self.wind = option.wind;
        self.density = option.density;
        self.viscosity = option.viscosity;
        self.sleep_tolerance = option.sleep_tolerance;
        self.ccd_iterations = option.ccd_iterations;
        self.ccd_tolerance = option.ccd_tolerance;
        self.sdf_iterations = option.sdf_iterations;
        self.sdf_initpoints = option.sdf_initpoints;
        self.disableactuator = option.actuatorgroupdisable;

        // The override parameters from `<option>`.
        self.o_margin = option.o_margin;
        if let Some(sr) = option.o_solref {
            self.o_solref = sr.over(self.o_solref);
        }
        if let Some(si) = option.o_solimp {
            self.o_solimp = si.over(self.o_solimp);
        }
        if let Some(fr) = option.o_friction {
            self.o_friction = fr.over(self.o_friction);
        }

        // Wire all flags from parsed MJCF to Model bitfields.
        apply_flags(&option.flag, &mut self.disableflags, &mut self.enableflags);
    }

    /// The tree's bodies', joints', geoms' and sites' user data sized
    /// (`nuser_*`, or the longest where it is -1, as MuJoCo's `SetNuser`
    /// sizes it before the bodies compile, `user_model.cc:4926`, `:4933`),
    /// each array checked
    /// against its width and padded to it, before `fusestatic` removes any
    /// body; the widths, for [`Self::finalize_user_data`].
    fn finalize_tree_user_data(&mut self, mjcf: &MjcfModel) -> Result<[usize; 4]> {
        let width = |nuser: i32| usize::try_from(nuser).ok();
        Ok([
            finalize_user_type(
                "body",
                "body",
                width(mjcf.nuser_body),
                &mut self.body_user_raw,
            )?,
            finalize_user_type(
                "joint",
                "jnt",
                width(mjcf.nuser_jnt),
                &mut self.jnt_user_raw,
            )?,
            finalize_user_type(
                "geom",
                "geom",
                width(mjcf.nuser_geom),
                &mut self.geom_user_raw,
            )?,
            finalize_user_type(
                "site",
                "site",
                width(mjcf.nuser_site),
                &mut self.site_user_raw,
            )?,
        ])
    }

    /// The user data of the elements made after the tree (a flexcomp's
    /// bodies and joints) padded to the tree's widths `tree`, and the
    /// tendons', actuators' and sensors' sized, checked and padded; the
    /// seven widths kept for the model ([`Self::user_widths`]).
    fn finalize_user_data(&mut self, mjcf: &MjcfModel, tree: [usize; 4]) -> Result<()> {
        let [body, jnt, geom, site] = tree;
        finalize_user_type("body", "body", Some(body), &mut self.body_user_raw)?;
        finalize_user_type("joint", "jnt", Some(jnt), &mut self.jnt_user_raw)?;
        finalize_user_type("geom", "geom", Some(geom), &mut self.geom_user_raw)?;
        finalize_user_type("site", "site", Some(site), &mut self.site_user_raw)?;
        let width = |nuser: i32| usize::try_from(nuser).ok();
        let tendon = finalize_user_type(
            "tendon",
            "tendon",
            width(mjcf.nuser_tendon),
            &mut self.tendon_user_raw,
        )?;
        let actuator = finalize_user_type(
            "actuator",
            "actuator",
            width(mjcf.nuser_actuator),
            &mut self.actuator_user_raw,
        )?;
        let sensor = finalize_user_type(
            "sensor",
            "sensor",
            width(mjcf.nuser_sensor),
            &mut self.sensor_user_raw,
        )?;
        self.user_widths = [body, jnt, geom, site, tendon, actuator, sensor];
        Ok(())
    }
}

/// For a single element type: its width `nuser` (the longest array where
/// `None`, `-1` written), each array checked against it and padded to it;
/// the width. `element` is the type's tag, `suffix` its `nuser_`
/// attribute's (`nuser_jnt`).
fn finalize_user_type(
    element: &str,
    suffix: &str,
    nuser: Option<usize>,
    raw: &mut [Vec<f64>],
) -> Result<usize> {
    // Below -1 is refused by validation (`check_user_sizes`).
    let nuser = if let Some(nuser) = nuser {
        for user in raw.iter() {
            if user.len() > nuser {
                return Err(MjcfError::invalid_value(
                    element,
                    "user",
                    format!("user data exceeds nuser_{suffix}={nuser}"),
                ));
            }
        }
        nuser
    } else {
        // Auto-size: max length across all elements
        raw.iter().map(|u| u.len()).max().unwrap_or(0)
    };

    // Pad all arrays to nuser length
    for user in raw.iter_mut() {
        user.resize(nuser, 0.0);
    }

    Ok(nuser)
}

/// Convert parsed `MjcfFlag` booleans into Model disable/enable bitfields.
///
/// Set or clear an enable flag bit based on a boolean.
#[inline]
fn set_enable(enableflags: &mut u32, bit: u32, value: bool) {
    if value {
        *enableflags |= bit;
    } else {
        *enableflags &= !bit;
    }
}

/// Disable flags: field `true` = feature enabled = bit NOT set.
/// Enable flags: field `true` = feature enabled = bit SET.
fn apply_flags(flag: &crate::types::MjcfFlag, disableflags: &mut u32, enableflags: &mut u32) {
    // Disable flags: field true = feature enabled = bit NOT set.
    if !flag.constraint {
        *disableflags |= DISABLE_CONSTRAINT;
    }
    if !flag.equality {
        *disableflags |= DISABLE_EQUALITY;
    }
    if !flag.frictionloss {
        *disableflags |= DISABLE_FRICTIONLOSS;
    }
    if !flag.limit {
        *disableflags |= DISABLE_LIMIT;
    }
    if !flag.contact {
        *disableflags |= DISABLE_CONTACT;
    }
    if !flag.spring {
        *disableflags |= DISABLE_SPRING;
    }
    if !flag.damper {
        *disableflags |= DISABLE_DAMPER;
    }
    if !flag.gravity {
        *disableflags |= DISABLE_GRAVITY;
    }
    if !flag.clampctrl {
        *disableflags |= DISABLE_CLAMPCTRL;
    }
    if !flag.warmstart {
        *disableflags |= DISABLE_WARMSTART;
    }
    if !flag.filterparent {
        *disableflags |= DISABLE_FILTERPARENT;
    }
    if !flag.actuation {
        *disableflags |= DISABLE_ACTUATION;
    }
    if !flag.refsafe {
        *disableflags |= DISABLE_REFSAFE;
    }
    if !flag.sensor {
        *disableflags |= DISABLE_SENSOR;
    }
    if !flag.midphase {
        *disableflags |= DISABLE_MIDPHASE;
    }
    if !flag.eulerdamp {
        *disableflags |= DISABLE_EULERDAMP;
    }
    if !flag.autoreset {
        *disableflags |= DISABLE_AUTORESET;
    }
    if !flag.nativeccd {
        *disableflags |= DISABLE_NATIVECCD;
    }
    if !flag.island {
        *disableflags |= DISABLE_ISLAND;
    }

    // Enable flags: field true = bit SET, field false = bit CLEARED.
    // Unlike disable flags (which only OR in bits), enable flags must
    // also clear bits to handle defaults like energy=true being overridden
    // by <flag energy="disable"/>.
    set_enable(enableflags, ENABLE_OVERRIDE, flag.override_contacts);
    set_enable(enableflags, ENABLE_ENERGY, flag.energy);
    set_enable(enableflags, ENABLE_FWDINV, flag.fwdinv);
    set_enable(enableflags, ENABLE_INVDISCRETE, flag.invdiscrete);
    set_enable(enableflags, ENABLE_MULTICCD, flag.multiccd);
    set_enable(enableflags, ENABLE_SLEEP, flag.sleep);

    // ENABLE_MULTICCD: MuJoCo's multi-contact for convex pairs (mjc_Convex).
    // DISABLE_NATIVECCD: sim-core refuses a model with it at make_data
    // (registry D-NATIVECCD); refusing the flag at load is Rigid-loading L47.
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::unwrap_used)]
mod tests {
    use crate::builder::mesh_file::tests::create_test_stl;
    use crate::builder::{load_model, load_model_from_file, model_from_mjcf};

    /// Test load_model_from_file with mesh geometry.
    #[test]
    fn test_load_model_from_file_with_mesh() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");

        // Create mesh file
        let mesh_path = temp_dir.path().join("cube.stl");
        create_test_stl(&mesh_path);

        // Create MJCF file referencing the mesh
        let mjcf_content = r#"
            <mujoco model="mesh_test">
                <asset>
                    <mesh name="cube_mesh" file="cube.stl"/>
                </asset>
                <worldbody>
                    <body name="cube" pos="0 0 1">
                        <geom type="mesh" mesh="cube_mesh" mass="1.0"/>
                    </body>
                </worldbody>
            </mujoco>
            "#;
        let mjcf_path = temp_dir.path().join("model.xml");
        std::fs::write(&mjcf_path, mjcf_content).unwrap();

        let result = load_model_from_file(&mjcf_path);
        assert!(
            result.is_ok(),
            "Should load model with mesh: {:?}",
            result.err()
        );
        let model = result.unwrap();
        assert_eq!(model.name, "mesh_test");
        assert_eq!(model.nmesh, 1);
        assert!(!model.mesh_data.is_empty());
    }

    /// Test model_from_mjcf with explicit base_path.
    #[test]
    fn test_model_from_mjcf_with_base_path() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");

        // Create mesh in subdirectory
        let assets_dir = temp_dir.path().join("assets");
        std::fs::create_dir_all(&assets_dir).unwrap();
        let mesh_path = assets_dir.join("shape.stl");
        create_test_stl(&mesh_path);

        // Parse MJCF referencing relative mesh path
        let mjcf = crate::parse_mjcf_str(
            r#"
            <mujoco model="base_path_test">
                <asset>
                    <mesh name="shape" file="assets/shape.stl"/>
                </asset>
                <worldbody>
                    <body name="obj" pos="0 0 1">
                        <geom type="mesh" mesh="shape" mass="1.0"/>
                    </body>
                </worldbody>
            </mujoco>
            "#,
        )
        .expect("Should parse MJCF");

        // Convert with base_path
        let result = model_from_mjcf(&mjcf, Some(temp_dir.path()));
        assert!(
            result.is_ok(),
            "Should convert with base_path: {:?}",
            result.err()
        );
    }

    // -- Include file integration tests --

    #[test]
    fn test_load_model_from_file_with_includes() {
        let dir = tempfile::tempdir().expect("tempdir");

        // Main model file
        std::fs::write(
            dir.path().join("main.xml"),
            r#"<mujoco model="included">
                <compiler angle="radian"/>
                <worldbody>
                    <include file="arm.xml"/>
                </worldbody>
                <include file="actuators.xml"/>
            </mujoco>"#,
        )
        .unwrap();

        // Body definitions
        std::fs::write(
            dir.path().join("arm.xml"),
            r#"<wrapper>
                <body name="link1" pos="0 0 0.5">
                    <joint name="j1" type="hinge" axis="0 1 0"/>
                    <geom type="capsule" size="0.05" fromto="0 0 0 0 0 0.5"/>
                </body>
            </wrapper>"#,
        )
        .unwrap();

        // Actuator definitions
        std::fs::write(
            dir.path().join("actuators.xml"),
            r#"<mujoco>
                <actuator>
                    <motor joint="j1" name="m1"/>
                </actuator>
            </mujoco>"#,
        )
        .unwrap();

        let model = load_model_from_file(dir.path().join("main.xml")).expect("should load");
        assert_eq!(model.name, "included");
        assert!(model.nbody >= 2, "should have world + link1");
        assert_eq!(model.njnt, 1, "should have 1 joint");
        assert_eq!(model.nu, 1, "should have 1 actuator");
    }

    /// An include from text is opened from the process's working directory
    /// (the crate's, in a test, which holds no `bodies.xml`).
    #[test]
    fn test_load_model_string_opens_includes_from_the_working_directory() {
        let result = load_model(
            r#"<mujoco>
                <worldbody>
                    <include file="bodies.xml"/>
                </worldbody>
            </mujoco>"#,
        );
        let err = result.unwrap_err();
        assert_eq!(
            err.to_string(),
            "include error: Error opening file 'bodies.xml' (line 3: worldbody > include)",
        );
    }

    // -- Hfield PNG loading tests (DT-3) --
    //
    // Gated under the `hfields` feature: these tests fabricate / consume PNG
    // assets via the `image` crate, which is only compiled in when the feature
    // is enabled. The feature-off counterpart `test_hfield_file_with_feature_off`
    // lives below and exercises the clear-error path.

    /// Create a minimal 3×3 grayscale PNG for testing.
    #[cfg(feature = "hfields")]
    fn create_test_png(path: &std::path::Path, width: u32, height: u32) {
        use image::{GrayImage, Luma};
        let mut img = GrayImage::new(width, height);
        // Fill with a gradient: row 0 = dark, last row = bright
        for y in 0..height {
            for x in 0..width {
                #[allow(clippy::cast_possible_truncation)]
                let val = ((y * 255) / height.max(1)) as u8;
                img.put_pixel(x, y, Luma([val]));
            }
        }
        img.save(path).expect("Failed to save test PNG");
    }

    #[cfg(feature = "hfields")]
    #[test]
    fn test_load_hfield_from_png_file() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");

        // Create a 4×3 PNG (width=4, height=3 → ncol=4, nrow=3)
        let png_path = temp_dir.path().join("terrain.png");
        create_test_png(&png_path, 4, 3);

        let mjcf_content = r#"
            <mujoco model="hfield_png_test">
                <asset>
                    <hfield name="terrain" file="terrain.png" size="1 1 0.5 0.1"/>
                </asset>
                <worldbody>
                    <geom type="hfield" hfield="terrain"/>
                </worldbody>
            </mujoco>
        "#;
        let mjcf_path = temp_dir.path().join("model.xml");
        std::fs::write(&mjcf_path, mjcf_content).unwrap();

        let model = load_model_from_file(&mjcf_path).expect("should load hfield from PNG");
        assert_eq!(model.nhfield, 1);
        assert_eq!(model.hfield_name[0], "terrain");
        // size should be preserved
        // Size values are parsed directly from MJCF — exact equality is correct here.
        #[allow(clippy::float_cmp)]
        {
            assert_eq!(model.hfield_size[0], [1.0, 1.0, 0.5, 0.1]);
        }
    }

    #[cfg(feature = "hfields")]
    #[test]
    fn test_load_hfield_from_png_with_meshdir() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");

        // Create PNG in subdirectory (hfields use meshdir for resolution)
        let assets_dir = temp_dir.path().join("hfields");
        std::fs::create_dir_all(&assets_dir).unwrap();
        let png_path = assets_dir.join("hill.png");
        create_test_png(&png_path, 5, 5);

        let mjcf_content = r#"
            <mujoco model="hfield_meshdir_test">
                <compiler meshdir="hfields"/>
                <asset>
                    <hfield name="hill" file="hill.png" size="2 2 1 0.1"/>
                </asset>
                <worldbody>
                    <geom type="hfield" hfield="hill"/>
                </worldbody>
            </mujoco>
        "#;
        let mjcf_path = temp_dir.path().join("model.xml");
        std::fs::write(&mjcf_path, mjcf_content).unwrap();

        let model = load_model_from_file(&mjcf_path).expect("should resolve via meshdir");
        assert_eq!(model.nhfield, 1);
    }

    #[cfg(feature = "hfields")]
    #[test]
    fn test_hfield_png_missing_file_error() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");

        let mjcf_content = r#"
            <mujoco model="hfield_missing">
                <asset>
                    <hfield name="gone" file="nonexistent.png" size="1 1 1 0.1"/>
                </asset>
                <worldbody/>
            </mujoco>
        "#;
        let mjcf_path = temp_dir.path().join("model.xml");
        std::fs::write(&mjcf_path, mjcf_content).unwrap();

        let result = load_model_from_file(&mjcf_path);
        assert!(result.is_err(), "should fail for missing PNG");
        assert!(
            result.unwrap_err().to_string().contains("not found"),
            "error should mention file not found"
        );
    }

    #[test]
    fn test_hfield_inline_elevation_still_works() {
        // Verify backward compatibility: inline elevation data still loads
        let result = load_model(
            r#"
            <mujoco model="hfield_inline">
                <asset>
                    <hfield name="flat" size="1 1 0.5 0.1"
                            nrow="2" ncol="2"
                            elevation="0 0 0 0"/>
                </asset>
                <worldbody>
                    <geom type="hfield" hfield="flat"/>
                </worldbody>
            </mujoco>
            "#,
        );
        assert!(
            result.is_ok(),
            "inline hfield should still work: {:?}",
            result.err()
        );
        let model = result.unwrap();
        assert_eq!(model.nhfield, 1);
    }

    /// A height field with no file and no grid has no data: MuJoCo 3.5.0
    /// refuses it as it compiles it, "hfield not specified" (measured), so it
    /// parses and is refused by the builder.
    #[test]
    fn a_height_field_with_no_data_is_refused_as_mujoco_refuses_it() {
        let xml =
            r#"<mujoco><asset><hfield name="bad" size="1 1 1 0.1"/></asset><worldbody/></mujoco>"#;
        assert!(crate::parse_mjcf_str(xml).is_ok());
        let error = load_model(xml).err().map(|e| e.to_string());
        assert_eq!(
            error.as_deref(),
            Some("hfield not specified (hfield 'bad')")
        );
    }

    #[cfg(feature = "hfields")]
    #[test]
    fn test_load_hfield_from_real_menagerie_png() {
        // Test with actual menagerie hfield PNG (166K, real-world terrain data)
        let model_path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../tests/assets/mujoco_menagerie/google_barkour_vb/scene_hfield_mjx.xml");
        if !model_path.exists() {
            // Skip if asset not available
            return;
        }
        let result = load_model_from_file(&model_path);
        // This may fail due to <include> of barkour_vb_mjx.xml, which is expected.
        // The important thing is that it doesn't panic on the PNG loading itself.
        // If includes are expanded, it should succeed.
        if let Ok(model) = result {
            assert!(model.nhfield >= 1, "should have at least 1 hfield");
        }
    }

    /// With the `hfields` feature off, file-source hfields surface a clear
    /// feature-disabled error (not a panic, not a silent fallback). Inline
    /// elevation height fields continue to work — covered by
    /// `test_hfield_inline_elevation_still_works` above, which is not gated.
    #[cfg(not(feature = "hfields"))]
    #[test]
    fn test_hfield_file_with_feature_off_returns_clear_error() {
        let result = load_model(
            r#"
            <mujoco model="hfield_feature_off">
                <asset>
                    <hfield name="terrain" file="anywhere.png" size="1 1 0.5 0.1"/>
                </asset>
                <worldbody>
                    <geom type="hfield" hfield="terrain"/>
                </worldbody>
            </mujoco>
            "#,
        );
        assert!(
            result.is_err(),
            "file-source hfield must error with feature off"
        );
        let err = result.unwrap_err().to_string();
        assert!(
            err.contains("hfields") && err.contains("feature"),
            "error should name the disabled feature: {err}"
        );
    }

    // ── DT-85: Flex contact runtime attributes ──────────────────────────

    #[test]
    fn test_flex_contact_runtime_attrs_parsed() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");
        let mjcf_path = temp_dir.path().join("flex_contact.xml");
        std::fs::write(
            &mjcf_path,
            r#"
            <mujoco>
              <worldbody>
                <body pos="0 0 1">
                  <geom type="sphere" size="0.01" mass="0.1"/>
                </body>
                <body name="test_flex_v0" pos="0 0 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v1" pos="1 0 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v2" pos="0 1 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v3" pos="1 1 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
              </worldbody>
              <deformable>
                <flex name="test_flex" dim="2" body="test_flex_v0 test_flex_v1 test_flex_v2 test_flex_v3" element="0 1 2  1 2 3">
                  <contact internal="false" activelayers="3"
                           vertcollide="true" passive="false"/>
                  <elasticity young="1e6"/>
                </flex>
              </deformable>
            </mujoco>
            "#,
        )
        .unwrap();
        let model = load_model_from_file(&mjcf_path).expect("should load flex contact attrs");
        assert_eq!(model.nflex, 1);
        assert!(!model.flex_internal[0], "internal should be false");
        assert_eq!(model.flex_activelayers[0], 3);
        // Read, and on a `<flex>` it makes no geom, as MuJoCo's (measured:
        // one geom on this document); only a flexcomp's vertices get spheres.
        let xml = std::fs::read_to_string(&mjcf_path).unwrap();
        let mjcf = crate::parser::parse_mjcf_str(&xml).unwrap();
        assert!(mjcf.flex[0].vertcollide, "vertcollide should be true");
        assert_eq!(model.ngeom, 1);
        assert!(!model.flex_passive[0], "passive should be false");
    }

    /// A flex's contact defaults are MuJoCo 3.5.0's (`mjs_defaultFlex`,
    /// `user/user_init.c:211-232`): no internal collision, one active layer,
    /// no vertex collision, not passive.
    #[test]
    fn test_flex_contact_runtime_attrs_defaults() {
        let temp_dir = tempfile::tempdir().expect("Failed to create temp dir");
        let mjcf_path = temp_dir.path().join("flex_contact_defaults.xml");
        std::fs::write(
            &mjcf_path,
            r#"
            <mujoco>
              <worldbody>
                <body pos="0 0 1">
                  <geom type="sphere" size="0.01" mass="0.1"/>
                </body>
                <body name="test_flex_v0" pos="0 0 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v1" pos="1 0 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v2" pos="0 1 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
                <body name="test_flex_v3" pos="1 1 0"><joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="0.001" diaginertia="1e-15 1e-15 1e-15"/></body>
              </worldbody>
              <deformable>
                <flex name="test_flex" dim="2" body="test_flex_v0 test_flex_v1 test_flex_v2 test_flex_v3" element="0 1 2  1 2 3">
                  <contact/>
                  <elasticity young="1e6"/>
                </flex>
              </deformable>
            </mujoco>
            "#,
        )
        .unwrap();
        let model =
            load_model_from_file(&mjcf_path).expect("should load flex contact with defaults");
        assert_eq!(model.nflex, 1);
        assert!(!model.flex_internal[0], "internal default should be false");
        assert_eq!(model.flex_activelayers[0], 1);
        let xml = std::fs::read_to_string(&mjcf_path).unwrap();
        let mjcf = crate::parser::parse_mjcf_str(&xml).unwrap();
        assert!(
            !mjcf.flex[0].vertcollide,
            "vertcollide default should be false"
        );
        assert!(!model.flex_passive[0], "passive default should be false");
    }
}
