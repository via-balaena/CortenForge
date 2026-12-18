//! Pure-Rust MuJoCo 4.1+ model inspection and forward rollout MCP tools
//! powered by `cortenforge::sim`.

use cortenforge::sim::bridge::{self, views};
use cortenforge::sim::mujoco::{self, MjData, MjModel};
use serde::Deserialize;
use serde_json::{Value, json};

use crate::sandbox::SandboxError;
use crate::tools::{McpTool, ToolContext, ToolError, json_f64, json_f64_slice, parse_args};

/// Maximum simulation steps permitted in a single `sim_step_rollout` call.
pub const MAX_SIM_STEPS: usize = 100_000;
/// Maximum trajectory samples returned by `sim_step_rollout`.
pub const MAX_TRAJECTORY_SAMPLES: usize = 1_000;
/// Maximum total serialized `qpos + qvel` scalars across all trajectory samples.
const MAX_TRAJECTORY_SCALARS: usize = 1_000_000;
/// Maximum MuJoCo data arena size permitted in sandboxed MCP calls (64 `MiB`).
const MAX_SIM_ARENA_BYTES: u32 = 64 * 1024 * 1024;
/// Maximum narrowphase `np.conbuffer` + `np.flexbuffer` heap bytes permitted (32 `MiB`).
const MAX_SIM_CONBUFFER_BYTES: u64 = 32 * 1024 * 1024;
/// Maximum bodies permitted in a compiled model (bounds `O(nbody^2)` collision scratch to `~1.6 MiB`).
const MAX_SIM_BODIES: i64 = 512;
/// Maximum geoms permitted in a compiled model (bounds narrowphase pairs and BVH midphase).
const MAX_SIM_GEOMS: i64 = 512;
/// Maximum bodies permitted when `<compiler fusestatic="true"/>` is active (`O(B^2)` fusion).
const MAX_XML_FUSESTATIC_BODIES: u64 = 256;
/// Maximum velocity DOFs (`nv`) permitted in a compiled model.
const MAX_SIM_NV: i64 = 2_000;
/// Weight converting one expensive geometric op (`ray_triangle`, GJK, Hausdorff, prism) to FMA units.
const GEOM_OP_WORK_WEIGHT: u64 = 25;
/// Maximum FMA-normalized work units in a single validation/inspection simulation step.
const MAX_SIM_STEP_WORK: u64 = 50_000_000;
/// Maximum cumulative FMA-normalized work units across `<lengthrange>` or `sim_step_rollout`.
const MAX_SIM_ROLLOUT_WORK: u64 = 200_000_000;
/// Maximum sites permitted in a compiled model.
const MAX_XML_SITES: u64 = 5_000;
/// Maximum cameras or lights permitted in a compiled model.
const MAX_XML_CAMERAS_OR_LIGHTS: u64 = 1_000;
/// Maximum tendons, actuators, sensors, or equalities permitted in a model.
const MAX_XML_GLOBAL_OBJECTS: u64 = 2_000;
/// Maximum explicit contact `<pair>` entries permitted in a model.
const MAX_XML_PAIRS: u64 = 512;
/// Maximum cumulative `<replicate count="..."/>` active nesting multiplier.
const MAX_XML_REPLICATE_PRODUCT: u64 = 1_024;
/// Maximum single dimension (`nrow` or `ncol`) on `<hfield>`.
const MAX_XML_HFIELD_DIM: u64 = 512;
/// Maximum cumulative `<hfield nrow * ncol>` grid cells permitted in MJCF.
const MAX_XML_HFIELD_CELLS: u64 = 65_536;
/// Maximum single dimension (`width` or `height`) on a 2D `<texture>`.
const MAX_XML_TEXTURE_DIM: u64 = 4_096;
/// Maximum width on a cube/skybox `<texture>` (`6 * w * w` texels).
const MAX_XML_CUBE_TEXTURE_DIM: u64 = 1_024;
/// Maximum cumulative `<texture>` texels permitted across an MJCF model.
const MAX_XML_TEXTURE_PIXELS: u64 = 4_000_000;
/// Maximum cumulative `<flexcomp>` point/lattice nodes permitted in MJCF.
const MAX_XML_FLEXCOMP_POINTS: u64 = 1_000;
/// Maximum `<size nstack="..." nuserdata="..."/>` scalar count (8 `MiB` of `f64`).
const MAX_XML_SIZE_SCALARS: u64 = 1_000_000;
/// Maximum `<size njmax="..."/>` constraint rows (bounds quadratic `njmax^2` arena).
const MAX_XML_NJMAX: u64 = 1_000;
/// Maximum `<size nconmax="..."/>` contact buffer entries.
const MAX_XML_NCONMAX: u64 = 2_000;
/// Maximum `<size nkey="..."/>` or `<keyframe>` key count.
const MAX_XML_NKEY: u64 = 1_000;
/// Maximum `<size nuser_*="..."/>` per-element user scalar count.
const MAX_XML_NUSER: u64 = 1_024;
/// Maximum cumulative `*_user` and keyframe buffer bytes (16 `MiB`).
const MAX_XML_AUX_BUFFER_BYTES: u64 = 16 * 1024 * 1024;
/// Maximum scalars on a single `<custom><numeric size="..."/>` element.
const MAX_XML_NUMERIC_SINGLE: u64 = 10_000;
/// Maximum cumulative `<custom><numeric>` scalars across a model.
const MAX_XML_NUMERIC_TOTAL: u64 = 100_000;
/// Maximum procedural `<mesh builtin="..."/>` elements in a model.
const MAX_XML_BUILTIN_MESHES: u64 = 32;
/// Maximum `<mesh>` asset elements permitted in a model.
const MAX_XML_MESH_COUNT: u64 = 512;
/// Maximum vertices on a single `<mesh>` (bounds `O(V^2)` convex hull & coplanar polygon merge).
const MAX_XML_MESH_VERTICES_SINGLE: u64 = 2_048;
/// Maximum cumulative inline + procedural `<mesh>` vertices permitted in a model.
const MAX_XML_TOTAL_MESH_VERTICES: u64 = 16_384;
/// Maximum cumulative inline `<mesh face>` triangles permitted in a model.
const MAX_XML_TOTAL_MESH_FACES: u64 = 32_768;
/// Maximum cumulative `sum(V_i^2) * compile_passes` mesh hull compilation budget (`2_048^2`).
const MAX_XML_MESH_HULL_WORK: u64 = 4_194_304;
/// Maximum compile-time SDF mesh octree depth (matches runtime `OCT_STOP_DEPTH = 4`).
const MAX_SIM_SDF_OCTREE_DEPTH: i32 = 4;
/// Maximum `<geom type="sdf"/>` elements permitted in a model (bounds 3D octree builds).
const MAX_XML_SDF_GEOMS: u64 = 2;
/// Maximum vertices on a `<mesh>` when `<geom type="sdf"/>` is present.
const MAX_XML_SDF_MESH_VERTICES: u64 = 64;
/// Maximum faces on a `<mesh>` when `<geom type="sdf"/>` is present (bounds octree BFS & SDF eval).
const MAX_XML_SDF_MESH_FACES: u64 = 64;
/// Maximum `faces * sdf_geoms * compile_passes` SDF octree compilation budget.
const MAX_XML_SDF_WORK: u64 = 64;
/// Maximum estimated per-step `<rangefinder>` raycast work (`rays * geoms * geom_complexity`).
const MAX_XML_RAYCAST_OPS: u64 = 2_000_000;
/// Maximum estimated per-step geometric distance / tactile sensor work.
const MAX_XML_SENSOR_WORK: u64 = 2_000_000;
/// Maximum `<option *iterations / sdf_initpoints>` count to prevent CPU exhaustion.
const MAX_XML_OPTION_ITERATIONS: u64 = 1_000;
/// Maximum `<option ccd_iterations>` count (bounds `O(ccd_iterations^2)` EPA face scans).
const MAX_XML_CCD_ITERATIONS: u64 = 100;
/// Maximum `<texture>` elements permitted in an MJCF model.
const MAX_XML_TEXTURES: usize = 256;
/// Maximum single dimension (`width` or `height`) on a `<camera resolution="..."/>`.
const MAX_XML_CAMERA_DIM: u64 = 1_024;
/// Maximum pixel count (`w * h`) on a `<camera resolution="..."/>`.
const MAX_XML_CAMERA_PIXELS: u64 = 65_536;
/// Maximum `actdim` permitted on a single actuator.
const MAX_XML_ACTUATOR_DIM: u64 = 64;
/// Maximum cumulative actuator activation states (`na`) across a model.
const MAX_XML_TOTAL_NA: u64 = 4_096;
/// Maximum `dim` or `num` permitted on a single `<sensor>` child.
const MAX_XML_SENSOR_DIM: u64 = 1_024;
/// Maximum cumulative `sensordata` scalars across a model (`512 KiB`).
const MAX_XML_TOTAL_SENSORDATA: u64 = 65_536;
/// Maximum cumulative raycasts across all camera `<rangefinder>` sensors.
const MAX_XML_RANGEFINDER_RAYS: u64 = 16_384;
/// Maximum `nsample` history entries on a single sensor or actuator.
const MAX_XML_HISTORY_NSAMPLE: u64 = 4_096;
/// Maximum cumulative `data.history` scalars across a model (`512 KiB`).
const MAX_XML_TOTAL_HISTORY: u64 = 65_536;
/// Maximum cumulative tendon wrap entries (`nwrap`) or `<tuple>` elements across a model.
const MAX_XML_TENDON_WRAPS: u64 = 10_000;
/// Maximum consecutive `<geom>` wraps in a `<tendon><spatial>` (bounds `O(m^2)` scratch & `O(m^3)` `chain_dp`).
const MAX_XML_SPATIAL_GEOM_RUN: u64 = 8;
/// Maximum `element` tokens on a single `<flex>` or `<flexcomp>` (4,000 tets).
const MAX_XML_FLEX_ELEMENTS_SINGLE: u64 = 16_000;
/// Maximum cumulative `element` / attribute tokens across all `<flex>` / `<flexcomp>` elements.
const MAX_XML_FLEX_ELEMENTS_TOTAL: u64 = 32_000;
/// Maximum interpolated (`trilinear`/`quadratic`) flex cells (bounds compile-time FCM quadrature & Jacobi eigendecomp).
const MAX_XML_INTERP_FLEX_CELLS: u64 = 16;
/// Maximum cumulative `<skin>` geometry/weight tokens across a model.
const MAX_XML_SKIN_TOKENS_TOTAL: u64 = 64_000;
/// Maximum bidirectional integration steps per actuator in `<compiler><lengthrange>`.
const MAX_XML_LENGTHRANGE_STEPS: u32 = 4_000;
/// Maximum cumulative `<compiler><lengthrange>` integration steps across all targeted actuators.
const MAX_XML_LENGTHRANGE_TOTAL_STEPS: u64 = 50_000;
/// Maximum cumulative sparse Jacobian / mass-matrix non-zeros (`nJmom`, `nJfe`, `nJten`, `nM`, `nD`, `nC`, `nB`).
const MAX_SIM_SPARSE_NNZ: u64 = 2_000_000;
/// Maximum `<frame>` elements permitted after `<replicate>` expansion.
const MAX_XML_FRAMES: u64 = 10_000;
/// Maximum total XML elements cloned inside `<replicate>` blocks.
const MAX_XML_REPLICATED_TAGS: u64 = 50_000;
/// Maximum `<replicate>` elements permitted in a single model.
const MAX_XML_REPLICATES: u64 = 128;
/// Maximum `<replicate>` nesting depth permitted in a single model.
const MAX_XML_REPLICATE_DEPTH: usize = 4;
/// Maximum byte length of `<replicate sep="..."/>`.
const MAX_XML_SEP_BYTES: usize = 32;
/// Maximum byte length of non-data-array XML attributes (identifiers, references, scalar attrs).
const MAX_XML_IDENT_BYTES: usize = 256;
/// Maximum XML element nesting depth (prevents recursive parser stack overflow).
const MAX_XML_DEPTH: usize = 64;
/// Maximum `<default>` nesting depth.
const MAX_XML_DEFAULT_DEPTH: usize = 16;
/// Maximum `<default>` elements permitted in a single model.
const MAX_XML_DEFAULTS: u64 = 256;
/// Maximum `<material>` elements permitted in a single model.
const MAX_XML_MATERIALS: u64 = 1_024;
/// Maximum `<hfield>` elements permitted in a single model.
const MAX_XML_HFIELDS: u64 = 256;
/// Maximum `<flex>` elements permitted after `<replicate>` expansion.
const MAX_XML_FLEXES: u64 = 256;
/// Maximum `<skin>` elements permitted after `<replicate>` expansion.
const MAX_XML_SKINS: u64 = 256;
/// Maximum URDF `<link>` elements permitted in a single model (bounds tree assembly & drop depth).
const MAX_XML_URDF_LINKS: u64 = 256;
/// Maximum attributes permitted on a single XML opening tag (prevents `O(A^2)` duplicate scans).
const MAX_XML_ATTRS_PER_TAG: usize = 128;
/// Maximum total XML opening tags permitted in a single document.
const MAX_XML_TOTAL_TAGS: u64 = 100_000;

fn catch_sim_panic<T, F>(context: &str, f: F) -> Result<T, ToolError>
where
    F: FnOnce() -> Result<T, ToolError>,
{
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(res) => res,
        Err(payload) => {
            let msg = payload
                .downcast_ref::<&str>()
                .copied()
                .or_else(|| payload.downcast_ref::<String>().map(String::as_str))
                .unwrap_or("unexpected internal simulation panic");
            Err(ToolError::Execution(format!("{context}: {msg}")))
        }
    }
}

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum SolverKind {
    #[default]
    Newton,
    Cg,
    Pgs,
}

#[derive(Clone, Copy, Default)]
struct SolverMode {
    kind: SolverKind,
    is_discrete: bool,
    primalnoslip: bool,
    diagexact: bool,
}

#[derive(Clone, Copy, Default)]
struct XmlStepWorkProfile {
    /// Expensive geometric sensor/raycast ops per step (`ray_triangle`, GJK, Hausdorff).
    sensor_geom_ops: u64,
    /// Expensive geometric collision ops per step (hfield prism pairs, SDF octree, base pairs).
    collision_geom_ops: u64,
    /// FMA-scale convex CCD/EPA & mesh collision work per step.
    collision_fma_work: u64,
    /// Deterministic non-contact constraint rows (`6 * neq + flex_eq_rows + joints + tendons`).
    det_nefc: u64,
    /// Pre-compile upper bound on active constraint rows (fallback if `CnstrFull` zeroes `data.nefc`).
    step_nefc: u64,
    /// Effective kinematic-chain DOF depth (`factor_i` / `factor_lu_sparse` block size).
    eff_chain_dofs: u64,
    /// Effective Hessian clique width (`primal_factor_h` Cholesky width).
    eff_clique: u64,
    /// Effective `efc_J` row width (`nv` in dense mode, `eff_clique` in sparse mode).
    efc_j_width: u64,
    /// Expanded count of `*limit{pos,vel,frc}` sensors (each scans `0..nefc` per step).
    eff_limit_sensors: u64,
    /// Interpolated flex per-pass matvec FMAs (also charged per `discrete` PCG/SGS iteration).
    eff_interp_flex_work: u64,
    /// Per-stage non-solver work (`smooth_vel`/`rne_vel`, `transmission`, tendons, `adhesion`, flex interp).
    stage_extra_work: u64,
    /// Solver and `<option><flag>` mode governing per-step solver work.
    solver_mode: SolverMode,
    /// Collision passes per step (`4` for `RK4`, `1` otherwise).
    collision_stages: u64,
    /// Integrator stages per step (`4` for `RK4`, `1` otherwise; `+1` when `fwdinv` is enabled).
    integrator_stages: u64,
}

fn load_model_from_args(
    ctx: &ToolContext<'_>,
    xml: Option<&str>,
    path: Option<&str>,
    format: Option<&str>,
) -> Result<(MjModel, XmlStepWorkProfile), ToolError> {
    let fmt = format.unwrap_or("mjcf");
    if fmt != "mjcf" && fmt != "urdf" {
        return Err(ToolError::InvalidInput(format!(
            "`format` must be `mjcf` or `urdf`, got `{fmt}`"
        )));
    }
    let source_xml = match (xml, path) {
        (Some(inline), None) => {
            if (inline.len() as u64) > ctx.max_file_bytes() {
                return Err(SandboxError::FileTooLarge {
                    path: "<inline xml>".to_owned(),
                    max_bytes: ctx.max_file_bytes(),
                }
                .into());
            }
            inline.to_owned()
        }
        (None, Some(rel_path)) => ctx
            .root()
            .read_to_string_limited(rel_path, ctx.max_file_bytes())?,
        (Some(_), Some(_)) => {
            return Err(ToolError::InvalidInput(
                "specify either `xml` or `path`, not both".to_owned(),
            ));
        }
        (None, None) => {
            return Err(ToolError::InvalidInput(
                "must provide either inline `xml` or workspace `path`".to_owned(),
            ));
        }
    };

    let is_urdf = fmt == "urdf";
    let work_profile = reject_unsafe_xml(&source_xml, is_urdf)?;

    let model = catch_sim_panic(&format!("failed to compile {fmt} model"), || {
        let mut spec = if is_urdf {
            mujoco::parse_urdf_str(&source_xml)
        } else {
            mujoco::parse_xml_str(&source_xml, None)
        }
        .map_err(|e| ToolError::Execution(format!("failed to compile {fmt} model: {e}")))?;
        // Belt-and-suspenders post-parse flag checks mirroring XML guards before `compile_spec`.
        let enable_flags =
            mujoco::EnableFlags::from_bits_retain(spec.option.enableflags.cast_unsigned());
        if enable_flags.contains(mujoco::EnableFlags::SLEEP) {
            return Err(ToolError::InvalidInput(
                "`<option><flag sleep=\"enable\"/>` is disabled in sandboxed MCP mode".to_owned(),
            ));
        }
        if enable_flags.contains(mujoco::EnableFlags::SPECULATIVE) {
            return Err(ToolError::InvalidInput(
                "`<option><flag speculative=\"enable\"/>` is disabled in sandboxed MCP mode"
                    .to_owned(),
            ));
        }
        if spec.option.integrator == (mujoco::Integrator::Discrete as i32)
            && enable_flags.contains(mujoco::EnableFlags::IPC)
        {
            return Err(ToolError::InvalidInput(
                "`integrator=\"discrete\"` with `<flag ipc=\"enable\"/>` is disabled in sandboxed MCP mode"
                    .to_owned(),
            ));
        }
        // Runtime SDF collision (`OCT_STOP_DEPTH = 4`) descends at most depth 4; clamping
        // `octree_maxdepth` avoids 64x compile-time depth-6 octree heap/CPU amplification.
        for mesh in &mut spec.meshes {
            mesh.octree_maxdepth = mesh.octree_maxdepth.clamp(0, MAX_SIM_SDF_OCTREE_DEPTH);
        }
        mujoco::compile_spec(&spec, None)
            .map_err(|e| ToolError::Execution(format!("failed to compile {fmt} model: {e}")))
    })?;
    Ok((model, work_profile))
}

fn make_checked_data(model: &MjModel) -> Result<MjData, ToolError> {
    if model.nbody > MAX_SIM_BODIES {
        return Err(ToolError::Execution(format!(
            "compiled model has {} bodies, exceeding safety limit ({MAX_SIM_BODIES})",
            model.nbody
        )));
    }
    if model.ngeom > MAX_SIM_GEOMS {
        return Err(ToolError::Execution(format!(
            "compiled model has {} geoms, exceeding safety limit ({MAX_SIM_GEOMS})",
            model.ngeom
        )));
    }
    if model.nv > MAX_SIM_NV {
        return Err(ToolError::Execution(format!(
            "compiled model has {} velocity DOFs, exceeding safety limit ({MAX_SIM_NV})",
            model.nv
        )));
    }
    if model.narena > i64::from(MAX_SIM_ARENA_BYTES) {
        return Err(ToolError::Execution(format!(
            "compiled model arena ({} bytes) exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)",
            model.narena
        )));
    }
    let max_nnz = i64::try_from(MAX_SIM_SPARSE_NNZ).unwrap_or(2_000_000);
    for (label, count) in [
        ("nJmom", model.nJmom),
        ("nJfe", model.nJfe),
        ("nJten", model.nJten),
        ("nM", model.nM),
        ("nD", model.nD),
        ("nC", model.nC),
        ("nB", model.nB),
    ] {
        if count > max_nnz {
            return Err(ToolError::Execution(format!(
                "compiled model sparse dimension `{label}` ({count}) exceeds safety limit ({MAX_SIM_SPARSE_NNZ})"
            )));
        }
    }
    catch_sim_panic("failed to allocate simulation data", || {
        mujoco::try_make_data(model)
            .map_err(|e| ToolError::Execution(format!("failed to allocate simulation data: {e}")))
    })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum XmlSection {
    Actuator,
    Sensor,
    Tendon,
    Equality,
    Contact,
    Keyframe,
    Custom,
    Default,
}

#[derive(Debug, Clone, Copy)]
struct PendingTexture {
    width: Option<u64>,
    height: Option<u64>,
    explicit_is_2d: Option<bool>,
}

#[derive(Default)]
#[allow(clippy::struct_excessive_bools)]
struct XmlSafetyState {
    is_urdf: bool,
    saw_root: bool,
    tag_stack: Vec<String>,
    /// Stack of `(count, tag_depth, sep_bytes)` for enclosing `<replicate>` blocks.
    replicate_stack: Vec<(u64, usize, u64)>,
    section_stack: Vec<(XmlSection, usize)>,
    total_tags: u64,
    total_replicates: u64,
    /// Cumulative product of every `<replicate count="..."/>` in the document
    /// (bounds both nested expansion and sibling `c^k` cross-product cloning).
    total_replicate_product: u64,
    total_replicated_tags: u64,
    replicated_sep_bytes: u64,
    expanded_inline_replicate_attr_bytes: u64,
    raw_replicable_attr_bytes: u64,
    total_defaults: u64,
    total_materials: u64,
    total_hfields: u64,
    total_texts: u64,
    raw_flexes: u64,
    raw_skins: u64,
    total_frames: u64,
    total_bodies: u64,
    total_joints: u64,
    explicit_joint_dofs: u64,
    default_typed_joints: u64,
    body_dof_stack: Vec<(u64, u64, usize)>,
    max_body_depth: u64,
    active_chain_explicit_dofs: u64,
    active_chain_untyped_joints: u64,
    max_chain_explicit_dofs: u64,
    max_chain_untyped_joints: u64,
    flexcomp_dofs: u64,
    total_geoms: u64,
    total_sdf_geoms: u64,
    default_geom_is_sdf: bool,
    total_hfield_geoms: u64,
    default_geom_is_hfield: bool,
    total_mesh_geoms: u64,
    default_geom_is_mesh: bool,
    total_ccd_geoms: u64,
    default_geom_is_ccd: bool,
    total_non_sphere_geoms: u64,
    default_geom_non_sphere: bool,
    total_fluid_ellipsoid_geoms: u64,
    default_geom_fluid_ellipsoid: bool,
    constrained_explicit_joint_rows: u64,
    constrained_untyped_joints: u64,
    default_joint_constrained: bool,
    last_urdf_joint_dofs: u64,
    total_sites: u64,
    saw_mesh_site: bool,
    total_cameras: u64,
    total_lights: u64,
    raw_tendons: u64,
    raw_wraps: u64,
    cur_spatial_geom_run: u64,
    raw_spatial_chain_ops: u64,
    has_tendon_armature: bool,
    has_tendon_actfrclimit: bool,
    has_act_damp_or_arm: bool,
    has_adhesion: bool,
    raw_actuators: u64,
    raw_wide_actuators: u64,
    default_actuator_is_wide: bool,
    raw_body_actuators: u64,
    default_actuator_is_body: bool,
    raw_lr_actuators: u64,
    default_actuator_is_lr: bool,
    explicit_raw_na: u64,
    untyped_raw_actuators: u64,
    max_default_actdim: u64,
    untyped_nsample_actuators: u64,
    max_default_act_nsample: u64,
    raw_sensors: u64,
    raw_sensordata: u64,
    raw_history_scalars: u64,
    raw_site_rangefinders: u64,
    raw_body_distance_sensors: u64,
    raw_geom_distance_sensors: u64,
    raw_insidesite_body_enclosed: u64,
    raw_insidesite_single_enclosed: u64,
    raw_insidesite_other: u64,
    raw_touch_sensors: u64,
    raw_contact_sensors: u64,
    raw_tendonactfrc_sensors: u64,
    raw_limit_sensors: u64,
    rangefinder_cam_sensors: Vec<u64>,
    tactile_sensors: Vec<u64>,
    max_camera_pixels: u64,
    raw_equalities: u64,
    raw_flex_equalities: u64,
    raw_pairs: u64,
    raw_excludes: u64,
    raw_tuples: u64,
    raw_tuple_elements: u64,
    total_keys: u64,
    explicit_memory_bytes: Option<u64>,
    explicit_njmax: Option<u64>,
    explicit_nconmax: Option<u64>,
    explicit_nstack: u64,
    nuser_body: u64,
    nuser_jnt: u64,
    nuser_geom: u64,
    nuser_site: u64,
    nuser_cam: u64,
    nuser_tendon: u64,
    nuser_actuator: u64,
    nuser_sensor: u64,
    max_default_joint_dofs: u64,
    max_default_flex_order: u64,
    saw_interpolated_default_flex: bool,
    total_hfield_cells: u64,
    max_hfield_cells: u64,
    textures: Vec<PendingTexture>,
    default_tex_w: Option<u64>,
    default_tex_h: Option<u64>,
    saw_default_tex_2d: bool,
    saw_default_tex_cube: bool,
    total_flexcomp_points: u64,
    raw_flexcomp_points: u64,
    last_flexcomp_points: u64,
    raw_flex_vertices: u64,
    raw_flex_lattice_nodes: u64,
    raw_interp_flex_cells: u64,
    raw_interp_flex_work: u64,
    untyped_interp_flex_cells: u64,
    untyped_flex_omitted_lattice: u64,
    raw_flex_element_tokens: u64,
    raw_flexcomp_element_tokens: u64,
    total_flexcomp_element_tokens: u64,
    raw_skin_tokens: u64,
    untyped_flexcomp_cellcounts: Vec<(Vec<u64>, u64)>,
    untyped_flexcomp_omitted_cellcounts: Vec<u64>,
    raw_mesh_flexcomp_copies: u64,
    total_meshes: u64,
    untyped_mesh_count: u64,
    default_has_builtin_mesh: bool,
    default_has_mesh_params: bool,
    default_builtin_mesh_verts: u64,
    total_mesh_vertices: u64,
    total_mesh_faces: u64,
    max_mesh_vertices: u64,
    max_builtin_mesh_verts: u64,
    max_mesh_faces: u64,
    inline_mesh_hull_work: u64,
    has_faceless_mesh: bool,
    total_numeric_scalars: u64,
    builtin_mesh_count: u64,
    max_inherited_mesh_p0: f64,
    max_inherited_mesh_p1: f64,
    has_supersphere_or_supertorus_mesh: bool,
    has_wedge_or_plate_mesh: bool,
    has_sphere_mesh: bool,
    compiler_fusestatic: bool,
    compiler_discardvisual: bool,
    option_iterations: u64,
    option_ls_iterations: u64,
    option_noslip_iterations: u64,
    option_ccd_iterations: u64,
    option_is_pgs: bool,
    option_is_cg: bool,
    option_is_rk4: bool,
    option_is_discrete: bool,
    option_is_implicit: bool,
    option_is_implicitfast: bool,
    option_density_nonzero: bool,
    option_viscosity_nonzero: bool,
    option_jacobian_dense: bool,
    option_jacobian_sparse: bool,
    option_ipc: bool,
    option_primalnoslip: bool,
    option_diagexact: bool,
    option_fwdinv: bool,
    lengthrange_mode_none: bool,
    lengthrange_mode_all: bool,
    lengthrange_inttotal: f64,
    lengthrange_timestep: f64,
}

impl XmlSafetyState {
    fn new(is_urdf: bool) -> Self {
        Self {
            is_urdf,
            // URDF compilation defaults `fusestatic` and `discardvisual` to true.
            compiler_fusestatic: is_urdf,
            compiler_discardvisual: is_urdf,
            // MuJoCo `<option>` defaults: iterations=100, ls_iterations=50, ccd_iterations=50.
            option_iterations: 100,
            option_ls_iterations: 50,
            option_ccd_iterations: 50,
            total_replicate_product: 1,
            // World body is always present.
            total_bodies: 1,
            max_camera_pixels: 1,
            max_default_joint_dofs: 1,
            max_default_flex_order: 1,
            // MuJoCo default: inttotal = 10.0, timestep = 0.01 (2 * 1,000 steps).
            lengthrange_inttotal: 10.0,
            lengthrange_timestep: 0.01,
            ..Self::default()
        }
    }

    fn active_replicate_mult(&self) -> u64 {
        self.replicate_stack
            .iter()
            .map(|&(count, _, _)| count)
            .fold(1_u64, u64::saturating_mul)
    }

    fn active_sep_bytes(&self) -> u64 {
        self.replicate_stack
            .iter()
            .map(|&(_, _, sep)| sep)
            .fold(0_u64, u64::saturating_add)
    }

    fn default_depth(&self) -> usize {
        self.section_stack
            .iter()
            .filter(|&&(sec, _)| sec == XmlSection::Default)
            .count()
    }

    const fn tag_depth(&self) -> usize {
        self.tag_stack.len()
    }

    fn parent_path(&self, self_closing: bool) -> &[String] {
        if self_closing {
            &self.tag_stack
        } else {
            &self.tag_stack[..self.tag_stack.len().saturating_sub(1)]
        }
    }

    fn is_valid_mujoco_child(&self, self_closing: bool) -> bool {
        let p = self.parent_path(self_closing);
        if self.is_urdf {
            p.len() == 2 && p[0].eq_ignore_ascii_case("robot") && p[1] == "mujoco"
        } else {
            p.len() == 1 && p[0] == "mujoco"
        }
    }

    fn is_valid_lengthrange_parent(&self, self_closing: bool) -> bool {
        let p = self.parent_path(self_closing);
        if self.is_urdf {
            p.len() == 3
                && p[0].eq_ignore_ascii_case("robot")
                && p[1] == "mujoco"
                && p[2] == "compiler"
        } else {
            p.len() == 2 && p[0] == "mujoco" && p[1] == "compiler"
        }
    }

    fn is_valid_option_child(&self, self_closing: bool) -> bool {
        let p = self.parent_path(self_closing);
        if self.is_urdf {
            p.len() == 3
                && p[0].eq_ignore_ascii_case("robot")
                && p[1] == "mujoco"
                && p[2] == "option"
        } else {
            p.len() == 2 && p[0] == "mujoco" && p[1] == "option"
        }
    }

    fn in_default(&self) -> bool {
        self.section_stack
            .iter()
            .any(|&(sec, _)| sec == XmlSection::Default)
    }

    const fn current_dofs(&self) -> u64 {
        self.explicit_joint_dofs
            .saturating_add(
                self.default_typed_joints
                    .saturating_mul(self.max_default_joint_dofs),
            )
            .saturating_add(self.flexcomp_dofs)
    }
}

fn section_for_tag(tag: &str) -> Option<XmlSection> {
    match tag {
        "actuator" => Some(XmlSection::Actuator),
        "sensor" => Some(XmlSection::Sensor),
        "tendon" => Some(XmlSection::Tendon),
        "equality" => Some(XmlSection::Equality),
        "contact" => Some(XmlSection::Contact),
        "keyframe" => Some(XmlSection::Keyframe),
        "custom" => Some(XmlSection::Custom),
        "default" => Some(XmlSection::Default),
        _ => None,
    }
}

fn is_actuator_tag(tag: &str) -> bool {
    matches!(
        tag,
        "general"
            | "motor"
            | "position"
            | "velocity"
            | "intvelocity"
            | "damper"
            | "cylinder"
            | "muscle"
            | "adhesion"
            | "dcmotor"
            | "pid"
            | "orientation"
            | "plugin"
    )
}

/// Reject XML constructs that either read arbitrary host files (`<!DOCTYPE`,
/// `<!ENTITY`, `<include>`, `<model>`, `<attach>`, `file*`, `*dir` attributes)
/// or trigger OOM/CPU resource amplification (`<size>`, `<hfield>`, `<texture>`,
/// `<replicate>`, `<flexcomp>`, `<sensor>`, `<actuator>`, `<lengthrange>`).
fn reject_unsafe_xml(raw_xml: &str, is_urdf: bool) -> Result<XmlStepWorkProfile, ToolError> {
    let xml = raw_xml.strip_prefix('\u{feff}').unwrap_or(raw_xml);
    let bytes = xml.as_bytes();
    let mut i = 0usize;
    let mut state = XmlSafetyState::new(is_urdf);

    while i < bytes.len() {
        let Some(rel_lt) = bytes[i..].iter().position(|&b| b == b'<') else {
            break;
        };
        i += rel_lt;

        if bytes[i..].starts_with(b"<!--") {
            let Some(end) = find_subslice(&bytes[i + 4..], b"-->") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed comment".to_owned(),
                ));
            };
            i = i + 4 + end + 3;
            continue;
        }
        if bytes[i..].starts_with(b"<![CDATA[") {
            let Some(end) = find_subslice(&bytes[i + 9..], b"]]>") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed CDATA section".to_owned(),
                ));
            };
            i = i + 9 + end + 3;
            continue;
        }
        if bytes[i..].starts_with(b"<?") {
            let Some(end) = find_subslice(&bytes[i + 2..], b"?>") else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed processing instruction".to_owned(),
                ));
            };
            i = i + 2 + end + 2;
            continue;
        }
        if bytes[i..].starts_with(b"<!") {
            return Err(ToolError::InvalidInput(
                "XML DTD / entity declarations (`<!...>`) are disabled in sandboxed MCP mode"
                    .to_owned(),
            ));
        }
        if bytes[i..].starts_with(b"</") {
            let Some(end) = bytes[i + 2..].iter().position(|&b| b == b'>') else {
                return Err(ToolError::InvalidInput(
                    "malformed XML: unclosed closing tag".to_owned(),
                ));
            };
            let close_raw = xml[i + 2..i + 2 + end].trim();
            let closing_depth = state.tag_depth();
            if state.tag_stack.last().map(String::as_str) != Some(close_raw) {
                return Err(ToolError::InvalidInput(format!(
                    "malformed XML: unexpected closing tag `</{close_raw}>`"
                )));
            }
            if close_raw == "body"
                && state
                    .body_dof_stack
                    .last()
                    .is_some_and(|&(_, _, d)| d == closing_depth)
                && let Some((bd, bu, _)) = state.body_dof_stack.pop()
            {
                state.active_chain_explicit_dofs =
                    state.active_chain_explicit_dofs.saturating_sub(bd);
                state.active_chain_untyped_joints =
                    state.active_chain_untyped_joints.saturating_sub(bu);
            }
            if close_raw == "replicate"
                && state
                    .replicate_stack
                    .last()
                    .is_some_and(|&(_, d, _)| d == closing_depth)
            {
                let _ = state.replicate_stack.pop();
            }
            if let Some(sec) = section_for_tag(close_raw)
                && state.section_stack.last() == Some(&(sec, closing_depth))
            {
                let _ = state.section_stack.pop();
            }
            let _ = state.tag_stack.pop();
            i = i + 2 + end + 1;
            continue;
        }

        // Opening or self-closing tag.
        scan_opening_tag(xml, bytes, &mut i, &mut state)?;
    }

    finalize_xml_safety(&state)
}

fn validate_root_tag(raw_tag: &str, state: &mut XmlSafetyState) -> Result<(), ToolError> {
    if state.tag_stack.is_empty() {
        if state.saw_root {
            return Err(ToolError::InvalidInput(
                "malformed XML: unexpected content after root element".to_owned(),
            ));
        }
        state.saw_root = true;
        if state.is_urdf {
            if !raw_tag.eq_ignore_ascii_case("robot") {
                return Err(ToolError::InvalidInput(format!(
                    "URDF model root element must be `<robot>`, got `<{raw_tag}>`"
                )));
            }
        } else if raw_tag != "mujoco" {
            return Err(ToolError::InvalidInput(format!(
                "MJCF model root element must be `<mujoco>`, got `<{raw_tag}>` (set `format: \"urdf\"` for URDF models)"
            )));
        }
    }
    Ok(())
}

fn is_large_data_attr(raw_tag: &str, raw_attr: &str, in_default: bool) -> bool {
    if in_default {
        return raw_attr == "user";
    }
    match raw_attr {
        "vertex" | "face" | "normal" | "texcoord" | "facetexcoord" | "elemtexcoord"
        | "nodecoord" | "point" | "element" | "vertid" | "vertweight" | "elevation" | "qpos"
        | "qvel" | "act" | "mpos" | "mquat" | "ctrl" | "plastic" | "user" | "data" => true,
        "body" | "node" | "material" if matches!(raw_tag, "flex" | "flexcomp") => true,
        "id" | "range" | "grid" | "gridrange" if raw_tag == "pin" => true,
        _ => false,
    }
}

fn record_replicated_tag_budget(
    raw_tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if !state.replicate_stack.is_empty() {
        let mult = state.active_replicate_mult();
        let depth = state.replicate_stack.len() as u64;
        state.total_replicated_tags = state
            .total_replicated_tags
            .saturating_add(mult.saturating_mul(depth));
        if state.total_replicated_tags > MAX_XML_REPLICATED_TAGS {
            return Err(ToolError::InvalidInput(format!(
                "expanded `<replicate>` element count ({}) exceeds safety limit ({MAX_XML_REPLICATED_TAGS})",
                state.total_replicated_tags
            )));
        }
        state.replicated_sep_bytes = state
            .replicated_sep_bytes
            .saturating_add(state.active_sep_bytes().saturating_mul(mult));
        if state.replicated_sep_bytes > MAX_XML_AUX_BUFFER_BYTES {
            return Err(ToolError::InvalidInput(format!(
                "expanded `<replicate>` separator bytes ({}) exceed safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)",
                state.replicated_sep_bytes
            )));
        }
        let scale = mult.saturating_mul(depth);
        for (_, val) in attrs {
            state.expanded_inline_replicate_attr_bytes = state
                .expanded_inline_replicate_attr_bytes
                .saturating_add((val.len() as u64).saturating_mul(scale));
        }
        if state.expanded_inline_replicate_attr_bytes > MAX_XML_AUX_BUFFER_BYTES {
            return Err(ToolError::InvalidInput(format!(
                "expanded `<replicate>` attribute bytes ({}) exceed safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)",
                state.expanded_inline_replicate_attr_bytes
            )));
        }
    } else if raw_tag == "replicate"
        || !state.section_stack.is_empty()
        || matches!(raw_tag, "flex" | "skin" | "bone")
    {
        for (_, val) in attrs {
            state.raw_replicable_attr_bytes = state
                .raw_replicable_attr_bytes
                .saturating_add(val.len() as u64);
        }
    }
    Ok(())
}

fn scan_opening_tag(
    xml: &str,
    bytes: &[u8],
    idx: &mut usize,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    state.total_tags = state.total_tags.saturating_add(1);
    if state.total_tags > MAX_XML_TOTAL_TAGS {
        return Err(ToolError::InvalidInput(format!(
            "XML element count ({}) exceeds safety limit ({MAX_XML_TOTAL_TAGS})",
            state.total_tags
        )));
    }
    if state.tag_stack.len() >= MAX_XML_DEPTH {
        return Err(ToolError::InvalidInput(format!(
            "XML nesting depth exceeds safety limit ({MAX_XML_DEPTH})"
        )));
    }

    let mut i = *idx + 1;
    let name_start = i;
    while i < bytes.len() && !is_xml_ws(bytes[i]) && bytes[i] != b'>' && bytes[i] != b'/' {
        i += 1;
    }
    let raw_tag = &xml[name_start..i];
    let tag_local = raw_tag
        .rsplit(':')
        .next()
        .unwrap_or(raw_tag)
        .to_ascii_lowercase();
    if matches!(
        tag_local.as_str(),
        "include" | "model" | "attach" | "plugin"
    ) {
        return Err(ToolError::InvalidInput(format!(
            "`<{tag_local}>` elements are disabled in sandboxed MCP mode"
        )));
    }
    validate_root_tag(raw_tag, state)?;

    let in_default = state.in_default();
    let mut attrs: Vec<(String, &str)> = Vec::new();
    let self_closing: bool;
    // Parse tag attributes, honoring single- and double-quoted values so `>`
    // inside attribute values cannot desync tag boundaries.
    loop {
        while i < bytes.len() && is_xml_ws(bytes[i]) {
            i += 1;
        }
        if i >= bytes.len() {
            return Err(ToolError::InvalidInput(
                "malformed XML: unclosed opening tag".to_owned(),
            ));
        }
        if bytes[i] == b'>' {
            *idx = i + 1;
            self_closing = false;
            break;
        }
        if bytes[i] == b'/' {
            i += 1;
            if i < bytes.len() && bytes[i] == b'>' {
                *idx = i + 1;
                self_closing = true;
                break;
            }
            return Err(ToolError::InvalidInput(
                "malformed XML: unexpected `/` inside tag".to_owned(),
            ));
        }

        if attrs.len() >= MAX_XML_ATTRS_PER_TAG {
            return Err(ToolError::InvalidInput(format!(
                "`<{raw_tag}>` attribute count exceeds safety limit ({MAX_XML_ATTRS_PER_TAG})"
            )));
        }
        let (raw_attr, val) = parse_xml_attr(xml, bytes, &mut i, raw_tag, in_default)?;
        if attrs.iter().any(|(k, _)| k == &raw_attr) {
            return Err(ToolError::InvalidInput(format!(
                "malformed XML: duplicate attribute `{raw_attr}` on `<{raw_tag}>`"
            )));
        }
        attrs.push((raw_attr, val));
    }

    record_replicated_tag_budget(raw_tag, &attrs, state)?;

    if !self_closing {
        state.tag_stack.push(raw_tag.to_owned());
    }
    check_tag_resource_limits(raw_tag, &attrs, self_closing, state)
}

fn parse_xml_attr<'a>(
    xml: &'a str,
    bytes: &[u8],
    i: &mut usize,
    raw_tag: &str,
    in_default: bool,
) -> Result<(String, &'a str), ToolError> {
    let attr_start = *i;
    while *i < bytes.len()
        && !is_xml_ws(bytes[*i])
        && bytes[*i] != b'='
        && bytes[*i] != b'>'
        && bytes[*i] != b'/'
    {
        *i += 1;
    }
    if *i == attr_start {
        return Err(ToolError::InvalidInput(
            "malformed XML: empty attribute name".to_owned(),
        ));
    }
    let raw_attr = &xml[attr_start..*i];
    let attr_local = raw_attr
        .rsplit(':')
        .next()
        .unwrap_or(raw_attr)
        .to_ascii_lowercase();
    if is_external_file_attr(&attr_local) {
        return Err(ToolError::InvalidInput(format!(
            "external file/directory attribute `{raw_attr}` on `<{raw_tag}>` is disabled in sandboxed MCP mode"
        )));
    }

    while *i < bytes.len() && is_xml_ws(bytes[*i]) {
        *i += 1;
    }
    if *i >= bytes.len() || bytes[*i] != b'=' {
        return Err(ToolError::InvalidInput(format!(
            "malformed XML: expected `=` after attribute `{raw_attr}`"
        )));
    }
    *i += 1;
    while *i < bytes.len() && is_xml_ws(bytes[*i]) {
        *i += 1;
    }
    if *i >= bytes.len() || (bytes[*i] != b'"' && bytes[*i] != b'\'') {
        return Err(ToolError::InvalidInput(format!(
            "malformed XML: attribute `{raw_attr}` value must be quoted"
        )));
    }
    let quote = bytes[*i];
    *i += 1;
    let val_start = *i;
    let Some(rel_end) = bytes[*i..].iter().position(|&b| b == quote) else {
        return Err(ToolError::InvalidInput(format!(
            "malformed XML: unclosed quote for attribute `{raw_attr}`"
        )));
    };
    let val = &xml[val_start..*i + rel_end];
    if val.contains("&#") {
        return Err(ToolError::InvalidInput(format!(
            "numeric XML character entities are not permitted in attribute `{raw_attr}`"
        )));
    }
    if raw_attr == "sep" && val.len() > MAX_XML_SEP_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "attribute `sep` length ({} bytes) exceeds safety limit ({MAX_XML_SEP_BYTES} bytes)",
            val.len()
        )));
    }
    if !is_large_data_attr(raw_tag, raw_attr, in_default) && val.len() > MAX_XML_IDENT_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "attribute `{raw_attr}` length ({} bytes) exceeds safety limit ({MAX_XML_IDENT_BYTES} bytes)",
            val.len()
        )));
    }
    *i += rel_end + 1;
    // Preserve exact attribute name (matching `cortenforge-mj-compile`'s DOM)
    // so namespace-prefixed or uppercased decoy attributes cannot spoof checks.
    Ok((raw_attr.to_owned(), val))
}

fn check_tag_resource_limits(
    tag: &str,
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let cur_entry = state.section_stack.last().copied();
    let cur_sec = cur_entry.map(|(sec, _)| sec);
    let can_enter_section = (cur_sec.is_none() && state.is_valid_mujoco_child(self_closing))
        || (cur_sec == Some(XmlSection::Default) && tag == "default");
    if can_enter_section && let Some(sec) = section_for_tag(tag) {
        if sec == XmlSection::Default {
            state.total_defaults = state.total_defaults.saturating_add(1);
            if state.total_defaults > MAX_XML_DEFAULTS {
                return Err(ToolError::InvalidInput(format!(
                    "`<default>` class count ({}) exceeds safety limit ({MAX_XML_DEFAULTS})",
                    state.total_defaults
                )));
            }
            if !self_closing && state.default_depth() >= MAX_XML_DEFAULT_DEPTH {
                return Err(ToolError::InvalidInput(format!(
                    "`<default>` nesting depth exceeds safety limit ({MAX_XML_DEFAULT_DEPTH})"
                )));
            }
        }
        if !self_closing {
            state.section_stack.push((sec, state.tag_depth()));
        }
        return Ok(());
    }
    let elem_depth = if self_closing {
        state.tag_depth().saturating_add(1)
    } else {
        state.tag_depth()
    };
    record_adhesion_and_armature_flags(tag, attrs, state)?;

    match cur_entry {
        Some((XmlSection::Actuator, sec_depth)) => {
            if elem_depth == sec_depth.saturating_add(1) {
                check_actuator_child(tag, attrs, state)
            } else {
                Ok(())
            }
        }
        Some((XmlSection::Sensor, sec_depth)) => {
            if elem_depth == sec_depth.saturating_add(1) {
                check_sensor_child(tag, attrs, state)
            } else {
                Ok(())
            }
        }
        Some((XmlSection::Equality, sec_depth)) => {
            if elem_depth == sec_depth.saturating_add(1) {
                state.raw_equalities = state.raw_equalities.saturating_add(1);
                if matches!(tag, "flex" | "flexstrain") {
                    state.raw_flex_equalities = state.raw_flex_equalities.saturating_add(1);
                }
            }
            Ok(())
        }
        Some((XmlSection::Tendon, _)) => check_tendon_section_tag(tag, attrs, state),
        Some((XmlSection::Contact, _)) => {
            if tag == "pair" {
                state.raw_pairs = state.raw_pairs.saturating_add(1);
            } else if tag == "exclude" {
                state.raw_excludes = state.raw_excludes.saturating_add(1);
            }
            Ok(())
        }
        Some((XmlSection::Custom, _)) => check_custom_section_tag(tag, attrs, state),
        Some((XmlSection::Keyframe, _)) => {
            if tag == "key" {
                state.total_keys = state.total_keys.saturating_add(1);
                if state.total_keys > MAX_XML_NKEY {
                    return Err(ToolError::InvalidInput(format!(
                        "`<keyframe>` key count exceeds safety limit ({MAX_XML_NKEY})"
                    )));
                }
            }
            Ok(())
        }
        Some((XmlSection::Default, _)) | None => {
            check_world_or_asset_tag(tag, attrs, self_closing, state)
        }
    }
}

fn check_tendon_section_tag(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if matches!(tag, "spatial" | "fixed") {
        flush_spatial_geom_run(state);
        state.raw_tendons = state.raw_tendons.saturating_add(1);
        record_inline_user_len(attrs, "nuser_tendon", state)?;
    } else {
        state.raw_wraps = state.raw_wraps.saturating_add(1);
        if matches!(tag, "geom" | "spool") {
            let run = state
                .cur_spatial_geom_run
                .saturating_add(state.active_replicate_mult());
            if run > MAX_XML_SPATIAL_GEOM_RUN {
                return Err(ToolError::InvalidInput(format!(
                    "consecutive `<{tag}>` wraps in `<tendon><spatial>` ({run}) exceed safety limit ({MAX_XML_SPATIAL_GEOM_RUN})"
                )));
            }
            state.cur_spatial_geom_run = run;
        } else {
            flush_spatial_geom_run(state);
        }
    }
    Ok(())
}

fn record_adhesion_and_armature_flags(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if matches!(tag, "geom" | "pair" | "flex" | "flexcomp" | "contact") {
        for (_, v) in attrs.iter().filter(|(k, _)| k == "adhesion") {
            reject_xml_entity("adhesion", v)?;
            if v.trim().parse::<f64>() != Ok(0.0) {
                state.has_adhesion = true;
            }
        }
    }
    let is_act = is_actuator_tag(tag);
    let is_tendon = matches!(tag, "spatial" | "fixed" | "tendon");
    if is_tendon || is_act {
        for (k, v) in attrs {
            match k.as_str() {
                "armature" => {
                    reject_xml_entity("armature", v)?;
                    if v.trim().parse::<f64>() != Ok(0.0) {
                        state.has_tendon_armature = true;
                        if is_act {
                            state.has_act_damp_or_arm = true;
                        }
                    }
                }
                "actuatorfrclimited" if is_tendon => {
                    reject_xml_entity("tendon.actuatorfrclimited", v)?;
                    let trimmed = v.trim();
                    if trimmed.eq_ignore_ascii_case("true") || trimmed == "1" {
                        state.has_tendon_actfrclimit = true;
                    }
                }
                "actuatorfrcrange" if is_tendon => {
                    reject_xml_entity("tendon.actuatorfrcrange", v)?;
                    if v.split_whitespace().any(|t| t.parse::<f64>() != Ok(0.0)) {
                        state.has_tendon_actfrclimit = true;
                    }
                }
                "damping" if is_act => {
                    reject_xml_entity("actuator.damping", v)?;
                    if v.trim().parse::<f64>() != Ok(0.0) {
                        state.has_act_damp_or_arm = true;
                    }
                }
                "dampingpoly" if is_act => {
                    reject_xml_entity("actuator.dampingpoly", v)?;
                    if v.split_whitespace().any(|t| t.parse::<f64>() != Ok(0.0)) {
                        state.has_act_damp_or_arm = true;
                    }
                }
                _ => {}
            }
        }
    }
    Ok(())
}

fn check_custom_section_tag(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    match tag {
        "numeric" => check_numeric_tag(attrs, state),
        "text" => {
            state.total_texts = state.total_texts.saturating_add(1);
            if state.total_texts > MAX_XML_GLOBAL_OBJECTS {
                return Err(ToolError::InvalidInput(format!(
                    "`<custom><text>` count exceeds safety limit ({MAX_XML_GLOBAL_OBJECTS})"
                )));
            }
            Ok(())
        }
        "tuple" => {
            state.raw_tuples = state.raw_tuples.saturating_add(1);
            Ok(())
        }
        "element" => {
            state.raw_tuple_elements = state.raw_tuple_elements.saturating_add(1);
            Ok(())
        }
        _ => Ok(()),
    }
}

fn record_inline_user_len(
    attrs: &[(String, &str)],
    nuser_key: &str,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "user") {
        reject_xml_entity("user", raw)?;
        let count = raw.split_whitespace().count() as u64;
        if count > MAX_XML_NUSER {
            return Err(ToolError::InvalidInput(format!(
                "inline `user` attribute ({count} scalars) exceeds safety limit ({MAX_XML_NUSER})"
            )));
        }
        record_nuser_attr(nuser_key, count, state);
    }
    Ok(())
}

fn check_actuator_child(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    state.raw_actuators = state.raw_actuators.saturating_add(1);
    record_inline_user_len(attrs, "nuser_actuator", state)?;
    let mut is_muscle_or_user = tag == "muscle";
    let mut is_body = tag == "adhesion";
    let mut is_wide = tag == "orientation" || is_body;
    let mut is_stateful = matches!(
        tag,
        "cylinder" | "muscle" | "intvelocity" | "dcmotor" | "pid" | "orientation"
    );
    let mut explicit_actdim: Option<u64> = None;
    let mut explicit_nsample: Option<u64> = None;
    for (k, v) in attrs {
        match k.as_str() {
            "gaintype" | "biastype" | "dyntype" => {
                reject_xml_entity(k, v)?;
                let lower = v.trim().to_ascii_lowercase();
                if matches!(lower.as_str(), "muscle" | "user") {
                    is_muscle_or_user = true;
                }
                if lower == "so3" {
                    is_wide = true;
                }
                if k == "dyntype" && lower != "none" {
                    is_stateful = true;
                }
            }
            "body" => {
                is_body = true;
                is_wide = true;
            }
            "site" | "refsite" | "cranksite" | "tendon" => is_wide = true,
            "actdim" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr("actuator.actdim", t)?;
                    if n > MAX_XML_ACTUATOR_DIM {
                        return Err(ToolError::InvalidInput(format!(
                            "actuator `actdim` ({n}) exceeds safety limit ({MAX_XML_ACTUATOR_DIM})"
                        )));
                    }
                    explicit_actdim = Some(explicit_actdim.unwrap_or(0).max(n));
                }
            }
            "nsample" => {
                let n = parse_u64_attr("actuator.nsample", v)?;
                if n > MAX_XML_HISTORY_NSAMPLE {
                    return Err(ToolError::InvalidInput(format!(
                        "actuator `nsample` ({n}) exceeds safety limit ({MAX_XML_HISTORY_NSAMPLE})"
                    )));
                }
                explicit_nsample = Some(explicit_nsample.unwrap_or(0).max(n));
            }
            _ => {}
        }
    }
    if is_muscle_or_user {
        state.raw_lr_actuators = state.raw_lr_actuators.saturating_add(1);
    }
    if is_wide {
        state.raw_wide_actuators = state.raw_wide_actuators.saturating_add(1);
    }
    if is_body {
        state.raw_body_actuators = state.raw_body_actuators.saturating_add(1);
    }
    if let Some(d) = explicit_actdim {
        state.explicit_raw_na = state.explicit_raw_na.saturating_add(d);
    } else if is_stateful {
        // Upper bound covers `dcmotor` (up to 5 activation states) plus deferred `<default>`.
        state.explicit_raw_na = state.explicit_raw_na.saturating_add(5);
        state.untyped_raw_actuators = state.untyped_raw_actuators.saturating_add(1);
    } else {
        state.untyped_raw_actuators = state.untyped_raw_actuators.saturating_add(1);
    }
    if let Some(ns) = explicit_nsample {
        if ns > 0 {
            // Actuator history stride is `ctrlnum + 1` (up to 5 for quat `orientation`).
            let hist = ns.saturating_mul(5).saturating_add(2);
            state.raw_history_scalars = state.raw_history_scalars.saturating_add(hist);
        }
    } else {
        state.untyped_nsample_actuators = state.untyped_nsample_actuators.saturating_add(1);
    }
    Ok(())
}

fn check_default_actuator_tag(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_actuator", state)?;
    if tag == "muscle" {
        state.default_actuator_is_lr = true;
    }
    if tag == "orientation" {
        state.default_actuator_is_wide = true;
    }
    if tag == "adhesion" {
        state.default_actuator_is_body = true;
        state.default_actuator_is_wide = true;
    }
    if matches!(
        tag,
        "cylinder" | "muscle" | "intvelocity" | "dcmotor" | "pid" | "orientation"
    ) {
        state.max_default_actdim = state.max_default_actdim.max(5);
    }
    for (k, v) in attrs {
        match k.as_str() {
            "gaintype" | "biastype" | "dyntype" => {
                reject_xml_entity(k, v)?;
                let lower = v.trim().to_ascii_lowercase();
                if matches!(lower.as_str(), "muscle" | "user") {
                    state.default_actuator_is_lr = true;
                }
                if lower == "so3" {
                    state.default_actuator_is_wide = true;
                }
                if k == "dyntype" && lower != "none" {
                    state.max_default_actdim = state.max_default_actdim.max(5);
                }
            }
            "body" => {
                state.default_actuator_is_body = true;
                state.default_actuator_is_wide = true;
            }
            "site" | "refsite" | "cranksite" | "tendon" => {
                state.default_actuator_is_wide = true;
            }
            "actdim" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr("default.actdim", t)?;
                    if n > MAX_XML_ACTUATOR_DIM {
                        return Err(ToolError::InvalidInput(format!(
                            "default actuator `actdim` ({n}) exceeds safety limit ({MAX_XML_ACTUATOR_DIM})"
                        )));
                    }
                    state.max_default_actdim = state.max_default_actdim.max(n);
                }
            }
            "nsample" => {
                let n = parse_u64_attr("default.nsample", v)?;
                if n > MAX_XML_HISTORY_NSAMPLE {
                    return Err(ToolError::InvalidInput(format!(
                        "default actuator `nsample` ({n}) exceeds safety limit ({MAX_XML_HISTORY_NSAMPLE})"
                    )));
                }
                state.max_default_act_nsample = state.max_default_act_nsample.max(n);
            }
            _ => {}
        }
    }
    Ok(())
}

fn record_sensor_work_kind(
    tag: &str,
    has_body_ref: bool,
    enclosed: bool,
    objtype_is_body: bool,
    state: &mut XmlSafetyState,
) {
    match tag {
        "distance" | "normal" | "fromto" => {
            if has_body_ref {
                state.raw_body_distance_sensors = state.raw_body_distance_sensors.saturating_add(1);
            } else {
                state.raw_geom_distance_sensors = state.raw_geom_distance_sensors.saturating_add(1);
            }
        }
        "insidesite" => {
            if enclosed && objtype_is_body {
                state.raw_insidesite_body_enclosed =
                    state.raw_insidesite_body_enclosed.saturating_add(1);
            } else if enclosed {
                state.raw_insidesite_single_enclosed =
                    state.raw_insidesite_single_enclosed.saturating_add(1);
            } else {
                state.raw_insidesite_other = state.raw_insidesite_other.saturating_add(1);
            }
        }
        "touch" => state.raw_touch_sensors = state.raw_touch_sensors.saturating_add(1),
        "contact" => state.raw_contact_sensors = state.raw_contact_sensors.saturating_add(1),
        "tendonactuatorfrc" => {
            state.raw_tendonactfrc_sensors = state.raw_tendonactfrc_sensors.saturating_add(1);
        }
        "jointlimitpos" | "jointlimitvel" | "jointlimitfrc" | "tendonlimitpos"
        | "tendonlimitvel" | "tendonlimitfrc" => {
            state.raw_limit_sensors = state.raw_limit_sensors.saturating_add(1);
        }
        _ => {}
    }
}

fn check_sensor_child(
    tag: &str,
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    state.raw_sensors = state.raw_sensors.saturating_add(1);
    record_inline_user_len(attrs, "nuser_sensor", state)?;
    let mut nsample: u64 = 0;
    let mut explicit_dim: Option<u64> = None;
    let mut explicit_num: Option<u64> = None;
    let mut has_camera = false;
    let mut has_body_ref = false;
    let mut enclosed = false;
    let mut objtype_is_body = false;
    for (k, v) in attrs {
        match k.as_str() {
            "nsample" => {
                let n = parse_u64_attr("sensor.nsample", v)?;
                if n > MAX_XML_HISTORY_NSAMPLE {
                    return Err(ToolError::InvalidInput(format!(
                        "sensor `nsample` ({n}) exceeds safety limit ({MAX_XML_HISTORY_NSAMPLE})"
                    )));
                }
                nsample = nsample.max(n);
            }
            "dim" => {
                let n = parse_u64_attr("sensor.dim", v)?;
                if n > MAX_XML_SENSOR_DIM {
                    return Err(ToolError::InvalidInput(format!(
                        "sensor `dim` ({n}) exceeds safety limit ({MAX_XML_SENSOR_DIM})"
                    )));
                }
                explicit_dim = Some(explicit_dim.unwrap_or(0).max(n));
            }
            "num" => {
                let n = parse_u64_attr("sensor.num", v)?;
                if n > MAX_XML_SENSOR_DIM {
                    return Err(ToolError::InvalidInput(format!(
                        "sensor `num` ({n}) exceeds safety limit ({MAX_XML_SENSOR_DIM})"
                    )));
                }
                explicit_num = Some(explicit_num.unwrap_or(0).max(n));
            }
            "camera" => has_camera = true,
            "body1" | "body2" => has_body_ref = true,
            "enclosed" => {
                reject_xml_entity("sensor.enclosed", v)?;
                let trimmed = v.trim();
                enclosed = !trimmed.eq_ignore_ascii_case("false") && trimmed != "0";
            }
            "objtype" => {
                reject_xml_entity("sensor.objtype", v)?;
                objtype_is_body =
                    matches!(v.trim().to_ascii_lowercase().as_str(), "body" | "xbody");
            }
            _ => {}
        }
    }
    record_sensor_work_kind(tag, has_body_ref, enclosed, objtype_is_body, state);

    let dim: u64 = match tag {
        "user" => explicit_dim.unwrap_or(1),
        // `MJ_CONDATA_SIZE` sums to 23 scalars per contact slot.
        "contact" => explicit_num.unwrap_or(1).saturating_mul(23),
        "rangefinder" if has_camera => {
            state.rangefinder_cam_sensors.push(nsample);
            return Ok(());
        }
        // `MJ_RAYDATA_SIZE` sums to 14 scalars per ray.
        "rangefinder" => {
            state.raw_site_rangefinders = state.raw_site_rangefinders.saturating_add(1);
            14
        }
        "tactile" => {
            state.tactile_sensors.push(nsample);
            return Ok(());
        }
        _ => 6,
    };
    state.raw_sensordata = state.raw_sensordata.saturating_add(dim);
    if nsample > 0 {
        let hist = nsample
            .saturating_mul(dim.saturating_add(1))
            .saturating_add(2);
        state.raw_history_scalars = state.raw_history_scalars.saturating_add(hist);
    }
    Ok(())
}

fn check_world_or_asset_tag(
    tag: &str,
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mult = if state.in_default() {
        0
    } else {
        state.active_replicate_mult()
    };
    match tag {
        "size" => check_size_tag(attrs, self_closing, state),
        "option" => check_option_tag(attrs, self_closing, state),
        "flag" => check_option_flag_tag(attrs, self_closing, state),
        "compiler" => check_compiler_tag(attrs, self_closing, state),
        "lengthrange" => check_lengthrange_tag(attrs, self_closing, state),
        "body" | "link" => check_body_or_link_tag(tag, attrs, self_closing, mult, state),
        "frame" => {
            state.total_frames = state.total_frames.saturating_add(mult);
            if state.total_frames > MAX_XML_FRAMES {
                return Err(ToolError::InvalidInput(format!(
                    "model frame count ({}) exceeds safety limit ({MAX_XML_FRAMES})",
                    state.total_frames
                )));
            }
            Ok(())
        }
        "geom" => check_geom_tag(attrs, mult, state),
        "collision" | "visual" if state.is_urdf => {
            state.total_geoms = state.total_geoms.saturating_add(mult);
            state.total_non_sphere_geoms = state.total_non_sphere_geoms.saturating_add(mult);
            state.total_ccd_geoms = state.total_ccd_geoms.saturating_add(mult);
            if state.total_geoms > u64::try_from(MAX_SIM_GEOMS).unwrap_or(512) {
                return Err(ToolError::InvalidInput(format!(
                    "URDF geom count exceeds safety limit ({MAX_SIM_GEOMS})"
                )));
            }
            Ok(())
        }
        "joint" | "freejoint" => check_joint_tag(tag, attrs, mult, state),
        "dynamics" | "limit" if state.is_urdf => {
            check_urdf_joint_child_tag(tag, attrs, mult, state)
        }
        "site" => check_site_tag(attrs, mult, state),
        "camera" => check_camera_tag(attrs, mult, state),
        "light" => {
            state.total_lights = state.total_lights.saturating_add(mult);
            if state.total_lights > MAX_XML_CAMERAS_OR_LIGHTS {
                return Err(ToolError::InvalidInput(format!(
                    "model light count exceeds safety limit ({MAX_XML_CAMERAS_OR_LIGHTS})"
                )));
            }
            Ok(())
        }
        "material" if !state.in_default() => {
            state.total_materials = state.total_materials.saturating_add(1);
            if state.total_materials > MAX_XML_MATERIALS {
                return Err(ToolError::InvalidInput(format!(
                    "`<material>` count exceeds safety limit ({MAX_XML_MATERIALS})"
                )));
            }
            Ok(())
        }
        "replicate" => check_replicate_tag(attrs, self_closing, state),
        "hfield" => check_hfield_tag(attrs, state),
        "texture" => check_texture_tag(attrs, state),
        "flex" => check_flex_tag(attrs, state),
        "flexcomp" => check_flexcomp_tag(attrs, state),
        "edge" => check_flexcomp_edge_tag(attrs, state),
        "skin" | "bone" => {
            if tag == "skin" {
                state.raw_skins = state.raw_skins.saturating_add(1);
            }
            check_skin_tag(attrs, state)
        }
        "mimic" => {
            state.raw_equalities = state.raw_equalities.saturating_add(1);
            Ok(())
        }
        "mesh" => check_mesh_builtin_tag(attrs, state),
        "numeric" => check_numeric_tag(attrs, state),
        t if state.in_default() && is_actuator_tag(t) => {
            check_default_actuator_tag(t, attrs, state)
        }
        "tendon" if state.in_default() => record_inline_user_len(attrs, "nuser_tendon", state),
        "sensor" if state.in_default() => record_inline_user_len(attrs, "nuser_sensor", state),
        _ => Ok(()),
    }
}

fn check_site_tag(
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_site", state)?;
    for (k, v) in attrs {
        if k == "mesh" {
            state.saw_mesh_site = true;
        } else if k == "type" {
            reject_xml_entity("site.type", v)?;
            if v.trim().eq_ignore_ascii_case("mesh") {
                state.saw_mesh_site = true;
            }
        }
    }
    state.total_sites = state.total_sites.saturating_add(mult);
    if state.total_sites > MAX_XML_SITES {
        return Err(ToolError::InvalidInput(format!(
            "model site count exceeds safety limit ({MAX_XML_SITES})"
        )));
    }
    Ok(())
}

fn check_urdf_joint_child_tag(
    tag: &str,
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if tag == "dynamics" {
        for (_, v) in attrs.iter().filter(|(k, _)| k == "friction") {
            reject_xml_entity("dynamics.friction", v)?;
            if v.trim().parse::<f64>() != Ok(0.0) {
                state.constrained_explicit_joint_rows = state
                    .constrained_explicit_joint_rows
                    .saturating_add(state.last_urdf_joint_dofs.saturating_mul(mult));
            }
        }
    } else if attrs.iter().any(|(k, _)| k == "lower" || k == "upper") {
        state.constrained_explicit_joint_rows =
            state.constrained_explicit_joint_rows.saturating_add(mult);
    }
    Ok(())
}

fn check_body_or_link_tag(
    tag: &str,
    attrs: &[(String, &str)],
    self_closing: bool,
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_body", state)?;
    if tag == "body" && !self_closing && !state.in_default() {
        state.body_dof_stack.push((0, 0, state.tag_depth()));
        state.max_body_depth = state.max_body_depth.max(state.body_dof_stack.len() as u64);
    }
    state.total_bodies = state.total_bodies.saturating_add(mult);
    if state.is_urdf && tag == "link" && state.total_bodies > MAX_XML_URDF_LINKS + 1 {
        return Err(ToolError::InvalidInput(format!(
            "URDF `<link>` count exceeds safety limit ({MAX_XML_URDF_LINKS})"
        )));
    }
    if state.total_bodies > u64::try_from(MAX_SIM_BODIES).unwrap_or(10_000) {
        return Err(ToolError::InvalidInput(format!(
            "model body count exceeds safety limit ({MAX_SIM_BODIES})"
        )));
    }
    Ok(())
}

fn check_geom_tag(
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_geom", state)?;
    let mut is_sdf = false;
    let mut is_hfield = false;
    let mut is_mesh = false;
    let mut is_ccd = false;
    let mut is_non_sphere = false;
    let mut is_fluid_ellipsoid = false;
    for (k, v) in attrs {
        match k.as_str() {
            "type" => {
                reject_xml_entity("geom.type", v)?;
                let lower = v.trim().to_ascii_lowercase();
                match lower.as_str() {
                    "sdf" => {
                        is_sdf = true;
                        is_ccd = true;
                        is_non_sphere = true;
                    }
                    "hfield" => {
                        is_hfield = true;
                        is_non_sphere = true;
                    }
                    "mesh" => {
                        is_mesh = true;
                        is_ccd = true;
                        is_non_sphere = true;
                    }
                    "sphere" => {}
                    "plane" => is_non_sphere = true,
                    "ellipsoid" => is_ccd = true,
                    _ => {
                        is_ccd = true;
                        is_non_sphere = true;
                    }
                }
            }
            "hfield" => {
                is_hfield = true;
                is_non_sphere = true;
            }
            "mesh" => {
                is_mesh = true;
                is_ccd = true;
                is_non_sphere = true;
            }
            "fromto" => {
                is_ccd = true;
                is_non_sphere = true;
            }
            "fluidshape" => {
                reject_xml_entity("geom.fluidshape", v)?;
                let lower = v.trim().to_ascii_lowercase();
                if !matches!(lower.as_str(), "none" | "" | "0" | "false") {
                    is_fluid_ellipsoid = true;
                }
            }
            _ => {}
        }
    }
    if state.in_default() {
        state.default_geom_is_sdf |= is_sdf;
        state.default_geom_is_hfield |= is_hfield;
        state.default_geom_is_mesh |= is_mesh;
        state.default_geom_is_ccd |= is_ccd;
        state.default_geom_non_sphere |= is_non_sphere;
        state.default_geom_fluid_ellipsoid |= is_fluid_ellipsoid;
        return Ok(());
    }
    state.total_geoms = state.total_geoms.saturating_add(mult);
    if is_hfield {
        state.total_hfield_geoms = state.total_hfield_geoms.saturating_add(mult);
    }
    if is_mesh {
        state.total_mesh_geoms = state.total_mesh_geoms.saturating_add(mult);
    }
    if is_ccd {
        state.total_ccd_geoms = state.total_ccd_geoms.saturating_add(mult);
    }
    if is_non_sphere {
        state.total_non_sphere_geoms = state.total_non_sphere_geoms.saturating_add(mult);
    }
    if is_fluid_ellipsoid {
        state.total_fluid_ellipsoid_geoms = state.total_fluid_ellipsoid_geoms.saturating_add(mult);
    }
    if is_sdf {
        state.total_sdf_geoms = state.total_sdf_geoms.saturating_add(mult);
        if state.total_sdf_geoms > MAX_XML_SDF_GEOMS {
            return Err(ToolError::InvalidInput(format!(
                "`<geom type=\"sdf\">` count ({}) exceeds safety limit ({MAX_XML_SDF_GEOMS})",
                state.total_sdf_geoms
            )));
        }
    }
    if state.total_geoms > u64::try_from(MAX_SIM_GEOMS).unwrap_or(512) {
        return Err(ToolError::InvalidInput(format!(
            "model geom count exceeds safety limit ({MAX_SIM_GEOMS})"
        )));
    }
    Ok(())
}

fn check_camera_tag(
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_cam", state)?;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "resolution") {
        reject_xml_entity("camera.resolution", raw)?;
        let mut prod: u64 = 1;
        for tok in raw.split_whitespace() {
            let n = parse_u64_attr("camera.resolution", tok)?;
            if n > MAX_XML_CAMERA_DIM {
                return Err(ToolError::InvalidInput(format!(
                    "`<camera resolution>` dimension ({n}) exceeds safety limit ({MAX_XML_CAMERA_DIM})"
                )));
            }
            prod = prod.saturating_mul(n.max(1));
            if prod > MAX_XML_CAMERA_PIXELS {
                return Err(ToolError::InvalidInput(format!(
                    "`<camera resolution>` pixel count ({prod}) exceeds safety limit ({MAX_XML_CAMERA_PIXELS})"
                )));
            }
        }
        state.max_camera_pixels = state.max_camera_pixels.max(prod);
    }
    state.total_cameras = state.total_cameras.saturating_add(mult);
    if state.total_cameras > MAX_XML_CAMERAS_OR_LIGHTS {
        return Err(ToolError::InvalidInput(format!(
            "model camera count exceeds safety limit ({MAX_XML_CAMERAS_OR_LIGHTS})"
        )));
    }
    Ok(())
}

fn check_lengthrange_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if !state.is_valid_lengthrange_parent(self_closing) {
        return Ok(());
    }
    for (k, v) in attrs {
        match k.as_str() {
            "mode" => {
                reject_xml_entity("lengthrange.mode", v)?;
                match v.trim().to_ascii_lowercase().as_str() {
                    "none" => {
                        state.lengthrange_mode_none = true;
                        state.lengthrange_mode_all = false;
                    }
                    "all" => {
                        state.lengthrange_mode_none = false;
                        state.lengthrange_mode_all = true;
                    }
                    _ => {
                        state.lengthrange_mode_none = false;
                        state.lengthrange_mode_all = false;
                    }
                }
            }
            "inttotal" => {
                let val: f64 = v.trim().parse().map_err(|_| {
                    ToolError::InvalidInput(format!("invalid `<lengthrange inttotal=\"{v}\">`"))
                })?;
                if !val.is_finite() || val < 0.0 {
                    return Err(ToolError::InvalidInput(format!(
                        "invalid `<lengthrange inttotal=\"{v}\">`"
                    )));
                }
                state.lengthrange_inttotal = val;
            }
            "timestep" => {
                let val: f64 = v.trim().parse().map_err(|_| {
                    ToolError::InvalidInput(format!("invalid `<lengthrange timestep=\"{v}\">`"))
                })?;
                if !val.is_finite() || val <= 0.0 {
                    return Err(ToolError::InvalidInput(format!(
                        "invalid `<lengthrange timestep=\"{v}\">`"
                    )));
                }
                state.lengthrange_timestep = val;
            }
            _ => {}
        }
    }
    Ok(())
}

fn check_flexcomp_edge_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if state.in_default() {
        return Ok(());
    }
    for (_, v) in attrs.iter().filter(|(k, _)| k == "equality") {
        reject_xml_entity("edge.equality", v)?;
        let lower = v.trim().to_ascii_lowercase();
        if !matches!(lower.as_str(), "false" | "0" | "none" | "") {
            let eqs = if lower == "strain" {
                state.last_flexcomp_points.max(1)
            } else {
                1
            };
            let expanded_eqs = eqs.saturating_mul(state.active_replicate_mult());
            state.raw_equalities = state.raw_equalities.saturating_add(expanded_eqs);
            state.raw_flex_equalities = state.raw_flex_equalities.saturating_add(expanded_eqs);
        }
    }
    Ok(())
}

fn check_skin_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    for (k, v) in attrs {
        if matches!(
            k.as_str(),
            "vertex" | "face" | "texcoord" | "vertid" | "vertweight"
        ) {
            reject_xml_entity(k, v)?;
            let count = v.split_whitespace().count() as u64;
            state.raw_skin_tokens = state.raw_skin_tokens.saturating_add(count);
            if state.raw_skin_tokens > MAX_XML_SKIN_TOKENS_TOTAL {
                return Err(ToolError::InvalidInput(format!(
                    "cumulative `<skin>` geometry/weight tokens exceed safety limit ({MAX_XML_SKIN_TOKENS_TOTAL})"
                )));
            }
        }
    }
    Ok(())
}

fn check_joint_tag(
    tag: &str,
    attrs: &[(String, &str)],
    mult: u64,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    record_inline_user_len(attrs, "nuser_jnt", state)?;
    let has_explicit_type = tag == "freejoint" || attrs.iter().any(|(k, _)| k == "type");
    let mut dofs: u64 = if tag == "freejoint" { 6 } else { 0 };
    for (_, raw_ty) in attrs.iter().filter(|(k, _)| k == "type") {
        reject_xml_entity("joint.type", raw_ty)?;
        let d = match raw_ty.trim().to_ascii_lowercase().as_str() {
            "fixed" => 0,
            "hinge" | "slide" | "revolute" | "continuous" | "prismatic" => 1,
            "ball" | "planar" => 3,
            _ => 6,
        };
        dofs = dofs.max(d);
    }
    let has_constraint = attrs.iter().any(|(k, v)| match k.as_str() {
        "limited" => {
            let t = v.trim();
            !t.eq_ignore_ascii_case("false") && t != "0"
        }
        "range" | "frictionloss" => true,
        _ => false,
    });
    if state.in_default() {
        if has_explicit_type {
            state.max_default_joint_dofs = state.max_default_joint_dofs.max(dofs);
        }
        if has_constraint {
            state.default_joint_constrained = true;
        }
        return Ok(());
    }
    state.total_joints = state.total_joints.saturating_add(mult);
    if state.is_urdf && tag == "joint" {
        state.last_urdf_joint_dofs = dofs;
    }
    if has_constraint {
        if has_explicit_type {
            // Each DOF can emit 1 `FrictionDof` row plus up to 1 `LimitJoint` row.
            state.constrained_explicit_joint_rows = state
                .constrained_explicit_joint_rows
                .saturating_add(dofs.saturating_add(1).saturating_mul(mult));
        } else {
            state.constrained_untyped_joints =
                state.constrained_untyped_joints.saturating_add(mult);
        }
    }
    if has_explicit_type {
        state.explicit_joint_dofs = state
            .explicit_joint_dofs
            .saturating_add(dofs.saturating_mul(mult));
        if let Some((bd, _, _)) = state.body_dof_stack.last_mut() {
            *bd = bd.saturating_add(dofs);
            state.active_chain_explicit_dofs =
                state.active_chain_explicit_dofs.saturating_add(dofs);
            state.max_chain_explicit_dofs = state
                .max_chain_explicit_dofs
                .max(state.active_chain_explicit_dofs);
        }
    } else {
        state.default_typed_joints = state.default_typed_joints.saturating_add(mult);
        if let Some((_, bu, _)) = state.body_dof_stack.last_mut() {
            *bu = bu.saturating_add(1);
            state.active_chain_untyped_joints = state.active_chain_untyped_joints.saturating_add(1);
            state.max_chain_untyped_joints = state
                .max_chain_untyped_joints
                .max(state.active_chain_untyped_joints);
        }
    }
    let current_dofs = state.current_dofs();
    if current_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({current_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }
    Ok(())
}

fn check_compiler_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if !state.is_valid_mujoco_child(self_closing) {
        return Ok(());
    }
    for (k, v) in attrs {
        if matches!(k.as_str(), "fusestatic" | "discardvisual") {
            reject_xml_entity(k, v)?;
            let trimmed = v.trim();
            let enabled = !trimmed.eq_ignore_ascii_case("false") && trimmed != "0";
            if k == "fusestatic" {
                state.compiler_fusestatic = enabled;
            } else {
                state.compiler_discardvisual = enabled;
            }
        }
    }
    Ok(())
}

fn check_option_flag_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    if !state.is_valid_option_child(self_closing) {
        return Ok(());
    }
    for (k, v) in attrs {
        match k.as_str() {
            "speculative" | "sleep" => {
                reject_xml_entity(k, v)?;
                if v.trim().eq_ignore_ascii_case("enable") {
                    return Err(ToolError::InvalidInput(format!(
                        "`<option><flag {k}=\"enable\"/>` is disabled in sandboxed MCP mode"
                    )));
                }
            }
            "ipc" => {
                reject_xml_entity("flag.ipc", v)?;
                state.option_ipc = v.trim().eq_ignore_ascii_case("enable");
            }
            "primalnoslip" => {
                reject_xml_entity("flag.primalnoslip", v)?;
                state.option_primalnoslip = v.trim().eq_ignore_ascii_case("enable");
            }
            "diagexact" => {
                reject_xml_entity("flag.diagexact", v)?;
                state.option_diagexact = v.trim().eq_ignore_ascii_case("enable");
            }
            "fwdinv" => {
                reject_xml_entity("flag.fwdinv", v)?;
                state.option_fwdinv = v.trim().eq_ignore_ascii_case("enable");
            }
            _ => {}
        }
    }
    Ok(())
}

fn check_option_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let valid_parent = state.is_valid_mujoco_child(self_closing);
    for (k, v) in attrs {
        match k.as_str() {
            "ccd_iterations" => {
                let n = parse_u64_attr(k, v)?;
                if n > MAX_XML_CCD_ITERATIONS {
                    return Err(ToolError::InvalidInput(format!(
                        "`<option {k}=\"{n}\">` exceeds safety limit ({MAX_XML_CCD_ITERATIONS})"
                    )));
                }
                if valid_parent {
                    state.option_ccd_iterations = n;
                }
            }
            "iterations" | "ls_iterations" | "noslip_iterations" | "sdf_iterations"
            | "sdf_initpoints" => {
                let n = parse_u64_attr(k, v)?;
                if n > MAX_XML_OPTION_ITERATIONS {
                    return Err(ToolError::InvalidInput(format!(
                        "`<option {k}=\"{n}\">` exceeds safety limit ({MAX_XML_OPTION_ITERATIONS})"
                    )));
                }
                if valid_parent {
                    match k.as_str() {
                        "iterations" => state.option_iterations = n,
                        "ls_iterations" => state.option_ls_iterations = n,
                        "noslip_iterations" => state.option_noslip_iterations = n,
                        _ => {}
                    }
                }
            }
            "solver" if valid_parent => {
                reject_xml_entity("option.solver", v)?;
                let lower = v.trim().to_ascii_lowercase();
                state.option_is_pgs = lower == "pgs";
                state.option_is_cg = lower == "cg";
            }
            "integrator" if valid_parent => {
                reject_xml_entity("option.integrator", v)?;
                let lower = v.trim().to_ascii_lowercase();
                state.option_is_rk4 = lower == "rk4";
                state.option_is_discrete = lower == "discrete";
                state.option_is_implicit = lower == "implicit";
                state.option_is_implicitfast = lower == "implicitfast";
            }
            "density" if valid_parent => {
                reject_xml_entity("option.density", v)?;
                state.option_density_nonzero = v.trim().parse::<f64>() != Ok(0.0);
            }
            "viscosity" if valid_parent => {
                reject_xml_entity("option.viscosity", v)?;
                state.option_viscosity_nonzero = v.trim().parse::<f64>() != Ok(0.0);
            }
            "jacobian" if valid_parent => {
                reject_xml_entity("option.jacobian", v)?;
                let lower = v.trim().to_ascii_lowercase();
                state.option_jacobian_dense = lower == "dense";
                state.option_jacobian_sparse = lower == "sparse";
            }
            _ => {}
        }
    }
    Ok(())
}

fn check_replicate_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    state.total_replicates = state.total_replicates.saturating_add(1);
    if state.total_replicates > MAX_XML_REPLICATES {
        return Err(ToolError::InvalidInput(format!(
            "`<replicate>` count ({}) exceeds safety limit ({MAX_XML_REPLICATES})",
            state.total_replicates
        )));
    }
    if !self_closing && state.replicate_stack.len() >= MAX_XML_REPLICATE_DEPTH {
        return Err(ToolError::InvalidInput(format!(
            "`<replicate>` nesting depth exceeds safety limit ({MAX_XML_REPLICATE_DEPTH})"
        )));
    }
    let mut max_count: u64 = 1;
    let mut sep_len: u64 = 1;
    for (k, raw) in attrs {
        if k == "count" {
            let count = parse_u64_attr("replicate.count", raw)?;
            if count > MAX_XML_REPLICATE_PRODUCT {
                return Err(ToolError::InvalidInput(format!(
                    "`<replicate>` expansion exceeds safety limit ({MAX_XML_REPLICATE_PRODUCT})"
                )));
            }
            max_count = max_count.max(count.max(1));
        } else if k == "sep" {
            sep_len = sep_len.max(raw.len() as u64);
        }
    }
    let next_nested = state.active_replicate_mult().saturating_mul(max_count);
    let next_total = state.total_replicate_product.saturating_mul(max_count);
    if next_nested > MAX_XML_REPLICATE_PRODUCT || next_total > MAX_XML_REPLICATE_PRODUCT {
        return Err(ToolError::InvalidInput(format!(
            "`<replicate>` expansion exceeds safety limit ({MAX_XML_REPLICATE_PRODUCT})"
        )));
    }
    // `replicate_into_body` creates one implicit `FrameSpec` per replicated copy.
    state.total_frames = state.total_frames.saturating_add(next_nested);
    if state.total_frames > MAX_XML_FRAMES {
        return Err(ToolError::InvalidInput(format!(
            "model frame count ({}) exceeds safety limit ({MAX_XML_FRAMES})",
            state.total_frames
        )));
    }
    state.total_replicate_product = next_total;
    if !self_closing {
        state
            .replicate_stack
            .push((max_count, state.tag_depth(), sep_len.saturating_add(8)));
    }
    Ok(())
}

fn check_hfield_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    state.total_hfields = state.total_hfields.saturating_add(1);
    if state.total_hfields > MAX_XML_HFIELDS {
        return Err(ToolError::InvalidInput(format!(
            "`<hfield>` count exceeds safety limit ({MAX_XML_HFIELDS})"
        )));
    }
    let mut max_nrow: u64 = 0;
    let mut max_ncol: u64 = 0;
    for (k, v) in attrs {
        if k == "nrow" {
            max_nrow = max_nrow.max(parse_u64_attr("hfield.nrow", v)?);
        } else if k == "ncol" {
            max_ncol = max_ncol.max(parse_u64_attr("hfield.ncol", v)?);
        }
    }
    let cells = max_nrow.saturating_mul(max_ncol);
    state.total_hfield_cells = state.total_hfield_cells.saturating_add(cells);
    state.max_hfield_cells = state.max_hfield_cells.max(cells);
    if max_nrow > MAX_XML_HFIELD_DIM
        || max_ncol > MAX_XML_HFIELD_DIM
        || cells > MAX_XML_HFIELD_CELLS
        || state.total_hfield_cells > MAX_XML_HFIELD_CELLS
    {
        return Err(ToolError::InvalidInput(format!(
            "`<hfield>` size ({max_nrow}x{max_ncol}) exceeds safety limit ({MAX_XML_HFIELD_CELLS} cells)"
        )));
    }
    Ok(())
}

fn check_texture_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut width: Option<u64> = None;
    let mut height: Option<u64> = None;
    let mut saw_2d = false;
    let mut saw_cube = false;
    for (k, v) in attrs {
        match k.as_str() {
            "width" | "nwidth" => {
                let w = parse_u64_attr("texture.width", v)?;
                if w > MAX_XML_TEXTURE_DIM {
                    return Err(ToolError::InvalidInput(format!(
                        "`<texture>` width ({w}) exceeds safety limit ({MAX_XML_TEXTURE_DIM})"
                    )));
                }
                width = Some(width.unwrap_or(0).max(w));
            }
            "height" | "nheight" => {
                let h = parse_u64_attr("texture.height", v)?;
                if h > MAX_XML_TEXTURE_DIM {
                    return Err(ToolError::InvalidInput(format!(
                        "`<texture>` height ({h}) exceeds safety limit ({MAX_XML_TEXTURE_DIM})"
                    )));
                }
                height = Some(height.unwrap_or(0).max(h));
            }
            "nchannel" => {
                let nch = parse_u64_attr("texture.nchannel", v)?;
                if nch > 4 {
                    return Err(ToolError::InvalidInput(format!(
                        "`<texture nchannel=\"{nch}\">` exceeds safety limit (4)"
                    )));
                }
            }
            "type" => {
                reject_xml_entity("texture.type", v)?;
                match v.trim().to_ascii_lowercase().as_str() {
                    "2d" | "plane" => saw_2d = true,
                    _ => saw_cube = true,
                }
            }
            _ => {}
        }
    }
    if state.in_default() {
        if let Some(w) = width {
            state.default_tex_w = Some(state.default_tex_w.unwrap_or(0).max(w));
        }
        if let Some(h) = height {
            state.default_tex_h = Some(state.default_tex_h.unwrap_or(0).max(h));
        }
        if saw_2d {
            state.saw_default_tex_2d = true;
        }
        if saw_cube || !saw_2d {
            state.saw_default_tex_cube = true;
        }
        return Ok(());
    }
    if state.textures.len() >= MAX_XML_TEXTURES {
        return Err(ToolError::InvalidInput(format!(
            "`<texture>` count exceeds safety limit ({MAX_XML_TEXTURES})"
        )));
    }
    let explicit_is_2d = if saw_cube {
        Some(false)
    } else if saw_2d {
        Some(true)
    } else {
        None
    };
    state.textures.push(PendingTexture {
        width,
        height,
        explicit_is_2d,
    });
    Ok(())
}

fn parse_flex_dof_order(
    attrs: &[(String, &str)],
    default_order: u64,
    default_interpolated: bool,
) -> Result<(u64, bool, bool), ToolError> {
    let mut has_explicit = false;
    let mut is_interpolated = default_interpolated;
    let mut order = default_order;
    for (_, raw_dof) in attrs.iter().filter(|(k, _)| k == "dof") {
        reject_xml_entity("flex.dof", raw_dof)?;
        has_explicit = true;
        let (o, interp) = match raw_dof.trim().to_ascii_lowercase().as_str() {
            "full" | "radial" | "2d" => (1, false),
            "trilinear" => (1, true),
            "quadratic" => (2, true),
            _ => (3, true),
        };
        order = order.max(o);
        is_interpolated = is_interpolated || interp;
    }
    Ok((order, has_explicit, is_interpolated))
}

fn cellcount_nodes(axes: &[u64], order: u64) -> Result<u64, ToolError> {
    let mut prod: u64 = 1;
    for &n in axes {
        let axis_nodes = n.saturating_mul(order).saturating_add(1);
        prod = prod.saturating_mul(axis_nodes);
        if prod > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "flex `cellcount` exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
            )));
        }
    }
    Ok(prod)
}

fn check_flex_element_tokens(
    attrs: &[(String, &str)],
    mult: u64,
    is_flexcomp: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    for (k, raw) in attrs {
        if matches!(
            k.as_str(),
            "element" | "body" | "node" | "material" | "nodecoord" | "texcoord" | "elemtexcoord"
        ) {
            reject_xml_entity(k, raw)?;
            let count = raw.split_whitespace().count() as u64;
            let expanded = count.saturating_mul(mult);
            if is_flexcomp {
                state.raw_flexcomp_element_tokens =
                    state.raw_flexcomp_element_tokens.saturating_add(count);
                state.total_flexcomp_element_tokens =
                    state.total_flexcomp_element_tokens.saturating_add(expanded);
            } else {
                state.raw_flex_element_tokens =
                    state.raw_flex_element_tokens.saturating_add(expanded);
            }
            if count > MAX_XML_FLEX_ELEMENTS_SINGLE
                || state.total_flexcomp_element_tokens > MAX_XML_FLEX_ELEMENTS_TOTAL
                || state.raw_flex_element_tokens > MAX_XML_FLEX_ELEMENTS_TOTAL
            {
                return Err(ToolError::InvalidInput(format!(
                    "flex `{k}` token count exceeds safety limit ({MAX_XML_FLEX_ELEMENTS_SINGLE} per item, {MAX_XML_FLEX_ELEMENTS_TOTAL} total)"
                )));
            }
        }
    }
    Ok(())
}

const fn interp_cell_matvec_fmas(order: u64) -> u64 {
    // `flex_passive_interp`: up to 2 dense `(3 * npe) x (3 * npe)` matvecs per cell per stage,
    // where `npe = (order + 1)^3` (`1,152` for trilinear, `13,122` for quadratic).
    let npe = order.saturating_add(1).saturating_pow(3);
    let dim = npe.saturating_mul(3);
    dim.saturating_mul(dim).saturating_mul(2)
}

const fn record_interp_flex_work(
    cells: u64,
    order: u64,
    is_interpolated: bool,
    has_explicit_dof: bool,
    state: &mut XmlSafetyState,
) {
    if is_interpolated {
        state.raw_interp_flex_cells = state.raw_interp_flex_cells.saturating_add(cells);
        state.raw_interp_flex_work = state
            .raw_interp_flex_work
            .saturating_add(cells.saturating_mul(interp_cell_matvec_fmas(order)));
    } else if !has_explicit_dof {
        state.untyped_interp_flex_cells = state.untyped_interp_flex_cells.saturating_add(cells);
    }
}

fn check_flex_tag(attrs: &[(String, &str)], state: &mut XmlSafetyState) -> Result<(), ToolError> {
    let (order, has_explicit_dof, is_interpolated) = parse_flex_dof_order(
        attrs,
        state.max_default_flex_order,
        state.saw_interpolated_default_flex,
    )?;
    if state.in_default() {
        if has_explicit_dof {
            state.max_default_flex_order = state.max_default_flex_order.max(order);
            state.saw_interpolated_default_flex =
                state.saw_interpolated_default_flex || is_interpolated;
        }
        return Ok(());
    }
    state.raw_flexes = state.raw_flexes.saturating_add(1);
    check_flex_element_tokens(attrs, 1, false, state)?;
    let mut explicit_verts: u64 = 0;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "vertex") {
        reject_xml_entity("flex.vertex", raw)?;
        let verts = (raw.split_whitespace().count() as u64).div_ceil(3);
        explicit_verts = explicit_verts.saturating_add(verts);
    }
    let mut body_verts: u64 = 0;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "body") {
        reject_xml_entity("flex.body", raw)?;
        let bodies = raw.split_whitespace().count() as u64;
        body_verts = body_verts.saturating_add(bodies);
    }
    // Centered `<flex>` omits `vertex` (or leaves it empty) and derives `nvert = vertbody.len()`.
    let flex_verts = explicit_verts.max(body_verts);
    if flex_verts > 0 {
        state.raw_flex_vertices = state.raw_flex_vertices.saturating_add(flex_verts);
        if state.raw_flex_vertices > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "`<flex>` vertex count ({}) exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})",
                state.raw_flex_vertices
            )));
        }
    }
    let mut saw_cellcount = false;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "cellcount") {
        let mut axes = Vec::new();
        for tok in raw.split_whitespace() {
            if tok != "-1" {
                axes.push(parse_u64_attr("flex.cellcount", tok)?);
            }
        }
        if !axes.is_empty() {
            saw_cellcount = true;
            let cells = axes
                .iter()
                .fold(1_u64, |acc, &n| acc.saturating_mul(n.max(1)));
            let nodes = cellcount_nodes(&axes, order)?;
            state.raw_flex_lattice_nodes = state.raw_flex_lattice_nodes.saturating_add(nodes);
            record_interp_flex_work(cells, order, is_interpolated, has_explicit_dof, state);
        }
    }
    if !saw_cellcount {
        if is_interpolated {
            let min_nodes = order.saturating_add(1).saturating_pow(3);
            state.raw_flex_lattice_nodes = state.raw_flex_lattice_nodes.saturating_add(min_nodes);
        } else if !has_explicit_dof {
            state.untyped_flex_omitted_lattice =
                state.untyped_flex_omitted_lattice.saturating_add(1);
        }
        record_interp_flex_work(1, order, is_interpolated, has_explicit_dof, state);
    }
    if state.raw_flex_lattice_nodes > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "cumulative flex lattice nodes exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }
    Ok(())
}

fn flexcomp_count_points(
    attrs: &[(String, &str)],
    kind: &str,
    explicit_dim: Option<u64>,
    is_mesh_or_direct: bool,
) -> Result<u64, ToolError> {
    let mut max_points: u64 = if is_mesh_or_direct {
        0
    } else {
        // MuJoCo's `FlexcompSpec::default()` uses `count = [10, 10, 10]` and `dim = 2`;
        // `type="circle"` only uses 1D when `dim == 1`, otherwise falls through to grid.
        let default_axes = match kind {
            "circle" if explicit_dim == Some(1) => 1,
            "square" | "disc" => 2,
            "box" | "cylinder" | "ellipsoid" => 3,
            _ => explicit_dim.unwrap_or(2).clamp(1, 3),
        };
        10_u64.pow(u32::try_from(default_axes).unwrap_or(3))
    };

    for (_, raw) in attrs.iter().filter(|(k, _)| k == "count") {
        let mut axes = [10_u64; 3];
        let mut tok_count = 0usize;
        for tok in raw.split_whitespace() {
            let n = parse_u64_attr("flexcomp.count", tok)?;
            if tok_count < 3 {
                axes[tok_count] = n.max(1);
            }
            tok_count += 1;
        }
        let dims = match kind {
            "circle" if explicit_dim == Some(1) => 1,
            "square" | "disc" => 2,
            "box" | "cylinder" | "ellipsoid" => 3,
            _ => explicit_dim
                .unwrap_or(if tok_count >= 3 { 3 } else { 2 })
                .clamp(1, 3),
        };
        let mut prod: u64 = 1;
        for &n in &axes[..usize::try_from(dims).unwrap_or(3)] {
            prod = prod.saturating_mul(n);
            if prod > MAX_XML_FLEXCOMP_POINTS {
                return Err(ToolError::InvalidInput(format!(
                    "`<flexcomp>` count product exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
                )));
            }
        }
        // An explicit `count` overrides the omitted-count default.
        max_points = prod;
    }

    for (_, raw) in attrs.iter().filter(|(k, _)| k == "point") {
        reject_xml_entity("flexcomp.point", raw)?;
        let verts = (raw.split_whitespace().count() as u64).div_ceil(3);
        if verts > MAX_XML_FLEXCOMP_POINTS {
            return Err(ToolError::InvalidInput(format!(
                "`<flexcomp>` point count ({verts}) exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
            )));
        }
        max_points = max_points.max(verts);
    }
    Ok(max_points)
}

fn check_flexcomp_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let (order, has_explicit_dof, is_interpolated) = parse_flex_dof_order(
        attrs,
        state.max_default_flex_order,
        state.saw_interpolated_default_flex,
    )?;
    if state.in_default() {
        if has_explicit_dof {
            state.max_default_flex_order = state.max_default_flex_order.max(order);
            state.saw_interpolated_default_flex =
                state.saw_interpolated_default_flex || is_interpolated;
        }
        return Ok(());
    }

    let mult = state.active_replicate_mult();
    check_flex_element_tokens(attrs, mult, true, state)?;
    let mut kind = String::new();
    let mut has_mesh_attr = false;
    let mut explicit_dim: Option<u64> = None;
    for (k, v) in attrs {
        match k.as_str() {
            "type" => {
                reject_xml_entity("flexcomp.type", v)?;
                kind = v.trim().to_ascii_lowercase();
            }
            "mesh" => has_mesh_attr = true,
            "dim" => explicit_dim = Some(parse_u64_attr("flexcomp.dim", v)?),
            _ => {}
        }
    }
    let is_mesh_based = has_mesh_attr || matches!(kind.as_str(), "mesh" | "gmsh");
    if is_mesh_based {
        state.raw_mesh_flexcomp_copies = state.raw_mesh_flexcomp_copies.saturating_add(1);
    }

    let mut max_points = flexcomp_count_points(
        attrs,
        &kind,
        explicit_dim,
        is_mesh_based || kind == "direct",
    )?;

    let mut saw_cellcount = false;
    let mut cell_count_prod: u64 = 1;
    for (_, raw) in attrs.iter().filter(|(k, _)| k == "cellcount") {
        let mut axes = Vec::new();
        for tok in raw.split_whitespace() {
            if tok != "-1" {
                axes.push(parse_u64_attr("flexcomp.cellcount", tok)?);
            }
        }
        if !axes.is_empty() {
            saw_cellcount = true;
            cell_count_prod = axes
                .iter()
                .fold(1_u64, |acc, &n| acc.saturating_mul(n.max(1)));
            let prod = cellcount_nodes(&axes, order)?;
            if !has_explicit_dof {
                state.untyped_flexcomp_cellcounts.push((axes, prod));
            }
            max_points = max_points.max(prod);
        }
    }
    if !saw_cellcount {
        if is_interpolated {
            let min_nodes = order.saturating_add(1).saturating_pow(3);
            max_points = max_points.max(min_nodes);
        }
        if !has_explicit_dof {
            state.untyped_flexcomp_omitted_cellcounts.push(max_points);
        }
    }
    record_interp_flex_work(
        cell_count_prod,
        order,
        is_interpolated,
        has_explicit_dof,
        state,
    );

    state.last_flexcomp_points = max_points;
    state.raw_flexcomp_points = state.raw_flexcomp_points.saturating_add(max_points);
    let expanded = max_points.saturating_mul(mult);
    state.total_flexcomp_points = state.total_flexcomp_points.saturating_add(expanded);
    state.total_bodies = state.total_bodies.saturating_add(expanded);
    state.total_joints = state
        .total_joints
        .saturating_add(expanded.saturating_mul(3));
    state.flexcomp_dofs = state
        .flexcomp_dofs
        .saturating_add(expanded.saturating_mul(3));
    if state.total_flexcomp_points > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "cumulative `<flexcomp>` points exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }
    let current_dofs = state.current_dofs();
    if current_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({current_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }
    Ok(())
}

fn parse_mesh_builtin_params(
    attrs: &[(String, &str)],
    builtins: &[String],
    state: &mut XmlSafetyState,
) -> Result<(f64, f64), ToolError> {
    let mut local_max_p0: f64 = 0.0;
    let mut local_max_p1: f64 = 0.0;
    for (_, raw_params) in attrs.iter().filter(|(k, _)| k == "params") {
        let vals: Result<Vec<f64>, ToolError> = raw_params
            .split_whitespace()
            .map(|t| {
                let v: f64 = t.parse().map_err(|_| {
                    ToolError::InvalidInput(format!("invalid `<mesh params>` value `{t}`"))
                })?;
                if !v.is_finite() {
                    return Err(ToolError::InvalidInput(format!(
                        "non-finite `<mesh params>` value `{t}`"
                    )));
                }
                Ok(v.abs())
            })
            .collect();
        let vals = vals?;
        let p0 = vals.first().copied().unwrap_or(0.0);
        let p1 = vals.get(1).copied().unwrap_or(0.0);
        local_max_p0 = local_max_p0.max(p0);
        local_max_p1 = local_max_p1.max(p1);
        if state.in_default() || builtins.is_empty() {
            state.default_has_mesh_params = true;
            state.max_inherited_mesh_p0 = state.max_inherited_mesh_p0.max(p0);
            state.max_inherited_mesh_p1 = state.max_inherited_mesh_p1.max(p1);
        }
        if p0 > 256.0 || p1 > 256.0 || p0 * p1 > 16_384.0 {
            return Err(ToolError::InvalidInput(
                "`<mesh>` resolution `params` exceed safety limit".to_owned(),
            ));
        }
        for kind in builtins {
            if matches!(kind.as_str(), "wedge" | "plate")
                && (p0 > 128.0 || p1 > 128.0 || (p0 + 1.0) * (p1 + 1.0) > 2_048.0)
            {
                return Err(ToolError::InvalidInput(format!(
                    "`<mesh builtin=\"{kind}\">` resolution params exceed safety limit"
                )));
            }
        }
    }
    Ok((local_max_p0, local_max_p1))
}

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn estimate_builtin_mesh_verts(
    kind: &str,
    eff_p0: f64,
    eff_p1: f64,
    state: &mut XmlSafetyState,
) -> Result<u64, ToolError> {
    match kind {
        "supersphere" | "supertorus" => {
            state.has_supersphere_or_supertorus_mesh = true;
            if eff_p0 > 44.0 {
                return Err(ToolError::InvalidInput(format!(
                    "`<mesh builtin=\"{kind}\">` resolution params exceed safety limit"
                )));
            }
            let r = (eff_p0.ceil() as u64).saturating_add(1);
            Ok(r.saturating_mul(r))
        }
        "wedge" | "plate" => {
            state.has_wedge_or_plate_mesh = true;
            let rx = (eff_p0.ceil() as u64).saturating_add(1);
            let ry = (eff_p1.ceil() as u64).saturating_add(1);
            let verts = rx.saturating_mul(ry);
            if verts > MAX_XML_MESH_VERTICES_SINGLE {
                return Err(ToolError::InvalidInput(format!(
                    "`<mesh builtin=\"{kind}\">` vertex count ({verts}) exceeds safety limit ({MAX_XML_MESH_VERTICES_SINGLE})"
                )));
            }
            Ok(verts)
        }
        "sphere" => {
            state.has_sphere_mesh = true;
            let subdiv = eff_p0.ceil() as u64;
            let verts = match subdiv {
                0 => 12,
                1 => 42,
                2 => 162,
                3 => 642,
                _ => 2_562,
            };
            if verts > MAX_XML_MESH_VERTICES_SINGLE {
                return Err(ToolError::InvalidInput(format!(
                    "`<mesh builtin=\"sphere\">` vertex count ({verts}) exceeds safety limit ({MAX_XML_MESH_VERTICES_SINGLE})"
                )));
            }
            Ok(verts)
        }
        "hemisphere" => Ok(266),
        "cone" => Ok((eff_p0.ceil() as u64).saturating_mul(2).saturating_add(2)),
        _ => Ok(0),
    }
}

fn check_mesh_builtin_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let in_default = state.in_default();
    if !in_default {
        state.total_meshes = state.total_meshes.saturating_add(1);
        if state.total_meshes > MAX_XML_MESH_COUNT {
            return Err(ToolError::InvalidInput(format!(
                "`<mesh>` count exceeds safety limit ({MAX_XML_MESH_COUNT})"
            )));
        }
    }
    let mut builtins = Vec::new();
    for (_, v) in attrs.iter().filter(|(k, _)| k == "builtin") {
        reject_xml_entity("mesh.builtin", v)?;
        builtins.push(v.trim().to_ascii_lowercase());
    }
    if !builtins.is_empty() {
        state.has_faceless_mesh = true;
        if in_default {
            state.default_has_builtin_mesh = true;
        } else {
            state.builtin_mesh_count = state.builtin_mesh_count.saturating_add(1);
            if state.builtin_mesh_count > MAX_XML_BUILTIN_MESHES {
                return Err(ToolError::InvalidInput(format!(
                    "procedural `<mesh builtin>` count exceeds safety limit ({MAX_XML_BUILTIN_MESHES})"
                )));
            }
        }
    } else if !in_default {
        state.untyped_mesh_count = state.untyped_mesh_count.saturating_add(1);
    }

    let has_explicit_face = attrs.iter().any(|(k, _)| k == "face");
    for (_, raw_vert) in attrs.iter().filter(|(k, _)| k == "vertex") {
        reject_xml_entity("mesh.vertex", raw_vert)?;
        let verts = (raw_vert.split_whitespace().count() as u64).div_ceil(3);
        if verts > MAX_XML_MESH_VERTICES_SINGLE {
            return Err(ToolError::InvalidInput(format!(
                "`<mesh>` vertex count ({verts}) exceeds safety limit ({MAX_XML_MESH_VERTICES_SINGLE})"
            )));
        }
        if !has_explicit_face {
            state.has_faceless_mesh = true;
        }
        state.max_mesh_vertices = state.max_mesh_vertices.max(verts);
        if !in_default {
            state.inline_mesh_hull_work = state
                .inline_mesh_hull_work
                .saturating_add(verts.saturating_mul(verts));
            state.total_mesh_vertices = state.total_mesh_vertices.saturating_add(verts);
            if state.total_mesh_vertices > MAX_XML_TOTAL_MESH_VERTICES {
                return Err(ToolError::InvalidInput(format!(
                    "cumulative `<mesh>` vertices ({}) exceed safety limit ({MAX_XML_TOTAL_MESH_VERTICES})",
                    state.total_mesh_vertices
                )));
            }
        }
    }
    for (_, raw_face) in attrs.iter().filter(|(k, _)| k == "face") {
        reject_xml_entity("mesh.face", raw_face)?;
        let faces = (raw_face.split_whitespace().count() as u64).div_ceil(3);
        state.max_mesh_faces = state.max_mesh_faces.max(faces);
        state.total_mesh_faces = state.total_mesh_faces.saturating_add(faces);
        if state.total_mesh_faces > MAX_XML_TOTAL_MESH_FACES {
            return Err(ToolError::InvalidInput(format!(
                "cumulative `<mesh>` faces ({}) exceed safety limit ({MAX_XML_TOTAL_MESH_FACES})",
                state.total_mesh_faces
            )));
        }
    }
    let (local_max_p0, local_max_p1) = parse_mesh_builtin_params(attrs, &builtins, state)?;

    let eff_p0 = if local_max_p0 > 0.0 {
        local_max_p0
    } else {
        state.max_inherited_mesh_p0
    };
    let eff_p1 = if local_max_p1 > 0.0 {
        local_max_p1
    } else {
        state.max_inherited_mesh_p1
    };
    for kind in &builtins {
        let est_verts = estimate_builtin_mesh_verts(kind, eff_p0, eff_p1, state)?;
        let est_faces = est_verts.saturating_mul(2);
        state.max_mesh_vertices = state.max_mesh_vertices.max(est_verts);
        state.max_builtin_mesh_verts = state.max_builtin_mesh_verts.max(est_verts);
        state.max_mesh_faces = state.max_mesh_faces.max(est_faces);
        if in_default {
            state.default_builtin_mesh_verts = state.default_builtin_mesh_verts.max(est_verts);
        } else {
            state.total_mesh_vertices = state.total_mesh_vertices.saturating_add(est_verts);
            state.total_mesh_faces = state.total_mesh_faces.saturating_add(est_faces);
            if state.total_mesh_vertices > MAX_XML_TOTAL_MESH_VERTICES
                || state.total_mesh_faces > MAX_XML_TOTAL_MESH_FACES
            {
                return Err(ToolError::InvalidInput(format!(
                    "cumulative `<mesh>` geometry exceeds safety limit ({MAX_XML_TOTAL_MESH_VERTICES} vertices, {MAX_XML_TOTAL_MESH_FACES} faces)"
                )));
            }
        }
    }
    Ok(())
}

fn check_numeric_tag(
    attrs: &[(String, &str)],
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let mut item_scalars: u64 = 0;
    for (k, raw) in attrs {
        if k == "size" {
            let n = parse_u64_attr("numeric.size", raw)?;
            item_scalars = item_scalars.max(n);
        } else if k == "data" {
            reject_xml_entity("numeric.data", raw)?;
            let count = raw.split_whitespace().count() as u64;
            item_scalars = item_scalars.max(count);
        }
    }
    state.total_numeric_scalars = state.total_numeric_scalars.saturating_add(item_scalars);
    if item_scalars > MAX_XML_NUMERIC_SINGLE || state.total_numeric_scalars > MAX_XML_NUMERIC_TOTAL
    {
        return Err(ToolError::InvalidInput(format!(
            "`<numeric>` scalar count ({item_scalars}) exceeds safety limit ({MAX_XML_NUMERIC_SINGLE} per item, {MAX_XML_NUMERIC_TOTAL} total)"
        )));
    }
    Ok(())
}

fn check_size_tag(
    attrs: &[(String, &str)],
    self_closing: bool,
    state: &mut XmlSafetyState,
) -> Result<(), ToolError> {
    let valid_parent = state.is_valid_mujoco_child(self_closing);
    for (k, v) in attrs {
        match k.as_str() {
            "memory" => {
                let parsed = check_memory_spec(v)?;
                if valid_parent && parsed.is_some() {
                    state.explicit_memory_bytes = parsed;
                }
            }
            "nstack" | "nuserdata" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_SIZE_SCALARS {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {k}=\"{t}\">` exceeds safety limit ({MAX_XML_SIZE_SCALARS})"
                        )));
                    }
                    if k == "nstack" {
                        state.explicit_nstack = state.explicit_nstack.max(n);
                    }
                }
            }
            "njmax" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NJMAX {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size njmax=\"{t}\">` exceeds safety limit ({MAX_XML_NJMAX})"
                        )));
                    }
                    state.explicit_njmax = Some(state.explicit_njmax.unwrap_or(0).max(n));
                }
            }
            "nconmax" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NCONMAX {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size nconmax=\"{t}\">` exceeds safety limit ({MAX_XML_NCONMAX})"
                        )));
                    }
                    state.explicit_nconmax = Some(state.explicit_nconmax.unwrap_or(0).max(n));
                }
            }
            "nkey" => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(k, t)?;
                    if n > MAX_XML_NKEY {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size nkey=\"{t}\">` exceeds safety limit ({MAX_XML_NKEY})"
                        )));
                    }
                    state.total_keys = state.total_keys.max(n);
                }
            }
            attr if attr.starts_with("nuser_") => {
                let t = v.trim();
                if t != "-1" {
                    let n = parse_u64_attr(attr, t)?;
                    if n > MAX_XML_NUSER {
                        return Err(ToolError::InvalidInput(format!(
                            "`<size {attr}=\"{t}\">` exceeds safety limit ({MAX_XML_NUSER})"
                        )));
                    }
                    record_nuser_attr(attr, n, state);
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn record_nuser_attr(attr: &str, n: u64, state: &mut XmlSafetyState) {
    match attr {
        "nuser_body" => state.nuser_body = state.nuser_body.max(n),
        "nuser_jnt" => state.nuser_jnt = state.nuser_jnt.max(n),
        "nuser_geom" => state.nuser_geom = state.nuser_geom.max(n),
        "nuser_site" => state.nuser_site = state.nuser_site.max(n),
        "nuser_cam" => state.nuser_cam = state.nuser_cam.max(n),
        "nuser_tendon" => state.nuser_tendon = state.nuser_tendon.max(n),
        "nuser_actuator" => state.nuser_actuator = state.nuser_actuator.max(n),
        "nuser_sensor" => state.nuser_sensor = state.nuser_sensor.max(n),
        _ => {}
    }
}

fn check_sdf_and_hull_budget(
    state: &XmlSafetyState,
    deferred_mesh_verts: u64,
    deferred_mesh_faces: u64,
    deferred_builtin_verts: u64,
    total_builtin_meshes: u64,
    compile_passes: u64,
) -> Result<(), ToolError> {
    let builtin_hull_v = deferred_builtin_verts.max(state.max_builtin_mesh_verts);
    let total_hull_work = state.inline_mesh_hull_work.saturating_add(
        total_builtin_meshes.saturating_mul(builtin_hull_v.saturating_mul(builtin_hull_v)),
    );
    if total_hull_work.saturating_mul(compile_passes) > MAX_XML_MESH_HULL_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated `<mesh>` convex-hull work ({}) exceeds safety limit ({MAX_XML_MESH_HULL_WORK})",
            total_hull_work.saturating_mul(compile_passes)
        )));
    }
    let eff_sdf_geoms = if state.default_geom_is_sdf {
        state.total_geoms
    } else {
        state.total_sdf_geoms
    };
    if eff_sdf_geoms > MAX_XML_SDF_GEOMS {
        return Err(ToolError::InvalidInput(format!(
            "`<geom type=\"sdf\">` count ({eff_sdf_geoms}) exceeds safety limit ({MAX_XML_SDF_GEOMS})"
        )));
    }
    if eff_sdf_geoms > 0 {
        let sdf_work = deferred_mesh_faces
            .max(1)
            .saturating_mul(eff_sdf_geoms)
            .saturating_mul(compile_passes);
        if deferred_mesh_verts > MAX_XML_SDF_MESH_VERTICES
            || deferred_mesh_faces > MAX_XML_SDF_MESH_FACES
            || sdf_work > MAX_XML_SDF_WORK
        {
            return Err(ToolError::InvalidInput(format!(
                "`<geom type=\"sdf\">` mesh octree budget (verts={deferred_mesh_verts}, faces={deferred_mesh_faces}, work={sdf_work}) exceeds safety limit ({MAX_XML_SDF_WORK})"
            )));
        }
    }
    Ok(())
}

fn finalize_mesh_and_sdf_budget(state: &XmlSafetyState) -> Result<(u64, u64), ToolError> {
    let compile_passes = 1_u64
        .saturating_add(u64::from(state.compiler_fusestatic))
        .saturating_add(u64::from(state.compiler_discardvisual));
    if state.default_has_mesh_params
        && ((state.has_supersphere_or_supertorus_mesh && state.max_inherited_mesh_p0 > 44.0)
            || (state.has_wedge_or_plate_mesh
                && (state.max_inherited_mesh_p0 > 128.0
                    || state.max_inherited_mesh_p1 > 128.0
                    || (state.max_inherited_mesh_p0 + 1.0) * (state.max_inherited_mesh_p1 + 1.0)
                        > 2_048.0))
            || (state.has_sphere_mesh && state.max_inherited_mesh_p0 >= 4.0))
    {
        return Err(ToolError::InvalidInput(
            "procedural `<mesh builtin>` resolution params exceed safety limit".to_owned(),
        ));
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (deferred_mesh_verts, deferred_builtin_verts) = {
        let mut builtin_v = state.default_builtin_mesh_verts;
        if state.default_has_mesh_params {
            if state.has_supersphere_or_supertorus_mesh && state.max_inherited_mesh_p0 > 0.0 {
                let r = (state.max_inherited_mesh_p0.ceil() as u64).saturating_add(1);
                builtin_v = builtin_v.max(r.saturating_mul(r));
            }
            if state.has_wedge_or_plate_mesh
                && (state.max_inherited_mesh_p0 > 0.0 || state.max_inherited_mesh_p1 > 0.0)
            {
                let rx = (state.max_inherited_mesh_p0.ceil() as u64).saturating_add(1);
                let ry = (state.max_inherited_mesh_p1.ceil() as u64).saturating_add(1);
                builtin_v = builtin_v.max(rx.saturating_mul(ry));
            }
            if state.has_sphere_mesh {
                let sv = match state.max_inherited_mesh_p0.ceil() as u64 {
                    0 => 12,
                    1 => 42,
                    2 => 162,
                    3 => 642,
                    _ => 2_562,
                };
                builtin_v = builtin_v.max(sv);
            }
        }
        (state.max_mesh_vertices.max(builtin_v), builtin_v)
    };
    if deferred_mesh_verts > MAX_XML_MESH_VERTICES_SINGLE {
        return Err(ToolError::InvalidInput(format!(
            "`<mesh>` vertex count ({deferred_mesh_verts}) exceeds safety limit ({MAX_XML_MESH_VERTICES_SINGLE})"
        )));
    }
    let deferred_mesh_faces = state
        .max_mesh_faces
        .max(deferred_builtin_verts.saturating_mul(2))
        .max(if state.has_faceless_mesh {
            deferred_mesh_verts.saturating_mul(2)
        } else {
            0
        });

    let total_builtin_meshes =
        state
            .builtin_mesh_count
            .saturating_add(if state.default_has_builtin_mesh {
                state.untyped_mesh_count
            } else {
                0
            });
    if state.default_has_builtin_mesh && state.untyped_mesh_count > 0 {
        if total_builtin_meshes > MAX_XML_BUILTIN_MESHES {
            return Err(ToolError::InvalidInput(format!(
                "inherited procedural `<mesh builtin>` count ({total_builtin_meshes}) exceeds safety limit ({MAX_XML_BUILTIN_MESHES})"
            )));
        }
        let extra_verts = state
            .untyped_mesh_count
            .saturating_mul(deferred_builtin_verts);
        let extra_faces = extra_verts.saturating_mul(2);
        if state.total_mesh_vertices.saturating_add(extra_verts) > MAX_XML_TOTAL_MESH_VERTICES
            || state.total_mesh_faces.saturating_add(extra_faces) > MAX_XML_TOTAL_MESH_FACES
        {
            return Err(ToolError::InvalidInput(format!(
                "inherited `<mesh>` geometry exceeds safety limit ({MAX_XML_TOTAL_MESH_VERTICES} vertices, {MAX_XML_TOTAL_MESH_FACES} faces)"
            )));
        }
    }

    check_sdf_and_hull_budget(
        state,
        deferred_mesh_verts,
        deferred_mesh_faces,
        deferred_builtin_verts,
        total_builtin_meshes,
        compile_passes,
    )?;
    Ok((deferred_mesh_verts, deferred_mesh_faces))
}

/// Enforce cumulative entity, deferred `<default>`, texture, sensor, actuator,
/// `nuser_*`, keyframe, lengthrange, and quadratic arena allocation budgets
/// *before* handing XML to `cortenforge-mj-compile`.
fn finalize_xml_safety(state: &XmlSafetyState) -> Result<XmlStepWorkProfile, ToolError> {
    if state.option_is_discrete && state.option_ipc {
        return Err(ToolError::InvalidInput(
            "`<option integrator=\"discrete\"><flag ipc=\"enable\"/></option>` is disabled in sandboxed MCP mode"
                .to_owned(),
        ));
    }
    let (deferred_mesh_verts, deferred_mesh_faces) = finalize_mesh_and_sdf_budget(state)?;
    finalize_texture_budget(state)?;
    let flex = finalize_flex_budget(state, deferred_mesh_verts, deferred_mesh_faces)?;
    let (total_bodies, total_joints, total_dofs, est_flex_elems, total_flex_verts) = (
        flex.total_bodies,
        flex.total_joints,
        flex.total_dofs,
        flex.est_flex_elems,
        flex.total_flex_verts,
    );
    if state.compiler_fusestatic && total_bodies > MAX_XML_FUSESTATIC_BODIES {
        return Err(ToolError::InvalidInput(format!(
            "`<compiler fusestatic=\"true\">` body count ({total_bodies}) exceeds safety limit ({MAX_XML_FUSESTATIC_BODIES})"
        )));
    }

    let (eff_tendons, eff_wraps, eff_actuators, eff_sensors, eff_equalities, eff_pairs) =
        check_global_object_counts(state)?;

    let max_contacts = check_conbuffer_budget(state, est_flex_elems, total_flex_verts, eff_pairs)?;

    let sparse_stats = check_sparse_jacobian_budget(
        state,
        total_bodies,
        total_dofs,
        eff_actuators,
        eff_tendons,
        est_flex_elems,
    )?;

    let (total_na, total_lr_steps, sensor_geom_ops) = finalize_sensor_and_actuator_budget(
        state,
        flex,
        sparse_stats.eff_chain_dofs,
        eff_actuators,
        deferred_mesh_verts,
        deferred_mesh_faces,
        max_contacts,
    )?;

    check_aux_buffer_budgets(
        state,
        total_bodies,
        total_joints,
        total_dofs,
        total_na,
        eff_tendons,
        eff_actuators,
        eff_sensors,
        est_flex_elems,
    )?;

    let eff_spatial_chain_ops = state
        .raw_spatial_chain_ops
        .saturating_add(spatial_chain_cubic_ops(state.cur_spatial_geom_run))
        .saturating_mul(state.total_replicate_product);
    check_compile_const_work_budget(
        state,
        flex,
        sparse_stats,
        eff_tendons,
        eff_wraps,
        eff_actuators,
        eff_spatial_chain_ops,
    )?;

    let work_profile = check_step_and_lr_work_budget(
        state,
        flex,
        sparse_stats,
        eff_equalities,
        eff_tendons,
        eff_wraps,
        eff_actuators,
        eff_sensors,
        eff_pairs,
        deferred_mesh_verts,
        deferred_mesh_faces,
        max_contacts,
        sensor_geom_ops.saturating_add(eff_spatial_chain_ops),
        total_lr_steps,
    )?;

    check_arena_budget(
        state,
        total_bodies,
        total_joints,
        total_dofs,
        total_na,
        eff_actuators,
        eff_tendons,
        eff_wraps,
        eff_equalities,
    )?;
    Ok(work_profile)
}

fn check_global_object_counts(
    state: &XmlSafetyState,
) -> Result<(u64, u64, u64, u64, u64, u64), ToolError> {
    let rep = state.total_replicate_product;
    if state.total_replicates > 0 {
        let expanded_attr_bytes = state
            .expanded_inline_replicate_attr_bytes
            .saturating_add(state.raw_replicable_attr_bytes.saturating_mul(rep))
            .saturating_add(state.replicated_sep_bytes);
        if expanded_attr_bytes > MAX_XML_AUX_BUFFER_BYTES {
            return Err(ToolError::InvalidInput(format!(
                "expanded `<replicate>` attribute bytes ({expanded_attr_bytes} bytes) exceed safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)"
            )));
        }
    }
    if state.raw_flexes.saturating_mul(rep) > MAX_XML_FLEXES
        || state.raw_skins.saturating_mul(rep) > MAX_XML_SKINS
    {
        return Err(ToolError::InvalidInput(format!(
            "expanded `<flex>`/`<skin>` count exceeds safety limit ({MAX_XML_FLEXES})"
        )));
    }
    let eff_tendons = state.raw_tendons.saturating_mul(rep);
    let eff_wraps = state.raw_wraps.saturating_mul(rep);
    let eff_actuators = state.raw_actuators.saturating_mul(rep);
    let eff_sensors = state.raw_sensors.saturating_mul(rep);
    let eff_equalities = state.raw_equalities.saturating_mul(rep);
    let eff_pairs = state.raw_pairs.saturating_mul(rep);
    let eff_excludes = state.raw_excludes.saturating_mul(rep);
    let eff_tuples = state.raw_tuples.saturating_mul(rep);
    let eff_tuple_elems = state.raw_tuple_elements.saturating_mul(rep);
    let eff_skin_tokens = state.raw_skin_tokens.saturating_mul(rep);

    if eff_tendons > MAX_XML_GLOBAL_OBJECTS
        || eff_actuators > MAX_XML_GLOBAL_OBJECTS
        || eff_sensors > MAX_XML_GLOBAL_OBJECTS
        || eff_equalities > MAX_XML_GLOBAL_OBJECTS
        || eff_tuples > MAX_XML_GLOBAL_OBJECTS
    {
        return Err(ToolError::InvalidInput(format!(
            "expanded tendon/actuator/sensor/equality/tuple count exceeds safety limit ({MAX_XML_GLOBAL_OBJECTS})"
        )));
    }
    if eff_wraps > MAX_XML_TENDON_WRAPS || eff_tuple_elems > MAX_XML_TENDON_WRAPS {
        return Err(ToolError::InvalidInput(format!(
            "expanded tendon wrap / tuple element count exceeds safety limit ({MAX_XML_TENDON_WRAPS})"
        )));
    }
    if eff_pairs > MAX_XML_PAIRS || eff_excludes > MAX_XML_PAIRS {
        return Err(ToolError::InvalidInput(format!(
            "expanded contact pair/exclude count exceeds safety limit ({MAX_XML_PAIRS})"
        )));
    }
    if eff_skin_tokens > MAX_XML_SKIN_TOKENS_TOTAL {
        return Err(ToolError::InvalidInput(format!(
            "expanded `<skin>` geometry/weight tokens ({eff_skin_tokens}) exceed safety limit ({MAX_XML_SKIN_TOKENS_TOTAL})"
        )));
    }
    Ok((
        eff_tendons,
        eff_wraps,
        eff_actuators,
        eff_sensors,
        eff_equalities,
        eff_pairs,
    ))
}

fn check_conbuffer_budget(
    state: &XmlSafetyState,
    est_flex_elems: u64,
    total_flex_verts: u64,
    eff_pairs: u64,
) -> Result<u64, ToolError> {
    let eff_hfield_geoms = if state.default_geom_is_hfield {
        state.total_geoms
    } else {
        state.total_hfield_geoms
    };
    let eff_sdf_geoms = if state.default_geom_is_sdf {
        state.total_geoms
    } else {
        state.total_sdf_geoms
    };
    let eff_non_sphere = if state.default_geom_non_sphere {
        state.total_geoms
    } else {
        state.total_non_sphere_geoms
    };
    let sphere_geoms = state.total_geoms.saturating_sub(eff_non_sphere);

    // Mirror `collision/driver.rs::pair_max_contact`: `Box×Box = 8`, `Sphere×other = 1`,
    // `Plane×Flex = 2 * flex_vertnum`, `Hfield/SDF/FlexElem/explicit <pair> = MJ_MAXCONPAIR (50)`,
    // `MjPreContact (80 B) + flexbuffer (4 B)`.
    let non_sphere_pairs = eff_non_sphere
        .saturating_mul(eff_non_sphere.saturating_sub(1))
        .saturating_div(2);
    let sphere_pairs = sphere_geoms.saturating_mul(state.total_geoms.saturating_sub(1));
    let high_con_pairs = eff_hfield_geoms
        .saturating_mul(state.total_geoms)
        .saturating_add(eff_sdf_geoms.saturating_mul(state.total_geoms))
        .saturating_add(state.total_geoms.saturating_mul(est_flex_elems))
        .saturating_add(
            est_flex_elems
                .saturating_mul(est_flex_elems.saturating_sub(1))
                .saturating_div(2),
        )
        .saturating_add(eff_pairs);
    let plane_flex_con = state
        .total_geoms
        .saturating_mul(total_flex_verts)
        .saturating_mul(2);
    let est_maxcon = non_sphere_pairs
        .saturating_mul(8)
        .saturating_add(sphere_pairs)
        .saturating_add(high_con_pairs.saturating_mul(50))
        .saturating_add(plane_flex_con);
    let est_bytes = est_maxcon.saturating_mul(84);
    if est_bytes > MAX_SIM_CONBUFFER_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "estimated narrowphase contact scratch ({est_bytes} bytes) exceeds safety limit ({MAX_SIM_CONBUFFER_BYTES} bytes)"
        )));
    }
    // Engine ignores `nconmax` at runtime; active contacts are bounded only by candidate
    // capacity and the actual `data.arena` byte limit.
    let eff_arena = state
        .explicit_memory_bytes
        .unwrap_or_else(|| u64::from(MAX_SIM_ARENA_BYTES));
    let contact_size = (std::mem::size_of::<mujoco::MjContact>() as u64).max(128);
    Ok(est_maxcon.min(eff_arena.saturating_div(contact_size)))
}

#[allow(clippy::too_many_arguments)]
fn estimate_solver_work(
    nefc: u64,
    nv: u64,
    nd: u64,
    discrete_rank1_nnz: u64,
    eff_clique: u64,
    efc_j_width: u64,
    mode: SolverMode,
    iterations: u64,
    ls_iterations: u64,
    noslip_iterations: u64,
) -> u64 {
    if nefc == 0 && !mode.is_discrete {
        return 0;
    }
    let is_pgs = mode.kind == SolverKind::Pgs;
    let is_newton = mode.kind == SolverKind::Newton;
    let chol_work = nv
        .saturating_mul(eff_clique)
        .saturating_mul(eff_clique)
        .saturating_div(3);
    let newton_chol = if is_newton { chol_work } else { 0 };
    let discrete_matvec = if mode.is_discrete {
        nd.max(nv)
            .saturating_add(discrete_rank1_nnz.saturating_mul(2))
    } else {
        nd.max(nv)
    };
    // `integrator="discrete" solver="Newton"` runs `eff_lower_cap_inner` + `eff_lower_inner`
    // (`2 * sum_r nnz(r)^2 <= 2 * discrete_rank1_nnz * eff_clique`) in `eff_solve_newton`, and
    // a second time inside `make_hessian` whenever `nefc > 0`.
    let discrete_gram = if mode.is_discrete && is_newton {
        discrete_rank1_nnz
            .saturating_mul(eff_clique.max(1))
            .saturating_mul(2)
    } else {
        0
    };
    let discrete_work = if mode.is_discrete {
        // `integrator="discrete"` runs `eff_solve` (`eff_solve_newton` / SGS / PCG over
        // `nJten + nJmom + nJfe + eff_interp_flex_work`) and `eff_chol_numeric_blocked` (`O(nv*clique^2/6)`)
        // independently of `nefc == 0`, `iterations == 0`, and `solver`.
        if is_newton {
            iterations
                .max(1)
                .saturating_mul(newton_chol.max(discrete_matvec))
                .saturating_add(discrete_gram)
        } else {
            iterations
                .max(1)
                .saturating_mul(discrete_matvec)
                .saturating_add(chol_work.saturating_div(2))
        }
    } else {
        0
    };
    if nefc == 0 {
        return discrete_work;
    }
    // `make_constraint`, `fwd_constraint_core`, `warmstart`, and `sol_primal` init unconditionally
    // sweep `efc_J` (`>= 5` passes) whenever `nefc > 0`, even when `solver="CG"` and `iterations == 0`.
    let efc_base_work = nefc.saturating_mul(efc_j_width.max(1)).saturating_mul(5);
    // `forward.rs`: dual `sol_noslip` runs whenever `PGS` is active OR `!PRIMALNOSLIP`.
    let dual_noslip = is_pgs || !mode.primalnoslip;
    let pgs_iters = if is_pgs { iterations } else { 0 }.saturating_add(if dual_noslip {
        noslip_iterations
    } else {
        0
    });
    let primal_iters = if is_pgs { 0 } else { iterations };
    let pgs_work = pgs_iters.saturating_mul(nefc.saturating_mul(nefc));
    // `make_ar_numeric` runs whenever `is_dual` (`PGS`), dual `noslip`, or `diagexact` is active,
    // regardless of `iterations == 0`.
    let ar_work = if is_pgs || (dual_noslip && noslip_iterations > 0) || mode.diagexact {
        nefc.saturating_mul(nefc).saturating_mul(nv.max(1))
    } else {
        0
    };
    // `primal_init_newton` unconditionally runs `make_hessian` (`J^T D J` = `nefc * w*(w+1)/2` +
    // `eff_lower` Gram under `discrete`) and Cholesky even when `iterations == 0`; `hessian_cone_folded`
    // and `ndowndate >= 32` full rebuilds can repeat `J^T D J` during Newton iterations.
    // Under `integrator="discrete" solver="CG"`, `eff_prec_fold_tree_blocks` (`eff_accum_row_to_blocks`)
    // similarly folds `efc_J` (`nefc * w*(w+1)/2`) and `eff_rank1_next` (`nr1 * clique / 2`) before
    // the iteration loop (even at `iterations == 0`).
    let w = efc_j_width.max(1);
    let efc_gram = nefc
        .saturating_mul(w)
        .saturating_mul(w.saturating_add(1))
        .saturating_div(2);
    let hessian_asm = if is_newton { efc_gram } else { 0 };
    let discrete_cg_fold = if mode.is_discrete && mode.kind == SolverKind::Cg {
        efc_gram.saturating_add(
            discrete_rank1_nnz
                .saturating_mul(eff_clique.max(1))
                .saturating_div(2),
        )
    } else {
        0
    };
    let init_primal = if is_newton {
        newton_chol
            .saturating_add(hessian_asm)
            .saturating_add(discrete_gram)
    } else {
        discrete_cg_fold
    };
    let primal_outer = if !is_pgs && mode.primalnoslip {
        1_u64.saturating_add(noslip_iterations)
    } else {
        1
    };
    let primal_work = primal_iters
        .saturating_mul(
            nefc.saturating_mul(nv.max(1).saturating_add(ls_iterations))
                .saturating_add(discrete_matvec)
                .saturating_add(newton_chol)
                .saturating_add(hessian_asm),
        )
        .saturating_add(init_primal)
        .saturating_mul(primal_outer);
    efc_base_work
        .saturating_add(pgs_work)
        .saturating_add(ar_work)
        .saturating_add(primal_work)
        .saturating_add(discrete_work)
}

fn estimate_collision_work(
    state: &XmlSafetyState,
    total_bodies: u64,
    eff_pairs: u64,
    est_flex_elems: u64,
    deferred_mesh_verts: u64,
    deferred_mesh_faces: u64,
) -> (u64, u64) {
    let eff_hfield_geoms = if state.default_geom_is_hfield {
        state.total_geoms
    } else {
        state.total_hfield_geoms
    };
    let eff_sdf_geoms = if state.default_geom_is_sdf {
        state.total_geoms
    } else {
        state.total_sdf_geoms
    };
    let eff_mesh_geoms = if state.default_geom_is_mesh {
        state.total_geoms
    } else {
        state.total_mesh_geoms
    };
    let eff_ccd_geoms = if state.default_geom_is_ccd {
        state.total_geoms
    } else {
        state.total_ccd_geoms
    };
    let base_pairs = total_bodies
        .saturating_mul(total_bodies)
        .saturating_div(2)
        .max(
            state
                .total_geoms
                .saturating_mul(state.total_geoms)
                .saturating_div(4),
        );
    let hfield_pairs = eff_hfield_geoms
        .saturating_mul(state.total_geoms.saturating_add(est_flex_elems))
        .saturating_add(if eff_hfield_geoms > 0 { eff_pairs } else { 0 });
    let hfield_prisms = hfield_pairs
        .saturating_mul(state.max_hfield_cells.max(1))
        .saturating_mul(2);
    // `collide_sdf_pair` visits up to `8^4 = 4,096` depth-4 octree leaves; against a `Mesh` geom
    // each leaf runs up to 2 `mesh_closest_signed_point` BVH queries (`O(faces)` triangle tests).
    let sdf_mesh_pairs = eff_sdf_geoms.saturating_mul(eff_mesh_geoms).saturating_add(
        if eff_sdf_geoms > 0 && eff_mesh_geoms > 0 {
            eff_pairs
        } else {
            0
        },
    );
    let sdf_other_pairs = eff_sdf_geoms
        .saturating_mul(
            state
                .total_geoms
                .saturating_sub(1)
                .saturating_add(est_flex_elems),
        )
        .saturating_add(if eff_sdf_geoms > 0 {
            eff_pairs.saturating_add(hfield_prisms)
        } else {
            0
        });
    let sdf_geom_ops = sdf_mesh_pairs
        .saturating_mul(4_096)
        .saturating_mul(deferred_mesh_faces.max(1))
        .saturating_mul(2)
        .saturating_add(sdf_other_pairs.saturating_mul(4_096));
    let collision_geom_ops = base_pairs
        .saturating_add(hfield_prisms)
        .saturating_add(sdf_geom_ops);

    let ccd_iters = state.option_ccd_iterations.max(1);
    let flex_self_pairs = est_flex_elems
        .saturating_mul(est_flex_elems.saturating_sub(1))
        .saturating_div(2);
    let hfield_epa_pairs =
        if eff_ccd_geoms > 0 || state.total_geoms > eff_hfield_geoms || est_flex_elems > 0 {
            hfield_prisms
        } else {
            0
        };
    let ccd_pairs = eff_ccd_geoms
        .saturating_mul(state.total_geoms.saturating_sub(1))
        .saturating_add(eff_ccd_geoms.saturating_mul(est_flex_elems))
        .saturating_add(flex_self_pairs)
        .saturating_add(if eff_ccd_geoms > 0 || est_flex_elems > 0 {
            eff_pairs
        } else {
            0
        })
        .saturating_add(hfield_epa_pairs);
    let epa_work = ccd_pairs.saturating_mul(ccd_iters.saturating_mul(ccd_iters));
    let mesh_pairs = eff_mesh_geoms
        .saturating_mul(state.total_geoms.saturating_add(est_flex_elems))
        .saturating_add(if eff_mesh_geoms > 0 {
            eff_pairs.saturating_add(hfield_prisms)
        } else {
            0
        });
    let mesh_work = mesh_pairs
        .saturating_mul(ccd_iters.max(16))
        .saturating_mul(deferred_mesh_verts.max(1));
    (collision_geom_ops, epa_work.saturating_add(mesh_work))
}

const fn spatial_chain_cubic_ops(geom_run: u64) -> u64 {
    if geom_run < 2 {
        return 0;
    }
    let n = geom_run.saturating_mul(2).saturating_add(2);
    n.saturating_mul(n).saturating_mul(n)
}

const fn flush_spatial_geom_run(state: &mut XmlSafetyState) {
    let ops = spatial_chain_cubic_ops(state.cur_spatial_geom_run);
    state.raw_spatial_chain_ops = state.raw_spatial_chain_ops.saturating_add(ops);
    state.cur_spatial_geom_run = 0;
}

#[allow(clippy::too_many_arguments)]
fn check_compile_const_work_budget(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_actuators: u64,
    eff_spatial_chain_ops: u64,
) -> Result<(), ToolError> {
    if flex.eff_interp_flex_cells > MAX_XML_INTERP_FLEX_CELLS {
        return Err(ToolError::InvalidInput(format!(
            "interpolated `<flex>`/`<flexcomp>` cell count ({}) exceeds safety limit ({MAX_XML_INTERP_FLEX_CELLS})",
            flex.eff_interp_flex_cells
        )));
    }
    // Compile-time `set_compiled_const` + `count_n_jmom` + `compile_flexes`:
    // - `make_tendon_sparse`: `O(nwrap * chain_dofs * nv)` linear scans.
    // - `count_n_jmom` -> `count_tendon_dofs`: `O(nactuator * nwrap * (2*depth + chain_dofs))`.
    // - `set_inertia0` + `set_damp_ratio`: `(6*nbody + nv + ntendon + 2*nu)` `solve_ld` calls (`~nD` FMAs).
    // - `kinematics0`: spatial tendon cylinder-chain `wrap_chain_impl` / `chain_dp` ops.
    // - `compile_flexes`: FCM subcell quadrature + `81x81` Jacobi `eigendecompose_stiffness` on cut cells.
    let tendon_sparse_work = eff_wraps
        .saturating_mul(sparse.eff_chain_dofs.max(1))
        .saturating_mul(flex.total_dofs.max(1));
    let jmom_tendon_work = if eff_tendons > 0 {
        eff_actuators.saturating_mul(eff_wraps).saturating_mul(
            sparse
                .eff_body_depth
                .saturating_mul(2)
                .saturating_add(sparse.eff_chain_dofs.max(1)),
        )
    } else {
        0
    };
    let inertia_damp_rhs = flex
        .total_bodies
        .saturating_mul(6)
        .saturating_add(flex.total_dofs)
        .saturating_add(eff_tendons)
        .saturating_add(eff_actuators.saturating_mul(2));
    let inertia_damp_work = inertia_damp_rhs.saturating_mul(sparse.est_nd.max(flex.total_dofs));
    let flex_compile_mult: u64 = if state.raw_flex_equalities > 0 {
        2_000
    } else {
        200
    };
    let flex_compile_work = flex
        .eff_interp_flex_work
        .saturating_mul(flex_compile_mult)
        .saturating_add(
            flex.eff_interp_flex_cells
                .saturating_mul(flex.est_flex_elems)
                .saturating_mul(500),
        );
    let compile_const_work = tendon_sparse_work
        .saturating_add(jmom_tendon_work)
        .saturating_add(inertia_damp_work)
        .saturating_add(flex_compile_work)
        .saturating_add(eff_spatial_chain_ops.saturating_mul(GEOM_OP_WORK_WEIGHT));
    if compile_const_work > MAX_SIM_ROLLOUT_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated model compile constant-setup work ({compile_const_work}) exceeds safety limit ({MAX_SIM_ROLLOUT_WORK})"
        )));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn compute_nefc_and_clique(
    state: &XmlSafetyState,
    total_dofs: u64,
    eff_chain_dofs: u64,
    eff_equalities: u64,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_wide_actuators: u64,
    est_flex_elems: u64,
    total_flex_verts: u64,
    max_contacts: u64,
) -> (u64, u64, u64) {
    let eff_constrained_joint_rows = if state.default_joint_constrained {
        total_dofs.saturating_add(state.total_joints)
    } else {
        state.constrained_explicit_joint_rows.saturating_add(
            state
                .constrained_untyped_joints
                .saturating_mul(state.max_default_joint_dofs.max(1).saturating_add(1)),
        )
    };
    // Quadratic `<equality><flexstrain>` emits up to 75 rows/cell; `<equality><flex>` up to `6 * elems`.
    let flex_eq_rows = state
        .raw_flex_equalities
        .saturating_mul(state.total_replicate_product)
        .saturating_mul(est_flex_elems.max(1).saturating_mul(75));
    // Tendons can emit up to 2 rows each (`FrictionTendon` + `LimitTendon`).
    let det_nefc = eff_equalities
        .saturating_mul(6)
        .saturating_add(flex_eq_rows)
        .saturating_add(eff_constrained_joint_rows)
        .saturating_add(eff_tendons.saturating_mul(2));

    let is_dense =
        state.option_jacobian_dense || (!state.option_jacobian_sparse && total_dofs < 60);
    let coupling_trees = 1_u64
        .saturating_add(eff_wraps)
        .saturating_add(eff_equalities)
        .saturating_add(eff_wide_actuators)
        .saturating_add(total_flex_verts)
        .saturating_add(max_contacts);
    let eff_clique = if is_dense {
        total_dofs
    } else {
        total_dofs.min(eff_chain_dofs.max(1).saturating_mul(coupling_trees))
    };
    let eff_arena = state
        .explicit_memory_bytes
        .unwrap_or_else(|| u64::from(MAX_SIM_ARENA_BYTES));
    let is_dense_dual = is_dense
        && (state.option_is_pgs
            || (state.option_noslip_iterations > 0 && !state.option_primalnoslip));
    let arena_nefc_cap = if is_dense_dual {
        (eff_arena / 8).isqrt().min(eff_arena / 128)
    } else {
        eff_arena / 128
    };
    // `condim="6"` pyramidal contacts emit up to 10 constraint rows each.
    let step_nefc = det_nefc
        .saturating_add(max_contacts.saturating_mul(10))
        .min(arena_nefc_cap.max(det_nefc));
    (det_nefc, step_nefc, eff_clique)
}

#[derive(Clone, Copy)]
struct SparseJacobianStats {
    est_nd: u64,
    est_body_jac: u64,
    eff_chain_dofs: u64,
    eff_body_depth: u64,
    eff_wide_actuators: u64,
    eff_body_actuators: u64,
    est_njmom: u64,
    est_njten: u64,
    discrete_rank1_nnz: u64,
}

#[allow(clippy::too_many_arguments)]
fn estimate_velocity_deriv_work(
    state: &XmlSafetyState,
    total_bodies: u64,
    total_dofs: u64,
    eff_tendons: u64,
    eff_actuators: u64,
    sparse: SparseJacobianStats,
    jac_width: u64,
) -> u64 {
    let has_fluid = state.option_density_nonzero || state.option_viscosity_nonzero;
    let eff_fluid_ellip = if state.default_geom_fluid_ellipsoid {
        state.total_geoms
    } else {
        state.total_fluid_ellipsoid_geoms
    };
    // Dense `add_jtbj` scales `O(chain * nv)`; sparse `add_jtbj_sparse` scales `O(chain^2)`.
    let fluid_jac_ops = sparse.eff_chain_dofs.max(1).saturating_mul(jac_width);
    let box_fluid_factor = if state.option_density_nonzero && state.option_viscosity_nonzero {
        12
    } else {
        6
    };
    // `tendon_act_frc_clamped` scans `0..nactuator` (evaluating `sin()` for `dcmotor`) per
    // actuator (up to 3x under `discrete`, 1x under `implicit`/`implicitfast`) when any tendon
    // has `tendon_actfrclimited`.
    let tendon_clamp_work = if state.has_tendon_actfrclimit
        && eff_tendons > 0
        && eff_actuators > 0
        && (state.option_is_discrete || state.option_is_implicit || state.option_is_implicitfast)
    {
        eff_actuators
            .saturating_mul(eff_actuators)
            .saturating_mul(32)
    } else {
        0
    };
    if state.option_is_implicit || state.option_is_implicitfast {
        let fluid_work = if has_fluid {
            eff_fluid_ellip
                .saturating_mul(36)
                .saturating_add(total_bodies.saturating_mul(box_fluid_factor))
                .saturating_mul(fluid_jac_ops)
        } else {
            0
        };
        let act_ten_work = sparse
            .est_njmom
            .saturating_add(sparse.est_njten)
            .saturating_mul(total_dofs.max(sparse.eff_chain_dofs.max(1)));
        let rne_vel_work = if state.option_is_implicit {
            sparse
                .est_nd
                .saturating_add(sparse.est_body_jac)
                .saturating_mul(72)
                .saturating_add(total_dofs.saturating_mul(total_dofs).saturating_div(2))
        } else {
            0
        };
        fluid_work
            .saturating_add(act_ten_work)
            .saturating_add(rne_vel_work)
            .saturating_add(tendon_clamp_work)
    } else if state.option_is_discrete {
        let fluid_work = if has_fluid {
            eff_fluid_ellip
                .saturating_mul(18)
                .saturating_add(total_bodies.saturating_mul(box_fluid_factor))
                .saturating_mul(fluid_jac_ops)
        } else {
            0
        };
        fluid_work.saturating_add(tendon_clamp_work)
    } else {
        0
    }
}

const fn estimate_discrete_flex_work(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    max_contacts: u64,
) -> (u64, u64) {
    if !state.option_is_discrete
        || (state.raw_flexes == 0 && flex.total_flex_verts == 0 && flex.eff_interp_flex_work == 0)
    {
        return (0, 0);
    }
    let chain = if sparse.eff_chain_dofs > 0 {
        sparse.eff_chain_dofs
    } else {
        1
    };
    let chain_sq = chain.saturating_mul(chain);
    // `flex_stiff_assemble_general` (`npe^2 * (3*L^2 + 9*L)`) + `flex_scatter_block_gen` (`48 * elems * L^2`).
    let interp_asm = flex
        .eff_interp_flex_work
        .saturating_div(6)
        .saturating_mul(chain_sq.saturating_add(chain.saturating_mul(3)));
    let elem_asm = flex
        .est_flex_elems
        .saturating_mul(48)
        .saturating_mul(chain_sq);
    let asm_work = interp_asm.saturating_add(elem_asm);
    // `eff_con_k_fill`: up to `3 * nv_con * (nv_con + 1) / 2` FMAs per flex contact (even when `nefc == 0`).
    let nodes_per_con: u64 = if flex.eff_interp_flex_work > 0 { 27 } else { 4 };
    let prod = chain.saturating_mul(nodes_per_con);
    let nv_con = if flex.total_dofs < prod {
        flex.total_dofs
    } else {
        prod
    };
    // `eff_contact_build` -> `contact_pair_multiplicity` scans `0..ncon` with 320-byte `MjContact::eq`
    // comparisons (`O(ncon^2)`) per step when `integrator="discrete"` has passive flex contacts.
    let con_mult_scan = max_contacts.saturating_mul(max_contacts).saturating_mul(8);
    let con_k_work = max_contacts
        .saturating_mul(3)
        .saturating_mul(nv_con)
        .saturating_mul(nv_con.saturating_add(1))
        .saturating_div(2)
        .saturating_add(con_mult_scan);
    (asm_work.saturating_add(con_k_work), asm_work)
}

const fn estimate_flex_con_and_strain_work(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    max_contacts: u64,
) -> (u64, u64) {
    let chain = if sparse.eff_chain_dofs > 0 {
        sparse.eff_chain_dofs
    } else {
        1
    };
    // Non-disjoint flex contact `jac_sum` / `adhesion_with_scratch` sparse merge:
    // `O(ncon * (6 * nb * nv_con + 20 * nv))` covering `condim >= 4` (`nrow = 6`) and flex self-contact.
    let flex_con_jac = if (state.raw_flexes > 0 || flex.total_flex_verts > 0) && max_contacts > 0 {
        let nb: u64 = if flex.eff_interp_flex_work > 0 { 54 } else { 8 };
        let prod = chain.saturating_mul(nb);
        let nv_con = if flex.total_dofs < prod {
            flex.total_dofs
        } else {
            prod
        };
        let passes = if state.has_adhesion { 2_u64 } else { 1_u64 };
        max_contacts.saturating_mul(passes).saturating_mul(
            nb.saturating_mul(nv_con)
                .saturating_mul(6)
                .saturating_add(flex.total_dofs.saturating_mul(20)),
        )
    } else {
        0
    };
    // Articulated `<equality><flexstrain>`: `cell_node_jac` (`~41 * chain * nv_cell`) +
    // `cell_strain_jac` (`75 * 81 * nv_cell`) per flex equality per stage.
    let flexstrain_jac = if state.raw_flex_equalities > 0 && flex.eff_interp_flex_work > 0 {
        let eff_flex_eq = state
            .raw_flex_equalities
            .saturating_mul(state.total_replicate_product);
        let prod = chain.saturating_mul(27);
        let nv_cell = if flex.total_dofs < prod {
            flex.total_dofs
        } else {
            prod
        };
        eff_flex_eq
            .saturating_mul(nv_cell)
            .saturating_mul(75_u64 * 81 + chain.saturating_mul(41))
    } else {
        0
    };
    (flex_con_jac, flexstrain_jac)
}

#[allow(clippy::too_many_arguments)]
fn estimate_stage_extra_work(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_actuators: u64,
    eff_sensors: u64,
    max_contacts: u64,
    det_nefc: u64,
    step_nefc: u64,
    efc_j_width: u64,
    is_dense: bool,
) -> (u64, u64, u64) {
    let rep = state.total_replicate_product;
    let total_bodies = flex.total_bodies;
    let total_dofs = flex.total_dofs;
    let jac_width = if is_dense {
        total_dofs.max(1)
    } else {
        sparse.eff_chain_dofs.max(1)
    };
    let deriv_work = estimate_velocity_deriv_work(
        state,
        total_bodies,
        total_dofs,
        eff_tendons,
        eff_actuators,
        sparse,
        jac_width,
    );
    let (discrete_flex_step, discrete_flex_lr) =
        estimate_discrete_flex_work(state, flex, sparse, max_contacts);
    let (flex_con_jac, flexstrain_jac) =
        estimate_flex_con_and_strain_work(state, flex, sparse, max_contacts);

    // `smooth::transmission`: `Site`/`So3`/`SliderCrank` run dense `jac_site` (`~26 * nv`)
    // even in sparse mode; `TrnType::Body` scans all contacts (`jac_dif_pair`) + `mul_jac_t_vec` (`efc_j_width`).
    let wide_trn_work = sparse
        .eff_wide_actuators
        .saturating_mul(total_dofs.max(1))
        .saturating_mul(26);
    let body_trn_con_work = sparse
        .eff_body_actuators
        .saturating_mul(max_contacts)
        .saturating_mul(jac_width)
        .saturating_mul(13);
    let body_trn_efc_step = sparse
        .eff_body_actuators
        .saturating_mul(step_nefc)
        .saturating_mul(efc_j_width);
    let body_trn_efc_lr = sparse
        .eff_body_actuators
        .saturating_mul(det_nefc)
        .saturating_mul(efc_j_width);

    // `smooth::tendon` scans `ten_J_colind` per wrap (`O(nwrap * nv)`);
    // `tendon_armature` runs `O(ntendon * nv^2 / 2)` + up to 2x `tendon_dot` (`52 * nwrap * jac_width`).
    let tendon_seg_scan = eff_wraps.saturating_mul(total_dofs.max(1));
    let tendon_armature_work = if state.has_tendon_armature {
        sparse
            .est_njten
            .saturating_mul(total_dofs.saturating_add(1))
            .saturating_div(2)
            .saturating_add(eff_wraps.saturating_mul(jac_width).saturating_mul(52))
    } else {
        0
    };
    // `actuator_gear_sum` runs `O(nactuator)` linear scans per DOF/tendon when damping/armature is active.
    let act_gear_scan = if state.has_act_damp_or_arm {
        total_dofs
            .saturating_add(eff_tendons)
            .saturating_mul(eff_actuators)
            .saturating_mul(3)
    } else {
        0
    };
    let eff_tendonactfrc = state.raw_tendonactfrc_sensors.saturating_mul(rep);
    let eff_limit_sensors = state.raw_limit_sensors.saturating_mul(rep);
    let sensor_scan_common = eff_tendonactfrc.saturating_mul(eff_actuators);
    let limit_scan_step = eff_limit_sensors.saturating_mul(step_nefc);
    let limit_scan_lr = eff_limit_sensors.saturating_mul(det_nefc);

    // Per-stage kinematics / camlight / object-loop baseline (`kinematics2`, `camlight`, actuators, sensors).
    let object_kin_floor = total_bodies
        .saturating_mul(20)
        .saturating_add(state.total_geoms.saturating_mul(10))
        .saturating_add(state.total_sites.saturating_mul(20))
        .saturating_add(state.total_cameras.saturating_mul(20))
        .saturating_add(state.total_lights.saturating_mul(20))
        .saturating_add(eff_actuators.saturating_mul(8))
        .saturating_add(eff_sensors.saturating_mul(4));

    let adhesion_work = if state.has_adhesion {
        max_contacts.saturating_mul(jac_width).saturating_mul(26)
    } else {
        0
    };

    let common = deriv_work
        .saturating_add(wide_trn_work)
        .saturating_add(tendon_seg_scan)
        .saturating_add(tendon_armature_work)
        .saturating_add(act_gear_scan)
        .saturating_add(sensor_scan_common)
        .saturating_add(flex.eff_interp_flex_work)
        .saturating_add(flexstrain_jac)
        .saturating_add(object_kin_floor);
    let step_extra = common
        .saturating_add(discrete_flex_step)
        .saturating_add(flex_con_jac)
        .saturating_add(body_trn_con_work)
        .saturating_add(body_trn_efc_step)
        .saturating_add(adhesion_work)
        .saturating_add(limit_scan_step);
    let lr_extra = common
        .saturating_add(discrete_flex_lr)
        .saturating_add(body_trn_efc_lr)
        .saturating_add(limit_scan_lr);
    (step_extra, lr_extra, eff_limit_sensors)
}

const fn solver_mode_from_state(state: &XmlSafetyState) -> SolverMode {
    SolverMode {
        kind: if state.option_is_pgs {
            SolverKind::Pgs
        } else if state.option_is_cg {
            SolverKind::Cg
        } else {
            SolverKind::Newton
        },
        is_discrete: state.option_is_discrete,
        primalnoslip: state.option_primalnoslip,
        diagexact: state.option_diagexact,
    }
}

#[derive(Clone, Copy)]
struct FlexBudgetStats {
    total_bodies: u64,
    total_joints: u64,
    total_dofs: u64,
    est_flex_elems: u64,
    total_flex_verts: u64,
    eff_interp_flex_cells: u64,
    eff_interp_flex_work: u64,
}

struct StageWorkInputs {
    det_nefc: u64,
    step_nefc: u64,
    eff_clique: u64,
    efc_j_width: u64,
    stage_extra_work: u64,
    lr_extra_work: u64,
    eff_limit_sensors: u64,
}

#[allow(clippy::too_many_arguments)]
fn compute_stage_work_inputs(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    eff_equalities: u64,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_actuators: u64,
    eff_sensors: u64,
    max_contacts: u64,
) -> StageWorkInputs {
    let (det_nefc, step_nefc, eff_clique) = compute_nefc_and_clique(
        state,
        flex.total_dofs,
        sparse.eff_chain_dofs,
        eff_equalities,
        eff_tendons,
        eff_wraps,
        sparse.eff_wide_actuators,
        flex.est_flex_elems,
        flex.total_flex_verts,
        max_contacts,
    );
    let is_dense =
        state.option_jacobian_dense || (!state.option_jacobian_sparse && flex.total_dofs < 60);
    let efc_j_width = if is_dense {
        flex.total_dofs.max(1)
    } else {
        eff_clique.max(1)
    };
    let (stage_extra_work, lr_extra_work, eff_limit_sensors) = estimate_stage_extra_work(
        state,
        flex,
        sparse,
        eff_tendons,
        eff_wraps,
        eff_actuators,
        eff_sensors,
        max_contacts,
        det_nefc,
        step_nefc,
        efc_j_width,
        is_dense,
    );
    StageWorkInputs {
        det_nefc,
        step_nefc,
        eff_clique,
        efc_j_width,
        stage_extra_work,
        lr_extra_work,
        eff_limit_sensors,
    }
}

#[allow(clippy::too_many_arguments)]
fn check_step_and_lr_work_budget(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    sparse: SparseJacobianStats,
    eff_equalities: u64,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_actuators: u64,
    eff_sensors: u64,
    eff_pairs: u64,
    deferred_mesh_verts: u64,
    deferred_mesh_faces: u64,
    max_contacts: u64,
    sensor_geom_ops: u64,
    total_lr_steps: u64,
) -> Result<XmlStepWorkProfile, ToolError> {
    let (collision_geom_ops, collision_fma_work) = estimate_collision_work(
        state,
        flex.total_bodies,
        eff_pairs,
        flex.est_flex_elems,
        deferred_mesh_verts,
        deferred_mesh_faces,
    );
    let sw = compute_stage_work_inputs(
        state,
        flex,
        sparse,
        eff_equalities,
        eff_tendons,
        eff_wraps,
        eff_actuators,
        eff_sensors,
        max_contacts,
    );
    let collision_stages = if state.option_is_rk4 { 4_u64 } else { 1_u64 };
    let stages = collision_stages.saturating_add(u64::from(state.option_fwdinv));
    let solver_mode = solver_mode_from_state(state);
    let factor_work = flex
        .total_dofs
        .saturating_mul(sparse.eff_chain_dofs.max(1))
        .saturating_mul(sparse.eff_chain_dofs.max(1))
        .saturating_div(3);
    // Include `flex_interp_kernel` per-iteration `81 * nv` zero-fill and matrix-free non-interpolated
    // flex bending/stretching cost (`flex_bend_mul_range` + `flex_stretch_mul_range`).
    let interp_pcg_zero = if flex.eff_interp_flex_cells > 0 {
        flex.total_dofs.saturating_mul(81)
    } else {
        0
    };
    let flex_mf_pcg = flex.est_flex_elems.saturating_mul(300);
    let discrete_matvec_nnz = sparse
        .discrete_rank1_nnz
        .saturating_add(flex.eff_interp_flex_work)
        .saturating_add(interp_pcg_zero)
        .saturating_add(flex_mf_pcg);
    let step_solver = estimate_solver_work(
        sw.step_nefc,
        flex.total_dofs,
        sparse.est_nd,
        discrete_matvec_nnz,
        sw.eff_clique,
        sw.efc_j_width,
        solver_mode,
        state.option_iterations,
        state.option_ls_iterations,
        state.option_noslip_iterations,
    );
    let stage_work = factor_work
        .saturating_add(sparse.est_nd.max(flex.total_dofs))
        .saturating_add(sw.stage_extra_work)
        .saturating_add(step_solver)
        .saturating_mul(stages);
    let collision_step_work = collision_geom_ops
        .saturating_mul(GEOM_OP_WORK_WEIGHT)
        .saturating_add(collision_fma_work)
        .saturating_mul(collision_stages);
    let per_step_work = 1_u64.max(
        collision_step_work
            .saturating_add(sensor_geom_ops.saturating_mul(GEOM_OP_WORK_WEIGHT))
            .saturating_add(stage_work),
    );
    if per_step_work > MAX_SIM_STEP_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated per-step simulation work ({per_step_work}) exceeds safety limit ({MAX_SIM_STEP_WORK})"
        )));
    }
    check_lengthrange_work_budget(
        state,
        flex.total_dofs,
        sparse,
        discrete_matvec_nnz,
        sw.det_nefc,
        sw.eff_clique,
        sw.efc_j_width,
        solver_mode,
        factor_work,
        sw.lr_extra_work,
        sensor_geom_ops,
        stages,
        total_lr_steps,
    )?;
    Ok(XmlStepWorkProfile {
        sensor_geom_ops,
        collision_geom_ops,
        collision_fma_work,
        det_nefc: sw.det_nefc,
        step_nefc: sw.step_nefc,
        eff_chain_dofs: sparse.eff_chain_dofs.max(1),
        eff_clique: sw.eff_clique,
        efc_j_width: sw.efc_j_width,
        eff_limit_sensors: sw.eff_limit_sensors,
        eff_interp_flex_work: flex.eff_interp_flex_work,
        stage_extra_work: sw.stage_extra_work,
        solver_mode,
        collision_stages,
        integrator_stages: stages,
    })
}

#[allow(clippy::too_many_arguments)]
fn check_lengthrange_work_budget(
    state: &XmlSafetyState,
    total_dofs: u64,
    sparse: SparseJacobianStats,
    discrete_matvec_nnz: u64,
    det_nefc: u64,
    eff_clique: u64,
    efc_j_width: u64,
    solver_mode: SolverMode,
    factor_work: u64,
    lr_extra_work: u64,
    sensor_geom_ops: u64,
    stages: u64,
    total_lr_steps: u64,
) -> Result<(), ToolError> {
    let lr_solver = estimate_solver_work(
        det_nefc,
        total_dofs,
        sparse.est_nd,
        discrete_matvec_nnz,
        eff_clique,
        efc_j_width,
        solver_mode,
        state.option_iterations,
        state.option_ls_iterations,
        state.option_noslip_iterations,
    );
    let lr_step_work = 1_u64.max(
        sensor_geom_ops
            .saturating_mul(GEOM_OP_WORK_WEIGHT)
            .saturating_add(
                factor_work
                    .saturating_add(sparse.est_nd.max(total_dofs))
                    .saturating_add(lr_extra_work)
                    .saturating_add(lr_solver)
                    .saturating_mul(stages),
            ),
    );
    let lr_work = total_lr_steps.saturating_mul(lr_step_work);
    if lr_work > MAX_SIM_ROLLOUT_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated `<lengthrange>` simulation work ({lr_work}) exceeds safety limit ({MAX_SIM_ROLLOUT_WORK})"
        )));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn check_aux_buffer_budgets(
    state: &XmlSafetyState,
    total_bodies: u64,
    total_joints: u64,
    total_dofs: u64,
    total_na: u64,
    eff_tendons: u64,
    eff_actuators: u64,
    eff_sensors: u64,
    est_flex_elems: u64,
) -> Result<(), ToolError> {
    let user_scalars = total_bodies
        .saturating_mul(state.nuser_body)
        .saturating_add(total_joints.saturating_mul(state.nuser_jnt))
        .saturating_add(state.total_geoms.saturating_mul(state.nuser_geom))
        .saturating_add(state.total_sites.saturating_mul(state.nuser_site))
        .saturating_add(state.total_cameras.saturating_mul(state.nuser_cam))
        .saturating_add(eff_tendons.saturating_mul(state.nuser_tendon))
        .saturating_add(eff_actuators.saturating_mul(state.nuser_actuator))
        .saturating_add(eff_sensors.saturating_mul(state.nuser_sensor));
    let user_bytes = user_scalars.saturating_mul(8);
    if user_bytes > MAX_XML_AUX_BUFFER_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "estimated `nuser_*` buffer size ({user_bytes} bytes) exceeds safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)"
        )));
    }

    // `m.key_plastic` allocates up to 10 scalars per 1D/3D flex element plus joint `nq` & tendon plasticity.
    let est_nplastic = est_flex_elems
        .saturating_mul(10)
        .saturating_add(total_dofs.saturating_mul(2))
        .saturating_add(eff_tendons.saturating_mul(2));
    // `m.key_ctrl` allocates up to `4 * nactuator` (SO3 `quat` / 4-input `dcmotor`);
    // `m.key_qpos + m.key_qvel` uses up to `3 * nv` for ball/free joints.
    let key_bytes = state
        .total_keys
        .saturating_mul(
            total_dofs
                .saturating_mul(3)
                .saturating_add(total_na)
                .saturating_add(eff_actuators.saturating_mul(4))
                .saturating_add(total_bodies.saturating_mul(7))
                .saturating_add(est_nplastic)
                .saturating_add(16),
        )
        .saturating_mul(8);
    if key_bytes > MAX_XML_AUX_BUFFER_BYTES {
        return Err(ToolError::InvalidInput(format!(
            "estimated keyframe buffer size ({key_bytes} bytes) exceeds safety limit ({MAX_XML_AUX_BUFFER_BYTES} bytes)"
        )));
    }
    Ok(())
}

fn check_sparse_jacobian_budget(
    state: &XmlSafetyState,
    total_bodies: u64,
    total_dofs: u64,
    eff_actuators: u64,
    eff_tendons: u64,
    est_flex_elems: u64,
) -> Result<SparseJacobianStats, ToolError> {
    let eff_wide_actuators = if state.default_actuator_is_wide {
        eff_actuators
    } else {
        state
            .raw_wide_actuators
            .saturating_mul(state.total_replicate_product)
    };
    let eff_body_actuators = if state.default_actuator_is_body {
        eff_actuators
    } else {
        state
            .raw_body_actuators
            .saturating_mul(state.total_replicate_product)
    };
    let est_njmom = eff_wide_actuators
        .saturating_mul(total_dofs)
        .saturating_mul(3)
        .saturating_add(eff_actuators.saturating_mul(6));
    let est_njten = eff_tendons.saturating_mul(total_dofs);
    // 3D tets can contribute up to 6 edges per element (`~3 * est_flex_elems` upper bound).
    let est_njfe = est_flex_elems.saturating_mul(3).saturating_mul(total_dofs);
    let eff_chain_dofs = if state.is_urdf {
        total_dofs
    } else {
        state.max_chain_explicit_dofs.saturating_add(
            state
                .max_chain_untyped_joints
                .saturating_mul(state.max_default_joint_dofs),
        )
    };
    // `nD = 2*nM - nv` reaches ~`2 * nv * chain_dofs` on broom trees.
    let est_nd = total_dofs
        .saturating_mul(eff_chain_dofs.max(1))
        .saturating_mul(2);
    // `nB` (`B_colind`) sums `subtreedofs + ancestor_dofs` across all bodies.
    let eff_body_depth = if state.is_urdf {
        total_bodies
    } else {
        state.max_body_depth
    };
    let est_body_jac = eff_body_depth
        .saturating_add(1)
        .saturating_mul(total_dofs)
        .saturating_add(total_bodies.saturating_mul(eff_chain_dofs.max(1)));
    let total_sparse_nnz = est_njmom
        .saturating_add(est_njten)
        .saturating_add(est_njfe)
        .saturating_add(est_nd)
        .saturating_add(est_body_jac);
    if total_sparse_nnz > MAX_SIM_SPARSE_NNZ {
        return Err(ToolError::InvalidInput(format!(
            "estimated sparse Jacobian/mass-matrix non-zeros ({total_sparse_nnz}) exceed safety limit ({MAX_SIM_SPARSE_NNZ})"
        )));
    }
    let discrete_rank1_nnz = est_njten.saturating_add(est_njmom).saturating_add(est_njfe);
    Ok(SparseJacobianStats {
        est_nd,
        est_body_jac,
        eff_chain_dofs,
        eff_body_depth,
        eff_wide_actuators,
        eff_body_actuators,
        est_njmom,
        est_njten,
        discrete_rank1_nnz,
    })
}

fn finalize_texture_budget(state: &XmlSafetyState) -> Result<(), ToolError> {
    let mut total_pixels: u64 = 0;
    for tex in &state.textures {
        let eff_w = tex.width.or(state.default_tex_w).unwrap_or(0);
        let eff_h = tex.height.or(state.default_tex_h).unwrap_or(0);
        let treat_as_cube = match tex.explicit_is_2d {
            Some(true) => false,
            Some(false) => true,
            None => state.saw_default_tex_cube || !state.saw_default_tex_2d,
        };
        let pixels = if treat_as_cube && eff_w > 0 {
            if eff_w > MAX_XML_CUBE_TEXTURE_DIM {
                return Err(ToolError::InvalidInput(format!(
                    "cube/skybox `<texture>` width ({eff_w}) exceeds safety limit ({MAX_XML_CUBE_TEXTURE_DIM})"
                )));
            }
            eff_w
                .saturating_mul(eff_w)
                .saturating_mul(6)
                .max(eff_w.saturating_mul(eff_h))
        } else if eff_w > 0 && eff_h == 0 {
            eff_w.saturating_mul(eff_w)
        } else if eff_h > 0 && eff_w == 0 {
            eff_h.saturating_mul(eff_h)
        } else {
            eff_w.saturating_mul(eff_h)
        };
        total_pixels = total_pixels.saturating_add(pixels);
        if total_pixels > MAX_XML_TEXTURE_PIXELS {
            return Err(ToolError::InvalidInput(format!(
                "`<texture>` size ({eff_w}x{eff_h}) exceeds safety limit ({MAX_XML_TEXTURE_PIXELS} pixels)"
            )));
        }
    }
    Ok(())
}

fn deferred_flexcomp_points(
    state: &XmlSafetyState,
    eff_max_mesh_vertices: u64,
) -> Result<u64, ToolError> {
    let mut raw = state
        .raw_mesh_flexcomp_copies
        .saturating_mul(eff_max_mesh_vertices);
    for (axes, counted) in &state.untyped_flexcomp_cellcounts {
        let nodes = cellcount_nodes(axes, state.max_default_flex_order)?;
        raw = raw.saturating_add(nodes.saturating_sub(*counted));
    }
    if state.saw_interpolated_default_flex {
        let min_nodes = state
            .max_default_flex_order
            .saturating_add(1)
            .saturating_pow(3);
        for &counted in &state.untyped_flexcomp_omitted_cellcounts {
            raw = raw.saturating_add(min_nodes.saturating_sub(counted));
        }
    }
    Ok(raw)
}

fn finalize_flex_budget(
    state: &XmlSafetyState,
    eff_max_mesh_vertices: u64,
    eff_max_mesh_faces: u64,
) -> Result<FlexBudgetStats, ToolError> {
    let rep = state.total_replicate_product;
    let mesh_flex_elem_tokens = state
        .raw_mesh_flexcomp_copies
        .saturating_mul(rep)
        .saturating_mul(eff_max_mesh_faces)
        .saturating_mul(4);
    let eff_flex_elems = state
        .raw_flex_element_tokens
        .saturating_add(state.raw_flexcomp_element_tokens)
        .saturating_mul(rep)
        .saturating_add(mesh_flex_elem_tokens);
    if eff_flex_elems > MAX_XML_FLEX_ELEMENTS_TOTAL {
        return Err(ToolError::InvalidInput(format!(
            "expanded flex element/attribute tokens ({eff_flex_elems}) exceed safety limit ({MAX_XML_FLEX_ELEMENTS_TOTAL})"
        )));
    }
    let eff_flex_verts = state.raw_flex_vertices.saturating_mul(rep);
    let deferred_flex_lattice = if state.saw_interpolated_default_flex {
        let min_nodes = state
            .max_default_flex_order
            .saturating_add(1)
            .saturating_pow(3);
        state.untyped_flex_omitted_lattice.saturating_mul(min_nodes)
    } else {
        0
    };
    let eff_flex_lattice = state
        .raw_flex_lattice_nodes
        .saturating_add(deferred_flex_lattice)
        .saturating_mul(rep);
    if eff_flex_verts > MAX_XML_FLEXCOMP_POINTS || eff_flex_lattice > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "expanded `<flex>` vertex/lattice count exceeds safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }

    let raw_deferred_flex_points = deferred_flexcomp_points(state, eff_max_mesh_vertices)?;
    // Scale all raw flexcomp points by `rep` to cover both nested and sibling `<replicate>` cloning.
    let eff_flexcomp_points = state
        .raw_flexcomp_points
        .saturating_add(raw_deferred_flex_points)
        .saturating_mul(rep);
    let total_flex_points = eff_flexcomp_points.saturating_add(eff_flex_lattice);
    if total_flex_points > MAX_XML_FLEXCOMP_POINTS {
        return Err(ToolError::InvalidInput(format!(
            "cumulative `<flexcomp>` points ({total_flex_points}) exceed safety limit ({MAX_XML_FLEXCOMP_POINTS})"
        )));
    }
    let extra_flex_points = eff_flexcomp_points.saturating_sub(state.total_flexcomp_points);
    let total_bodies = state.total_bodies.saturating_add(extra_flex_points);
    if total_bodies > u64::try_from(MAX_SIM_BODIES).unwrap_or(10_000) {
        return Err(ToolError::InvalidInput(format!(
            "model body count ({total_bodies}) exceeds safety limit ({MAX_SIM_BODIES})"
        )));
    }
    let total_joints = state
        .total_joints
        .saturating_add(extra_flex_points.saturating_mul(3));
    let total_dofs = state
        .current_dofs()
        .saturating_add(extra_flex_points.saturating_mul(3));
    if total_dofs > u64::try_from(MAX_SIM_NV).unwrap_or(2_000) {
        return Err(ToolError::InvalidInput(format!(
            "model velocity DOFs ({total_dofs}) exceed safety limit ({MAX_SIM_NV})"
        )));
    }
    // Upper bound on compiled flex elements (`div_ceil(2)` covers 1D edges + up to 6 tets/point on procedural flexcomps).
    let est_flex_elems = eff_flex_elems
        .div_ceil(2)
        .saturating_add(eff_flexcomp_points.saturating_mul(6));
    let total_flex_verts = eff_flex_verts.saturating_add(total_flex_points);
    let deferred_interp_cells = if state.saw_interpolated_default_flex {
        state.untyped_interp_flex_cells
    } else {
        0
    };
    let eff_interp_flex_cells = state
        .raw_interp_flex_cells
        .saturating_add(deferred_interp_cells)
        .saturating_mul(rep);
    let deferred_interp_work =
        deferred_interp_cells.saturating_mul(interp_cell_matvec_fmas(state.max_default_flex_order));
    let eff_interp_flex_work = state
        .raw_interp_flex_work
        .saturating_add(deferred_interp_work)
        .saturating_mul(rep);
    Ok(FlexBudgetStats {
        total_bodies,
        total_joints,
        total_dofs,
        est_flex_elems,
        total_flex_verts,
        eff_interp_flex_cells,
        eff_interp_flex_work,
    })
}

const fn estimate_insidesite_work(
    state: &XmlSafetyState,
    rep: u64,
    ccd_iters: u64,
    support_cost: u64,
) -> u64 {
    let geoms = if state.total_geoms > 0 {
        state.total_geoms
    } else {
        1
    };
    state
        .raw_insidesite_body_enclosed
        .saturating_mul(rep)
        .saturating_mul(geoms)
        .saturating_mul(6)
        .saturating_mul(ccd_iters)
        .saturating_mul(support_cost)
        .saturating_add(
            state
                .raw_insidesite_single_enclosed
                .saturating_mul(rep)
                .saturating_mul(6)
                .saturating_mul(ccd_iters)
                .saturating_mul(support_cost),
        )
        .saturating_add(
            state
                .raw_insidesite_other
                .saturating_mul(rep)
                .saturating_mul(geoms)
                .saturating_mul(support_cost),
        )
}

fn check_rangefinder_work_budget(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    total_cam_rf_rays: u64,
    eff_max_mesh_faces: u64,
    max_hfield_prisms: u64,
    eff_sdf_geoms: u64,
) -> Result<u64, ToolError> {
    let rep = state.total_replicate_product;
    let total_rays =
        total_cam_rf_rays.saturating_add(state.raw_site_rangefinders.saturating_mul(rep));
    let per_geom_ray_cost = 1_u64
        .max(eff_max_mesh_faces)
        .max(max_hfield_prisms)
        .max(flex.est_flex_elems);
    let non_sdf_geoms = state.total_geoms.saturating_sub(eff_sdf_geoms);
    // `ray_sdf` runs up to 40 depth-4 `oct_distance` evaluations (~320 geom-ops / 8,000 FMA units)
    // per ray per SDF geom regardless of `mesh_facenum`, bypassing `multi_ray` cone culling.
    let raycast_ops = total_rays.saturating_mul(
        non_sdf_geoms
            .max(u64::from(eff_sdf_geoms == 0))
            .saturating_mul(per_geom_ray_cost)
            .saturating_add(eff_sdf_geoms.saturating_mul(320)),
    );
    if raycast_ops > MAX_XML_RAYCAST_OPS {
        return Err(ToolError::InvalidInput(format!(
            "estimated `<rangefinder>` raycast work ({raycast_ops}) exceeds safety limit ({MAX_XML_RAYCAST_OPS})"
        )));
    }
    Ok(raycast_ops)
}

#[allow(clippy::too_many_arguments)]
fn check_sensor_work_budget(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    eff_chain_dofs: u64,
    total_cam_rf_rays: u64,
    eff_max_mesh_vertices: u64,
    eff_max_mesh_faces: u64,
    max_contacts: u64,
) -> Result<u64, ToolError> {
    let rep = state.total_replicate_product;
    let max_hfield_prisms = state.max_hfield_cells.saturating_mul(2);
    let eff_sdf_geoms = if state.default_geom_is_sdf {
        state.total_geoms
    } else {
        state.total_sdf_geoms
    };
    let raycast_ops = check_rangefinder_work_budget(
        state,
        flex,
        total_cam_rf_rays,
        eff_max_mesh_faces,
        max_hfield_prisms,
        eff_sdf_geoms,
    )?;

    let ccd_iters = state.option_ccd_iterations.max(1);
    let support_cost = 1_u64.max(eff_max_mesh_vertices);
    let sdf_sensor_cost = if eff_sdf_geoms > 0 {
        // `sdf::mesh_sdf` visits up to `8^4 = 4,096` depth-4 leaves × up to 2 BVH queries (`O(faces)`).
        4_096_u64
            .saturating_mul(eff_max_mesh_faces.max(1))
            .saturating_mul(2)
    } else {
        0
    };
    // `geom_distance_pair` dispatches `Hfield × Mesh` to `convex_hfield` -> `sub_convex` ->
    // MultiCCD `polygon_clip` (`O(V^2)` per prism, even during `<lengthrange>`).
    let hfield_mesh_sensor_cost = if max_hfield_prisms > 0 && eff_max_mesh_vertices > 0 {
        max_hfield_prisms
            .saturating_mul(eff_max_mesh_vertices)
            .saturating_mul(eff_max_mesh_vertices)
    } else {
        0
    };
    let pair_geom_cost = max_hfield_prisms
        .max(1)
        .saturating_mul(ccd_iters)
        .saturating_mul(support_cost.max(ccd_iters))
        .max(sdf_sensor_cost)
        .max(hfield_mesh_sensor_cost);
    let eff_body_dist = state.raw_body_distance_sensors.saturating_mul(rep);
    let eff_geom_dist = state.raw_geom_distance_sensors.saturating_mul(rep);
    let body_dist_work = eff_body_dist
        .saturating_mul(state.total_geoms.max(1))
        .saturating_mul(state.total_geoms.max(1))
        .saturating_mul(pair_geom_cost);
    let geom_dist_work = eff_geom_dist.saturating_mul(pair_geom_cost);
    let insidesite_work = estimate_insidesite_work(state, rep, ccd_iters, support_cost);
    let tactile_work = (state.tactile_sensors.len() as u64)
        .saturating_mul(rep)
        .saturating_mul(
            eff_max_mesh_vertices
                .max(1)
                .saturating_mul(state.total_geoms.max(1))
                .saturating_add(max_contacts.saturating_mul(2)),
        );
    // `inside_site` on a mesh site scans all `mesh_polynum <= 2*V - 4` convex-hull polygons
    // regardless of explicit `<mesh face="..."/>` count.
    let touch_site_cost = if state.saw_mesh_site {
        1_u64
            .max(eff_max_mesh_faces)
            .max(eff_max_mesh_vertices.saturating_mul(2))
    } else {
        1
    };
    // `<sensor><contact data="linvel angvel"/>` calls `contact_jacobian_vel` -> `jac_sum_with_scratch`
    // across up to 27 node bodies on interpolated flex contacts (`O(nv_con * 24)`).
    let contact_sensor_cost = touch_site_cost.max(if flex.total_flex_verts > 0 {
        flex.total_dofs
            .min(eff_chain_dofs.max(1).saturating_mul(27))
            .saturating_mul(24)
    } else {
        eff_chain_dofs.max(1).saturating_mul(12)
    });
    let touch_and_contact_work = state
        .raw_touch_sensors
        .saturating_mul(rep)
        .saturating_mul(max_contacts)
        .saturating_mul(touch_site_cost)
        .saturating_add(
            state
                .raw_contact_sensors
                .saturating_mul(rep)
                .saturating_mul(max_contacts)
                .saturating_mul(contact_sensor_cost),
        );
    let sensor_work = body_dist_work
        .saturating_add(geom_dist_work)
        .saturating_add(insidesite_work)
        .saturating_add(tactile_work)
        .saturating_add(touch_and_contact_work);
    if sensor_work > MAX_XML_SENSOR_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated geometric/tactile sensor work ({sensor_work}) exceeds safety limit ({MAX_XML_SENSOR_WORK})"
        )));
    }
    Ok(raycast_ops.saturating_add(sensor_work))
}

#[allow(clippy::too_many_arguments)]
fn finalize_sensor_and_actuator_budget(
    state: &XmlSafetyState,
    flex: FlexBudgetStats,
    eff_chain_dofs: u64,
    eff_actuators: u64,
    eff_max_mesh_vertices: u64,
    eff_max_mesh_faces: u64,
    max_contacts: u64,
) -> Result<(u64, u64, u64), ToolError> {
    let rep = state.total_replicate_product;
    let raw_na = state.explicit_raw_na.saturating_add(
        state
            .untyped_raw_actuators
            .saturating_mul(state.max_default_actdim),
    );
    let total_na = raw_na.saturating_mul(rep);
    if total_na > MAX_XML_TOTAL_NA {
        return Err(ToolError::InvalidInput(format!(
            "estimated actuator activation states ({total_na}) exceed safety limit ({MAX_XML_TOTAL_NA})"
        )));
    }

    let mut raw_sensordata = state.raw_sensordata;
    let mut raw_history = state.raw_history_scalars;
    if state.max_default_act_nsample > 0 {
        let per_act_hist = state
            .max_default_act_nsample
            .saturating_mul(5)
            .saturating_add(2);
        raw_history = raw_history
            .saturating_add(state.untyped_nsample_actuators.saturating_mul(per_act_hist));
    }

    let mut total_rf_rays: u64 = 0;
    for &nsample in &state.rangefinder_cam_sensors {
        let rays = state.max_camera_pixels.saturating_mul(rep);
        total_rf_rays = total_rf_rays.saturating_add(rays);
        if total_rf_rays > MAX_XML_RANGEFINDER_RAYS {
            return Err(ToolError::InvalidInput(format!(
                "camera `<rangefinder>` ray count ({total_rf_rays}) exceeds safety limit ({MAX_XML_RANGEFINDER_RAYS})"
            )));
        }
        // `MJ_RAYDATA_SIZE` sums to 14 scalars per ray.
        let dim = state.max_camera_pixels.saturating_mul(14);
        raw_sensordata = raw_sensordata.saturating_add(dim);
        if nsample > 0 {
            let hist = nsample
                .saturating_mul(dim.saturating_add(1))
                .saturating_add(2);
            raw_history = raw_history.saturating_add(hist);
        }
    }

    let tactile_dim = eff_max_mesh_vertices.saturating_mul(3).max(3);
    for &nsample in &state.tactile_sensors {
        raw_sensordata = raw_sensordata.saturating_add(tactile_dim);
        if nsample > 0 {
            let hist = nsample
                .saturating_mul(tactile_dim.saturating_add(1))
                .saturating_add(2);
            raw_history = raw_history.saturating_add(hist);
        }
    }

    let total_sensordata = raw_sensordata.saturating_mul(rep);
    if total_sensordata > MAX_XML_TOTAL_SENSORDATA {
        return Err(ToolError::InvalidInput(format!(
            "estimated sensor data size ({total_sensordata} scalars) exceeds safety limit ({MAX_XML_TOTAL_SENSORDATA})"
        )));
    }

    let total_history = raw_history.saturating_mul(rep);
    if total_history > MAX_XML_TOTAL_HISTORY {
        return Err(ToolError::InvalidInput(format!(
            "estimated sensor/actuator history buffer ({total_history} scalars) exceeds safety limit ({MAX_XML_TOTAL_HISTORY})"
        )));
    }

    let sensor_and_ray_work = check_sensor_work_budget(
        state,
        flex,
        eff_chain_dofs,
        total_rf_rays,
        eff_max_mesh_vertices,
        eff_max_mesh_faces,
        max_contacts,
    )?;

    let mut total_lr_steps: u64 = 0;
    if !state.lengthrange_mode_none {
        // `set_length_range` integrates both directions (`for side in 0..2`).
        let ratio = (state.lengthrange_inttotal / state.lengthrange_timestep).ceil() * 2.0;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let lr_steps = if !ratio.is_finite() || ratio > f64::from(MAX_XML_LENGTHRANGE_STEPS) {
            return Err(ToolError::InvalidInput(format!(
                "`<lengthrange>` integration steps exceed safety limit ({MAX_XML_LENGTHRANGE_STEPS})"
            )));
        } else {
            ratio as u64
        };
        let targeted = if state.lengthrange_mode_all || state.default_actuator_is_lr {
            eff_actuators
        } else {
            state.raw_lr_actuators.saturating_mul(rep)
        };
        total_lr_steps = targeted.saturating_mul(lr_steps);
        if total_lr_steps > MAX_XML_LENGTHRANGE_TOTAL_STEPS {
            return Err(ToolError::InvalidInput(format!(
                "estimated `<lengthrange>` integration steps ({total_lr_steps}) exceed safety limit ({MAX_XML_LENGTHRANGE_TOTAL_STEPS})"
            )));
        }
    }

    Ok((total_na, total_lr_steps, sensor_and_ray_work))
}

#[allow(clippy::too_many_arguments)]
fn check_arena_budget(
    state: &XmlSafetyState,
    total_bodies: u64,
    total_joints: u64,
    total_dofs: u64,
    total_na: u64,
    eff_actuators: u64,
    eff_tendons: u64,
    eff_wraps: u64,
    eff_equalities: u64,
) -> Result<(), ToolError> {
    // Mirror `cortenforge-mj-compile`'s quadratic `compute_narena` formula so
    // oversized auto-arenas are rejected before `load_xml` allocates them.
    if state.explicit_memory_bytes.is_none() {
        let eff_njmax = state
            .explicit_njmax
            .unwrap_or_else(|| 500_u64.max(total_dofs.saturating_mul(4)));
        let eff_nconmax = state.explicit_nconmax.unwrap_or(500);
        let ndense = eff_njmax
            .saturating_add(eff_equalities)
            .saturating_add(total_dofs);
        let nlinear = total_dofs
            .saturating_mul(2)
            .saturating_add(eff_actuators)
            .saturating_add(total_na)
            .saturating_add(total_bodies)
            .saturating_add(total_joints)
            .saturating_add(state.total_geoms)
            .saturating_add(state.total_sites)
            .saturating_add(eff_equalities)
            .saturating_add(eff_tendons)
            .saturating_add(eff_wraps);
        let est_arena = 40_u64
            .saturating_mul(ndense.saturating_mul(ndense))
            .saturating_add(160_u64.saturating_mul(nlinear))
            .saturating_add(12_u64.saturating_mul(eff_njmax.saturating_mul(eff_njmax)))
            .saturating_add(24_u64.saturating_mul(eff_njmax.saturating_mul(total_dofs)))
            .saturating_add(eff_nconmax.saturating_mul(512))
            .saturating_add(state.explicit_nstack.saturating_mul(8));
        if est_arena > u64::from(MAX_SIM_ARENA_BYTES) {
            return Err(ToolError::InvalidInput(format!(
                "estimated MuJoCo arena ({est_arena} bytes) exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes); reduce `njmax`, DOFs, or set `<size memory=\"...\"/>`"
            )));
        }
    }
    Ok(())
}

fn check_memory_spec(raw: &str) -> Result<Option<u64>, ToolError> {
    let trimmed = raw.trim();
    if trimmed == "-1" {
        return Ok(None);
    }
    let split = trimmed
        .find(|c: char| c.is_ascii_alphabetic())
        .unwrap_or(trimmed.len());
    let num: f64 = trimmed[..split].trim().parse().map_err(|_| {
        ToolError::InvalidInput(format!("invalid `<size memory=\"{trimmed}\">` value"))
    })?;
    if !num.is_finite() || num < 0.0 {
        return Err(ToolError::InvalidInput(format!(
            "invalid `<size memory=\"{trimmed}\">` value"
        )));
    }
    let mult: f64 = match trimmed[split..].trim().to_ascii_lowercase().as_str() {
        "" | "b" => 1.0,
        "k" | "kb" | "kib" => 1_024.0,
        "m" | "mb" | "mib" => 1_024.0 * 1_024.0,
        "g" | "gb" | "gib" => 1_024.0 * 1_024.0 * 1_024.0,
        _ => {
            return Err(ToolError::InvalidInput(format!(
                "`<size memory=\"{trimmed}\">` exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)"
            )));
        }
    };
    let bytes = num * mult;
    if !bytes.is_finite() || bytes > f64::from(MAX_SIM_ARENA_BYTES) {
        return Err(ToolError::InvalidInput(format!(
            "`<size memory=\"{trimmed}\">` exceeds safety limit ({MAX_SIM_ARENA_BYTES} bytes)"
        )));
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Ok(Some(bytes.ceil() as u64))
}

fn reject_xml_entity(attr_name: &str, raw: &str) -> Result<(), ToolError> {
    if raw.contains('&') {
        return Err(ToolError::InvalidInput(format!(
            "XML character entities are not permitted in `{attr_name}`"
        )));
    }
    Ok(())
}

fn parse_u64_attr(name: &str, raw: &str) -> Result<u64, ToolError> {
    raw.trim()
        .parse::<u64>()
        .map_err(|_| ToolError::InvalidInput(format!("invalid integer for `{name}`: `{raw}`")))
}

fn is_external_file_attr(attr_lower: &str) -> bool {
    attr_lower.starts_with("file") || (attr_lower.len() > 3 && attr_lower.ends_with("dir"))
}

const fn is_xml_ws(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\r' | b'\n')
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack.windows(needle.len()).position(|w| w == needle)
}

// =============================================================================
// 1. sim_inspect_model
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SimInspectArgs {
    #[serde(default)]
    xml: Option<String>,
    #[serde(default)]
    path: Option<String>,
    #[serde(default)]
    format: Option<String>,
}

pub(crate) struct SimInspectModelTool;

impl McpTool for SimInspectModelTool {
    fn name(&self) -> &'static str {
        "sim_inspect_model"
    }

    fn description(&self) -> &'static str {
        "Compile an MJCF or URDF model (inline XML or workspace file) via CortenForge's pure-Rust MuJoCo engine, run initial forward kinematics, and return model dimensions, timestep, gravity, mass, named entities, and initial state."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "additionalProperties": false,
            "properties": {
                "xml": { "type": "string", "description": "Inline MJCF or URDF XML string (mutually exclusive with `path`)." },
                "path": { "type": "string", "description": "Workspace-relative path to an MJCF or URDF XML file (mutually exclusive with `xml`)." },
                "format": { "type": "string", "enum": ["mjcf", "urdf"], "description": "Input model format (default: `mjcf`)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: SimInspectArgs = parse_args(args)?;
        let (model, work_profile) = load_model_from_args(
            ctx,
            req.xml.as_deref(),
            req.path.as_deref(),
            req.format.as_deref(),
        )?;
        check_compiled_step_work_budget(&model, work_profile)?;
        let mut data = make_checked_data(&model)?;
        catch_sim_panic("forward pass failed", || {
            bridge::forward_checked(&model, &mut data)
                .map_err(|e| ToolError::Execution(format!("forward pass failed: {e}")))
        })?;

        let nbody = usize::try_from(model.nbody).unwrap_or(0);
        let njnt = usize::try_from(model.njnt).unwrap_or(0);
        let nactuator = usize::try_from(model.nactuator).unwrap_or(0);
        let nsensor = usize::try_from(model.nsensor).unwrap_or(0);

        let bodies: Vec<String> = (0..nbody)
            .map(|i| views::body_name(&model, i).map_or_else(|| format!("body_{i}"), str::to_owned))
            .collect();
        let joints: Vec<String> = (0..njnt)
            .map(|i| {
                views::joint_name(&model, i).map_or_else(|| format!("joint_{i}"), str::to_owned)
            })
            .collect();
        let actuators: Vec<String> = (0..nactuator)
            .map(|i| {
                views::actuator_name(&model, i)
                    .map_or_else(|| format!("actuator_{i}"), str::to_owned)
            })
            .collect();
        let sensors: Vec<String> = (0..nsensor)
            .map(|i| {
                views::sensor_name(&model, i).map_or_else(|| format!("sensor_{i}"), str::to_owned)
            })
            .collect();

        Ok(json!({
            "dimensions": {
                "nbody": model.nbody,
                "njnt": model.njnt,
                "nq": model.nq,
                "nv": model.nv,
                "nu": model.nu,
                "nactuator": model.nactuator,
                "ngeom": model.ngeom,
                "nsite": model.nsite,
                "nsensor": model.nsensor,
                "ntendon": model.ntendon,
            },
            "options": {
                "timestep": json_f64(model.opt.timestep),
                "gravity": [
                    json_f64(model.opt.gravity[0]),
                    json_f64(model.opt.gravity[1]),
                    json_f64(model.opt.gravity[2]),
                ],
            },
            "total_mass": json_f64(views::total_mass(&model)),
            "bodies": bodies,
            "joints": joints,
            "actuators": actuators,
            "sensors": sensors,
            "initial_qpos": json_f64_slice(&data.qpos),
            "initial_energy": {
                "potential": json_f64(data.energy[0]),
                "kinetic": json_f64(data.energy[1]),
                "total": json_f64(views::total_energy(&data)),
            },
            "initial_contacts": data.ncon,
        }))
    }
}

// =============================================================================
// 2. sim_step_rollout
// =============================================================================

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct SimRolloutArgs {
    #[serde(default)]
    xml: Option<String>,
    #[serde(default)]
    path: Option<String>,
    #[serde(default)]
    format: Option<String>,
    n_steps: usize,
    #[serde(default)]
    qpos: Option<Vec<f64>>,
    #[serde(default)]
    qvel: Option<Vec<f64>>,
    #[serde(default)]
    ctrl: Option<Vec<f64>>,
    #[serde(default)]
    sample_every: Option<usize>,
}

pub(crate) struct SimStepRolloutTool;

impl McpTool for SimStepRolloutTool {
    fn name(&self) -> &'static str {
        "sim_step_rollout"
    }

    fn description(&self) -> &'static str {
        "Run a deterministic checked forward simulation rollout on an MJCF or URDF model via CortenForge's pure-Rust MuJoCo engine, returning final state, energies, sensor readings, contact count, and optional trajectory samples."
    }

    fn input_schema(&self) -> Value {
        json!({
            "type": "object",
            "required": ["n_steps"],
            "additionalProperties": false,
            "properties": {
                "xml": { "type": "string", "description": "Inline MJCF or URDF XML string (mutually exclusive with `path`)." },
                "path": { "type": "string", "description": "Workspace-relative path to an MJCF or URDF XML file." },
                "format": { "type": "string", "enum": ["mjcf", "urdf"], "description": "Input model format (default: `mjcf`)." },
                "n_steps": { "type": "integer", "minimum": 0, "maximum": MAX_SIM_STEPS, "description": "Number of checked simulation steps to execute." },
                "qpos": { "type": "array", "items": { "type": "number" }, "description": "Optional initial generalized positions (`len == nq`)." },
                "qvel": { "type": "array", "items": { "type": "number" }, "description": "Optional initial generalized velocities (`len == nv`)." },
                "ctrl": { "type": "array", "items": { "type": "number" }, "description": "Optional constant actuator controls applied at every step (`len == nu`)." },
                "sample_every": { "type": "integer", "minimum": 1, "description": "Optional stride for recording trajectory samples (capped at 1000 samples)." }
            }
        })
    }

    fn call(&self, ctx: &ToolContext<'_>, args: Value) -> Result<Value, ToolError> {
        let req: SimRolloutArgs = parse_args(args)?;
        if req.n_steps > MAX_SIM_STEPS {
            return Err(ToolError::InvalidInput(format!(
                "`n_steps` ({}) exceeds maximum allowed ({MAX_SIM_STEPS})",
                req.n_steps
            )));
        }
        if req.sample_every == Some(0) {
            return Err(ToolError::InvalidInput(
                "`sample_every` must be >= 1 when provided".to_owned(),
            ));
        }

        let (model, work_profile) = load_model_from_args(
            ctx,
            req.xml.as_deref(),
            req.path.as_deref(),
            req.format.as_deref(),
        )?;
        check_compiled_step_work_budget(&model, work_profile)?;
        check_rollout_work_budget(&model, req.n_steps, work_profile, 0)?;
        let mut data = make_checked_data(&model)?;

        apply_checked_slice("qpos", req.qpos.as_deref(), &mut data.qpos)?;
        apply_checked_slice("qvel", req.qvel.as_deref(), &mut data.qvel)?;
        apply_checked_slice("ctrl", req.ctrl.as_deref(), &mut data.ctrl)?;

        let mut prev_cnstr_full = cnstr_full_warning_count(&data);

        catch_sim_panic("initial forward pass failed", || {
            bridge::forward_checked(&model, &mut data)
                .map_err(|e| ToolError::Execution(format!("initial forward pass failed: {e}")))
        })?;
        let cur_cnstr_full = cnstr_full_warning_count(&data);
        let initial_nefc = if cur_cnstr_full > prev_cnstr_full {
            work_profile.step_nefc
        } else {
            u64::try_from(data.nefc).unwrap_or(0)
        };
        prev_cnstr_full = cur_cnstr_full;
        check_rollout_work_budget(&model, req.n_steps, work_profile, initial_nefc)?;

        let (steps_completed, diverged, diverged_step, samples, samples_truncated) =
            execute_rollout_steps(
                &model,
                &mut data,
                work_profile,
                req.n_steps,
                req.sample_every,
                prev_cnstr_full,
            )?;

        Ok(json!({
            "steps_completed": steps_completed,
            "diverged": diverged,
            "diverged_step": diverged_step,
            "samples_truncated": samples_truncated,
            "time": json_f64(data.time),
            "timestep": json_f64(model.opt.timestep),
            "qpos": json_f64_slice(&data.qpos),
            "qvel": json_f64_slice(&data.qvel),
            "sensordata": json_f64_slice(&data.sensordata),
            "ncon": data.ncon,
            "energy": {
                "potential": json_f64(data.energy[0]),
                "kinetic": json_f64(data.energy[1]),
                "total": json_f64(views::total_energy(&data)),
            },
            "samples": samples,
        }))
    }
}

fn cnstr_full_warning_count(data: &mujoco::MjData) -> i32 {
    data.warning
        .get(mujoco::WarningType::CnstrFull as usize)
        .map_or(0, |w| w.number)
}

fn execute_rollout_steps(
    model: &MjModel,
    data: &mut mujoco::MjData,
    work_profile: XmlStepWorkProfile,
    n_steps: usize,
    sample_every: Option<usize>,
    mut prev_cnstr_full: i32,
) -> Result<(usize, bool, Option<usize>, Vec<Value>, bool), ToolError> {
    let mut samples = Vec::new();
    let mut sample_scalars: usize = 0;
    let mut samples_truncated = false;
    let per_sample_scalars = data.qpos.len().saturating_add(data.qvel.len());
    let mut diverged = bridge::data_diverged(data);
    let mut diverged_step = if diverged { Some(0usize) } else { None };
    let mut steps_completed = 0usize;
    let mut cumulative_work: u64 = 0;

    if diverged {
        return Ok((0, diverged, diverged_step, samples, samples_truncated));
    }

    for step_idx in 1..=n_steps {
        let mut step_nefc = u64::try_from(data.nefc).unwrap_or(0);
        if (prev_cnstr_full > 0 && step_nefc == 0)
            || (work_profile.collision_stages > 1 && (model.ngeom > 0 || model.nflex > 0))
        {
            step_nefc = step_nefc.max(work_profile.step_nefc);
        }
        let base_step_work = estimate_rollout_step_work(model, work_profile, step_nefc);
        cumulative_work = cumulative_work.saturating_add(base_step_work);
        if cumulative_work > MAX_SIM_ROLLOUT_WORK {
            return Err(ToolError::Execution(format!(
                "simulation rollout work ({cumulative_work}) exceeded safety limit ({MAX_SIM_ROLLOUT_WORK}) at step {step_idx}"
            )));
        }
        catch_sim_panic(&format!("simulation failed at step {step_idx}"), || {
            bridge::step_checked(model, data).map_err(|e| {
                ToolError::Execution(format!("simulation failed at step {step_idx}: {e}"))
            })
        })?;
        let cur_cnstr_full = cnstr_full_warning_count(data);
        if cur_cnstr_full > prev_cnstr_full {
            if step_nefc < work_profile.step_nefc {
                let overflow_work =
                    estimate_rollout_step_work(model, work_profile, work_profile.step_nefc);
                cumulative_work =
                    cumulative_work.saturating_add(overflow_work.saturating_sub(base_step_work));
            }
            prev_cnstr_full = cur_cnstr_full;
            if cumulative_work > MAX_SIM_ROLLOUT_WORK {
                return Err(ToolError::Execution(format!(
                    "simulation rollout work ({cumulative_work}) exceeded safety limit ({MAX_SIM_ROLLOUT_WORK}) at step {step_idx}"
                )));
            }
        }
        steps_completed = step_idx;
        if bridge::data_diverged(data) {
            diverged = true;
            diverged_step = Some(step_idx);
            break;
        }
        if let Some(stride) = sample_every
            && step_idx % stride == 0
        {
            if samples.len() < MAX_TRAJECTORY_SAMPLES
                && sample_scalars.saturating_add(per_sample_scalars) <= MAX_TRAJECTORY_SCALARS
            {
                sample_scalars = sample_scalars.saturating_add(per_sample_scalars);
                samples.push(json!({
                    "step": step_idx,
                    "time": json_f64(data.time),
                    "qpos": json_f64_slice(&data.qpos),
                    "qvel": json_f64_slice(&data.qvel),
                    "ncon": data.ncon,
                }));
            } else {
                samples_truncated = true;
            }
        }
    }
    Ok((
        steps_completed,
        diverged,
        diverged_step,
        samples,
        samples_truncated,
    ))
}

fn estimate_model_multiccd_work(model: &MjModel) -> u64 {
    if model.nmesh <= 0 {
        return 0;
    }
    let mesh_t = mujoco::GeomType::Mesh as i32;
    let box_t = mujoco::GeomType::Box as i32;
    let cyl_t = mujoco::GeomType::Cylinder as i32;
    let hf_t = mujoco::GeomType::Hfield as i32;
    let ngeom = usize::try_from(model.ngeom).unwrap_or(0);
    let mut mesh_geoms: u64 = 0;
    let mut face_geoms: u64 = 0;
    let mut hfield_geoms: u64 = 0;
    for &gt in model.geom_type.iter().take(ngeom) {
        if gt == mesh_t {
            mesh_geoms = mesh_geoms.saturating_add(1);
        } else if gt == hf_t {
            hfield_geoms = hfield_geoms.saturating_add(1);
        } else if gt == box_t || gt == cyl_t {
            face_geoms = face_geoms.saturating_add(1);
        }
    }
    if mesh_geoms == 0 {
        return 0;
    }
    let hfield_assets = usize::try_from(model.nhfield).unwrap_or(0);
    let mut max_hf_prisms: u64 = 1;
    for h in 0..hfield_assets {
        let nr = u64::try_from(model.hfield_nrow[h]).unwrap_or(0);
        let nc = u64::try_from(model.hfield_ncol[h]).unwrap_or(0);
        let prisms = nr
            .saturating_sub(1)
            .saturating_mul(nc.saturating_sub(1))
            .saturating_mul(2);
        max_hf_prisms = max_hf_prisms.max(prisms);
    }
    let npair = usize::try_from(model.npair).unwrap_or(0);
    let mut exp_mesh_mesh: u64 = 0;
    let mut exp_mesh_other: u64 = 0;
    let mut exp_mesh_hf: u64 = 0;
    for p in 0..npair {
        let g1 = usize::try_from(model.pair_geom1[p]).unwrap_or(usize::MAX);
        let g2 = usize::try_from(model.pair_geom2[p]).unwrap_or(usize::MAX);
        let (Some(&t1), Some(&t2)) = (model.geom_type.get(g1), model.geom_type.get(g2)) else {
            continue;
        };
        if t1 == mesh_t && t2 == mesh_t {
            exp_mesh_mesh = exp_mesh_mesh.saturating_add(1);
        } else if (t1 == mesh_t && t2 == hf_t) || (t2 == mesh_t && t1 == hf_t) {
            exp_mesh_hf = exp_mesh_hf.saturating_add(1);
        } else if (t1 == mesh_t && (t2 == box_t || t2 == cyl_t))
            || (t2 == mesh_t && (t1 == box_t || t1 == cyl_t))
        {
            exp_mesh_other = exp_mesh_other.saturating_add(1);
        }
    }
    let mesh_mesh_pairs = mesh_geoms
        .saturating_mul(mesh_geoms.saturating_sub(1))
        .saturating_div(2)
        .saturating_add(exp_mesh_mesh);
    let mesh_hf_prisms = mesh_geoms
        .saturating_mul(hfield_geoms)
        .saturating_add(exp_mesh_hf)
        .saturating_mul(max_hf_prisms);
    let mesh_face_pairs = mesh_mesh_pairs
        .saturating_add(mesh_geoms.saturating_mul(face_geoms))
        .saturating_add(exp_mesh_other)
        .saturating_add(mesh_hf_prisms);
    let npoly = u64::try_from(model.npolygonmax).unwrap_or(0);
    let ndeg = u64::try_from(model.nmeshdegmax).unwrap_or(0);
    // MultiCCD `polygon_clip` (`O(npolygonmax^2)`) on `Mesh × {Mesh, Box, Cylinder, Hfield}`
    // pairs, plus `aligned_faces` / `aligned_face_edge` (`O(nmeshdegmax^2)` on `Mesh × Mesh`).
    let clip_cost = npoly
        .saturating_mul(npoly)
        .saturating_mul(16)
        .saturating_add(ndeg.saturating_mul(16));
    let deg_sq_cost = ndeg.saturating_mul(ndeg).saturating_mul(16);
    mesh_face_pairs
        .saturating_mul(clip_cost)
        .saturating_add(mesh_mesh_pairs.saturating_mul(deg_sq_cost))
}

fn check_compiled_step_work_budget(
    model: &MjModel,
    work_profile: XmlStepWorkProfile,
) -> Result<(), ToolError> {
    let step_work = estimate_rollout_step_work(model, work_profile, 0);
    if step_work > MAX_SIM_STEP_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated compiled per-step simulation work ({step_work}) exceeds safety limit ({MAX_SIM_STEP_WORK})"
        )));
    }
    Ok(())
}

fn estimate_rollout_step_work(
    model: &MjModel,
    work_profile: XmlStepWorkProfile,
    observed_nefc: u64,
) -> u64 {
    let nbody = u64::try_from(model.nbody).unwrap_or(0);
    let ngeom = u64::try_from(model.ngeom).unwrap_or(0);
    let nsite = u64::try_from(model.nsite).unwrap_or(0);
    let ncam = u64::try_from(model.ncam).unwrap_or(0);
    let nlight = u64::try_from(model.nlight).unwrap_or(0);
    let nactuator = u64::try_from(model.nactuator).unwrap_or(0);
    let nsensor = u64::try_from(model.nsensor).unwrap_or(0);
    let nv = u64::try_from(model.nv).unwrap_or(0);
    let nd = u64::try_from(model.nD).unwrap_or(0);
    let object_kin_floor = nbody
        .saturating_mul(20)
        .saturating_add(ngeom.saturating_mul(10))
        .saturating_add(nsite.saturating_mul(20))
        .saturating_add(ncam.saturating_mul(20))
        .saturating_add(nlight.saturating_mul(20))
        .saturating_add(nactuator.saturating_mul(8))
        .saturating_add(nsensor.saturating_mul(4));
    let base_pairs = nbody
        .saturating_mul(nbody)
        .saturating_div(2)
        .max(ngeom.saturating_mul(ngeom).saturating_div(4));
    let coll_geom_ops = base_pairs.max(work_profile.collision_geom_ops);
    let nefc = work_profile
        .det_nefc
        .max(u64::try_from(model.neq).unwrap_or(0).saturating_mul(6))
        .max(observed_nefc);
    let iters = u64::try_from(model.opt.iterations).unwrap_or(100);
    let ls_iters = u64::try_from(model.opt.ls_iterations).unwrap_or(50);
    let noslip_iters = u64::try_from(model.opt.noslip_iterations).unwrap_or(0);
    let coll_stages = work_profile.collision_stages.max(1);
    let stages = work_profile.integrator_stages.max(1);
    let factor_work = nv
        .saturating_mul(work_profile.eff_chain_dofs.max(1))
        .saturating_mul(work_profile.eff_chain_dofs.max(1))
        .saturating_div(3);
    let interp_pcg_zero = if work_profile.eff_interp_flex_work > 0 {
        nv.saturating_mul(81)
    } else {
        0
    };
    let flex_mf_pcg = if model.nflex > 0 {
        u64::try_from(model.nflexedge)
            .unwrap_or(0)
            .saturating_mul(200)
            .saturating_add(
                u64::try_from(model.nflexelem)
                    .unwrap_or(0)
                    .saturating_mul(50),
            )
    } else {
        0
    };
    let discrete_rank1_nnz = u64::try_from(model.nJten)
        .unwrap_or(0)
        .saturating_add(u64::try_from(model.nJmom).unwrap_or(0))
        .saturating_add(u64::try_from(model.nJfe).unwrap_or(0))
        .saturating_add(work_profile.eff_interp_flex_work)
        .saturating_add(interp_pcg_zero)
        .saturating_add(flex_mf_pcg);
    let solver_work = estimate_solver_work(
        nefc,
        nv,
        nd,
        discrete_rank1_nnz,
        work_profile.eff_clique,
        work_profile.efc_j_width,
        work_profile.solver_mode,
        iters,
        ls_iters,
        noslip_iters,
    );
    let limit_scan_work = work_profile.eff_limit_sensors.saturating_mul(nefc);
    let stage_work = factor_work
        .saturating_add(nd.max(nv))
        .saturating_add(work_profile.stage_extra_work.max(object_kin_floor))
        .saturating_add(limit_scan_work)
        .saturating_add(solver_work)
        .saturating_mul(stages);
    let collision_step_work = coll_geom_ops
        .saturating_mul(GEOM_OP_WORK_WEIGHT)
        .saturating_add(work_profile.collision_fma_work)
        .saturating_add(estimate_model_multiccd_work(model))
        .saturating_mul(coll_stages);
    1_u64.max(
        collision_step_work
            .saturating_add(
                work_profile
                    .sensor_geom_ops
                    .saturating_mul(GEOM_OP_WORK_WEIGHT),
            )
            .saturating_add(stage_work),
    )
}

fn check_rollout_work_budget(
    model: &MjModel,
    n_steps: usize,
    work_profile: XmlStepWorkProfile,
    observed_nefc: u64,
) -> Result<(), ToolError> {
    let per_step_work = estimate_rollout_step_work(model, work_profile, observed_nefc);
    let rollout_work = (n_steps as u64).saturating_mul(per_step_work);
    if rollout_work > MAX_SIM_ROLLOUT_WORK {
        return Err(ToolError::InvalidInput(format!(
            "estimated rollout work ({rollout_work}) exceeds safety limit ({MAX_SIM_ROLLOUT_WORK}); reduce `n_steps` or model complexity"
        )));
    }
    Ok(())
}

fn apply_checked_slice(name: &str, src: Option<&[f64]>, dst: &mut [f64]) -> Result<(), ToolError> {
    let Some(values) = src else {
        return Ok(());
    };
    if values.len() != dst.len() {
        return Err(ToolError::InvalidInput(format!(
            "`{name}` length {} does not match model dimension {}",
            values.len(),
            dst.len()
        )));
    }
    if let Some(idx) = values.iter().position(|v| !v.is_finite()) {
        return Err(ToolError::InvalidInput(format!(
            "`{name}` contains non-finite value at index {idx}"
        )));
    }
    dst.copy_from_slice(values);
    Ok(())
}
