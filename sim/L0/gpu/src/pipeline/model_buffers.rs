//! Static model buffer upload for GPU physics pipeline.
//!
//! Packs per-body, per-joint, and per-geom model data into struct arrays
//! (`BodyModelGpu`, `JointModelGpu`, `GeomModelGpu`) and uploads to GPU.
//! This reduces static model data from ~18 separate buffers to 2,
//! staying well within WGSL storage buffer limits.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_sign_loss
)]

use std::collections::HashMap;

use mujoco::{DisableFlags, GeomType, JointType, MjModel};
use sim_bridge::{dim, geom_physics_shape};
use wgpu::util::DeviceExt;

use super::types::{
    ADR_NONE, BodyModelGpu, DOF_PARENT_NONE, DofModelGpu, GeomModelGpu, JointModelGpu, MOCAP_NONE,
    SDF_META_NONE, SdfMetaGpu, geom_type_to_gpu, jnt_type_to_gpu,
};
use crate::context::GpuContext;

/// Static model data on GPU. Created once at model upload.
pub struct GpuModelBuffers {
    /// Packed per-body data: `array<BodyModel>` (storage, read).
    pub bodies: wgpu::Buffer,
    /// Packed per-joint data: `array<JointModel>` (storage, read).
    pub joints: wgpu::Buffer,
    /// Packed per-geom data: `array<GeomModel>` (storage, read).
    pub geoms: wgpu::Buffer,
    /// Packed per-DOF data: `array<DofModel>` (storage, read).
    pub dofs: wgpu::Buffer,

    // SDF grid data (Session 4 — collision pipeline)
    /// Concatenated SDF grid values: `array<f32>` covering all shapes.
    pub sdf_values: wgpu::Buffer,
    /// Per-shape metadata: `array<SdfMeta>`.
    pub sdf_metas: wgpu::Buffer,
    /// Number of unique uploaded SDF shapes.
    pub nshape: u32,
    /// CPU-side copy of packed SDF grid metadata for narrowphase dispatch sizing.
    pub(crate) sdf_metas_cpu: Vec<SdfMetaGpu>,
    /// Per-geom index into `sdf_metas` (`SDF_META_NONE` when the geom has no SDF grid).
    pub(crate) geom_sdf_meta_idx: Vec<u32>,

    /// Maximum tree depth (controls dispatch count).
    pub max_depth: u32,
    /// Total body count.
    pub nbody: u32,
    /// Total joint count.
    pub njnt: u32,
    /// Total geom count.
    pub ngeom: u32,
    /// Total DOF count (velocity dimensions).
    pub nv: u32,
    /// Total position coordinate count.
    pub nq: u32,
    /// Number of mocap bodies.
    pub nmocap: u32,

    // Constraint solve data (Session 5)
    /// Per-body inverse weight for diagonal approximation: `array<vec4<f32>>`.
    /// x = translational (1/mass), y = rotational (3/trace(I)), z = 0, w = 0.
    pub body_invweight0: wgpu::Buffer,
}

impl GpuModelBuffers {
    /// Upload static model data to GPU.
    ///
    /// Computes `body_depth` and `max_depth` from `body_parentid`, packs
    /// all per-element fields into struct arrays, and uploads.
    ///
    /// This low-level uploader performs no model validation; full validation of
    /// supported subsystems, flags, and joint types lives in
    /// [`GpuPhysicsPipeline::new_batched`].
    ///
    /// [`GpuPhysicsPipeline::new_batched`]: crate::pipeline::GpuPhysicsPipeline::new_batched
    #[must_use]
    // One-shot static-data upload: each body/joint/geom/dof field array is
    // packed and uploaded in one linear pass. Splitting into per-field
    // helpers would just spread the bytemuck calls without simplifying.
    #[allow(clippy::too_many_lines)]
    pub fn upload(ctx: &GpuContext, model: &MjModel) -> Self {
        let nbody = dim(model.nbody);
        let njnt = dim(model.njnt);
        let ngeom = dim(model.ngeom);
        let nv = dim(model.nv);
        let nq = dim(model.nq);

        // ── Compute body_depth from body_parentid ─────────────────────
        let mut body_depth = vec![0u32; nbody];
        for b in 1..nbody {
            let parent = usize::try_from(model.body_parentid[b].max(0)).unwrap_or(0);
            body_depth[b] = body_depth[parent] + 1;
        }
        let max_depth = body_depth.iter().copied().max().unwrap_or(0);

        // ── Count mocap bodies ────────────────────────────────────────
        let nmocap = dim(model.nmocap) as u32;

        // ── Pack per-body data ────────────────────────────────────────
        let bodies_cpu: Vec<BodyModelGpu> = (0..nbody)
            .map(|b| {
                let mocap_id = if model.body_mocapid[b] >= 0 {
                    model.body_mocapid[b] as u32
                } else {
                    MOCAP_NONE
                };
                let jnt_num = model.body_jntnum[b].max(0) as u32;
                let jnt_adr = if jnt_num > 0 && model.body_jntadr[b] >= 0 {
                    model.body_jntadr[b] as u32
                } else {
                    ADR_NONE
                };
                let dof_num = model.body_dofnum[b].max(0) as u32;
                let dof_adr = if dof_num > 0 && model.body_dofadr[b] >= 0 {
                    model.body_dofadr[b] as u32
                } else {
                    ADR_NONE
                };

                let p = &model.body_pos[3 * b..3 * b + 3];
                // MuJoCo [w, x, y, z] → GPU WGSL [x, y, z, w].
                let q = &model.body_quat[4 * b..4 * b + 4];
                let ip = &model.body_ipos[3 * b..3 * b + 3];
                let iq = &model.body_iquat[4 * b..4 * b + 4];
                let inert = &model.body_inertia[3 * b..3 * b + 3];
                let mass = model.body_mass[b];

                BodyModelGpu {
                    parent: model.body_parentid[b].max(0) as u32,
                    depth: body_depth[b],
                    jnt_adr,
                    jnt_num,
                    dof_adr,
                    dof_num,
                    mocap_id,
                    rootid: model.body_rootid[b].max(0) as u32,
                    pos: [p[0] as f32, p[1] as f32, p[2] as f32, 0.0],
                    quat: [q[1] as f32, q[2] as f32, q[3] as f32, q[0] as f32],
                    ipos: [ip[0] as f32, ip[1] as f32, ip[2] as f32, 0.0],
                    iquat: [iq[1] as f32, iq[2] as f32, iq[3] as f32, iq[0] as f32],
                    inertia: [
                        inert[0] as f32,
                        inert[1] as f32,
                        inert[2] as f32,
                        mass as f32,
                    ],
                }
            })
            .collect();

        // ── Pack per-joint data ───────────────────────────────────────
        let joints_cpu: Vec<JointModelGpu> = (0..njnt)
            .map(|j| {
                let jt = JointType::try_from(model.jnt_type[j]).unwrap_or(JointType::Hinge);
                let qadr = usize::try_from(model.jnt_qposadr[j].max(0)).unwrap_or(0);
                let axis = &model.jnt_axis[3 * j..3 * j + 3];
                let jpos = &model.jnt_pos[3 * j..3 * j + 3];
                // A hinge or a slide moves by `qpos − qpos0` (MuJoCo
                // `mj_kinematics1`); a ball's or a free joint's qpos0 is a pose.
                let qpos0 = match jt {
                    JointType::Hinge | JointType::Slide => model.qpos0[qadr] as f32,
                    JointType::Ball | JointType::Free => 0.0,
                };
                JointModelGpu {
                    jtype: jnt_type_to_gpu(jt),
                    qpos_adr: qadr as u32,
                    dof_adr: model.jnt_dofadr[j].max(0) as u32,
                    body_id: model.jnt_bodyid[j].max(0) as u32,
                    axis: [axis[0] as f32, axis[1] as f32, axis[2] as f32, qpos0],
                    pos: [jpos[0] as f32, jpos[1] as f32, jpos[2] as f32, 0.0],
                }
            })
            .collect();

        // ── Pack unified SDF grid data (deduplicated by SdfGrid pointer) ─
        let mut all_sdf_values: Vec<f32> = Vec::new();
        let mut sdf_metas_cpu: Vec<SdfMetaGpu> = Vec::new();
        let mut grid_ptr_to_idx: HashMap<usize, u32> = HashMap::new();
        let mut geom_sdf_meta_idx: Vec<u32> = vec![SDF_META_NONE; ngeom];

        for (g, slot) in geom_sdf_meta_idx.iter_mut().enumerate() {
            if let Some(shape) = geom_physics_shape(model, g) {
                let grid = shape.sdf_grid();
                let key = std::ptr::from_ref(grid) as usize;
                let meta_idx = if let Some(&existing) = grid_ptr_to_idx.get(&key) {
                    existing
                } else {
                    let idx = sdf_metas_cpu.len() as u32;
                    let offset = all_sdf_values.len() as u32;
                    all_sdf_values.extend(grid.values().iter().map(|&v| v as f32));
                    sdf_metas_cpu.push(SdfMetaGpu {
                        width: grid.width() as u32,
                        height: grid.height() as u32,
                        depth: grid.depth() as u32,
                        cell_size: grid.cell_size() as f32,
                        origin: [
                            grid.origin().x as f32,
                            grid.origin().y as f32,
                            grid.origin().z as f32,
                        ],
                        values_offset: offset,
                    });
                    grid_ptr_to_idx.insert(key, idx);
                    idx
                };
                *slot = meta_idx;
            }
        }
        let nshape = sdf_metas_cpu.len();

        // ── Pack per-geom data ────────────────────────────────────────
        let geoms_cpu: Vec<GeomModelGpu> = (0..ngeom)
            .map(|g| {
                let gt = GeomType::try_from(model.geom_type[g]).unwrap_or(GeomType::None);
                let gpos = &model.geom_pos[3 * g..3 * g + 3];
                // MuJoCo [w, x, y, z] → GPU WGSL [x, y, z, w].
                let gq = &model.geom_quat[4 * g..4 * g + 4];
                let gsize = &model.geom_size[3 * g..3 * g + 3];
                let gfric = &model.geom_friction[3 * g..3 * g + 3];
                let sdf_meta_idx = geom_sdf_meta_idx[g];
                let rbound = model.geom_rbound.get(g).copied().unwrap_or(0.0);

                // For CSG SDF geoms, derive conservative symmetric half-extents
                // from the attached shape bounds (+ contact margin) so `aabb.wgsl`
                // encloses the full surface and margin band even when `geom_size`
                // holds a narrower primitive radius.
                let size_xyz = if gt == GeomType::Sdf
                    && let Some(shape) = geom_physics_shape(model, g)
                {
                    let b = shape.bounds();
                    let pad = model.geom_margin.get(g).copied().unwrap_or(0.0).max(0.0);
                    [
                        (b.min.x.abs().max(b.max.x.abs()).max(gsize[0]) + pad) as f32,
                        (b.min.y.abs().max(b.max.y.abs()).max(gsize[1]) + pad) as f32,
                        (b.min.z.abs().max(b.max.z.abs()).max(gsize[2]) + pad) as f32,
                    ]
                } else {
                    [gsize[0] as f32, gsize[1] as f32, gsize[2] as f32]
                };

                GeomModelGpu {
                    body_id: model.geom_bodyid[g].max(0) as u32,
                    geom_type: geom_type_to_gpu(gt),
                    contype: model.geom_contype[g].cast_unsigned(),
                    conaffinity: model.geom_conaffinity[g].cast_unsigned(),
                    pos: [gpos[0] as f32, gpos[1] as f32, gpos[2] as f32, 0.0],
                    quat: [gq[1] as f32, gq[2] as f32, gq[3] as f32, gq[0] as f32],
                    size: [size_xyz[0], size_xyz[1], size_xyz[2], rbound as f32],
                    friction: [gfric[0] as f32, gfric[1] as f32, gfric[2] as f32, 0.0],
                    sdf_meta_idx,
                    condim: model.geom_condim[g].max(1) as u32,
                    _pad: [0; 2],
                }
            })
            .collect();

        // ── Pack per-DOF data ────────────────────────────────────────
        // With dampers disabled the step applies no damper force and no
        // eulerdamp (MuJoCo `engine_passive.c:121`), so no damping is uploaded:
        // both the smooth pass's damper force and the eulerdamp matrix read it.
        let damper = (model.opt.disableflags & DisableFlags::DAMPER.bits().cast_signed()) == 0;
        let dofs_cpu: Vec<DofModelGpu> = (0..nv)
            .map(|dof| DofModelGpu {
                body_id: model.dof_bodyid[dof].max(0) as u32,
                parent: if model.dof_parentid[dof] >= 0 {
                    model.dof_parentid[dof] as u32
                } else {
                    DOF_PARENT_NONE
                },
                armature: model.dof_armature[dof] as f32,
                damping: if damper {
                    model.dof_damping[dof] as f32
                } else {
                    0.0
                },
                simple: u32::from(model.dof_simplenum.get(dof).is_some_and(|&n| n > 0)),
                m0: model.dof_M0[dof] as f32,
            })
            .collect();

        // ── Pack per-body inverse weight (Session 5) ────────────────
        let invweight0_cpu: Vec<[f32; 4]> = (0..nbody)
            .map(|b| {
                let trans = model.body_invweight0.get(2 * b).copied().unwrap_or(0.0) as f32;
                let rot = model.body_invweight0.get(2 * b + 1).copied().unwrap_or(0.0) as f32;
                [trans, rot, 0.0, 0.0]
            })
            .collect();

        // ── Upload to GPU ─────────────────────────────────────────────
        let bodies = upload_structs(ctx, "bodies", &bodies_cpu);
        let joints = upload_structs(ctx, "joints", &joints_cpu);
        let geoms = upload_structs(ctx, "geoms", &geoms_cpu);
        let dofs = upload_structs(ctx, "dofs", &dofs_cpu);
        let sdf_values = upload_structs(ctx, "sdf_values", &all_sdf_values);
        let sdf_metas = upload_structs(ctx, "sdf_metas", &sdf_metas_cpu);
        let body_invweight0 = upload_structs(ctx, "body_invweight0", &invweight0_cpu);

        Self {
            bodies,
            joints,
            geoms,
            dofs,
            sdf_values,
            sdf_metas,
            nshape: nshape as u32,
            sdf_metas_cpu,
            geom_sdf_meta_idx,
            max_depth,
            nbody: nbody as u32,
            njnt: njnt as u32,
            ngeom: ngeom as u32,
            nv: nv as u32,
            nq: nq as u32,
            nmocap,
            body_invweight0,
        }
    }
}

fn upload_structs<T: bytemuck::Pod>(ctx: &GpuContext, label: &str, data: &[T]) -> wgpu::Buffer {
    // An empty array (e.g. a geom-less model's `geoms`) must still be bound as
    // `array<T>`, whose `min_binding_size` is one element (`size_of::<T>()`). A
    // bare non-zero stub (16 bytes) is rejected by wgpu validation for any T
    // larger than 16 bytes — GeomModel is 96. So back an empty buffer with one
    // zeroed element (16-byte floor for wgpu's non-zero requirement when T is
    // smaller, e.g. a u32 array).
    let one_elem = std::mem::size_of::<T>().max(16);
    let zeros = vec![0u8; one_elem];
    let bytes: &[u8] = if data.is_empty() {
        &zeros
    } else {
        bytemuck::cast_slice(data)
    };
    ctx.device
        .create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some(label),
            contents: bytes,
            usage: wgpu::BufferUsages::STORAGE,
        })
}
