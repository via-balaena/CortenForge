//! GPU collision pipeline — AABB + pre-computed narrowphase dispatch.
//!
//! Session 4: Per-geom AABB computation, SDF-SDF narrowphase, and SDF-plane
//! narrowphase. Produces contacts in a GPU buffer for Session 5's constraint
//! assembly.
//!
//! Instead of a broadphase shader, uses a pre-computed pair plan determined
//! at model upload time. Each narrowphase dispatch includes an AABB overlap
//! guard — if the pair's AABBs don't overlap, all threads return immediately.
//!
//! All per-pair params buffers and bind groups are pre-allocated at
//! construction time — `encode()` contains zero `write_buffer` or
//! `create_bind_group` calls.

#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::similar_names,     // ct_i/ca_i intentional (contype/conaffinity)
    clippy::doc_markdown,
    clippy::too_many_lines,
)]

use mujoco::{DisableFlags, GeomType, MjModel};
use sim_bridge::dim;
use wgpu::util::DeviceExt;

use super::model_buffers::GpuModelBuffers;
use super::state_buffers::GpuStateBuffers;
use super::types::{
    GPU_GEOM_PLANE, GPU_GEOM_SDF, NarrowphaseParams, SDF_META_NONE, geom_type_to_gpu,
};
use crate::context::GpuContext;
use crate::submit::Recording;
use crate::wgpu_helpers::{buf_entry, storage_entry, uniform_entry};

// ── Pair descriptor ────────────────────────────────────────────────────

/// Pre-computed narrowphase dispatch info for one collision pair.
struct NarrowphasePair {
    geom_a: u32,
    geom_b: u32,
    pair_type: PairType,
    /// Combined friction: element-wise max of both geoms.
    friction: [f32; 3],
    /// Contact margin.
    margin: f32,
}

enum PairType {
    /// Two SDF geoms — dispatch `sdf_sdf_narrow.wgsl` twice (A->B, B->A).
    SdfSdf { sdf_meta_a: u32, sdf_meta_b: u32 },
    /// SDF geom vs plane geom — dispatch `sdf_plane_narrow.wgsl` once.
    SdfPlane {
        sdf_geom: u32,
        plane_geom: u32,
        sdf_meta_idx: u32,
    },
}

// ── AABB params (uniform) ──────────────────────────────────────────────

/// Minimal uniform for the AABB shader.
#[repr(C)]
#[derive(Debug, Copy, Clone, bytemuck::Pod, bytemuck::Zeroable)]
struct AabbParams {
    ngeom: u32,
    n_env: u32,
    _pad: [u32; 2],
}

// ── Pre-built narrowphase dispatch ─────────────────────────────────────

/// Pre-built narrowphase dispatch — params buffer + bind group created at init.
///
/// The uniform params buffer is not stored: `bind_group_0` Arc-holds it, and it
/// is written once at construction (usage is `UNIFORM` only — never `COPY_DST`).
struct NarrowphaseDispatch {
    bind_group_0: wgpu::BindGroup,
    is_sdf_sdf: bool,
    workgroup_x: u32,
    workgroup_y: u32,
    workgroup_z: u32,
}

// ── Pipeline ───────────────────────────────────────────────────────────

/// GPU collision pipeline with pre-computed pair plan.
pub struct GpuCollisionPipeline {
    // Compute pipelines
    aabb_pipeline: wgpu::ComputePipeline,
    sdf_sdf_pipeline: wgpu::ComputePipeline,
    sdf_plane_pipeline: wgpu::ComputePipeline,

    // Pre-created AABB bind groups (the params buffer is Arc-held by aabb_bg0).
    aabb_bg0: wgpu::BindGroup,
    aabb_bg1: wgpu::BindGroup,
    aabb_bg2: wgpu::BindGroup,

    // Pre-created shared narrowphase bind groups
    narrow_bg1: wgpu::BindGroup,
    narrow_bg2: wgpu::BindGroup,
    narrow_bg3: wgpu::BindGroup,

    // Pre-built per-dispatch params + bind groups
    dispatches: Vec<NarrowphaseDispatch>,

    // Cached count for AABB dispatch
    ngeom: u32,
    // Batch size — env axis on the AABB dispatch (gid.y).
    n_env: u32,
}

impl GpuCollisionPipeline {
    /// Create the collision pipeline and pre-compute the pair plan.
    ///
    /// All per-pair uniform buffers and bind groups are allocated here so
    /// that `encode()` requires zero GPU resource creation.
    #[must_use]
    pub fn new(
        ctx: &GpuContext,
        model: &MjModel,
        model_bufs: &GpuModelBuffers,
        state_bufs: &GpuStateBuffers,
    ) -> Self {
        // ── Build pair plan ───────────────────────────────────────────
        let pairs = build_pair_plan(model, &model_bufs.geom_sdf_meta_idx);
        let sdf_metas_cpu = &model_bufs.sdf_metas_cpu;

        // ── AABB shader ───────────────────────────────────────────────
        let aabb_source = include_str!("../shaders/aabb.wgsl");
        let aabb_module = ctx
            .device
            .create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("aabb"),
                source: wgpu::ShaderSource::Wgsl(aabb_source.into()),
            });

        let aabb_bg_layout_0 = ctx
            .device
            .create_bind_group_layout(&bgl_desc("aabb_g0", &[uniform_entry(0)]));
        let aabb_bg_layout_1 = ctx
            .device
            .create_bind_group_layout(&bgl_desc("aabb_g1", &[storage_entry(0, true)]));
        let aabb_bg_layout_2 = ctx.device.create_bind_group_layout(&bgl_desc(
            "aabb_g2",
            &[
                storage_entry(0, true),
                storage_entry(1, true),
                storage_entry(2, false),
            ],
        ));

        let aabb_pl = ctx
            .device
            .create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("aabb_layout"),
                bind_group_layouts: &[&aabb_bg_layout_0, &aabb_bg_layout_1, &aabb_bg_layout_2],
                push_constant_ranges: &[],
            });

        let aabb_pipeline = ctx
            .device
            .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some("aabb"),
                layout: Some(&aabb_pl),
                module: &aabb_module,
                entry_point: Some("compute_aabb"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                cache: None,
            });

        // ── SDF-SDF narrowphase shader ────────────────────────────────
        let sdf_sdf_source = include_str!("../shaders/sdf_sdf_narrow.wgsl");
        let sdf_sdf_module = ctx
            .device
            .create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("sdf_sdf_narrow"),
                source: wgpu::ShaderSource::Wgsl(sdf_sdf_source.into()),
            });

        // ── SDF-plane narrowphase shader ──────────────────────────────
        let sdf_plane_source = include_str!("../shaders/sdf_plane_narrow.wgsl");
        let sdf_plane_module = ctx
            .device
            .create_shader_module(wgpu::ShaderModuleDescriptor {
                label: Some("sdf_plane_narrow"),
                source: wgpu::ShaderSource::Wgsl(sdf_plane_source.into()),
            });

        // ── Narrowphase bind group layouts (shared by both shaders) ───
        let narrow_bg_layout_0 = ctx
            .device
            .create_bind_group_layout(&bgl_desc("narrow_g0", &[uniform_entry(0)]));
        let narrow_bg_layout_1 = ctx.device.create_bind_group_layout(&bgl_desc(
            "narrow_g1",
            &[storage_entry(0, true), storage_entry(1, true)],
        ));
        let narrow_bg_layout_2 = ctx.device.create_bind_group_layout(&bgl_desc(
            "narrow_g2",
            &[
                storage_entry(0, true),
                storage_entry(1, true),
                storage_entry(2, true),
            ],
        ));
        let narrow_bg_layout_3 = ctx.device.create_bind_group_layout(&bgl_desc(
            "narrow_g3",
            &[storage_entry(0, false), storage_entry(1, false)],
        ));

        let narrow_pl = ctx
            .device
            .create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("narrow_layout"),
                bind_group_layouts: &[
                    &narrow_bg_layout_0,
                    &narrow_bg_layout_1,
                    &narrow_bg_layout_2,
                    &narrow_bg_layout_3,
                ],
                push_constant_ranges: &[],
            });

        let sdf_sdf_pipeline =
            ctx.device
                .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some("sdf_sdf_narrow"),
                    layout: Some(&narrow_pl),
                    module: &sdf_sdf_module,
                    entry_point: Some("sdf_sdf_narrow"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    cache: None,
                });

        let sdf_plane_pipeline =
            ctx.device
                .create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some("sdf_plane_narrow"),
                    layout: Some(&narrow_pl),
                    module: &sdf_plane_module,
                    entry_point: Some("sdf_plane_narrow"),
                    compilation_options: wgpu::PipelineCompilationOptions::default(),
                    cache: None,
                });

        // ── Pre-create AABB bind groups ───────────────────────────────
        let aabb_params_buf = ctx
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("aabb_params"),
                contents: bytemuck::bytes_of(&AabbParams {
                    ngeom: model_bufs.ngeom,
                    n_env: state_bufs.n_env,
                    _pad: [0; 2],
                }),
                usage: wgpu::BufferUsages::UNIFORM,
            });

        let aabb_bg0 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("aabb_bg0"),
            layout: &aabb_bg_layout_0,
            entries: &[buf_entry(0, &aabb_params_buf)],
        });
        let aabb_bg1 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("aabb_bg1"),
            layout: &aabb_bg_layout_1,
            entries: &[buf_entry(0, &model_bufs.geoms)],
        });
        let aabb_bg2 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("aabb_bg2"),
            layout: &aabb_bg_layout_2,
            entries: &[
                buf_entry(0, &state_bufs.geom_xpos),
                buf_entry(1, &state_bufs.geom_xmat),
                buf_entry(2, &state_bufs.geom_aabb),
            ],
        });

        // ── Pre-create shared narrowphase bind groups ─────────────────
        let narrow_bg1 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("narrow_bg1"),
            layout: &narrow_bg_layout_1,
            entries: &[
                buf_entry(0, &model_bufs.sdf_metas),
                buf_entry(1, &model_bufs.sdf_values),
            ],
        });
        let narrow_bg2 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("narrow_bg2"),
            layout: &narrow_bg_layout_2,
            entries: &[
                buf_entry(0, &state_bufs.geom_xpos),
                buf_entry(1, &state_bufs.geom_xmat),
                buf_entry(2, &state_bufs.geom_aabb),
            ],
        });
        let narrow_bg3 = ctx.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("narrow_bg3"),
            layout: &narrow_bg_layout_3,
            entries: &[
                buf_entry(0, &state_bufs.contact_buffer),
                buf_entry(1, &state_bufs.contact_count),
            ],
        });

        // ── Pre-build per-dispatch params buffers + bind groups ───────
        let mut dispatches = Vec::new();

        for pair in &pairs {
            match &pair.pair_type {
                PairType::SdfSdf {
                    sdf_meta_a,
                    sdf_meta_b,
                } => {
                    let meta_a = &sdf_metas_cpu[*sdf_meta_a as usize];
                    let meta_b = &sdf_metas_cpu[*sdf_meta_b as usize];

                    // A->B dispatch (flip_normal = 0)
                    let params_ab = NarrowphaseParams {
                        geom1: pair.geom_a,
                        geom2: pair.geom_b,
                        src_sdf_meta_idx: *sdf_meta_a,
                        dst_sdf_meta_idx: *sdf_meta_b,
                        surface_threshold: meta_a.cell_size * 2.0,
                        contact_margin: pair.margin,
                        flip_normal: 0,
                        n_env: state_bufs.n_env,
                        ngeom: model_bufs.ngeom,
                        max_contacts: state_bufs.max_contacts,
                        _pad1: 0,
                        _pad2: 0,
                        friction: [pair.friction[0], pair.friction[1], pair.friction[2], 0.0],
                    };
                    dispatches.push(make_dispatch(
                        &ctx.device,
                        &narrow_bg_layout_0,
                        &params_ab,
                        "sdf_sdf_bg0_ab",
                        true,
                        meta_a.width.div_ceil(8),
                        meta_a.height.div_ceil(8),
                        meta_a.depth.div_ceil(4),
                    ));

                    // B->A dispatch (flip_normal = 1)
                    let params_ba = NarrowphaseParams {
                        geom1: pair.geom_a,
                        geom2: pair.geom_b,
                        src_sdf_meta_idx: *sdf_meta_b,
                        dst_sdf_meta_idx: *sdf_meta_a,
                        surface_threshold: meta_b.cell_size * 2.0,
                        contact_margin: pair.margin,
                        flip_normal: 1,
                        n_env: state_bufs.n_env,
                        ngeom: model_bufs.ngeom,
                        max_contacts: state_bufs.max_contacts,
                        _pad1: 0,
                        _pad2: 0,
                        friction: [pair.friction[0], pair.friction[1], pair.friction[2], 0.0],
                    };
                    dispatches.push(make_dispatch(
                        &ctx.device,
                        &narrow_bg_layout_0,
                        &params_ba,
                        "sdf_sdf_bg0_ba",
                        true,
                        meta_b.width.div_ceil(8),
                        meta_b.height.div_ceil(8),
                        meta_b.depth.div_ceil(4),
                    ));
                }
                PairType::SdfPlane {
                    sdf_geom,
                    plane_geom,
                    sdf_meta_idx,
                } => {
                    let meta = &sdf_metas_cpu[*sdf_meta_idx as usize];
                    let params = NarrowphaseParams {
                        geom1: *sdf_geom,
                        geom2: *plane_geom,
                        src_sdf_meta_idx: *sdf_meta_idx,
                        dst_sdf_meta_idx: SDF_META_NONE,
                        surface_threshold: meta.cell_size * 2.0,
                        contact_margin: pair.margin,
                        flip_normal: 0,
                        n_env: state_bufs.n_env,
                        ngeom: model_bufs.ngeom,
                        max_contacts: state_bufs.max_contacts,
                        _pad1: 0,
                        _pad2: 0,
                        friction: [pair.friction[0], pair.friction[1], pair.friction[2], 0.0],
                    };
                    dispatches.push(make_dispatch(
                        &ctx.device,
                        &narrow_bg_layout_0,
                        &params,
                        "sdf_plane_bg0",
                        false,
                        meta.width.div_ceil(8),
                        meta.height.div_ceil(8),
                        meta.depth.div_ceil(4),
                    ));
                }
            }
        }

        let ngeom = model_bufs.ngeom;
        let n_env = state_bufs.n_env;

        Self {
            aabb_pipeline,
            sdf_sdf_pipeline,
            sdf_plane_pipeline,
            aabb_bg0,
            aabb_bg1,
            aabb_bg2,
            narrow_bg1,
            narrow_bg2,
            narrow_bg3,
            dispatches,
            ngeom,
            n_env,
        }
    }

    /// Encode collision dispatches into the command encoder.
    ///
    /// Must be called AFTER FK (which writes geom_xpos, geom_xmat).
    /// Writes: `geom_aabb`, `contact_buffer`, `contact_count`.
    ///
    /// All bind groups and params buffers were pre-created in `new()` —
    /// this method performs zero GPU resource allocation.
    pub fn encode(&self, rec: &mut impl Recording, state_bufs: &GpuStateBuffers) {
        // 1. Reset the per-env contact counters (one atomic u32 per env). Must
        //    clear ALL n_env slots — the allocator sized this buffer ×n_env, so its
        //    paired clear is ×n_env too (else env>0 keeps stale counts across steps).
        rec.commands().clear_buffer(
            &state_bufs.contact_count,
            0,
            Some(u64::from(self.n_env) * 4),
        );

        // 2. AABB computation (one dispatch, all geoms)
        {
            let mut pass = rec.pass("aabb");
            pass.set_pipeline(&self.aabb_pipeline);
            pass.set_bind_group(0, &self.aabb_bg0, &[]);
            pass.set_bind_group(1, &self.aabb_bg1, &[]);
            pass.set_bind_group(2, &self.aabb_bg2, &[]);
            // Env axis on gid.y: one workgroup column per env (aabb.wgsl reads
            // env_id = gid.y). Narrowphase batching lands in the next commit.
            pass.dispatch_workgroups(self.ngeom.div_ceil(64), self.n_env, 1);
        }

        // 3. Narrowphase dispatches (pre-built at construction time)
        for disp in &self.dispatches {
            let mut pass = rec.pass(if disp.is_sdf_sdf {
                "sdf_sdf_narrow"
            } else {
                "sdf_plane_narrow"
            });
            pass.set_pipeline(if disp.is_sdf_sdf {
                &self.sdf_sdf_pipeline
            } else {
                &self.sdf_plane_pipeline
            });
            pass.set_bind_group(0, &disp.bind_group_0, &[]);
            pass.set_bind_group(1, &self.narrow_bg1, &[]);
            pass.set_bind_group(2, &self.narrow_bg2, &[]);
            pass.set_bind_group(3, &self.narrow_bg3, &[]);
            pass.dispatch_workgroups(disp.workgroup_x, disp.workgroup_y, disp.workgroup_z);
        }
    }

    /// Number of pre-built narrowphase dispatches.
    #[must_use]
    pub const fn num_pairs(&self) -> usize {
        self.dispatches.len()
    }
}

// ── Dispatch builder helper ────────────────────────────────────────────

/// Create a per-dispatch uniform buffer with pre-written params and its
/// bind group. Called once per dispatch during `new()`.
// Each argument is a distinct GPU resource (device, layout, params, label,
// dispatch-shape config); bundling them into a struct would just move the
// long argument list one level up without reducing it.
#[allow(clippy::too_many_arguments)]
fn make_dispatch(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    params: &NarrowphaseParams,
    label: &str,
    is_sdf_sdf: bool,
    workgroup_x: u32,
    workgroup_y: u32,
    workgroup_z: u32,
) -> NarrowphaseDispatch {
    let buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
        label: Some(label),
        contents: bytemuck::bytes_of(params),
        usage: wgpu::BufferUsages::UNIFORM,
    });
    let bind_group_0 = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some(label),
        layout,
        entries: &[buf_entry(0, &buf)],
    });
    NarrowphaseDispatch {
        bind_group_0,
        is_sdf_sdf,
        workgroup_x,
        workgroup_y,
        workgroup_z,
    }
}

// ── Pair plan builder ──────────────────────────────────────────────────

/// Pre-compute the GPU narrowphase collision pair plan for `model`.
///
/// Applies MuJoCo's geom-pair filter rules:
/// 1. `exclude_signature` (`<contact><exclude>`)
/// 2. Same body exclusion
/// 3. Same weld-group exclusion (`body_weldid[b1] == body_weldid[b2]`)
/// 4. Parent-child weld-group exclusion (for non-world welds when
///    [`DisableFlags::FILTERPARENT`] is not set)
/// 5. `contype` / `conaffinity` bitmask test
///
/// Explicit `<pair>` entries and custom `contact_filter` callbacks are refused
/// by [`super::GpuPhysicsPipeline`] validation.
///
/// For SDF–SDF pairs, `(geom_a, geom_b)` is ordered so
/// `body(geom_a) <= body(geom_b)`, matching `assemble.wgsl`'s normal sign
/// convention (`geom1 → geom2` from lower body index to higher body index).
fn build_pair_plan(model: &MjModel, geom_sdf_meta_idx: &[u32]) -> Vec<NarrowphasePair> {
    let ngeom = dim(model.ngeom);
    let filter_parent =
        (model.opt.disableflags & DisableFlags::FILTERPARENT.bits().cast_signed()) == 0;
    let mut pairs = Vec::new();

    for i in 0..ngeom {
        for j in (i + 1)..ngeom {
            let ct_i = model.geom_contype[i];
            let ca_i = model.geom_conaffinity[i];
            let ct_j = model.geom_contype[j];
            let ca_j = model.geom_conaffinity[j];

            // Bitmask check
            if (ct_i & ca_j) == 0 && (ct_j & ca_i) == 0 {
                continue;
            }

            let b1 = usize::try_from(model.geom_bodyid[i].max(0)).unwrap_or(0);
            let b2 = usize::try_from(model.geom_bodyid[j].max(0)).unwrap_or(0);

            // Same-body exclusion
            if b1 == b2 {
                continue;
            }

            // Explicit <exclude> check
            if !model.exclude_signature.is_empty() {
                let lo = i32::try_from(b1.min(b2)).unwrap_or(0);
                let hi = i32::try_from(b1.max(b2)).unwrap_or(0);
                let sig = (lo << 16) | hi;
                if model.exclude_signature.contains(&sig) {
                    continue;
                }
            }

            // Same weld-group exclusion
            let w1 = usize::try_from(model.body_weldid[b1].max(0)).unwrap_or(0);
            let w2 = usize::try_from(model.body_weldid[b2].max(0)).unwrap_or(0);
            if w1 == w2 {
                continue;
            }

            // Parent-child weld-group exclusion (world welds are never filtered)
            if filter_parent && w1 != 0 && w2 != 0 {
                let pw1 = usize::try_from(
                    model.body_weldid[usize::try_from(model.body_parentid[w1].max(0)).unwrap_or(0)]
                        .max(0),
                )
                .unwrap_or(0);
                let pw2 = usize::try_from(
                    model.body_weldid[usize::try_from(model.body_parentid[w2].max(0)).unwrap_or(0)]
                        .max(0),
                )
                .unwrap_or(0);
                if pw1 == w2 || pw2 == w1 {
                    continue;
                }
            }

            let type_i =
                geom_type_to_gpu(GeomType::try_from(model.geom_type[i]).unwrap_or(GeomType::None));
            let type_j =
                geom_type_to_gpu(GeomType::try_from(model.geom_type[j]).unwrap_or(GeomType::None));

            // Combine friction: element-wise max
            let fi = &model.geom_friction[3 * i..3 * i + 3];
            let fj = &model.geom_friction[3 * j..3 * j + 3];
            let friction = [
                fi[0].max(fj[0]) as f32,
                fi[1].max(fj[1]) as f32,
                fi[2].max(fj[2]) as f32,
            ];

            // GPU contact margin rule: element-wise max of the two geom margins.
            let margin = model.geom_margin[i].max(model.geom_margin[j]) as f32;

            let sdf_meta_i = geom_sdf_meta_idx
                .get(i)
                .copied()
                .filter(|&idx| idx != SDF_META_NONE);
            let sdf_meta_j = geom_sdf_meta_idx
                .get(j)
                .copied()
                .filter(|&idx| idx != SDF_META_NONE);

            match (type_i, type_j) {
                (GPU_GEOM_SDF, GPU_GEOM_SDF) => {
                    if let (Some(a), Some(b)) = (sdf_meta_i, sdf_meta_j) {
                        // Order SDF-SDF pair so body(geom_a) <= body(geom_b).
                        let (geom_a, geom_b, sdf_meta_a, sdf_meta_b) = if b1 <= b2 {
                            (i as u32, j as u32, a, b)
                        } else {
                            (j as u32, i as u32, b, a)
                        };
                        pairs.push(NarrowphasePair {
                            geom_a,
                            geom_b,
                            pair_type: PairType::SdfSdf {
                                sdf_meta_a,
                                sdf_meta_b,
                            },
                            friction,
                            margin,
                        });
                    }
                }
                (GPU_GEOM_SDF, GPU_GEOM_PLANE) => {
                    if let Some(idx) = sdf_meta_i {
                        pairs.push(NarrowphasePair {
                            geom_a: i as u32,
                            geom_b: j as u32,
                            pair_type: PairType::SdfPlane {
                                sdf_geom: i as u32,
                                plane_geom: j as u32,
                                sdf_meta_idx: idx,
                            },
                            friction,
                            margin,
                        });
                    }
                }
                (GPU_GEOM_PLANE, GPU_GEOM_SDF) => {
                    if let Some(idx) = sdf_meta_j {
                        pairs.push(NarrowphasePair {
                            geom_a: i as u32,
                            geom_b: j as u32,
                            pair_type: PairType::SdfPlane {
                                sdf_geom: j as u32,
                                plane_geom: i as u32,
                                sdf_meta_idx: idx,
                            },
                            friction,
                            margin,
                        });
                    }
                }
                _ => {} // Non-SDF pairs are rejected by GpuPhysicsPipeline validation
            }
        }
    }

    pairs
}

// ── wgpu helpers ───────────────────────────────────────────────────────

const fn bgl_desc<'a>(
    label: &'a str,
    entries: &'a [wgpu::BindGroupLayoutEntry],
) -> wgpu::BindGroupLayoutDescriptor<'a> {
    wgpu::BindGroupLayoutDescriptor {
        label: Some(label),
        entries,
    }
}
