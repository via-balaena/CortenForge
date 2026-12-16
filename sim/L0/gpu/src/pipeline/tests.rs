//! GPU pipeline validation tests.
//!
//! T1–T7:   FK — body poses, cinert, cdof, subtree COM vs CPU `mujoco`.
//! T8–T12:  CRBA + velocity FK — qM, cvel vs CPU.
//! T13–T18: RNE + smooth + integration — bias forces, qacc_smooth, trajectories.
//! T19–T22: Collision — AABB, SDF-SDF (including distinct-sphere B→A pose), SDF-plane.
//! T23–T26: Constraint solve — assembly, Newton solver, stability.
//! T28–T43: Orchestrator — validation, substeps, batching, weld bodies, saturation.

#![cfg(test)]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::float_cmp,
    clippy::suboptimal_flops,
    clippy::needless_range_loop,
    clippy::cast_sign_loss,
    clippy::doc_markdown,
    clippy::too_many_lines,
    // `!(diff < tol)` is intentional: it treats NaN as a failure (unlike `>=`).
    clippy::neg_cmp_op_on_partial_ord
)]

#[cfg(test)]
const _: () = ();

use std::f64::consts::PI;
use std::fmt::Write as _;
use std::sync::Arc;

use cf_geometry::SdfGrid;
use mujoco::{
    ConeType, DisableFlags, EnableFlags, Integrator, JointType, MjData, MjModel, SolverType,
};
use nalgebra::{Point3, UnitQuaternion, Vector3};
use sim_bridge::fixtures::{free_body, multi_joint_body, n_link_pendulum, spherical_pendulum};
use sim_bridge::{
    PhysicsShape, ShapeConvex, add_ground_plane, add_sdf_geom_on_body, attach_physics_shapes,
    body_inertia, dense_mass_matrix, dim, max_or_nan, quat_to_mj,
};

use super::collision::GpuCollisionPipeline;
use super::constraint::GpuConstraintPipeline;
use super::crba::GpuCrbaPipeline;
use super::fk::GpuFkPipeline;
use super::integrate::GpuIntegratePipeline;
use super::model_buffers::GpuModelBuffers;
use super::orchestrator::{GpuPhysicsPipeline, GpuPipelineError};
use super::rne::GpuRnePipeline;
use super::smooth::GpuSmoothPipeline;
use super::state_buffers::GpuStateBuffers;
use super::types::PipelineContact;
use super::velocity_fk::GpuVelocityFkPipeline;
use crate::context::GpuContext;
use crate::submit::read_buffer;
use crate::test_support::{action_from_env, pipeline_or_skip, report_missing_adapter};

/// Body `b`'s `cinert` from the GPU buffer: MuJoCo's 10-vector
/// `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz, m·dx, m·dy, m·dz, m]` packed into 3 `vec4`s.
fn gpu_cinert(gpu: &[[f32; 4]], b: usize) -> [f32; 10] {
    let c = |k: usize| gpu[b * 3 + k / 4][k % 4];
    std::array::from_fn(c)
}

/// Spatial vector `i` (`[angular; linear]`) from a GPU buffer of 2 `vec4`s each.
fn gpu_spatial(gpu: &[[f32; 4]], i: usize) -> [f32; 6] {
    std::array::from_fn(|k| gpu[i * 2 + k / 3][k % 3])
}

/// Assert every entry of `gpu` is within `tol` of the CPU slice `cpu`.
fn assert_entries(gpu: &[f32], cpu: &[f64], tol: f32, what: &str) {
    for (k, (&g, &c)) in gpu.iter().zip(cpu).enumerate() {
        let err = (g - c as f32).abs();
        assert!(
            err < tol,
            "{what}[{k}]: GPU={g:.6} CPU={c:.6} err={err:.2e}"
        );
    }
}

/// Name used in this file's skip line.
const SUITE: &str = "pipeline tests";

/// Try to create a GPU context; skip the test (return) if none is available.
///
/// ⚠ The skip is conditional — see [`crate::test_support`]. Under
/// `CF_REQUIRE_GPU` a missing adapter fails instead of returning, so a run that
/// declared it has a GPU cannot report `ok` for tests that never executed.
macro_rules! gpu_or_skip {
    () => {
        match crate::test_support::gpu_context_or_skip(SUITE) {
            Some(ctx) => ctx,
            None => return,
        }
    };
}

/// Compare GPU `vec4` readback against flat CPU `[x, y, z]` triples (`3 * nbody`).
fn compare_xpos(
    ctx: &GpuContext,
    buffer: &wgpu::Buffer,
    cpu_flat: &[f64],
    nbody: usize,
    label: &str,
    tol: f32,
) {
    let gpu = read_buffer::<[f32; 4]>(ctx, buffer, nbody);
    for i in 0..nbody {
        let g = &gpu[i];
        let c = &cpu_flat[3 * i..3 * i + 3];
        let max_err = [
            (g[0] - c[0] as f32).abs(),
            (g[1] - c[1] as f32).abs(),
            (g[2] - c[2] as f32).abs(),
        ]
        .into_iter()
        .map(f64::from)
        .fold(0.0, max_or_nan);
        assert!(
            max_err < f64::from(tol),
            "{label}[{i}]: GPU=({:.6},{:.6},{:.6}) CPU=({:.6},{:.6},{:.6}) err={max_err:.2e}",
            g[0],
            g[1],
            g[2],
            c[0],
            c[1],
            c[2]
        );
    }
}

/// Compare GPU `vec4` quaternion readback (`[x, y, z, w]`) against flat CPU
/// MuJoCo `[w, x, y, z]` quadruples (`4 * nbody`), sign-aligned on `w`.
fn compare_xquat(
    ctx: &GpuContext,
    buffer: &wgpu::Buffer,
    cpu_flat: &[f64],
    nbody: usize,
    label: &str,
    tol: f32,
) {
    let gpu = read_buffer::<[f32; 4]>(ctx, buffer, nbody);
    for i in 0..nbody {
        let g = &gpu[i];
        // MuJoCo [w, x, y, z] → GPU [x, y, z, w].
        let c = &cpu_flat[4 * i..4 * i + 4];
        let cc = [c[1], c[2], c[3], c[0]];
        let sign = if g[3] * cc[3] as f32 >= 0.0 {
            1.0f32
        } else {
            -1.0
        };
        let max_err = (0..4)
            .map(|k| f64::from((g[k] - sign * cc[k] as f32).abs()))
            .fold(0.0, max_or_nan);
        assert!(
            max_err < f64::from(tol),
            "{label}[{i}]: GPU={g:?} CPU={cc:?} err={max_err:.2e}"
        );
    }
}

// ── T1: Flat tree — free body ─────────────────────────────────────────

#[test]
fn t1_free_body_poses() {
    let ctx = gpu_or_skip!();
    let model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 1.0;
    data.qpos[1] = 2.0;
    data.qpos[2] = 3.0;
    let q = UnitQuaternion::new_normalize(nalgebra::Quaternion::new(0.5, 0.5, 0.5, 0.5));
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t1") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    compare_xpos(&ctx, &state_buf.body_xpos, &data.xpos, nbody, "xpos", 1e-5);
    compare_xquat(
        &ctx,
        &state_buf.body_xquat,
        &data.xquat,
        nbody,
        "xquat",
        1e-5,
    );
}

// ── T2: Deep chain — 7-body hinge chain ───────────────────────────────

#[test]
fn t2_deep_hinge_chain() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(7, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[
        PI / 4.0,
        -PI / 6.0,
        PI / 3.0,
        0.0,
        PI / 2.0,
        -PI / 4.0,
        PI / 8.0,
    ]);

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t2") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    compare_xpos(&ctx, &state_buf.body_xpos, &data.xpos, nbody, "xpos", 1e-4);
    compare_xquat(
        &ctx,
        &state_buf.body_xquat,
        &data.xquat,
        nbody,
        "xquat",
        1e-4,
    );
}

// ── T3: Free body at offset ───────────────────────────────────────────

#[test]
fn t3_free_body_at_offset() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.5, 0.5, 0.5));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 5.0;
    data.qpos[1] = -3.0;
    data.qpos[2] = 7.0;
    let q = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), PI / 4.0);
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t3") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    compare_xpos(&ctx, &state_buf.body_xpos, &data.xpos, nbody, "xpos", 1e-5);
    compare_xquat(
        &ctx,
        &state_buf.body_xquat,
        &data.xquat,
        nbody,
        "xquat",
        1e-5,
    );
}

// ── T4: Cinert validation ─────────────────────────────────────────────

#[test]
fn t4_cinert_matches_cpu() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 1.0;
    data.qpos[1] = 2.0;
    data.qpos[2] = 3.0;
    let q = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI / 3.0);
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t4") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    let gpu = read_buffer::<[f32; 4]>(&ctx, &state_buf.body_cinert, nbody * 3);
    for body_id in 0..nbody {
        assert_entries(
            &gpu_cinert(&gpu, body_id),
            &data.cinert[body_id * 10..body_id * 10 + 10],
            1e-4,
            &format!("body {body_id} cinert"),
        );
    }
}

// ── T5: cdof validation ───────────────────────────────────────────────

#[test]
fn t5_cdof_matches_cpu() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, PI / 6.0, -PI / 3.0]);

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t5") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nv = dim(model.nv);
    let gpu = read_buffer::<[f32; 4]>(&ctx, &state_buf.cdof, nv * 2);
    for dof in 0..nv {
        assert_entries(
            &gpu_spatial(&gpu, dof),
            &data.cdof[6 * dof..6 * dof + 6],
            1e-4,
            &format!("dof {dof} cdof"),
        );
    }
}

// ── T5b: cdof for a multi-joint body ──────────────────────────────────

#[test]
fn t5b_cdof_multi_joint_body() {
    let ctx = gpu_or_skip!();
    let model = multi_joint_body();
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[0.4, 0.15, -0.3]);

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t5b") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nv = dim(model.nv);
    let gpu = read_buffer::<[f32; 4]>(&ctx, &state_buf.cdof, nv * 2);
    for dof in 0..nv {
        assert_entries(
            &gpu_spatial(&gpu, dof),
            &data.cdof[6 * dof..6 * dof + 6],
            1e-4,
            &format!("dof {dof} cdof"),
        );
    }
}

// ── T6: Subtree COM ───────────────────────────────────────────────────

#[test]
fn t6_subtree_com_matches_cpu() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, -PI / 6.0, PI / 3.0]);

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t6") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    let gpu_com = read_buffer::<[f32; 4]>(&ctx, &state_buf.subtree_com, nbody);
    let gpu_mass = read_buffer::<f32>(&ctx, &state_buf.subtree_mass, nbody);

    let tol = 1e-4;
    for b in 0..nbody {
        let cm = gpu_mass[b];
        let cc = model.body_subtreemass[b] as f32;
        assert!(
            (cm - cc).abs() < tol,
            "body {b} subtree_mass: GPU={cm:.6} CPU={cc:.6}"
        );
        for k in 0..3 {
            let g = gpu_com[b][k];
            let c = data.subtree_com[3 * b + k] as f32;
            assert!(
                (g - c).abs() < tol,
                "body {b} subtree_com[{k}]: GPU={g:.6} CPU={c:.6}"
            );
        }
    }
}

// ── T7: Cinert for hinge chain ────────────────────────────────────────

#[test]
fn t7_cinert_hinge_chain() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 2.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, PI / 6.0, -PI / 3.0]);

    mujoco::forward(&model, &mut data);

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t7") });
    pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let nbody = dim(model.nbody);
    let gpu = read_buffer::<[f32; 4]>(&ctx, &state_buf.body_cinert, nbody * 3);
    for body_id in 1..nbody {
        assert_entries(
            &gpu_cinert(&gpu, body_id),
            &data.cinert[body_id * 10..body_id * 10 + 10],
            1e-3,
            &format!("body {body_id} cinert"),
        );
    }
}

// ── Helpers for CRBA / velocity FK / RNE / smooth ─────────────────────

/// Run FK + CRBA on the GPU, returning `(model_buf, state_buf)`.
fn run_fk_and_crba(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
) -> (GpuModelBuffers, GpuStateBuffers) {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);
    let fk_pipeline = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fk+crba"),
        });
    fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    (model_buf, state_buf)
}

/// Run FK + velocity FK on the GPU, returning `(model_buf, state_buf)`.
fn run_fk_and_vel_fk(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
) -> (GpuModelBuffers, GpuStateBuffers) {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);
    let fk_pipeline = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fk+vel_fk"),
        });
    fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel_fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    (model_buf, state_buf)
}

/// Run FK + CRBA + velocity FK + RNE on the GPU, returning `(model_buf, state_buf)`.
fn run_through_rne(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
) -> (GpuModelBuffers, GpuStateBuffers) {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);
    let fk_pipeline = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne_pipeline = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fk+crba+vel+rne"),
        });
    fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel_fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne_pipeline.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    (model_buf, state_buf)
}

/// Run FK + CRBA + velocity FK + RNE + smooth on the GPU, returning
/// `(model_buf, state_buf)`.
fn run_through_smooth(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
) -> (GpuModelBuffers, GpuStateBuffers) {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);
    let fk_pipeline = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne_pipeline = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);
    let smooth_pipeline = GpuSmoothPipeline::new(ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fk+crba+vel+rne+smooth"),
        });
    fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel_fk_pipeline.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne_pipeline.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    smooth_pipeline.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    (model_buf, state_buf)
}

// ── T8–T12: CRBA & velocity FK ───────────────────────────────────────

#[test]
fn t8_qm_diagonal_free_body() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 1.0;
    data.qpos[1] = 2.0;
    data.qpos[2] = 3.0;
    let q = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI / 3.0);
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);
    let cpu_qm = dense_mass_matrix(&model, &data);

    let (_, state_buf) = run_fk_and_crba(&ctx, &model, &data);
    let nv = dim(model.nv);
    let gpu_qm = read_buffer::<f32>(&ctx, &state_buf.qm, nv * nv);

    for i in 0..nv {
        let g = gpu_qm[i * nv + i];
        let c = cpu_qm[(i, i)] as f32;
        assert!((g - c).abs() < 1e-4, "qM[{i},{i}]: GPU={g:.6} CPU={c:.6}");
    }
}

#[test]
fn t9_qm_pendulum_full_matrix() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, PI / 6.0, -PI / 3.0]);

    mujoco::forward(&model, &mut data);
    let cpu_qm = dense_mass_matrix(&model, &data);

    let (_, state_buf) = run_fk_and_crba(&ctx, &model, &data);
    let nv = dim(model.nv);
    let gpu_qm = read_buffer::<f32>(&ctx, &state_buf.qm, nv * nv);

    for i in 0..nv {
        for j in 0..nv {
            let g = gpu_qm[i * nv + j];
            let c = cpu_qm[(i, j)] as f32;
            assert!((g - c).abs() < 1e-3, "qM[{i},{j}]: GPU={g:.6} CPU={c:.6}");
        }
    }
}

#[test]
fn t10_qm_flat_tree_free_bodies() {
    let ctx = gpu_or_skip!();
    let model = free_body(1.5, Vector3::new(0.2, 0.3, 0.4));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 2.0;
    data.qpos[1] = -1.0;
    data.qpos[2] = 3.0;
    let q = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), PI / 5.0);
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);
    let cpu_qm = dense_mass_matrix(&model, &data);

    let (_, state_buf) = run_fk_and_crba(&ctx, &model, &data);
    let nv = dim(model.nv);
    let gpu_qm = read_buffer::<f32>(&ctx, &state_buf.qm, nv * nv);

    for i in 0..nv {
        for j in 0..nv {
            let g = gpu_qm[i * nv + j];
            let c = cpu_qm[(i, j)] as f32;
            assert!((g - c).abs() < 1e-4, "qM[{i},{j}]: GPU={g:.6} CPU={c:.6}");
        }
    }
}

#[test]
fn t10b_qm_multi_joint_body() {
    let ctx = gpu_or_skip!();
    let model = multi_joint_body();
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[0.4, 0.15, -0.3]);

    mujoco::forward(&model, &mut data);
    let cpu_qm = dense_mass_matrix(&model, &data);

    let (_, state_buf) = run_fk_and_crba(&ctx, &model, &data);
    let nv = dim(model.nv);
    let gpu_qm = read_buffer::<f32>(&ctx, &state_buf.qm, nv * nv);

    for i in 0..nv {
        for j in 0..nv {
            let g = gpu_qm[i * nv + j];
            let c = cpu_qm[(i, j)] as f32;
            assert!((g - c).abs() < 1e-4, "qM[{i},{j}]: GPU={g:.6} CPU={c:.6}");
        }
    }
}

#[test]
fn t11_cvel_free_body() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 1.0;
    data.qpos[1] = 2.0;
    data.qpos[2] = 3.0;
    let q = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), PI / 4.0);
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));
    data.qvel.copy_from_slice(&[1.0, 0.0, 0.0, 0.0, 0.0, 5.0]);

    mujoco::forward(&model, &mut data);

    let (_, state_buf) = run_fk_and_vel_fk(&ctx, &model, &data);
    let nbody = dim(model.nbody);
    let gpu_cvel = read_buffer::<[f32; 4]>(&ctx, &state_buf.body_cvel, nbody * 2);

    for b in 0..nbody {
        assert_entries(
            &gpu_spatial(&gpu_cvel, b),
            &data.cvel[6 * b..6 * b + 6],
            1e-5,
            &format!("body {b} cvel"),
        );
    }
    let ang_mag = gpu_cvel[2][0].powi(2) + gpu_cvel[2][1].powi(2) + gpu_cvel[2][2].powi(2);
    let lin_mag = gpu_cvel[3][0].powi(2) + gpu_cvel[3][1].powi(2) + gpu_cvel[3][2].powi(2);
    assert!(ang_mag + lin_mag > 1e-6, "cvel for body 1 is zero");
}

#[test]
fn t12_cvel_pendulum() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, -PI / 6.0, PI / 3.0]);
    data.qvel.copy_from_slice(&[2.0, -1.5, 3.0]);

    mujoco::forward(&model, &mut data);

    let (_, state_buf) = run_fk_and_vel_fk(&ctx, &model, &data);
    let nbody = dim(model.nbody);
    let gpu_cvel = read_buffer::<[f32; 4]>(&ctx, &state_buf.body_cvel, nbody * 2);

    for b in 0..nbody {
        assert_entries(
            &gpu_spatial(&gpu_cvel, b),
            &data.cvel[6 * b..6 * b + 6],
            1e-4,
            &format!("body {b} cvel"),
        );
    }
}

// ── T13–T18: RNE, smooth, and integration ─────────────────────────────

#[test]
fn t13_qfrc_bias_gravity_free_body() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 5.0;
    data.qpos[3] = 1.0;

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-4, "qfrc_bias");
}

#[test]
fn t13b_qfrc_bias_gravity_rotated_free_body() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    model.body_ipos[3..6].copy_from_slice(&[0.08, -0.12, 0.05]);
    {
        let mut tmp = mujoco::make_data(&model);
        mujoco::set_const(&mut model, &mut tmp);
    }

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 5.0;
    let q = UnitQuaternion::from_axis_angle(
        &nalgebra::Unit::new_normalize(Vector3::new(0.3, 1.0, 0.5)),
        0.8,
    );
    data.qpos[3..7].copy_from_slice(&quat_to_mj(&q));

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-4, "qfrc_bias");

    let angular_signal = (3..6)
        .map(|d| f64::from(gpu_bias[d].abs()))
        .fold(0.0, max_or_nan)
        > f64::from(1e-3_f32);
    assert!(
        angular_signal,
        "T13b must exercise non-zero angular gravity"
    );
}

#[test]
fn t14_qfrc_bias_coriolis_spinning() {
    let ctx = gpu_or_skip!();
    let model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[3] = 1.0;
    data.qvel.copy_from_slice(&[0.0, 0.0, 0.0, 10.0, 5.0, 3.0]);

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-3, "qfrc_bias");

    let has_coriolis = (3..6)
        .map(|d| f64::from(gpu_bias[d].abs()))
        .fold(0.0, max_or_nan)
        > f64::from(1e-6_f32);
    assert!(has_coriolis, "Expected non-zero Coriolis on angular DOFs");
}

#[test]
fn t15_qfrc_bias_pendulum() {
    let ctx = gpu_or_skip!();
    let model = n_link_pendulum(3, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[PI / 4.0, -PI / 6.0, PI / 3.0]);
    data.qvel.copy_from_slice(&[2.0, -1.5, 3.0]);

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-3, "qfrc_bias");
}

#[test]
fn t15b_qfrc_bias_spatial_chain() {
    let ctx = gpu_or_skip!();
    let mut model = n_link_pendulum(3, 0.2, 0.4);
    model.jnt_axis[0..3].copy_from_slice(&[0.0, 1.0, 0.0]);
    model.jnt_axis[3..6].copy_from_slice(&[1.0, 0.0, 0.0]);
    model.jnt_axis[6..9].copy_from_slice(&[0.0, 0.0, 1.0]);
    model.body_pos[9..12].copy_from_slice(&[0.03, 0.0, -0.2]);
    {
        let mut tmp = mujoco::make_data(&model);
        mujoco::set_const(&mut model, &mut tmp);
    }

    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[0.3, -0.35, 0.25]);
    data.qvel.copy_from_slice(&[0.9, -0.6, 0.7]);

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-3, "qfrc_bias");
}

#[test]
fn t15c_qfrc_bias_multi_joint_body() {
    let ctx = gpu_or_skip!();
    let model = multi_joint_body();
    let mut data = mujoco::make_data(&model);
    data.qpos.copy_from_slice(&[0.4, 0.15, -0.3]);
    data.qvel.copy_from_slice(&[0.8, -0.5, 0.6]);

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_rne(&ctx, &model, &data);
    let gpu_bias = read_buffer::<f32>(&ctx, &state_buf.qfrc_bias, dim(model.nv));
    assert_entries(&gpu_bias, &data.qfrc_bias, 1e-3, "qfrc_bias");
}

#[test]
fn t16_qacc_smooth_free_body() {
    let ctx = gpu_or_skip!();
    let model = free_body(2.5, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 5.0;
    data.qpos[3] = 1.0;

    mujoco::forward(&model, &mut data);
    let (_, state_buf) = run_through_smooth(&ctx, &model, &data);
    let gpu_qacc = read_buffer::<f32>(&ctx, &state_buf.qacc_smooth, dim(model.nv));
    assert_entries(&gpu_qacc, &data.qacc_smooth, 1e-4, "qacc_smooth");
}

#[test]
fn t17_gravity_drop_trajectory() {
    let ctx = gpu_or_skip!();
    let model = free_body(1.0, Vector3::new(0.1, 0.1, 0.1));
    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 10.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(&ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(&ctx, &model_buf, &state_buf);
    let rne_pipeline = GpuRnePipeline::new(&ctx, &model_buf, &state_buf, &model);
    let smooth_pipeline = GpuSmoothPipeline::new(&ctx, &model_buf, &state_buf);
    let integrate_pipeline = GpuIntegratePipeline::new(&ctx, &model_buf, &state_buf);

    let nv = dim(model.nv) as u64;
    let dt = model.opt.timestep;
    let nsteps = (2.0 / dt).round() as usize;

    for _ in 0..nsteps {
        let mut encoder = ctx
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("step"),
            });
        fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        crba_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        vel_fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        rne_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        smooth_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        encoder.copy_buffer_to_buffer(&state_buf.qacc_smooth, 0, &state_buf.qacc, 0, nv * 4);
        integrate_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        ctx.queue.submit([encoder.finish()]);
    }

    let mut cpu_data = mujoco::make_data(&model);
    cpu_data.qpos[2] = 10.0;
    cpu_data.qpos[3] = 1.0;
    for _ in 0..nsteps {
        mujoco::step(&model, &mut cpu_data);
    }

    let gpu_qpos = read_buffer::<f32>(&ctx, &state_buf.qpos, dim(model.nq));
    let z_err = (gpu_qpos[2] - cpu_data.qpos[2] as f32).abs();
    assert!(
        z_err < 0.05,
        "Trajectory diverged: GPU z={:.4} CPU z={:.4} err={z_err:.4}",
        gpu_qpos[2],
        cpu_data.qpos[2]
    );
    assert!(gpu_qpos[0].abs() < 0.01);
    assert!(gpu_qpos[1].abs() < 0.01);
}

#[test]
fn t18_quaternion_stability() {
    let ctx = gpu_or_skip!();
    let model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    let mut data = mujoco::make_data(&model);
    data.qpos[3] = 1.0;
    data.qvel[5] = 50.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(&ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(&ctx, &model_buf, &state_buf);
    let rne_pipeline = GpuRnePipeline::new(&ctx, &model_buf, &state_buf, &model);
    let smooth_pipeline = GpuSmoothPipeline::new(&ctx, &model_buf, &state_buf);
    let integrate_pipeline = GpuIntegratePipeline::new(&ctx, &model_buf, &state_buf);

    let nv = dim(model.nv) as u64;
    let nsteps = 1000;

    for step in 0..nsteps {
        let mut encoder = ctx
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("quat_step"),
            });
        fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        crba_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        vel_fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        rne_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        smooth_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        encoder.copy_buffer_to_buffer(&state_buf.qacc_smooth, 0, &state_buf.qacc, 0, nv * 4);
        integrate_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        ctx.queue.submit([encoder.finish()]);

        if (step + 1) % 100 == 0 {
            let qpos = read_buffer::<f32>(&ctx, &state_buf.qpos, dim(model.nq));
            let norm =
                (qpos[3] * qpos[3] + qpos[4] * qpos[4] + qpos[5] * qpos[5] + qpos[6] * qpos[6])
                    .sqrt();
            assert!(
                (norm - 1.0).abs() < 0.01,
                "Step {}: quaternion norm {norm:.6} deviated from 1.0",
                step + 1
            );
        }
    }
}

// ══════════════════════════════════════════════════════════════════════
// T19–T22: Collision pipeline
// ══════════════════════════════════════════════════════════════════════

/// Add an SDF sphere geom with identity orientation to `body_id`, returning
/// its geom index.
fn add_sdf_sphere_geom(model: &mut MjModel, body_id: usize, radius: f64, grid_res: usize) -> usize {
    add_sdf_sphere_geom_with_quat(model, body_id, radius, grid_res, [1.0, 0.0, 0.0, 0.0])
}

fn add_sdf_sphere_geom_with_quat(
    model: &mut MjModel,
    body_id: usize,
    radius: f64,
    grid_res: usize,
    quat: [f64; 4],
) -> usize {
    let grid = SdfGrid::sphere(Point3::origin(), radius, grid_res, 1.0);
    let shape: Arc<dyn PhysicsShape> = Arc::new(ShapeConvex::new(Arc::new(grid)));
    add_sdf_geom_on_body(model, body_id, [0.0; 3], quat, shape, 1.0).expect("body_id must be valid")
}

/// Read back up to `max_contacts` [`PipelineContact`] entries from GPU buffers.
fn readback_contacts(
    ctx: &GpuContext,
    contact_buffer: &wgpu::Buffer,
    contact_count_buffer: &wgpu::Buffer,
    max_contacts: usize,
) -> Vec<PipelineContact> {
    let count = read_buffer::<u32>(ctx, contact_count_buffer, 1)[0] as usize;
    let count = count.min(max_contacts);
    if count == 0 {
        return vec![];
    }
    let raw = read_buffer::<f32>(ctx, contact_buffer, count * 12);
    let contacts: &[PipelineContact] = bytemuck::cast_slice(&raw);
    contacts[..count].to_vec()
}

#[test]
fn t19_aabb_matches_cpu() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 5.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t19") });
    fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    collision_pipeline.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);

    let ngeom = dim(model.ngeom);
    let aabb_data = read_buffer::<[f32; 4]>(&ctx, &state_buf.geom_aabb, ngeom * 2);

    let plane_min = &aabb_data[0];
    let plane_max = &aabb_data[1];
    assert!(plane_max[0] - plane_min[0] > 1e5);

    let sphere_min = &aabb_data[2];
    let sphere_max = &aabb_data[3];
    let center_x = (sphere_min[0] + sphere_max[0]) * 0.5;
    let center_z = (sphere_min[2] + sphere_max[2]) * 0.5;
    assert!(center_x.abs() < 0.1, "center_x={center_x}");
    assert!((center_z - 5.0).abs() < 0.1, "center_z={center_z}");

    let half_x = (sphere_max[0] - sphere_min[0]) * 0.5;
    assert!(
        (4.5..=8.0).contains(&half_x),
        "Sphere AABB half-extent should be ~5-7, got {half_x}"
    );
}

#[test]
fn t20_sdf_sdf_contacts_pipeline() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_sdf_sphere_geom(&mut model, 0, 5.0, 16);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 8.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t20") });
    fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    collision_pipeline.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);

    let contacts = readback_contacts(
        &ctx,
        &state_buf.contact_buffer,
        &state_buf.contact_count,
        32768,
    );
    assert!(!contacts.is_empty(), "SDF-SDF should find contacts");

    for c in contacts.iter().take(5) {
        let n_len =
            (c.normal[0] * c.normal[0] + c.normal[1] * c.normal[1] + c.normal[2] * c.normal[2])
                .sqrt();
        assert!(c.depth >= 0.0);
        assert!(n_len > 0.9 && n_len < 1.1, "unit normal expected: {n_len}");
    }
    assert!(
        contacts
            .iter()
            .all(|c| c.depth.is_finite() && c.normal.iter().all(|n| n.is_finite()))
    );
    let deep_contacts: Vec<_> = contacts.iter().filter(|c| c.depth > 0.01).collect();
    assert!(!deep_contacts.is_empty());
    assert!(deep_contacts.iter().any(|c| c.normal[0] > 0.3));
}

/// Regression probe for SDF–SDF `B → A` pose symmetry: two spheres of distinct
/// radii (`r_A = 5.0` at origin, `r_B = 3.0` at `x = 6.5`, overlapping across
/// `x ∈ [3.5, 5.0]`). Verifies that the `B → A` dispatch transforms `B`'s grid
/// by `geom_b`'s pose (emitting contacts near `x ≈ 3.5` on `B`'s surface) and
/// keeps every contact normal pointing `A → B` (`normal.x > 0`).
#[test]
fn t20b_sdf_sdf_b_to_a_poses_distinct_spheres_accurately() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    let g_a = add_sdf_sphere_geom(&mut model, 0, 5.0, 20);
    let g_b = add_sdf_sphere_geom(&mut model, 1, 3.0, 20);
    // Keep contact margin small so contacts cluster tightly on the overlap cap.
    model.geom_margin[g_a] = 0.05;
    model.geom_margin[g_b] = 0.05;

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 6.5;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("t20b"),
        });
    fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    collision_pipeline.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);

    let contacts = readback_contacts(
        &ctx,
        &state_buf.contact_buffer,
        &state_buf.contact_count,
        32768,
    );
    assert!(
        !contacts.is_empty(),
        "distinct overlapping spheres must collide"
    );

    // Contacts from A→B lie on A's surface near x ≈ 5.0; contacts from B→A lie
    // on B's surface near x ≈ 3.5. Both must be present and bounded in the overlap.
    let on_first_surface = contacts
        .iter()
        .filter(|c| c.point[0] > 4.4 && c.depth > 0.1)
        .count();
    let on_second_surface = contacts
        .iter()
        .filter(|c| c.point[0] < 4.0 && c.depth > 0.1)
        .count();
    assert!(
        on_first_surface > 0,
        "expected A→B contacts near A's surface (x > 4.4), got 0 of {}",
        contacts.len()
    );
    assert!(
        on_second_surface > 0,
        "expected B→A contacts near B's surface (x < 4.0), got 0 of {} (B→A pose bug?)",
        contacts.len()
    );

    // Every deep contact must point A → B (positive X) and lie inside the overlap band.
    for c in contacts.iter().filter(|c| c.depth > 0.1) {
        assert_eq!(c.geom1, g_a as u32);
        assert_eq!(c.geom2, g_b as u32);
        assert!(
            c.normal[0] > 0.0,
            "all SDF–SDF normals must point A→B (+X), got {:?} at {:?}",
            c.normal,
            c.point
        );
        assert!(
            c.point[0] > 2.5 && c.point[0] < 5.5,
            "contact outside overlap slab [2.5, 5.5]: {:?}",
            c.point
        );
    }
}

#[test]
fn t21_sdf_plane_contacts() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 3.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t21") });
    fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    collision_pipeline.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);

    let contacts = readback_contacts(
        &ctx,
        &state_buf.contact_buffer,
        &state_buf.contact_count,
        32768,
    );
    assert!(!contacts.is_empty());
    for c in contacts.iter().take(5) {
        assert!(c.depth >= 0.0);
        assert!(c.normal[2] > 0.9, "normal.z={}", c.normal[2]);
    }
    let avg_z: f32 = contacts.iter().map(|c| c.point[2]).sum::<f32>() / contacts.len() as f32;
    assert!(avg_z < 1.5, "avg_z={avg_z:.2}");
}

#[test]
fn t22_full_collision_pipeline() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 0, 5.0, 12);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 7.0;
    data.qpos[2] = 3.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);
    assert!(collision_pipeline.num_pairs() > 0);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("t22") });
    fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
    collision_pipeline.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);

    let contacts = readback_contacts(
        &ctx,
        &state_buf.contact_buffer,
        &state_buf.contact_count,
        32768,
    );
    assert!(!contacts.is_empty());
    let ngeom = dim(model.ngeom);
    for c in &contacts {
        assert!((c.geom1 as usize) < ngeom);
        assert!((c.geom2 as usize) < ngeom);
        assert!(c.friction[0] >= 0.0);
        assert!(c.friction[1] >= 0.0);
    }
}

// ══════════════════════════════════════════════════════════════════════
// T23–T26: Constraint solve
// ══════════════════════════════════════════════════════════════════════

/// Run the full FK → CRBA → velocity-FK → RNE → smooth → collision →
/// constraint pipeline on the GPU and return the `qacc` readback.
fn run_full_pipeline_with_constraints(
    ctx: &GpuContext,
    model: &MjModel,
    model_buf: &GpuModelBuffers,
    state_buf: &GpuStateBuffers,
) -> Vec<f32> {
    let fk_pipeline = GpuFkPipeline::new(ctx, model_buf, state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(ctx, model_buf, state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(ctx, model_buf, state_buf);
    let rne_pipeline = GpuRnePipeline::new(ctx, model_buf, state_buf, model);
    let smooth_pipeline = GpuSmoothPipeline::new(ctx, model_buf, state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(ctx, model, model_buf, state_buf);
    let constraint_pipeline = GpuConstraintPipeline::new(ctx, model_buf, state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("full_pipeline"),
        });
    fk_pipeline.dispatch(ctx, model_buf, state_buf, &mut encoder);
    crba_pipeline.dispatch(ctx, model_buf, state_buf, &mut encoder);
    vel_fk_pipeline.dispatch(ctx, model_buf, state_buf, &mut encoder);
    rne_pipeline.dispatch(ctx, model_buf, state_buf, model, &mut encoder);
    smooth_pipeline.dispatch(ctx, model_buf, state_buf, model, &mut encoder);
    collision_pipeline.encode(&mut encoder, state_buf);
    constraint_pipeline.encode(&mut encoder, state_buf);
    ctx.queue.submit([encoder.finish()]);

    read_buffer::<f32>(ctx, &state_buf.qacc, dim(model.nv))
}

/// Read back the scalar constraint row count from the GPU.
fn readback_constraint_count(ctx: &GpuContext, state_buf: &GpuStateBuffers) -> u32 {
    read_buffer::<u32>(ctx, &state_buf.constraint_count, 1)[0]
}

#[test]
fn t23_constraint_assembly_produces_rows() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 3.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let _qacc = run_full_pipeline_with_constraints(&ctx, &model, &model_buf, &state_buf);

    let n_constraints = readback_constraint_count(&ctx, &state_buf);
    assert!(n_constraints > 0);
    assert!(n_constraints.is_multiple_of(4));

    let efc_d = read_buffer::<f32>(&ctx, &state_buf.efc_d, n_constraints as usize);
    assert!(efc_d.iter().all(|&d| d > 0.0));
}

#[test]
fn t24_newton_solver_sphere_on_ground() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 3.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);

    let qacc = run_full_pipeline_with_constraints(&ctx, &model, &model_buf, &state_buf);
    let qacc_smooth = read_buffer::<f32>(&ctx, &state_buf.qacc_smooth, dim(model.nv));

    assert!(qacc_smooth[2] < -1.0);
    assert!(qacc[2] > qacc_smooth[2]);
    assert!(qacc.iter().all(|a| a.is_finite()));
}

#[test]
fn t25_zero_contacts_qacc_equals_smooth() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 100.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);

    let qacc = run_full_pipeline_with_constraints(&ctx, &model, &model_buf, &state_buf);
    let qacc_smooth = read_buffer::<f32>(&ctx, &state_buf.qacc_smooth, dim(model.nv));
    assert_eq!(readback_constraint_count(&ctx, &state_buf), 0);
    for i in 0..dim(model.nv) {
        assert!((qacc[i] - qacc_smooth[i]).abs() < 1e-6);
    }
}

#[test]
fn t26_multi_substep_stability() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 4.0;
    data.qpos[3] = 1.0;

    let model_buf = GpuModelBuffers::upload(&ctx, &model);
    let state_buf = GpuStateBuffers::new(&ctx, &model_buf, &data);
    let fk_pipeline = GpuFkPipeline::new(&ctx, &model_buf, &state_buf);
    let crba_pipeline = GpuCrbaPipeline::new(&ctx, &model_buf, &state_buf);
    let vel_fk_pipeline = GpuVelocityFkPipeline::new(&ctx, &model_buf, &state_buf);
    let rne_pipeline = GpuRnePipeline::new(&ctx, &model_buf, &state_buf, &model);
    let smooth_pipeline = GpuSmoothPipeline::new(&ctx, &model_buf, &state_buf);
    let collision_pipeline = GpuCollisionPipeline::new(&ctx, &model, &model_buf, &state_buf);
    let constraint_pipeline = GpuConstraintPipeline::new(&ctx, &model_buf, &state_buf, &model);
    let integrate_pipeline = GpuIntegratePipeline::new(&ctx, &model_buf, &state_buf);

    for step in 0..10 {
        let mut encoder = ctx
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("substep"),
            });
        fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        crba_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        vel_fk_pipeline.dispatch(&ctx, &model_buf, &state_buf, &mut encoder);
        rne_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        smooth_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        collision_pipeline.encode(&mut encoder, &state_buf);
        constraint_pipeline.encode(&mut encoder, &state_buf);
        integrate_pipeline.dispatch(&ctx, &model_buf, &state_buf, &model, &mut encoder);
        ctx.queue.submit([encoder.finish()]);

        let qpos = read_buffer::<f32>(&ctx, &state_buf.qpos, dim(model.nq));
        for (i, &p) in qpos.iter().enumerate() {
            assert!(
                p.is_finite() && p.abs() < 1000.0,
                "step {step} qpos[{i}]={p}"
            );
        }
    }
    let final_qpos = read_buffer::<f32>(&ctx, &state_buf.qpos, dim(model.nq));
    assert!(final_qpos[2] > -10.0);
}

// ═══════════════════════════════════════════════════════════════════════
// T28–T43: Orchestrator validation, stepping, batching, saturation
// ═══════════════════════════════════════════════════════════════════════

#[test]
fn t28_model_validation() {
    let model = free_body(1.0, Vector3::new(0.1, 0.1, 0.1));
    let data = mujoco::make_data(&model);
    match GpuPhysicsPipeline::new(&model, &data) {
        Ok(_) => {}
        Err(GpuPipelineError::NoGpu(err)) => {
            report_missing_adapter("T28", &err, action_from_env());
            return;
        }
        Err(e) => panic!("Free-body model should be accepted, got: {e}"),
    }

    let hinge_model = n_link_pendulum(3, 1.0, 1.0);
    let hinge_data = mujoco::make_data(&hinge_model);
    match GpuPhysicsPipeline::new(&hinge_model, &hinge_data) {
        Err(GpuPipelineError::UnsupportedJointType(_, _)) => {}
        Err(e) => panic!("Hinge model should be rejected with UnsupportedJointType, got: {e}"),
        Ok(_) => panic!("Hinge model should be rejected"),
    }
}

/// `GpuPhysicsPipeline` requires free joints for contact constraint assembly
/// and refuses ball joints before adapter creation (`GpuFkPipeline` itself
/// handles ball joints with arbitrary `jnt_pos`).
#[test]
fn gpu_pipeline_refuses_a_ball_joint() {
    let mut model = spherical_pendulum(0.5, 1.0);
    model.jnt_pos[0..3].copy_from_slice(&[0.0, 0.0, 0.2]);
    let data = mujoco::make_data(&model);
    match GpuPhysicsPipeline::new(&model, &data) {
        Err(GpuPipelineError::UnsupportedJointType(0, JointType::Ball)) => {}
        Err(e) => panic!("ball joint should be refused as UnsupportedJointType, got: {e}"),
        Ok(_) => panic!("ball joint should be refused"),
    }
}

/// Comprehensive refusal audit: every unsupported subsystem, flag, solver/cone/
/// integrator option, callback, non-default geom parameter, and plugin-less SDF
/// geom must be rejected deterministically before adapter creation.
#[test]
fn t28b_model_validation_refuses_unsupported_subsystems_and_flags() {
    let base = || free_body(1.0, Vector3::new(0.1, 0.2, 0.3));

    // DisableFlags not implemented by GPU shaders
    for flag in [
        DisableFlags::GRAVITY,
        DisableFlags::CONTACT,
        DisableFlags::CONSTRAINT,
        DisableFlags::REFSAFE,
    ] {
        let mut m = base();
        m.opt.disableflags |= flag.bits().cast_signed();
        let d = mujoco::make_data(&m);
        assert!(
            matches!(
                GpuPhysicsPipeline::new(&m, &d),
                Err(GpuPipelineError::UnsupportedDisableFlags(_))
            ),
            "expected refusal for disableflag {flag:?}"
        );
    }

    // EnableFlags not implemented by GPU shaders
    for flag in [
        EnableFlags::SLEEP,
        EnableFlags::OVERRIDE,
        EnableFlags::DIAGEXACT,
        EnableFlags::ENERGY,
    ] {
        let mut m = base();
        m.opt.enableflags |= flag.bits().cast_signed();
        let d = mujoco::make_data(&m);
        assert!(
            matches!(
                GpuPhysicsPipeline::new(&m, &d),
                Err(GpuPipelineError::UnsupportedEnableFlags(_))
            ),
            "expected refusal for enableflag {flag:?}"
        );
    }

    // Integrator / solver / cone / noslip
    {
        let mut m = base();
        m.opt.integrator = Integrator::Rk4 as i32;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.opt.solver = SolverType::Pgs as i32;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.opt.cone = ConeType::Elliptic as i32;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.opt.noslip_iterations = 2;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }

    // Stiffness, frictionloss, fluid, gravcomp, callbacks
    {
        let mut m = base();
        m.jnt_stiffness[0] = 5.0;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.dof_frictionloss[0] = 0.5;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.opt.density = 1.2;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.body_gravcomp[1] = 1.0;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.callbacks.contact_filter = Some(Arc::new(|_, _, _| true));
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        m.callbacks.passive = Some(Arc::new(|_, _, _| {}));
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }

    // Subsystems from XML: actuators, tendons, equalities, sensors, mocap, <pair>, <exclude>
    for xml in [
        r#"<mujoco><worldbody><body name="b"><freejoint name="b"/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody><actuator><general joint="b"/></actuator></mujoco>"#,
        r#"<mujoco><worldbody><site name="s0" pos="0 0 0"/><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><site name="s1" pos="0 0 0"/></body></worldbody><tendon><spatial><site site="s0"/><site site="s1"/></spatial></tendon></mujoco>"#,
        r#"<mujoco><worldbody><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody><equality><weld body1="b"/></equality></mujoco>"#,
        r#"<mujoco><worldbody><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody><sensor><framepos objtype="body" objname="b"/></sensor></mujoco>"#,
        r#"<mujoco><worldbody><body name="m" mocap="true"/><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody></mujoco>"#,
        r#"<mujoco><worldbody><geom name="g0" type="plane" size="5 5 0.1"/><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom name="g1" type="sphere" size="0.1"/></body></worldbody><contact><pair geom1="g0" geom2="g1"/></contact></mujoco>"#,
        r#"<mujoco><worldbody><body name="a"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></worldbody><contact><exclude body1="a" body2="b"/></contact></mujoco>"#,
    ] {
        let m = sim_bridge::load_xml(xml).expect("test refusal xml compiles");
        let d = mujoco::make_data(&m);
        assert!(
            matches!(
                GpuPhysicsPipeline::new(&m, &d),
                Err(GpuPipelineError::UnsupportedFeature(_))
            ),
            "expected refusal for XML: {xml}"
        );
    }

    // Per-geom checks: non-default solref/solimp, gap != 0, condim = 6, colliding Sphere, plugin-less SDF
    {
        let mut m = base();
        add_ground_plane(&mut m);
        m.geom_solref[0] = 0.05;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        add_ground_plane(&mut m);
        m.geom_solimp[0] = 0.8;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        add_ground_plane(&mut m);
        m.geom_gap[0] = 0.01;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let mut m = base();
        add_ground_plane(&mut m);
        m.geom_condim[0] = 6;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        let m = sim_bridge::load_xml(
            r#"<mujoco><worldbody><body name="b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="sphere" size="0.5"/></body></worldbody></mujoco>"#,
        )
        .expect("sphere xml");
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::UnsupportedFeature(_))
        ));
    }
    {
        // SDF geom without CsgSdfPlugin (e.g. MJCF mesh-octree SDF): must return MissingSdfGrid.
        let mut m = base();
        add_ground_plane(&mut m);
        m.geom_type[0] = mujoco::GeomType::Sdf as i32;
        let d = mujoco::make_data(&m);
        assert!(matches!(
            GpuPhysicsPipeline::new(&m, &d),
            Err(GpuPipelineError::MissingSdfGrid(0))
        ));
    }
}

#[test]
fn t29_single_substep_orchestrator() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 10.0;
    data.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T29", GpuPhysicsPipeline::new(&model, &data)) else {
        return;
    };

    pipeline.step(&model, std::slice::from_mut(&mut data), 1);
    assert!(data.qpos[2] < 10.0 && data.qpos[2] > 9.9);
    assert!(data.qpos[0].abs() < 0.01 && data.qpos[1].abs() < 0.01);
    assert!((data.time - model.opt.timestep).abs() < 1e-10);
}

#[test]
fn t30_multi_substep_single_submit() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data_batch = mujoco::make_data(&model);
    data_batch.qpos[2] = 10.0;
    data_batch.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T30", GpuPhysicsPipeline::new(&model, &data_batch))
    else {
        return;
    };
    pipeline.step(&model, std::slice::from_mut(&mut data_batch), 10);

    let mut data_serial = mujoco::make_data(&model);
    data_serial.qpos[2] = 10.0;
    data_serial.qpos[3] = 1.0;
    let pipeline2 = GpuPhysicsPipeline::new(&model, &data_serial).unwrap();
    for _ in 0..10 {
        pipeline2.step(&model, std::slice::from_mut(&mut data_serial), 1);
    }

    for i in 0..dim(model.nq) {
        assert!((data_batch.qpos[i] - data_serial.qpos[i]).abs() < 1e-4);
    }
    for i in 0..dim(model.nv) {
        assert!((data_batch.qvel[i] - data_serial.qvel[i]).abs() < 1e-3);
    }
}

/// Per-engine physical invariants over a full bouncing-sphere rollout.
///
/// GPU (SDF-cell collision) and CPU (analytic collision) produce legitimately
/// different bounce trajectories for the same drop, so each engine is checked
/// against shared physical invariants instead of a direct position match:
/// - **No energy pumping:** mechanical energy never exceeds `e0` beyond `1%`.
/// - **Net dissipation:** final energy drops below `0.95 * e0` (contact engaged).
/// - **Penetration bound:** maximum sink below the plane stays under `0.5`.
/// - **No launch / finite:** height stays below drop height and state stays
///   finite.
///
/// Exact cross-engine agreement without collision-layer differences is covered
/// separately by `contact_conformance_tests`.
struct RolloutInvariants {
    e0: f64,
    max_energy: f64,
    final_energy: f64,
    max_penetration: f64,
    max_z: f64,
    all_finite: bool,
}

impl RolloutInvariants {
    fn assert(&self, label: &str) {
        const DROP_Z: f64 = 10.0;
        const PEN_MAX: f64 = 0.5;
        let energy_tol = 0.01 * self.e0;

        assert!(self.all_finite, "{label}: non-finite state");
        assert!(
            self.max_energy <= self.e0 + energy_tol,
            "{label}: energy pumped to {:.3} > {:.3}",
            self.max_energy,
            self.e0 + energy_tol
        );
        assert!(
            self.final_energy < 0.95 * self.e0,
            "{label}: no net dissipation (finalE={:.3}, E0={:.3})",
            self.final_energy,
            self.e0
        );
        assert!(
            self.max_penetration < PEN_MAX,
            "{label}: sank {:.4} below plane",
            self.max_penetration
        );
        assert!(
            self.max_z < DROP_Z + 0.1,
            "{label}: rose to z={:.3} above drop height",
            self.max_z
        );
    }
}

#[test]
fn t31_gpu_vs_cpu_trajectory() {
    const RADIUS: f64 = 5.0;
    const DROP_Z: f64 = 10.0;

    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, RADIUS, 12);

    let g = model.opt.gravity[2].abs();
    let mass = model.body_mass[1];
    let inertia = body_inertia(&model, 1);
    let mech_e = |qpos: &[f64], qvel: &[f64]| -> f64 {
        let pe = mass * g * qpos[2];
        let ke_lin = 0.5 * mass * (qvel[0] * qvel[0] + qvel[1] * qvel[1] + qvel[2] * qvel[2]);
        let ke_ang = 0.5
            * (inertia.x * qvel[3] * qvel[3]
                + inertia.y * qvel[4] * qvel[4]
                + inertia.z * qvel[5] * qvel[5]);
        pe + ke_lin + ke_ang
    };
    let e0 = mass * g * DROP_Z;
    let nsteps = (5.0 / model.opt.timestep).round() as usize;

    let mut gpu_data = mujoco::make_data(&model);
    gpu_data.qpos[2] = DROP_Z;
    gpu_data.qpos[3] = 1.0;
    let Some(pipeline) = pipeline_or_skip("T31", GpuPhysicsPipeline::new(&model, &gpu_data)) else {
        return;
    };

    let mut gpu = RolloutInvariants {
        e0,
        max_energy: e0,
        final_energy: e0,
        max_penetration: 0.0,
        max_z: DROP_Z,
        all_finite: true,
    };
    for _ in 0..nsteps {
        pipeline.step(&model, std::slice::from_mut(&mut gpu_data), 1);
        let finite = gpu_data.qpos.iter().all(|v| v.is_finite())
            && gpu_data.qvel.iter().all(|v| v.is_finite());
        gpu.all_finite &= finite;
        if !finite {
            break;
        }
        gpu.final_energy = mech_e(&gpu_data.qpos, &gpu_data.qvel);
        gpu.max_energy = gpu.max_energy.max(gpu.final_energy);
        gpu.max_penetration = gpu
            .max_penetration
            .max((RADIUS - gpu_data.qpos[2]).max(0.0));
        gpu.max_z = gpu.max_z.max(gpu_data.qpos[2]);
    }
    gpu.assert("GPU");

    let mut cpu_data = mujoco::make_data(&model);
    cpu_data.qpos[2] = DROP_Z;
    cpu_data.qpos[3] = 1.0;
    let mut cpu = RolloutInvariants {
        e0,
        max_energy: e0,
        final_energy: e0,
        max_penetration: 0.0,
        max_z: DROP_Z,
        all_finite: true,
    };
    for _ in 0..nsteps {
        mujoco::step(&model, &mut cpu_data);
        let finite = cpu_data.qpos.iter().all(|v| v.is_finite())
            && cpu_data.qvel.iter().all(|v| v.is_finite());
        cpu.all_finite &= finite;
        if !finite {
            break;
        }
        cpu.final_energy = mech_e(&cpu_data.qpos, &cpu_data.qvel);
        cpu.max_energy = cpu.max_energy.max(cpu.final_energy);
        cpu.max_penetration = cpu
            .max_penetration
            .max((RADIUS - cpu_data.qpos[2]).max(0.0));
        cpu.max_z = cpu.max_z.max(cpu_data.qpos[2]);
    }
    cpu.assert("CPU");
}

/// A damped free body with one geom and no ground plane: production
/// [`GpuPhysicsPipeline::step`] runs the eulerdamp stage with zero contacts so
/// GPU and CPU ([`mujoco::step`]) integrate the same smooth damped trajectory.
///
/// Gravity is zeroed to isolate exponential velocity decay from the initial
/// `qvel`, asserting both that GPU-damped tracks CPU-damped (`< 1e-3`) and
/// that it differs materially from the undamped reference (`> 0.1`).
#[test]
fn t33_step_applies_implicit_damping() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_sdf_sphere_geom(&mut model, 1, 0.5, 12);
    model.opt.gravity = [0.0; 3];
    let undamped = model.clone();

    model.dof_damping.fill(3.0);

    let set_init = |d: &mut MjData| {
        d.qpos[2] = 5.0;
        d.qpos[3] = 1.0;
        d.qvel.copy_from_slice(&[0.8, -0.5, 0.3, 1.2, -0.7, 0.4]);
    };

    let mut gpu_data = mujoco::make_data(&model);
    set_init(&mut gpu_data);
    let Some(pipeline) = pipeline_or_skip("T33", GpuPhysicsPipeline::new(&model, &gpu_data)) else {
        return;
    };
    for _ in 0..200 {
        pipeline.step(&model, std::slice::from_mut(&mut gpu_data), 1);
    }

    let mut cpu_data = mujoco::make_data(&model);
    set_init(&mut cpu_data);
    for _ in 0..200 {
        mujoco::step(&model, &mut cpu_data);
    }

    let mut un_data = mujoco::make_data(&undamped);
    set_init(&mut un_data);
    for _ in 0..200 {
        mujoco::step(&undamped, &mut un_data);
    }

    let qvel_diff = |a: &MjData, b: &MjData| {
        a.qvel
            .iter()
            .zip(&b.qvel)
            .map(|(x, y)| (x - y).abs())
            .fold(0.0_f64, max_or_nan)
    };
    assert!(qvel_diff(&gpu_data, &cpu_data) < 1e-3);
    assert!(qvel_diff(&gpu_data, &un_data) > 0.1);
}

/// T33b: the damper force and eulerdamp stage follow [`DisableFlags::EULERDAMP`]
/// and [`DisableFlags::DAMPER`] just as [`mujoco::step`] does: with eulerdamp
/// disabled the damper force is explicit, and with dampers disabled no damping
/// force is applied. Compares GPU against CPU over 200 steps under each flag.
#[test]
fn t33b_step_follows_the_damper_flags() {
    const TOL: f64 = 1e-5;
    let mut failures = Vec::new();
    for (name, flag) in [
        ("eulerdamp disabled", DisableFlags::EULERDAMP),
        ("damper disabled", DisableFlags::DAMPER),
    ] {
        let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
        add_sdf_sphere_geom(&mut model, 1, 0.5, 12);
        model.opt.gravity = [0.0; 3];
        model.dof_damping.fill(3.0);
        model.opt.disableflags |= flag.bits().cast_signed();

        let set_init = |d: &mut MjData| {
            d.qpos[2] = 5.0;
            d.qpos[3] = 1.0;
            d.qvel.copy_from_slice(&[0.8, -0.5, 0.3, 1.2, -0.7, 0.4]);
        };

        let mut gpu_data = mujoco::make_data(&model);
        set_init(&mut gpu_data);
        let Some(pipeline) = pipeline_or_skip("T33b", GpuPhysicsPipeline::new(&model, &gpu_data))
        else {
            return;
        };
        let mut cpu_data = mujoco::make_data(&model);
        set_init(&mut cpu_data);
        for _ in 0..200 {
            pipeline.step(&model, std::slice::from_mut(&mut gpu_data), 1);
            mujoco::step(&model, &mut cpu_data);
        }
        let diffs: Vec<f64> = gpu_data
            .qvel
            .iter()
            .zip(&cpu_data.qvel)
            .map(|(a, b)| (a - b).abs())
            .collect();
        let non_finite = diffs.iter().any(|d| !d.is_finite());
        let gpu_vs_cpu = diffs.into_iter().fold(0.0_f64, f64::max);
        if non_finite || gpu_vs_cpu >= TOL {
            failures.push(format!(
                "{name}: max|Δqvel|={gpu_vs_cpu:.3e}, non_finite={non_finite}"
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[test]
fn t32_sustained_multi_substep() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 10.0;
    data.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T32", GpuPhysicsPipeline::new(&model, &data)) else {
        return;
    };

    let dt = model.opt.timestep;
    let substeps_per_batch: u32 = 10;
    let num_batches = (2.0 / (dt * f64::from(substeps_per_batch))).round() as usize;

    for batch in 0..num_batches {
        pipeline.step(&model, std::slice::from_mut(&mut data), substeps_per_batch);
        for (i, &p) in data.qpos.iter().enumerate() {
            assert!(
                p.is_finite() && p.abs() < 1000.0,
                "batch {batch} qpos[{i}]={p}"
            );
        }
    }
    assert!(data.qpos[2] > -1.0);
    let expected_time = (num_batches as u32 * substeps_per_batch) as f64 * dt;
    assert!((data.time - expected_time).abs() < 1e-6);
}

/// Self-validating allowlist for the batched-collision substep test, keyed by
/// `env`. Currently empty (collision is env-strided); an allowlisted `env`
/// that matches single-env fails the test so stale entries cannot mask a fix.
fn known_collision_batch_divergence(env: usize) -> Option<&'static str> {
    let _ = env;
    None
}

/// Run one full GPU substep (FK → CRBA → velocity-FK → RNE → smooth →
/// collision → constraint → integrate) over `datas.len()` environments,
/// returning each env's `(qpos, qvel)`. Mirrors `orchestrator::encode_substep`
/// with per-env buffer clears sized `× n_env`; omits the eulerdamp stage
/// because the fixture is undamped.
fn run_one_substep_batched(
    ctx: &GpuContext,
    model: &MjModel,
    datas: &[&MjData],
) -> Vec<(Vec<f32>, Vec<f32>)> {
    let n_env = datas.len() as u32;
    let nq = dim(model.nq);
    let nv = dim(model.nv);
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new_batched(
        ctx,
        &model_buf,
        n_env,
        datas,
        super::types::MAX_PIPELINE_CONTACTS,
    );

    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);
    let smooth = GpuSmoothPipeline::new(ctx, &model_buf, &state_buf);
    let collision = GpuCollisionPipeline::new(ctx, model, &model_buf, &state_buf);
    let constraint = GpuConstraintPipeline::new(ctx, &model_buf, &state_buf, model);
    let integrate = GpuIntegratePipeline::new(ctx, &model_buf, &state_buf);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("batched collision substep"),
        });
    encoder.clear_buffer(&state_buf.body_cfrc, 0, None);
    encoder.clear_buffer(&state_buf.qfrc_bias, 0, None);
    if nv > 0 {
        let nv_sq_bytes = u64::from(n_env) * (nv as u64) * (nv as u64) * 4;
        encoder.clear_buffer(&state_buf.qm, 0, Some(nv_sq_bytes));
        encoder.clear_buffer(&state_buf.qfrc_applied, 0, None);
        encoder.clear_buffer(&state_buf.qfrc_actuator, 0, None);
        encoder.clear_buffer(&state_buf.qfrc_passive, 0, None);
    }
    fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    smooth.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    collision.encode(&mut encoder, &state_buf);
    constraint.encode(&mut encoder, &state_buf);
    integrate.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);

    let qpos_all = read_buffer::<f32>(ctx, &state_buf.qpos, nq * datas.len());
    let qvel_all = read_buffer::<f32>(ctx, &state_buf.qvel, nv * datas.len());
    (0..datas.len())
        .map(|k| {
            (
                qpos_all[k * nq..(k + 1) * nq].to_vec(),
                qvel_all[k * nv..(k + 1) * nv].to_vec(),
            )
        })
        .collect()
}

#[test]
fn t34_gpu_batched_collision_substep_matches_single() {
    let ctx = gpu_or_skip!();
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let make = |z: f64, vz: f64| {
        let mut d = mujoco::make_data(&model);
        d.qpos[2] = z;
        d.qpos[3] = 1.0;
        d.qvel[2] = vz;
        d
    };
    let data0 = make(3.0, 0.0);
    let data1 = make(2.5, -0.5);

    let single0 = run_one_substep_batched(&ctx, &model, &[&data0]).remove(0);
    let single1 = run_one_substep_batched(&ctx, &model, &[&data1]).remove(0);
    let differ = single0
        .0
        .iter()
        .zip(&single1.0)
        .map(|(a, b)| f64::from((a - b).abs()))
        .fold(0.0, max_or_nan)
        > f64::from(1e-3_f32);
    assert!(differ, "vacuous batched check");

    let batched = run_one_substep_batched(&ctx, &model, &[&data0, &data1]);
    let oracle = [single0, single1];
    let nq = dim(model.nq);
    let nv = dim(model.nv);

    let mut fails = Vec::new();
    for env in 0..2 {
        let (bq, bv) = &batched[env];
        let (sq, sv) = &oracle[env];
        let mut env_fails = Vec::new();
        for i in 0..nq {
            if !((bq[i] - sq[i]).abs() < 1e-4) {
                env_fails.push(format!("env{env} qpos[{i}]"));
            }
        }
        for i in 0..nv {
            if !((bv[i] - sv[i]).abs() < 1e-3) {
                env_fails.push(format!("env{env} qvel[{i}]"));
            }
        }
        if let Some(reason) = known_collision_batch_divergence(env) {
            assert!(!env_fails.is_empty(), "env{env} fixed ({reason})");
        } else {
            fails.extend(env_fails);
        }
    }
    assert!(fails.is_empty(), "{}", fails.join("\n"));
}

#[test]
fn t35_orchestrator_batched_step_matches_single() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let make = |z: f64, vz: f64| {
        let mut d = mujoco::make_data(&model);
        d.qpos[2] = z;
        d.qpos[3] = 1.0;
        d.qvel[2] = vz;
        d
    };
    let d0 = make(20.0, 0.0);
    let d1 = make(18.0, -2.0);
    let substeps = 50;

    let Some(pipe) = pipeline_or_skip("T35", GpuPhysicsPipeline::new_batched(&model, &[&d0, &d1]))
    else {
        return;
    };

    let step_single = |init: &MjData| -> MjData {
        let p = GpuPhysicsPipeline::new(&model, init).expect("single-env pipeline");
        let mut d = init.clone();
        p.step(&model, std::slice::from_mut(&mut d), substeps);
        d
    };
    let single0 = step_single(&d0);
    let single1 = step_single(&d1);
    assert!((single0.qpos[2] - single1.qpos[2]).abs() > 1e-3);

    let mut datas = vec![d0, d1];
    pipe.step(&model, &mut datas, substeps);
    let oracle = [single0, single1];
    for env in 0..2 {
        for i in 0..dim(model.nq) {
            assert!((datas[env].qpos[i] - oracle[env].qpos[i]).abs() < 1e-6);
        }
        for i in 0..dim(model.nv) {
            assert!((datas[env].qvel[i] - oracle[env].qvel[i]).abs() < 1e-6);
        }
        assert!((datas[env].time - oracle[env].time).abs() < 1e-12);
    }
}

#[test]
fn t36_orchestrator_batched_step_with_contact_matches_single() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let make = |z: f64, vz: f64| {
        let mut d = mujoco::make_data(&model);
        d.qpos[2] = z;
        d.qpos[3] = 1.0;
        d.qvel[2] = vz;
        d
    };
    let d0 = make(3.0, 0.0);
    let d1 = make(2.5, -0.5);

    let Some(pipe) = pipeline_or_skip("T36", GpuPhysicsPipeline::new_batched(&model, &[&d0, &d1]))
    else {
        return;
    };

    let step_single = |init: &MjData| -> MjData {
        let p = GpuPhysicsPipeline::new(&model, init).expect("single-env pipeline");
        let mut d = init.clone();
        p.step(&model, std::slice::from_mut(&mut d), 1);
        d
    };
    let single0 = step_single(&d0);
    let single1 = step_single(&d1);
    assert!((single0.qvel[2] - single1.qvel[2]).abs() > 1e-3);

    let mut datas = vec![d0, d1];
    pipe.step(&model, &mut datas, 1);
    let oracle = [single0, single1];
    for env in 0..2 {
        for i in 0..dim(model.nq) {
            assert!((datas[env].qpos[i] - oracle[env].qpos[i]).abs() < 1e-4);
        }
        for i in 0..dim(model.nv) {
            assert!((datas[env].qvel[i] - oracle[env].qvel[i]).abs() < 1e-3);
        }
    }
}

#[test]
fn t37_large_batch_allocates_and_steps() {
    const N_ENV: usize = 256;
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let mut datas: Vec<MjData> = (0..N_ENV)
        .map(|i| {
            let mut d = mujoco::make_data(&model);
            d.qpos[2] = 3.0 + (i as f64) * 0.001;
            d.qpos[3] = 1.0;
            d
        })
        .collect();
    let refs: Vec<&MjData> = datas.iter().collect();
    let Some(pipe) = pipeline_or_skip("T37", GpuPhysicsPipeline::new_batched(&model, &refs)) else {
        return;
    };
    drop(refs);

    pipe.step(&model, &mut datas, 1);
    for (env, d) in datas.iter().enumerate() {
        assert!(
            d.qpos.iter().all(|v| v.is_finite()),
            "env{env} non-finite qpos"
        );
    }
    assert!((datas[0].qpos[2] - datas[N_ENV - 1].qpos[2]).abs() > 0.0);
}

#[test]
fn t38_substeps_across_submits_no_hang_and_byte_identical() {
    const SUBSTEPS: u32 = 150;
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);

    let mut init = mujoco::make_data(&model);
    init.qpos[2] = 50.0;
    init.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T38", GpuPhysicsPipeline::new(&model, &init)) else {
        return;
    };

    let (runner, start) = (model.clone(), init.clone());
    let (data_batch, data_iter) = crate::test_support::within_a_minute("T38", move || {
        let mut data_batch = start.clone();
        pipeline.step(&runner, std::slice::from_mut(&mut data_batch), SUBSTEPS);
        let mut data_iter = start;
        for _ in 0..SUBSTEPS {
            pipeline.step(&runner, std::slice::from_mut(&mut data_iter), 1);
        }
        (data_batch, data_iter)
    });

    assert_eq!(data_batch.qpos, data_iter.qpos);
    assert_eq!(data_batch.qvel, data_iter.qvel);
    assert!(data_batch.qpos[2] < init.qpos[2] - 1.0);
}

#[test]
fn t39_no_geom_model_steps() {
    let model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    assert_eq!(model.ngeom, 0);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 5.0;
    data.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T39", GpuPhysicsPipeline::new(&model, &data)) else {
        return;
    };
    let z0 = data.qpos[2];
    pipeline.step(&model, std::slice::from_mut(&mut data), 10);
    assert!(data.qpos[2] < z0 && data.qpos[2].is_finite());
}

#[test]
fn t40_zero_substeps_read_the_state_back() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_sdf_sphere_geom(&mut model, 1, 5.0, 12);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = 0.1;
    data.qpos[2] = 50.3;
    data.qpos[3] = 1.0;
    data.qvel[0] = 0.7;
    let init = data.clone();

    let Some(pipeline) = pipeline_or_skip("T40", GpuPhysicsPipeline::new(&model, &data)) else {
        return;
    };
    pipeline.step(&model, std::slice::from_mut(&mut data), 0);

    for i in 0..dim(model.nq) {
        assert_eq!(data.qpos[i], f64::from(init.qpos[i] as f32));
    }
    for i in 0..dim(model.nv) {
        assert_eq!(data.qvel[i], f64::from(init.qvel[i] as f32));
    }
    assert_eq!(data.time, init.time);
    assert!((data.qpos[0] - init.qpos[0]).abs() > 0.0);
}

#[test]
fn t41_a_substep_past_the_pass_cap_runs() {
    const STATIC_SPHERES: usize = 1024;
    let dt = 1.0 / 240.0;
    let mut xml = format!(
        "<mujoco model=\"pass_cap\">\n\
         <option timestep=\"{dt}\" gravity=\"0 0 -9.81\" integrator=\"Euler\" solver=\"Newton\" iterations=\"10\" tolerance=\"1e-8\"/>\n\
         <worldbody>\n"
    );
    for i in 0..STATIC_SPHERES {
        let x = 100.0 + 3.0 * (i as f64);
        writeln!(
            xml,
            r#"  <geom name="s{i}" type="sphere" pos="{x} 0 0" size="1" margin="1"/>"#
        )
        .ok();
    }
    xml.push_str(
        "  <body name=\"ball\" pos=\"0 0 0\">\n\
             <freejoint/>\n\
             <inertial pos=\"0 0 0\" mass=\"1\" diaginertia=\"0.1 0.2 0.3\"/>\n\
             <geom name=\"moving\" type=\"sphere\" size=\"5\" margin=\"1\"/>\n\
           </body>\n\
         </worldbody>\n</mujoco>",
    );
    let mut model = sim_bridge::load_xml(&xml).expect("t41 xml compiles");

    let static_shape: Arc<dyn PhysicsShape> = Arc::new(ShapeConvex::new(Arc::new(
        SdfGrid::sphere(Point3::origin(), 1.0, 6, 1.0),
    )));
    let moving_shape: Arc<dyn PhysicsShape> = Arc::new(ShapeConvex::new(Arc::new(
        SdfGrid::sphere(Point3::origin(), 5.0, 6, 1.0),
    )));
    let mut pairs: Vec<(usize, Arc<dyn PhysicsShape>)> = (0..STATIC_SPHERES)
        .map(|g| (g, Arc::clone(&static_shape)))
        .collect();
    pairs.push((STATIC_SPHERES, moving_shape));
    let attached = attach_physics_shapes(&mut model, pairs);
    assert!(attached.iter().all(Option::is_some));

    let mut init = mujoco::make_data(&model);
    init.qpos[2] = 50.0;
    init.qpos[3] = 1.0;

    let Some(pipeline) = pipeline_or_skip("T41", GpuPhysicsPipeline::new(&model, &init)) else {
        return;
    };
    let (runner, start) = (model.clone(), init.clone());
    let (one_call, per_substep) = crate::test_support::within_a_minute("T41", move || {
        let mut one_call = start.clone();
        pipeline.step(&runner, std::slice::from_mut(&mut one_call), 2);
        let mut per_substep = start;
        for _ in 0..2 {
            pipeline.step(&runner, std::slice::from_mut(&mut per_substep), 1);
        }
        (one_call, per_substep)
    });

    assert_eq!(one_call.qpos, per_substep.qpos);
    assert_eq!(one_call.qvel, per_substep.qvel);
    assert!(one_call.qpos[2] < init.qpos[2]);
}

// ── T42: Contact on a jointless body moves its weld body ──────────────

/// A jointless body under the world, followed by a free ball.
const STATIC_UNDER_WORLD: &str = r#"<mujoco><worldbody>
  <body name="base"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>
  <body name="ball"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>
</worldbody></mujoco>"#;

/// A free ball holding a jointless body (`mid`) at its origin, rotated 90°
/// about `z`, which holds another jointless body (`cap`): both have the ball
/// as their weld body.
const STATIC_UNDER_FREE: &str = r#"<mujoco><worldbody>
  <body name="ball"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 2 3"/>
    <body name="mid" axisangle="0 0 1 90"><body name="cap"/></body>
  </body>
</worldbody></mujoco>"#;

/// One T42 drop configuration comparing spheres on jointless bodies against
/// the same spheres placed directly on their weld bodies.
struct WeldDrop {
    label: &'static str,
    doc: &'static str,
    /// Whether the world includes a ground plane.
    plane: bool,
    /// Each radius-5 sphere's body index and rotation about `z` in that body's
    /// frame (degrees), placed at the body's origin.
    on_jointless: &'static [(usize, f64)],
    /// The same spheres placed directly on each body's weld body.
    on_weld: &'static [(usize, f64)],
    /// Initial height of the free body, starting at rest except for `push`.
    z0: f64,
    /// Height below which the free body's sphere has tunneled through what it fell
    /// onto.
    floor: f64,
    /// Initial sideways velocity of the free body so sliding contact engages
    /// friction torque about the axes taken by the contact Jacobian.
    push: f64,
}

/// Build `drop`'s [`MjModel`]: loads `drop.doc`, optionally adds a ground
/// plane, and attaches each `(body, turn_deg)` SDF sphere in `spheres`.
fn weld_drop_model(drop: &WeldDrop, spheres: &[(usize, f64)]) -> MjModel {
    let mut model = sim_bridge::load_xml(drop.doc).expect("the document loads");
    if drop.plane {
        add_ground_plane(&mut model);
    }
    for &(body, turn) in spheres {
        let q = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), turn.to_radians());
        add_sdf_sphere_geom_with_quat(&mut model, body, 5.0, 12, quat_to_mj(&q));
    }
    model
}

/// Step `model` through 600 GPU substeps from `drop`'s initial state,
/// returning the resulting [`MjData`] or `None` if no GPU is available.
fn dropped(drop: &WeldDrop, model: &MjModel) -> Option<MjData> {
    let mut data = mujoco::make_data(model);
    data.qpos[2] = drop.z0;
    data.qpos[3] = 1.0;
    data.qvel[0] = drop.push;
    let pipeline = pipeline_or_skip(drop.label, GpuPhysicsPipeline::new(model, &data))?;
    for _ in 0..600 {
        pipeline.step(model, std::slice::from_mut(&mut data), 1);
    }
    Some(data)
}

#[test]
fn t42_a_contact_on_a_body_with_no_dofs_moves_its_weld_body() {
    const TOL: f64 = 1e-3;
    let drops = [
        WeldDrop {
            label: "T42 under the world",
            doc: STATIC_UNDER_WORLD,
            plane: false,
            on_jointless: &[(1, 0.0), (2, 0.0)],
            on_weld: &[(0, 0.0), (2, 0.0)],
            z0: 12.0,
            floor: 10.0,
            push: 0.0,
        },
        WeldDrop {
            label: "T42 under the ball",
            doc: STATIC_UNDER_FREE,
            plane: true,
            on_jointless: &[(3, 0.0)],
            on_weld: &[(1, 90.0)],
            z0: 8.0,
            floor: 5.0,
            push: 2.0,
        },
    ];
    for drop in &drops {
        let label = drop.label;
        let jointless = weld_drop_model(drop, drop.on_jointless);
        let weld = weld_drop_model(drop, drop.on_weld);
        let Some(moved) = dropped(drop, &jointless) else {
            return;
        };
        let Some(reference) = dropped(drop, &weld) else {
            return;
        };
        assert!(
            reference.qpos[2] > drop.floor && reference.qpos[2] < drop.z0,
            "{label}: the reference was not stopped: z {}",
            reference.qpos[2]
        );
        let mut past = Vec::new();
        for i in 0..dim(jointless.nq) {
            let (m, r) = (moved.qpos[i], reference.qpos[i]);
            if !((m - r).abs() < TOL) {
                past.push(format!("qpos[{i}] {m} vs {r}"));
            }
        }
        for i in 0..dim(jointless.nv) {
            let (m, r) = (moved.qvel[i], reference.qvel[i]);
            if !((m - r).abs() < TOL) {
                past.push(format!("qvel[{i}] {m} vs {r}"));
            }
        }
        assert!(past.is_empty(), "{label}: {}", past.join("; "));
    }
}

// ── T43: Contact-buffer saturation is surfaced explicitly ─────────────

#[test]
fn t43_contact_buffer_saturation_is_surfaced() {
    let mut model = free_body(1.0, Vector3::new(0.1, 0.2, 0.3));
    add_ground_plane(&mut model);
    add_sdf_sphere_geom(&mut model, 1, 5.0, 16);

    let mut data = mujoco::make_data(&model);
    data.qpos[2] = 3.0; // deeply penetrating the z=0 plane → dozens of contacts
    data.qpos[3] = 1.0;

    // Tiny per-env cap (4 contacts): must saturate and report explicitly.
    let Some(tight_pipe) = pipeline_or_skip(
        "T43 tight",
        GpuPhysicsPipeline::new_batched_with_max_contacts(&model, &[&data], 4),
    ) else {
        return;
    };
    assert_eq!(tight_pipe.max_contacts(), 4);

    let mut d_stats = data.clone();
    let stats = tight_pipe.step_with_stats(&model, std::slice::from_mut(&mut d_stats), 1);
    assert!(
        stats.any_saturated(),
        "expected contact saturation with cap=4, got counts {:?}",
        stats.contact_counts
    );
    assert_eq!(stats.saturated_envs.len(), 1);
    assert_eq!(stats.saturated_envs[0].0, 0);
    assert!(stats.saturated_envs[0].1 > 4);
    assert!(d_stats.qpos.iter().all(|v| v.is_finite()));

    let mut d_checked = data.clone();
    let err = tight_pipe
        .step_checked(&model, std::slice::from_mut(&mut d_checked), 1)
        .expect_err("step_checked must error on saturation");
    assert!(matches!(
        err,
        GpuPipelineError::ContactBufferSaturated {
            env: 0,
            produced,
            capacity: 4
        } if produced > 4
    ));

    // Default capacity: same penetrating state succeeds without saturation.
    let generous_pipe = GpuPhysicsPipeline::new(&model, &data).expect("default pipeline");
    let mut d_ok = data;
    let ok_stats = generous_pipe
        .step_checked(&model, std::slice::from_mut(&mut d_ok), 1)
        .expect("default capacity should not saturate");
    assert!(!ok_stats.any_saturated());
    assert!(ok_stats.contact_counts[0] > 4);
}
