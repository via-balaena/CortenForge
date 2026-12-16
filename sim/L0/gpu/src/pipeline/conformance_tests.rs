//! GPU↔CPU dynamics conformance harness (`n_env = 1` and batched `n_env = 2`).
//!
//! Drives the GPU pipeline over the canonical joint × topology matrix
//! ([`sim_bridge::conformance::dynamics_conformance_matrix`]), comparing
//! FK → CRBA → velocity-FK → RNE field by field against `mujoco::forward`:
//!   `xpos`/`xquat` · `subtree_com` · `cdof` · `cinert` · `crb` · `cvel` ·
//!   `cdof_dot` · `cacc` · `qM` · `qfrc_bias`
//! at non-degenerate operating points (off-axis CoM, tilted quaternions,
//! nonzero `qvel`, gravity on) so every Coriolis / subspace / gravity term is
//! live.

#![cfg(test)]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::float_cmp,
    clippy::needless_range_loop,
    clippy::doc_markdown,
    clippy::needless_pass_by_value,
    clippy::too_many_arguments,
    clippy::too_many_lines,
    // `!(diff < tol)` is intentional: it treats NaN as a failure (unlike `>=`).
    clippy::neg_cmp_op_on_partial_ord
)]

#[cfg(test)]
const _: () = ();

use mujoco::{MjData, MjModel};
use nalgebra::Vector3;
use sim_bridge::conformance::{
    ConformanceCase, damped_conformance_matrix, dynamics_conformance_matrix, light_subtree_cases,
    two_slides_case, two_trees_case,
};
use sim_bridge::{body_xipos, dense_mass_matrix, dim, max_or_nan};

use super::crba::GpuCrbaPipeline;
use super::eulerdamp::GpuEulerdampPipeline;
use super::fk::GpuFkPipeline;
use super::integrate::GpuIntegratePipeline;
use super::model_buffers::GpuModelBuffers;
use super::rne::GpuRnePipeline;
use super::smooth::GpuSmoothPipeline;
use super::state_buffers::GpuStateBuffers;
use super::velocity_fk::GpuVelocityFkPipeline;
use crate::context::GpuContext;
use crate::submit::read_buffer;

/// Name used in this file's skip line.
const SUITE: &str = "conformance suite";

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

/// FK-stage tolerance (poses, subspace, inertia, subtree COM). f32 GPU vs f64 CPU.
const TOL_KINEMATIC: f32 = 1e-4;
/// RNE-stage tolerance (Coriolis / mass-matrix / bias). Looser for f32 accumulation.
const TOL_DYNAMIC: f32 = 1e-3;

/// Run FK → CRBA → velocity-FK → RNE on the GPU for `model` at the operating
/// point already loaded into `data`, returning the populated state buffers.
fn run_through_rne(ctx: &GpuContext, model: &MjModel, data: &MjData) -> GpuStateBuffers {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);
    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("conformance fk+crba+vel+rne"),
        });
    fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    state_buf
}

/// Run FK → CRBA → velocity-FK → RNE on the GPU for `n_env` environments whose
/// initial states are `per_env`, returning the populated batched state buffers.
/// The pipelines read `state.n_env` and dispatch one workgroup column per env.
fn run_through_rne_batched(
    ctx: &GpuContext,
    model: &MjModel,
    per_env: &[&MjData],
) -> GpuStateBuffers {
    let n_env = per_env.len() as u32;
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new_batched(
        ctx,
        &model_buf,
        n_env,
        per_env,
        super::types::MAX_PIPELINE_CONTACTS,
    );
    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("batched conformance fk+crba+vel+rne"),
        });
    fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    state_buf
}

/// Failure sink: one entry per diverging scalar, so a single run collects every
/// mismatch instead of stopping at the first.
type Failures = Vec<String>;

/// Allowlist of cases with a known GPU↔CPU divergence, returning the reason.
///
/// Currently empty: the smooth and kinematic paths conform across the whole
/// matrix. The allowlist is self-validating in [`finish_case`]: an allowlisted
/// case that matches CPU fails the test so stale entries cannot mask a fix.
fn known_gpu_divergence(name: &str) -> Option<&'static str> {
    let _ = name;
    None
}

/// Record `|gpu − cpu| ≥ tol` (`NaN`-safe via `!(< tol)`).
fn check(fails: &mut Failures, gpu: f32, cpu: f32, tol: f32, what: String) {
    if !((gpu - cpu).abs() < tol) {
        fails.push(format!(
            "{what}: GPU={gpu:.6} CPU={cpu:.6} err={:.2e}",
            (gpu - cpu).abs()
        ));
    }
}

/// Compare one GPU `[ang; lin]` spatial value (2 consecutive `vec4`s starting
/// at `base`) against a 6-element CPU slice `[ang(0..3); lin(3..6)]`.
fn check_spatial(
    fails: &mut Failures,
    gpu: &[[f32; 4]],
    base: usize,
    cpu: &[f64],
    tol: f32,
    case: &str,
    field: &str,
    idx: usize,
) {
    for k in 0..3 {
        check(
            fails,
            gpu[base][k],
            cpu[k] as f32,
            tol,
            format!("[{case}] {field}[{idx}] angular[{k}]"),
        );
        check(
            fails,
            gpu[base + 1][k],
            cpu[k + 3] as f32,
            tol,
            format!("[{case}] {field}[{idx}] linear[{k}]"),
        );
    }
}

/// Compare a GPU buffer of per-body 10-vector inertias (`body_cinert` or
/// `body_crb`, 3 `vec4`s per body: MuJoCo's `[Ixx, Iyy, Izz, Ixy, Ixz, Iyz,
/// m·dx, m·dy, m·dz, m]` layout) against `cpu_flat` (`nbody * 10` scalars),
/// body by body, within `tol`.
fn check_inertia(
    fails: &mut Failures,
    gpu: &[[f32; 4]],
    cpu_flat: &[f64],
    nbody: usize,
    tol: f32,
    case: &str,
    field: &str,
    env: usize,
) {
    for b in 0..nbody {
        let base = (env * nbody + b) * 3;
        let cpu = &cpu_flat[b * 10..b * 10 + 10];
        for (k, &c) in cpu.iter().enumerate() {
            check(
                fails,
                gpu[base + k / 4][k % 4],
                c as f32,
                tol,
                format!("[{case}] {field}[{b}][{k}]"),
            );
        }
    }
}

/// Compare environment `env` of a (possibly batched) GPU state against the CPU
/// [`mujoco::forward`] result in `data`, field by field (`xpos`/`xquat`,
/// `subtree_com`/`subtree_mass`, `cinert`, `crb`, `cdof`, `cvel`, `cdof_dot`,
/// zero-`qacc` `cacc`, `qM`, `qfrc_bias`).
///
/// Every per-env buffer is sized `n_env ×` its single-env footprint, so env `k`
/// lives at offset `k * count`; this reads the full batched buffer and slices
/// out `env`'s block. At `n_env = 1` it performs the single-env comparison.
fn compare_env_fields(
    fails: &mut Failures,
    ctx: &GpuContext,
    state: &GpuStateBuffers,
    data: &MjData,
    model: &MjModel,
    name: &str,
    env: usize,
    n_env: usize,
) {
    let nv = dim(model.nv);
    let nbody = dim(model.nbody);
    let off_b = env * nbody;
    let off_v = env * nv;

    // ── Kinematics ────────────────────────────────────────────────
    let gpu_xpos = read_buffer::<[f32; 4]>(ctx, &state.body_xpos, nbody * n_env);
    let gpu_xquat = read_buffer::<[f32; 4]>(ctx, &state.body_xquat, nbody * n_env);
    for b in 0..nbody {
        for k in 0..3 {
            check(
                fails,
                gpu_xpos[off_b + b][k],
                data.xpos[3 * b + k] as f32,
                TOL_KINEMATIC,
                format!("[{name}] xpos[{b}][{k}]"),
            );
        }
        // MuJoCo [w, x, y, z] → GPU [x, y, z, w], sign-aligned on w.
        let cq = &data.xquat[4 * b..4 * b + 4];
        let cc = [cq[1], cq[2], cq[3], cq[0]];
        let sign = if gpu_xquat[off_b + b][3] * cc[3] as f32 >= 0.0 {
            1.0f32
        } else {
            -1.0
        };
        for k in 0..4 {
            check(
                fails,
                gpu_xquat[off_b + b][k],
                sign * cc[k] as f32,
                TOL_KINEMATIC,
                format!("[{name}] xquat[{b}][{k}]"),
            );
        }
    }

    // subtree_com / subtree_mass
    let gpu_com = read_buffer::<[f32; 4]>(ctx, &state.subtree_com, nbody * n_env);
    let gpu_smass = read_buffer::<f32>(ctx, &state.subtree_mass, nbody * n_env);
    for b in 0..nbody {
        check(
            fails,
            gpu_smass[off_b + b],
            model.body_subtreemass[b] as f32,
            TOL_KINEMATIC,
            format!("[{name}] subtree_mass[{b}]"),
        );
        for k in 0..3 {
            check(
                fails,
                gpu_com[off_b + b][k],
                data.subtree_com[3 * b + k] as f32,
                TOL_KINEMATIC,
                format!("[{name}] subtree_com[{b}][{k}]"),
            );
        }
    }

    // cinert and crb
    let gpu_cinert = read_buffer::<[f32; 4]>(ctx, &state.body_cinert, nbody * 3 * n_env);
    check_inertia(
        fails,
        &gpu_cinert,
        &data.cinert,
        nbody,
        TOL_KINEMATIC,
        name,
        "cinert",
        env,
    );
    let gpu_crb = read_buffer::<[f32; 4]>(ctx, &state.body_crb, nbody * 3 * n_env);
    check_inertia(
        fails,
        &gpu_crb,
        &data.crb,
        nbody,
        TOL_DYNAMIC,
        name,
        "crb",
        env,
    );

    let gpu_cdof = read_buffer::<[f32; 4]>(ctx, &state.cdof, nv * 2 * n_env);
    for dof in 0..nv {
        check_spatial(
            fails,
            &gpu_cdof,
            (off_v + dof) * 2,
            &data.cdof[6 * dof..6 * dof + 6],
            TOL_KINEMATIC,
            name,
            "cdof",
            dof,
        );
    }

    // ── Velocity / dynamics ───────────────────────────────────────
    let gpu_cvel = read_buffer::<[f32; 4]>(ctx, &state.body_cvel, nbody * 2 * n_env);
    for b in 0..nbody {
        check_spatial(
            fails,
            &gpu_cvel,
            (off_b + b) * 2,
            &data.cvel[6 * b..6 * b + 6],
            TOL_DYNAMIC,
            name,
            "cvel",
            b,
        );
    }

    let gpu_cdof_dot = read_buffer::<[f32; 4]>(ctx, &state.cdof_dot, nv * 2 * n_env);
    for dof in 0..nv {
        check_spatial(
            fails,
            &gpu_cdof_dot,
            (off_v + dof) * 2,
            &data.cdof_dot[6 * dof..6 * dof + 6],
            TOL_DYNAMIC,
            name,
            "cdof_dot",
            dof,
        );
    }

    // MuJoCo 4.1's `rne` computes zero-qacc bias accelerations in a temporary
    // arena buffer and leaves `data.cacc` zeroed until `rne_post_constraint`
    // runs. Evaluate `rne_post_constraint` with `qacc = 0` on a scratch clone
    // so GPU `state.body_cacc` is checked against the exact bias acceleration.
    let mut bias_data = data.clone();
    bias_data.qacc.fill(0.0);
    mujoco::rne_post_constraint(model, &mut bias_data);
    let gpu_cacc = read_buffer::<[f32; 4]>(ctx, &state.body_cacc, nbody * 2 * n_env);
    for b in 0..nbody {
        check_spatial(
            fails,
            &gpu_cacc,
            (off_b + b) * 2,
            &bias_data.cacc[6 * b..6 * b + 6],
            TOL_DYNAMIC,
            name,
            "cacc",
            b,
        );
    }

    // qM (full matrix), env block of nv·nv
    let cpu_qm = dense_mass_matrix(model, data);
    let gpu_qm = read_buffer::<f32>(ctx, &state.qm, nv * nv * n_env);
    let off_qm = env * nv * nv;
    for i in 0..nv {
        for j in 0..nv {
            check(
                fails,
                gpu_qm[off_qm + i * nv + j],
                cpu_qm[(i, j)] as f32,
                TOL_DYNAMIC,
                format!("[{name}] qM[{i},{j}]"),
            );
        }
    }

    // qfrc_bias (Coriolis + gravity)
    let gpu_bias = read_buffer::<f32>(ctx, &state.qfrc_bias, nv * n_env);
    for d in 0..nv {
        check(
            fails,
            gpu_bias[off_v + d],
            data.qfrc_bias[d] as f32,
            TOL_DYNAMIC,
            format!("[{name}] qfrc_bias[{d}]"),
        );
    }

    // Vacuity guard: nonzero qvel must produce nonzero cvel on GPU.
    assert!(
        gpu_cvel[off_b * 2..(off_b + nbody) * 2]
            .iter()
            .map(|v| f64::from(v[0].abs() + v[1].abs() + v[2].abs()))
            .fold(0.0, max_or_nan)
            > f64::from(1e-4_f32),
        "[{name}] env{env} cvel is all-zero on the GPU — velocity FK did not run"
    );
}

/// Conformance sweep across [`dynamics_conformance_matrix`]: each non-tendon
/// case runs through the GPU dynamics chain (FK → CRBA → velocity-FK → RNE)
/// and is checked field by field against [`mujoco::forward`]. Each failure
/// names the case, field, and index.
#[test]
fn gpu_dynamics_matches_cpu_across_joint_matrix() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();

    for case in dynamics_conformance_matrix() {
        if case.name == "spatial_tendon_spring" {
            continue;
        }
        let ConformanceCase {
            name,
            model,
            qpos,
            qvel,
        } = &case;

        let mut data = mujoco::make_data(model);
        data.qpos.copy_from_slice(qpos);
        data.qvel.copy_from_slice(qvel);
        mujoco::forward(model, &mut data);

        let before = fails.len();
        let state = run_through_rne(&ctx, model, &data);
        compare_env_fields(&mut fails, &ctx, &state, &data, model, name, 0, 1);

        let case_fails = fails.split_off(before);
        eprintln!(
            "  conformance[{name}] (nv={}, nbody={})",
            model.nv, model.nbody
        );
        finish_case(&mut fails, case_fails, name);
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU dynamics conformance found {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// GPU FK vs CPU `mujoco::kinematics` + `mujoco::com_pos` for ball joints with
/// non-zero `jnt_pos` (standalone offset ball and multi-joint body carrying an
/// offset ball). Verifies body poses (`xpos`, `xquat`), world joint anchors
/// (`jnt_xanchor`), and motion subspace (`cdof`).
#[test]
fn gpu_fk_ball_offset_pivot_and_multi_joint_match_cpu() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();

    for case in dynamics_conformance_matrix().into_iter().filter(|c| {
        matches!(
            c.name,
            "ball_offset_pivot" | "hinge_then_ball_offset" | "multi_joint_with_ball_offset"
        )
    }) {
        let model = &case.model;
        let nbody = dim(model.nbody);
        let njnt = dim(model.njnt);
        let nv = dim(model.nv);

        let mut data = mujoco::make_data(model);
        data.qpos.copy_from_slice(&case.qpos);
        data.qvel.copy_from_slice(&case.qvel);
        mujoco::kinematics(model, &mut data);
        mujoco::com_pos(model, &mut data);

        let model_buf = GpuModelBuffers::upload(&ctx, model);
        let state = GpuStateBuffers::new(&ctx, &model_buf, &data);
        let fk = GpuFkPipeline::new(&ctx, &model_buf, &state);
        let mut encoder = ctx
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("ball offset fk conformance"),
            });
        fk.dispatch(&ctx, &model_buf, &state, &mut encoder);
        ctx.queue.submit([encoder.finish()]);

        // Verify xpos, xquat, jnt_xanchor, and cdof directly against CPU kinematics.
        let gpu_xpos = read_buffer::<[f32; 4]>(&ctx, &state.body_xpos, nbody);
        let gpu_xquat = read_buffer::<[f32; 4]>(&ctx, &state.body_xquat, nbody);
        for b in 0..nbody {
            for k in 0..3 {
                check(
                    &mut fails,
                    gpu_xpos[b][k],
                    data.xpos[3 * b + k] as f32,
                    TOL_KINEMATIC,
                    format!("[{}] xpos[{b}][{k}]", case.name),
                );
            }
            let cq = &data.xquat[4 * b..4 * b + 4];
            let cc = [cq[1], cq[2], cq[3], cq[0]];
            let sign = if gpu_xquat[b][3] * cc[3] as f32 >= 0.0 {
                1.0f32
            } else {
                -1.0
            };
            for k in 0..4 {
                check(
                    &mut fails,
                    gpu_xquat[b][k],
                    sign * cc[k] as f32,
                    TOL_KINEMATIC,
                    format!("[{}] xquat[{b}][{k}]", case.name),
                );
            }
        }

        let gpu_xanchor = read_buffer::<[f32; 4]>(&ctx, &state.jnt_xanchor, njnt);
        for j in 0..njnt {
            for k in 0..3 {
                check(
                    &mut fails,
                    gpu_xanchor[j][k],
                    data.xanchor[3 * j + k] as f32,
                    TOL_KINEMATIC,
                    format!("[{}] xanchor[{j}][{k}]", case.name),
                );
            }
        }

        let gpu_cdof = read_buffer::<[f32; 4]>(&ctx, &state.cdof, nv * 2);
        for dof in 0..nv {
            check_spatial(
                &mut fails,
                &gpu_cdof,
                dof * 2,
                &data.cdof[6 * dof..6 * dof + 6],
                TOL_KINEMATIC,
                case.name,
                "cdof",
                dof,
            );
        }

        // Discriminator: offset ball rotation must move the body origin away
        // from its unrotated body_pos (proving jnt_pos pivoting actually fired).
        let last_body = nbody - 1;
        let disp = ((data.xpos[3 * last_body] - model.body_pos[3 * last_body]).powi(2)
            + (data.xpos[3 * last_body + 1] - model.body_pos[3 * last_body + 1]).powi(2)
            + (data.xpos[3 * last_body + 2] - model.body_pos[3 * last_body + 2]).powi(2))
        .sqrt();
        assert!(
            disp > 1e-2,
            "[{}] offset ball pivot did not displace body origin (disp={disp:e})",
            case.name
        );
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU offset-ball FK conformance failed:\n  {}",
        fails.join("\n  ")
    );
}

/// Run one [`ConformanceCase`] through FK → CRBA → velocity-FK → RNE on the
/// GPU against [`mujoco::forward`] at its operating point, checking every
/// field in [`compare_env_fields`]; returns the CPU [`MjData`] and any
/// divergences.
fn case_against_cpu(ctx: &GpuContext, case: &ConformanceCase) -> (MjData, Failures) {
    let model = &case.model;
    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.copy_from_slice(&case.qvel);
    mujoco::forward(model, &mut data);
    let state = run_through_rne(ctx, model, &data);
    let mut fails = Failures::new();
    compare_env_fields(&mut fails, ctx, &state, &data, model, case.name, 0, 1);
    (data, fails)
}

/// A subtree lighter than `1e-10` computes its center of mass as the CPU does
/// (`mj_comPos`): scaled by the reciprocal of its mass, falling back to the
/// body's own center of mass only below `mjMINVAL`. The fixtures' chains of
/// `1e-12` and `1e-14` bodies place their subtree center of mass `0.25` or more
/// from the first body's (asserted), catching a premature threshold; the
/// `1e-16` chain lies below `mjMINVAL`, where both sides take the body's own
/// center of mass (asserted).
#[test]
fn gpu_light_subtree_com_matches_cpu() {
    let ctx = gpu_or_skip!();
    let mut fails = Failures::new();
    for (k, case) in light_subtree_cases().iter().enumerate() {
        let (data, case_fails) = case_against_cpu(&ctx, case);
        let com1 = Vector3::new(
            data.subtree_com[3],
            data.subtree_com[4],
            data.subtree_com[5],
        );
        let off = (com1 - body_xipos(&data, 1)).norm();
        if k < 2 {
            assert!(
                off > 0.25,
                "{}: its subtree's centre of mass is its first body's",
                case.name
            );
        } else {
            assert_eq!(
                off, 0.0,
                "{}: its subtree's centre of mass is not its first body's",
                case.name
            );
        }
        fails.extend(case_fails);
    }
    assert!(
        fails.is_empty(),
        "GPU↔CPU on light subtrees: {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// A simple body's two slides on one axis: each slide's row of `qM` is its
/// diagonal alone, matching CPU `mj_crb`, so the GPU mass matrix does not
/// couple them (the CPU off-diagonal is `0`, asserted; coupling would equal
/// the body's mass).
#[test]
fn gpu_simple_body_mass_matrix_matches_cpu() {
    let ctx = gpu_or_skip!();
    let case = two_slides_case();
    assert!(
        case.model.dof_simplenum.iter().all(|&n| n > 0),
        "the fixture's body is simple"
    );
    let (data, fails) = case_against_cpu(&ctx, &case);
    let qm = dense_mass_matrix(&case.model, &data);
    assert_eq!(qm[(0, 1)], 0.0, "the CPU couples the slides");
    assert!(
        fails.is_empty(),
        "GPU↔CPU on a simple body's two slides: {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// A simple DOF's diagonal in `qM` is the model's `dof_M0`, precomputed at
/// `qpos0` by [`mujoco::set_const`] with `dof_armature` included. With
/// `body_mass` (and `body_subtreemass`) doubled in place while `dof_M0` is
/// left untouched, both CPU and GPU keep the `dof_M0` diagonal rather than
/// recomputing from the mutated body mass.
#[test]
fn gpu_simple_dof_diagonal_is_dof_m0() {
    let ctx = gpu_or_skip!();
    let mut case = two_slides_case();
    let armature = 0.05;
    case.model.dof_armature.fill(armature);
    {
        let mut tmp = mujoco::make_data(&case.model);
        mujoco::set_const(&mut case.model, &mut tmp);
    }
    let made_with = case.model.body_mass[1];
    case.model.body_mass[1] *= 2.0;
    // Keep body_subtreemass synchronized with body_mass while leaving dof_M0
    // untouched to prove both CPU and GPU read dof_M0 for simple DOFs.
    case.model.body_subtreemass[0] = case.model.body_mass[1];
    case.model.body_subtreemass[1] = case.model.body_mass[1];

    let (data, fails) = case_against_cpu(&ctx, &case);
    let qm = dense_mass_matrix(&case.model, &data);
    for dof in 0..dim(case.model.nv) {
        assert_eq!(
            qm[(dof, dof)],
            case.model.dof_M0[dof],
            "the CPU's diagonal {dof} is dof_M0"
        );
        assert_eq!(
            case.model.dof_M0[dof],
            armature + made_with,
            "dof_M0 {dof} is the armature and the mass it was made with"
        );
    }
    assert!(
        fails.is_empty(),
        "GPU↔CPU on a simple body edited in place: {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// Each body's spatial quantities are expressed about its own tree's subtree
/// center of mass: on two trees, neither of whose subtree centers of mass is
/// the world's (asserted), using the world's point or the other tree's
/// diverges.
#[test]
fn gpu_two_trees_match_cpu() {
    let ctx = gpu_or_skip!();
    let case = two_trees_case();
    let (data, fails) = case_against_cpu(&ctx, &case);
    let model = &case.model;
    let mut roots: Vec<usize> = (1..dim(model.nbody))
        .map(|b| usize::try_from(model.body_rootid[b]).unwrap_or(0))
        .collect();
    roots.dedup();
    assert_eq!(roots.len(), 2, "two trees: {roots:?}");
    let com0 = Vector3::new(
        data.subtree_com[0],
        data.subtree_com[1],
        data.subtree_com[2],
    );
    for &root in &roots {
        let com_r = Vector3::new(
            data.subtree_com[3 * root],
            data.subtree_com[3 * root + 1],
            data.subtree_com[3 * root + 2],
        );
        assert!(
            (com_r - com0).norm() > 0.1,
            "tree {root}'s subtree centre of mass is the world's"
        );
    }
    assert!(
        fails.is_empty(),
        "GPU↔CPU on two trees: {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// A two-hinge chain whose joints carry armature, loaded from MJCF.
const ARMATURE_CHAIN: &str = r#"
<mujoco model="armature_chain">
  <worldbody>
    <body name="upper" pos="0 0 1">
      <joint name="shoulder" type="hinge" axis="0 1 0" armature="0.05"/>
      <inertial pos="0.15 0 0" mass="1.2" diaginertia="0.002 0.01 0.01"/>
      <body name="lower" pos="0.3 0 0">
        <joint name="elbow" type="hinge" axis="0 0 1" armature="0.02"/>
        <inertial pos="0.1 0.02 0" mass="0.7" diaginertia="0.001 0.004 0.004"/>
      </body>
    </body>
  </worldbody>
</mujoco>
"#;

/// A loaded model's armature counts once on the GPU, matching the CPU, which
/// adds `dof_armature` (MuJoCo's only armature field) to the mass matrix
/// diagonal (`mj_crb`).
#[test]
fn gpu_loaded_armature_counts_once() {
    let ctx = gpu_or_skip!();
    let model = sim_bridge::load_xml(ARMATURE_CHAIN).expect("the chain loads");
    assert!(
        model.dof_armature.iter().all(|&armature| armature > 0.0),
        "every dof carries armature"
    );
    let case = ConformanceCase {
        name: "armature_chain",
        model,
        qpos: vec![0.3, -0.4],
        qvel: vec![0.8, -0.5],
    };
    let (_, fails) = case_against_cpu(&ctx, &case);
    assert!(
        fails.is_empty(),
        "GPU↔CPU on a chain with armature: {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// Route a single case's new failures through the known-divergence allowlist.
///
/// - Allowlisted case: assert it still diverges (else the GPU was fixed and
///   the entry should be removed); its failures do not gate the suite.
/// - Otherwise: extend `fails` so any real divergence gates.
fn finish_case(fails: &mut Failures, case_fails: Vec<String>, name: &str) {
    match known_gpu_divergence(name) {
        Some(reason) => {
            assert!(
                !case_fails.is_empty(),
                "[{name}] is on the known-divergence allowlist ({reason}) but now MATCHES CPU"
            );
            eprintln!(
                "    EXPECTED-DIVERGENT ({} entries, {reason})",
                case_fails.len()
            );
        }
        None => {
            if case_fails.is_empty() {
                eprintln!("    passed");
            } else {
                eprintln!("    FAILED ({} divergences)", case_fails.len());
                fails.extend(case_fails);
            }
        }
    }
}

/// Compare GPU readback `qpos`/`qvel` against CPU [`MjData`] after a step.
/// Handles any joint mix in the damped fixtures: trailing unit quaternions
/// (detected when `nq == nv + 1`) are sign-aligned (`q ≡ −q`), while pure
/// hinge/slide chains are compared element-wise.
fn check_step_state(
    fails: &mut Failures,
    name: &str,
    step: usize,
    gpu_qpos: &[f32],
    gpu_qvel: &[f32],
    cpu: &MjData,
    nq: usize,
    nv: usize,
    tol: f32,
) {
    let has_quat = nq == nv + 1;
    for i in 0..nq {
        let (g, c) = if has_quat && i >= nq - 4 {
            let qw_idx = nq - 4;
            let sign = if gpu_qpos[qw_idx] * cpu.qpos[qw_idx] as f32 >= 0.0 {
                1.0
            } else {
                -1.0
            };
            (gpu_qpos[i], sign * cpu.qpos[i] as f32)
        } else {
            (gpu_qpos[i], cpu.qpos[i] as f32)
        };
        check(fails, g, c, tol, format!("[{name}] step{step} qpos[{i}]"));
    }
    for i in 0..nv {
        check(
            fails,
            gpu_qvel[i],
            cpu.qvel[i] as f32,
            tol,
            format!("[{name}] step{step} qvel[{i}]"),
        );
    }
}

/// One contact-free GPU substep on a persistent state buffer: FK → CRBA →
/// velocity-FK → RNE → smooth → eulerdamp `(M + h·D)` solve → integrate.
/// Mirrors the hand-rolled trajectory loop (no collision/constraint stage, so
/// it works for every joint type, unlike the free-joint-only orchestrator).
/// The eulerdamp solve writes `qacc` and reduces to `M⁻¹·qfrc_smooth` for an
/// undamped model.
fn gpu_substep(
    ctx: &GpuContext,
    model: &MjModel,
    model_buf: &GpuModelBuffers,
    state: &GpuStateBuffers,
    fk: &GpuFkPipeline,
    crba: &GpuCrbaPipeline,
    vel: &GpuVelocityFkPipeline,
    rne: &GpuRnePipeline,
    smooth: &GpuSmoothPipeline,
    eulerdamp: &GpuEulerdampPipeline,
    integrate: &GpuIntegratePipeline,
) {
    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("damped substep"),
        });
    fk.dispatch(ctx, model_buf, state, &mut encoder);
    crba.dispatch(ctx, model_buf, state, &mut encoder);
    vel.dispatch(ctx, model_buf, state, &mut encoder);
    rne.dispatch(ctx, model_buf, state, model, &mut encoder);
    smooth.dispatch(ctx, model_buf, state, model, &mut encoder);
    eulerdamp.dispatch(ctx, model_buf, model, &mut encoder);
    integrate.dispatch(ctx, model_buf, state, model, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
}

/// Damped-integration conformance: steps each fixture in
/// [`damped_conformance_matrix`] forward in lockstep on the GPU
/// ([`gpu_substep`] with [`GpuEulerdampPipeline`]) and CPU ([`mujoco::step`]),
/// comparing `qpos` and `qvel` at checkpoints `[1, 10]`.
#[test]
fn gpu_damped_integration_matches_cpu() {
    const N_STEPS: usize = 10;

    let ctx = gpu_or_skip!();
    let checkpoints = [1usize, N_STEPS];
    let mut fails: Failures = Vec::new();

    for case in &damped_conformance_matrix() {
        let ConformanceCase {
            name,
            model,
            qpos,
            qvel,
        } = case;
        let nq = dim(model.nq);
        let nv = dim(model.nv);

        assert!(
            model.dof_damping.iter().any(|&d| d > 0.0),
            "[{name}] fixture has no damping — vacuous eulerdamp test"
        );

        let mut data_cpu = mujoco::make_data(model);
        data_cpu.qpos.copy_from_slice(qpos);
        data_cpu.qvel.copy_from_slice(qvel);

        let model_buf = GpuModelBuffers::upload(&ctx, model);
        let state = GpuStateBuffers::new(&ctx, &model_buf, &data_cpu);
        let fk = GpuFkPipeline::new(&ctx, &model_buf, &state);
        let crba = GpuCrbaPipeline::new(&ctx, &model_buf, &state);
        let vel = GpuVelocityFkPipeline::new(&ctx, &model_buf, &state);
        let rne = GpuRnePipeline::new(&ctx, &model_buf, &state, model);
        let smooth = GpuSmoothPipeline::new(&ctx, &model_buf, &state);
        let eulerdamp = GpuEulerdampPipeline::new(&ctx, &model_buf, &state);
        let integrate = GpuIntegratePipeline::new(&ctx, &model_buf, &state);

        let before = fails.len();
        for step in 1..=N_STEPS {
            mujoco::step(model, &mut data_cpu);
            gpu_substep(
                &ctx, model, &model_buf, &state, &fk, &crba, &vel, &rne, &smooth, &eulerdamp,
                &integrate,
            );
            if checkpoints.contains(&step) {
                let gpu_qpos = read_buffer::<f32>(&ctx, &state.qpos, nq);
                let gpu_qvel = read_buffer::<f32>(&ctx, &state.qvel, nv);
                check_step_state(
                    &mut fails,
                    name,
                    step,
                    &gpu_qpos,
                    &gpu_qvel,
                    &data_cpu,
                    nq,
                    nv,
                    TOL_DYNAMIC,
                );
            }
        }
        let case_fails = fails.split_off(before);
        eprintln!("  damped[{name}] (nv={nv})");
        finish_case(&mut fails, case_fails, name);
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU damped-integration conformance found {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// Build a state distinct from `(qpos, qvel)` yet valid for every joint type
/// (keeping quaternions normalized). Advances `qpos` along `qvel` via
/// [`mujoco::support::integrate_pos`] over a fixed `dt = 0.3`, scales `qvel`
/// by `1.3`, and returns the [`mujoco::forward`]-evaluated [`MjData`].
fn perturbed_env(model: &MjModel, qpos: &[f64], qvel: &[f64]) -> MjData {
    let mut qpos1 = qpos.to_vec();
    mujoco::support::integrate_pos(model, &mut qpos1, qvel, 0.3);

    let mut d = mujoco::make_data(model);
    d.qpos.copy_from_slice(&qpos1);
    for (dst, &v) in d.qvel.iter_mut().zip(qvel) {
        *dst = v * 1.3;
    }
    mujoco::forward(model, &mut d);
    d
}

/// Batched (`n_env = 2`) forward conformance across
/// [`dynamics_conformance_matrix`]. For each non-tendon case, env 0 holds the
/// case state and env 1 holds a distinct perturbed state ([`perturbed_env`]).
/// Runs the full forward chain once over both environments and verifies each
/// env's readback slice against [`mujoco::forward`], guarded by a per-case
/// `qpos` discriminator so a dropped env stride cannot pass vacuously.
#[test]
fn gpu_batched_forward_matches_cpu() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();

    for case in dynamics_conformance_matrix() {
        if case.name == "spatial_tendon_spring" {
            continue;
        }
        let ConformanceCase {
            name,
            model,
            qpos,
            qvel,
        } = &case;

        let mut data0 = mujoco::make_data(model);
        data0.qpos.copy_from_slice(qpos);
        data0.qvel.copy_from_slice(qvel);
        mujoco::forward(model, &mut data0);
        let data1 = perturbed_env(model, qpos, qvel);

        let qpos_differ = (0..dim(model.nq)).any(|i| (data0.qpos[i] - data1.qpos[i]).abs() > 1e-3);
        assert!(
            qpos_differ,
            "[{name}] env 0 and env 1 have near-identical qpos — vacuous batched check"
        );

        let before = fails.len();
        let state = run_through_rne_batched(&ctx, model, &[&data0, &data1]);
        compare_env_fields(&mut fails, &ctx, &state, &data0, model, name, 0, 2);
        compare_env_fields(&mut fails, &ctx, &state, &data1, model, name, 1, 2);

        let case_fails = fails.split_off(before);
        eprintln!("  batched[{name}] (nv={}, nbody={})", model.nv, model.nbody);
        finish_case(&mut fails, case_fails, name);
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU batched forward conformance found {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// Build a two-body single-joint [`MjModel`] (`pendulum_basic` hinge or
/// `sho_1d` slide) with a nonzero `qpos0` matching MJCF `ref="30"` (hinge) or
/// `ref="0.3"` (slide).
fn ref_joint_model(slide: bool) -> MjModel {
    let mut model = if slide {
        sim_bridge::fixtures::sho_1d()
    } else {
        sim_bridge::fixtures::pendulum_basic()
    };
    assert_eq!(model.nbody, 2);
    model.qpos0[0] = if slide {
        0.3
    } else {
        std::f64::consts::FRAC_PI_6
    };
    model
}

/// Run GPU forward kinematics on `model` at `qpos0`, returning body 1's world
/// position and quaternion `(x, y, z, w)`.
fn gpu_pose_at_qpos0(ctx: &GpuContext, model: &MjModel) -> ([f32; 4], [f32; 4]) {
    let data = mujoco::make_data(model);
    assert_eq!(data.qpos.as_slice(), model.qpos0.as_slice());
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state = GpuStateBuffers::new(ctx, &model_buf, &data);
    let fk = GpuFkPipeline::new(ctx, &model_buf, &state);
    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("fk at qpos0"),
        });
    fk.dispatch(ctx, &model_buf, &state, &mut encoder);
    ctx.queue.submit([encoder.finish()]);
    let nbody = dim(model.nbody);
    let xpos = read_buffer::<[f32; 4]>(ctx, &state.body_xpos, nbody);
    let xquat = read_buffer::<[f32; 4]>(ctx, &state.body_xquat, nbody);
    (xpos[1], xquat[1])
}

/// A hinge whose `qpos0` is `30°` leaves its body at `body_quat` (identity)
/// when `qpos == qpos0`: the GPU FK shader rotates by `qpos - qpos0`,
/// matching MuJoCo's `mj_kinematics1`.
#[test]
fn gpu_fk_hinge_ref_is_identity_at_qpos0() {
    let ctx = gpu_or_skip!();
    let model = ref_joint_model(false);
    assert_eq!(&model.body_quat[4..8], &[1.0, 0.0, 0.0, 0.0]);
    let (_, xquat) = gpu_pose_at_qpos0(&ctx, &model);
    for (k, want) in [0.0, 0.0, 0.0, 1.0].into_iter().enumerate() {
        check_one(xquat[k], want, &format!("xquat[{k}]"));
    }
}

/// A slide whose `qpos0` is `0.3` leaves its body at `body_pos` when
/// `qpos == qpos0`: the GPU FK shader translates by `qpos - qpos0`, matching
/// MuJoCo's `mj_kinematics1`.
#[test]
fn gpu_fk_slide_ref_is_at_rest_at_qpos0() {
    let ctx = gpu_or_skip!();
    let model = ref_joint_model(true);
    let (xpos, _) = gpu_pose_at_qpos0(&ctx, &model);
    for k in 0..3 {
        check_one(xpos[k], model.body_pos[3 + k] as f32, &format!("xpos[{k}]"));
    }
}

fn check_one(gpu: f32, want: f32, what: &str) {
    assert!(
        (gpu - want).abs() < TOL_KINEMATIC,
        "{what}: GPU {gpu}, expected {want}"
    );
}
