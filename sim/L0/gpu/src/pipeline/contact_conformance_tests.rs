//! GPU↔CPU contact/constraint conformance harness (`n_env = 1` and batched `n_env = 2`).
//!
//! Feeds both engines an identical analytic contact set (via
//! [`sim_bridge::conformance::contact_constraint_oracle`]) so collision-layer
//! differences (per-cell SDF vs analytic contacts) cannot confound constraint
//! assembly (`assemble.wgsl`), Newton solve (`newton_solve.wgsl`), force mapping
//! (`map_forces.wgsl`), or multi-step rollout accumulation.

#![cfg(test)]
#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::panic,
    clippy::cast_possible_truncation,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::float_cmp,
    clippy::doc_markdown,
    clippy::too_many_lines,
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::needless_pass_by_value,
    // `!(diff < tol)` is intentional: it treats NaN as a failure (unlike `>=`).
    clippy::neg_cmp_op_on_partial_ord
)]

#[cfg(test)]
const _: () = ();

use mujoco::{MjData, MjModel};
use sim_bridge::conformance::{
    ConstraintOracle, ContactConformanceCase, ContactSpec, RolloutStep, contact_conformance_matrix,
    contact_constraint_oracle, contact_damped_case, contact_lever_arm_case, contact_rollout_oracle,
    contact_tiny_facet_case,
};
use sim_bridge::{dim, efc_jacobian_row, max_abs_or_nan, max_or_nan};

use super::constraint::GpuConstraintPipeline;
use super::crba::GpuCrbaPipeline;
use super::eulerdamp::GpuEulerdampPipeline;
use super::fk::GpuFkPipeline;
use super::integrate::GpuIntegratePipeline;
use super::model_buffers::GpuModelBuffers;
use super::rne::GpuRnePipeline;
use super::smooth::GpuSmoothPipeline;
use super::state_buffers::GpuStateBuffers;
use super::types::{MAX_CONSTRAINTS, MAX_PIPELINE_CONTACTS, PipelineContact};
use super::velocity_fk::GpuVelocityFkPipeline;
use crate::context::GpuContext;
use crate::submit::read_buffer;

/// Name used in this file's skip line.
const SUITE: &str = "contact conformance suite";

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

/// Assembly-channel absolute floor (`efc_d`, `efc_aref`): tight, `f32`-vs-`f64` only.
const TOL_ASSEMBLY: f32 = 1e-3;
/// Assembly-channel relative term, for headroom on larger `efc_aref` magnitudes.
const TOL_ASSEMBLY_REL: f32 = 1e-3;
/// Solve-channel relative tolerance (`qacc`, `qfrc_constraint`): looser to
/// absorb the `f32` GPU Cholesky / iterative solve vs the `f64` CPU solver.
const TOL_SOLVE_REL: f32 = 1e-2;
/// Solve-channel absolute floor so near-zero DOFs do not trip the relative test.
const TOL_SOLVE_ABS: f32 = 1e-3;

type Failures = Vec<String>;

/// Allowlist of `(case, channel)` pairs with a known GPU↔CPU divergence,
/// returning the reason.
///
/// Currently empty: the contact-constraint path (assembly and Newton solve)
/// conforms across `condim = 1/3/4`. Self-validating in [`finish_channel`]:
/// an allowlisted pair that matches CPU fails the test so stale entries cannot
/// mask a fix.
fn known_contact_divergence(case: &str, channel: &str) -> Option<&'static str> {
    let _ = (case, channel);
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

/// Relative-or-absolute check for solver outputs (forces span ~`m·g`).
fn check_rel(fails: &mut Failures, gpu: f32, cpu: f32, what: String) {
    let tol = TOL_SOLVE_ABS + TOL_SOLVE_REL * gpu.abs().max(cpu.abs());
    check(fails, gpu, cpu, tol, what);
}

/// Sorted-multiset compare of a per-row assembly vector (row-order-independent).
fn check_multiset(fails: &mut Failures, gpu: &[f32], cpu: &[f64], case: &str, field: &str) {
    if gpu.len() != cpu.len() {
        fails.push(format!(
            "[{case}] {field}: row count GPU={} CPU={}",
            gpu.len(),
            cpu.len()
        ));
        return;
    }
    let mut g: Vec<f32> = gpu.to_vec();
    let mut c: Vec<f32> = cpu.iter().map(|&v| v as f32).collect();
    g.sort_by(f32::total_cmp);
    c.sort_by(f32::total_cmp);
    for (i, (&gi, &ci)) in g.iter().zip(c.iter()).enumerate() {
        let tol = TOL_ASSEMBLY + TOL_ASSEMBLY_REL * gi.abs().max(ci.abs());
        check(fails, gi, ci, tol, format!("[{case}] {field}[sorted {i}]"));
    }
}

/// Build the GPU [`PipelineContact`] array from the CPU oracle's
/// [`ContactSpec`] slice so both engines solve the identical contact set.
fn gpu_contacts(contacts: &[ContactSpec]) -> Vec<PipelineContact> {
    contacts
        .iter()
        .map(|c| PipelineContact {
            point: [c.pos[0] as f32, c.pos[1] as f32, c.pos[2] as f32],
            depth: c.depth as f32,
            normal: [c.normal[0] as f32, c.normal[1] as f32, c.normal[2] as f32],
            geom1: c.geom1 as u32,
            friction: [c.mu as f32, c.mu_torsion as f32, 0.0],
            geom2: c.geom2 as u32,
        })
        .collect()
}

/// Run FK → CRBA → velocity-FK → RNE → smooth → constraint on the GPU over the
/// injected contact set (skipping collision), returning the populated state
/// buffers.
fn run_constraint_stage(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
    contacts: &[PipelineContact],
) -> GpuStateBuffers {
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);

    ctx.queue
        .write_buffer(&state_buf.contact_buffer, 0, bytemuck::cast_slice(contacts));
    let count = contacts.len() as u32;
    ctx.queue
        .write_buffer(&state_buf.contact_count, 0, bytemuck::bytes_of(&count));

    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);
    let smooth = GpuSmoothPipeline::new(ctx, &model_buf, &state_buf);
    let constraint = GpuConstraintPipeline::new(ctx, &model_buf, &state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("contact conformance fk..constraint"),
        });
    fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    smooth.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    constraint.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);
    state_buf
}

/// Route one channel's failures through its resolved known-divergence verdict
/// (`known` is `Some(reason)` if this `(case/env, channel)` is allowlisted).
/// Shared by the single-env and batched sweeps; `env` labels diagnostic output.
fn finish_channel(
    fails: &mut Failures,
    channel_fails: Vec<String>,
    case: &str,
    env: usize,
    channel: &str,
    known: Option<&str>,
) {
    match known {
        Some(reason) => {
            assert!(
                !channel_fails.is_empty(),
                "[{case} env{env}] channel `{channel}` is on the known-divergence allowlist ({reason}) but now MATCHES CPU"
            );
            eprintln!(
                "    env{env} {channel}: EXPECTED-DIVERGENT ({} entries, {reason})",
                channel_fails.len()
            );
        }
        None => {
            if channel_fails.is_empty() {
                eprintln!("    env{env} {channel}: passed");
            } else {
                eprintln!(
                    "    env{env} {channel}: FAILED ({} divergences)",
                    channel_fails.len()
                );
                fails.extend(channel_fails);
            }
        }
    }
}

/// Compare one environment's constraint outputs across all five channels
/// (`n_rows`, `efc_d`, `efc_aref`, `qacc`, `qfrc_constraint`) against its CPU
/// [`ConstraintOracle`], routing each channel through `allow`.
///
/// Per-env buffers are indexed by element stride `env` (`efc_*` stride
/// `MAX_CONSTRAINTS`, `qacc`/`qfrc_constraint` stride `nv`, `constraint_count`
/// one atomic per env). At `env = 0` every window starts at offset `0`.
fn compare_constraint_env(
    fails: &mut Failures,
    ctx: &GpuContext,
    state: &GpuStateBuffers,
    oracle: &ConstraintOracle,
    nv: usize,
    case: &str,
    env: usize,
    allow: impl Fn(&str) -> Option<&'static str>,
) {
    let max_c = MAX_CONSTRAINTS as usize;

    let counts = read_buffer::<u32>(ctx, &state.constraint_count, env + 1);
    let gpu_rows = counts[env] as usize;
    let mut row_fails = Failures::new();
    check(
        &mut row_fails,
        gpu_rows as f32,
        oracle.n_rows as f32,
        0.5,
        format!("[{case} env{env}] constraint row count"),
    );
    finish_channel(fails, row_fails, case, env, "n_rows", allow("n_rows"));

    let mut asm_fails = Failures::new();
    if gpu_rows == oracle.n_rows {
        let base = env * max_c;
        let efc_d_all = read_buffer::<f32>(ctx, &state.efc_d, base + gpu_rows);
        let efc_aref_all = read_buffer::<f32>(ctx, &state.efc_aref, base + gpu_rows);
        check_multiset(
            &mut asm_fails,
            &efc_d_all[base..],
            &oracle.efc_d,
            case,
            "efc_d",
        );
        check_multiset(
            &mut asm_fails,
            &efc_aref_all[base..],
            &oracle.efc_aref,
            case,
            "efc_aref",
        );
    }
    let (d_fails, aref_fails): (Vec<_>, Vec<_>) =
        asm_fails.into_iter().partition(|f| f.contains("efc_d"));
    finish_channel(fails, d_fails, case, env, "efc_d", allow("efc_d"));
    finish_channel(fails, aref_fails, case, env, "efc_aref", allow("efc_aref"));

    let qacc_all = read_buffer::<f32>(ctx, &state.qacc, (env + 1) * nv);
    let qfrc_all = read_buffer::<f32>(ctx, &state.qfrc_constraint, (env + 1) * nv);
    let gpu_qacc = &qacc_all[env * nv..];
    let gpu_qfrc = &qfrc_all[env * nv..];

    assert!(
        max_abs_or_nan(&oracle.qfrc_constraint) > 1e-6,
        "[{case} env{env}] CPU oracle qfrc_constraint is all-zero — vacuous fixture"
    );

    let mut qacc_fails = Failures::new();
    for d in 0..nv {
        check_rel(
            &mut qacc_fails,
            gpu_qacc[d],
            oracle.qacc[d] as f32,
            format!("[{case} env{env}] qacc[{d}]"),
        );
    }
    finish_channel(fails, qacc_fails, case, env, "qacc", allow("qacc"));

    let mut qfrc_fails = Failures::new();
    for d in 0..nv {
        check_rel(
            &mut qfrc_fails,
            gpu_qfrc[d],
            oracle.qfrc_constraint[d] as f32,
            format!("[{case} env{env}] qfrc_constraint[{d}]"),
        );
    }
    finish_channel(
        fails,
        qfrc_fails,
        case,
        env,
        "qfrc_constraint",
        allow("qfrc_constraint"),
    );
}

/// Single-env contact/constraint conformance sweep. For each injected-contact
/// fixture in [`contact_conformance_matrix`], runs the GPU constraint stage
/// and compares assembly and solve outputs against
/// [`contact_constraint_oracle`], routing each channel through
/// [`known_contact_divergence`].
#[test]
fn gpu_constraint_matches_cpu_on_injected_contacts() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();

    for case in contact_conformance_matrix() {
        let oracle: ConstraintOracle = contact_constraint_oracle(&case);
        let model = &case.model;
        let nv = dim(model.nv);

        let mut data = mujoco::make_data(model);
        data.qpos.copy_from_slice(&case.qpos);
        data.qvel.copy_from_slice(&case.qvel);
        mujoco::forward(model, &mut data);

        let contacts = gpu_contacts(&oracle.contacts);
        let state = run_constraint_stage(&ctx, model, &data, &contacts);

        eprintln!("  contact[{}] (nv={nv}, rows={})", case.name, oracle.n_rows);
        compare_constraint_env(&mut fails, &ctx, &state, &oracle, nv, case.name, 0, |ch| {
            known_contact_divergence(case.name, ch)
        });
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU contact conformance found {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// A contact whose lever arm from the body's origin lies within `1e-6` of its
/// length along the normal: the GPU's Jacobian row preserves the exact arm,
/// matching CPU `mj_jac` / `mj_contactJacobian` entry by entry within
/// `1e-8 + 1e-6 * |CPU|`. The fixture's arm is `2e-6` off the normal, so the
/// `y`-rotation entry is nonzero (asserted), catching any arm projection onto
/// the normal.
#[test]
fn gpu_contact_lever_arm_matches_cpu() {
    let ctx = gpu_or_skip!();
    let case = contact_lever_arm_case();
    let model = &case.model;
    let nv = dim(model.nv);
    let oracle = contact_constraint_oracle(&case);

    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.copy_from_slice(&case.qvel);
    mujoco::forward(model, &mut data);
    assert_eq!(data.nefc, 1, "condim 1 makes one row");
    let cpu = efc_jacobian_row(model, &data, 0);
    assert!(
        cpu[4].abs() > 1e-6,
        "the fixture's arm is on the normal: {cpu:?}"
    );

    let state = run_constraint_stage(&ctx, model, &data, &gpu_contacts(&oracle.contacts));
    let gpu = read_buffer::<f32>(&ctx, &state.efc_j, nv);
    let mut fails = Failures::new();
    for k in 0..nv {
        let (g, c) = (gpu[k], cpu[k] as f32);
        if !((g - c).abs() < 1e-8 + 1e-6 * c.abs()) {
            fails.push(format!("efc_J[0][{k}]: GPU {g:e} CPU {c:e}"));
        }
    }
    assert!(
        fails.is_empty(),
        "GPU↔CPU contact Jacobian with an arm near the normal:\n  {}",
        fails.join("\n  ")
    );
}

/// A pyramidal contact whose facet `R` falls below `mjMINVAL` on CPU (around
/// `5e-17`, `efc_d` around `1.9e16`): the GPU floors each row's `R` at `1e-15`
/// (`efc_d == 1e15`, asserted) so its `f32` Newton solve still matches CPU
/// `qacc`. Two channels are allowlisted as expected-divergent (and fail the
/// test if they match):
/// - `efc_d`: reflects the GPU's `1e-15` floor on `R`.
/// - `qfrc_constraint`: reflects `f32` `jar` quantization at the `1e-15` `R`
///   floor (`-D * jar` in `newton_solve.wgsl`).
#[test]
fn gpu_tiny_pyramidal_facet_keeps_its_r_floor() {
    let ctx = gpu_or_skip!();
    let case = contact_tiny_facet_case();
    let model = &case.model;
    let nv = dim(model.nv);
    let oracle = contact_constraint_oracle(&case);

    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.copy_from_slice(&case.qvel);
    mujoco::forward(model, &mut data);

    let state = run_constraint_stage(&ctx, model, &data, &gpu_contacts(&oracle.contacts));
    let mut fails = Failures::new();
    compare_constraint_env(
        &mut fails,
        &ctx,
        &state,
        &oracle,
        nv,
        case.name,
        0,
        |ch| match ch {
            "efc_d" => Some("the GPU keeps a facet's R at 1e-15 or more"),
            "qfrc_constraint" => Some("f32 jar quantization at the 1e-15 R floor"),
            _ => None,
        },
    );
    assert!(
        fails.is_empty(),
        "GPU↔CPU pyramidal contact with facet R below mjMINVAL:\n  {}",
        fails.join("\n  ")
    );
    for (i, d) in read_buffer::<f32>(&ctx, &state.efc_d, oracle.n_rows)
        .iter()
        .enumerate()
    {
        assert!(
            (d - 1e15).abs() <= 1e-6 * 1e15,
            "facet {i}'s efc_d {d:e}, expected 1e15 floor"
        );
    }
}

/// Self-validating allowlist for the batched constraint sweep, keyed by
/// `(channel, env)`.
///
/// Currently empty: the full constraint stage (assembly, Newton solve, and
/// force mapping) is env-strided and conforms on every channel. Like
/// [`known_contact_divergence`], an allowlisted `(channel, env)` that matches
/// CPU fails the test.
fn known_batched_contact_divergence(channel: &str, env: usize) -> Option<&'static str> {
    let _ = (channel, env);
    None
}

/// Build env 1 from `case`: pushed `1 cm` deeper into the plane and with
/// `qvel` scaled by `1.3`, so penetration (`efc_d`), reference acceleration
/// (`efc_aref`), and solve outputs (`qacc`, `qfrc_constraint`) all differ from
/// env 0. Keeps the sphere center above the plane (`z > 0`) so contact count
/// is unchanged and Newton converges.
fn perturbed_contact_case(case: &ContactConformanceCase) -> ContactConformanceCase {
    let mut c = case.clone();
    c.qpos[2] -= 0.01;
    for v in &mut c.qvel {
        *v *= 1.3;
    }
    c
}

/// Run FK → CRBA → velocity-FK → RNE → smooth → constraint on the GPU over
/// `per_env.len()` environments, writing each env's injected contact set at
/// its per-env stride (`k * MAX_PIPELINE_CONTACTS` in `contact_buffer`,
/// `contact_count[k]`) and skipping collision.
fn run_constraint_stage_batched(
    ctx: &GpuContext,
    model: &MjModel,
    per_env: &[(MjData, Vec<PipelineContact>)],
) -> GpuStateBuffers {
    let n_env = per_env.len() as u32;
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let datas: Vec<&MjData> = per_env.iter().map(|(d, _)| d).collect();
    let state_buf =
        GpuStateBuffers::new_batched(ctx, &model_buf, n_env, &datas, MAX_PIPELINE_CONTACTS);

    let stride_bytes =
        u64::from(MAX_PIPELINE_CONTACTS) * std::mem::size_of::<PipelineContact>() as u64;
    for (k, (_, contacts)) in per_env.iter().enumerate() {
        ctx.queue.write_buffer(
            &state_buf.contact_buffer,
            k as u64 * stride_bytes,
            bytemuck::cast_slice(contacts),
        );
        let count = contacts.len() as u32;
        ctx.queue.write_buffer(
            &state_buf.contact_count,
            k as u64 * 4,
            bytemuck::bytes_of(&count),
        );
    }

    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);
    let smooth = GpuSmoothPipeline::new(ctx, &model_buf, &state_buf);
    let constraint = GpuConstraintPipeline::new(ctx, &model_buf, &state_buf, model);

    let mut encoder = ctx
        .device
        .create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("batched contact conformance fk..constraint"),
        });
    fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
    rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    smooth.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
    constraint.encode(&mut encoder, &state_buf);
    ctx.queue.submit([encoder.finish()]);
    state_buf
}

/// Batched (`n_env = 2`) injected-contact constraint conformance. Both envs
/// must conform on every channel against their respective CPU oracles: env 0
/// exercises offset `0`, and env 1 exercises a distinct perturbed state
/// ([`perturbed_contact_case`]) at non-zero env stride, guarded by a `qacc`
/// discriminator so a dropped env stride cannot pass vacuously.
#[test]
fn gpu_batched_constraint_matches_cpu() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();

    for case in contact_conformance_matrix() {
        let model = &case.model;
        let nv = dim(model.nv);

        let oracle0 = contact_constraint_oracle(&case);
        let case1 = perturbed_contact_case(&case);
        let oracle1 = contact_constraint_oracle(&case1);

        let differ = oracle0
            .qacc
            .iter()
            .zip(&oracle1.qacc)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, max_or_nan)
            > 1e-4;
        assert!(
            differ,
            "[{}] env 0 and env 1 oracles are near-identical",
            case.name
        );

        let mut data0 = mujoco::make_data(model);
        data0.qpos.copy_from_slice(&case.qpos);
        data0.qvel.copy_from_slice(&case.qvel);
        mujoco::forward(model, &mut data0);

        let mut data1 = mujoco::make_data(model);
        data1.qpos.copy_from_slice(&case1.qpos);
        data1.qvel.copy_from_slice(&case1.qvel);
        mujoco::forward(model, &mut data1);

        let c0 = gpu_contacts(&oracle0.contacts);
        let c1 = gpu_contacts(&oracle1.contacts);
        let state = run_constraint_stage_batched(&ctx, model, &[(data0, c0), (data1, c1)]);

        eprintln!("  batched contact[{}] (nv={nv})", case.name);
        compare_constraint_env(&mut fails, &ctx, &state, &oracle0, nv, case.name, 0, |ch| {
            known_batched_contact_divergence(ch, 0)
        });
        compare_constraint_env(&mut fails, &ctx, &state, &oracle1, nv, case.name, 1, |ch| {
            known_batched_contact_divergence(ch, 1)
        });
    }

    assert!(
        fails.is_empty(),
        "GPU↔CPU batched contact conformance found {} divergence(s):\n  {}",
        fails.len(),
        fails.join("\n  ")
    );
}

/// Number of frozen-contact rollout steps: long enough for super-linear drift
/// to surface while keeping per-step readbacks fast.
const ROLLOUT_STEPS: usize = 200;

/// Run a frozen-contact resting rollout on the GPU: build buffers and
/// pipelines once, then for each step clear per-step accumulators, inject the
/// frozen contacts, run FK → CRBA → velocity-FK → RNE → smooth → constraint →
/// (optional eulerdamp when `dof_damping > 0`) → integrate, and read back
/// `(qpos, qvel)`.
///
/// GPU state persists across steps in the same buffers (independent of CPU) so
/// multi-step drift accumulates and can be measured.
fn run_rollout(
    ctx: &GpuContext,
    model: &MjModel,
    data: &MjData,
    contacts: &[PipelineContact],
    nsteps: usize,
) -> Vec<(Vec<f32>, Vec<f32>)> {
    let nq = dim(model.nq);
    let nv = dim(model.nv);
    let model_buf = GpuModelBuffers::upload(ctx, model);
    let state_buf = GpuStateBuffers::new(ctx, &model_buf, data);

    let fk = GpuFkPipeline::new(ctx, &model_buf, &state_buf);
    let crba = GpuCrbaPipeline::new(ctx, &model_buf, &state_buf);
    let vel = GpuVelocityFkPipeline::new(ctx, &model_buf, &state_buf);
    let rne = GpuRnePipeline::new(ctx, &model_buf, &state_buf, model);
    let smooth = GpuSmoothPipeline::new(ctx, &model_buf, &state_buf);
    let constraint = GpuConstraintPipeline::new(ctx, &model_buf, &state_buf, model);
    let eulerdamp = GpuEulerdampPipeline::new(ctx, &model_buf, &state_buf);
    let integrate = GpuIntegratePipeline::new(ctx, &model_buf, &state_buf);

    let has_damping = model.dof_damping.iter().any(|&d| d > 0.0);

    let count = contacts.len() as u32;
    let mut traj = Vec::with_capacity(nsteps);

    for _ in 0..nsteps {
        let mut encoder = ctx
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("rollout substep"),
            });

        encoder.clear_buffer(&state_buf.body_cfrc, 0, None);
        encoder.clear_buffer(&state_buf.qfrc_bias, 0, None);
        if nv > 0 {
            let nv_sq_bytes = (nv as u64) * (nv as u64) * 4;
            encoder.clear_buffer(&state_buf.qm, 0, Some(nv_sq_bytes));
            encoder.clear_buffer(&state_buf.qfrc_applied, 0, None);
            encoder.clear_buffer(&state_buf.qfrc_actuator, 0, None);
            encoder.clear_buffer(&state_buf.qfrc_passive, 0, None);
        }

        ctx.queue
            .write_buffer(&state_buf.contact_buffer, 0, bytemuck::cast_slice(contacts));
        ctx.queue
            .write_buffer(&state_buf.contact_count, 0, bytemuck::bytes_of(&count));

        fk.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
        crba.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
        vel.dispatch(ctx, &model_buf, &state_buf, &mut encoder);
        rne.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
        smooth.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
        constraint.encode(&mut encoder, &state_buf);
        if has_damping {
            eulerdamp.dispatch(ctx, &model_buf, model, &mut encoder);
        }
        integrate.dispatch(ctx, &model_buf, &state_buf, model, &mut encoder);
        ctx.queue.submit([encoder.finish()]);

        traj.push((
            read_buffer::<f32>(ctx, &state_buf.qpos, nq),
            read_buffer::<f32>(ctx, &state_buf.qvel, nv),
        ));
    }

    traj
}

/// Largest absolute element-wise difference between a GPU `f32` slice and the
/// CPU `f64` reference (`NaN`-propagating via [`max_or_nan`]).
fn max_abs_diff(gpu: &[f32], cpu: &[f64]) -> f64 {
    gpu.iter()
        .zip(cpu.iter())
        .map(|(&g, &c)| f64::from((g - c as f32).abs()))
        .fold(0.0, max_or_nan)
}

/// Run a frozen-contact resting rollout for `case` on both GPU and CPU and
/// record any per-step `(qpos, qvel)` drift exceeding the linear budget
/// `BASE_TOL + DRIFT_PER_STEP * step` into `fails`.
///
/// Shared by the undamped matrix sweep and the damped single-case test
/// ([`run_rollout`] dispatches the eulerdamp stage whenever `dof_damping > 0`).
/// Asserts that CPU contact forces stay engaged on every step so the rollout
/// cannot degenerate to free flight.
fn check_rollout_case(ctx: &GpuContext, case: &ContactConformanceCase, fails: &mut Failures) {
    const BASE_TOL: f32 = 1e-4;
    const DRIFT_PER_STEP: f32 = 5e-7;

    let (frozen, cpu_steps): (Vec<ContactSpec>, Vec<RolloutStep>) =
        contact_rollout_oracle(case, ROLLOUT_STEPS);
    let model = &case.model;

    let mut data = mujoco::make_data(model);
    data.qpos.copy_from_slice(&case.qpos);
    data.qvel.fill(0.0);

    let contacts = gpu_contacts(&frozen);
    let traj = run_rollout(ctx, model, &data, &contacts, ROLLOUT_STEPS);

    let engaged = cpu_steps
        .iter()
        .all(|s| max_abs_or_nan(&s.qfrc_constraint) > 1e-6);
    assert!(
        engaged,
        "[{}] CPU rollout disengaged from contact — vacuous fixture",
        case.name
    );

    let mut max_seen = 0.0_f64;
    for (step, (gpu, cpu)) in traj.iter().zip(cpu_steps.iter()).enumerate() {
        let (gpu_qpos, gpu_qvel) = gpu;
        let dq = max_abs_diff(gpu_qpos, &cpu.qpos);
        let dv = max_abs_diff(gpu_qvel, &cpu.qvel);
        let drift = max_or_nan(dq, dv);
        max_seen = max_or_nan(max_seen, drift);

        let budget = BASE_TOL + DRIFT_PER_STEP * step as f32;
        if !(drift < f64::from(budget)) {
            fails.push(format!(
                "[{}] step {step}: drift {drift:.3e} ≥ budget {budget:.3e} (dqpos={dq:.3e}, dqvel={dv:.3e})",
                case.name
            ));
        }
    }
    eprintln!(
        "  rollout[{}]: {ROLLOUT_STEPS} steps, max drift {max_seen:.3e}",
        case.name
    );
}

/// GPU↔CPU multi-step trajectory conformance over a frozen-contact resting
/// rollout for every fixture in [`contact_conformance_matrix`]. Each step's
/// `(qpos, qvel)` divergence must stay within the linear drift budget;
/// super-linear growth flags an integrator or solver bug rather than benign
/// `f32`-vs-`f64` rounding accumulation.
#[test]
fn gpu_cpu_multistep_rollout_matches() {
    let ctx = gpu_or_skip!();
    let mut fails: Failures = Vec::new();
    for case in contact_conformance_matrix() {
        check_rollout_case(&ctx, &case, &mut fails);
    }
    assert!(
        fails.is_empty(),
        "GPU↔CPU multi-step rollout exceeded drift budget:\n  {}",
        fails.join("\n  ")
    );
}

/// GPU↔CPU multi-step conformance with implicit joint damping. Uses the same
/// frozen-contact resting rollout on [`contact_damped_case`], whose free DOFs
/// carry nonzero `dof_damping`, exercising [`GpuEulerdampPipeline`] and its
/// contact-coupled RHS (`qfrc_smooth - D·qvel + qfrc_constraint`) solved
/// against `(M + h·D)`.
#[test]
fn gpu_cpu_damped_rollout_matches() {
    let ctx = gpu_or_skip!();
    let case = contact_damped_case();
    assert!(
        case.model.dof_damping.iter().any(|&d| d > 0.0),
        "damped rollout fixture carries no dof_damping"
    );
    let mut fails: Failures = Vec::new();
    check_rollout_case(&ctx, &case, &mut fails);
    assert!(
        fails.is_empty(),
        "GPU↔CPU damped rollout exceeded drift budget:\n  {}",
        fails.join("\n  ")
    );
}
