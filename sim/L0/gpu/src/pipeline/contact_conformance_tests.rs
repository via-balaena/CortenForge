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

const SUITE: &str = "contact conformance suite";

macro_rules! gpu_or_skip {
    () => {
        match crate::test_support::gpu_context_or_skip(SUITE) {
            Some(ctx) => ctx,
            None => return,
        }
    };
}

const TOL_ASSEMBLY: f32 = 1e-3;
const TOL_ASSEMBLY_REL: f32 = 1e-3;
const TOL_SOLVE_REL: f32 = 1e-2;
const TOL_SOLVE_ABS: f32 = 1e-3;

type Failures = Vec<String>;

fn known_contact_divergence(case: &str, channel: &str) -> Option<&'static str> {
    let _ = (case, channel);
    None
}

fn check(fails: &mut Failures, gpu: f32, cpu: f32, tol: f32, what: String) {
    if !((gpu - cpu).abs() < tol) {
        fails.push(format!(
            "{what}: GPU={gpu:.6} CPU={cpu:.6} err={:.2e}",
            (gpu - cpu).abs()
        ));
    }
}

fn check_rel(fails: &mut Failures, gpu: f32, cpu: f32, what: String) {
    let tol = TOL_SOLVE_ABS + TOL_SOLVE_REL * gpu.abs().max(cpu.abs());
    check(fails, gpu, cpu, tol, what);
}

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

fn known_batched_contact_divergence(channel: &str, env: usize) -> Option<&'static str> {
    let _ = (channel, env);
    None
}

fn perturbed_contact_case(case: &ContactConformanceCase) -> ContactConformanceCase {
    let mut c = case.clone();
    c.qpos[2] -= 0.01;
    for v in &mut c.qvel {
        *v *= 1.3;
    }
    c
}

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

const ROLLOUT_STEPS: usize = 200;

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

fn max_abs_diff(gpu: &[f32], cpu: &[f64]) -> f64 {
    gpu.iter()
        .zip(cpu.iter())
        .map(|(&g, &c)| f64::from((g - c as f32).abs()))
        .fold(0.0, max_or_nan)
}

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
