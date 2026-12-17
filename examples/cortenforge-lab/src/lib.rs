//! CortenForge Lab — unified interactive Bevy tutorial and physics/design sandbox.
//!
//! Organizes 15 interactive lessons across 5 chapters covering every CortenForge
//! domain:
//!
//! 1. **Rigid Mechanics** — pendulum energy conservation, chaotic double pendulums,
//!    and elastic joint limits.
//! 2. **Contact & SDF** — inclined-plane Coulomb friction, `solref` bounce impedance,
//!    and concave SDF-native collision compiled directly from `cf-design`.
//! 3. **Tendons & Muscles** — spatial cylinder wrapping, live PD servo control,
//!    and opposing Hill-type antagonist muscles.
//! 4. **Soft & Coupled** — Neo-Hookean tetrahedral FEM drops, compressive analytic
//!    bounds, and two-way rigid–soft articulated impact.
//! 5. **Design -> Print** — live procedural CSG sculpting, print-in-place tendon
//!    finger mechanism, and the 5-stage gripper Design -> Lattice -> Print pipeline.

pub mod catalog;
pub mod levels;
pub mod state;
pub mod ui;
pub mod viewport;

use bevy::prelude::*;
use bevy_egui::EguiPrimaryContextPass;
use cf_bevy_common::camera::{orbit_camera_input, update_orbit_camera};

use crate::catalog::LabProgress;
use crate::state::{EguiPointerCaptured, LabState};
use crate::ui::lab_ui;
use crate::viewport::{
    advance_and_sync, draw_lab_trails, draw_level_gizmos, handle_hotkeys, orbit_camera_should_run,
    rebuild_scene_if_dirty, sample_lab_trails, setup_viewport, sync_muscle_overlays,
    track_egui_pointer,
};

/// Bevy plugin wiring all CortenForge Lab resources, UI panels, viewport sync, and gizmos.
pub struct LabPlugin;

impl Plugin for LabPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(ClearColor(Color::srgb(0.11, 0.12, 0.15)))
            .init_resource::<LabState>()
            .init_resource::<LabProgress>()
            .init_resource::<EguiPointerCaptured>()
            .add_systems(Startup, setup_viewport)
            .add_systems(EguiPrimaryContextPass, lab_ui)
            .add_systems(
                Update,
                (
                    track_egui_pointer,
                    handle_hotkeys,
                    orbit_camera_input.run_if(orbit_camera_should_run),
                    update_orbit_camera,
                    rebuild_scene_if_dirty,
                    advance_and_sync,
                    sync_muscle_overlays,
                    draw_level_gizmos,
                )
                    .chain(),
            )
            .add_systems(PostUpdate, (sample_lab_trails, draw_lab_trails).chain());
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use crate::catalog::{ChapterId, LabProgress, LevelId};
    use crate::levels::{
        ChallengeStatus, LevelRuntime, ParamMap, build_level, evaluate_level, evaluate_rigid_level,
        step_rigid_level,
    };

    #[test]
    fn headless_bevy_app_ticks_lab_plugin_without_panicking() {
        use std::time::Duration;

        use bevy::gizmos::config::GizmoConfigStore;
        use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll};
        use bevy::prelude::*;
        use bevy::time::TimeUpdateStrategy;
        use bevy_egui::EguiUserTextures;

        let mut app = App::new();
        app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_millis(
            250,
        )))
        .add_plugins((MinimalPlugins, AssetPlugin::default()))
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .init_asset::<GizmoAsset>()
        .init_resource::<ButtonInput<KeyCode>>()
        .init_resource::<ButtonInput<MouseButton>>()
        .init_resource::<AccumulatedMouseMotion>()
        .init_resource::<AccumulatedMouseScroll>()
        .init_resource::<GizmoConfigStore>()
        .init_gizmo_group::<DefaultGizmoConfigGroup>()
        .init_resource::<EguiUserTextures>()
        .add_plugins(crate::LabPlugin);

        // Tick across all runtime & overlay paths (rigid + multi-point trails,
        // wrap tendon, Hill muscles, soft plates animation, coupled striker,
        // and Stress-stage design force arrows) through Startup + Update + PostUpdate.
        for level in [
            LevelId::PendulumEnergy,
            LevelId::SpatialTendonWrap,
            LevelId::AntagonistMuscles,
            LevelId::CompressiveBlock,
            LevelId::CoupledImpact,
            LevelId::FullPipeline,
        ] {
            {
                let mut state = app.world_mut().resource_mut::<crate::state::LabState>();
                state.select_level(level);
                if level == LevelId::FullPipeline {
                    state.params.set("stage", 2.0);
                    state.draft_params.set("stage", 2.0);
                }
            }
            for _ in 0..6 {
                app.update();
            }
            let state = app.world().resource::<crate::state::LabState>();
            assert!(
                state.runtime.is_some() && state.error.is_none(),
                "level {level:?} failed to build inside Bevy App: {:?}",
                state.error
            );
            match state.runtime.as_ref().expect("runtime present") {
                LevelRuntime::Rigid(r) => {
                    assert!(
                        r.data.time > 0.0,
                        "rigid level {level:?} did not advance during Bevy ticks"
                    );
                }
                LevelRuntime::SoftReplay(_) => {
                    assert!(
                        state.replay_time > 0.0,
                        "soft level {level:?} did not advance replay_time"
                    );
                }
                LevelRuntime::Design(d) => {
                    assert!(
                        !d.force_arrows.is_empty(),
                        "FullPipeline Stress stage should emit force arrows for gizmo drawing"
                    );
                }
            }
        }
    }

    #[test]
    fn catalog_covers_all_five_chapters_with_fifteen_unique_levels() {
        assert_eq!(LevelId::ALL.len(), 15);
        for chapter in ChapterId::ALL {
            let count = LevelId::ALL
                .iter()
                .filter(|id| id.meta().chapter == chapter)
                .count();
            assert_eq!(
                count, 3,
                "chapter {chapter:?} should contain exactly 3 levels"
            );
        }

        // Verify navigation wraps cleanly and camera presets are finite and positive.
        assert_eq!(LevelId::ALL[0].prev(), LevelId::ALL[14]);
        assert_eq!(LevelId::ALL[14].next(), LevelId::ALL[0]);
        for id in LevelId::ALL {
            let m = id.meta();
            assert!(!m.title.is_empty());
            assert!(!m.challenge.is_empty());
            assert!(m.camera.distance.is_finite() && m.camera.distance > 0.0);
        }
    }

    #[test]
    fn challenge_status_rejects_non_finite_progress_and_telemetry() {
        let nan_status = ChallengeStatus::progress("bad", f64::NAN);
        assert!(matches!(nan_status, ChallengeStatus::Failed { .. }));
        let inf_status = ChallengeStatus::progress("bad", f64::INFINITY);
        assert!(matches!(inf_status, ChallengeStatus::Failed { .. }));

        // Poisoning a rigid level's tracker must fail evaluation rather than pass.
        let params = ParamMap::solution_for(LevelId::PendulumEnergy);
        let mut runtime = build_level(LevelId::PendulumEnergy, &params).expect("build 1.1");
        if let LevelRuntime::Rigid(r) = &mut runtime {
            r.tracker.saw_non_finite = true;
        }
        let (_, status) = evaluate_level(LevelId::PendulumEnergy, &runtime, &params);
        assert!(matches!(status, ChallengeStatus::Failed { .. }));
    }

    #[test]
    fn live_slider_updates_affect_joint_limit_and_pd_servo_goals() {
        // 1.3a: Stiffen stop first at default torque (4 N*m) — must NOT pass yet —
        // then ramp torque_nm live to slider max (12 N*m); steady hold must pass.
        let mut limit_params = ParamMap::defaults_for(LevelId::JointLimitsStop);
        limit_params.set("solref_tau", 0.015);
        let mut limit_rt = build_level(LevelId::JointLimitsStop, &limit_params).expect("build 1.3");
        if let LevelRuntime::Rigid(rigid) = &mut limit_rt {
            for _ in 0..400 {
                step_rigid_level(LevelId::JointLimitsStop, rigid, &limit_params);
            }
            let pre_status = evaluate_rigid_level(LevelId::JointLimitsStop, rigid, &limit_params).1;
            assert!(
                !pre_status.is_passed(),
                "1.3 must not pass at default 4 N*m torque: {pre_status:?}"
            );

            limit_params.set("torque_nm", 12.0);
            let mut status = evaluate_rigid_level(LevelId::JointLimitsStop, rigid, &limit_params).1;
            for _ in 0..1000 {
                step_rigid_level(LevelId::JointLimitsStop, rigid, &limit_params);
                status = evaluate_rigid_level(LevelId::JointLimitsStop, rigid, &limit_params).1;
                if status.is_passed() {
                    break;
                }
            }
            assert!(
                status.is_passed(),
                "1.3 should pass after stiffening stop and ramping torque live to 12 N*m: {status:?}"
            );
        }

        // 1.3b: Leaving solref_tau at soft default (0.16) and ramping torque_nm to 12 N*m
        // after t >= 0.8 s must NEVER falsely pass during transient penetration.
        let mut soft_params = ParamMap::defaults_for(LevelId::JointLimitsStop);
        let mut soft_rt =
            build_level(LevelId::JointLimitsStop, &soft_params).expect("build 1.3 soft");
        if let LevelRuntime::Rigid(rigid) = &mut soft_rt {
            for _ in 0..500 {
                step_rigid_level(LevelId::JointLimitsStop, rigid, &soft_params);
            }
            soft_params.set("torque_nm", 12.0);
            for _ in 0..600 {
                step_rigid_level(LevelId::JointLimitsStop, rigid, &soft_params);
                let status = evaluate_rigid_level(LevelId::JointLimitsStop, rigid, &soft_params).1;
                assert!(
                    !status.is_passed(),
                    "1.3 must not falsely pass on soft stop when ramping torque after t >= 0.8 s: {status:?}"
                );
            }
        }

        // 3.2: With solution gains but both target joints below 25 deg (unlifted),
        // challenge must stay InProgress; lifting to a custom target (60, 30) must pass.
        let mut pd_params = ParamMap::solution_for(LevelId::PdServoTracking);
        pd_params.set("target_sh_deg", 10.0);
        pd_params.set("target_el_deg", -10.0);
        let mut pd_rt = build_level(LevelId::PdServoTracking, &pd_params).expect("build 3.2");
        if let LevelRuntime::Rigid(rigid) = &mut pd_rt {
            let mut status = evaluate_rigid_level(LevelId::PdServoTracking, rigid, &pd_params).1;
            for _ in 0..800 {
                step_rigid_level(LevelId::PdServoTracking, rigid, &pd_params);
                status = evaluate_rigid_level(LevelId::PdServoTracking, rigid, &pd_params).1;
            }
            assert!(
                !status.is_passed(),
                "3.2 must require a lifted target >= 25 deg: {status:?}"
            );

            pd_params.set("target_sh_deg", 60.0);
            pd_params.set("target_el_deg", 30.0);
            pd_params.set("kp", 115.0);
            for _ in 0..1600 {
                step_rigid_level(LevelId::PdServoTracking, rigid, &pd_params);
                status = evaluate_rigid_level(LevelId::PdServoTracking, rigid, &pd_params).1;
                if status.is_passed() {
                    break;
                }
            }
            assert!(
                status.is_passed(),
                "3.2 should pass when tracking a custom lifted target (60, 30): {status:?}"
            );

            // Moving live target while paused (without stepping) must not report stale Passed.
            pd_params.set("target_sh_deg", -40.0);
            let moved_status = evaluate_rigid_level(LevelId::PdServoTracking, rigid, &pd_params).1;
            assert!(
                !moved_status.is_passed(),
                "3.2 must not report stale Passed after moving live target while paused: {moved_status:?}"
            );
        }
    }

    #[test]
    fn tuning_challenges_do_not_trivially_pass_at_default_params() {
        let tuning_levels = [
            LevelId::PendulumEnergy,
            LevelId::DoublePendulumChaos,
            LevelId::JointLimitsStop,
            LevelId::FrictionSlope,
            LevelId::BounceImpedance,
            LevelId::SpatialTendonWrap,
            LevelId::PdServoTracking,
            LevelId::AntagonistMuscles,
            LevelId::CompressiveBlock,
            LevelId::CoupledImpact,
            LevelId::BioSolidSculptor,
            LevelId::TendonFinger,
            LevelId::FullPipeline,
        ];
        for level in tuning_levels {
            let params = ParamMap::defaults_for(level);
            let mut runtime =
                build_level(level, &params).unwrap_or_else(|e| panic!("build {level:?}: {e}"));
            let mut status = evaluate_level(level, &runtime, &params).1;
            if let LevelRuntime::Rigid(rigid) = &mut runtime {
                for _ in 0..400 {
                    step_rigid_level(level, rigid, &params);
                    let (_, st) = evaluate_rigid_level(level, rigid, &params);
                    status = st;
                }
            }
            assert!(
                !status.is_passed(),
                "level {level:?} should require player tuning/interaction at defaults, but passed immediately: {status:?}"
            );
        }
    }

    #[test]
    fn all_fifteen_levels_build_and_pass_with_solution_presets() {
        let mut progress = LabProgress::default();

        for level in LevelId::ALL {
            let params = ParamMap::solution_for(level);
            let mut runtime =
                build_level(level, &params).unwrap_or_else(|e| panic!("build {level:?}: {e}"));

            let mut final_status = evaluate_level(level, &runtime, &params).1;
            if let LevelRuntime::Rigid(rigid) = &mut runtime {
                // Step up to 4.5 simulated seconds (enough for every rigid/SDF/muscle challenge).
                let max_steps = match level {
                    LevelId::BounceImpedance => 2400,
                    LevelId::AntagonistMuscles => 2000,
                    LevelId::DoublePendulumChaos => 3000,
                    _ => 2200,
                };
                for _ in 0..max_steps {
                    step_rigid_level(level, rigid, &params);
                    let (_, st) = evaluate_rigid_level(level, rigid, &params);
                    final_status = st;
                    if final_status.is_passed()
                        || matches!(final_status, ChallengeStatus::Failed { .. })
                    {
                        break;
                    }
                }
            }

            assert!(
                final_status.is_passed(),
                "level {level:?} did not pass with solution preset; final status: {final_status:?}"
            );
            progress.mark_completed(level);
        }

        assert_eq!(progress.completed_count(), progress.total_count());
    }
}
