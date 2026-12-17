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
use sim_bevy::gizmos::{draw_trails, sample_trails};

use crate::catalog::LabProgress;
use crate::state::{EguiPointerCaptured, LabState};
use crate::ui::lab_ui;
use crate::viewport::{
    advance_and_sync, draw_level_gizmos, handle_hotkeys, orbit_camera_should_run,
    rebuild_scene_if_dirty, setup_viewport, sync_muscle_overlays, track_egui_pointer,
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
            .add_systems(PostUpdate, (sample_trails, draw_trails).chain());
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
