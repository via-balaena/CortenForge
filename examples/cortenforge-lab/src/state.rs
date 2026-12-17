//! Shared application state and playback controls for CortenForge Lab.

use bevy::prelude::Resource;

use crate::catalog::LevelId;
use crate::levels::{ChallengeStatus, LevelRuntime, ParamMap, TelemetryRow};

/// Main simulation and UI state resource owned by [`crate::LabPlugin`].
#[derive(Resource)]
#[allow(clippy::struct_excessive_bools)]
pub struct LabState {
    /// Currently loaded level.
    pub level: LevelId,
    /// Active interactive parameter values committed to the currently built `runtime`.
    pub params: ParamMap,
    /// Uncommitted UI slider draft values so dragging `Rebuild` sliders does not desync evaluation.
    pub draft_params: ParamMap,
    /// Built runtime payload (or `None` if build failed).
    pub runtime: Option<LevelRuntime>,
    /// Build error text when `runtime` is `None`.
    pub error: Option<String>,
    /// Whether time-stepping / trajectory replay is playing.
    pub playing: bool,
    /// Time multiplier (`0.25`, `0.5`, `1.0`, `2.0`).
    pub speed: f64,
    /// Pending single-step pulses requested by the user (`N` key or Step button).
    pub pending_steps: usize,
    /// Residual wall-clock accumulator for fixed-timestep MuJoCo stepping.
    pub accumulator: f64,
    /// Current playback clock (seconds) for Chapter 4 soft/coupled replays.
    pub replay_time: f64,
    /// Set to `true` when `level` or a `Rebuild` parameter changes.
    pub dirty_scene: bool,
    /// Set to `true` when switching levels or pressing `C` to re-frame the camera.
    pub dirty_camera: bool,
    /// Latest telemetry rows rendered in the right inspector.
    pub telemetry: Vec<TelemetryRow>,
    /// Latest challenge evaluation status rendered in the Challenge Card.
    pub status: ChallengeStatus,
    /// Whether the solution hint callout is expanded.
    pub show_hint: bool,
}

impl Default for LabState {
    fn default() -> Self {
        let level = LevelId::default();
        let params = ParamMap::defaults_for(level);
        Self {
            level,
            draft_params: params.clone(),
            params,
            runtime: None,
            error: None,
            playing: true,
            speed: 1.0,
            pending_steps: 0,
            accumulator: 0.0,
            replay_time: 0.0,
            dirty_scene: true,
            dirty_camera: true,
            telemetry: Vec::new(),
            status: ChallengeStatus::progress("Loading level...", 0.0),
            show_hint: false,
        }
    }
}

impl LabState {
    /// Switch to a new level, loading its default parameters and queuing a rebuild + camera frame.
    pub fn select_level(&mut self, level: LevelId) {
        self.level = level;
        self.params = ParamMap::defaults_for(level);
        self.draft_params = self.params.clone();
        self.playing = true;
        self.pending_steps = 0;
        self.accumulator = 0.0;
        self.replay_time = 0.0;
        self.dirty_scene = true;
        self.dirty_camera = true;
        self.show_hint = false;
    }

    /// Reset the current level while keeping its current tuner values.
    pub fn reset_current(&mut self) {
        self.draft_params = self.params.clone();
        self.pending_steps = 0;
        self.accumulator = 0.0;
        self.replay_time = 0.0;
        self.dirty_scene = true;
        self.playing = true;
    }

    /// Apply the catalog's suggested challenge-solution values and rebuild if needed.
    pub fn apply_solution_preset(&mut self) {
        self.params = ParamMap::solution_for(self.level);
        self.draft_params = self.params.clone();
        self.pending_steps = 0;
        self.accumulator = 0.0;
        self.replay_time = 0.0;
        self.dirty_scene = true;
        self.playing = true;
    }
}

/// Tracks whether the pointer currently hovers an egui panel so the orbit camera yields.
#[derive(Resource, Default)]
pub struct EguiPointerCaptured(pub bool);
