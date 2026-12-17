//! Interactive `bevy_egui` tutorial HUD: top transport bar, chapter browser, and challenge/tuner panel.

use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

use crate::catalog::{ChapterId, LabProgress, LevelId, TunerKind, TunerMode};
use crate::levels::ChallengeStatus;
use crate::state::LabState;

/// Temp-data key storing the uncovered 3D viewport rect left after all three
/// Lab panels claim their edges (workaround for `bevy_egui 0.43.2` discarding
/// `Context::run_ui`'s root `Ui`).
pub(crate) const LAB_FREE_VIEWPORT_RECT_ID: &str = "cortenforge_lab_free_viewport_rect";

/// Render the full CortenForge Lab UI overlay inside `EguiPrimaryContextPass`.
///
/// # Errors
/// Propagates any error returned when acquiring the primary egui context.
#[allow(clippy::needless_pass_by_value, clippy::too_many_lines)]
pub fn lab_ui(
    mut contexts: EguiContexts,
    mut state: ResMut<LabState>,
    progress: Res<LabProgress>,
) -> bevy::ecs::error::Result {
    let ctx = contexts.ctx_mut()?;
    let meta = state.level.meta();
    let mut viewport_ui = egui::Ui::new(
        ctx.clone(),
        egui::Id::new("lab_viewport"),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );

    // ── Top transport & campaign bar ─────────────────────────────────────────
    egui::Panel::top("lab_top_bar").show(&mut viewport_ui, |ui| {
        ui.horizontal_wrapped(|ui| {
            ui.strong("CortenForge Lab");
            ui.separator();

            let play_label = if state.playing { "Pause" } else { "Play" };
            if ui
                .button(play_label)
                .on_hover_text("Shortcut: Space")
                .clicked()
            {
                state.playing = !state.playing;
            }
            if ui.button("Step").on_hover_text("Shortcut: N").clicked() {
                state.playing = false;
                state.pending_steps += 1;
            }
            if ui.button("Reset").on_hover_text("Shortcut: R").clicked() {
                state.reset_current();
            }
            ui.separator();

            ui.label("Speed:");
            for &(label, val) in &[("0.25x", 0.25), ("0.5x", 0.5), ("1x", 1.0), ("2x", 2.0)] {
                let selected = (state.speed - val).abs() < 1e-6;
                if ui.selectable_label(selected, label).clicked() {
                    state.speed = val;
                }
            }
            ui.separator();

            if ui
                .button("Reset View")
                .on_hover_text("Shortcut: C | Drag: orbit, Right-drag: pan, Scroll: zoom")
                .clicked()
            {
                state.dirty_camera = true;
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let done = progress.completed_count();
                let total = progress.total_count();
                ui.label(
                    egui::RichText::new(format!("Campaign: {done} / {total} passed"))
                        .strong()
                        .color(if done == total {
                            egui::Color32::from_rgb(80, 220, 130)
                        } else {
                            egui::Color32::from_rgb(240, 200, 90)
                        }),
                );
            });
        });
    });

    // ── Left chapter & level browser ─────────────────────────────────────────
    egui::Panel::left("lab_chapters")
        .default_size(235.0)
        .resizable(true)
        .show(&mut viewport_ui, |ui| {
            ui.horizontal(|ui| {
                if ui.button("< Prev").on_hover_text("Shortcut: [").clicked() {
                    let prev = state.level.prev();
                    state.select_level(prev);
                }
                if ui.button("Next >").on_hover_text("Shortcut: ]").clicked() {
                    let next = state.level.next();
                    state.select_level(next);
                }
            });
            ui.separator();

            egui::ScrollArea::vertical().show(ui, |ui| {
                for chapter in ChapterId::ALL {
                    ui.add_space(4.0);
                    ui.label(egui::RichText::new(chapter.title()).strong());
                    ui.label(
                        egui::RichText::new(chapter.subtitle())
                            .small()
                            .color(egui::Color32::GRAY),
                    );
                    for &lvl in &LevelId::ALL {
                        let m = lvl.meta();
                        if m.chapter != chapter {
                            continue;
                        }
                        let badge = if progress.is_completed(lvl) {
                            "[*]"
                        } else {
                            "[ ]"
                        };
                        let selected = state.level == lvl;
                        let text = format!("{badge} {} {}", m.code, m.title);
                        if ui.selectable_label(selected, text).clicked() && !selected {
                            state.select_level(lvl);
                        }
                    }
                    ui.add_space(4.0);
                }
            });
        });

    // ── Right briefing, challenge, tuners, and live telemetry ────────────────
    egui::Panel::right("lab_inspector")
        .default_size(310.0)
        .resizable(true)
        .show(&mut viewport_ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.heading(format!("{} — {}", meta.code, meta.title));
                ui.label(meta.briefing);
                ui.add_space(8.0);

                // Challenge card
                egui::Frame::group(ui.style()).show(ui, |ui| {
                    let (badge_text, badge_color) = match &state.status {
                        ChallengeStatus::Passed { .. } => {
                            ("CHALLENGE PASSED", egui::Color32::from_rgb(72, 214, 124))
                        }
                        ChallengeStatus::InProgress { .. } => {
                            ("CHALLENGE ACTIVE", egui::Color32::from_rgb(242, 194, 72))
                        }
                        ChallengeStatus::Failed { .. } => {
                            ("CHALLENGE FAILED", egui::Color32::from_rgb(235, 86, 86))
                        }
                    };
                    ui.label(egui::RichText::new(badge_text).strong().color(badge_color));
                    ui.label(meta.challenge);
                    ui.add_space(4.0);

                    match &state.status {
                        ChallengeStatus::InProgress { detail, fraction } => {
                            ui.add(
                                egui::ProgressBar::new(*fraction)
                                    .text(detail)
                                    .animate(state.playing),
                            );
                        }
                        ChallengeStatus::Passed { detail } => {
                            ui.add(egui::ProgressBar::new(1.0).text("Complete"));
                            ui.label(
                                egui::RichText::new(detail)
                                    .small()
                                    .color(egui::Color32::from_rgb(130, 230, 165)),
                            );
                        }
                        ChallengeStatus::Failed { reason } => {
                            ui.label(
                                egui::RichText::new(reason)
                                    .small()
                                    .color(egui::Color32::from_rgb(245, 120, 120)),
                            );
                        }
                    }

                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        let hint_btn = if state.show_hint {
                            "Hide Hint"
                        } else {
                            "Show Hint"
                        };
                        if ui.button(hint_btn).clicked() {
                            state.show_hint = !state.show_hint;
                        }
                        if ui
                            .button("Apply Solution")
                            .on_hover_text("Load the recommended parameters for this challenge")
                            .clicked()
                        {
                            state.apply_solution_preset();
                        }
                    });
                    if state.show_hint {
                        ui.label(
                            egui::RichText::new(meta.hint)
                                .small()
                                .italics()
                                .color(egui::Color32::LIGHT_GRAY),
                        );
                    }
                });

                ui.add_space(10.0);

                // Interactive parameter tuners
                ui.label(egui::RichText::new("Interactive Tuners").strong());
                let mut need_rebuild = false;
                for tuner in meta.tuners {
                    let active_val = state.params.get(tuner.key, tuner.default_value);
                    let mut val = if tuner.mode == TunerMode::Rebuild
                        && matches!(tuner.kind, TunerKind::Slider { .. })
                    {
                        state.draft_params.get(tuner.key, active_val)
                    } else {
                        active_val
                    };
                    let mut changed = false;
                    let mode_tag = match tuner.mode {
                        TunerMode::Live => "live",
                        TunerMode::Rebuild => "re-runs",
                    };

                    match tuner.kind {
                        TunerKind::Slider { min, max, unit } => {
                            ui.horizontal(|ui| {
                                ui.label(tuner.label);
                                ui.label(
                                    egui::RichText::new(format!("({mode_tag})"))
                                        .small()
                                        .color(egui::Color32::GRAY),
                                );
                            });
                            let mut slider = egui::Slider::new(&mut val, min..=max);
                            if !unit.is_empty() {
                                slider = slider.suffix(format!(" {unit}"));
                            }
                            let resp = ui.add(slider);
                            if tuner.mode == TunerMode::Rebuild {
                                if resp.changed() {
                                    state.draft_params.set(tuner.key, val);
                                }
                                if (resp.drag_stopped() || (resp.changed() && !resp.dragged()))
                                    && (!active_val.is_finite()
                                        || (val - active_val).abs() > 1.0e-12)
                                {
                                    state.params.set(tuner.key, val);
                                    state.draft_params.set(tuner.key, val);
                                    need_rebuild = true;
                                }
                            } else if resp.changed() {
                                state.params.set(tuner.key, val);
                                state.draft_params.set(tuner.key, val);
                            }
                        }
                        TunerKind::Choice { options } => {
                            ui.label(tuner.label);
                            #[allow(
                                clippy::cast_possible_truncation,
                                clippy::cast_sign_loss,
                                clippy::cast_precision_loss
                            )]
                            let current =
                                val.round().clamp(0.0, (options.len() - 1) as f64) as usize;
                            ui.horizontal_wrapped(|ui| {
                                for (idx, opt) in options.iter().enumerate() {
                                    if ui.selectable_label(current == idx, *opt).clicked()
                                        && current != idx
                                    {
                                        #[allow(clippy::cast_precision_loss)]
                                        {
                                            val = idx as f64;
                                        }
                                        changed = true;
                                    }
                                }
                            });
                        }
                        TunerKind::Toggle => {
                            let mut checked = val >= 0.5;
                            if ui.checkbox(&mut checked, tuner.label).changed() {
                                val = if checked { 1.0 } else { 0.0 };
                                changed = true;
                            }
                        }
                    }

                    if changed {
                        state.params.set(tuner.key, val);
                        state.draft_params.set(tuner.key, val);
                        if tuner.mode == TunerMode::Rebuild {
                            need_rebuild = true;
                        }
                    }
                    ui.add_space(3.0);
                }

                if need_rebuild {
                    state.reset_current();
                }

                ui.add_space(8.0);
                ui.separator();

                // Live telemetry table
                ui.label(egui::RichText::new("Live Telemetry").strong());
                egui::Grid::new("telemetry_grid")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        for row in &state.telemetry {
                            ui.label(
                                egui::RichText::new(&row.label)
                                    .small()
                                    .color(egui::Color32::LIGHT_GRAY),
                            );
                            ui.label(egui::RichText::new(&row.value).monospace().small());
                            ui.end_row();
                        }
                    });

                ui.add_space(8.0);
                ui.separator();
                ui.label(
                    egui::RichText::new(
                        "Camera: Left-drag orbit | Right-drag pan | Scroll zoom | Keys: Space / N / R / C / [ / ]",
                    )
                    .small()
                    .color(egui::Color32::GRAY),
                );
            });
        });

    let free_rect = viewport_ui.available_rect_before_wrap();
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(LAB_FREE_VIEWPORT_RECT_ID), free_rect));
    Ok(())
}
