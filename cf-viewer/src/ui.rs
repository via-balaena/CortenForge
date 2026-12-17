//! egui-driven dropdown panel for scalar + colormap selection.
//!
//! UI library: `bevy_egui = "0.43"` (depends on `bevy ^0.20`; the
//! workspace has no Bevy UI primitive precedent — see
//! `docs/VIEWER_DESIGN.md` iter-2 still-open #3 lock).
//!
//! ## State
//!
//! - [`Selection`] — `Resource` carrying the active `scalar_index` (into
//!   `ViewerInput::scalar_names`) and a [`ColormapOverride`]. Mutated by
//!   [`scalar_and_colormap_panel`]; read by the geometry-spawn system in
//!   `main.rs`.
//! - [`GeometryEntity`] — `Component` marker on every entity spawned by
//!   the geometry-spawn system. The despawn step in that system queries
//!   for this marker so re-spawn is bounded to the geometry.
//!
//! ## Re-render mechanism (per `docs/VIEWER_DESIGN.md` head-architect call B)
//!
//! When [`Selection`] mutates, the geometry-spawn system in `main.rs`
//! despawns all [`GeometryEntity`] entities and rebuilds them with the
//! new selection. This is the simple-and-brute-force path (`feedback_baby_steps`);
//! the alternative — mutating `StandardMaterial::base_color` in-place —
//! becomes worth doing only if a future consumer pushes past ~10K verts.
//!
//! ## CLI override
//!
//! `--scalar=<name>` / `--colormap=<kind>` (commit 6) seed [`Selection`]
//! before the UI sees it; the dropdowns then act as runtime overrides.

use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};

use crate::ViewerInput;

/// Marker for entities owned by the geometry-spawn system.
///
/// Despawned in bulk when [`Selection`] changes so the spawn step can
/// rebuild from scratch with the new scalar / colormap choice.
#[derive(Component)]
pub struct GeometryEntity;

/// CLI-or-UI override for the auto-detected colormap kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColormapOverride {
    /// Use [`crate::colormap::detect`] on the data — Q5 default.
    #[default]
    Auto,
    /// Force divergent (`coolwarm`-style bwr).
    Divergent,
    /// Force sequential (`viridis`).
    Sequential,
    /// Force categorical (`tab10`, indexed by `value mod 10`).
    Categorical,
}

impl ColormapOverride {
    /// All variants in dropdown order.
    pub const ALL: [Self; 4] = [
        Self::Auto,
        Self::Divergent,
        Self::Sequential,
        Self::Categorical,
    ];

    /// Human-readable label for the dropdown row.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "auto",
            Self::Divergent => "divergent",
            Self::Sequential => "sequential",
            Self::Categorical => "categorical",
        }
    }
}

/// Active selection — which scalar to color by and which colormap.
#[derive(Resource, Debug, Default, Clone, PartialEq, Eq)]
pub struct Selection {
    /// Index into `ViewerInput::scalar_names`. `0` is the Q4 alphabetical
    /// first-pick. For empty `scalar_names` the index is unused; the
    /// geometry-spawn system gates on `scalar_names.is_empty()`.
    pub scalar_index: usize,
    /// User override for the colormap kind. `Auto` runs Q5 detection.
    pub colormap_override: ColormapOverride,
}

impl Selection {
    /// Clamp `scalar_index` against `scalar_count`, never producing an
    /// out-of-range index. For empty inputs it returns `0` (the geometry
    /// system independently checks emptiness before indexing).
    #[must_use]
    pub fn clamped_scalar_index(&self, scalar_count: usize) -> usize {
        if scalar_count == 0 {
            0
        } else {
            self.scalar_index.min(scalar_count - 1)
        }
    }
}

/// Temp-data key on `egui::Context` storing the uncovered viewport rect
/// remaining after this frame's panels claim their edges.
///
/// Workaround for `bevy_egui 0.43.2` discarding `Context::run_ui`'s `root_ui`,
/// which leaves `egui`'s internal `root_ui_available_rect` equal to the full
/// viewport and causes `Context::is_pointer_over_egui()` to return `false` over
/// `LayerId::background()` panels.
const FREE_VIEWPORT_RECT_ID: &str = "cortenforge_free_viewport_rect";

/// Construct a root viewport [`egui::Ui`] for top-level panels in `egui 0.36+`.
#[must_use]
pub fn viewport_ui(ctx: &egui::Context, id: &str) -> egui::Ui {
    egui::Ui::new(
        ctx.clone(),
        egui::Id::new(id),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    )
}

/// Record the uncovered viewport rect left after laying out top-level panels so
/// [`pointer_over_egui`] can detect hovers, scrolls, and drags over
/// `LayerId::background()` panels.
pub fn record_free_viewport_rect(ctx: &egui::Context, free_rect: egui::Rect) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(FREE_VIEWPORT_RECT_ID), free_rect));
}

/// Lay out top-level panels against one shared root viewport [`egui::Ui`],
/// record the remaining uncovered rect for [`pointer_over_egui`], and return
/// both the closure's value and that uncovered rect.
pub fn with_viewport_ui<R>(
    ctx: &egui::Context,
    id: &str,
    add_contents: impl FnOnce(&mut egui::Ui) -> R,
) -> (R, egui::Rect) {
    let mut root = viewport_ui(ctx, id);
    let out = add_contents(&mut root);
    let free_rect = root.available_rect_before_wrap();
    record_free_viewport_rect(ctx, free_rect);
    (out, free_rect)
}

/// Whether the pointer is currently over or actively captured by egui,
/// including `LayerId::background()` panels laid out inside
/// [`with_viewport_ui`].
#[must_use]
pub fn pointer_over_egui(ctx: &egui::Context) -> bool {
    if ctx.egui_is_using_pointer() || ctx.egui_wants_pointer_input() || ctx.is_pointer_over_egui() {
        return true;
    }
    let Some(pos) = ctx.input(|i| i.pointer.interact_pos()) else {
        return false;
    };
    if !ctx.viewport_rect().contains(pos) {
        return false;
    }
    let free_rect = ctx.data(|d| d.get_temp::<egui::Rect>(egui::Id::new(FREE_VIEWPORT_RECT_ID)));
    free_rect.is_some_and(|rect| !(rect.is_positive() && rect.contains(pos)))
}

/// Draw the scalar + colormap left panel into a shared root viewport `Ui`.
///
/// Takes `selection` immutably and returns `Some(next)` only when the user
/// picks a different scalar or colormap so callers holding `ResMut<Selection>`
/// never trigger spurious Bevy change detection on idle frames.
#[must_use]
pub fn draw_scalar_and_colormap_panel(
    root: &mut egui::Ui,
    input: &ViewerInput,
    selection: &Selection,
) -> Option<Selection> {
    let mut next = selection.clone();
    egui::Panel::left("cf-view-controls")
        .resizable(false)
        .default_size(220.0)
        .show(root, |ui| {
            ui.heading("cf-view");
            ui.separator();

            ui.label("Scalar");
            if input.scalar_names.is_empty() {
                ui.label(egui::RichText::new("(none — geometry only)").italics());
            } else {
                let current = next.clamped_scalar_index(input.scalar_names.len());
                let current_name = input.scalar_names[current].as_str();
                egui::ComboBox::from_id_salt("scalar")
                    .selected_text(current_name)
                    .show_ui(ui, |ui| {
                        for (i, name) in input.scalar_names.iter().enumerate() {
                            if ui.selectable_label(i == current, name).clicked()
                                && next.scalar_index != i
                            {
                                next.scalar_index = i;
                            }
                        }
                    });
            }

            ui.add_space(8.0);
            ui.label("Colormap");
            let current = next.colormap_override;
            egui::ComboBox::from_id_salt("colormap")
                .selected_text(current.label())
                .show_ui(ui, |ui| {
                    for kind in ColormapOverride::ALL {
                        if ui.selectable_label(kind == current, kind.label()).clicked()
                            && next.colormap_override != kind
                        {
                            next.colormap_override = kind;
                        }
                    }
                });

            ui.add_space(8.0);
            ui.separator();
            ui.label(
                egui::RichText::new("LMB orbit · RMB pan · scroll zoom · Esc exit")
                    .small()
                    .italics(),
            );
        });
    (next != *selection).then_some(next)
}

/// egui side panel: scalar dropdown + colormap dropdown. Runs in
/// [`bevy_egui::EguiPrimaryContextPass`] (the schedule egui lays out
/// against the primary window).
///
/// Mutates [`Selection`] only when a different choice is clicked, so
/// `Selection::is_changed()` stays clean unless the user actually moved.
#[allow(clippy::needless_pass_by_value)] // Bevy systems take resources by value
pub fn scalar_and_colormap_panel(
    mut contexts: EguiContexts,
    input: Res<ViewerInput>,
    mut selection: ResMut<Selection>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let (updated, _) = with_viewport_ui(ctx, "cf-view-controls-viewport", |root| {
        draw_scalar_and_colormap_panel(root, &input, &selection)
    });
    if let Some(next) = updated {
        *selection = next;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_default_is_index_zero_and_auto() {
        let s = Selection::default();
        assert_eq!(s.scalar_index, 0);
        assert_eq!(s.colormap_override, ColormapOverride::Auto);
    }

    #[test]
    fn clamped_scalar_index_caps_at_last_valid() {
        let s = Selection {
            scalar_index: 99,
            ..Selection::default()
        };
        assert_eq!(s.clamped_scalar_index(3), 2);
    }

    #[test]
    fn clamped_scalar_index_returns_zero_for_empty() {
        let s = Selection {
            scalar_index: 99,
            ..Selection::default()
        };
        assert_eq!(s.clamped_scalar_index(0), 0);
    }

    #[test]
    fn clamped_scalar_index_passes_through_when_in_range() {
        let s = Selection {
            scalar_index: 1,
            ..Selection::default()
        };
        assert_eq!(s.clamped_scalar_index(3), 1);
    }

    #[test]
    fn colormap_override_all_lists_every_variant_once() {
        let labels: Vec<&str> = ColormapOverride::ALL.iter().map(|k| k.label()).collect();
        assert_eq!(
            labels,
            vec!["auto", "divergent", "sequential", "categorical"]
        );
    }

    #[test]
    fn colormap_override_default_is_auto() {
        assert_eq!(ColormapOverride::default(), ColormapOverride::Auto);
    }

    #[test]
    fn pointer_over_egui_detects_background_panels_despite_discarded_run_ui_root() {
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1280.0, 720.0));
        let run_frame = |pos: egui::Pos2, with_window: bool| -> (bool, egui::Rect) {
            let input = egui::RawInput {
                screen_rect: Some(screen),
                events: vec![egui::Event::PointerMoved(pos)],
                ..Default::default()
            };
            let mut free = egui::Rect::NOTHING;
            // Mirror `bevy_egui 0.43.2`: `run_ui` discards its root `Ui` and
            // user systems draw panels on `LayerId::background()` via
            // `with_viewport_ui`.
            let mut output = ctx.run_ui(input, |_| {
                let (_, rect) = with_viewport_ui(&ctx, "test-viewport", |root| {
                    egui::Panel::left("test-left")
                        .exact_size(220.0)
                        .show(root, |ui| {
                            ui.label("Controls");
                        });
                    egui::Panel::bottom("test-bottom")
                        .exact_size(76.0)
                        .show(root, |ui| {
                            ui.label("Scrubber");
                        });
                });
                free = rect;
                if with_window {
                    egui::Window::new("floating")
                        .fixed_pos(egui::pos2(500.0, 200.0))
                        .fixed_size(egui::vec2(200.0, 120.0))
                        .show(&ctx, |ui| {
                            ui.label("Modal");
                        });
                }
            });
            output.textures_delta.clear();
            (pointer_over_egui(&ctx), free)
        };

        // Frame 0 primes layout; Frame 1+ is steady-state where `egui`'s
        // discarded `root_ui_available_rect` covers the entire viewport.
        let _ = run_frame(egui::pos2(600.0, 300.0), false);

        // Pointer over left panel: `pointer_over_egui` must catch it even
        // though `ctx.is_pointer_over_egui()` false-negatives under bevy_egui 0.43.
        let (over_left, free) = run_frame(egui::pos2(50.0, 100.0), false);
        assert!(
            free.min.x >= 219.0 && free.max.y <= 720.0 - 75.0,
            "shared viewport_ui must shrink both left and bottom edges: {free:?}"
        );
        assert!(
            over_left,
            "pointer over left panel must be captured by pointer_over_egui"
        );

        // Pointer over bottom bar: captured.
        let (over_bottom, _) = run_frame(egui::pos2(600.0, 690.0), false);
        assert!(
            over_bottom,
            "pointer over bottom panel must be captured by pointer_over_egui"
        );

        // Pointer in uncovered 3D viewport: free for orbit camera.
        let (over_viewport, _) = run_frame(egui::pos2(600.0, 300.0), false);
        assert!(
            !over_viewport,
            "pointer in uncovered 3D viewport must remain free for orbit camera"
        );

        // Pointer over floating egui Window inside the 3D viewport: captured.
        let _ = run_frame(egui::pos2(550.0, 250.0), true);
        let (over_window, _) = run_frame(egui::pos2(550.0, 250.0), true);
        assert!(
            over_window,
            "pointer over floating egui Window must be captured"
        );

        // Pointer dragged outside the window edge (not using an egui widget):
        // must NOT freeze an in-progress 3D orbit/pan drag.
        let (over_outside, _) = run_frame(egui::pos2(-20.0, 300.0), false);
        assert!(
            !over_outside,
            "pointer outside window bounds must not be falsely captured"
        );

        // Collapsed zero-area free rect (e.g. narrow window filled by panels):
        // even a point on the 1px boundary seam must stay captured.
        record_free_viewport_rect(
            &ctx,
            egui::Rect::from_min_max(egui::pos2(220.0, 0.0), egui::pos2(220.0, 720.0)),
        );
        let mut output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(screen),
                events: vec![egui::Event::PointerMoved(egui::pos2(220.0, 300.0))],
                ..Default::default()
            },
            |_| {},
        );
        output.textures_delta.clear();
        assert!(
            pointer_over_egui(&ctx),
            "zero-area free rect seam must stay captured"
        );
    }
}
