//! Pointer arbitration between egui and the 3D view.
//!
//! While the pointer is over a panel, the orbit camera is suppressed by zeroing
//! the accumulated motion/scroll, so dragging a slider does not also spin the
//! body behind it. Six copies of this rule exist across the workspace's Bevy
//! tools; promoting it into `cf-viewer` is deliberately deferred.

use bevy::prelude::*;
use bevy_egui::EguiContexts;

use crate::scene::FreeViewportRect;

/// Zero the orbit camera's input while the pointer is over egui.
#[allow(clippy::needless_pass_by_value)] // Bevy systems take resources by value.
pub(crate) fn arbitrate_pointer_over_egui(
    mut contexts: EguiContexts,
    free_rect: Res<FreeViewportRect>,
    mut motion: ResMut<bevy::input::mouse::AccumulatedMouseMotion>,
    mut scroll: ResMut<bevy::input::mouse::AccumulatedMouseScroll>,
) -> bevy::ecs::error::Result {
    let ctx = contexts.ctx_mut()?;
    // `bevy_egui 0.43.2` discards `Context::run_ui`'s root `Ui`, leaving egui's
    // internal `root_ui_available_rect` equal to the full viewport and causing
    // `is_pointer_over_egui()` to return `false` over `LayerId::background()`
    // panels. Checking `FreeViewportRect` catches hovers/scrolls/drags over all
    // panels while `is_pointer_over_egui()` still catches floating modals/popups.
    let over_panel = free_rect
        .0
        .zip(ctx.input(|i| i.pointer.interact_pos()))
        .is_some_and(|(free, pos)| {
            ctx.viewport_rect().contains(pos) && !(free.is_positive() && free.contains(pos))
        });
    if ctx.egui_is_using_pointer()
        || ctx.egui_wants_pointer_input()
        || ctx.is_pointer_over_egui()
        || over_panel
    {
        motion.delta = Vec2::ZERO;
        scroll.delta = Vec2::ZERO;
    }
    Ok(())
}
