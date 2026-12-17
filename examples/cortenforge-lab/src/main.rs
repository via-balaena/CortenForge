//! CortenForge Lab binary entry point.
//!
//! Run with:
//! ```text
//! cargo run -p cortenforge-lab --release
//! ```

use bevy::prelude::*;
use bevy_egui::EguiPlugin;
use cortenforge_lab::LabPlugin;

fn main() {
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "CortenForge Lab — Interactive Physics & Design Tutorial".into(),
                resolution: (1440, 900).into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(EguiPlugin::default())
        .add_plugins(LabPlugin)
        .run();
}
