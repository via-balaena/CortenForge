//! Bevy visualization for CortenForge physics simulation.
//!
//! This crate is **Layer 1** - it depends on Bevy and provides visualization
//! for the Layer 0 simulation crates (`mujoco`, `sim-bridge`, `sim-types`).
//!
//! # Architecture
//!
//! ```text
//! ┌──────────────────────────────────────────────────────────┐
//! │                      sim-bevy (L1)                        │
//! │  ┌─────────────────┐  ┌────────────────┐                 │
//! │  │ SimViewerPlugin │  │ ModelDataPlugin │                 │
//! │  └───────┬─────────┘  └───────┬────────┘                 │
//! │          │                    │                           │
//! │  ┌───────▼────────┐  ┌───────▼────────┐  ┌───────────┐  │
//! │  │    Systems      │  │    Gizmos      │  │  Camera   │  │
//! │  │ - sync bodies   │  │ - contacts     │  │ - orbit   │  │
//! │  │ - sync geoms    │  │ - muscles      │  └───────────┘  │
//! │  │ - sync sites    │  │ - tendons      │                  │
//! │  │ - step physics  │  │ - sensors      │                  │
//! │  └───────┬─────────┘  └────────────────┘                  │
//! └──────────┼────────────────────────────────────────────────┘
//!            │ reads
//! ┌──────────▼────────────────────────────────────────────────┐
//! │                  sim-core Model/Data (L0)                  │
//! │  Bodies, Joints, Contacts, Collision Shapes                │
//! └───────────────────────────────────────────────────────────┘
//! ```
//!
//! `OrbitCamera` + `OrbitCameraPlugin` are re-exported from `cf-bevy-common`
//! (single source of truth across cf-viewer + sim-bevy + sim-bevy-soft); see
//! [`crate::camera`] / [`crate::prelude`].
//!
//! # Design Philosophy
//!
//! - The viewer is a *window into* sim-core, not a replacement
//! - sim-core remains the source of truth for physics state
//! - All rendering is derived from sim-core data structures
//! - Zero physics logic in sim-bevy
//! - **Bevy-upgrade-resilient:** Minimize API surface, isolate Bevy types
//!
//! # Example
//!
//! ```no_run,ignore
//! use bevy::prelude::*;
//! use sim_bevy::prelude::*;
//!
//! fn main() {
//!     App::new()
//!         .add_plugins(DefaultPlugins)
//!         .add_plugins(SimViewerPlugin::default())
//!         .run();
//! }
//! ```
//!
//! # Performance Tuning
//!
//! ## Collision Filtering
//!
//! Use MuJoCo-compatible collision filtering via `contype`/`conaffinity`
//! bitmasks on geoms in the Model (set via MJCF attributes).
//!
//! ## Mesh Performance
//!
//! For convex mesh collision, keep vertex counts low:
//! - Under 32 vertices: optimal for convex-convex collision
//! - Under 64 vertices: acceptable performance

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![warn(clippy::all, clippy::pedantic)]
#![allow(clippy::module_name_repetitions)]

pub mod camera;
pub mod components;
pub mod convert;
pub mod examples;
pub mod gizmos;
pub mod materials;
pub mod mesh;
pub mod model_data;
pub mod multi_scene;
pub mod plugin;
pub mod resources;
pub mod scene;
pub mod sensor_viz;
pub mod systems;

/// Prelude module for convenient imports.
pub mod prelude {
    pub use crate::components::{CollisionShapeVisual, ShapeType, VisGroup};
    pub use crate::convert::{
        bevy_to_physics, physics_pos, transform_from_physics, transform_from_physics_pose,
    };
    pub use crate::examples::{
        ContactForceAccumulator, DiagTimer, GeomBodyId, SleepMaterials, ValidationHarness,
        accumulate_contact_force, spawn_example_camera, update_sleep_colors, validation_system,
    };
    pub use crate::gizmos::{DebugGizmosSet, TrailGizmo, draw_trails, sample_trails};
    // Shared orbit-camera surface from cf-bevy-common (single source of truth
    // across cf-viewer + sim-bevy + sim-bevy-soft).
    pub use cf_bevy_common::camera::{OrbitCamera, OrbitCameraPlugin};
    // Model/Data architecture (MuJoCo-style) - PREFERRED API
    pub use crate::materials::{
        MetalPreset, override_geom_material_by_index, override_geom_material_by_name,
        override_geom_materials_by_name, override_geom_materials_by_name_with,
    };
    pub use crate::mesh::{
        SpringCoilParams, spawn_design_mesh, spring_coil, triangle_mesh_from_indexed,
    };
    pub use crate::model_data::{
        GeomMaterialOverride, ModelBodyIndex, ModelDataPlugin, ModelDataRoot, ModelDataSet,
        ModelGeomIndex, ModelSiteIndex, MuscleAttachment, MuscleMeshIndex, PhysicsAccumulator,
        PhysicsData, PhysicsModel, spawn_model_geoms, spawn_model_geoms_with, spawn_muscle_meshes,
        step_model_data, step_physics_realtime, sync_geom_transforms, sync_model_data_to_bevy,
        sync_rendering_data, update_muscle_meshes,
    };
    pub use crate::multi_scene::{
        MultiScenePlugin, PhysicsScene, PhysicsSceneId, PhysicsScenes, spawn_scene_geoms,
        spawn_scene_geoms_with, step_scenes_lockstep, sync_batch_geoms, sync_scene_geom_transforms,
    };
    pub use crate::plugin::SimViewerPlugin;
    pub use crate::resources::{
        BodyEntityMap, CachedContacts, ContactPoint, DebugColors, MuscleVisualData,
        MuscleVisualization, TendonVisualData, TendonVisualization, ViewerConfig,
    };
    pub use crate::scene::ExampleScene;
    pub use crate::sensor_viz::{
        SensorGizmo, SensorVisualization, SensorVizEntry, draw_sensor_gizmos, sensor_type_to_gizmo,
        update_sensor_visualization,
    };
    pub use crate::systems::update_cached_contacts;

    // Re-export Model/Data types from mujoco for convenience
    pub use mujoco::{MjData, MjModel};
    // Re-export MJCF and URDF loaders
    pub use sim_bridge::{
        load_urdf, load_urdf as load_urdf_model, load_xml, load_xml as load_model,
    };
}
