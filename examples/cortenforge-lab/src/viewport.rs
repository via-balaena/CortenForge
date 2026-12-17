//! 3D viewport scene lifecycle, real-time physics stepping, soft-body replay, and gizmo overlays.

use std::collections::VecDeque;

use bevy::prelude::*;
use bevy_egui::EguiContexts;
use cf_bevy_common::axis::UpAxis;
use cf_bevy_common::camera::OrbitCamera;
use sim_bevy::convert::{
    physics_pos, quat_from_physics_matrix, transform_from_physics, vec3_from_vector,
};
use sim_bevy::examples::{draw_cylinder_arc, tendon_color_ramp};
use sim_bevy::mesh::{spawn_design_mesh, triangle_mesh_from_indexed};
use sim_bevy::model_data::{
    ModelGeomIndex, MuscleMeshIndex, spawn_model_geoms_with, spawn_muscle_meshes,
    update_muscle_meshes,
};
use sim_bevy_soft::mesh::{apply_soft_positions, build_soft_mesh};
use sim_bridge::{geom_size, geom_xmat, geom_xpos, tendon_id, wrap_xpos};

use crate::catalog::LabProgress;
use crate::levels::{
    ChallengeStatus, DesignLevel, LevelRuntime, RigidLevel, SoftReplayLevel, build_level,
    evaluate_level, step_rigid_level,
};
use crate::state::{EguiPointerCaptured, LabState};

/// Marker attached to every Bevy entity spawned by the active level so level
/// switches and resets despawn cleanly without touching the camera or lights.
#[derive(Component)]
pub struct LevelEntity;

/// Marker for the primary soft-body deformed mesh entity in Chapter 4 levels.
#[derive(Component)]
pub struct SoftMeshEntity;

/// Marker for the animated top compression plate in Level 4.2.
#[derive(Component)]
pub struct TopPlateEntity;

/// Marker for the coupled striker fist sphere in Level 4.3.
#[derive(Component)]
pub struct StrikerFistEntity;

/// Self-contained motion-trail component driven by [`LabState`] simulation time
/// (avoids requiring an external `PhysicsData` Bevy resource).
#[derive(Component)]
pub struct LabTrail {
    positions: VecDeque<Vec3>,
    max_points: usize,
    color: Color,
    sample_interval: f64,
    last_sample_time: f64,
}

impl LabTrail {
    /// Create a new fading motion trail.
    #[must_use]
    pub fn new(max_points: usize, color: Color, sample_interval: f64) -> Self {
        Self {
            positions: VecDeque::with_capacity(max_points),
            max_points,
            color,
            sample_interval,
            last_sample_time: -1.0,
        }
    }
}

/// Spawn persistent camera and 3-point studio lighting once at startup.
#[allow(clippy::needless_pass_by_value)]
pub fn setup_viewport(mut commands: Commands) {
    let cam = OrbitCamera::new()
        .with_target(Vec3::new(0.0, 0.55, 0.0))
        .with_angles(0.55, 0.25)
        .with_distance(2.0);
    let mut cam_tf = Transform::default();
    cam.apply_to_transform(&mut cam_tf);
    commands.spawn((Camera3d::default(), cam, cam_tf));

    commands.insert_resource(GlobalAmbientLight {
        color: Color::WHITE,
        brightness: 950.0,
        ..default()
    });
    commands.spawn((
        DirectionalLight {
            illuminance: 14_000.0,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::from_xyz(18.0, 32.0, 24.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
    commands.spawn((
        DirectionalLight {
            illuminance: 4_500.0,
            shadow_maps_enabled: false,
            ..default()
        },
        Transform::from_xyz(-16.0, 20.0, -18.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// Update [`EguiPointerCaptured`] each frame so the orbit camera ignores drags over UI panels.
#[allow(clippy::needless_pass_by_value)]
pub fn track_egui_pointer(mut contexts: EguiContexts, mut captured: ResMut<EguiPointerCaptured>) {
    let Ok(ctx) = contexts.ctx_mut() else {
        captured.0 = false;
        return;
    };
    let over_panel = ctx
        .input(|i| i.pointer.interact_pos())
        .zip(ctx.data(|d| {
            d.get_temp::<bevy_egui::egui::Rect>(bevy_egui::egui::Id::new(
                crate::ui::LAB_FREE_VIEWPORT_RECT_ID,
            ))
        }))
        .is_some_and(|(pos, free)| {
            ctx.viewport_rect().contains(pos) && !(free.is_positive() && free.contains(pos))
        });
    captured.0 = ctx.egui_is_using_pointer()
        || ctx.egui_wants_pointer_input()
        || ctx.is_pointer_over_egui()
        || over_panel;
}

/// Run condition gating `orbit_camera_input` while egui owns the pointer.
#[must_use]
#[allow(clippy::needless_pass_by_value)]
pub fn orbit_camera_should_run(captured: Res<EguiPointerCaptured>) -> bool {
    !captured.0
}

/// Global keyboard shortcuts (`Space` play/pause, `R` reset, `N` step, `C` reset camera, `[`/`]` prev/next).
#[allow(clippy::needless_pass_by_value)]
pub fn handle_hotkeys(
    keys: Res<ButtonInput<KeyCode>>,
    mut contexts: EguiContexts,
    mut state: ResMut<LabState>,
) {
    if let Ok(ctx) = contexts.ctx_mut()
        && ctx.egui_wants_keyboard_input()
    {
        return;
    }

    if keys.just_pressed(KeyCode::Space) {
        state.playing = !state.playing;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        state.reset_current();
    }
    if keys.just_pressed(KeyCode::KeyN) {
        state.playing = false;
        state.pending_steps += 1;
    }
    if keys.just_pressed(KeyCode::KeyC) {
        state.dirty_camera = true;
    }
    if keys.just_pressed(KeyCode::BracketLeft) {
        let prev = state.level.prev();
        state.select_level(prev);
    }
    if keys.just_pressed(KeyCode::BracketRight) {
        let next = state.level.next();
        state.select_level(next);
    }
}

/// Rebuild the active level's physics/soft/design payload and Bevy entities whenever `dirty_scene` is set.
#[allow(clippy::needless_pass_by_value, clippy::too_many_arguments)]
pub fn rebuild_scene_if_dirty(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut state: ResMut<LabState>,
    mut progress: ResMut<LabProgress>,
    existing: Query<Entity, Or<(With<LevelEntity>, With<MuscleMeshIndex>)>>,
    mut cameras: Query<(&mut OrbitCamera, &mut Transform)>,
) {
    if state.dirty_camera {
        let preset = state.level.meta().camera;
        for (mut orbit, mut tf) in &mut cameras {
            orbit.target = preset.target;
            orbit.azimuth = preset.azimuth;
            orbit.elevation = preset.elevation;
            orbit.min_distance = (preset.distance * 0.12).max(0.15);
            orbit.max_distance = (preset.distance * 5.0).max(10.0);
            orbit.distance = preset.distance;
            orbit.apply_to_transform(&mut tf);
        }
        state.dirty_camera = false;
    }

    if !state.dirty_scene {
        return;
    }
    state.dirty_scene = false;

    for entity in &existing {
        commands.entity(entity).despawn();
    }

    let meta = state.level.meta();
    if meta.camera.spawn_floor_grid {
        let floor_size = (meta.camera.distance * 2.4).max(4.0);
        let floor_mesh = meshes.add(Plane3d::new(Vec3::Y, Vec2::splat(floor_size)));
        let floor_mat = materials.add(StandardMaterial {
            base_color: Color::srgb(0.17, 0.19, 0.22),
            perceptual_roughness: 0.92,
            metallic: 0.05,
            ..default()
        });
        commands.spawn((
            Mesh3d(floor_mesh),
            MeshMaterial3d(floor_mat),
            Transform::from_xyz(0.0, meta.camera.floor_y, 0.0),
            LevelEntity,
        ));
    }

    match build_level(state.level, &state.params) {
        Ok(runtime) => {
            match &runtime {
                LevelRuntime::Rigid(r) => {
                    spawn_rigid_entities(&mut commands, &mut meshes, &mut materials, r);
                }
                LevelRuntime::SoftReplay(s) => {
                    spawn_soft_entities(&mut commands, &mut meshes, &mut materials, s);
                }
                LevelRuntime::Design(d) => {
                    spawn_design_entities(&mut commands, &mut meshes, &mut materials, d);
                }
            }
            let (rows, status) = evaluate_level(state.level, &runtime, &state.params);
            if status.is_passed() {
                progress.mark_completed(state.level);
            }
            state.telemetry = rows;
            state.status = status;
            state.error = None;
            state.runtime = Some(runtime);
        }
        Err(err) => {
            state.error = Some(err.clone());
            state.runtime = None;
            state.telemetry = Vec::new();
            state.status = ChallengeStatus::Failed { reason: err };
        }
    }
}

fn spawn_rigid_entities(
    commands: &mut Commands,
    meshes: &mut ResMut<Assets<Mesh>>,
    materials: &mut ResMut<Assets<StandardMaterial>>,
    rigid: &RigidLevel,
) {
    let trails = rigid.extras.trails.clone();
    spawn_model_geoms_with(
        commands,
        meshes,
        materials,
        &rigid.model,
        &rigid.data,
        &[],
        |ec, _gid, name| {
            ec.insert(LevelEntity);
            for (trail_name, rgb) in &trails {
                if name == *trail_name {
                    ec.insert(LabTrail::new(
                        240,
                        Color::srgb(rgb[0], rgb[1], rgb[2]),
                        0.004,
                    ));
                }
            }
        },
    );

    if !rigid.extras.muscles.is_empty() {
        spawn_muscle_meshes(commands, meshes, materials, rigid.extras.muscles.len());
    }

    for (mesh_data, offset, rgb) in &rigid.extras.static_design_meshes {
        let id = spawn_design_mesh(
            commands,
            meshes,
            materials,
            mesh_data,
            *offset,
            Color::srgb(rgb[0], rgb[1], rgb[2]),
        );
        commands.entity(id).insert(LevelEntity);
    }
}

fn spawn_soft_entities(
    commands: &mut Commands,
    meshes: &mut ResMut<Assets<Mesh>>,
    materials: &mut ResMut<Assets<StandardMaterial>>,
    soft: &SoftReplayLevel,
) {
    let bevy_mesh = build_soft_mesh(&soft.rest_positions, &soft.boundary_faces, UpAxis::PlusZ);
    let mesh_handle = meshes.add(bevy_mesh);
    let mat_handle = materials.add(StandardMaterial {
        base_color: Color::srgb(0.92, 0.44, 0.36),
        perceptual_roughness: 0.42,
        metallic: 0.05,
        ..default()
    });
    commands.spawn((
        Mesh3d(mesh_handle),
        MeshMaterial3d(mat_handle),
        Transform::from_scale(Vec3::splat(soft.render_scale)),
        SoftMeshEntity,
        LevelEntity,
    ));

    if let Some(plates) = &soft.plates {
        let s = f64::from(soft.render_scale);
        #[allow(clippy::cast_possible_truncation)]
        let half_scaled = (plates.half_extent * s) as f32;
        #[allow(clippy::cast_possible_truncation)]
        let cx = (plates.center_xy[0] * s) as f32;
        #[allow(clippy::cast_possible_truncation)]
        let cz = (plates.center_xy[1] * s) as f32;

        let plate_mat = materials.add(StandardMaterial {
            base_color: Color::srgba(0.62, 0.72, 0.84, 0.65),
            alpha_mode: AlphaMode::Blend,
            perceptual_roughness: 0.35,
            metallic: 0.4,
            ..default()
        });
        let plate_mesh = meshes.add(Cuboid::new(half_scaled * 2.0, 0.04, half_scaled * 2.0));
        #[allow(clippy::cast_possible_truncation)]
        let by = (plates.bottom_z * s) as f32 - 0.02;
        commands.spawn((
            Mesh3d(plate_mesh.clone()),
            MeshMaterial3d(plate_mat.clone()),
            Transform::from_xyz(cx, by, cz),
            LevelEntity,
        ));
        if let Some(top_frames) = &plates.top_z_frames
            && let Some(&top_z0) = top_frames.first()
        {
            #[allow(clippy::cast_possible_truncation)]
            let ty = (top_z0 * s) as f32 + 0.02;
            commands.spawn((
                Mesh3d(plate_mesh),
                MeshMaterial3d(plate_mat),
                Transform::from_xyz(cx, ty, cz),
                TopPlateEntity,
                LevelEntity,
            ));
        }
    }

    if let Some(striker_frames) = &soft.striker_frames
        && let Some((_, fist, radius)) = striker_frames.first()
    {
        #[allow(clippy::cast_possible_truncation)]
        let r_scaled = (*radius as f32) * soft.render_scale;
        let fist_mesh = meshes.add(Sphere::new(r_scaled));
        let fist_mat = materials.add(StandardMaterial {
            base_color: Color::srgb(0.28, 0.62, 0.94),
            metallic: 0.65,
            perceptual_roughness: 0.30,
            ..default()
        });
        let p = physics_to_bevy_scaled(*fist, soft.render_scale);
        commands.spawn((
            Mesh3d(fist_mesh),
            MeshMaterial3d(fist_mat),
            Transform::from_translation(p),
            StrikerFistEntity,
            LevelEntity,
        ));
    }
}

fn spawn_design_entities(
    commands: &mut Commands,
    meshes: &mut ResMut<Assets<Mesh>>,
    materials: &mut ResMut<Assets<StandardMaterial>>,
    design: &DesignLevel,
) {
    for (mesh_data, offset, rgb, translucent) in &design.meshes {
        let bevy_mesh = triangle_mesh_from_indexed(mesh_data);
        let mat = if *translucent {
            StandardMaterial {
                base_color: Color::srgba(rgb[0], rgb[1], rgb[2], 0.30),
                alpha_mode: AlphaMode::Blend,
                perceptual_roughness: 0.5,
                metallic: 0.1,
                double_sided: true,
                cull_mode: None,
                ..default()
            }
        } else {
            StandardMaterial {
                base_color: Color::srgb(rgb[0], rgb[1], rgb[2]),
                perceptual_roughness: 0.45,
                metallic: 0.25,
                double_sided: true,
                cull_mode: None,
                ..default()
            }
        };
        commands.spawn((
            Mesh3d(meshes.add(bevy_mesh)),
            MeshMaterial3d(materials.add(mat)),
            transform_from_physics(offset),
            LevelEntity,
        ));
    }
}

/// Step the active simulation or replay clock and sync Bevy transforms & soft vertex buffers.
#[allow(clippy::needless_pass_by_value, clippy::too_many_arguments)]
pub fn advance_and_sync(
    time: Res<Time>,
    mut state: ResMut<LabState>,
    mut progress: ResMut<LabProgress>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut geom_q: Query<
        (&ModelGeomIndex, &mut Transform),
        (Without<StrikerFistEntity>, Without<TopPlateEntity>),
    >,
    soft_q: Query<&Mesh3d, With<SoftMeshEntity>>,
    mut striker_q: Query<
        &mut Transform,
        (
            With<StrikerFistEntity>,
            Without<ModelGeomIndex>,
            Without<TopPlateEntity>,
        ),
    >,
    mut top_plate_q: Query<
        &mut Transform,
        (
            With<TopPlateEntity>,
            Without<ModelGeomIndex>,
            Without<StrikerFistEntity>,
        ),
    >,
) {
    let dt_wall = f64::from(time.delta_secs()).min(0.05);
    let level = state.level;
    let params = state.params.clone();
    let playing = state.playing;
    let speed = state.speed;
    let pending_steps = state.pending_steps;
    state.pending_steps = 0;

    let mut accumulator = state.accumulator;
    let mut replay_time = state.replay_time;

    let Some(mut runtime) = state.runtime.take() else {
        return;
    };

    match &mut runtime {
        LevelRuntime::Rigid(rigid) => {
            let h = rigid.model.opt.timestep.max(1e-5);
            if playing {
                let max_substeps = 40_usize;
                #[allow(clippy::cast_precision_loss)]
                let max_debt = h * (max_substeps as f64);
                accumulator = (accumulator + dt_wall * speed).min(max_debt);
                let mut steps = 0_usize;
                while accumulator >= h && steps < max_substeps {
                    step_rigid_level(level, rigid, &params);
                    accumulator -= h;
                    steps += 1;
                }
            }
            for _ in 0..pending_steps {
                step_rigid_level(level, rigid, &params);
            }

            // Sync every MuJoCo geom transform into Bevy directly from geom_xpos + geom_xmat.
            for (gidx, mut tf) in &mut geom_q {
                let gid = gidx.0;
                if gid < rigid.data.geom_xpos.len() / 3 {
                    let pos = geom_xpos(&rigid.data, gid);
                    let mat = geom_xmat(&rigid.data, gid);
                    tf.translation = vec3_from_vector(&pos);
                    tf.rotation = quat_from_physics_matrix(&mat);
                }
            }
        }
        LevelRuntime::SoftReplay(soft) => {
            if !soft.frames.is_empty() {
                #[allow(clippy::cast_precision_loss)]
                let total_dur = (soft.frames.len().saturating_sub(1) as f64) * soft.frame_dt;
                if playing {
                    replay_time += dt_wall * speed;
                    if total_dur > 1e-6 && replay_time > total_dur + 0.8 {
                        // Gentle pause at end, then loop cleanly so user can inspect repeatedly.
                        replay_time = 0.0;
                    }
                } else if pending_steps > 0 {
                    #[allow(clippy::cast_precision_loss)]
                    let inc = (pending_steps as f64) * soft.frame_dt;
                    replay_time = (replay_time + inc).min(total_dur);
                }

                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let frame_idx = if soft.frame_dt > 1e-9 && replay_time >= 0.0 {
                    ((replay_time / soft.frame_dt).floor() as usize).min(soft.frames.len() - 1)
                } else {
                    0
                };
                if let Some(frame) = soft.frames.get(frame_idx) {
                    for mesh3d in &soft_q {
                        if let Some(mut mesh) = meshes.get_mut(&mesh3d.0) {
                            apply_soft_positions(&mut mesh, frame, UpAxis::PlusZ);
                        }
                    }
                }
                if let Some(plates) = &soft.plates
                    && let Some(top_frames) = &plates.top_z_frames
                    && let Some(&top_z) = top_frames.get(frame_idx)
                {
                    #[allow(clippy::cast_possible_truncation)]
                    let ty = (top_z * f64::from(soft.render_scale)) as f32 + 0.02;
                    for mut tf in &mut top_plate_q {
                        tf.translation.y = ty;
                    }
                }
                if let Some(striker_frames) = &soft.striker_frames
                    && let Some((_, fist, _)) = striker_frames.get(frame_idx)
                {
                    let p = physics_to_bevy_scaled(*fist, soft.render_scale);
                    for mut tf in &mut striker_q {
                        tf.translation = p;
                    }
                }
            }
        }
        LevelRuntime::Design(_) => {}
    }

    let (rows, status) = evaluate_level(level, &runtime, &params);
    if status.is_passed() {
        progress.mark_completed(level);
    }
    state.telemetry = rows;
    state.status = status;
    state.accumulator = accumulator;
    state.replay_time = replay_time;
    state.runtime = Some(runtime);
}

/// Sync Hill-muscle cylinder transforms and tension-driven colors after physics stepping.
#[allow(clippy::needless_pass_by_value)]
pub fn sync_muscle_overlays(
    state: Res<LabState>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut muscle_q: Query<(
        &MuscleMeshIndex,
        &mut Transform,
        &MeshMaterial3d<StandardMaterial>,
    )>,
) {
    if let Some(LevelRuntime::Rigid(rigid)) = state.runtime.as_ref()
        && !rigid.extras.muscles.is_empty()
    {
        update_muscle_meshes(
            &rigid.model,
            &rigid.data,
            &rigid.extras.muscles,
            &mut muscle_q,
            &mut materials,
        );
    }
}

/// Draw spatial tendon wrap paths, coupled striker arm link, and stress arrows via Bevy gizmos.
#[allow(clippy::needless_pass_by_value)]
pub fn draw_level_gizmos(state: Res<LabState>, mut gizmos: Gizmos) {
    let Some(runtime) = state.runtime.as_ref() else {
        return;
    };

    match runtime {
        LevelRuntime::Rigid(rigid) => {
            if let Some((ten_name, _cyl_name)) = rigid.extras.wrap_tendon
                && let Some(tid) = tendon_id(&rigid.model, ten_name)
            {
                let adr = usize::try_from(rigid.data.ten_wrapadr[tid].max(0)).unwrap_or(0);
                let num = usize::try_from(rigid.data.ten_wrapnum[tid].max(0)).unwrap_or(0);
                let len = rigid.data.ten_length[tid];
                #[allow(clippy::cast_possible_truncation)]
                let norm = ((len - 0.35) / 0.35).clamp(0.0, 1.0) as f32;
                let color = tendon_color_ramp(norm);

                let mut pts: Vec<Vec3> = Vec::with_capacity(num);
                for i in 0..num {
                    pts.push(vec3_from_vector(&wrap_xpos(&rigid.data, adr + i)));
                }
                for (i, &p) in pts.iter().enumerate() {
                    let obj = rigid.data.wrap_obj[adr + i];
                    if i + 1 < num {
                        let next_obj = rigid.data.wrap_obj[adr + i + 1];
                        if obj >= 0 && next_obj == obj {
                            let gid = usize::try_from(obj).unwrap_or(0);
                            let center = geom_xpos(&rigid.data, gid);
                            let mat = geom_xmat(&rigid.data, gid);
                            let radius = geom_size(&rigid.model, gid).x;
                            let p1 = wrap_xpos(&rigid.data, adr + i);
                            let p2 = wrap_xpos(&rigid.data, adr + i + 1);
                            draw_cylinder_arc(
                                &mut gizmos,
                                &center,
                                &mat,
                                radius,
                                &p1,
                                &p2,
                                16,
                                Color::srgb(1.0, 0.90, 0.25),
                            );
                        } else {
                            gizmos.line(p, pts[i + 1], color);
                        }
                    }
                    gizmos.sphere(Isometry3d::from_translation(p), 0.008, color);
                }
            }
        }
        LevelRuntime::SoftReplay(soft) => {
            if let Some(striker_frames) = &soft.striker_frames
                && !striker_frames.is_empty()
            {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let idx = if soft.frame_dt > 1e-9 && state.replay_time >= 0.0 {
                    ((state.replay_time / soft.frame_dt).floor() as usize)
                        .min(striker_frames.len() - 1)
                } else {
                    0
                };
                let (pivot, fist, _) = striker_frames[idx];
                let p0 = physics_to_bevy_scaled(pivot, soft.render_scale);
                let p1 = physics_to_bevy_scaled(fist, soft.render_scale);
                gizmos.line(p0, p1, Color::srgb(0.85, 0.90, 0.96));
                gizmos.sphere(
                    Isometry3d::from_translation(p0),
                    0.06,
                    Color::srgb(0.95, 0.65, 0.20),
                );
            }
        }
        LevelRuntime::Design(design) => {
            for (origin, mag) in &design.force_arrows {
                #[allow(clippy::cast_possible_truncation)]
                let start = physics_pos(origin.x as f32, origin.y as f32, origin.z as f32);
                let arrow_len = (*mag * 0.4).clamp(3.0, 14.0);
                let end = start + Vec3::new(0.0, -arrow_len, 0.0);
                gizmos.arrow(start, end, Color::srgb(1.0, 0.30, 0.22));
            }
        }
    }
}

/// Sample motion trail points from [`LabState`]'s simulation clock (no external `PhysicsData`).
#[allow(clippy::needless_pass_by_value)]
pub fn sample_lab_trails(state: Res<LabState>, mut query: Query<(&Transform, &mut LabTrail)>) {
    let Some(LevelRuntime::Rigid(rigid)) = state.runtime.as_ref() else {
        return;
    };
    let sim_time = rigid.data.time;
    if !sim_time.is_finite() {
        return;
    }
    for (tf, mut trail) in &mut query {
        if sim_time - trail.last_sample_time >= trail.sample_interval {
            trail.last_sample_time = sim_time;
            if trail.positions.len() >= trail.max_points {
                trail.positions.pop_front();
            }
            trail.positions.push_back(tf.translation);
        }
    }
}

/// Draw alpha-faded motion trails for every active [`LabTrail`] entity.
#[allow(clippy::needless_pass_by_value)]
pub fn draw_lab_trails(mut gizmos: Gizmos, query: Query<&LabTrail>) {
    for trail in &query {
        let len = trail.positions.len();
        if len < 2 {
            continue;
        }
        let base = trail.color.to_linear();
        for i in 0..len - 1 {
            #[allow(clippy::cast_precision_loss)]
            let alpha = (i + 1) as f32 / len as f32;
            let color = Color::linear_rgba(base.red, base.green, base.blue, alpha);
            if let (Some(&a), Some(&b)) = (trail.positions.get(i), trail.positions.get(i + 1)) {
                gizmos.line(a, b, color);
            }
        }
    }
}

fn physics_to_bevy_scaled(p: [f64; 3], scale: f32) -> Vec3 {
    // UpAxis::PlusZ maps physics (x, y, z) -> Bevy (x, z, y) matching sim-bevy-soft.
    #[allow(clippy::cast_possible_truncation)]
    Vec3::new(
        p[0] as f32 * scale,
        p[2] as f32 * scale,
        p[1] as f32 * scale,
    )
}
