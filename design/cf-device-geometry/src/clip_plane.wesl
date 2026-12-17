// cf-device-geometry fit-viz rung 1 — centerline-anchored clip-plane
// fragment shader (WESL for Bevy 0.20+). Discards fragments on the kept-OUT
// side of the plane before the standard PBR forward path runs; everything else
// is the stock bevy_pbr forward fragment (mirrors `bevy_pbr/src/render/pbr.wesl`,
// minus the prepass/deferred, meshlet, OIT, visibility-dither, and forward-decal
// branches — none of which the consumer binaries use). Lifted from
// cf-device-design per `docs/SIM_DECOUPLE_PHASE_3_RECON.md` §2.5.d so
// cf-device-design and cf-sim-research share one clip-plane stack.
//
// The plane is in RENDER-FRAME meters (the same UpAxis::PlusZ + RenderScale
// space the rendered meshes live in). Conversion from physics frame → render
// frame happens at the uniform-push boundary (Rust side,
// `update_clip_plane_uniform`), so this shader does a single dot-product +
// sign test per fragment.

import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{alpha_discard, apply_pbr_lighting, main_pass_post_lighting_processing},
    pbr_types::STANDARD_MATERIAL_FLAGS_UNLIT_BIT,
    forward_io::{VertexOutput, FragmentOutput},
};

struct ClipPlane {
    // .xyz = unit normal (render-frame), .w = dot(origin, normal).
    // Plane equation: dot(world_pos, normal) - w = 0.
    // Kept half is dot(world_pos, normal) - w >= 0.
    plane: vec4<f32>,
    // Non-zero = clipping enabled. Zero = pass-through (no discard
    // test); the kept half is the entire world.
    enabled: u32,
}

// `constants::MATERIAL_BIND_GROUP` is Bevy 0.20's WESL shader constant for
// the active material bind group index.
@group(constants::MATERIAL_BIND_GROUP) @binding(100) var<uniform> clip: ClipPlane;

@fragment
fn fragment(
    in: VertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    if (clip.enabled != 0u) {
        let signed_distance = dot(in.world_position.xyz, clip.plane.xyz) - clip.plane.w;
        if (signed_distance < 0.0) {
            discard;
        }
    }

    var pbr_input = pbr_input_from_standard_material(in, is_front);
    pbr_input.material.base_color = alpha_discard(
        pbr_input.material.flags,
        pbr_input.material.alpha_cutoff,
        pbr_input.material.base_color,
    );

    var out: FragmentOutput;
    if ((pbr_input.material.flags & STANDARD_MATERIAL_FLAGS_UNLIT_BIT) == 0u) {
        out.color = apply_pbr_lighting(pbr_input);
    } else {
        out.color = pbr_input.material.base_color;
    }
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
