//! Composite body expansion — generates body trees from `<composite>` elements.
//!
//! MuJoCo equivalent: `mjCComposite::Make()`, `MakeCable()`, `AddCableBody()`
//! in `user_composite.cc`, and `mjuu_updateFrame()` in `user_util.cc`.
//!
//! In MuJoCo 3.4.0, only `type="cable"` is non-deprecated. All other composite
//! types return deprecation errors matching MuJoCo's exact messages.

use nalgebra::Vector3;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::path::Path;

use super::flexcomp::{MadeFlexcomp, make_flexcomp};
use super::geom::resolve_geom_fromto;
use super::items::{Contents, Element};
use super::orientation::{
    axis_angle2quat, crossvec, dot3, frame2quat, mulquat, normvec, rot_vec_quat,
};
use crate::defaults::DefaultResolver;
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::stack::MAX_BODY_TREE_DEPTH;
use crate::types::{
    CompositeType, MjcfBody, MjcfCompiler, MjcfComposite, MjcfContactExclude, MjcfGeom,
    MjcfGeomType, MjcfJoint, MjcfJointType, MjcfSite, MjcfSkin, MjcfSkinBone, MjcfText, Prefix,
};

/// What the composites and flexcomps make beside their bodies, in the
/// walk's order.
#[derive(Debug)]
pub struct Composites {
    /// The composites' contact exclude pairs.
    pub excludes: Vec<MjcfContactExclude>,
    /// The flexcomps, each for `flexcomp::place_flexcomps`.
    pub flexcomps: Vec<MadeFlexcomp>,
    /// The skin each cable of boxes makes ([`MjcfSkin::from_cable`]).
    pub skins: Vec<MjcfSkin>,
    /// The text each cable makes, `composite_<prefix>`
    /// (`mjCComposite::MakeCable`, `user_composite.cc:257-259`; ledger L503).
    pub texts: Vec<MjcfText>,
    /// The joints the cables make, each with the type MuJoCo 3.5.0 pads a
    /// short keyframe's `qpos` by: its cable's `<joint kind="main">`'s
    /// written `type`, which the cable's own default takes
    /// (`xml_native_reader.cc:2660`) and `MakeCable` makes each joint from
    /// (`user_composite.cc:419`); a hinge where none is written, or `free`
    /// (registry D-KEYFRAME-CABLE-FREE; fix-diff FA-1).
    pub cable_joints: HashMap<String, MjcfJointType>,
}

/// Expand all composite elements in the body tree, and make each flexcomp
/// (`flexcomp::make_flexcomp`), in document order, as MuJoCo's reader makes
/// both where it meets them; a flexcomp stays in its place, for
/// `flexcomp::place_flexcomps` once the frames are composed. Returns what
/// they make beside their bodies ([`Composites`]), or the first error either
/// makes. A mesh flexcomp's file is read from `base_path`, the model's
/// directory, where its path is relative.
pub fn expand_composites(
    body: &mut MjcfBody,
    resolver: &DefaultResolver,
    compiler: &MjcfCompiler,
    base_path: Option<&Path>,
) -> Result<Composites> {
    let mut made = Made {
        composites: Composites {
            excludes: Vec::new(),
            flexcomps: Vec::new(),
            skins: Vec::new(),
            texts: Vec::new(),
            cable_joints: HashMap::new(),
        },
        resolver,
        compiler,
        base_path,
    };
    expand_composites_recursive(body, &mut made)?;
    Ok(made.composites)
}

/// What the walk makes, and what it makes flexcomps with.
struct Made<'a> {
    composites: Composites,
    resolver: &'a DefaultResolver,
    compiler: &'a MjcfCompiler,
    base_path: Option<&'a Path>,
}

/// `body`'s geoms a composite made, each `fromto` made into its pose: every
/// geom of `body` whose `fromto` is still written (`resolve::apply_defaults`
/// resolved the document's own). `frame::expand_frames` calls it for each
/// body once that body's frames are dissolved, before the bodies below it:
/// MuJoCo 3.5.0 compiles bodies one by one (`user_model.cc:4933`), each its
/// frames before its geoms (`user_objects.cc:2376-2378`, `:2427-2433`), and
/// refuses a cable's segment too short when it compiles the geom (`:3700`).
///
/// # Errors
///
/// A `fromto` [`resolve_geom_fromto`] refuses, naming the geom and its body.
pub fn resolve_made_fromtos(body: &mut MjcfBody) -> Result<()> {
    for geom in &mut body.geoms {
        if geom.fromto.is_some() {
            let name = geom.name.clone().unwrap_or_default();
            resolve_geom_fromto(geom).map_err(|e| {
                e.with_location_if_unknown(
                    Location::named(ElementKind::Geom, &name).in_body(&body.name),
                )
            })?;
        }
    }
    Ok(())
}

/// Each composite of `body` and of the bodies and frames below it made, in
/// the order the document writes them (`MjcfBody::items`), as MuJoCo 3.5.0
/// makes one when it reads it: its bodies take its place among the children
/// of the body or frame holding it, and a body written before it has its own
/// composites made first.
fn expand_composites_recursive(body: &mut MjcfBody, made: &mut Made<'_>) -> Result<()> {
    let contents = Contents::take_from_body(body);
    make_in_place(contents, &body.name, made)?.put_into_body(body);
    Ok(())
}

/// `contents`, a body's or a frame's elements in `holder`, with each
/// composite made into its bodies where it stands, and each body and frame
/// among them made the same way. An error names `holder`, the body that
/// holds the composite.
fn make_in_place(contents: Contents, holder: &str, made: &mut Made<'_>) -> Result<Contents> {
    let mut placed = Contents::default();
    for element in contents.into_elements() {
        match element {
            Element::Body(mut child) => {
                expand_composites_recursive(&mut child, made)?;
                placed.push(Element::Body(child));
            }
            Element::Frame(mut frame) => {
                let inner = Contents::take_from_frame(&mut frame);
                make_in_place(inner, holder, made)?.put_into_frame(&mut frame);
                placed.push(Element::Frame(frame));
            }
            Element::Flexcomp(flexcomp) => {
                let one = make_flexcomp(
                    &flexcomp,
                    holder,
                    made.resolver,
                    made.compiler,
                    made.base_path,
                )?;
                made.composites.flexcomps.push(one);
                placed.push(Element::Flexcomp(flexcomp));
            }
            Element::Composite(composite) => {
                let (bodies, excl) = expand_composite(&composite).map_err(|e| {
                    e.with_location_if_unknown(Location::named(ElementKind::Body, holder))
                })?;
                let pad = cable_pad_type(&composite);
                for body in bodies {
                    cable_joint_names(&body, pad, &mut made.composites.cable_joints);
                    placed.push(Element::Body(body));
                }
                made.composites.excludes.extend(excl);
                // MuJoCo makes a skin for a cable of boxes, whether or not it
                // writes a `<skin>` (`mjCComposite::MakeCable`,
                // `user_composite.cc:299-309`; measured: nskin 1).
                if composite
                    .geom
                    .as_ref()
                    .is_some_and(|g| g.geom_type == MjcfGeomType::Box)
                {
                    made.composites.skins.push(MjcfSkin {
                        name: format!("{}Skin", composite.prefix),
                        material: composite.skin_material.clone(),
                        bones: cable_bones(&composite),
                        from_cable: true,
                        ..MjcfSkin::default()
                    });
                }
                // And a text for every cable, every composite made being one
                // (`mjCComposite::MakeCable`, `user_composite.cc:257-259`),
                // its name checked among the texts when the model compiles
                // (`names::check_names`; ledger L503).
                made.composites.texts.push(MjcfText {
                    name: format!("composite_{}", composite.prefix),
                    data: format!("rope_{}", composite.prefix),
                });
            }
            other => placed.push(other),
        }
    }
    Ok(placed)
}

/// The joints `body` and its descendants hold, each with `pad`, into
/// `names`.
fn cable_joint_names(
    body: &MjcfBody,
    pad: MjcfJointType,
    names: &mut HashMap<String, MjcfJointType>,
) {
    names.extend(body.joints.iter().map(|joint| (joint.name.clone(), pad)));
    for child in &body.children {
        cable_joint_names(child, pad, names);
    }
}

/// The type MuJoCo 3.5.0 pads a short keyframe's `qpos` by for each of
/// `composite`'s joints ([`Composites::cable_joints`]).
fn cable_pad_type(composite: &MjcfComposite) -> MjcfJointType {
    match composite.joint.as_ref().and_then(|joint| joint.joint_type) {
        None | Some(MjcfJointType::Free) => MjcfJointType::Hinge,
        Some(written) => written,
    }
}

/// The bodies the bones of the skin a cable of boxes name, one a point, as
/// `mjCComposite::MakeCableBones` names them (`user_composite.cc:572-585`;
/// MuJoCo makes two bones a point, of one body, for the skin's two rows):
/// the first point's `B_first`, from the second-last point on `B_last`, and
/// between them `B_<point>`, each after the prefix. A cable of one body makes
/// no `B_last`, so MuJoCo refuses its skin (fix-diff review FA-5). Only the
/// bodies are kept; MuJoCo makes the poses, vertices and weights.
fn cable_bones(composite: &MjcfComposite) -> Vec<MjcfSkinBone> {
    let points = generate_vertices(composite).len();
    let prefix = &composite.prefix;
    (0..points)
        .map(|ix| MjcfSkinBone {
            body: if ix == 0 {
                format!("{prefix}B_first")
            } else if ix + 2 >= points {
                format!("{prefix}B_last")
            } else {
                format!("{prefix}B_{ix}")
            },
            bindpos: Vector3::zeros(),
            bindquat: nalgebra::Vector4::new(1.0, 0.0, 0.0, 0.0),
            vertid: Vec::new(),
            vertweight: Vec::new(),
        })
        .collect()
}

/// One composite's bodies and contact excludes: a cable's, or MuJoCo's
/// refusal of a deprecated type.
fn expand_composite(composite: &MjcfComposite) -> Result<(Vec<MjcfBody>, Vec<MjcfContactExclude>)> {
    let (kind, instead) = match composite.comp_type {
        CompositeType::Cable => return make_cable(composite),
        CompositeType::Particle => ("particle", "replicate"),
        CompositeType::Grid => ("grid", "flex"),
        CompositeType::Rope => ("rope", "cable"),
        CompositeType::Loop => ("loop", "flexcomp"),
        CompositeType::Cloth => ("cloth", "shell"),
    };
    Err(MjcfError::invalid_value(
        "composite",
        "type",
        format!("The \"{kind}\" composite type is deprecated. Please use \"{instead}\" instead."),
    ))
}

/// Validate cable composite constraints before generation.
/// Matches MuJoCo's `Make()` (user_composite.cc:131-193) and
/// `MakeCable()` (user_composite.cc:245-253) validation.
fn validate_cable(composite: &MjcfComposite) -> Result<()> {
    // --- Make()-level validations (before type dispatch) ---

    // Uservert/count mutual exclusion (Make:147-153).
    // If uservert is non-empty, count[0] must be 1 (the default).
    if !composite.uservert.is_empty() && composite.count[0] != 1 {
        return Err(MjcfError::invalid_model(
            "Cannot specify both vertex and count for composite",
        ));
    }

    // Uservert length must be a multiple of 3 (xyz triples)
    if !composite.uservert.is_empty() && !composite.uservert.len().is_multiple_of(3) {
        return Err(MjcfError::invalid_value(
            "composite",
            "vertex",
            "Composite vertex data must have length divisible by 3",
        ));
    }

    // Effective vertex count: uservert overrides count[0] (Make:152-153)
    #[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
    let effective_count0 = if composite.uservert.is_empty() {
        composite.count[0]
    } else {
        (composite.uservert.len() / 3) as i32
    };

    // Size validation (Make:142-144) — only when no uservert.
    // MuJoCo checks: mju_dot3(size, size) >= mjMINVAL
    if composite.uservert.is_empty() {
        let size_sq = composite.size[0] * composite.size[0]
            + composite.size[1] * composite.size[1]
            + composite.size[2] * composite.size[2];
        if size_sq < 1e-15 {
            return Err(MjcfError::invalid_value(
                "composite",
                "size",
                "Composite size is too small",
            ));
        }
    }

    // --- MakeCable()-level validations ---

    // Cable must be 1D: count[1] and count[2] must be 1 (MakeCable:245)
    if composite.count[1] != 1 || composite.count[2] != 1 {
        return Err(MjcfError::invalid_model("Cable must be one-dimensional"));
    }

    // Need at least 2 vertices (1 segment)
    if effective_count0 < 2 {
        return Err(MjcfError::invalid_value(
            "composite",
            "count",
            "Cable requires count >= 2 or at least 2 user-specified vertices",
        ));
    }

    // Its bodies (one fewer than its vertices) nest one in the next: refuse a
    // chain deeper than the loader takes before building one.
    #[allow(clippy::cast_sign_loss)] // `effective_count0 >= 2` above.
    if effective_count0 as usize - 1 > MAX_BODY_TREE_DEPTH {
        return Err(MjcfError::too_deep(MAX_BODY_TREE_DEPTH));
    }

    // Validate geom type: must be cylinder, capsule, or box (MakeCable:250-253).
    if let Some(ref geom) = composite.geom {
        match geom.geom_type {
            MjcfGeomType::Cylinder | MjcfGeomType::Capsule | MjcfGeomType::Box => {}
            _ => {
                return Err(MjcfError::invalid_value(
                    "geom",
                    "type",
                    "Cable geom type must be cylinder, capsule or box",
                ));
            }
        }
    } else {
        return Err(MjcfError::invalid_model(
            "Cable composite requires a <geom> child element",
        ));
    }

    Ok(())
}

/// Generate cable vertices from curve shapes or user-specified data.
/// Matches `MakeCable()` lines 262-288 in `user_composite.cc`.
#[allow(clippy::cast_precision_loss)] // Cable counts are small; usize→f64 is lossless in practice
fn generate_vertices(composite: &MjcfComposite) -> Vec<[f64; 3]> {
    if !composite.uservert.is_empty() {
        return composite
            .uservert
            .chunks(3)
            .map(|c| [c[0], c[1], c.get(2).copied().unwrap_or(0.0)])
            .collect();
    }

    // `composite.count[0]` is a small non-negative element count from the
    // parsed `<composite count="...">` attribute (validated >= 0 upstream).
    #[allow(clippy::cast_possible_wrap)]
    let n = composite.count[0] as usize;

    let nf = n as f64;
    (0..n)
        .map(|ix| {
            let ixf = ix as f64;
            let curve_val = |k: usize| -> f64 {
                match composite.curve[k] {
                    crate::types::CompositeShape::Line => ixf * composite.size[0] / (nf - 1.0),
                    crate::types::CompositeShape::Cos => {
                        composite.size[1] * (PI * ixf * composite.size[2] / (nf - 1.0)).cos()
                    }
                    crate::types::CompositeShape::Sin => {
                        composite.size[1] * (PI * ixf * composite.size[2] / (nf - 1.0)).sin()
                    }
                    crate::types::CompositeShape::Zero => 0.0,
                }
            };
            let v = [curve_val(0), curve_val(1), curve_val(2)];
            // Rotated by the quat as written, then stored as a float, as
            // MuJoCo's `uservert` is (`user_composite.h`); a written vertex is
            // read as one.
            let rotated = rot_vec_quat(v, composite.quat);
            // The rounding to a float is the point: MuJoCo stores the vertex as one.
            #[allow(clippy::cast_possible_truncation)]
            rotated.map(|x| f64::from(x as f32))
        })
        .collect()
}

/// `to - from` as MuJoCo computes it: a cable's vertices are floats
/// (`uservert`), so their difference is a float subtraction, then widened.
// The rounding to a float is the point: the vertices are floats.
#[allow(clippy::cast_possible_truncation)]
fn float_difference(to: [f64; 3], from: [f64; 3]) -> [f64; 3] {
    [
        f64::from(to[0] as f32 - from[0] as f32),
        f64::from(to[1] as f32 - from[1] as f32),
        f64::from(to[2] as f32 - from[2] as f32),
    ]
}

/// `mjuu_updateFrame` (`user_util.cc:620-656`), op for op: the cable's
/// moving frame carried onto `edge`, `normal` updated; returns the frame's
/// quaternion (`mjuu_frame2quat` of tangent, normal and binormal) and the
/// edge's length. The first edge takes its binormal from `tangent × tnext`
/// and keeps it as the frame's third axis; a later edge turns the normal
/// about `tprev × tangent` by the angle between them, then takes the
/// binormal as `tangent × normal`. Each vector is made unit by `normvec`,
/// which leaves one shorter than 1e-7 as it is.
fn update_frame(
    normal: &mut [f64; 3],
    edge: &[f64; 3],
    tprev: &[f64; 3],
    tnext: &[f64; 3],
    first: bool,
) -> ([f64; 4], f64) {
    let mut tangent = *edge;
    normvec(&mut tangent);
    let mut binormal;
    if first {
        binormal = crossvec(&tangent, tnext);
        normvec(&mut binormal);
        *normal = crossvec(&binormal, &tangent);
        normvec(normal);
    } else {
        binormal = crossvec(tprev, &tangent);
        let angle = normvec(&mut binormal).atan2(dot3(tprev, &tangent));
        let darboux = axis_angle2quat(&binormal, angle);
        *normal = rot_vec_quat(*normal, darboux);
        normvec(normal);
        binormal = crossvec(&tangent, normal);
        normvec(&mut binormal);
    }
    (
        frame2quat(&tangent, normal, &binormal),
        dot3(edge, edge).sqrt(),
    )
}

/// Generate cable body chain from a composite definition.
/// Matches `MakeCable()` + `AddCableBody()` in `user_composite.cc`.
#[allow(clippy::unreachable)] // unwrap_or_else fallback: bodies is non-empty after first push
fn make_cable(composite: &MjcfComposite) -> Result<(Vec<MjcfBody>, Vec<MjcfContactExclude>)> {
    validate_cable(composite)?;

    let verts = generate_vertices(composite);
    let n = verts.len(); // count[0]
    let num_bodies = n - 1; // count[0] - 1
    let prefix = &composite.prefix;

    let mut bodies: Vec<MjcfBody> = Vec::new();
    let mut excludes: Vec<MjcfContactExclude> = Vec::new();
    // `MakeCable` (`user_composite.cc:291-293`).
    let mut normal = [0.0, 1.0, 0.0];
    let mut prev_quat = [1.0, 0.0, 0.0, 0.0];

    let last_idx = num_bodies - 1;
    for ix in 0..num_bodies {
        let is_first = ix == 0;
        let is_last = ix == last_idx;
        let is_secondlast = ix + 1 == last_idx;

        // The edge and its neighbours (`AddCableBody`, `:330-344`): the
        // previous one made unit, its length kept; the next one set only
        // where this body is not the last. A cable of one body reads it
        // unset in MuJoCo (D-CABLE-ONE-BODY); here it is zero.
        let edge = float_difference(verts[ix + 1], verts[ix]);
        let mut tprev = [0.0; 3];
        let length_prev = if is_first {
            0.0
        } else {
            tprev = float_difference(verts[ix], verts[ix - 1]);
            normvec(&mut tprev)
        };
        let mut tnext = [0.0; 3];
        if !is_last {
            tnext = float_difference(verts[ix + 2], verts[ix + 1]);
            normvec(&mut tnext);
        }

        // Update moving frame
        let (this_quat, length) = update_frame(&mut normal, &edge, &tprev, &tnext, is_first);

        // The names in `AddCableBody`'s branch order (`:350-368`): `first`
        // before `secondlast`, so the first of two bodies names `B_1` as
        // the next, a body the cable does not make (it names that one
        // `B_last`), and its exclude is refused as MuJoCo refuses it.
        let (body_name, next_body_name, joint_name) = if is_first {
            (
                format!("{prefix}B_first"),
                format!("{prefix}B_{}", ix + 1),
                format!("{prefix}J_first"),
            )
        } else if is_last {
            (
                format!("{prefix}B_last"),
                format!("{prefix}B_first"),
                format!("{prefix}J_last"),
            )
        } else if is_secondlast {
            (
                format!("{prefix}B_{ix}"),
                format!("{prefix}B_last"),
                format!("{prefix}J_{ix}"),
            )
        } else {
            (
                format!("{prefix}B_{ix}"),
                format!("{prefix}B_{}", ix + 1),
                format!("{prefix}J_{ix}"),
            )
        };
        let geom_name = format!("{prefix}G{ix}");

        // Body position and orientation (`:375-389`): the first body at the
        // offset plus its float vertex, turned by the frame; each later one
        // the previous edge's length along x, turned by the conjugate of the
        // previous frame times this one (`mjuu_mulquat`, made unit).
        let (body_pos, body_quat) = if is_first {
            (
                Vector3::new(
                    composite.offset[0] + verts[ix][0],
                    composite.offset[1] + verts[ix][1],
                    composite.offset[2] + verts[ix][2],
                ),
                this_quat,
            )
        } else {
            let negquat = [prev_quat[0], -prev_quat[1], -prev_quat[2], -prev_quat[3]];
            (
                Vector3::new(length_prev, 0.0, 0.0),
                mulquat(&negquat, &this_quat),
            )
        };

        // Build geom from template; its `fromto` is made into its pose with
        // its body's turn in `expand_frames` (`resolve_made_fromtos`).
        let geom = build_cable_geom(composite, &geom_name, length).map_err(|e| {
            e.with_location_if_unknown(
                Location::named(ElementKind::Geom, &geom_name).in_body(&body_name),
            )
        })?;

        // Build joint
        let joint = build_cable_joint(composite, &joint_name, is_first);

        // Build sites — first and last body get boundary sites, in group 3
        // as MuJoCo's (`user_composite.cc:112`, `:437`), or as the
        // composite's own `<site>` gives them. For count=2 the single body
        // gets both here; MuJoCo makes one, S_first at the body's far end
        // (`:350-362`, `:436-441`).
        let boundary_site = |name: String, pos: Vector3<f64>| {
            let template = composite.site.as_ref();
            MjcfSite {
                name,
                pos: Some(pos),
                size: template.map(|t| Prefix::full(t.size)),
                group: Some(template.and_then(|t| t.group).unwrap_or(3)),
                rgba: template.and_then(|t| t.rgba).map(nalgebra::Vector4::from),
                material: template.and_then(|t| t.material.clone()),
                ..Default::default()
            }
        };
        let mut sites = Vec::new();
        if is_first {
            sites.push(boundary_site(format!("{prefix}S_first"), Vector3::zeros()));
        }
        if is_last {
            sites.push(boundary_site(
                format!("{prefix}S_last"),
                Vector3::new(length, 0.0, 0.0),
            ));
        }

        // Assemble body
        let cable_body = MjcfBody {
            name: body_name.clone(),
            pos: body_pos,
            quat: nalgebra::Vector4::from(body_quat),
            geoms: vec![geom],
            joints: joint.into_iter().collect(),
            sites,
            ..Default::default()
        };

        // Contact exclude for all except last (matching AddCableBody:429-433)
        if !is_last {
            excludes.push(MjcfContactExclude {
                name: None,
                body1: body_name.clone(),
                body2: next_body_name,
            });
        }

        prev_quat = this_quat;

        bodies.push(cable_body);
    }

    // Chain: each body a child of the one before it, nested from the last.
    let mut chain: Option<MjcfBody> = None;
    while let Some(mut body) = bodies.pop() {
        body.children.extend(chain.take());
        chain = Some(body);
    }

    Ok((chain.into_iter().collect(), excludes))
}

/// Build an `MjcfGeom` from the composite's geom template.
/// Matches `AddCableBody:392-403` in `user_composite.cc`. Its `fromto` stays
/// written until [`resolve_made_fromtos`].
///
/// # Errors
///
/// A box template's first size that is not a number, which the segment's
/// length replaces, in the reader's words.
#[allow(clippy::unreachable)] // unwrap_or_else fallback: geom presence validated by validate_cable() upstream
fn build_cable_geom(composite: &MjcfComposite, name: &str, length: f64) -> Result<MjcfGeom> {
    // geom presence validated by validate_cable() before this point
    let template = composite
        .geom
        .as_ref()
        .unwrap_or_else(|| unreachable!("geom presence validated by validate_cable()"));

    let mut geom = MjcfGeom {
        name: Some(name.to_string()),
        geom_type: Some(template.geom_type),
        size: Some(Prefix::full(template.size)),
        contype: template.contype,
        conaffinity: template.conaffinity,
        condim: template.condim,
        group: template.group,
        mass: template.mass,
        density: template.density,
        solmix: template.solmix,
        solref: template.solref,
        solimp: template.solimp,
        margin: template.margin,
        gap: template.gap,
        material: template.material.clone(),
        priority: template.priority,
        ..Default::default()
    };

    // Set rgba from template (convert [f64; 4] to Vector4)
    if let Some(rgba) = template.rgba {
        geom.rgba = Some(nalgebra::Vector4::new(rgba[0], rgba[1], rgba[2], rgba[3]));
    }

    geom.friction = template.friction;

    // Override placement based on geom type (AddCableBody:392-403)
    match template.geom_type {
        MjcfGeomType::Capsule | MjcfGeomType::Cylinder => {
            // fromto along local x-axis: [0,0,0] → [length,0,0]
            geom.fromto = Some([0.0, 0.0, 0.0, length, 0.0, 0.0]);
            // MuJoCo makes a cable's geom from the composite's own default
            // (`mjs_addGeom(body, &def[0].spec)`, `user_composite.cc:392`), not
            // from the user's classes, so no class's `pos` or `mesh` reaches it
            // beside its `fromto` (an empty mesh name names none).
            geom.pos = Some(Vector3::zeros());
            geom.mesh = Some(String::new());
        }
        MjcfGeomType::Box => {
            // Half the segment's length replaces the first size, as MuJoCo's
            // (`user_composite.cc:399-402`), whose compiler then never meets
            // it: one that is not a number is refused in the reader's words,
            // as where a `fromto` sets the place (`resolve_geom_fromto`).
            if template.size[0].is_nan() {
                return Err(MjcfError::non_finite("geom", "size", f64::NAN));
            }
            // Centered at midpoint, half-length along x
            geom.pos = Some(Vector3::new(length / 2.0, 0.0, 0.0));
            geom.size = Some(Prefix::full([
                length / 2.0,
                template.size[1],
                template.size[2],
            ]));
        }
        _ => {} // Validated earlier — unreachable
    }

    Ok(geom)
}

/// Build an `MjcfJoint` for a cable body.
/// Matches `AddCableBody:417-426` in `user_composite.cc`.
fn build_cable_joint(composite: &MjcfComposite, name: &str, is_first: bool) -> Option<MjcfJoint> {
    // `initial` is text, not a keyword (MuJoCo reads it with `ReadAttrTxt`):
    // `none` leaves the first body without a joint, `free` gives it a free
    // one, and any other text a ball, as AddCableBody does
    // (`user_composite.cc`).
    // No joint if first body and initial="none"
    if is_first && composite.initial == "none" {
        return None;
    }

    let template = composite.joint.as_ref();
    let is_free = is_first && composite.initial == "free";

    let jnt_type = if is_free {
        MjcfJointType::Free
    } else {
        MjcfJointType::Ball
    };

    // Free joints get zero damping/armature/frictionloss (MuJoCo AddCableBody:420-421)
    let (damping, armature, frictionloss) = if is_free {
        (Some(0.0), Some(0.0), Some(0.0))
    } else {
        (
            template.and_then(|t| t.damping),
            template.and_then(|t| t.armature),
            template.and_then(|t| t.frictionloss),
        )
    };

    Some(MjcfJoint {
        name: name.to_string(),
        joint_type: Some(jnt_type),
        damping,
        armature,
        frictionloss,
        group: template.and_then(|t| t.group),
        stiffness: template.and_then(|t| t.stiffness),
        limited: template.and_then(|t| t.limited),
        range: template.and_then(|t| t.range).map(|r| (r[0], r[1])),
        // Every cable joint, a free first one included, takes these from
        // the composite's joint (AddCableBody, `user_composite.cc`).
        solref_limit: template.and_then(|t| t.solreflimit),
        solimp_limit: template.and_then(|t| t.solimplimit),
        solreffriction: template.and_then(|t| t.solreffriction),
        solimpfriction: template.and_then(|t| t.solimpfriction),
        margin: template.and_then(|t| t.margin),
        ..Default::default()
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::types::{CompositeGeom, CompositeShape};

    fn make_simple_cable(count: i32) -> MjcfComposite {
        MjcfComposite {
            prefix: String::new(),
            comp_type: CompositeType::Cable,
            count: [count, 1, 1],
            offset: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
            initial: "ball".to_string(),
            curve: [
                CompositeShape::Line,
                CompositeShape::Zero,
                CompositeShape::Zero,
            ],
            size: [1.0, 0.0, 0.0],
            uservert: Vec::new(),
            joint: None,
            geom: Some(CompositeGeom {
                geom_type: MjcfGeomType::Capsule,
                size: [0.005, 0.0, 0.0],
                rgba: None,
                contype: None,
                conaffinity: None,
                condim: None,
                group: None,
                friction: None,
                mass: None,
                density: None,
                solmix: None,
                solref: None,
                solimp: None,
                margin: None,
                gap: None,
                material: None,
                priority: None,
            }),
            site: None,
            skin_material: None,
        }
    }

    #[test]
    fn validate_cable_takes_4096_bodies_and_refuses_4097() {
        // Bodies are one fewer than vertices; only the count is checked here.
        assert!(validate_cable(&make_simple_cable(4097)).is_ok());
        assert!(matches!(
            validate_cable(&make_simple_cable(4098)),
            Err(MjcfError::TooDeep { limit: 4096, .. })
        ));
    }

    #[test]
    fn test_generate_vertices_line() {
        let composite = make_simple_cable(5);
        let verts = generate_vertices(&composite);
        assert_eq!(verts.len(), 5);
        // Line from 0 to 1 in x, zero in y/z
        assert!((verts[0][0] - 0.0).abs() < 1e-10);
        assert!((verts[1][0] - 0.25).abs() < 1e-10);
        assert!((verts[4][0] - 1.0).abs() < 1e-10);
        for v in &verts {
            assert!((v[1]).abs() < 1e-10);
            assert!((v[2]).abs() < 1e-10);
        }
    }

    #[test]
    fn test_make_cable_body_count() {
        let composite = make_simple_cable(5);
        let (bodies, excludes) = make_cable(&composite).unwrap();
        // Should produce one root body with 3 nested children (4 bodies total)
        assert_eq!(bodies.len(), 1); // One root (B_first)
        assert_eq!(excludes.len(), 3); // 4 bodies - 1 = 3 exclude pairs

        // Count total bodies in chain
        fn count_bodies(body: &MjcfBody) -> usize {
            1 + body.children.iter().map(count_bodies).sum::<usize>()
        }
        assert_eq!(count_bodies(&bodies[0]), 4);
    }

    #[test]
    fn test_make_cable_naming() {
        let composite = make_simple_cable(5);
        let (bodies, _) = make_cable(&composite).unwrap();

        // Collect all body names
        fn collect_names(body: &MjcfBody, names: &mut Vec<String>) {
            names.push(body.name.clone());
            for child in &body.children {
                collect_names(child, names);
            }
        }
        let mut names = Vec::new();
        collect_names(&bodies[0], &mut names);

        assert_eq!(names, vec!["B_first", "B_1", "B_2", "B_last"]);
    }

    #[test]
    fn test_make_cable_minimum_count() {
        let composite = make_simple_cable(2);
        let (bodies, excludes) = make_cable(&composite).unwrap();

        // count=2 → 1 body that is both first AND last
        fn count_bodies(body: &MjcfBody) -> usize {
            1 + body.children.iter().map(count_bodies).sum::<usize>()
        }
        assert_eq!(count_bodies(&bodies[0]), 1);
        assert_eq!(excludes.len(), 0);

        // The single body should have BOTH S_first and S_last sites
        assert_eq!(bodies[0].sites.len(), 2);
        assert_eq!(bodies[0].sites[0].name, "S_first");
        assert_eq!(bodies[0].sites[1].name, "S_last");
    }

    #[test]
    fn test_validate_cable_too_few() {
        let composite = make_simple_cable(1);
        assert!(validate_cable(&composite).is_err());
    }

    #[test]
    fn test_validate_cable_multi_dim() {
        let mut composite = make_simple_cable(5);
        composite.count = [5, 5, 1];
        assert!(validate_cable(&composite).is_err());
    }

    #[test]
    fn test_deprecated_types() {
        let mut body = MjcfBody::default();
        body.composites.push(MjcfComposite {
            prefix: String::new(),
            comp_type: CompositeType::Rope,
            count: [5, 1, 1],
            offset: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
            initial: "ball".to_string(),
            curve: [CompositeShape::Zero; 3],
            size: [1.0, 0.0, 0.0],
            uservert: Vec::new(),
            joint: None,
            geom: None,
            site: None,
            skin_material: None,
        });
        let resolver = DefaultResolver::from_model(&crate::types::MjcfModel::default()).unwrap();
        let result = expand_composites(&mut body, &resolver, &MjcfCompiler::default(), None);
        assert!(result.is_err());
        let err = result.unwrap_err().to_string();
        assert!(err.contains("rope"));
        assert!(err.contains("deprecated"));
    }
}
