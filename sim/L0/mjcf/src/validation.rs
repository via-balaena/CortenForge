//! MJCF validation utilities.
//!
//! Validates the kinematic structure and physical properties of parsed MJCF.

use std::collections::{HashMap, HashSet};

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::stack::MAX_BODY_TREE_DEPTH;
use crate::types::{
    InertiaFromGeom, MjcfBody, MjcfFrame, MjcfGeom, MjcfGeomType, MjcfInertial, MjcfModel,
    MjcfOption, MjcfTendon, MjcfTendonType, MjcfTexture, MjcfTextureType, SpatialPathElement,
    TfAuto,
};

/// Validation result containing the flattened body tree structure.
#[derive(Debug)]
pub struct ValidationResult {
    /// All body names in topological order (parents before children).
    pub sorted_bodies: Vec<String>,
    /// Map from body name to parent body name.
    pub body_parent: HashMap<String, String>,
    /// Map from body name to child body names.
    pub body_children: HashMap<String, Vec<String>>,
    /// All joint names.
    pub joint_names: Vec<String>,
    /// Map from joint name to body name.
    pub joint_to_body: HashMap<String, String>,
    /// All actuator names.
    pub actuator_names: Vec<String>,
}

/// Validate MJCF simulation options.
///
/// MuJoCo 3.5.0's reader checks no `<option>` number but
/// `actuatorgroupdisable`'s groups (`xml_native_reader.cc:1181-1229`), and its
/// compiler none. This refuses a
/// timestep that is not positive (`D-OPTION-TIMESTEP`), the numbers it reads
/// below that are not finite (an option built in code: a document's are
/// refused as they are read, `D-NONFINITE`), and a `regularization` or
/// `friction_smoothing`, which are this crate's own, that is not positive.
///
/// # Errors
///
/// Returns an error if any option value is invalid.
pub fn validate_option(option: &MjcfOption) -> Result<()> {
    let finite = |attribute: &str, value: f64| -> Result<()> {
        if value.is_finite() {
            Ok(())
        } else {
            Err(MjcfError::non_finite("option", attribute, value))
        }
    };
    let positive = |attribute: &str, value: f64| -> Result<()> {
        finite(attribute, value)?;
        if value > 0.0 {
            Ok(())
        } else {
            Err(MjcfError::invalid_value(
                "option",
                attribute,
                format!("must be positive, got {value}"),
            ))
        }
    };

    positive("timestep", option.timestep)?;
    finite("tolerance", option.tolerance)?;
    finite("impratio", option.impratio)?;
    positive("regularization", option.regularization)?;
    positive("friction_smoothing", option.friction_smoothing)?;
    for &v in option.gravity.iter() {
        finite("gravity", v)?;
    }
    for &v in option.wind.iter() {
        finite("wind", v)?;
    }
    finite("density", option.density)?;
    finite("viscosity", option.viscosity)?;
    finite("o_margin", option.o_margin)?;
    Ok(())
}

/// Validate an MJCF model, as the loader validates it.
///
/// The model is checked once every element has its class and its frames and
/// composites are expanded, before `discardvisual` and `fusestatic` remove
/// any element (MuJoCo 3.5.0 checks names before it fuses or discards,
/// measured). The result describes that model, the bodies a frame or a
/// composite makes among its bodies.
///
/// This checks:
/// - Each `nuser_` size at least -1, after the tree's depth and before the
///   rest (a parsed `<size>`'s are refused while parsing)
/// - No name repeated within a kind (`names::check_names`; a mesh's and a
///   height field's written names first, `mesh::check_written_names`, then
///   the names the meshes and height fields take from their files,
///   `mesh::name_assets`, both before the classes are applied)
/// - Each mesh's written vertex and face counts, after the names
///   (`mesh::check_written_counts`)
/// - Each pair's condim one of 1, 3, 4 or 6, then the geoms it names, after
///   the assets (a geom named "" only where the model has no unnamed geom)
/// - Each geom's height field (a height-field geom names one, no other geom
///   does), then its size (a primitive's that names a mesh once it is
///   fitted, as the model is built), and each site's type and size, after
///   the pairs
/// - Actuators reference valid joints
/// - An inertial's mass and diagonal inertia finite (if present)
/// - Valid simulation options
/// - Tendons reference valid joints, sites and geoms, with valid parameters
/// - A body and frame tree no deeper than the loader takes
/// - Each mesh or SDF geom names a mesh, after the rest (the loader checks
///   it as it builds the model)
///
/// A geom's condim is checked when the model is built
/// ([`crate::model_from_mjcf`]), not here.
///
/// A mesh flexcomp's file is read here, as the flexcomp is made, with no
/// model directory: a relative path is read from `meshdir` or `assetdir`
/// (from the process's working directory where that directory is relative
/// too), and refused where neither is written, which
/// [`crate::model_from_mjcf`], given the model's directory, reads from it.
///
/// # Errors
///
/// Returns an error if validation fails, or if the model is refused before
/// it (an unknown class, an element its frame or composite refuses).
pub fn validate(model: &MjcfModel) -> Result<ValidationResult> {
    crate::stack::on_large_stack(|| {
        check_tree_depth(&model.worldbody)?;
        let front = crate::builder::front_end(model, None)?;
        check_geom_meshes(&front.mjcf)?;
        Ok(front.checked)
    })
}

/// [`validate`]'s checks after the names, on a model whose classes are
/// applied, whose frames and composites are expanded and whose names are
/// checked (`builder::front_end`).
pub fn validate_resolved(model: &MjcfModel) -> Result<ValidationResult> {
    // The options first, whose checks MuJoCo does not make.
    validate_option(&model.option)?;
    let mut joint_names = HashSet::new();

    let mut sorted_bodies = Vec::new();
    let mut body_parent: HashMap<String, String> = HashMap::new();
    let mut body_children: HashMap<String, Vec<String>> = HashMap::new();
    let mut joint_to_body: HashMap<String, String> = HashMap::new();
    let mut all_joint_names = Vec::new();

    // Traverse body tree
    fn traverse_body(
        body: &MjcfBody,
        parent_name: Option<&str>,
        joint_names: &mut HashSet<String>,
        sorted_bodies: &mut Vec<String>,
        body_parent: &mut HashMap<String, String>,
        body_children: &mut HashMap<String, Vec<String>>,
        joint_to_body: &mut HashMap<String, String>,
        all_joint_names: &mut Vec<String>,
    ) -> Result<()> {
        sorted_bodies.push(body.name.clone());

        // Set parent relationship
        if let Some(parent) = parent_name {
            body_parent.insert(body.name.clone(), parent.to_string());
            body_children
                .entry(parent.to_string())
                .or_default()
                .push(body.name.clone());
        }

        // Initialize children list
        body_children.entry(body.name.clone()).or_default();

        // Each named joint, for the references below
        for joint in &body.joints {
            if !joint.name.is_empty() {
                joint_names.insert(joint.name.clone());
                joint_to_body.insert(joint.name.clone(), body.name.clone());
                all_joint_names.push(joint.name.clone());
            }
        }

        // An inertial's mass and diagonal moments are finite (a negative one
        // is refused once the model is built: `negative_inertial_fault`).
        if let Some(ref inertial) = body.inertial {
            let at = || Location::named(ElementKind::Body, &body.name);
            if !inertial.mass.is_finite() {
                return Err(MjcfError::non_finite("inertial", "mass", inertial.mass).at(at()));
            }
            if let Some(diag) = inertial.diaginertia
                && let Some(v) = diag.iter().find(|v| !v.is_finite())
            {
                return Err(MjcfError::non_finite("inertial", "diaginertia", *v).at(at()));
            }
        }

        // Recurse to children
        for child in &body.children {
            traverse_body(
                child,
                Some(&body.name),
                joint_names,
                sorted_bodies,
                body_parent,
                body_children,
                joint_to_body,
                all_joint_names,
            )?;
        }

        Ok(())
    }

    // Traverse from worldbody children (worldbody itself is not included)
    for body in &model.worldbody.children {
        traverse_body(
            body,
            None, // Root bodies have no parent (worldbody is implicit)
            &mut joint_names,
            &mut sorted_bodies,
            &mut body_parent,
            &mut body_children,
            &mut joint_to_body,
            &mut all_joint_names,
        )?;
    }

    // After the body and joint names: the assets each geom
    // names (`IndexAssets`), then the pairs, then the textures, then the
    // bodies from the world down, a body's geoms, then its sites, then its
    // children (each order measured on a document with two faults).
    check_indexed_assets(model)?;
    check_pairs(model)?;
    check_textures(model)?;
    check_sizes(model)?;

    // Collect site names from body tree for actuator validation.
    let mut site_names_set = HashSet::new();
    fn collect_site_names(body: &MjcfBody, names: &mut HashSet<String>) {
        for site in &body.sites {
            names.insert(site.name.clone());
        }
        for child in &body.children {
            collect_site_names(child, names);
        }
    }
    for site in &model.worldbody.sites {
        site_names_set.insert(site.name.clone());
    }
    for body in &model.worldbody.children {
        collect_site_names(body, &mut site_names_set);
    }

    // Check actuators
    let mut all_actuator_names = Vec::new();
    for (i, actuator) in model.actuators.iter().enumerate() {
        let at = || Location::nth(ElementKind::Actuator, Some(&actuator.name), i);
        if !actuator.name.is_empty() {
            all_actuator_names.push(actuator.name.clone());
        }

        // Check that joint reference is valid
        if let Some(ref joint_name) = actuator.joint
            && !joint_names.contains(joint_name)
        {
            return Err(MjcfError::undefined(ElementKind::Joint, joint_name).at(at()));
        }

        // Check that site reference is valid
        if let Some(ref site_name) = actuator.site
            && !site_names_set.contains(site_name.as_str())
        {
            return Err(MjcfError::undefined(ElementKind::Site, site_name).at(at()));
        }

        // Check that refsite reference is valid
        if let Some(ref refsite_name) = actuator.refsite
            && !site_names_set.contains(refsite_name.as_str())
        {
            return Err(MjcfError::undefined(ElementKind::Site, refsite_name).at(at()));
        }

        // Check mutual exclusivity of transmission targets
        let target_count = [
            actuator.joint.is_some(),
            actuator.tendon.is_some(),
            actuator.site.is_some(),
            actuator.body.is_some(),
        ]
        .iter()
        .filter(|&&v| v)
        .count();
        if target_count > 1 {
            return Err(
                MjcfError::conflicting("actuator", &["joint", "tendon", "site", "body"]).at(at()),
            );
        }
    }

    check_tendons(model)?;

    Ok(ValidationResult {
        sorted_bodies,
        body_parent,
        body_children,
        joint_names: all_joint_names,
        joint_to_body,
        actuator_names: all_actuator_names,
    })
}

/// Refuses a tree of bodies and frames below `worldbody` deeper than
/// [`MAX_BODY_TREE_DEPTH`], counting each body and each frame as a level,
/// read without recursing: every pass after it recurses once per level.
pub fn check_tree_depth(worldbody: &MjcfBody) -> Result<()> {
    enum Node<'a> {
        Body(&'a MjcfBody),
        Frame(&'a MjcfFrame),
    }
    let mut stack: Vec<(Node<'_>, usize)> = vec![(Node::Body(worldbody), 0)];
    while let Some((node, depth)) = stack.pop() {
        if depth > MAX_BODY_TREE_DEPTH {
            return Err(MjcfError::too_deep(MAX_BODY_TREE_DEPTH));
        }
        let (bodies, frames) = match node {
            Node::Body(b) => (&b.children, &b.frames),
            Node::Frame(f) => (&f.bodies, &f.frames),
        };
        stack.extend(bodies.iter().map(|b| (Node::Body(b), depth + 1)));
        stack.extend(frames.iter().map(|f| (Node::Frame(f), depth + 1)));
    }
    Ok(())
}

/// The first body below the world, in the builder's order, whose
/// `<inertial>` writes a negative mass or diagonal moment: refused as
/// `D-INERTIAL-NEGATIVE`, where MuJoCo 3.5.0 raises each to `boundmass` or
/// `boundinertia` and checks the raised values (`user_objects.cc:2451-2469`).
/// None under `inertiafromgeom="true"`, where MuJoCo keeps an `<inertial>`
/// only on a body none of whose geoms it selects, which the builder finds
/// (`ModelBuilder::kept_negative_inertial`). The loader takes it from the
/// document, every body as written, and returns it after the keyframes, with
/// this crate's other refusals MuJoCo does not make.
pub fn negative_inertial_fault(model: &MjcfModel) -> Option<MjcfError> {
    if model.compiler.inertiafromgeom == InertiaFromGeom::True {
        return None;
    }
    bodies_in_order(&model.worldbody)
        .into_iter()
        .skip(1)
        .find_map(|(id, _, body)| {
            let error = negative_inertial_error(body.inertial.as_ref()?)?;
            Some(error.at(Location::nth(ElementKind::Body, body_name(body, id), id)))
        })
}

/// `D-INERTIAL-NEGATIVE`'s refusal of `inertial`, where it writes a
/// negative mass or diagonal moment ([`negative_inertial_fault`]).
pub fn negative_inertial_error(inertial: &MjcfInertial) -> Option<MjcfError> {
    if inertial.mass < 0.0 {
        Some(MjcfError::invalid_value(
            "inertial",
            "mass",
            format!(
                "must not be negative, got {} (MuJoCo raises it to boundmass, \
                 D-INERTIAL-NEGATIVE)",
                inertial.mass
            ),
        ))
    } else if inertial
        .diaginertia
        .is_some_and(|d| d.iter().any(|&moment| moment < 0.0))
    {
        Some(MjcfError::invalid_value(
            "inertial",
            "diaginertia",
            "diagonal elements must be non-negative (MuJoCo raises them to \
             boundinertia, D-INERTIAL-NEGATIVE)",
        ))
    } else {
        None
    }
}

/// The bodies from the world down, each with its id and the id of its first
/// geom, numbered as the builder numbers them: the world 0, each body before
/// its children, a body's geoms before its children's.
fn bodies_in_order(world: &MjcfBody) -> Vec<(usize, usize, &MjcfBody)> {
    let mut out = Vec::new();
    let mut stack = vec![world];
    let mut geom_id = 0;
    while let Some(body) = stack.pop() {
        out.push((out.len(), geom_id, body));
        geom_id += body.geoms.len();
        stack.extend(body.children.iter().rev());
    }
    out
}

/// A geom's location as the builder gives it: by its name or its id, in its
/// body by name or id.
fn geom_at(geom: &MjcfGeom, geom_id: usize, body: &MjcfBody, body_id: usize) -> Location {
    Location::nth(ElementKind::Geom, geom.name.as_deref(), geom_id).within_nth(
        ElementKind::Body,
        body_name(body, body_id),
        body_id,
    )
}

/// A body's name in a location: the world's is `world`, an unnamed body has
/// none.
fn body_name(body: &MjcfBody, body_id: usize) -> Option<&str> {
    if body_id == 0 {
        Some("world")
    } else {
        Some(body.name.as_str()).filter(|n| !n.is_empty())
    }
}

/// Every asset a geom names exists, then every skin's material, as MuJoCo
/// 3.5.0's `IndexAssets` checks them before it compiles a body
/// (`user_model.cc:1883-1938`, called at `:4899`; an empty name names none).
/// A geom's: its mesh whatever its type, then its material, its mesh's where
/// it names none (`mjCGeom::get_material`), then its height field. Where
/// `discardvisual` deletes the materials first (`:4891-4896`), a geom's own
/// material is no longer named and a skin's is looked up as the skin is
/// compiled (`skin::check_skins`); a name the document defines, which MuJoCo
/// then refuses ("object not found"), is taken (registry
/// `D-DISCARDVISUAL-REFERENCE`). Then, unless `discardvisual`, the values
/// the sites, tendons and materials took from their classes
/// ([`check_class_assets`]).
fn check_indexed_assets(model: &MjcfModel) -> Result<()> {
    let meshes: HashMap<&str, Option<&str>> = model
        .meshes
        .iter()
        .map(|m| (m.name.as_str(), m.material.as_deref()))
        .collect();
    let hfields: HashSet<&str> = model.hfields.iter().map(|h| h.name.as_str()).collect();
    let materials: HashSet<&str> = model.materials.iter().map(|m| m.name.as_str()).collect();
    let discard = model.compiler.discardvisual;
    let named = |n: Option<&str>| n.filter(|n| !n.is_empty()).map(str::to_string);
    for (body_id, first_geom, body) in bodies_in_order(&model.worldbody) {
        for (k, geom) in body.geoms.iter().enumerate() {
            let at = || geom_at(geom, first_geom + k, body, body_id);
            let mesh = named(geom.mesh.as_deref());
            if let Some(m) = mesh.as_ref().filter(|m| !meshes.contains_key(m.as_str())) {
                return Err(MjcfError::undefined(ElementKind::Mesh, m).at(at()));
            }
            let own = named(geom.material.as_deref()).filter(|_| !discard);
            let material = own.or_else(|| {
                mesh.as_ref()
                    .and_then(|m| named(meshes.get(m.as_str()).copied().flatten()))
            });
            if let Some(m) = material.filter(|m| !materials.contains(m.as_str())) {
                return Err(MjcfError::undefined(ElementKind::Material, m).at(at()));
            }
            if let Some(h) = named(geom.hfield.as_deref()).filter(|h| !hfields.contains(h.as_str()))
            {
                return Err(MjcfError::undefined(ElementKind::Hfield, h).at(at()));
            }
        }
    }
    if !discard {
        for (i, skin) in model.skins.iter().enumerate() {
            if let Some(m) =
                named(skin.material.as_deref()).filter(|m| !materials.contains(m.as_str()))
            {
                let name = Some(skin.name.as_str()).filter(|n| !n.is_empty());
                return Err(
                    MjcfError::undefined(ElementKind::Material, m).at(Location::nth(
                        ElementKind::Skin,
                        name,
                        i,
                    )),
                );
            }
        }
        check_class_assets(model, &materials)?;
    }
    Ok(())
}

/// Each site's, then each tendon's, then each material's CLASS value: the
/// material its class's site and tendon name, and the textures its class's
/// material names, role by role. MuJoCo makes each of these elements from its
/// class's (the `mjCSite`, `mjCTendon` and `mjCMaterial` constructors,
/// `user_objects.cc:3853-3861`, `:6076-6089`, `:5467-5478`) and its look-up
/// before the bodies reads what it took, before the element's own value is
/// read (`user_model.cc:1941-1985`): a class's name no material or texture
/// has is refused there, even where the element writes another (review
/// round 1's RA-1). A site a composite makes, which names no class here
/// (`resolve` names every written site's), MuJoCo makes from the composite's
/// own `<site>` (`mjs_addSite(body, &def[0].spec)`, `user_composite.cc:437`),
/// so its own material is the one read (fix-diff review FW-1). The element's
/// own value is looked up again once every element is compiled
/// ([`check_late_asset_references`]).
fn check_class_assets(model: &MjcfModel, materials: &HashSet<&str>) -> Result<()> {
    let resolver = crate::defaults::DefaultResolver::from_model(model)?;
    let unknown = |name: Option<&str>| {
        name.filter(|n| !n.is_empty() && !materials.contains(n))
            .map(str::to_owned)
    };
    let mut site_id = 0;
    for (body_id, _, body) in bodies_in_order(&model.worldbody) {
        for site in &body.sites {
            let material = match site.class.as_deref() {
                Some(class) => resolver
                    .class(Some(class))?
                    .site
                    .as_ref()
                    .and_then(|s| s.material.as_deref()),
                None => site.material.as_deref(),
            };
            if let Some(m) = unknown(material) {
                let name = Some(site.name.as_str()).filter(|n| !n.is_empty());
                let at = Location::nth(ElementKind::Site, name, site_id).within_nth(
                    ElementKind::Body,
                    body_name(body, body_id),
                    body_id,
                );
                return Err(MjcfError::undefined(ElementKind::Material, m).at(at));
            }
            site_id += 1;
        }
    }
    for (i, tendon) in model.tendons.iter().enumerate() {
        let class = resolver.class(tendon.class.as_deref())?;
        if let Some(m) = unknown(class.tendon.as_ref().and_then(|t| t.material.as_deref())) {
            let name = Some(tendon.name.as_str()).filter(|n| !n.is_empty());
            let at = Location::nth(ElementKind::Tendon, name, i);
            return Err(MjcfError::undefined(ElementKind::Material, m).at(at));
        }
    }
    let textures: HashSet<&str> = model.textures.iter().map(|t| t.name.as_str()).collect();
    for (i, material) in model.materials.iter().enumerate() {
        let class = resolver.class(material.class.as_deref())?;
        let missing = class.material.as_ref().and_then(|m| {
            m.textures
                .iter()
                .flatten()
                .find(|t| !t.is_empty() && !textures.contains(t.as_str()))
        });
        if let Some(t) = missing {
            let at = Location::nth(ElementKind::Material, Some(material.name.as_str()), i);
            return Err(MjcfError::undefined(ElementKind::Texture, t.clone()).at(at));
        }
    }
    Ok(())
}

/// Every site's material, then every tendon's, then each material's
/// textures, role by role, as MuJoCo 3.5.0's `IndexAssets` checks them once
/// every element is compiled, the sensors included (`user_model.cc:4976`):
/// the element's own value, which MuJoCo reads as it compiles it; the look-up
/// before the bodies read its class's, or a composite's site's own
/// ([`check_class_assets`]). Where `discardvisual`
/// deleted the materials and the textures, a site's or a tendon's material
/// is still looked up and a material's textures are not; a name the document
/// defines is taken (registry `D-DISCARDVISUAL-REFERENCE`). An empty name
/// names none.
///
/// # Errors
///
/// [`MjcfError::UndefinedReference`] for the first name no material or
/// texture has.
pub fn check_late_asset_references(model: &MjcfModel) -> Result<()> {
    let materials: HashSet<&str> = model.materials.iter().map(|m| m.name.as_str()).collect();
    let unknown = |name: Option<&str>| {
        name.filter(|n| !n.is_empty() && !materials.contains(n))
            .map(str::to_owned)
    };
    let mut site_id = 0;
    for (body_id, _, body) in bodies_in_order(&model.worldbody) {
        for site in &body.sites {
            if let Some(m) = unknown(site.material.as_deref()) {
                let at = Location::nth(
                    ElementKind::Site,
                    Some(site.name.as_str()).filter(|n| !n.is_empty()),
                    site_id,
                )
                .within_nth(ElementKind::Body, body_name(body, body_id), body_id);
                return Err(MjcfError::undefined(ElementKind::Material, m).at(at));
            }
            site_id += 1;
        }
    }
    for (i, tendon) in model.tendons.iter().enumerate() {
        if let Some(m) = unknown(tendon.material.as_deref()) {
            let at = Location::nth(
                ElementKind::Tendon,
                Some(tendon.name.as_str()).filter(|n| !n.is_empty()),
                i,
            );
            return Err(MjcfError::undefined(ElementKind::Material, m).at(at));
        }
    }
    if model.compiler.discardvisual {
        return Ok(());
    }
    let textures: HashSet<&str> = model.textures.iter().map(|t| t.name.as_str()).collect();
    for (i, material) in model.materials.iter().enumerate() {
        let missing = material
            .textures
            .iter()
            .flatten()
            .find(|t| !t.is_empty() && !textures.contains(t.as_str()));
        if let Some(t) = missing {
            let at = Location::nth(ElementKind::Material, Some(material.name.as_str()), i);
            return Err(MjcfError::undefined(ElementKind::Texture, t.clone()).at(at));
        }
    }
    Ok(())
}

/// Each texture as MuJoCo 3.5.0's compiler checks it before it opens a file
/// (`mjCTexture::Compile`, `user_objects.cc:5339-5450`), in order, after the
/// pairs and before any body, as MuJoCo compiles its textures
/// (`user_model.cc:4929`): none where `discardvisual` deletes them first
/// (`:4891-4896`). A texture's file is not opened (ledger L501). MuJoCo
/// compiles the meshes in the same step and names a mesh's fault before a
/// texture's (`:4692-4697`); this crate builds the meshes later, so of the
/// two it names the texture's (ledger L353).
fn check_textures(model: &MjcfModel) -> Result<()> {
    if model.compiler.discardvisual {
        return Ok(());
    }
    for (i, texture) in model.textures.iter().enumerate() {
        if let Some(reason) = texture_fault(texture) {
            return Err(MjcfError::invalid_model(reason).at(Location::nth(
                ElementKind::Texture,
                Some(&texture.name),
                i,
            )));
        }
    }
    Ok(())
}

/// What MuJoCo refuses of `texture` before it opens a file: a builtin's
/// width below 1 (a cube's or skybox's, whose height is six widths, at
/// `i32::MAX / 6` or above), a 2d builtin's height below 1, and a builtin's
/// size at or past `i64::MAX` over its channels (MuJoCo divides by a
/// `nchannel` of 0, which reads as too large on arm64, measured: refused
/// here wherever it is not positive); else, with no file, a 2d texture and a
/// cube or skybox with no cube file. A builtin is not made, so one too large
/// to allocate, which MuJoCo refuses, loads here (registry `D-TEXTURE`).
fn texture_fault(texture: &MjcfTexture) -> Option<&'static str> {
    let two_d = texture.texture_type == MjcfTextureType::TwoD;
    if texture.builtin {
        if texture.width < 1 || (!two_d && texture.width >= i32::MAX / 6) {
            return Some("Invalid width of builtin texture");
        }
        if two_d && texture.height < 1 {
            return Some("Invalid height of builtin texture");
        }
        let height = if two_d {
            texture.height
        } else {
            6 * texture.width
        };
        let size = i64::from(texture.width) * i64::from(height);
        let too_large = texture.nchannel <= 0 || size >= i64::MAX / i64::from(texture.nchannel);
        return too_large.then_some("Builtin texture too large");
    }
    let named = |file: &Option<String>| file.as_deref().is_some_and(|f| !f.is_empty());
    if named(&texture.file) {
        None
    } else if two_d {
        Some("Cannot load 2D texture from separate files, texture")
    } else if !texture.cubefiles.iter().any(named) {
        Some("No cubefiles_ defined in cube or skybox texture")
    } else {
        None
    }
}

/// Each `nuser_` size this crate keeps at least -1, in the order MuJoCo
/// 3.5.0's reader reads them (`xml_native_reader.cc:1408-1430`), for a model
/// whose `<size>` was not parsed: a parsed one's are refused while parsing
/// (`parser::options::parse_size_attrs`).
pub fn check_user_sizes(model: &MjcfModel) -> Result<()> {
    let sizes = [
        ("body", model.nuser_body),
        ("jnt", model.nuser_jnt),
        ("geom", model.nuser_geom),
        ("site", model.nuser_site),
        ("tendon", model.nuser_tendon),
        ("actuator", model.nuser_actuator),
        ("sensor", model.nuser_sensor),
    ];
    match sizes.into_iter().find(|&(_, n)| n < -1) {
        Some((suffix, n)) => Err(MjcfError::invalid_value(
            "size",
            format!("nuser_{suffix}"),
            format!("must be >= -1, got {n}"),
        )),
        None => Ok(()),
    }
}

/// Each `<pair>` in order, as MuJoCo 3.5.0 compiles pairs, after the names
/// and the assets and before any body (`user_model.cc:4903`): its condim,
/// one of 1, 3, 4 or 6 (`mjCPair::Compile`, `user_objects.cc:5666-5669`),
/// then its two geoms, which the model names (`:5618-5638`). A geom named
/// "", which MuJoCo binds to an unnamed geom (registry `D-PAIR-NO-GEOM`), is
/// refused here only where the model has none, as MuJoCo refuses it; else
/// after the keyframes (`builder::contact::check_pair_geom_names`).
fn check_pairs(model: &MjcfModel) -> Result<()> {
    let geoms: HashSet<&str> = bodies_in_order(&model.worldbody)
        .into_iter()
        .flat_map(|(_, _, body)| &body.geoms)
        .filter_map(|geom| geom.name.as_deref().filter(|name| !name.is_empty()))
        .collect();
    let unnamed = bodies_in_order(&model.worldbody)
        .into_iter()
        .flat_map(|(_, _, body)| &body.geoms)
        .any(|geom| geom.name.as_deref().is_none_or(str::is_empty));
    for (i, pair) in model.contact.pairs.iter().enumerate() {
        let at = || Location::nth(ElementKind::Pair, pair.name.as_deref(), i);
        if pair.condim.is_some_and(|c| !matches!(c, 1 | 3 | 4 | 6)) {
            return Err(MjcfError::invalid_model("invalid condim in contact pair").at(at()));
        }
        for geom in [&pair.geom1, &pair.geom2] {
            if geom.is_empty() && unnamed {
                continue;
            }
            if !geoms.contains(geom.as_str()) {
                return Err(MjcfError::undefined(ElementKind::Geom, geom).at(at()));
            }
        }
    }
    Ok(())
}

/// Each geom's height field and size, then each site's type and size, body
/// by body from the world down, as MuJoCo 3.5.0 compiles a body's geoms,
/// then its sites, then its children.
fn check_sizes(model: &MjcfModel) -> Result<()> {
    for (body_id, first_geom, body) in bodies_in_order(&model.worldbody) {
        for (k, geom) in body.geoms.iter().enumerate() {
            let at = || geom_at(geom, first_geom + k, body, body_id);
            check_geom_hfield(geom, at)?;
            check_geom_size(geom, model.compiler.fitaabb, at)?;
        }
        for site in &body.sites {
            crate::builder::geom::check_site(site).map_err(|e| {
                e.with_location_if_unknown(
                    Location::named(ElementKind::Site, &site.name).within_nth(
                        ElementKind::Body,
                        body_name(body, body_id),
                        body_id,
                    ),
                )
            })?;
        }
    }
    Ok(())
}

/// Each mesh or SDF geom names a mesh ([`check_geom_mesh`]), body by body
/// from the world down: [`validate`]'s, after every other check it makes.
/// The loader checks a mesh geom's as it builds the geom, where it did before
/// Rigid-loading PR RL-9d, and an SDF geom's as it checks each body
/// (`builder::body`'s `check_geom`), after the geom's condim (ledger L353).
fn check_geom_meshes(model: &MjcfModel) -> Result<()> {
    for (body_id, first_geom, body) in bodies_in_order(&model.worldbody) {
        for (k, geom) in body.geoms.iter().enumerate() {
            check_geom_mesh(geom, || geom_at(geom, first_geom + k, body, body_id))?;
        }
    }
    Ok(())
}

/// A mesh or SDF geom's mesh as MuJoCo 3.5.0 checks it: the geom names one
/// (`mjCGeom::Compile`, `user_objects.cc:3656-3659`; an empty name names
/// none). A named mesh the model lacks was refused before
/// ([`check_indexed_assets`]).
fn check_geom_mesh(geom: &MjcfGeom, at: impl Fn() -> Location) -> Result<()> {
    let needs_one = matches!(geom.geom_type, Some(MjcfGeomType::Mesh | MjcfGeomType::Sdf));
    let names_one = geom.mesh.as_deref().is_some_and(|m| !m.is_empty());
    if needs_one && !names_one {
        return Err(MjcfError::invalid_model("mesh geom must have valid meshid").at(at()));
    }
    Ok(())
}

/// A geom's height field as MuJoCo 3.5.0 checks it, before the geom's
/// size: a height-field geom names one and no other geom does
/// (`mjCGeom::Compile`, `user_objects.cc:3661-3664`; an empty name names
/// none). MuJoCo checks a geom's condim and a mesh or SDF geom's mesh first
/// (`:3651-3659`); sim-mjcf checks them later (`builder::body::check_bodies`,
/// the builder's `resolve_geom_asset_links`), so a geom with one of those
/// faults and this one is refused for this one, where MuJoCo names the
/// other (`refusal_order.rs` `HFIELD_COSTS`); the resolve pass refuses a
/// `fromto` before this, and the parser a size that is not finite, both of
/// which MuJoCo checks after this (ledger L353).
fn check_geom_hfield(geom: &MjcfGeom, at: impl Fn() -> Location) -> Result<()> {
    let is_one = geom.geom_type == Some(MjcfGeomType::Hfield);
    let names_one = geom.hfield.as_deref().is_some_and(|h| !h.is_empty());
    if is_one != names_one {
        return Err(MjcfError::invalid_model("hfield geom must have valid hfieldid").at(at()));
    }
    Ok(())
}

/// Check a geom's size: finite, then as MuJoCo 3.5.0's `checksize`
/// ([`checksize`], on the size its `fromto` gave).
///
/// Rejects NaN or ±Inf in the `size` at the validation boundary so
/// that downstream mass/volume computation, mesh construction, and collision
/// code can assume finite geometry (a non-finite `fromto` is refused where the
/// resolve pass resolves it, `resolve_geom_fromto`). MuJoCo first fits a
/// sphere, capsule, cylinder, ellipsoid or box that names a mesh to the
/// mesh (`FitGeom`, `user_objects.cc:3739`), replacing its size, and checks
/// the fitted size: the builder fits it and checks that
/// (`builder::fit`, `process_geom`), so its written size is not checked
/// here. MuJoCo refuses a plane or height field that names a mesh, in the
/// words of its `fitaabb` mode (`user_mesh.cc:1008-1009`, `:1047`), and so
/// does this; a plane in a moving body it refuses first, as not static,
/// where this names the mesh (ledger L353).
/// Other numeric fields
/// (orientation, friction, density, solver params) are out of scope here;
/// mass/inertia have separate validation
/// paths via the inertial check, and the rest are deferred as a follow-up
/// audit candidate.
fn check_geom_size(geom: &MjcfGeom, fitaabb: bool, at: impl Fn() -> Location) -> Result<()> {
    // A geom's `fromto` is its pose and size already (the resolve pass refuses
    // a non-finite one).
    let size = geom.size.map_or([0.0; 3], |s| s.over([0.0; 3]));
    if let Some(v) = size.iter().find(|v| !v.is_finite()) {
        return Err(MjcfError::non_finite("geom", "size", *v).at(at()));
    }
    let kind = geom.geom_type.unwrap_or(MjcfGeomType::Sphere);
    if !matches!(kind, MjcfGeomType::Mesh | MjcfGeomType::Sdf)
        && geom.mesh.as_deref().is_some_and(|m| !m.is_empty())
    {
        if matches!(kind, MjcfGeomType::Plane | MjcfGeomType::Hfield) {
            let reason = if fitaabb {
                "invalid fittype in mesh"
            } else {
                "invalid geom type in fitting mesh"
            };
            return Err(MjcfError::invalid_value("geom", "type", reason).at(at()));
        }
        return Ok(());
    }
    checksize(kind, size).map_err(|e| e.at(at()))
}

/// MuJoCo 3.5.0's `checksize` (`user_objects.cc:152-167`): a plane's third
/// size, and each of the first `mjGEOMINFO[type]` sizes of any other type
/// (`user_objects.h:77`: a sphere 1, a capsule or cylinder 2, an ellipsoid or
/// box 3, a mesh, height field or SDF none), above 0, a place neither the
/// geom nor its class writes being MuJoCo's 0. The error has no location.
pub fn checksize(kind: MjcfGeomType, size: [f64; 3]) -> Result<()> {
    let places = match kind {
        MjcfGeomType::Plane => {
            if size[2] <= 0.0 {
                return Err(MjcfError::invalid_value(
                    "geom",
                    "size",
                    "plane size(3) must be positive",
                ));
            }
            0
        }
        MjcfGeomType::Sphere => 1,
        MjcfGeomType::Capsule | MjcfGeomType::Cylinder => 2,
        MjcfGeomType::Ellipsoid | MjcfGeomType::Box => 3,
        MjcfGeomType::Mesh | MjcfGeomType::Hfield | MjcfGeomType::Sdf => 0,
    };
    if let Some(i) = (0..places).find(|&i| size[i] <= 0.0) {
        return Err(MjcfError::invalid_value(
            "geom",
            "size",
            format!("size {i} must be positive"),
        ));
    }
    Ok(())
}

/// Each tendon's references to joints, sites and geoms, and its parameters.
fn check_tendons(model: &MjcfModel) -> Result<()> {
    // Collect joint, site, and geom names from the body tree (joints/sites/geoms
    // are nested inside MjcfBody, not top-level on MjcfModel).
    let mut joint_names = HashSet::new();
    let mut site_names = HashSet::new();
    let mut geom_names = HashSet::new();
    fn collect_names(
        body: &MjcfBody,
        joints: &mut HashSet<String>,
        sites: &mut HashSet<String>,
        geoms: &mut HashSet<String>,
    ) {
        for joint in &body.joints {
            joints.insert(joint.name.clone());
        }
        for site in &body.sites {
            sites.insert(site.name.clone());
        }
        for geom in &body.geoms {
            if let Some(ref name) = geom.name {
                geoms.insert(name.clone());
            }
        }
        for child in &body.children {
            collect_names(child, joints, sites, geoms);
        }
    }
    // Collect from worldbody itself (may have sites/geoms) and all children
    collect_names(
        &model.worldbody,
        &mut joint_names,
        &mut site_names,
        &mut geom_names,
    );

    for (i, tendon) in model.tendons.iter().enumerate() {
        let checked = match tendon.tendon_type {
            MjcfTendonType::Fixed => validate_fixed_tendon(tendon, i, &joint_names),
            MjcfTendonType::Spatial => validate_spatial_tendon(tendon, &site_names, &geom_names),
        }
        .and_then(|()| validate_tendon_params(tendon));
        checked.map_err(|e| {
            e.with_location_if_unknown(Location::nth(ElementKind::Tendon, Some(&tendon.name), i))
        })?;
    }
    Ok(())
}

/// Validate a fixed tendon: joints must exist and coefficients must be finite.
fn validate_fixed_tendon(
    tendon: &MjcfTendon,
    index: usize,
    joint_names: &HashSet<String>,
) -> Result<()> {
    if tendon.joints.is_empty() {
        return Err(MjcfError::invalid_model(
            "fixed tendon has no joint entries",
        ));
    }
    for (joint_name, coef) in &tendon.joints {
        if !joint_names.contains(joint_name.as_str()) {
            return Err(MjcfError::undefined(ElementKind::Joint, joint_name));
        }
        if !coef.is_finite() {
            return Err(
                MjcfError::non_finite("joint", "coef", *coef).at(Location::named(
                    ElementKind::Joint,
                    joint_name,
                )
                .within_nth(ElementKind::Tendon, Some(&tendon.name), index)),
            );
        }
    }
    Ok(())
}

/// Validate a spatial tendon: path structure, adjacency rules, and name resolution.
fn validate_spatial_tendon(
    tendon: &MjcfTendon,
    site_names: &HashSet<String>,
    geom_names: &HashSet<String>,
) -> Result<()> {
    let site_count = tendon
        .path_elements
        .iter()
        .filter(|e| matches!(e, SpatialPathElement::Site { .. }))
        .count();

    // Rule 3: must have at least 2 sites
    if site_count < 2 {
        return Err(MjcfError::invalid_model(format!(
            "spatial tendon needs at least 2 sites, has {site_count}"
        )));
    }

    // Rule 1: path must start and end with a Site
    if let Some(first) = tendon.path_elements.first()
        && !matches!(first, SpatialPathElement::Site { .. })
    {
        return Err(MjcfError::invalid_model(
            "spatial tendon path must start with a Site element",
        ));
    }
    if let Some(last) = tendon.path_elements.last()
        && !matches!(last, SpatialPathElement::Site { .. })
    {
        return Err(MjcfError::invalid_model(
            "spatial tendon path must end with a Site element",
        ));
    }

    // Rules 2, 6: validate element adjacency
    for (i, elem) in tendon.path_elements.iter().enumerate() {
        match elem {
            SpatialPathElement::Geom { .. } => {
                // Rule 2: every Geom must be immediately followed by a Site
                let next = tendon.path_elements.get(i + 1);
                if !matches!(next, Some(SpatialPathElement::Site { .. })) {
                    return Err(MjcfError::invalid_model(format!(
                        "spatial tendon: Geom element at position {i} \
                         must be immediately followed by a Site element"
                    )));
                }
            }
            SpatialPathElement::Pulley { divisor } => {
                // Rule 7: divisor must be positive
                if *divisor <= 0.0 {
                    return Err(MjcfError::invalid_value(
                        "pulley",
                        "divisor",
                        format!("Pulley at position {i} has non-positive divisor {divisor}"),
                    ));
                }
                // Rule 6: Pulley must not be immediately followed by a Geom
                let next = tendon.path_elements.get(i + 1);
                if matches!(next, Some(SpatialPathElement::Geom { .. })) {
                    return Err(MjcfError::invalid_model(format!(
                        "spatial tendon: Pulley at position {i} \
                         must not be immediately followed by a Geom element"
                    )));
                }
            }
            SpatialPathElement::Site { .. } => {}
        }
    }

    // Rule 8: each pulley-delimited branch must contain at least 2 sites (warning)
    {
        let mut branch_start = 0;
        let mut branch_idx = 0usize;
        for (i, elem) in tendon.path_elements.iter().enumerate() {
            if matches!(elem, SpatialPathElement::Pulley { .. }) {
                let branch_sites = tendon.path_elements[branch_start..i]
                    .iter()
                    .filter(|e| matches!(e, SpatialPathElement::Site { .. }))
                    .count();
                if branch_sites < 2 {
                    tracing::warn!(
                        "Spatial tendon '{}': branch {} (elements {}..{}) \
                         has fewer than 2 sites",
                        tendon.name,
                        branch_idx,
                        branch_start,
                        i
                    );
                }
                branch_start = i + 1;
                branch_idx += 1;
            }
        }
        // Final branch (after last pulley or entire path if no pulleys)
        let branch_sites = tendon.path_elements[branch_start..]
            .iter()
            .filter(|e| matches!(e, SpatialPathElement::Site { .. }))
            .count();
        if branch_sites < 2 {
            tracing::warn!(
                "Spatial tendon '{}': branch {} (elements {}..) \
                 has fewer than 2 sites",
                tendon.name,
                branch_idx,
                branch_start
            );
        }
    }

    // Rule 4: all referenced names must resolve
    for elem in &tendon.path_elements {
        match elem {
            SpatialPathElement::Site { site } => {
                if !site_names.contains(site.as_str()) {
                    return Err(MjcfError::undefined(ElementKind::Site, site));
                }
            }
            SpatialPathElement::Geom { geom, sidesite } => {
                if !geom_names.contains(geom.as_str()) {
                    return Err(MjcfError::undefined(ElementKind::Geom, geom));
                }
                if let Some(ss) = sidesite
                    && !site_names.contains(ss.as_str())
                {
                    return Err(MjcfError::undefined(ElementKind::Site, ss));
                }
            }
            SpatialPathElement::Pulley { .. } => {}
        }
    }

    Ok(())
}

/// Validate tendon physical parameters, as the tendon's class leaves them:
/// frictionloss, a limited range, the spring length. A negative stiffness or
/// damping loads, as MuJoCo
/// 3.5.0 loads and applies it (`engine_passive.c:453-473`). A negative
/// frictionloss is refused (`D-TENDON-FRICTIONLOSS`, stricter): MuJoCo loads
/// it and makes no constraint row for it (`engine_core_constraint.c:737`).
fn validate_tendon_params(tendon: &MjcfTendon) -> Result<()> {
    let frictionloss = tendon.frictionloss.unwrap_or(0.0);
    if frictionloss < 0.0 {
        return Err(MjcfError::invalid_value(
            "tendon",
            "frictionloss",
            format!("negative frictionloss {frictionloss}"),
        ));
    }
    // A limited range that does not increase, or none, and a spring length
    // whose low is above its high, as MuJoCo 3.5.0 refuses them, in its order
    // (`user_objects.cc:6418-6421`, `:6438-6441`): the range where this
    // crate checked it before book L21, a spring length a class gives once
    // the class is applied, after the actuators' references (main refused a
    // class's at parse, used or not; an element's own is still refused at
    // parse). Ledger L353 holds the orders this leaves unlike MuJoCo's.
    if tendon.limited == Some(TfAuto::True) && !tendon.range.is_some_and(|(lo, hi)| lo < hi) {
        return Err(MjcfError::invalid_value(
            "tendon",
            "range",
            "invalid limits in tendon",
        ));
    }
    if let Some((low, high)) = tendon.springlength
        && low > high
    {
        return Err(MjcfError::invalid_value(
            "tendon",
            "springlength",
            "invalid springlength in tendon",
        ));
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::types::{MjcfActuator, MjcfGeom, MjcfGeomType, MjcfInertial, MjcfJoint, Prefix};
    use nalgebra::Vector3;

    fn make_simple_model() -> MjcfModel {
        MjcfModel::new("test").with_body(
            MjcfBody::new("base")
                .with_geom(MjcfGeom::sphere(0.1))
                .with_child(
                    MjcfBody::new("link1")
                        .with_joint(MjcfJoint::hinge("joint1", Vector3::z()))
                        .with_geom(MjcfGeom::sphere(0.05)),
                ),
        )
    }

    #[test]
    fn test_valid_model() {
        let model = make_simple_model();
        let result = validate(&model).expect("should validate");

        assert_eq!(result.sorted_bodies, vec!["base", "link1"]);
        assert_eq!(result.joint_names, vec!["joint1"]);
        assert_eq!(result.body_parent.get("link1"), Some(&"base".to_string()));
    }

    #[test]
    fn test_duplicate_body() {
        let model = MjcfModel::new("test")
            .with_body(MjcfBody::new("duplicate"))
            .with_body(MjcfBody::new("duplicate"));

        let result = validate(&model);
        assert!(matches!(
            result,
            Err(MjcfError::DuplicateName {
                kind: ElementKind::Body,
                ..
            })
        ));
    }

    #[test]
    fn test_duplicate_joint() {
        let model = MjcfModel::new("test").with_body(
            MjcfBody::new("base")
                .with_joint(MjcfJoint::hinge("j1", Vector3::z()))
                .with_child(
                    MjcfBody::new("link1").with_joint(MjcfJoint::hinge("j1", Vector3::z())), // Duplicate
                ),
        );

        let result = validate(&model);
        assert!(matches!(
            result,
            Err(MjcfError::DuplicateName {
                kind: ElementKind::Joint,
                ..
            })
        ));
    }

    #[test]
    fn test_actuator_invalid_joint() {
        let model = MjcfModel::new("test")
            .with_body(MjcfBody::new("base").with_joint(MjcfJoint::hinge("joint1", Vector3::z())))
            .with_actuator(MjcfActuator::motor("motor1", "nonexistent_joint"));

        let result = validate(&model);
        assert!(matches!(
            result,
            Err(MjcfError::UndefinedReference {
                kind: ElementKind::Joint,
                ..
            })
        ));
    }

    #[test]
    fn test_invalid_mass() {
        let model = MjcfModel::new("test").with_body(MjcfBody {
            name: "base".to_string(),
            inertial: Some(MjcfInertial {
                mass: -1.0, // Invalid
                ..Default::default()
            }),
            ..Default::default()
        });

        assert!(validate(&model).is_ok());
        assert!(matches!(
            negative_inertial_fault(&model),
            Some(MjcfError::InvalidValue { ref attribute, .. }) if attribute == "mass"
        ));
    }

    #[test]
    fn test_invalid_inertia() {
        let model = MjcfModel::new("test").with_body(MjcfBody {
            name: "base".to_string(),
            inertial: Some(MjcfInertial {
                mass: 1.0,
                diaginertia: Some(Vector3::new(-0.1, 0.2, 0.3)), // Invalid negative
                ..Default::default()
            }),
            ..Default::default()
        });

        assert!(validate(&model).is_ok());
        assert!(matches!(
            negative_inertial_fault(&model),
            Some(MjcfError::InvalidValue { ref attribute, .. }) if attribute == "diaginertia"
        ));
    }

    #[test]
    fn test_nested_bodies() {
        let model = MjcfModel::new("test").with_body(
            MjcfBody::new("root")
                .with_child(MjcfBody::new("level1a").with_child(MjcfBody::new("level2")))
                .with_child(MjcfBody::new("level1b")),
        );

        let result = validate(&model).expect("should validate");

        assert_eq!(result.sorted_bodies.len(), 4);
        assert_eq!(result.sorted_bodies[0], "root");

        // Check parent relationships
        assert_eq!(result.body_parent.get("level1a"), Some(&"root".to_string()));
        assert_eq!(result.body_parent.get("level1b"), Some(&"root".to_string()));
        assert_eq!(
            result.body_parent.get("level2"),
            Some(&"level1a".to_string())
        );
    }

    #[test]
    fn test_empty_model() {
        let model = MjcfModel::new("empty");
        let result = validate(&model);
        assert!(result.is_ok());
    }

    // ========================================================================
    // Option validation tests
    // ========================================================================

    #[test]
    fn test_option_validation_valid() {
        let option = MjcfOption::default();
        assert!(validate_option(&option).is_ok());
    }

    #[test]
    fn test_option_validation_invalid_timestep() {
        let mut option = MjcfOption::default();

        // Negative timestep
        option.timestep = -0.001;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::InvalidValue { attribute, .. }) if attribute == "timestep"
        ));

        // Zero timestep
        option.timestep = 0.0;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::InvalidValue { attribute, .. }) if attribute == "timestep"
        ));

        // NaN timestep
        option.timestep = f64::NAN;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::NonFinite { attribute, .. }) if attribute == "timestep"
        ));
    }

    /// Values MuJoCo 3.5.0 loads (measured), which this crate refused before
    /// Rigid-loading PR RL-7d.
    #[test]
    fn values_mujoco_loads_are_taken() {
        let taken: [(&str, fn(&mut MjcfOption)); 9] = [
            ("timestep 2", |o| o.timestep = 2.0),
            ("iterations 0", |o| o.iterations = 0),
            ("tolerance 0", |o| o.tolerance = 0.0),
            ("tolerance -1e-8", |o| o.tolerance = -1e-8),
            ("impratio 0", |o| o.impratio = 0.0),
            ("impratio -1", |o| o.impratio = -1.0),
            ("density -1", |o| o.density = -1.0),
            ("viscosity -0.1", |o| o.viscosity = -0.1),
            ("all at once", |o| {
                o.iterations = 0;
                o.tolerance = -1.0;
                o.impratio = 0.0;
                o.density = -1.0;
            }),
        ];
        for (case, set) in taken {
            let mut option = MjcfOption::default();
            set(&mut option);
            assert!(validate_option(&option).is_ok(), "{case}");
        }
    }

    /// An option built in code is refused a number that is not finite.
    #[test]
    fn a_number_that_is_not_finite_is_refused() {
        let refused: [(&str, fn(&mut MjcfOption)); 6] = [
            ("o_margin", |o| o.o_margin = f64::NAN),
            ("tolerance", |o| o.tolerance = f64::NAN),
            ("impratio", |o| o.impratio = f64::INFINITY),
            ("density", |o| o.density = f64::NEG_INFINITY),
            ("viscosity", |o| o.viscosity = f64::NAN),
            ("timestep", |o| o.timestep = f64::INFINITY),
        ];
        for (name, set) in refused {
            let mut option = MjcfOption::default();
            set(&mut option);
            assert!(
                matches!(validate_option(&option), Err(MjcfError::NonFinite { attribute, .. }) if attribute == name),
                "{name}"
            );
        }
    }

    #[test]
    fn test_option_validation_invalid_gravity() {
        let mut option = MjcfOption::default();
        option.gravity = Vector3::new(f64::NAN, 0.0, -9.81);

        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::NonFinite { attribute, .. }) if attribute == "gravity"
        ));
    }

    #[test]
    fn test_option_validation_invalid_solver_tuning() {
        let mut option = MjcfOption::default();

        // regularization
        option.regularization = -1.0;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::InvalidValue { attribute, .. }) if attribute == "regularization"
        ));
        option.regularization = 0.0;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::InvalidValue { attribute, .. }) if attribute == "regularization"
        ));
        option.regularization = 1e-6; // restore

        // friction_smoothing
        option.friction_smoothing = 0.0;
        assert!(matches!(
            validate_option(&option),
            Err(MjcfError::InvalidValue { attribute, .. }) if attribute == "friction_smoothing"
        ));
    }

    // ========================================================================
    // Geom-finite validation tests
    // ========================================================================

    fn body_with_geom(name: &str, geom: MjcfGeom) -> MjcfBody {
        MjcfBody::new(name).with_geom(geom)
    }

    /// Asserts that `model` is refused for a non-finite `attribute` of an
    /// unnamed geom in `body`.
    fn assert_geom_non_finite(model: &MjcfModel, attribute: &str, body: &str) {
        let err = validate(model).unwrap_err();
        assert!(
            matches!(&err, MjcfError::NonFinite { element, attribute: a, .. }
                if element == "geom" && a == attribute),
            "{err}"
        );
        // An unnamed geom is named by its id (`geom #0`) where its size is
        // checked, by its body alone where the resolve pass refuses its
        // `fromto`.
        let text = err.to_string();
        assert!(
            text.contains("(geom") && text.ends_with(&format!(" in body '{body}')")),
            "{err}"
        );
    }

    #[test]
    fn test_invalid_geom_sphere_nan() {
        let model =
            MjcfModel::new("test").with_body(body_with_geom("base", MjcfGeom::sphere(f64::NAN)));
        assert_geom_non_finite(&model, "size", "base");
    }

    #[test]
    fn test_invalid_geom_box_nan() {
        let model = MjcfModel::new("test").with_body(body_with_geom(
            "base",
            MjcfGeom::box_shape(Vector3::new(1.0, f64::NAN, 1.0)),
        ));
        assert_geom_non_finite(&model, "size", "base");
    }

    #[test]
    fn test_invalid_geom_capsule_pos_inf() {
        let model = MjcfModel::new("test").with_body(body_with_geom(
            "base",
            MjcfGeom::capsule(f64::INFINITY, 0.5),
        ));
        assert_geom_non_finite(&model, "size", "base");
    }

    #[test]
    fn test_invalid_geom_cylinder_neg_inf() {
        // Build a cylinder via the size vec directly (no constructor sugar).
        let cylinder = MjcfGeom {
            geom_type: Some(MjcfGeomType::Cylinder),
            size: Prefix::new(&[0.1, f64::NEG_INFINITY]),
            ..Default::default()
        };
        let model = MjcfModel::new("test").with_body(body_with_geom("base", cylinder));
        assert_geom_non_finite(&model, "size", "base");
    }

    #[test]
    fn test_invalid_geom_fromto_nan() {
        let geom = MjcfGeom {
            geom_type: Some(MjcfGeomType::Cylinder),
            size: Prefix::new(&[0.1, 0.5]),
            fromto: Some([0.0, 0.0, 0.0, 1.0, f64::NAN, 0.0]),
            ..Default::default()
        };
        let model = MjcfModel::new("test").with_body(body_with_geom("base", geom));
        assert_geom_non_finite(&model, "fromto", "base");
    }

    #[test]
    fn test_invalid_geom_in_nested_body() {
        // Deep-nested body with a NaN geom is still caught.
        let model = MjcfModel::new("test").with_body(MjcfBody::new("root").with_child(
            MjcfBody::new("link1").with_child(body_with_geom("link2", MjcfGeom::sphere(f64::NAN))),
        ));
        assert_geom_non_finite(&model, "size", "link2");
    }

    #[test]
    fn test_invalid_geom_on_worldbody() {
        // Worldbody-anchored geoms (e.g., ground planes) are also validated.
        let mut model = MjcfModel::new("test");
        model.worldbody.geoms.push(MjcfGeom::sphere(f64::NAN));
        assert_geom_non_finite(&model, "size", "world");
    }

    #[test]
    fn test_valid_geoms_pass() {
        // Mixed geom types with finite dimensions across nested bodies + worldbody.
        let mut model = MjcfModel::new("test").with_body(
            MjcfBody::new("base")
                .with_geom(MjcfGeom::sphere(0.1))
                .with_geom(MjcfGeom::box_shape(Vector3::new(0.2, 0.3, 0.4)))
                .with_child(MjcfBody::new("link1").with_geom(MjcfGeom::capsule(0.05, 0.5))),
        );
        model
            .worldbody
            .geoms
            .push(MjcfGeom::box_shape(Vector3::new(10.0, 10.0, 0.01)));
        assert!(validate(&model).is_ok());
    }
}
