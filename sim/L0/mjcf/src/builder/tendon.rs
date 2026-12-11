//! Tendon processing.
//!
//! Converts MJCF `<tendon>` elements (fixed and spatial) into Model
//! tendon/wrap arrays. Handles joint resolution for fixed tendons,
//! site/geom/pulley resolution for spatial tendons, and their limits.

use sim_core::{GeomType, MjJointType, Model, TendonType, WrapType};
use tracing::warn;

use super::limits::{self, Pair};
use super::{DEFAULT_SOLIMP, DEFAULT_SOLREF, ModelBuilder, find_object, written_over};
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfTendon, MjcfTendonType, SpatialPathElement};

impl ModelBuilder {
    /// Each tendon's arrays and wraps, and its faults held for
    /// [`Self::check_tendons`], which names them at MuJoCo 3.5.0's place: a
    /// path's ([`Self::spatial_path`]; a fixed tendon's empty path or unknown
    /// joint, its unresolved joints left out of its wraps) and its limits'.
    pub(crate) fn process_tendons(&mut self, tendons: &[MjcfTendon]) {
        for (t_idx, tendon) in tendons.iter().enumerate() {
            if !tendon.name.is_empty() {
                self.tendon_name_to_id.insert(tendon.name.clone(), t_idx);
            }
            self.tendon_type.push(match tendon.tendon_type {
                MjcfTendonType::Fixed => TendonType::Fixed,
                MjcfTendonType::Spatial => TendonType::Spatial,
            });
            // The range as written, `0 0` when none, as MuJoCo stores it.
            self.tendon_range.push(tendon.range.unwrap_or((0.0, 0.0)));
            let limit = limits::resolve(
                Pair::Tendon,
                tendon.limited,
                tendon.range,
                self.compiler.autolimits,
            );
            self.tendon_limited.push(limit.limited);
            self.tendon_limit_fault.push(limit.fault);
            let force = limits::resolve(
                Pair::TendonActuatorForce,
                tendon.actuatorfrclimited,
                tendon.actuatorfrcrange,
                self.compiler.autolimits,
            );
            self.tendon_actfrc_limited.push(force.limited);
            self.tendon_actfrc_range
                .push(tendon.actuatorfrcrange.unwrap_or((0.0, 0.0)));
            self.tendon_actfrc_fault.push(force.fault);
            self.tendon_stiffness.push(tendon.stiffness.unwrap_or(0.0));
            self.tendon_damping.push(tendon.damping.unwrap_or(0.0));
            self.tendon_armature.push(tendon.armature.unwrap_or(0.0));
            self.tendon_frictionloss
                .push(tendon.frictionloss.unwrap_or(0.0));
            self.tendon_solref_fri
                .push(written_over(tendon.solreffriction, DEFAULT_SOLREF));
            self.tendon_solimp_fri
                .push(written_over(tendon.solimpfriction, DEFAULT_SOLIMP));
            self.tendon_name.push(if tendon.name.is_empty() {
                None
            } else {
                Some(tendon.name.clone())
            });
            self.tendon_group.push(tendon.group.unwrap_or(0));
            // Default tendon rgba: MuJoCo uses [0.5, 0.5, 0.5, 1.0] for unspecified.
            let default_rgba = [0.5, 0.5, 0.5, 1.0];
            self.tendon_rgba
                .push(tendon.rgba.map_or(default_rgba, |v| [v.x, v.y, v.z, v.w]));
            self.tendon_solref_lim
                .push(written_over(tendon.solref_limit, DEFAULT_SOLREF));
            self.tendon_solimp_lim
                .push(written_over(tendon.solimp_limit, DEFAULT_SOLIMP));
            self.tendon_margin.push(tendon.margin.unwrap_or(0.0));
            // S1/S3: Use parsed springlength, or sentinel [-1, -1] for auto-compute
            self.tendon_lengthspring.push(match tendon.springlength {
                Some(pair) => pair.into(),
                None => [-1.0, -1.0], // sentinel: resolved to [length0, length0] later
            });
            self.tendon_length0.push(0.0); // Computed after construction from qpos0
            self.tendon_user_raw.push(tendon.user.clone());

            let wrap_start = self.wrap_type.len();
            self.tendon_adr.push(wrap_start);

            let fault = match tendon.tendon_type {
                MjcfTendonType::Fixed => {
                    // MuJoCo 3.5.0's tendon compile: an empty path, then each
                    // wrap looked up (`user_objects.cc:6305-6309`, `:6327`),
                    // held for `check_tendons` as a spatial path's fault is.
                    // A path element, which a model built in code or read from
                    // `.mjb` can hold (`parser::tendon` refuses one as it reads
                    // a document), is a wrap after the joints, looked up as a
                    // spatial path's is (`Self::path_element`), then refused
                    // at its place in the path (`:6330-6337`); MuJoCo's spec,
                    // which takes a tendon's kind from its first wrap, holds a
                    // path of sites alone as a spatial tendon (registry
                    // D-CODE-BUILT).
                    let empty = tendon.joints.is_empty() && tendon.path_elements.is_empty();
                    let mut fault = empty.then(|| {
                        MjcfError::invalid_model(format!(
                            "tendon '{}' (id = {t_idx}): path cannot be empty",
                            tendon.name
                        ))
                    });
                    for (joint_name, coef) in &tendon.joints {
                        // The joint's id, as MuJoCo 3.5.0 stores a wrap's object
                        // (`user_model.cc:3729`).
                        let Some(jnt_idx) =
                            find_object(&self.joint_name_to_id, &self.jnt_name, joint_name)
                        else {
                            fault.get_or_insert_with(|| {
                                MjcfError::undefined(ElementKind::Joint, joint_name)
                            });
                            continue;
                        };
                        // A fixed tendon couples to its joint's first qpos
                        // component and first DOF (MuJoCo's `mj_tendon`,
                        // `engine_core_smooth.c:962-980`, read by sim-core's
                        // `mj_fwd_tendon_fixed`): for a ball joint the
                        // quaternion's w, for a free joint the position's x.
                        let jnt_type = self.jnt_type[jnt_idx];
                        if jnt_type != MjJointType::Hinge && jnt_type != MjJointType::Slide {
                            warn!(
                                "Tendon '{}' references {} joint '{}' — fixed tendons \
                                 typically use hinge/slide joints. Ball/free joint coupling \
                                 is to the first qpos component only.",
                                tendon.name,
                                match jnt_type {
                                    MjJointType::Ball => "ball",
                                    MjJointType::Free => "free",
                                    _ => "unknown",
                                },
                                joint_name
                            );
                        }
                        self.wrap_type.push(WrapType::Joint);
                        self.wrap_objid.push(jnt_idx);
                        self.wrap_prm.push(*coef);
                        self.wrap_sidesite.push(usize::MAX);
                    }
                    for (k, elem) in tendon.path_elements.iter().enumerate() {
                        let (_, reference) =
                            self.path_element(t_idx, tendon.joints.len() + k, elem);
                        if let Some(words) = reference {
                            fault.get_or_insert_with(|| MjcfError::invalid_model(words));
                        }
                    }
                    if !tendon.path_elements.is_empty() {
                        fault.get_or_insert_with(|| {
                            MjcfError::invalid_model(format!(
                                "tendon '{}' (id = {t_idx}): spatial object found in fixed path \
                                 at pos {}",
                                tendon.name,
                                tendon.joints.len()
                            ))
                        });
                    }
                    fault
                }
                MjcfTendonType::Spatial => self.spatial_path(t_idx, tendon),
            };
            self.tendon_path_fault.push(fault);
            self.tendon_num.push(self.wrap_type.len() - wrap_start);
        }
    }

    /// Path element `elem`, wrap `i` of tendon `t`, as MuJoCo 3.5.0's
    /// `mjCWrap::ResolveReferences` resolves it (`user_objects.cc:6510-6570`):
    /// its kind, object, parameter and side site (an unresolved name's object
    /// as 0, its side site as none), and the fault it meets, in MuJoCo's words
    /// — a site or a geom not found, a geom neither a sphere nor a cylinder, a
    /// side site not found (a cylinder's in MuJoCo's words for it, "unknown
    /// wrap type"), a negative pulley divisor.
    fn path_element(
        &self,
        t: usize,
        i: usize,
        elem: &SpatialPathElement,
    ) -> ((WrapType, usize, f64, usize), Option<String>) {
        match elem {
            SpatialPathElement::Site { site } => {
                let id = find_object(&self.site_name_to_id, &self.site_name, site);
                let fault = id
                    .is_none()
                    .then(|| format!("site '{site}' not found in wrap {i}"));
                ((WrapType::Site, id.unwrap_or(0), 0.0, usize::MAX), fault)
            }
            SpatialPathElement::Geom { geom, sidesite } => {
                let id = find_object(&self.geom_name_to_id, &self.geom_name, geom);
                let fault = match id {
                    None => Some(format!("geom '{geom}' not found in tendon {t}, wrap {i}")),
                    Some(g)
                        if !matches!(self.geom_type[g], GeomType::Sphere | GeomType::Cylinder) =>
                    {
                        Some(format!(
                            "geom '{geom}' in tendon {t}, wrap {i} is not sphere or cylinder"
                        ))
                    }
                    Some(_) => None,
                };
                // An empty side site is none: MuJoCo looks one up only
                // when it is written non-empty (`user_objects.cc:6545`).
                let side = sidesite
                    .as_ref()
                    .filter(|ss| !ss.is_empty())
                    .map(|ss| (ss, self.site_name_to_id.get(ss.as_str()).copied()));
                // A cylinder's missing side site: MuJoCo's first resolve has
                // made the wrap a cylinder by then, and its second, without a
                // namespace, meets that type in no case (`user_objects.cc:
                // 6268-6277`, `:6576-6578`).
                let cylinder = id.is_some_and(|g| self.geom_type[g] == GeomType::Cylinder);
                let fault = fault.or_else(|| match side {
                    Some((_, None)) if cylinder => {
                        Some(format!("unknown wrap type in tendon {t}, wrap {i}"))
                    }
                    Some((ss, None)) => Some(format!(
                        "side site '{ss}' not found in tendon {t}, wrap {i}"
                    )),
                    _ => None,
                });
                let side = side.and_then(|(_, id)| id).unwrap_or(usize::MAX);
                ((WrapType::Geom, id.unwrap_or(0), 0.0, side), fault)
            }
            SpatialPathElement::Pulley { divisor } => {
                let fault = (*divisor < 0.0)
                    .then(|| format!("pulley has negative divisor in tendon {t}, wrap {i}"));
                // A pulley names no object: MuJoCo 3.5.0's -1
                // (`user_model.cc:3729`), this crate's `usize::MAX`.
                ((WrapType::Pulley, usize::MAX, *divisor, usize::MAX), fault)
            }
        }
    }

    /// Spatial tendon `t`'s wraps, pushed as resolved (an unresolved name's
    /// object as 0, its side site as none), and the first fault MuJoCo 3.5.0's
    /// `mjCTendon::Compile` meets in it (`user_objects.cc:6290-6400`), in its
    /// order and words: an empty path, fewer than two objects, a width that is
    /// not positive; then each wrap's references in path order
    /// ([`Self::path_element`]), no wrap but pulleys; then, element by element, a negative
    /// armature, a pulley after a pulley or last, a site with no neighbour but
    /// pulleys or the path's ends, a site repeated next, a geom not between
    /// sites, a geom wrapped with armature, a joint. A joint, which a model
    /// built in code or read from `.mjb` can hold (`parser::tendon` refuses one
    /// as it reads a document), is a wrap after the path's elements, looked up
    /// with them and refused at its place (`:6399-6402`); MuJoCo's spec, which
    /// takes a tendon's kind from its first wrap, holds a path of joints alone
    /// as a fixed tendon (registry D-CODE-BUILT). Kept for [`Self::check_tendons`],
    /// which names it at MuJoCo's place. A pulley of divisor 0, which MuJoCo
    /// loads, is kept apart ([`Self::pulley_divisor_fault`]).
    fn spatial_path(&mut self, t: usize, tendon: &MjcfTendon) -> Option<MjcfError> {
        let tendon_words = |what: String| {
            MjcfError::invalid_model(format!("tendon '{}' (id = {t}): {what}", tendon.name))
        };
        let mut reference: Option<MjcfError> = None;
        let mut path: Vec<(WrapType, usize)> = Vec::new();
        for (i, elem) in tendon.path_elements.iter().enumerate() {
            let ((kind, objid, prm, side), fault) = self.path_element(t, i, elem);
            if let Some(words) = fault {
                reference.get_or_insert_with(|| MjcfError::invalid_model(words));
            }
            if let SpatialPathElement::Pulley { divisor } = elem
                && *divisor == 0.0
            {
                self.pulley_divisor_fault.get_or_insert_with(|| {
                    MjcfError::invalid_value(
                        "pulley",
                        "divisor",
                        "a pulley of divisor 0, which MuJoCo 3.5.0 loads and gives the \
                         tendon a length that is not finite (registry \
                         D-TENDON-PULLEY-DIVISOR-ZERO)",
                    )
                    .at(Location::nth(
                        ElementKind::Tendon,
                        Some(&tendon.name),
                        t,
                    ))
                });
            }
            self.wrap_type.push(kind);
            self.wrap_objid.push(objid);
            self.wrap_prm.push(prm);
            self.wrap_sidesite.push(side);
            path.push((kind, objid));
        }
        for (joint, _) in &tendon.joints {
            let i = path.len();
            let id = find_object(&self.joint_name_to_id, &self.jnt_name, joint);
            if id.is_none() {
                reference.get_or_insert_with(|| {
                    MjcfError::invalid_model(format!(
                        "joint '{joint}' not found in tendon {t}, wrap {i}"
                    ))
                });
            }
            path.push((WrapType::Joint, id.unwrap_or(0)));
        }
        let size = path.len();
        if size == 0 {
            return Some(tendon_words("path cannot be empty".to_owned()));
        }
        if size < 2 {
            return Some(tendon_words(
                "spatial path must contain at least two objects".to_owned(),
            ));
        }
        if tendon.width.is_some_and(|w| w <= 0.0) {
            return Some(MjcfError::invalid_model(format!(
                "tendon '{}' (id = {t}) must have positive width",
                tendon.name
            )));
        }
        if let Some(fault) = reference {
            return Some(fault);
        }
        // No wrap but pulleys: MuJoCo's count of references not found, 0,
        // equals the path's objects that are not pulleys (`:6280-6282`).
        if path.iter().all(|&(kind, _)| kind == WrapType::Pulley) {
            return Some(tendon_words("no attached reference found".to_owned()));
        }
        let armature = tendon.armature.unwrap_or(0.0);
        for i in 0..size {
            if armature < 0.0 {
                return Some(tendon_words(
                    "tendon armature cannot be negative".to_owned(),
                ));
            }
            let pulley = |j: usize| path[j].0 == WrapType::Pulley;
            let site = |j: usize| path[j].0 == WrapType::Site;
            match path[i].0 {
                WrapType::Pulley => {
                    if i > 0 && pulley(i - 1) {
                        return Some(tendon_words(format!("consecutive pulleys (pos {i})")));
                    }
                    if i == size - 1 {
                        return Some(tendon_words("path ends with pulley".to_owned()));
                    }
                }
                WrapType::Site => {
                    if (i == 0 || pulley(i - 1)) && (i == size - 1 || pulley(i + 1)) {
                        return Some(tendon_words(format!(
                            "site {i} needs a neighbor that is not a pulley"
                        )));
                    }
                    if i < size - 1 && site(i + 1) && path[i].1 == path[i + 1].1 {
                        return Some(tendon_words(format!("site {i} is repeated")));
                    }
                }
                // MuJoCo's words, their quote as it places it.
                WrapType::Joint => {
                    return Some(MjcfError::invalid_model(format!(
                        "tendon '{} (id = {t})': joint wrap found in spatial path at pos {i}",
                        tendon.name
                    )));
                }
                WrapType::Geom => {
                    if i == 0 || i == size - 1 || !site(i - 1) || !site(i + 1) {
                        return Some(tendon_words(format!(
                            "geom at pos {i} not bracketed by sites"
                        )));
                    }
                    if armature > 0.0 {
                        return Some(tendon_words(
                            "geom wrapping not supported by tendon armature".to_owned(),
                        ));
                    }
                }
            }
        }
        None
    }

    /// Where tendon `t` is, for an error.
    fn tendon_location(&self, t: usize) -> Location {
        Location::nth(ElementKind::Tendon, self.tendon_name[t].as_deref(), t)
    }

    /// MuJoCo 3.5.0's checks of a tendon (`mjCTendon::Compile`,
    /// `user_objects.cc:6290-6442`), tendon by tendon, one tendon's all before
    /// the next's: its user data longer than `nuser_tendon`, then its path as
    /// [`Self::process_tendons`] found it (a spatial path's size, width,
    /// references and elements, a negative armature and a geom wrapped with
    /// armature among them; a fixed path's emptiness and joints), then its
    /// range (without `limited` under `autolimits="false"`, or limited and not
    /// increasing), its actuator force range, and a spring length its class
    /// gives backwards (an element's own is refused at parse). An automatic
    /// range that does not increase is refused after the keyframes
    /// (`D-AUTO-RANGE`), and a negative frictionloss, which MuJoCo loads, last
    /// (`D-TENDON-FRICTIONLOSS`, [`check_frictionloss`]). The caller runs it
    /// after every check this crate makes before building the model, after
    /// the bodies' joints and before the free joint's; a keyframe's fault
    /// comes after it, in MuJoCo as here. It runs too where building an
    /// element MuJoCo compiles after the tendons fails
    /// ([`Self::tendon_fault_or`]).
    pub(crate) fn check_tendons(&mut self) -> Result<()> {
        for t in 0..self.tendon_type.len() {
            if let Some(nuser) = self.nuser_tendon
                && self.tendon_user_raw[t].len() > nuser
            {
                return Err(MjcfError::invalid_value(
                    "tendon",
                    "user",
                    format!("user data exceeds nuser_tendon={nuser}"),
                )
                .at(self.tendon_location(t)));
            }
            if let Some(fault) = self.tendon_path_fault[t].take() {
                return Err(fault.at(self.tendon_location(t)));
            }
            if let Some(fault) = self.tendon_limit_fault[t].filter(|&f| f.is_mujocos()) {
                return Err(fault.error(Pair::Tendon).at(self.tendon_location(t)));
            }
            if let Some(fault) = self.tendon_actfrc_fault[t].filter(|&f| f.is_mujocos()) {
                return Err(fault
                    .error(Pair::TendonActuatorForce)
                    .at(self.tendon_location(t)));
            }
            let [low, high] = self.tendon_lengthspring[t];
            if low > high {
                return Err(MjcfError::invalid_value(
                    "tendon",
                    "springlength",
                    "invalid springlength in tendon",
                )
                .at(self.tendon_location(t)));
            }
        }
        Ok(())
    }

    /// `fault`, met building an element MuJoCo 3.5.0 compiles after every
    /// tendon (an actuator, a sensor, their user data), or in its place the
    /// tendons' first fault ([`Self::check_tendons`]): MuJoCo compiles the
    /// tendons first (`user_model.cc:4956-4958`).
    pub(crate) fn tendon_fault_or(&mut self, fault: MjcfError) -> MjcfError {
        self.check_tendons().err().unwrap_or(fault)
    }
}

/// A tendon's negative frictionloss in the built `model`, written or given by
/// its class, refused (`D-TENDON-FRICTIONLOSS`, stricter): MuJoCo 3.5.0 loads
/// it and makes no friction constraint row for it
/// (`engine_core_constraint.c:737`). The caller runs it after every refusal
/// MuJoCo makes.
pub fn check_frictionloss(model: &Model) -> Result<()> {
    match (0..model.ntendon).find(|&t| model.tendon_frictionloss[t] < 0.0) {
        Some(t) => Err(MjcfError::invalid_value(
            "tendon",
            "frictionloss",
            format!(
                "negative frictionloss {}, which MuJoCo 3.5.0 loads and makes no friction row for \
                 (registry D-TENDON-FRICTIONLOSS)",
                model.tendon_frictionloss[t]
            ),
        )
        .at(Location::nth(
            ElementKind::Tendon,
            model.tendon_name[t].as_deref(),
            t,
        ))),
        None => Ok(()),
    }
}

/// A fixed tendon's negative armature in the built `model`, refused
/// (`D-TENDON-ARMATURE-NEGATIVE`): MuJoCo 3.5.0's check of the sign sits in
/// the spatial path's branch (`user_objects.cc:6342-6346`), so it loads a fixed
/// tendon's and makes an indefinite mass matrix of it, silently. The caller
/// runs it once the keyframes are resolved.
pub fn check_fixed_tendon_armature(model: &Model) -> Result<()> {
    match (0..model.ntendon)
        .find(|&t| model.tendon_type[t] == TendonType::Fixed && model.tendon_armature[t] < 0.0)
    {
        Some(t) => Err(negative_armature().at(Location::nth(
            ElementKind::Tendon,
            model.tendon_name[t].as_deref(),
            t,
        ))),
        None => Ok(()),
    }
}

/// MuJoCo's refusal of a negative tendon armature.
fn negative_armature() -> MjcfError {
    MjcfError::invalid_value("tendon", "armature", "tendon armature cannot be negative")
}
