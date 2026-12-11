//! Equality constraint processing.
//!
//! Converts MJCF `<equality>` elements (connect, weld, joint, distance, tendon,
//! flex) and a flexcomp's edge equality into Model arrays. Handles body/joint/geom/tendon name resolution, polynomial
//! coefficient packing, and default parameter application.
//!
//! Constraints are processed in **XML document order** (not grouped by type),
//! matching MuJoCo's semantics. The [`MjcfEquality::order`] vec records the
//! insertion sequence from the parser; we iterate it here.

use std::collections::HashMap;

use nalgebra::Vector3;

use super::{DEFAULT_SOLIMP, DEFAULT_SOLREF, ModelBuilder, find_object, written_over};
use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{
    EqualityKind, MjcfConnect, MjcfDistance, MjcfEquality, MjcfFlex, MjcfFlexEquality,
    MjcfJointEquality, MjcfTendonEquality, MjcfWeld,
};
use sim_core::{EqualityType, MjJointType, MjObjectType};

/// A document's flex equality, kept for
/// [`ModelBuilder::check_equalities`]: its equality id, its position in
/// `<equality>`, and its name and its flex's.
#[derive(Debug, Clone)]
pub struct FlexEqualityRef {
    eq_id: usize,
    index: usize,
    name: Option<String>,
    flex: String,
}

/// The form a `<connect>` is written in.
pub enum ConnectForm<'a> {
    /// `body1` (its anchor in that body's frame) and `body2` (the world when
    /// `None`).
    Bodies {
        body1: &'a str,
        body2: Option<&'a str>,
        anchor: Vector3<f64>,
    },
    /// `site1` and `site2`, whose positions are the two points.
    Sites { site1: &'a str, site2: &'a str },
}

/// A `<connect>`'s form, as MuJoCo 3.5.0's reader takes it
/// (`xml_native_reader.cc:2114-2145`): a site and a body attribute together
/// are refused ("body and site semantics cannot be mixed"); else `site1` and
/// `site2`, or `body1` and `anchor`, must both be written, where MuJoCo
/// refuses the rest in one message and this names the one attribute missing.
/// The parser checks it on what it read, and the builder on a connect built
/// in code.
pub fn connect_form(connect: &MjcfConnect) -> Result<ConnectForm<'_>> {
    let site = connect.site1.is_some() || connect.site2.is_some();
    let body = connect.body1.is_some() || connect.body2.is_some() || connect.anchor.is_some();
    if site && body {
        let written = if connect.site1.is_some() {
            "site1"
        } else {
            "site2"
        };
        return Err(MjcfError::invalid_value(
            "connect",
            written,
            "body and site semantics cannot be mixed",
        ));
    }
    let missing = |attribute| MjcfError::missing_attribute("connect", attribute);
    if site {
        let site1 = connect.site1.as_deref().ok_or_else(|| missing("site1"))?;
        let site2 = connect.site2.as_deref().ok_or_else(|| missing("site2"))?;
        return Ok(ConnectForm::Sites { site1, site2 });
    }
    let body1 = connect.body1.as_deref().ok_or_else(|| missing("body1"))?;
    let anchor = connect.anchor.ok_or_else(|| missing("anchor"))?;
    Ok(ConnectForm::Bodies {
        body1,
        body2: connect.body2.as_deref(),
        anchor,
    })
}

/// The form a `<weld>` is written in.
pub enum WeldForm<'a> {
    /// `body1` and `body2` (the world when `None`).
    Bodies {
        body1: &'a str,
        body2: Option<&'a str>,
    },
    /// `site1` and `site2`, whose positions and orientations are held
    /// together.
    Sites { site1: &'a str, site2: &'a str },
}

/// A `<weld>`'s form, as MuJoCo 3.5.0's reader takes it
/// (`xml_native_reader.cc:2148-2193`): a site attribute beside `body1`,
/// `body2`, `anchor` or `relpose` is refused ("body and site semantics
/// cannot be mixed"); else `site1` and `site2` must both be written, or
/// `body1`, where MuJoCo refuses the rest in one message and this names the
/// one attribute missing, as [`connect_form`] does. The parser checks it on
/// what it read, and the builder on a weld built in code.
pub fn weld_form(weld: &MjcfWeld) -> Result<WeldForm<'_>> {
    let site = weld.site1.is_some() || weld.site2.is_some();
    let body = weld.body1.is_some()
        || weld.body2.is_some()
        || weld.anchor.is_some()
        || weld.relpose.is_some();
    if site && body {
        let written = if weld.site1.is_some() {
            "site1"
        } else {
            "site2"
        };
        return Err(MjcfError::invalid_value(
            "weld",
            written,
            "body and site semantics cannot be mixed",
        ));
    }
    let missing = |attribute| MjcfError::missing_attribute("weld", attribute);
    if site {
        let site1 = weld.site1.as_deref().ok_or_else(|| missing("site1"))?;
        let site2 = weld.site2.as_deref().ok_or_else(|| missing("site2"))?;
        return Ok(WeldForm::Sites { site1, site2 });
    }
    let body1 = weld.body1.as_deref().ok_or_else(|| missing("body1"))?;
    Ok(WeldForm::Bodies {
        body1,
        body2: weld.body2.as_deref(),
    })
}

/// An equality's data as MuJoCo 3.5.0's `mjs_defaultEquality` leaves it
/// (`user_init.c:301-307`), before each kind's reader writes over part of
/// it: `data[1]` 1 (a polynomial's linear coefficient) and `data[10]` 1 (a
/// weld's torquescale).
const DEFAULT_EQ_DATA: [f64; 11] = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0];

/// An equality's second name as MuJoCo 3.5.0's compiler takes it: an empty
/// one is none, as an unwritten one is (`mjCEquality::ResolveReferences`
/// looks one up only where it is not empty, `user_objects.cc:6012`), so a
/// body's is the world (`:6025-6026`).
fn second(name: Option<&str>) -> Option<&str> {
    name.filter(|n| !n.is_empty())
}

/// A site-form equality's second site: an empty one is none, which MuJoCo
/// 3.5.0 refuses once the whole model is compiled (`mj_validateReferences`,
/// "Invalid model: eq_obj2id out of bounds.", measured), after any later
/// element's fault; here as naming no site, at the equality's turn (ledger
/// L516 (n)).
fn second_site(name: &str, site_id: impl Fn(&str) -> Result<usize>) -> Result<usize> {
    if name.is_empty() {
        Err(MjcfError::undefined(ElementKind::Site, name))
    } else {
        site_id(name)
    }
}

/// MuJoCo refuses an equality whose two objects are one, the world standing
/// for a connect's or a weld's unwritten `body2` ("element 'a' is repeated
/// in equality constraint 0", `user_objects.cc:6024-6034`, measured on each
/// kind).
fn repeated(element: &str, attribute: &str, first: &str, eq_id: usize) -> MjcfError {
    MjcfError::invalid_value(
        element,
        attribute,
        format!("element '{first}' is repeated in equality constraint {eq_id}"),
    )
}

impl ModelBuilder {
    /// Process equality constraints from MJCF **in document order**.
    ///
    /// MuJoCo assigns equality constraint IDs in the order they appear in the
    /// XML, regardless of type (connect, weld, joint, distance, tendon). The
    /// parser records this order in [`MjcfEquality::order`]; we iterate it here
    /// to produce the same eq_id assignment as MuJoCo.
    ///
    /// Must be called AFTER all bodies and joints are processed (requires name lookups).
    /// A flex equality's flex is looked up by name in `flexes`, whose order
    /// is the flexes' ids.
    pub(crate) fn process_equality_constraints(
        &mut self,
        equality: &MjcfEquality,
        flexes: &[MjcfFlex],
    ) -> Result<()> {
        for (i, &(kind, idx)) in equality.order.iter().enumerate() {
            let (name, done) = match kind {
                EqualityKind::Connect => {
                    let c = &equality.connects[idx];
                    (c.name.as_deref(), self.process_connect(c))
                }
                EqualityKind::Weld => {
                    let w = &equality.welds[idx];
                    (w.name.as_deref(), self.process_weld(w))
                }
                EqualityKind::Joint => {
                    let j = &equality.joints[idx];
                    (j.name.as_deref(), self.process_joint_equality(j))
                }
                EqualityKind::Distance => {
                    let d = &equality.distances[idx];
                    (d.name.as_deref(), self.process_distance(d))
                }
                EqualityKind::Tendon => {
                    let t = &equality.tendons[idx];
                    (t.name.as_deref(), self.process_tendon_equality(t))
                }
                EqualityKind::Flex => {
                    let f = &equality.flexes[idx];
                    self.process_flex_equality(f, flexes, i);
                    (f.name.as_deref(), Ok(()))
                }
            };
            done.map_err(|e| {
                e.with_location_if_unknown(Location::nth(ElementKind::Equality, name, i))
            })?;
        }
        Ok(())
    }

    /// Process a single Connect constraint (3 DOF position constraint).
    ///
    /// eq_data layout (matching MuJoCo's dual-anchor convention):
    ///   `[0..3]` = the point in body1's local frame
    ///   `[3..6]` = the point in body2's local frame
    ///
    /// In the body form the first is the anchor written and the second is
    /// made at `qpos0` where the first lands
    /// ([`sim_core::Model::compute_equality_data0`], MuJoCo's `mj_setConst`).
    /// The site form keeps its two sites, as
    /// MuJoCo's model does (`eq_objtype` site): its points are the sites'
    /// positions (`engine_core_constraint.c:438-443`) and its row 0, unused
    /// (`engine_setconst.c:800-803`).
    fn process_connect(&mut self, connect: &MjcfConnect) -> Result<()> {
        let body_id = |name: &str| {
            find_object(&self.body_name_to_id, &self.body_name, name)
                .ok_or_else(|| MjcfError::undefined(ElementKind::Body, name))
        };
        let site_id = |name: &str| {
            find_object(&self.site_name_to_id, &self.site_name, name)
                .ok_or_else(|| MjcfError::undefined(ElementKind::Site, name))
        };
        // A site-form connect's row is MuJoCo's zeros (`mj_setConst`,
        // `engine_setconst.c:800-803`).
        let mut data = [0.0; 11];
        let (obj1_id, obj2_id, objtype) = match connect_form(connect)? {
            ConnectForm::Bodies {
                body1,
                body2,
                anchor,
            } => {
                let body1_id = body_id(body1)?;
                let body2_id = second(body2).map_or(Ok(0), body_id)?; // else the world
                if body1_id == body2_id {
                    return Err(repeated("connect", "body2", body1, self.eq_type.len()));
                }
                // MuJoCo's default row (`data[10]` 1), the anchor written
                // over its first three; the point in body2's frame is made
                // at `qpos0` (`Model::compute_equality_data0`).
                data = DEFAULT_EQ_DATA;
                data[..3].copy_from_slice(anchor.as_slice());
                (body1_id, body2_id, MjObjectType::Body)
            }
            ConnectForm::Sites { site1, site2 } => {
                let (s1, s2) = (site_id(site1)?, second_site(site2, site_id)?);
                if s1 == s2 {
                    return Err(repeated("connect", "site2", site1, self.eq_type.len()));
                }
                (s1, s2, MjObjectType::Site)
            }
        };

        let (active, solref, solimp) = (connect.active, connect.solref, connect.solimp);

        self.eq_type.push(EqualityType::Connect);
        self.eq_obj1id.push(obj1_id);
        self.eq_obj2id.push(obj2_id);
        self.eq_objtype.push(objtype);
        self.eq_data.push(data);
        self.eq_active.push(active.unwrap_or(true));
        self.eq_solimp.push(written_over(solimp, DEFAULT_SOLIMP));
        self.eq_solref.push(written_over(solref, DEFAULT_SOLREF));
        let eq_id = self.eq_name.len();
        if let Some(ref name) = connect.name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(connect.name.clone());
        Ok(())
    }

    /// Process a single Weld constraint (6 DOF pose constraint).
    ///
    /// eq_data as MuJoCo 3.5.0's reader writes it
    /// (`xml_native_reader.cc:2149-2193`):
    ///   `[0..3]` = `anchor`, in body2's frame (0 where none is written)
    ///   `[3..10]` = `relpose` as written: body1's anchor and the relative
    ///   quaternion `[w,x,y,z]` (0 where none is written)
    ///   `[10]` = `torquescale`, MuJoCo's default 1 (`user_init.c:307`)
    ///
    /// A relative quaternion of all 0 is made at `qpos0` with body1's anchor,
    /// any other normalized ([`sim_core::Model::compute_equality_data0`],
    /// MuJoCo's `mj_setConst`). The site form keeps its two sites, as
    /// MuJoCo's model does (`eq_objtype` site), with MuJoCo's default row and
    /// its `torquescale`: its points are the sites' positions and its turns
    /// the sites' (`engine_core_constraint.c:470-476`, `:502-507`).
    fn process_weld(&mut self, weld: &MjcfWeld) -> Result<()> {
        let id = |ids: &HashMap<String, usize>,
                  names: &[Option<String>],
                  kind: ElementKind,
                  name: &str| {
            find_object(ids, names, name).ok_or_else(|| MjcfError::undefined(kind, name))
        };
        let body_id = |name: &str| {
            id(
                &self.body_name_to_id,
                &self.body_name,
                ElementKind::Body,
                name,
            )
        };
        let site_id = |name: &str| {
            id(
                &self.site_name_to_id,
                &self.site_name,
                ElementKind::Site,
                name,
            )
        };
        let (obj1_id, obj2_id, objtype, data) = match weld_form(weld)? {
            WeldForm::Bodies { body1, body2 } => {
                let body1_id = body_id(body1)?;
                let body2_id = second(body2).map_or(Ok(0), body_id)?; // else the world
                if body1_id == body2_id {
                    return Err(repeated("weld", "body2", body1, self.eq_type.len()));
                }
                // As MuJoCo's reader writes it (`xml_native_reader.cc:2149-2193`):
                // the anchor (0 where none is), `relpose` as written (0 where
                // none is), `torquescale` (1 where none is); a relative
                // quaternion of all 0 is made at `qpos0` with body1's anchor
                // (`Model::compute_equality_data0`).
                let mut data = [0.0; 11];
                if let Some(anchor) = weld.anchor {
                    data[..3].copy_from_slice(anchor.as_slice());
                }
                if let Some(relpose) = weld.relpose {
                    data[3..10].copy_from_slice(&relpose);
                }
                data[10] = weld.torquescale.unwrap_or(1.0);
                (body1_id, body2_id, MjObjectType::Body, data)
            }
            WeldForm::Sites { site1, site2 } => {
                let s1 = site_id(site1)?;
                let s2 = second_site(site2, site_id)?;
                if s1 == s2 {
                    return Err(repeated("weld", "site2", site1, self.eq_type.len()));
                }
                // MuJoCo's default row, `torquescale` written over its last
                // entry (`xml_native_reader.cc:2192`): its points and turns
                // are the sites'.
                let mut data = DEFAULT_EQ_DATA;
                data[10] = weld.torquescale.unwrap_or(1.0);
                (s1, s2, MjObjectType::Site, data)
            }
        };

        let (active, solref, solimp) = (weld.active, weld.solref, weld.solimp);

        self.eq_type.push(EqualityType::Weld);
        self.eq_obj1id.push(obj1_id);
        self.eq_obj2id.push(obj2_id);
        self.eq_objtype.push(objtype);
        self.eq_data.push(data);
        self.eq_active.push(active.unwrap_or(true));
        self.eq_solimp.push(written_over(solimp, DEFAULT_SOLIMP));
        self.eq_solref.push(written_over(solref, DEFAULT_SOLREF));
        let eq_id = self.eq_name.len();
        if let Some(ref name) = weld.name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(weld.name.clone());
        Ok(())
    }

    /// Process a single Joint equality constraint (polynomial coupling).
    ///
    /// `eq_data[0..11]` = polynomial coefficients (`q1 − qpos0₁ = c0 + c1·x +
    /// c2·x² + …`, `x = q2 − qpos0₂`, each joint from its `ref`).
    /// MuJoCo's own joint equality is a quartic (5 coefficients); we accept up to
    /// degree 10 (11 coefficients) because gait2392's coupled-knee roll-glide
    /// SimmSpline needs degree 8 to track to ≤0.17 mm (the G3 forward-dynamics arc).
    fn process_joint_equality(&mut self, joint_eq: &MjcfJointEquality) -> Result<()> {
        let joint_id = |name: &str| {
            find_object(&self.joint_name_to_id, &self.jnt_name, name)
                .ok_or_else(|| MjcfError::undefined(ElementKind::Joint, name))
        };
        let joint1_id = joint_id(&joint_eq.joint1)?;
        let joint2_id = second(joint_eq.joint2.as_deref()).map_or(Ok(usize::MAX), joint_id)?;
        if joint1_id == joint2_id {
            return Err(repeated(
                "joint",
                "joint2",
                &joint_eq.joint1,
                self.eq_type.len(),
            ));
        }

        // Up to eleven coefficients (registry `D-POLYCOEF-DEGREE`): `data[10]`
        // is the degree-10 one, not MuJoCo's default 1.
        let mut data = [0.0; 11];
        for (i, &coef) in joint_eq.polycoef.iter().take(11).enumerate() {
            data[i] = coef;
        }

        let (active, solref, solimp) = (joint_eq.active, joint_eq.solref, joint_eq.solimp);

        self.eq_type.push(EqualityType::Joint);
        self.eq_obj1id.push(joint1_id);
        self.eq_obj2id.push(joint2_id);
        self.eq_objtype.push(MjObjectType::None);
        self.eq_data.push(data);
        self.eq_active.push(active.unwrap_or(true));
        self.eq_solimp.push(written_over(solimp, DEFAULT_SOLIMP));
        self.eq_solref.push(written_over(solref, DEFAULT_SOLREF));
        let eq_id = self.eq_name.len();
        if let Some(ref name) = joint_eq.name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(joint_eq.name.clone());
        Ok(())
    }

    /// Process a single Distance constraint (1 DOF scalar distance between geom centers).
    ///
    /// `eq_data[0]` = target distance.
    fn process_distance(&mut self, dist: &MjcfDistance) -> Result<()> {
        let geom1_id = *self
            .geom_name_to_id
            .get(&dist.geom1)
            .ok_or_else(|| MjcfError::undefined(ElementKind::Geom, &dist.geom1))?;

        let geom2_id = if let Some(ref geom2_name) = dist.geom2 {
            *self
                .geom_name_to_id
                .get(geom2_name)
                .ok_or_else(|| MjcfError::undefined(ElementKind::Geom, geom2_name))?
        } else {
            usize::MAX
        };

        let target_distance = if let Some(d) = dist.distance {
            d.max(0.0)
        } else {
            self.compute_initial_geom_distance(geom1_id, geom2_id)
        };

        let mut data = [0.0; 11];
        data[0] = target_distance;

        let (active, solref, solimp) = (dist.active, dist.solref, dist.solimp);

        self.eq_type.push(EqualityType::Distance);
        self.eq_obj1id.push(geom1_id);
        self.eq_obj2id.push(geom2_id);
        self.eq_objtype.push(MjObjectType::None);
        self.eq_data.push(data);
        self.eq_active.push(active.unwrap_or(true));
        self.eq_solimp.push(written_over(solimp, DEFAULT_SOLIMP));
        self.eq_solref.push(written_over(solref, DEFAULT_SOLREF));
        let eq_id = self.eq_name.len();
        if let Some(ref name) = dist.name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(dist.name.clone());
        Ok(())
    }

    /// Process a single Tendon equality constraint (polynomial coupling).
    fn process_tendon_equality(&mut self, ten_eq: &MjcfTendonEquality) -> Result<()> {
        let tendon_id = |name: &str| {
            find_object(&self.tendon_name_to_id, &self.tendon_name, name)
                .ok_or_else(|| MjcfError::undefined(ElementKind::Tendon, name))
        };
        let t1_id = tendon_id(&ten_eq.tendon1)?;
        let t2_id = second(ten_eq.tendon2.as_deref()).map_or(Ok(usize::MAX), tendon_id)?;
        if t1_id == t2_id {
            return Err(repeated(
                "tendon",
                "tendon2",
                &ten_eq.tendon1,
                self.eq_type.len(),
            ));
        }

        // `data[10]` MuJoCo's default 1 (`user_init.c:307`), which the
        // coupling, reading five coefficients, does not read.
        let mut data = [0.0; 11];
        data[10] = 1.0;
        for (i, &coef) in ten_eq.polycoef.iter().take(5).enumerate() {
            data[i] = coef;
        }

        let (active, solref, solimp) = (ten_eq.active, ten_eq.solref, ten_eq.solimp);

        self.eq_type.push(EqualityType::Tendon);
        self.eq_obj1id.push(t1_id);
        self.eq_obj2id.push(t2_id);
        self.eq_objtype.push(MjObjectType::None);
        self.eq_data.push(data);
        self.eq_active.push(active.unwrap_or(true));
        self.eq_solimp.push(written_over(solimp, DEFAULT_SOLIMP));
        self.eq_solref.push(written_over(solref, DEFAULT_SOLREF));
        let eq_id = self.eq_name.len();
        if let Some(ref name) = ten_eq.name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(ten_eq.name.clone());
        Ok(())
    }

    /// Process a flex equality constraint (MuJoCo's `mjEQ_FLEX`): one row
    /// for each edge of the flex it names that is not rigid, with the
    /// equality's `solref` and `solimp`. A name no flex in `flexes` has, and
    /// a rigid flex, are refused by [`Self::check_equalities`] once the
    /// flexes are built. A `<flexvert>` is refused after the keyframes
    /// ([`ModelBuilder::flex_equality_fault`]).
    fn process_flex_equality(
        &mut self,
        flex_eq: &MjcfFlexEquality,
        flexes: &[MjcfFlex],
        index: usize,
    ) {
        // MuJoCo's `FindObject` (`user_objects.cc:6005`) reads a map in which
        // each flex in turn sets its name's id (`user_model.cc:4436`): a name
        // binds its flex (one a name, as `CheckRepeat` refuses another), and
        // an empty one the last unnamed flex.
        let flex_id = flexes
            .iter()
            .rposition(|f| f.name == flex_eq.flex)
            .unwrap_or(usize::MAX);
        let at = || Location::nth(ElementKind::Equality, flex_eq.name.as_deref(), index);
        if flex_eq.vertices {
            self.defer_flex_equality_fault(
                MjcfError::unsupported(
                    "a flex vertex equality (`<equality><flexvert>`, MuJoCo's mjEQ_FLEXVERT)",
                )
                .at(at()),
            );
        }
        self.flex_equalities.push(FlexEqualityRef {
            eq_id: self.eq_type.len(),
            index,
            name: flex_eq.name.clone(),
            flex: flex_eq.flex.clone(),
        });
        self.push_flex_equality(
            flex_id,
            flex_eq.active.unwrap_or(true),
            written_over(flex_eq.solref, DEFAULT_SOLREF),
            written_over(flex_eq.solimp, DEFAULT_SOLIMP),
            flex_eq.name.clone(),
        );
    }

    /// Each flexcomp's `<edge equality="true">` equality, after the
    /// document's equalities and once the flexes are built: MuJoCo makes a
    /// flexcomp's as it reads `<worldbody>`, which it reads after `<equality>`
    /// (`mjXReader::Parse`), and none for one its `Make` takes as rigid
    /// (`user_flexcomp.cc:463-466`, `:643-649`): Make has dropped it. One
    /// whose compiled flex alone is rigid (an unused free point dropped) keeps
    /// it. Unnamed and active, bound by the flexcomp's name as a document's
    /// `flex` is (an unnamed flexcomp's to the last unnamed flex), and refused
    /// by `check_equalities` where the flex it binds is rigid, as MuJoCo's
    /// compiler refuses it; with MuJoCo's default `solref` and `solimp`
    /// unless the `<edge>` writes them.
    /// One `equality="vert"` asks for is made so, and refused after the
    /// keyframes ([`ModelBuilder::flex_equality_fault`]).
    pub(crate) fn process_flexcomp_equalities(&mut self, flexes: &[MjcfFlex]) {
        // Only a flexcomp's flex asks for one (a `<flex>`'s `<edge>` reads no
        // `equality`, ledger L396).
        for (flex_id, flex) in flexes.iter().enumerate() {
            if let Some(edge) = &flex.edge_equality {
                if edge.vertices {
                    self.defer_flex_equality_fault(
                        MjcfError::unsupported(
                            "a flexcomp's vertex equality (`<edge equality=vert>`, MuJoCo's mjEQ_FLEXVERT)",
                        )
                        .at(Location::nth(ElementKind::Flex, Some(&flex.name), flex_id)),
                    );
                }
                // Bound by name: MuJoCo's `Make` names the equality's flex by
                // the flexcomp's (`user_flexcomp.cc:649`), which its compiler
                // binds as a document's (`user_objects.cc:6005`).
                let bound = flexes
                    .iter()
                    .rposition(|f| f.name == flex.name)
                    .unwrap_or(flex_id);
                // Checked with the document's (`check_equalities`): one on
                // a flex its compiled form makes rigid is MuJoCo's refusal too
                // (`user_objects.cc:6056`).
                self.flex_equalities.push(FlexEqualityRef {
                    eq_id: self.eq_type.len(),
                    index: self.eq_type.len(),
                    name: None,
                    flex: flex.name.clone(),
                });
                self.push_flex_equality(
                    bound,
                    true,
                    written_over(edge.solref, DEFAULT_SOLREF),
                    written_over(edge.solimp, DEFAULT_SOLIMP),
                    None,
                );
            }
        }
    }

    /// One flex equality's arrays.
    fn push_flex_equality(
        &mut self,
        flex_id: usize,
        active: bool,
        solref: [f64; 2],
        solimp: [f64; 5],
        name: Option<String>,
    ) {
        self.eq_type.push(EqualityType::Flex);
        self.eq_obj1id.push(flex_id);
        self.eq_obj2id.push(usize::MAX);
        self.eq_objtype.push(MjObjectType::None);
        self.eq_data.push(DEFAULT_EQ_DATA);
        self.eq_active.push(active);
        self.eq_solimp.push(solimp);
        self.eq_solref.push(solref);
        let eq_id = self.eq_name.len();
        if let Some(ref name) = name {
            self.eq_name_to_id.insert(name.clone(), eq_id);
        }
        self.eq_name.push(name);
    }

    /// MuJoCo's checks of each equality, one equality at a time in their
    /// order, as its compiler makes them (`user_model.cc:4955`;
    /// `mjCEquality`, `user_objects.cc:5978-6058`): a flex equality's flex
    /// exists (`:6006-6009`) and is not rigid (`:6055-6057`); a joint
    /// equality's two joints are scalar, a ball or free joint refused, naming
    /// the attribute of the joint refused (`:6034-6042`, after the check that
    /// they are not one, which the build makes). Made in
    /// [`super::model_from_mjcf`]'s late block, by its rule since RL-6a:
    /// after the checks the build makes, in MuJoCo's order among the late
    /// checks.
    pub(crate) fn check_equalities(&self) -> Result<()> {
        let scalar =
            |jnt: usize| matches!(self.jnt_type[jnt], MjJointType::Hinge | MjJointType::Slide);
        for eq in 0..self.eq_type.len() {
            match self.eq_type[eq] {
                EqualityType::Flex => {
                    if let Some(r) = self.flex_equalities.iter().find(|r| r.eq_id == eq) {
                        self.check_flex_equality(r)?;
                    }
                }
                EqualityType::Joint => {
                    let (joint1, joint2) = (self.eq_obj1id[eq], self.eq_obj2id[eq]);
                    let not_scalar = if scalar(joint1) {
                        (joint2 != usize::MAX && !scalar(joint2)).then_some("joint2")
                    } else {
                        Some("joint1")
                    };
                    if let Some(attribute) = not_scalar {
                        return Err(MjcfError::invalid_value(
                            "joint",
                            attribute,
                            "only HINGE and SLIDE joint allowed in constraint",
                        )
                        .at(Location::nth(
                            ElementKind::Equality,
                            self.eq_name[eq].as_deref(),
                            eq,
                        )));
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// A flex equality's checks ([`Self::check_equalities`]).
    fn check_flex_equality(&self, r: &FlexEqualityRef) -> Result<()> {
        let at = || Location::nth(ElementKind::Equality, r.name.as_deref(), r.index);
        let flex_id = self.eq_obj1id[r.eq_id];
        if flex_id == usize::MAX {
            return Err(MjcfError::undefined(ElementKind::Flex, &r.flex).at(at()));
        }
        if self.flex_rigid[flex_id] {
            return Err(MjcfError::invalid_model(format!(
                "rigid flex '{}' in equality constraint {}",
                r.flex, r.eq_id
            ))
            .at(at()));
        }
        Ok(())
    }

    /// Keep `fault`, a flex equality MuJoCo makes and this crate refuses
    /// after the keyframes, unless an earlier equality's is kept.
    fn defer_flex_equality_fault(&mut self, fault: MjcfError) {
        self.flex_equality_fault.get_or_insert(fault);
    }

    /// Get world-space position and orientation of a body at build time.
    ///
    /// Body 0 (world) returns identity. Non-world bodies are indexed into
    /// `body_world_pos/quat` at `(body_id - 1)`.
    pub(crate) fn body_world_pose(
        &self,
        body_id: usize,
    ) -> (Vector3<f64>, nalgebra::UnitQuaternion<f64>) {
        if body_id == 0 {
            (Vector3::zeros(), nalgebra::UnitQuaternion::identity())
        } else {
            (
                self.body_world_pos[body_id - 1],
                self.body_world_quat[body_id - 1],
            )
        }
    }

    /// Compute world-space distance between two geom centers at build time.
    ///
    /// Used when `distance: None` to derive target from initial configuration.
    /// `geom2_id == usize::MAX` means world origin.
    fn compute_initial_geom_distance(&self, geom1_id: usize, geom2_id: usize) -> f64 {
        let p1 = self.geom_world_position(geom1_id);
        let p2 = if geom2_id == usize::MAX {
            Vector3::zeros()
        } else {
            self.geom_world_position(geom2_id)
        };
        (p1 - p2).norm()
    }

    /// Compute the world-space position of a geom at build time.
    fn geom_world_position(&self, geom_id: usize) -> Vector3<f64> {
        let body_id = self.geom_body[geom_id];
        if body_id == 0 {
            self.geom_pos[geom_id]
        } else {
            let body_world_pos = self.body_world_pos[body_id - 1];
            let body_world_quat = self.body_world_quat[body_id - 1];
            body_world_pos + body_world_quat * self.geom_pos[geom_id]
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use crate::builder::load_model;
    use crate::error::{ElementKind, MjcfError};
    use approx::assert_relative_eq;
    use sim_core::EqualityType;

    /// Connect with body2=world (omitted attribute) defaults `body2_id` to 0
    /// and pushes one Connect equality with the named anchor in body1's frame.
    #[test]
    fn connect_with_world_body2() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a" pos="0 0 1">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <connect name="c1" body1="a" anchor="0.2 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.neq, 1);
        assert_eq!(model.eq_type[0], EqualityType::Connect);
        assert_eq!(model.eq_obj2id[0], 0, "world body");
        assert_relative_eq!(model.eq_data[0][0], 0.2, epsilon = 1e-12);
        assert_eq!(model.eq_name[0].as_deref(), Some("c1"));
        assert_eq!(model.eq_name_to_id.get("c1"), Some(&0));
    }

    /// Connect with explicit body2 has its body2 anchor made at qpos0
    /// (`Model::compute_equality_data0`), so both anchors map to the same
    /// world-space point there. The check rebuilds
    /// world coordinates from each side independently and compares.
    #[test]
    fn connect_explicit_body2_autocomputes_anchor() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a" pos="1 0 0">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                    <body name="b" pos="0 1 0">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <connect body1="a" body2="b" anchor="0.5 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.neq, 1);
        let a = *model.body_name_to_id.get("a").unwrap();
        let b = *model.body_name_to_id.get("b").unwrap();
        assert_eq!(model.eq_obj1id[0], a);
        assert_eq!(model.eq_obj2id[0], b);
        let anchor1 = nalgebra::Vector3::new(
            model.eq_data[0][0],
            model.eq_data[0][1],
            model.eq_data[0][2],
        );
        let anchor2 = nalgebra::Vector3::new(
            model.eq_data[0][3],
            model.eq_data[0][4],
            model.eq_data[0][5],
        );
        // body a at (1,0,0), b at (0,1,0); anchor in a-frame is (0.5,0,0)
        // → world = (1.5, 0, 0); anchor in b-frame = (1.5, -1, 0).
        let world_via_a = nalgebra::Vector3::new(1.0, 0.0, 0.0) + anchor1;
        let world_via_b = nalgebra::Vector3::new(0.0, 1.0, 0.0) + anchor2;
        assert_relative_eq!((world_via_a - world_via_b).norm(), 0.0, epsilon = 1e-12);
    }

    /// A weld's torquescale, `eq_data[10]`, is MuJoCo's default 1
    /// (`user_init.c:307`): its rotational rows keep their full weight.
    #[test]
    fn weld_torquescale_defaults_to_one() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a" pos="0 0 1">
                        <freejoint/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <weld body1="a"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_type[0], EqualityType::Weld);
        assert_eq!(model.eq_data[0][10].to_bits(), 1.0_f64.to_bits());
    }

    /// Weld with explicit `relpose` keeps the user-supplied quaternion in
    /// `eq_data[6..10]` (normalized, a unit one unchanged) instead of
    /// computing one from world frames.
    #[test]
    fn weld_explicit_relpose_packed_verbatim() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                    <body name="b">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <weld body1="a" body2="b" anchor="0 0 0"
                          relpose="0 0 0 1 0 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_type[0], EqualityType::Weld);
        // relpose attr layout is [x y z qw qx qy qz] → data[6..10] = [qw,qx,qy,qz]
        assert_relative_eq!(model.eq_data[0][6], 1.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][7], 0.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][8], 0.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][9], 0.0, epsilon = 1e-12);
    }

    /// Weld without `relpose` has `neg(xquat1) · xquat2` made at qpos0. With
    /// both bodies at identity orientation, the relpose is identity (1,0,0,0).
    #[test]
    fn weld_auto_relpose_identity_when_aligned() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a" pos="1 0 0">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                    <body name="b" pos="0 1 0">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <weld body1="a" body2="b" anchor="0 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        // Both bodies at identity orientation → q1⁻¹·q2 = identity quat.
        assert_relative_eq!(model.eq_data[0][6], 1.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][7], 0.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][8], 0.0, epsilon = 1e-12);
        assert_relative_eq!(model.eq_data[0][9], 0.0, epsilon = 1e-12);
    }

    /// Joint equality packs polycoef into `eq_data` and resolves both joint names.
    /// This case is a quartic (5 coefficients); the higher-degree packing (up to 11)
    /// is exercised end-to-end by the degree-8 coupling test in the engine
    /// integration suite (`equality_constraints::test_joint_equality_degree8_*`).
    #[test]
    fn joint_equality_polycoef_packed_into_data() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                        <body name="b">
                            <joint name="j2" type="hinge" axis="0 0 1"/>
                            <geom type="sphere" size="0.1" mass="1.0"/>
                        </body>
                    </body>
                </worldbody>
                <equality>
                    <joint joint1="j1" joint2="j2"
                           polycoef="0.1 0.2 0.3 0.4 0.5"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_type[0], EqualityType::Joint);
        for (i, expect) in [0.1, 0.2, 0.3, 0.4, 0.5].iter().enumerate() {
            assert_relative_eq!(model.eq_data[0][i], *expect, epsilon = 1e-12);
        }
    }

    /// Joint equality with no `joint2` records `usize::MAX` as the second
    /// object id (the sentinel for "no second joint" used downstream).
    #[test]
    fn joint_equality_omitted_joint2_sentinel() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <joint joint1="j1" polycoef="1 0 0 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_obj2id[0], usize::MAX);
    }

    /// Distance with no explicit `distance` attribute auto-computes the
    /// target as the world-space distance between the two geom centers at
    /// qpos0. With geoms at (1,0,0) and (0,1,0), expect √2.
    #[test]
    fn distance_auto_computed_from_geom_world_positions() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="ba" pos="1 0 0">
                        <geom name="g1" type="sphere" size="0.05" mass="1.0"/>
                    </body>
                    <body name="bb" pos="0 1 0">
                        <geom name="g2" type="sphere" size="0.05" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <distance geom1="g1" geom2="g2"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_type[0], EqualityType::Distance);
        let expected = (2.0_f64).sqrt();
        assert_relative_eq!(model.eq_data[0][0], expected, epsilon = 1e-12);
    }

    /// Distance with an explicit negative target is clamped to 0 (the
    /// `d.max(0.0)` guard at process_distance:311). Also covers the
    /// `geom2`-omitted path which records `usize::MAX` as obj2id.
    #[test]
    fn distance_negative_clamped_and_geom2_world_origin() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="ba" pos="1 0 0">
                        <geom name="g1" type="sphere" size="0.05" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <distance geom1="g1" distance="-3.0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_relative_eq!(model.eq_data[0][0], 0.0, epsilon = 1e-12);
        assert_eq!(model.eq_obj2id[0], usize::MAX);
    }

    /// Tendon equality with a single fixed tendon resolves `tendon1` to its
    /// id and packs polycoef into `eq_data[0..5]`. Also covers the
    /// `tendon2`-omitted sentinel branch.
    #[test]
    fn tendon_equality_resolves_tendon_id_and_polycoef() {
        let xml = r#"
            <mujoco model="m">
                <worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <tendon>
                    <fixed name="t1">
                        <joint joint="j1" coef="1.0"/>
                    </fixed>
                </tendon>
                <equality>
                    <tendon tendon1="t1" polycoef="2.0 0 0 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.eq_type[0], EqualityType::Tendon);
        assert_eq!(model.eq_obj1id[0], 0, "first tendon");
        assert_eq!(model.eq_obj2id[0], usize::MAX, "no tendon2");
        assert_relative_eq!(model.eq_data[0][0], 2.0, epsilon = 1e-12);
    }

    /// Equality constraints are stored in **document order** regardless of
    /// type, matching MuJoCo's eq_id assignment. Class defaults from
    /// `<default class="cl"><equality solref=…/></default>` are also
    /// applied via `DefaultResolver::apply_equality_defaults` when the element
    /// doesn't override.
    #[test]
    fn equality_document_order_and_class_defaults() {
        let xml = r#"
            <mujoco model="m">
                <default>
                    <default class="cl">
                        <equality solref="0.05 1.5"/>
                    </default>
                </default>
                <worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                    <body name="b">
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <equality>
                    <connect body1="a" anchor="0 0 0"/>
                    <joint joint1="j1" polycoef="1 0 0 0 0" class="cl"/>
                    <weld body1="b" anchor="0 0 0"/>
                </equality>
            </mujoco>
        "#;
        let model = load_model(xml).expect("load");
        assert_eq!(model.neq, 3);
        // Order: Connect (0) → Joint (1) → Weld (2).
        assert_eq!(model.eq_type[0], EqualityType::Connect);
        assert_eq!(model.eq_type[1], EqualityType::Joint);
        assert_eq!(model.eq_type[2], EqualityType::Weld);
        // Joint constraint inherits solref from class "cl".
        assert_relative_eq!(model.eq_solref[1][0], 0.05, epsilon = 1e-12);
        assert_relative_eq!(model.eq_solref[1][1], 1.5, epsilon = 1e-12);
    }

    /// Each `process_*` resolves names via `body_name_to_id`/
    /// `joint_name_to_id`/`geom_name_to_id`/`tendon_name_to_id` and returns
    /// an [`MjcfError::UndefinedReference`] naming the one that is missing.
    /// One test sweeps all four resolver branches by trying each in turn.
    #[test]
    fn equality_unknown_name_errors() {
        let cases: &[(&str, ElementKind)] = &[
            (
                r#"<mujoco model="m"><worldbody>
                    <body name="a"><geom type="sphere" size="0.1" mass="1.0"/></body>
                </worldbody><equality>
                    <connect body1="ghost" anchor="0 0 0"/>
                </equality></mujoco>"#,
                ElementKind::Body,
            ),
            (
                r#"<mujoco model="m"><worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody><equality>
                    <joint joint1="ghost" polycoef="1 0 0 0 0"/>
                </equality></mujoco>"#,
                ElementKind::Joint,
            ),
            (
                r#"<mujoco model="m"><worldbody>
                    <body name="a"><geom name="g1" type="sphere" size="0.1" mass="1.0"/></body>
                </worldbody><equality>
                    <distance geom1="ghost"/>
                </equality></mujoco>"#,
                ElementKind::Geom,
            ),
            (
                r#"<mujoco model="m"><worldbody>
                    <body name="a">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom type="sphere" size="0.1" mass="1.0"/>
                    </body>
                </worldbody>
                <tendon><fixed name="t1"><joint joint="j1" coef="1.0"/></fixed></tendon>
                <equality>
                    <tendon tendon1="ghost" polycoef="1 0 0 0 0"/>
                </equality></mujoco>"#,
                ElementKind::Tendon,
            ),
        ];
        for (xml, kind) in cases {
            let err = load_model(xml).expect_err("should reject unknown name");
            assert!(
                matches!(&err, MjcfError::UndefinedReference { kind: k, name, .. }
                    if k == kind && name == "ghost"),
                "{err}"
            );
        }
    }
}
