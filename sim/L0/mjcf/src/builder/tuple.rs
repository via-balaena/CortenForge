//! Each `<custom>` tuple as MuJoCo 3.5.0's compiler compiles one
//! (`mjCTuple::Compile`, `user_objects.cc:7893-7930`), after the sensors,
//! numerics and texts and before the plugins (`user_model.cc:4958-4962`):
//! refused empty, or with names that do not fall one to an element, or with
//! an element whose object its kind's list does not hold. This crate keeps no
//! tuple (registry `D-CUSTOM-NUMERIC-TEXT`).

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::parser::is_c_space;
use crate::types::{MjcfBody, MjcfModel, MjcfTuple};

use super::ModelBuilder;

/// `tuple`'s names as MuJoCo's compiler holds them: its reader joins the
/// elements' names, each after a space, and splits them again at white
/// space, C's `isspace` (`xml_native_reader.cc:3127`, `:3140`;
/// `StringToVector`, `user_util.cc:1259-1267`), so a name that is empty or
/// holds white space moves the names after it off their elements.
pub fn tuple_names(tuple: &MjcfTuple) -> Vec<&str> {
    tuple
        .elements
        .iter()
        .flat_map(|element| element.objname.split(is_c_space))
        .filter(|name| !name.is_empty())
        .collect()
}

/// Whether some tuple of `mjcf` throws as MuJoCo's `FuseStatic` resolves the
/// tuples before it fuses a named body (`user_model.cc:4254`), whichever
/// body that is: one with no element, one whose names do not fall one to an
/// element, or one with an element of another kind than a body or an `xbody`
/// whose object the document does not hold ([`holds_object`]; a `dof`
/// never). Such a tuple keeps every named body from fusion, and is refused
/// when it compiles. A body or `xbody` element's throw depends on the body
/// tried, which fusion follows (`fuse::FuseReferences`).
pub fn a_tuple_throws_for_any_body(mjcf: &MjcfModel) -> bool {
    mjcf.tuples.iter().any(|tuple| {
        let names = tuple_names(tuple);
        tuple.elements.is_empty()
            || names.len() != tuple.elements.len()
            || tuple.elements.iter().zip(names).any(|(element, name)| {
                !matches!(element.objtype.as_str(), "body" | "xbody")
                    && !holds_object(mjcf, &element.objtype, name)
            })
    })
}

/// Whether the document holds an object of `objtype` named `name` (never
/// empty), as MuJoCo's `FindObject` finds one (`user_model.cc:1577-1582`) in
/// its kind's list (`:850-877`), before fusion and `discardvisual` change
/// them: a body or `xbody` among the bodies, the world's among them; a joint,
/// geom, site, camera or light among each body's; every other kind among its
/// own names; a `dof` never, MuJoCo having no list of them.
fn holds_object(mjcf: &MjcfModel, objtype: &str, name: &str) -> bool {
    let in_tree = |found: &dyn Fn(&MjcfBody) -> bool| {
        let mut stack = vec![&mjcf.worldbody];
        while let Some(body) = stack.pop() {
            if found(body) {
                return true;
            }
            stack.extend(&body.children);
        }
        false
    };
    match objtype {
        "body" | "xbody" => name == "world" || in_tree(&|body| body.name == name),
        "joint" => in_tree(&|body| body.joints.iter().any(|j| j.name == name)),
        "geom" => in_tree(&|body| body.geoms.iter().any(|g| g.name.as_deref() == Some(name))),
        "site" => in_tree(&|body| body.sites.iter().any(|s| s.name == name)),
        "camera" => in_tree(&|body| body.cameras.iter().any(|c| c.name == name)),
        "light" => in_tree(&|body| body.lights.iter().any(|l| l.name == name)),
        "flex" => holds(mjcf.flex.iter().map(|f| f.name.as_str()), name),
        "mesh" => holds(mjcf.meshes.iter().map(|m| m.name.as_str()), name),
        "skin" => holds(mjcf.skins.iter().map(|s| s.name.as_str()), name),
        "hfield" => holds(mjcf.hfields.iter().map(|h| h.name.as_str()), name),
        "texture" => holds(mjcf.textures.iter().map(|t| t.name.as_str()), name),
        "material" => holds(mjcf.materials.iter().map(|m| m.name.as_str()), name),
        "pair" => holds(
            mjcf.contact.pairs.iter().filter_map(|p| p.name.as_deref()),
            name,
        ),
        "exclude" => holds(
            mjcf.contact
                .excludes
                .iter()
                .filter_map(|e| e.name.as_deref()),
            name,
        ),
        "equality" => holds(equality_names(mjcf), name),
        "tendon" => holds(mjcf.tendons.iter().map(|t| t.name.as_str()), name),
        "actuator" => holds(mjcf.actuators.iter().map(|a| a.name.as_str()), name),
        "sensor" => holds(mjcf.sensors.iter().map(|s| s.name.as_str()), name),
        "numeric" => holds(mjcf.numerics.iter().map(|n| n.name.as_str()), name),
        "text" => holds(mjcf.texts.iter().map(|t| t.name.as_str()), name),
        "tuple" => holds(mjcf.tuples.iter().map(|t| t.name.as_str()), name),
        "key" => holds(mjcf.keyframes.iter().map(|k| k.name.as_str()), name),
        "plugin" => holds(
            mjcf.extensions
                .iter()
                .flat_map(|e| &e.plugins)
                .flat_map(|p| &p.instances)
                .map(|i| i.name.as_str()),
            name,
        ),
        _ => false,
    }
}

/// The equalities' names, of every kind.
fn equality_names(mjcf: &MjcfModel) -> impl Iterator<Item = &str> {
    let e = &mjcf.equality;
    e.connects
        .iter()
        .map(|x| x.name.as_deref())
        .chain(e.welds.iter().map(|x| x.name.as_deref()))
        .chain(e.joints.iter().map(|x| x.name.as_deref()))
        .chain(e.distances.iter().map(|x| x.name.as_deref()))
        .chain(e.tendons.iter().map(|x| x.name.as_deref()))
        .chain(e.flexes.iter().map(|x| x.name.as_deref()))
        .flatten()
}

/// The first numeric, then text, of `mjcf` with no data, in MuJoCo 3.5.0's
/// compiler's words: it compiles a spec's numerics and texts before its
/// tuples (`mjCNumeric::Compile`, `user_objects.cc:7718-7721`;
/// `mjCText::Compile`, `:7795-7798`). `parser::custom` refuses either as it
/// reads a document; a model built in code or read from `.mjb` meets it here.
pub fn check_numerics_and_texts(mjcf: &MjcfModel) -> Result<()> {
    let empty = |kind: ElementKind, name: &str, id: usize| {
        let named = Some(name).filter(|n| !n.is_empty());
        MjcfError::invalid_model(format!("{kind} '{name}' (id = {id}): size cannot be zero"))
            .at(Location::nth(kind, named, id))
    };
    if let Some((id, numeric)) = mjcf
        .numerics
        .iter()
        .enumerate()
        .find(|(_, n)| n.data.is_empty())
    {
        return Err(empty(ElementKind::Numeric, &numeric.name, id));
    }
    if let Some((id, text)) = mjcf
        .texts
        .iter()
        .enumerate()
        .find(|(_, t)| t.data.is_empty())
    {
        return Err(empty(ElementKind::Text, &text.name, id));
    }
    Ok(())
}

impl ModelBuilder {
    /// The first tuple of `mjcf` MuJoCo's compiler refuses, in MuJoCo's
    /// words: one with no element, one whose names ([`tuple_names`]) are not
    /// one to an element, then the first element whose object is not found:
    /// a body or `xbody` among the bodies fusion leaves, any other among the
    /// document's ([`holds_object`]), a mesh, material or texture
    /// `discardvisual` deletes among them too (registry
    /// `D-DISCARDVISUAL-REFERENCE`).
    pub fn check_tuples(&self, mjcf: &MjcfModel) -> Result<()> {
        for (id, tuple) in mjcf.tuples.iter().enumerate() {
            self.tuple_fault(mjcf, tuple, id).map_err(|reason| {
                let name = Some(tuple.name.as_str()).filter(|n| !n.is_empty());
                MjcfError::invalid_model(reason).at(Location::nth(ElementKind::Tuple, name, id))
            })?;
        }
        Ok(())
    }

    /// What MuJoCo refuses of `tuple`, the `id`th.
    fn tuple_fault(
        &self,
        mjcf: &MjcfModel,
        tuple: &MjcfTuple,
        id: usize,
    ) -> std::result::Result<(), String> {
        if tuple.elements.is_empty() {
            return Err(format!("tuple '{}' (id = {id}) is empty", tuple.name));
        }
        let names = tuple_names(tuple);
        if names.len() != tuple.elements.len() {
            return Err(format!(
                "tuple '{}' (id = {id}) has object arrays with different sizes",
                tuple.name
            ));
        }
        for (element, name) in tuple.elements.iter().zip(names) {
            let found = match element.objtype.as_str() {
                "body" | "xbody" => self.body_name_to_id.contains_key(name),
                objtype => holds_object(mjcf, objtype, name),
            };
            if !found {
                return Err(format!("unrecognized object '{name}' in tuple {id}"));
            }
        }
        Ok(())
    }
}

/// Whether `names` holds `name`.
fn holds<'a>(names: impl IntoIterator<Item = &'a str>, name: &str) -> bool {
    names.into_iter().any(|n| n == name)
}
