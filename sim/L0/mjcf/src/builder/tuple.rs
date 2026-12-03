//! Each `<custom>` tuple as MuJoCo 3.5.0's compiler compiles one
//! (`mjCTuple::Compile`, `user_objects.cc:7893-7930`), after the sensors,
//! numerics and texts and before the plugins (`user_model.cc:4958-4962`):
//! refused empty, or with names that do not fall one to an element, or with
//! an element whose object its kind's list does not hold. This crate keeps no
//! tuple (registry `D-CUSTOM-NUMERIC-TEXT`).

use crate::error::{ElementKind, Location, MjcfError, Result};
use crate::types::{MjcfModel, MjcfTuple};

use super::ModelBuilder;

/// `tuple`'s names as MuJoCo's compiler holds them: its reader joins the
/// elements' names, each after a space, and splits them again at white
/// space (`xml_native_reader.cc:3127`, `:3140`; `StringToVector`,
/// `user_util.cc:1259-1267`), so a name that is empty or holds white space
/// moves the names after it off their elements.
pub fn tuple_names(tuple: &MjcfTuple) -> Vec<&str> {
    tuple
        .elements
        .iter()
        .flat_map(|element| element.objname.split(is_space))
        .filter(|name| !name.is_empty())
        .collect()
}

/// C's `isspace` in the "C" locale, at which `operator>>` ends a word.
const fn is_space(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\u{b}' | '\u{c}' | '\r')
}

impl ModelBuilder {
    /// The first tuple of `mjcf` MuJoCo's compiler refuses, in MuJoCo's
    /// words: one with no element, one whose names ([`tuple_names`]) are not
    /// one to an element, then the first element whose object is not found
    /// among its kind's, looked up as [`Self::has_object`] looks it up.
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
            if !self.has_object(mjcf, &element.objtype, name) {
                return Err(format!("unrecognized object '{name}' in tuple {id}"));
            }
        }
        Ok(())
    }

    /// Whether the model holds an object of `objtype` named `name` (never
    /// empty), as MuJoCo's `FindObject` finds one (`user_model.cc:1577-1582`)
    /// in its kind's list (`:850-877`): a body or `xbody` among the bodies
    /// fusion leaves; a mesh among those `discardvisual` has not yet deleted,
    /// and a material or texture among the document's, which MuJoCo refuses
    /// under `discardvisual` (registry `D-DISCARDVISUAL-REFERENCE`); a `dof`
    /// never, MuJoCo having no list of them to look in.
    fn has_object(&self, mjcf: &MjcfModel, objtype: &str, name: &str) -> bool {
        match objtype {
            "body" | "xbody" => self.body_name_to_id.contains_key(name),
            "joint" => self.joint_name_to_id.contains_key(name),
            "geom" => self.geom_name_to_id.contains_key(name),
            "site" => self.site_name_to_id.contains_key(name),
            "camera" => self.camera_names.contains(name),
            "light" => {
                let mut stack = vec![&mjcf.worldbody];
                let mut lights = Vec::new();
                while let Some(body) = stack.pop() {
                    lights.extend(body.lights.iter().map(|light| light.name.as_str()));
                    stack.extend(&body.children);
                }
                holds(lights, name)
            }
            "flex" => holds(mjcf.flex.iter().map(|f| f.name.as_str()), name),
            "mesh" => self.mesh_name_to_id.contains_key(name),
            "skin" => holds(mjcf.skins.iter().map(|s| s.name.as_str()), name),
            "hfield" => self.hfield_name_to_id.contains_key(name),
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
            "equality" => self.eq_name_to_id.contains_key(name),
            "tendon" => self.tendon_name_to_id.contains_key(name),
            "actuator" => self.actuator_name_to_id.contains_key(name),
            "sensor" => self.sensor_name_to_id.contains_key(name),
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
}

/// Whether `names` holds `name`.
fn holds<'a>(names: impl IntoIterator<Item = &'a str>, name: &str) -> bool {
    names.into_iter().any(|n| n == name)
}
