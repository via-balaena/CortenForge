//! `discardvisual` as MuJoCo 3.5.0 makes it (book Rigid-loading L39; ledger
//! L336, L342): every geom and mesh is built and checked, and each body's
//! inertia comes from all its geoms, before the visual geoms and meshes are
//! deleted and every reference to one renumbered (`mjCModel::IndexAssets`
//! with `discard`, `user_model.cc:1987-2023`, once every element has
//! compiled, `:4976`).
//!
//! A geom is visual where its `contype` and `conaffinity` are both 0
//! (`user_objects.cc:3672`) and nothing MuJoCo marks not visual names it: a
//! contact pair (`:5675-5676`), a spatial tendon's geom wrap (`:6396`), a
//! sensor's object or reference (`:7110`, `:7139`), a tuple's element
//! (`:7918`). This crate's
//! distance equality, which MuJoCo refuses, keeps its geoms too. A mesh is
//! visual where no geom that is not visual names it (`:1893-1895`), a
//! primitive fitted to it among them; MuJoCo's sensor on a mesh marks one too
//! (`:7113`, `:7142`), which this crate does not make (no sensor here takes a
//! mesh).

use std::collections::{HashMap, HashSet};

use sim_core::{EqualityType, MjObjectType, WrapType};

use super::{ModelBuilder, find_object};
use crate::error::MjcfError;
use crate::types::{MjcfGeom, MjcfModel, MjcfSensorType, SpatialPathElement};

/// The names of the geoms MuJoCo marks not visual, so that `discardvisual`
/// keeps them: those a contact pair, a spatial tendon's geom wrap, a sensor's
/// geom object or reference, a distance equality or a `<custom>` tuple's
/// element names. A frame sensor
/// whose `objtype` is not written, which MuJoCo refuses and this crate reads
/// by its name, keeps a geom of that name. With them, the names of the
/// meshes a geom that is not visual names (`meshes`) and of those any geom
/// names (`named_meshes`). A reference written "" is held as "", which names
/// no geom here: the geom it binds, and that geom's mesh, are kept by
/// [`ModelBuilder::discard_visual`], which finds it as fusion left the geoms.
pub struct Referenced {
    geoms: HashSet<String>,
    meshes: HashSet<String>,
    named_meshes: HashSet<String>,
}

impl Referenced {
    /// The names `mjcf` references.
    pub fn of(mjcf: &MjcfModel) -> Self {
        let mut names = HashSet::new();
        for pair in &mjcf.contact.pairs {
            names.insert(pair.geom1.clone());
            names.insert(pair.geom2.clone());
        }
        for tendon in &mjcf.tendons {
            for element in &tendon.path_elements {
                if let SpatialPathElement::Geom { geom, .. } = element {
                    names.insert(geom.clone());
                }
            }
        }
        for sensor in &mjcf.sensors {
            let frame = matches!(
                sensor.sensor_type,
                MjcfSensorType::Framepos
                    | MjcfSensorType::Framequat
                    | MjcfSensorType::Framexaxis
                    | MjcfSensorType::Frameyaxis
                    | MjcfSensorType::Framezaxis
                    | MjcfSensorType::Framelinvel
                    | MjcfSensorType::Frameangvel
                    | MjcfSensorType::Framelinacc
                    | MjcfSensorType::Frameangacc
            );
            let object = sensor.objtype.as_deref();
            if object == Some("geom") || (frame && object.is_none()) {
                names.extend(sensor.objname.clone());
            }
            if sensor.reftype.as_deref() == Some("geom") {
                names.extend(sensor.refname.clone());
            }
            names.extend(sensor.geom1.clone());
            names.extend(sensor.geom2.clone());
        }
        for distance in &mjcf.equality.distances {
            names.insert(distance.geom1.clone());
            names.extend(distance.geom2.clone());
        }
        // A tuple's geom elements, each by its name as MuJoCo's compiler
        // holds it ([`super::tuple::tuple_names`]).
        for tuple in &mjcf.tuples {
            names.extend(
                tuple
                    .elements
                    .iter()
                    .zip(super::tuple::tuple_names(tuple))
                    .filter(|(element, _)| element.objtype == "geom")
                    .map(|(_, name)| name.to_owned()),
            );
        }
        let mut referenced = Self {
            geoms: names,
            meshes: HashSet::new(),
            named_meshes: HashSet::new(),
        };
        let (mut meshes, mut named) = (HashSet::new(), HashSet::new());
        let mut bodies = vec![&mjcf.worldbody];
        while let Some(body) = bodies.pop() {
            for geom in &body.geoms {
                if let Some(mesh) = geom.mesh.as_deref().filter(|m| !m.is_empty()) {
                    named.insert(mesh.to_string());
                    if !referenced.geom_is_visual(geom) {
                        meshes.insert(mesh.to_string());
                    }
                }
            }
            bodies.extend(&body.children);
        }
        referenced.meshes = meshes;
        referenced.named_meshes = named;
        referenced
    }

    /// Whether any geom names the mesh `name`, a visual one among them.
    pub fn names_mesh(&self, name: &str) -> bool {
        self.named_meshes.contains(name)
    }

    /// Whether `discardvisual` keeps the mesh `name`: a geom that is not
    /// visual names it.
    pub fn keeps_mesh(&self, name: &str) -> bool {
        self.meshes.contains(name)
    }

    /// Whether a geom of this resolved `contype` and `conaffinity` and this
    /// name is visual. A geom written `name=""` is unnamed: a reference
    /// written "" keeps only the geom it binds (review RL-12c4 RB-1).
    fn is_visual(&self, contype: u32, conaffinity: u32, name: Option<&str>) -> bool {
        contype == 0
            && conaffinity == 0
            && !name.is_some_and(|n| !n.is_empty() && self.geoms.contains(n))
    }

    /// Whether the tree's `geom` is visual, its `contype` and `conaffinity`
    /// as its class resolved them (1 where neither writes one), as the
    /// builder keeps them.
    pub fn geom_is_visual(&self, geom: &MjcfGeom) -> bool {
        // As `process_geom` keeps them: a negative mask is not 0 either way.
        #[allow(clippy::cast_sign_loss)]
        let mask = |v: Option<i32>| v.unwrap_or(1) as u32;
        self.is_visual(
            mask(geom.contype),
            mask(geom.conaffinity),
            geom.name.as_deref(),
        )
    }
}

/// Each kept element's index after the discard, `None` for a discarded one
/// (`DeleteElements`, `user_model.cc:1744-1780`: the kept keep their order).
fn renumbered(keep: &[bool]) -> Vec<Option<usize>> {
    let mut next = 0;
    keep.iter()
        .map(|&k| {
            k.then(|| {
                next += 1;
                next - 1
            })
        })
        .collect()
}

/// `v` without the entries `keep` does not keep.
fn retain<T>(v: &mut Vec<T>, keep: &[bool]) {
    debug_assert_eq!(v.len(), keep.len());
    let mut kept = keep.iter();
    v.retain(|_| *kept.next().unwrap_or(&true));
}

impl ModelBuilder {
    /// Delete the visual geoms and the meshes no kept geom names, as
    /// MuJoCo's `IndexAssets` does under `discardvisual`, once every element
    /// has been built and checked: each body keeps the mass, inertia and
    /// inertial frame its geoms gave it, the visual ones among them, and
    /// every geom and mesh reference is renumbered. The geom a reference
    /// written "" binds, if it is of type `sdf` with a `<plugin>`, is this
    /// crate's refusal (registry D-GEOM-SDF-PLUGIN), returned to be named
    /// after the keyframes with the others [`super::geom::sdf_plugin_fault`]
    /// finds.
    pub(crate) fn discard_visual(&mut self, referenced: &Referenced) -> Option<MjcfError> {
        // A reference written "" names the last unnamed geom as fusion left
        // the geoms, before the discard ([`find_object`]), which MuJoCo marks
        // not visual as it marks one a name finds (`IndexAssets`,
        // `user_model.cc:4976`, after the pairs are compiled again past
        // fusion, `:4953`), and keeps with its mesh (review RL-12c4 RB-2).
        let empty = referenced
            .geoms
            .contains("")
            .then(|| find_object(&HashMap::new(), &self.geom_name, ""))
            .flatten();
        let keep: Vec<bool> = (0..self.geom_type.len())
            .map(|g| {
                empty == Some(g)
                    || !referenced.is_visual(
                        self.geom_contype[g],
                        self.geom_conaffinity[g],
                        self.geom_name[g].as_deref(),
                    )
            })
            .collect();
        // The mesh it names, whatever its type: MuJoCo marks the mesh of each
        // geom that is not visual (`user_model.cc:1890-1895`), a primitive
        // fitted to it among them (review RL-12c4 FA-1).
        let empty_mesh = empty.and_then(|g| self.geom_mesh_named[g].as_deref());
        let mesh_keep: Vec<bool> = self
            .mesh_name
            .iter()
            .map(|name| referenced.keeps_mesh(name) || empty_mesh == Some(name.as_str()))
            .collect();
        let sdf_plugin = empty
            .filter(|&g| self.geom_sdf_plugin[g])
            .map(|g| super::geom::sdf_plugin_error(self.geom_name[g].as_deref().unwrap_or("")));
        let geom_id = renumbered(&keep);
        let mesh_id = renumbered(&mesh_keep);
        // A reference to a geom MuJoCo marks not visual, which is kept.
        let kept_geom = |g: usize| {
            debug_assert!(geom_id[g].is_some(), "a referenced geom {g} was deleted");
            geom_id[g].unwrap_or(g)
        };

        // Each body's geoms, contiguous in the builder's order.
        let kept_before = |end: usize| keep[..end].iter().filter(|&&k| k).count();
        for b in 0..self.body_geom_adr.len() {
            let (adr, num) = (self.body_geom_adr[b], self.body_geom_num[b]);
            self.body_geom_adr[b] = kept_before(adr);
            self.body_geom_num[b] = kept_before(adr + num) - kept_before(adr);
        }

        let kept: Vec<usize> = (0..keep.len()).filter(|&g| keep[g]).collect();
        self.select_geoms(&kept);
        for mesh in &mut self.geom_mesh {
            *mesh = mesh.and_then(|m| mesh_id[m]);
        }

        retain(&mut self.mesh_name, &mesh_keep);
        retain(&mut self.mesh_data, &mesh_keep);
        retain(&mut self.mesh_props, &mesh_keep);
        self.mesh_name_to_id = self
            .mesh_name
            .iter()
            .enumerate()
            .map(|(m, name)| (name.clone(), m))
            .collect();

        for (w, &kind) in self.wrap_type.iter().enumerate() {
            if kind == WrapType::Geom {
                self.wrap_objid[w] = kept_geom(self.wrap_objid[w]);
            }
        }
        for s in 0..self.sensor_objid.len() {
            if self.sensor_objtype[s] == MjObjectType::Geom {
                self.sensor_objid[s] = kept_geom(self.sensor_objid[s]);
            }
            if self.sensor_reftype[s] == MjObjectType::Geom {
                self.sensor_refid[s] = kept_geom(self.sensor_refid[s]);
            }
        }
        for pair in &mut self.contact_pairs {
            pair.geom1 = kept_geom(pair.geom1);
            pair.geom2 = kept_geom(pair.geom2);
        }
        self.contact_pair_set = self
            .contact_pair_set
            .iter()
            .map(|&(a, b)| (kept_geom(a), kept_geom(b)))
            .collect();
        for e in 0..self.eq_type.len() {
            if self.eq_type[e] == EqualityType::Distance {
                for id in [&mut self.eq_obj1id[e], &mut self.eq_obj2id[e]] {
                    if *id < keep.len() {
                        *id = kept_geom(*id);
                    }
                }
            }
        }
        sdf_plugin
    }
}

#[cfg(test)]
#[allow(clippy::expect_used, clippy::unwrap_used)]
mod tests {
    use crate::builder::load_model;
    use nalgebra::Vector3;

    #[test]
    fn test_discardvisual_removes_visual_geoms() {
        let model = load_model(
            r#"
            <mujoco>
                <compiler angle="radian" discardvisual="true"/>
                <worldbody>
                    <body name="b" pos="0 0 0">
                        <geom name="collision" type="sphere" size="0.1" contype="1" conaffinity="1"/>
                        <geom name="visual" type="sphere" size="0.12" contype="0" conaffinity="0"/>
                    </body>
                </worldbody>
            </mujoco>
            "#,
        )
        .expect("should load");
        // Only collision geom should remain
        assert_eq!(model.ngeom, 1, "visual geom should be discarded");
    }

    #[test]
    fn test_discardvisual_false_keeps_all_geoms() {
        let model = load_model(
            r#"
            <mujoco>
                <compiler angle="radian" discardvisual="false"/>
                <worldbody>
                    <body name="b" pos="0 0 0">
                        <geom name="collision" type="sphere" size="0.1" contype="1" conaffinity="1"/>
                        <geom name="visual" type="sphere" size="0.12" contype="0" conaffinity="0"/>
                    </body>
                </worldbody>
            </mujoco>
            "#,
        )
        .expect("should load");
        assert_eq!(
            model.ngeom, 2,
            "all geoms should remain when discardvisual=false"
        );
    }

    #[test]
    fn test_discardvisual_protects_sensor_referenced_geom() {
        let model = load_model(
            r#"
            <mujoco>
                <compiler angle="radian" discardvisual="true"/>
                <worldbody>
                    <body name="b" pos="0 0 0">
                        <joint name="j1" type="hinge" axis="0 0 1"/>
                        <geom name="collision_geom" type="sphere" size="0.1" mass="1"/>
                        <geom name="visual_ref" type="sphere" size="0.2" contype="0" conaffinity="0"/>
                    </body>
                </worldbody>
                <sensor>
                    <framepos name="vis_sensor" objname="visual_ref"/>
                </sensor>
            </mujoco>
            "#,
        )
        .expect("should load");

        assert_eq!(
            model.ngeom, 2,
            "sensor-referenced visual geom should be protected from discard"
        );
    }

    // -- discardvisual and a frame --

    #[test]
    fn test_discardvisual_geom_inside_frame() {
        let model = load_model(
            r#"
            <mujoco>
                <compiler discardvisual="true"/>
                <worldbody>
                    <body name="b">
                        <frame pos="1 0 0">
                            <geom type="sphere" size="0.1" contype="0" conaffinity="0"/>
                        </frame>
                        <geom type="sphere" size="0.1" pos="0 0 0"/>
                    </body>
                </worldbody>
            </mujoco>
        "#,
        )
        .unwrap();
        // Only the non-visual geom should survive
        assert_eq!(
            model.geom_pos.len(),
            1,
            "discardvisual should remove visual geom from frame"
        );
        let pos = model.geom_pos[0];
        assert!(
            (pos - Vector3::new(0.0, 0.0, 0.0)).norm() < 1e-4,
            "surviving geom should be at origin"
        );
    }
}
