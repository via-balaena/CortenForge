//! The rocket catch's geometry (`docs/SOFT_ROCKET_CATCH_PLAN.md` §3, §4; R3):
//! the booster's distance field, and the pocket's mesh built from a bore
//! profile.
//!
//! Lengths are in metres. The world's `z` is up; the pit's floor is at
//! `z = 0` and its mouth at `z = depth`, on the axis `x = y = 0`. The
//! booster's body frame has its origin at the centre of mass and `z` along
//! its axis toward the nose; its base is at `z = −base`.

use std::f64::consts::TAU;

use crate::executor::{Executor, Obstacle};
use crate::f64::SDF_BRICK;
use crate::f64::{Material, Pose, SdfGridLayout, tet4_volume};
use crate::fixtures::coupling::PAD;
use crate::fixtures::grid::{BakeError, bake, bricks};
use crate::fixtures::tube::ECOFLEX_00_30_VISCOUS_TIME;
use crate::stepping::{RunError, Stepper};
use crate::{ExplicitModel, ModelError};

/// The standard gravity the catch runs under, in m/s².
pub const GRAVITY: f64 = 9.81;

/// The liner's material (plan §4a) with viscous time `viscous_time`: its
/// viscosity is `viscous_time` times its μ.
#[must_use]
pub fn liner(viscous_time: f64) -> Material {
    Material {
        viscosity: viscous_time * PAD.mu,
        ..PAD
    }
}

/// The liner as R3 started it: Ecoflex 00-30's viscous time.
#[must_use]
pub fn starting_liner() -> Material {
    liner(ECOFLEX_00_30_VISCOUS_TIME)
}

/// The liner's viscous time (plan §4a, decision 10): 10 % of critical at the
/// booster's rocking frequency in the band, 3.03 Hz, for a spring and
/// dashpot. R3 measured 10.3 % with it, at 50k and at 100k.
pub const LINER_VISCOUS_TIME: f64 = 10.6e-3;

/// The plan's liner: [`LINER_VISCOUS_TIME`].
#[must_use]
pub fn plan_liner() -> Material {
    liner(LINER_VISCOUS_TIME)
}

/// The booster's shape (plan §3): a cylinder with a flat base, its edge
/// rounded.
///
/// Only the part the pocket can reach is modelled: the nose is far above it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Booster {
    /// The radius.
    pub radius: f64,
    /// The radius of the base's rounded edge.
    pub edge: f64,
    /// How far the centre of mass is above the base.
    pub base: f64,
}

impl Booster {
    /// Plan §3's booster: 1.85 m in radius, its edge rounded at 0.25 m, its
    /// centre of mass 12 m above its base.
    pub const PLAN: Self = Self {
        radius: 1.85,
        edge: 0.25,
        base: 12.0,
    };

    /// The exact signed distance at a body-frame point; negative inside.
    ///
    /// The booster is the core `ρ ≤ R − e`, `z ≥ −base + e` grown by `e`, so
    /// its distance is the core's less `e`; the core is convex, so this is
    /// exact inside as well as out.
    #[must_use]
    pub fn distance(&self, p: [f64; 3]) -> f64 {
        let across = p[0].hypot(p[1]) - (self.radius - self.edge);
        let below = (self.edge - self.base) - p[2];
        across.max(0.0).hypot(below.max(0.0)) + across.max(below).min(0.0) - self.edge
    }

    /// The distance baked at `cell` over the lowest `height` of the booster,
    /// and `margin` beyond it on every side, each rounded out to whole cells.
    ///
    /// Above the grid the clamped lookup reads its top face, the exact
    /// distance for a straight cylinder; beyond its sides and below it the
    /// grid is extended linearly, positive outside the booster.
    ///
    /// # Errors
    /// A [`BakeError`] if the grid cannot be baked.
    pub fn baked(
        &self,
        height: f64,
        margin: f64,
        cell: f64,
    ) -> Result<(SdfGridLayout, Vec<f64>), BakeError> {
        let whole = |length: f64| (length / cell).ceil() * cell;
        let reach = whole(self.radius + margin);
        let (below, above) = (whole(margin), whole(height + margin));
        bake(
            [-reach, -reach, -self.base - below],
            [reach, reach, -self.base + above],
            cell,
            |p| self.distance(p),
        )
    }

    /// The booster as an obstacle at `pose`: its lowest 8 m baked at a
    /// twentieth of its radius (plan §3), with 0.6 m of margin, and at half
    /// that near its surface.
    ///
    /// The base meets its rounded edge with a jump in curvature, which the
    /// coarse grid's cubic reads up to 1.6 mm off (R3). The finer grid, in
    /// bricks wherever one is within two coarse cells of the surface, reads it
    /// within a quarter of that.
    ///
    /// # Errors
    /// A [`BakeError`] if a grid cannot be baked.
    pub fn obstacle(&self, pose: Pose, friction: f64) -> Result<Obstacle, BakeError> {
        let cell = self.radius / 20.0;
        let (grid, values) = self.baked(8.0, 0.6, cell)?;
        let (fine, fine_values) = self.baked(8.0, 0.6, cell / 2.0)?;
        let side = f64::from(SDF_BRICK);
        let reach = 0.5 * 3.0_f64.sqrt() * (side - 1.0) * fine.cell_size + 2.0 * cell;
        let keep = |brick: [u32; 3]| {
            let centre = |axis: usize, origin: f64| {
                origin + (f64::from(brick[axis]) * side + 0.5 * (side - 1.0)) * fine.cell_size
            };
            let at = [
                centre(0, fine.origin_x),
                centre(1, fine.origin_y),
                centre(2, fine.origin_z),
            ];
            self.distance(at).abs() < reach
        };
        Ok(Obstacle {
            grid,
            values,
            fine: Some(bricks(fine, &fine_values, keep)),
            start: 0.0,
            interval: 1.0,
            poses: vec![pose],
            friction,
        })
    }

    /// The booster upright, its base at height `base_height` on the pit's
    /// axis, offset by `(x, y)`.
    #[must_use]
    pub const fn upright(&self, x: f64, y: f64, base_height: f64) -> Pose {
        Pose {
            qw: 1.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            tx: x,
            ty: y,
            tz: base_height + self.base,
        }
    }
}

/// The pit the liner is bonded into (plan §4a): a steel shell, its floor
/// vented at the centre through a steel collar the liner is bonded to too
/// (decision 22).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pit {
    /// The silo's inner radius, where the liner's outer face is bonded.
    pub radius: f64,
    /// Its depth, from the floor to the mouth.
    pub depth: f64,
    /// The floor pad's thickness.
    pub pad: f64,
    /// The radius of the vent through the floor pad: its collar's.
    pub vent: f64,
}

impl Pit {
    /// Plan §4a's pit: 3.2 m in radius and 7 m deep, with a floor pad 0.8 m
    /// thick around a vent of radius 0.8 m.
    pub const PLAN: Self = Self {
        radius: 3.2,
        depth: 7.0,
        pad: 0.8,
        vent: 0.8,
    };
}

/// Why a pocket could not be built.
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum PocketError {
    /// The profile does not run from the mouth down to the floor pad.
    #[error(
        "a bore profile runs from the mouth (height {depth}) down to the floor pad (height {pad}), its heights falling"
    )]
    Heights {
        /// The pit's depth.
        depth: f64,
        /// The floor pad's thickness.
        pad: f64,
    },
    /// A radius is outside the liner.
    #[error(
        "the bore's radius {radius} at height {height} is not between the vent's and the pit's"
    )]
    Radius {
        /// The height.
        height: f64,
        /// The radius.
        radius: f64,
    },
    /// A band's funnel and band do not fit in the pit.
    #[error(
        "the funnel and the band are {length} m long; the pit holds {room} m above the floor pad"
    )]
    DoesNotFit {
        /// Their length.
        length: f64,
        /// The room.
        room: f64,
    },
    /// A mesh with no cells in some direction, or too few around.
    #[error("a pocket mesh needs a cell through the wall, the pad and along, and three around")]
    Cells,
    /// Fewer cells along the wall than the bore has stretches between its
    /// corners.
    #[error(
        "the bore has {stretches} stretches between its corners, and the wall {cells} cells along it"
    )]
    Levels {
        /// The bore's stretches.
        stretches: usize,
        /// The wall's cells along it.
        cells: usize,
    },
    /// The nodes do not fit a `u32` index.
    #[error("the pocket's nodes do not fit a u32 index")]
    TooLarge,
}

/// The bore: its radius down the pit, a polyline through `(height, radius)`
/// points, heights above the pit's floor falling from the mouth to the floor
/// pad's top.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    points: Vec<[f64; 2]>,
}

impl Profile {
    /// The polyline through `points`, checked against `pit`.
    ///
    /// # Errors
    /// [`PocketError::Heights`] unless the first height is the pit's depth,
    /// the last the floor pad's top and the heights fall strictly between;
    /// [`PocketError::Radius`] unless every radius is finite, above the
    /// vent's and below the pit's.
    // The ends are the pit's own heights, given, not computed.
    #[allow(clippy::float_cmp)]
    pub fn new(pit: Pit, points: Vec<[f64; 2]>) -> Result<Self, PocketError> {
        let heights = PocketError::Heights {
            depth: pit.depth,
            pad: pit.pad,
        };
        let (Some(first), Some(last)) = (points.first(), points.last()) else {
            return Err(heights);
        };
        let falling = points.windows(2).all(|w| w[1][0] < w[0][0]);
        if first[0] != pit.depth || last[0] != pit.pad || points.len() < 2 || !falling {
            return Err(heights);
        }
        if let Some(&[height, radius]) = points
            .iter()
            .find(|p| !(p[1].is_finite() && p[1] > pit.vent && p[1] < pit.radius))
        {
            return Err(PocketError::Radius { height, radius });
        }
        Ok(Self { points })
    }

    /// The points.
    #[must_use]
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// The bore's radius at `height`, linear between the points and held
    /// beyond them.
    #[must_use]
    pub fn radius_at(&self, height: f64) -> f64 {
        let first = self.points[0];
        if height >= first[0] {
            return first[1];
        }
        for w in self.points.windows(2) {
            let ([upper, from], [lower, to]) = (w[0], w[1]);
            if height >= lower {
                return from + (to - from) * (upper - height) / (upper - lower);
            }
        }
        self.points[self.points.len() - 1][1]
    }
}

/// The plan's grip band (decision 9): a funnel from the mouth to the band,
/// the band, and the relief below it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// The mouth's radius.
    pub mouth: f64,
    /// The funnel's half-angle, in radians.
    pub half_angle: f64,
    /// The band's radius.
    pub radius: f64,
    /// The band's length.
    pub length: f64,
    /// The relief's radius.
    pub relief: f64,
    /// The height over which the bore steps out from the band to the relief.
    pub relief_run: f64,
}

impl Band {
    /// Plan §4a's starting band: a mouth of 2.5 m, a funnel of 17°, a band
    /// of 1.75 m (5.4 % inside the booster) 2 m long, and a relief of 2.0 m
    /// reached over 0.3 m.
    pub const PLAN: Self = Self {
        mouth: 2.5,
        half_angle: 17.0 * TAU / 360.0,
        radius: 1.75,
        length: 2.0,
        relief: 2.0,
        relief_run: 0.3,
    };

    /// The band's bore in `pit`. A band reaching the floor pad has no relief;
    /// a relief cut short by the pad ends at the radius it has there.
    ///
    /// # Errors
    /// [`PocketError::DoesNotFit`] unless the funnel ends above the floor
    /// pad, and the [`PocketError`] [`Profile::new`] gives a bad radius.
    pub fn profile(&self, pit: Pit) -> Result<Profile, PocketError> {
        let funnel = (self.mouth - self.radius) / self.half_angle.tan();
        let room = pit.depth - pit.pad;
        if !(funnel.is_finite() && funnel >= 0.0 && funnel < room) {
            return Err(PocketError::DoesNotFit {
                length: funnel + self.length,
                room,
            });
        }
        let band_top = pit.depth - funnel;
        let band_foot = band_top - self.length;
        let mut points = vec![[pit.depth, self.mouth]];
        if funnel > 0.0 {
            points.push([band_top, self.radius]);
        }
        if band_foot <= pit.pad {
            points.push([pit.pad, self.radius]);
            return Profile::new(pit, points);
        }
        points.push([band_foot, self.radius]);
        let relieved = band_foot - self.relief_run;
        if relieved <= pit.pad {
            let reached = (band_foot - pit.pad) / self.relief_run;
            points.push([pit.pad, self.radius + (self.relief - self.radius) * reached]);
        } else {
            points.push([relieved, self.relief]);
            points.push([pit.pad, self.relief]);
        }
        Profile::new(pit, points)
    }

    /// The height of the band's top above the pit's floor.
    #[must_use]
    pub fn top(&self, pit: Pit) -> f64 {
        pit.depth - (self.mouth - self.radius) / self.half_angle.tan()
    }
}

/// One of the pocket's four sizes (plan §4b), or any other cell counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PocketMesh {
    /// 32 around; 3 through the wall and 14 along it; the pad 2 thick with 2
    /// inside the bore: 9 984 elements.
    TenK,
    /// 48 around; 5 through the wall and 30 along it; the pad 3 thick with
    /// 3 inside the bore: 50 112 elements.
    FiftyK,
    /// 64 around; 6 through the wall and 38 along it; the pad 4 thick with
    /// 4 inside the bore: 102 912 elements.
    HundredK,
    /// 80 around; 8 through the wall and 48 along it; the pad 5 thick with
    /// 5 inside the bore: 215 520 elements. Held out (decision 20): the
    /// 100k's counts each 1.25 times, near enough.
    TwoHundredK,
    /// Any cell counts.
    Cells {
        /// Cells around.
        circumferential: usize,
        /// Cells through the wall.
        radial: usize,
        /// Cells along the wall, from the floor pad to the mouth.
        wall_axial: usize,
        /// Cells through the floor pad.
        pad_axial: usize,
        /// Cells across the floor pad from the vent to the bore's foot.
        pad_inner: usize,
    },
}

impl PocketMesh {
    /// `(circumferential, radial, wall_axial, pad_axial, pad_inner)`.
    const fn cells(self) -> (usize, usize, usize, usize, usize) {
        match self {
            Self::TenK => (32, 3, 14, 2, 2),
            Self::FiftyK => (48, 5, 30, 3, 3),
            Self::HundredK => (64, 6, 38, 4, 4),
            Self::TwoHundredK => (80, 8, 48, 5, 5),
            Self::Cells {
                circumferential,
                radial,
                wall_axial,
                pad_axial,
                pad_inner,
            } => (circumferential, radial, wall_axial, pad_axial, pad_inner),
        }
    }
}

/// The wall's `cells + 1` level heights, from the floor pad's top to the
/// mouth, with one on each of the bore's corners (`Pocket::new`).
// Cell counts are small; `usize → f64` is exact for them.
#[allow(clippy::cast_precision_loss)]
fn wall_levels(pit: Pit, profile: &Profile, cells: usize) -> Result<Vec<f64>, PocketError> {
    let mut corners: Vec<f64> = profile
        .points()
        .iter()
        .map(|p| p[0])
        .filter(|&z| z > pit.pad && z < pit.depth)
        .collect();
    corners.push(pit.pad);
    corners.push(pit.depth);
    corners.sort_by(f64::total_cmp);
    corners.dedup();
    let lengths: Vec<f64> = corners.windows(2).map(|w| w[1] - w[0]).collect();
    let stretches = lengths.len();
    if cells < stretches {
        return Err(PocketError::Levels { stretches, cells });
    }
    // One cell to each stretch, then each next to the stretch whose cells
    // are longest; ties to the higher.
    let mut counts = vec![1_usize; stretches];
    for _ in stretches..cells {
        let longest = (0..stretches)
            .max_by(|&a, &b| {
                (lengths[a] / counts[a] as f64).total_cmp(&(lengths[b] / counts[b] as f64))
            })
            .unwrap_or(0);
        counts[longest] += 1;
    }
    let mut levels = vec![pit.pad];
    for (s, w) in corners.windows(2).enumerate() {
        for c in 1..counts[s] {
            levels.push(w[0] + (w[1] - w[0]) * c as f64 / counts[s] as f64);
        }
        levels.push(w[1]);
    }
    Ok(levels)
}

/// A node of the pocket's cross-section in `(r, z)`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SectionNode {
    r: f64,
    z: f64,
    /// On the pit's wall or floor, or the vent's collar: bonded.
    held: bool,
    /// On the bore.
    bore: bool,
}

/// The pocket's liner meshed: its cross-section in `(r, z)`, two structured
/// blocks (the wall, and the floor pad) sharing the nodes on the line they
/// meet on, turned about the axis.
///
/// Each cell is split into six tetrahedra around the same body diagonal, as
/// [`crate::fixtures::tube::Tube`]'s are, so shared faces match, between
/// the blocks and across the wrap too. Nodes lie exactly on circles.
#[derive(Clone, Debug, PartialEq)]
pub struct Pocket {
    pit: Pit,
    circumferential: usize,
    section: Vec<SectionNode>,
    /// Each cell's corners, as section nodes: `(i, k)`, `(i + 1, k)`,
    /// `(i, k + 1)`, `(i + 1, k + 1)`, `i` outward and `k` up.
    quads: Vec<[usize; 4]>,
}

impl Pocket {
    /// The liner of `pit` around the bore `profile`, meshed as `mesh` says.
    ///
    /// The wall's levels put a node on each of the bore's corners, so every
    /// size meshes the same bore: between corners they are even, the cells
    /// shared out so that each stretch has at least one and the longest
    /// cell is as short as can be. At each level the nodes run evenly from
    /// the bore out to the pit's wall. The floor pad's run evenly from the vent to the
    /// bore's foot, then on as the wall's lowest level does.
    ///
    /// # Errors
    /// [`PocketError::Cells`] for a mesh with no cells in some direction or
    /// fewer than three around, [`PocketError::Levels`] for fewer cells along
    /// the wall than the bore has stretches between its corners, and [`PocketError::TooLarge`] if the nodes do
    /// not fit a `u32` index.
    // Level counts are small; `usize → f64` is exact for them.
    #[allow(clippy::cast_precision_loss)]
    pub fn new(pit: Pit, profile: &Profile, mesh: PocketMesh) -> Result<Self, PocketError> {
        let (circumferential, radial, wall_axial, pad_axial, pad_inner) = mesh.cells();
        if circumferential < 3 || radial == 0 || wall_axial == 0 || pad_axial == 0 || pad_inner == 0
        {
            return Err(PocketError::Cells);
        }
        let mut section = Vec::new();
        let mut quads = Vec::new();

        // The wall: level k from the pad's top (k = 0) to the mouth.
        let levels = wall_levels(pit, profile, wall_axial)?;
        let wall = |i: usize, k: usize| k * (radial + 1) + i;
        for &z in &levels {
            let bore = profile.radius_at(z);
            for i in 0..=radial {
                section.push(SectionNode {
                    r: if i == radial {
                        pit.radius
                    } else {
                        bore + (pit.radius - bore) * i as f64 / radial as f64
                    },
                    z,
                    held: i == radial,
                    bore: i == 0,
                });
            }
        }
        for k in 0..wall_axial {
            for i in 0..radial {
                quads.push([
                    wall(i, k),
                    wall(i + 1, k),
                    wall(i, k + 1),
                    wall(i + 1, k + 1),
                ]);
            }
        }

        // The floor pad: level m from the pit's floor (m = 0) to its top,
        // which shares the wall's lowest level from the bore's foot out.
        let foot = profile.radius_at(pit.pad);
        let across = pad_inner + radial;
        let mut pad = vec![vec![0; across + 1]; pad_axial + 1];
        for (m, row) in pad.iter_mut().enumerate() {
            let z = if m == pad_axial {
                pit.pad
            } else {
                pit.pad * m as f64 / pad_axial as f64
            };
            for (i, slot) in row.iter_mut().enumerate() {
                if m == pad_axial && i >= pad_inner {
                    *slot = wall(i - pad_inner, 0);
                    continue;
                }
                let r = if i <= pad_inner {
                    pit.vent + (foot - pit.vent) * i as f64 / pad_inner as f64
                } else if i == across {
                    pit.radius
                } else {
                    foot + (pit.radius - foot) * (i - pad_inner) as f64 / radial as f64
                };
                *slot = section.len();
                section.push(SectionNode {
                    r,
                    z,
                    held: m == 0 || i == 0 || i == across,
                    bore: false,
                });
            }
        }
        for m in 0..pad_axial {
            for i in 0..across {
                quads.push([pad[m][i], pad[m][i + 1], pad[m + 1][i], pad[m + 1][i + 1]]);
            }
        }

        let pocket = Self {
            pit,
            circumferential,
            section,
            quads,
        };
        if u32::try_from(pocket.node_count()).is_err() {
            return Err(PocketError::TooLarge);
        }
        Ok(pocket)
    }

    /// The pit.
    #[must_use]
    pub const fn pit(&self) -> Pit {
        self.pit
    }

    /// The number of nodes.
    #[must_use]
    pub const fn node_count(&self) -> usize {
        self.section.len() * self.circumferential
    }

    /// The number of elements.
    #[must_use]
    pub const fn element_count(&self) -> usize {
        6 * self.quads.len() * self.circumferential
    }

    // Checked against `u32` in `new`.
    #[allow(clippy::cast_possible_truncation)]
    const fn node(&self, section: usize, j: usize) -> u32 {
        (section * self.circumferential + j % self.circumferential) as u32
    }

    /// Every node's rest position.
    // Level counts are small; `usize → f64` is exact for them.
    #[allow(clippy::cast_precision_loss)]
    #[must_use]
    pub fn rest_positions(&self) -> Vec<[f64; 3]> {
        let mut positions = Vec::with_capacity(self.node_count());
        for node in &self.section {
            for j in 0..self.circumferential {
                let theta = TAU * j as f64 / self.circumferential as f64;
                positions.push([node.r * theta.cos(), node.r * theta.sin(), node.z]);
            }
        }
        positions
    }

    /// Every element, positively oriented.
    #[must_use]
    pub fn elements(&self) -> Vec<[u32; 4]> {
        let positions = self.rest_positions();
        let orders = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let mut elements = Vec::with_capacity(self.element_count());
        for quad in &self.quads {
            // Corner `(di, dj, dk)`: outward, around, up.
            let corner = |c: [usize; 3], j: usize| self.node(quad[c[0] + 2 * c[2]], j + c[1]);
            for j in 0..self.circumferential {
                for order in orders {
                    let mut at = [0, 0, 0];
                    let mut tet = [corner(at, j); 4];
                    for (slot, &axis) in order.iter().enumerate() {
                        at[axis] += 1;
                        tet[slot + 1] = corner(at, j);
                    }
                    if volume(tet.map(|n| positions[n as usize])) < 0.0 {
                        tet.swap(1, 2);
                    }
                    elements.push(tet);
                }
            }
        }
        elements
    }

    /// Whether each node is held: those bonded to the pit's wall and floor,
    /// and to the vent's collar.
    #[must_use]
    pub fn held(&self) -> Vec<bool> {
        self.section
            .iter()
            .flat_map(|n| std::iter::repeat_n(n.held, self.circumferential))
            .collect()
    }

    /// The nodes on the bore, with their rest heights.
    #[must_use]
    pub fn bore_nodes(&self) -> Vec<(u32, f64)> {
        self.section
            .iter()
            .enumerate()
            .filter(|(_, n)| n.bore)
            .flat_map(|(s, n)| (0..self.circumferential).map(move |j| (self.node(s, j), n.z)))
            .collect()
    }

    /// The liner in one `material`, bonded to the pit, under `gravity`.
    ///
    /// # Errors
    /// A [`ModelError`] if the model is rejected.
    pub fn model(&self, material: Material, gravity: f64) -> Result<ExplicitModel, ModelError> {
        let elements = self.elements();
        let count = elements.len();
        ExplicitModel::new(
            self.rest_positions(),
            elements,
            vec![material; count],
            self.held(),
        )?
        .with_gravity([0.0, 0.0, -gravity])
    }

    /// The mesh's quality (plan §4b).
    #[must_use]
    pub fn quality(&self) -> Quality {
        let positions = self.rest_positions();
        let mut quality = Quality {
            smallest_volume: f64::INFINITY,
            smallest_dihedral: f64::INFINITY,
            largest_dihedral: 0.0,
            largest_aspect: 0.0,
            shortest_edge: f64::INFINITY,
        };
        for tet in self.elements() {
            let x = tet.map(|n| positions[n as usize]);
            let (smallest, largest) = dihedrals(x);
            quality.smallest_volume = quality.smallest_volume.min(volume(x));
            quality.smallest_dihedral = quality.smallest_dihedral.min(smallest);
            quality.largest_dihedral = quality.largest_dihedral.max(largest);
            quality.largest_aspect = quality.largest_aspect.max(aspect(x));
            for (a, b) in EDGES {
                quality.shortest_edge = quality.shortest_edge.min(length(sub(x[b], x[a])));
            }
        }
        quality
    }
}

/// A mesh's quality, over its elements.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quality {
    /// The smallest rest volume; positive when every element is positively
    /// oriented.
    pub smallest_volume: f64,
    /// The smallest dihedral angle, in degrees.
    pub smallest_dihedral: f64,
    /// The largest dihedral angle, in degrees.
    pub largest_dihedral: f64,
    /// The largest aspect ratio: the circumradius over three times the
    /// inradius, 1 for a regular tetrahedron.
    pub largest_aspect: f64,
    /// The shortest edge.
    pub shortest_edge: f64,
}

const EDGES: [(usize, usize); 6] = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn length(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

const fn volume(x: [[f64; 3]; 4]) -> f64 {
    tet4_volume([
        x[0][0], x[0][1], x[0][2], x[1][0], x[1][1], x[1][2], x[2][0], x[2][1], x[2][2], x[3][0],
        x[3][1], x[3][2],
    ])
}

/// The outward unit normal of the face opposite corner `opposite`.
fn face_normal(corners: [[f64; 3]; 4], opposite: usize) -> [f64; 3] {
    let [first, second, third] = match opposite {
        0 => [1, 2, 3],
        1 => [0, 2, 3],
        2 => [0, 1, 3],
        _ => [0, 1, 2],
    }
    .map(|c| corners[c]);
    let normal = cross(sub(second, first), sub(third, first));
    let outward = if dot(normal, sub(corners[opposite], first)) > 0.0 {
        -1.0
    } else {
        1.0
    };
    let scale = outward / length(normal);
    normal.map(|c| c * scale)
}

/// The smallest and largest dihedral angles, in degrees.
fn dihedrals(x: [[f64; 3]; 4]) -> (f64, f64) {
    let normals = [0, 1, 2, 3].map(|i| face_normal(x, i));
    let (mut smallest, mut largest) = (f64::INFINITY, 0.0_f64);
    for (a, b) in EDGES {
        // The edge `ab` is shared by the faces opposite the other two.
        let [c, d] = match (a, b) {
            (0, 1) => [2, 3],
            (0, 2) => [1, 3],
            (0, 3) => [1, 2],
            (1, 2) => [0, 3],
            (1, 3) => [0, 2],
            _ => [0, 1],
        };
        let angle = 180.0
            - dot(normals[c], normals[d])
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
        smallest = smallest.min(angle);
        largest = largest.max(angle);
    }
    (smallest, largest)
}

/// The circumradius over three times the inradius.
fn aspect(x: [[f64; 3]; 4]) -> f64 {
    let (a, b, c) = (sub(x[1], x[0]), sub(x[2], x[0]), sub(x[3], x[0]));
    let six_volume = dot(a, cross(b, c)).abs();
    let area = |p: usize, q: usize, r: usize| 0.5 * length(cross(sub(x[q], x[p]), sub(x[r], x[p])));
    let surface = area(1, 2, 3) + area(0, 2, 3) + area(0, 1, 3) + area(0, 1, 2);
    let inradius = 0.5 * six_volume / surface;
    let (bc, ca, ab) = (cross(b, c), cross(c, a), cross(a, b));
    let (la, lb, lc) = (dot(a, a), dot(b, b), dot(c, c));
    let centre = [
        la * bc[0] + lb * ca[0] + lc * ab[0],
        la * bc[1] + lb * ca[1] + lc * ab[1],
        la * bc[2] + lb * ca[2] + lc * ab[2],
    ];
    let circumradius = length(centre) / (2.0 * six_volume);
    circumradius / (3.0 * inradius)
}

/// The settle's criterion (plan §5): the kinetic energy below this fraction
/// of the internal energy.
pub const SETTLED: f64 = 1e-6;

/// The mass damping a settle of `pocket` in `material` runs at (decision 10).
///
/// It is twice the angular frequency `(π/2) c_s / t` of a shear wave a
/// quarter of its length across the liner's thickest wall `t`, the estimate
/// of its slowest mode, which this damps critically.
#[must_use]
pub fn settle_damping(pocket: &Pocket, profile: &Profile, material: Material) -> f64 {
    let thinnest_bore = profile
        .points()
        .iter()
        .map(|p| p[1])
        .fold(f64::INFINITY, f64::min);
    let thickest = pocket.pit().radius - thinnest_bore;
    let shear_speed = (material.mu / material.density).sqrt();
    2.0 * std::f64::consts::FRAC_PI_2 * shear_speed / thickest
}

/// Step until a monitor read finds the kinetic energy under [`SETTLED`] of
/// the internal energy, or the time reaches `limit`; whether it settled.
///
/// # Errors
/// The [`RunError`] a step stops with.
pub fn settle<E: Executor>(stepper: &mut Stepper<E>, limit: f64) -> Result<bool, RunError> {
    loop {
        let reads = stepper.samples().len();
        stepper.step()?;
        if let Some(read) = stepper.samples().get(reads) {
            let m = read.monitors;
            if m.kinetic_energy < SETTLED * m.internal_energy {
                return Ok(true);
            }
        }
        if stepper.time() >= limit {
            return Ok(false);
        }
    }
}
