//! Campaign catalog: chapters, level metadata, parameter tuners, and camera presets.

use std::collections::BTreeSet;

use bevy::prelude::{Resource, Vec3};

/// High-level curriculum chapter grouping three related interactive lessons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ChapterId {
    /// Chapter 1: rigid-body kinematics, energy, integrators, and joint limits.
    RigidMechanics,
    /// Chapter 2: Coulomb friction, contact impedance, and SDF-native collision.
    ContactAndSdf,
    /// Chapter 3: spatial tendons, PD actuators, and antagonist Hill muscles.
    MechanismsAndMuscles,
    /// Chapter 4: Neo-Hookean soft bodies and two-way rigid–soft coupling.
    SoftAndCoupled,
    /// Chapter 5: procedural SDF design, articulated mechanisms, lattices, and printing.
    DesignToPrint,
}

impl ChapterId {
    /// All five chapters in curriculum order.
    pub const ALL: [Self; 5] = [
        Self::RigidMechanics,
        Self::ContactAndSdf,
        Self::MechanismsAndMuscles,
        Self::SoftAndCoupled,
        Self::DesignToPrint,
    ];

    /// Short display title for the chapter sidebar.
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::RigidMechanics => "1. Rigid Mechanics",
            Self::ContactAndSdf => "2. Contact & SDF",
            Self::MechanismsAndMuscles => "3. Tendons & Muscles",
            Self::SoftAndCoupled => "4. Soft & Coupled",
            Self::DesignToPrint => "5. Design -> Print",
        }
    }

    /// One-line summary of the domain crates highlighted in this chapter.
    #[must_use]
    pub const fn subtitle(self) -> &'static str {
        match self {
            Self::RigidMechanics => "mujoco + sim-bridge + sim-bevy",
            Self::ContactAndSdf => "friction, solref/solimp, cf-design SDF",
            Self::MechanismsAndMuscles => "spatial wrap, PD servo, Hill muscles",
            Self::SoftAndCoupled => "sim-soft FEM + sim-coupling + sim-bevy-soft",
            Self::DesignToPrint => "cf-design + mesh-shell + mesh-lattice + printability",
        }
    }
}

/// Unique identifier for each of the 15 playable levels in CortenForge Lab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum LevelId {
    /// 1.1 Pendulum energy conservation and viscous damping.
    #[default]
    PendulumEnergy,
    /// 1.2 Twin double pendulums demonstrating chaos and RK4 vs Euler.
    DoublePendulumChaos,
    /// 1.3 Joint-limit stops and elastic compliance.
    JointLimitsStop,
    /// 2.1 Inclined-plane Coulomb friction threshold.
    FrictionSlope,
    /// 2.2 Contact impedance (`solref`) bounce tuning.
    BounceImpedance,
    /// 2.3 Concave SDF ball-in-bowl compiled directly from `cf-design`.
    SdfBallInBowl,
    /// 3.1 Spatial tendon wrapping around a cylinder obstacle.
    SpatialTendonWrap,
    /// 3.2 Two-DOF arm PD servo tracking and damping.
    PdServoTracking,
    /// 3.3 Opposing biceps/triceps Hill muscle cocontraction.
    AntagonistMuscles,
    /// 4.1 Neo-Hookean soft sphere drop-and-settle FEM replay.
    SoftSphereDrop,
    /// 4.2 Soft cube compression vs uniaxial analytic stress/strain bounds.
    CompressiveBlock,
    /// 4.3 Two-way coupled dynamic striker rebounding off a soft buffer.
    CoupledImpact,
    /// 5.1 Live procedural CSG bio-solid sculpting with `cf-design`.
    BioSolidSculptor,
    /// 5.2 Print-in-place articulated tendon finger compiled into MuJoCo.
    TendonFinger,
    /// 5.3 Five-stage gripper pipeline: Design -> Sim -> Stress -> Lattice -> Print.
    FullPipeline,
}

impl LevelId {
    /// All 15 levels in campaign order.
    pub const ALL: [Self; 15] = [
        Self::PendulumEnergy,
        Self::DoublePendulumChaos,
        Self::JointLimitsStop,
        Self::FrictionSlope,
        Self::BounceImpedance,
        Self::SdfBallInBowl,
        Self::SpatialTendonWrap,
        Self::PdServoTracking,
        Self::AntagonistMuscles,
        Self::SoftSphereDrop,
        Self::CompressiveBlock,
        Self::CoupledImpact,
        Self::BioSolidSculptor,
        Self::TendonFinger,
        Self::FullPipeline,
    ];

    /// Zero-based index into [`Self::ALL`].
    #[must_use]
    pub fn index(self) -> usize {
        Self::ALL
            .iter()
            .position(|&id| id == self)
            .unwrap_or_default()
    }

    /// Previous level in campaign order, wrapping at the start.
    #[must_use]
    pub fn prev(self) -> Self {
        let i = self.index();
        if i == 0 {
            Self::ALL[Self::ALL.len() - 1]
        } else {
            Self::ALL[i - 1]
        }
    }

    /// Next level in campaign order, wrapping at the end.
    #[must_use]
    pub fn next(self) -> Self {
        let i = self.index();
        Self::ALL[(i + 1) % Self::ALL.len()]
    }

    /// Static catalog metadata for this level.
    #[must_use]
    pub const fn meta(self) -> LevelMeta {
        level_meta(self)
    }
}

/// How changing a parameter affects the active scene.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TunerMode {
    /// Applied immediately on every physics tick with no reset.
    Live,
    /// Requires rebuilding/re-solving the level scene (auto-rebuilt on change or button).
    Rebuild,
}

/// Definition of a single interactive slider, toggle, or discrete selector.
#[derive(Debug, Clone, Copy)]
pub enum TunerKind {
    /// Continuous floating-point slider.
    Slider {
        /// Minimum value.
        min: f64,
        /// Maximum value.
        max: f64,
        /// Unit suffix (e.g. `"deg"`, `"kPa"`, `""`).
        unit: &'static str,
    },
    /// Discrete integer selector with named options (`0..options.len()`).
    Choice {
        /// Labels for values `0`, `1`, ...
        options: &'static [&'static str],
    },
    /// Boolean toggle (0.0 = off, 1.0 = on).
    Toggle,
}

/// Interactive control exposed in the right-hand inspector panel.
#[derive(Debug, Clone, Copy)]
pub struct TunerSpec {
    /// Stable parameter key used inside level builders and steppers.
    pub key: &'static str,
    /// Human-readable label shown beside the widget.
    pub label: &'static str,
    /// Widget kind and bounds.
    pub kind: TunerKind,
    /// Initial value when entering the level.
    pub default_value: f64,
    /// Suggested value that solves the level's challenge objective.
    pub solution_value: f64,
    /// Whether edits act live or rebuild the scene.
    pub mode: TunerMode,
}

/// Initial orbit-camera pose (in Bevy Y-up coordinates).
#[derive(Debug, Clone, Copy)]
pub struct CameraPreset {
    /// Orbit target in Bevy world space.
    pub target: Vec3,
    /// Distance from target.
    pub distance: f32,
    /// Horizontal azimuth in radians.
    pub azimuth: f32,
    /// Vertical elevation in radians.
    pub elevation: f32,
    /// Whether the level needs a subtle reference grid plane spawned by the viewport.
    pub spawn_floor_grid: bool,
    /// Floor Y position in Bevy coordinates when `spawn_floor_grid` is true.
    pub floor_y: f32,
}

/// Static curriculum card describing a playable level.
#[derive(Debug, Clone, Copy)]
pub struct LevelMeta {
    /// Level identifier.
    pub id: LevelId,
    /// Owning chapter.
    pub chapter: ChapterId,
    /// Short numeric code (`"1.1"`, `"4.3"`, ...).
    pub code: &'static str,
    /// Human-readable title.
    pub title: &'static str,
    /// Concise physics/engineering explanation.
    pub briefing: &'static str,
    /// Playable objective statement shown in the Challenge Card.
    pub challenge: &'static str,
    /// Hint explaining how to reach the objective.
    pub hint: &'static str,
    /// Interactive parameters for this level.
    pub tuners: &'static [TunerSpec],
    /// Camera framing for this level.
    pub camera: CameraPreset,
}

/// Persistent in-session campaign completion tracker.
#[derive(Resource, Debug, Default, Clone)]
pub struct LabProgress {
    completed: BTreeSet<LevelId>,
}

impl LabProgress {
    /// Mark `level` as completed.
    pub fn mark_completed(&mut self, level: LevelId) {
        self.completed.insert(level);
    }

    /// Returns `true` if `level` has been solved at least once.
    #[must_use]
    pub fn is_completed(&self, level: LevelId) -> bool {
        self.completed.contains(&level)
    }

    /// Number of distinct levels completed.
    #[must_use]
    pub fn completed_count(&self) -> usize {
        self.completed.len()
    }

    /// Total number of levels in the campaign.
    #[must_use]
    pub const fn total_count(&self) -> usize {
        LevelId::ALL.len()
    }
}

// ── Static tuner tables ──────────────────────────────────────────────────────

const TUNERS_1_1: &[TunerSpec] = &[
    TunerSpec {
        key: "damping",
        label: "Joint damping",
        kind: TunerKind::Slider {
            min: 0.0,
            max: 1.5,
            unit: "N*m*s/rad",
        },
        default_value: 0.35,
        solution_value: 0.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "start_deg",
        label: "Release angle",
        kind: TunerKind::Slider {
            min: 10.0,
            max: 135.0,
            unit: "deg",
        },
        default_value: 35.0,
        solution_value: 60.0,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_1_2: &[TunerSpec] = &[
    TunerSpec {
        key: "integrator",
        label: "Integrator",
        kind: TunerKind::Choice {
            options: &["Euler", "RK4"],
        },
        default_value: 0.0,
        solution_value: 1.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "offset_mrad",
        label: "Twin offset",
        kind: TunerKind::Slider {
            min: 0.5,
            max: 50.0,
            unit: "mrad",
        },
        default_value: 10.0,
        solution_value: 20.0,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_1_3: &[TunerSpec] = &[
    TunerSpec {
        key: "torque_nm",
        label: "Motor torque",
        kind: TunerKind::Slider {
            min: -12.0,
            max: 12.0,
            unit: "N*m",
        },
        default_value: 4.0,
        solution_value: 10.0,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "solref_tau",
        label: "Stop timeconst",
        kind: TunerKind::Slider {
            min: 0.005,
            max: 0.25,
            unit: "s",
        },
        default_value: 0.16,
        solution_value: 0.015,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_2_1: &[TunerSpec] = &[TunerSpec {
    key: "hero_mu",
    label: "Hero friction mu",
    kind: TunerKind::Slider {
        min: 0.05,
        max: 1.0,
        unit: "",
    },
    default_value: 0.20,
    solution_value: 0.55,
    mode: TunerMode::Rebuild,
}];

const TUNERS_2_2: &[TunerSpec] = &[TunerSpec {
    key: "damping_ratio",
    label: "Center solref damping",
    kind: TunerKind::Slider {
        min: 0.05,
        max: 1.2,
        unit: "",
    },
    default_value: 0.90,
    solution_value: 0.22,
    mode: TunerMode::Rebuild,
}];

const TUNERS_2_3: &[TunerSpec] = &[TunerSpec {
    key: "release_x_mm",
    label: "Ball release X",
    kind: TunerKind::Slider {
        min: 2.0,
        max: 8.5,
        unit: "mm",
    },
    default_value: 7.5,
    solution_value: 5.5,
    mode: TunerMode::Rebuild,
}];

const TUNERS_3_1: &[TunerSpec] = &[TunerSpec {
    key: "drive_torque",
    label: "Arm drive torque",
    kind: TunerKind::Slider {
        min: -3.0,
        max: 3.0,
        unit: "N*m",
    },
    default_value: 0.0,
    solution_value: 2.2,
    mode: TunerMode::Live,
}];

const TUNERS_3_2: &[TunerSpec] = &[
    TunerSpec {
        key: "target_sh_deg",
        label: "Target shoulder",
        kind: TunerKind::Slider {
            min: -60.0,
            max: 75.0,
            unit: "deg",
        },
        default_value: 45.0,
        solution_value: 45.0,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "target_el_deg",
        label: "Target elbow",
        kind: TunerKind::Slider {
            min: -75.0,
            max: 60.0,
            unit: "deg",
        },
        default_value: -35.0,
        solution_value: -35.0,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "kp",
        label: "Proportional kp",
        kind: TunerKind::Slider {
            min: 5.0,
            max: 140.0,
            unit: "N*m/rad",
        },
        default_value: 15.0,
        solution_value: 85.0,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "kd",
        label: "Derivative kd",
        kind: TunerKind::Slider {
            min: 0.0,
            max: 25.0,
            unit: "N*m*s/rad",
        },
        default_value: 0.5,
        solution_value: 12.0,
        mode: TunerMode::Live,
    },
];

const TUNERS_3_3: &[TunerSpec] = &[
    TunerSpec {
        key: "biceps",
        label: "Biceps excitation",
        kind: TunerKind::Slider {
            min: 0.0,
            max: 1.0,
            unit: "",
        },
        default_value: 0.0,
        solution_value: 0.85,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "triceps",
        label: "Triceps excitation",
        kind: TunerKind::Slider {
            min: 0.0,
            max: 1.0,
            unit: "",
        },
        default_value: 0.0,
        solution_value: 0.0,
        mode: TunerMode::Live,
    },
];

const TUNERS_4_1: &[TunerSpec] = &[TunerSpec {
    key: "mu_kpa",
    label: "Silicone shear mu",
    kind: TunerKind::Slider {
        min: 12.0,
        max: 90.0,
        unit: "kPa",
    },
    default_value: 23.0,
    solution_value: 23.0,
    mode: TunerMode::Rebuild,
}];

const TUNERS_4_2: &[TunerSpec] = &[
    TunerSpec {
        key: "strain_pct",
        label: "Top-plate compression",
        kind: TunerKind::Slider {
            min: 2.0,
            max: 16.0,
            unit: "%",
        },
        default_value: 6.0,
        solution_value: 12.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "mu_kpa",
        label: "Silicone shear mu",
        kind: TunerKind::Slider {
            min: 15.0,
            max: 80.0,
            unit: "kPa",
        },
        default_value: 23.0,
        solution_value: 23.0,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_4_3: &[TunerSpec] = &[
    TunerSpec {
        key: "buffer_mu_kpa",
        label: "Buffer shear mu",
        kind: TunerKind::Slider {
            min: 12.0,
            max: 140.0,
            unit: "kPa",
        },
        default_value: 110.0,
        solution_value: 23.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "strike_vel",
        label: "Arm impact speed",
        kind: TunerKind::Slider {
            min: 3.0,
            max: 10.0,
            unit: "rad/s",
        },
        default_value: 8.0,
        solution_value: 6.5,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_5_1: &[TunerSpec] = &[
    TunerSpec {
        key: "blend_mm",
        label: "Smooth-union blend",
        kind: TunerKind::Slider {
            min: 0.5,
            max: 5.0,
            unit: "mm",
        },
        default_value: 1.0,
        solution_value: 3.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "bore_mm",
        label: "Internal bore radius",
        kind: TunerKind::Slider {
            min: 0.0,
            max: 4.5,
            unit: "mm",
        },
        default_value: 0.0,
        solution_value: 2.5,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_5_2: &[TunerSpec] = &[
    TunerSpec {
        key: "tendon_pull",
        label: "Flexor tendon pull",
        kind: TunerKind::Slider {
            min: -1.0,
            max: 1.0,
            unit: "",
        },
        default_value: 0.0,
        solution_value: 0.9,
        mode: TunerMode::Live,
    },
    TunerSpec {
        key: "exploded",
        label: "Show separated parts",
        kind: TunerKind::Toggle,
        default_value: 1.0,
        solution_value: 1.0,
        mode: TunerMode::Rebuild,
    },
];

const TUNERS_5_3: &[TunerSpec] = &[
    TunerSpec {
        key: "stage",
        label: "Pipeline stage",
        kind: TunerKind::Choice {
            options: &["1. Design", "2. Sim", "3. Stress", "4. Lattice", "5. Print"],
        },
        default_value: 0.0,
        solution_value: 4.0,
        mode: TunerMode::Rebuild,
    },
    TunerSpec {
        key: "wall_mm",
        label: "Shell wall thickness",
        kind: TunerKind::Slider {
            min: 0.6,
            max: 2.0,
            unit: "mm",
        },
        default_value: 1.2,
        solution_value: 1.2,
        mode: TunerMode::Rebuild,
    },
];

/// Return the static [`LevelMeta`] card for a [`LevelId`].
#[allow(clippy::too_many_lines)]
const fn level_meta(id: LevelId) -> LevelMeta {
    match id {
        LevelId::PendulumEnergy => LevelMeta {
            id,
            chapter: ChapterId::RigidMechanics,
            code: "1.1",
            title: "Pendulum & Energy",
            briefing: "A rigid hinge pendulum integrated with RK4 and energy tracking enabled. \
                       Watch kinetic and potential energy trade places every half-swing.",
            challenge: "Set damping to 0.0 and release from >= 45 deg; hold energy drift below 0.5% for 3.0 s.",
            hint: "Zero damping removes viscous dissipation so RK4 conserves total mechanical energy.",
            tuners: TUNERS_1_1,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.55, 0.0),
                distance: 1.8,
                azimuth: 0.55,
                elevation: 0.25,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::DoublePendulumChaos => LevelMeta {
            id,
            chapter: ChapterId::RigidMechanics,
            code: "1.2",
            title: "Double Pendulum Chaos",
            briefing: "Two identical double pendulums start nearly aligned, separated by only \
                       milliradians. Sensitive dependence amplifies the tiny perturbation into \
                       completely different trajectories.",
            challenge: "Switch to RK4 and observe the twin tips diverge past 0.35 m with finite energy.",
            hint: "Select RK4 (accurate energy conservation) and let the twin tips swing past 2-4 s.",
            tuners: TUNERS_1_2,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.9, 0.0),
                distance: 2.6,
                azimuth: 0.45,
                elevation: 0.2,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::JointLimitsStop => LevelMeta {
            id,
            chapter: ChapterId::RigidMechanics,
            code: "1.3",
            title: "Joint Limits & Elastic Stops",
            briefing: "A motorized hinge arm presses against an upper limit at 45 deg. MuJoCo's \
                       constraint solver enforces the limit as a virtual spring-damper parameterized \
                       by solref timeconst.",
            challenge: "Drive >= 8 N*m into the 45 deg stop while keeping penetration < 3 deg and steady limit torque > 5 N*m.",
            hint: "Shorten solref timeconst (stiffer stop) and increase motor torque above 8 N*m.",
            tuners: TUNERS_1_3,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.55, 0.0),
                distance: 1.7,
                azimuth: 0.6,
                elevation: 0.25,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::FrictionSlope => LevelMeta {
            id,
            chapter: ChapterId::ContactAndSdf,
            code: "2.1",
            title: "Friction Slope Lab",
            briefing: "Three blocks sit on a 20 deg incline: low-mu (red, slides), your tunable \
                       hero block (gold), and high-mu (blue, holds). Coulomb static equilibrium \
                       requires mu >= tan(20 deg) ~= 0.364.",
            challenge: "Tune hero friction mu so the center block holds (|v| < 0.05 m/s) past t = 2.0 s.",
            hint: "Raise hero friction mu above tan(20 deg) ~= 0.37 (for example 0.55).",
            tuners: TUNERS_2_1,
            camera: CameraPreset {
                target: Vec3::new(0.3, 0.5, 0.0),
                distance: 3.2,
                azimuth: 0.75,
                elevation: 0.35,
                spawn_floor_grid: false,
                floor_y: 0.0,
            },
        },
        LevelId::BounceImpedance => LevelMeta {
            id,
            chapter: ChapterId::ContactAndSdf,
            code: "2.2",
            title: "Bounce & Contact Impedance",
            briefing: "Three spheres drop from 0.60 m onto a rigid plane: bouncy (left), your \
                       tunable sphere (center), and heavily damped (right). Lowering solref \
                       damping ratio increases restitution.",
            challenge: "Tune center solref damping ratio so its post-impact bounce apex lands in [0.22 m, 0.36 m].",
            hint: "Try a damping ratio near 0.22 so the center ball bounces cleanly into the mid-band.",
            tuners: TUNERS_2_2,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.30, 0.0),
                distance: 1.9,
                azimuth: 0.5,
                elevation: 0.22,
                spawn_floor_grid: false,
                floor_y: 0.0,
            },
        },
        LevelId::SdfBallInBowl => LevelMeta {
            id,
            chapter: ChapterId::ContactAndSdf,
            code: "2.3",
            title: "Concave SDF Ball-in-Bowl",
            briefing: "A concave bowl (cuboid - sphere) authored in cf-design compiles straight \
                       into an SDF-native MuJoCo collision model with zero STL export or convex \
                       decomposition.",
            challenge: "Release the ball on the inner rim and settle it inside the bowl (speed < 0.04 m/s, t >= 1.2 s).",
            hint: "Any release X inside the rim rolls down and settles cleanly at the spherical cavity floor.",
            tuners: TUNERS_2_3,
            camera: CameraPreset {
                target: Vec3::new(0.0, 12.0, 0.0),
                distance: 58.0,
                azimuth: 0.65,
                elevation: 0.50,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::SpatialTendonWrap => LevelMeta {
            id,
            chapter: ChapterId::MechanismsAndMuscles,
            code: "3.1",
            title: "Spatial Tendon & Cylinder Wrap",
            briefing: "A spatial tendon routes from the upper arm around a translucent cylinder \
                       to the lower arm, computing the shortest geodesic wrap path each step.",
            challenge: "Drive positive arm torque so the upper arm deflects >= 20 deg while wrapping the cylinder.",
            hint: "Slide arm drive torque up toward +2.2 N*m and watch the highlighted wrap arc tighten.",
            tuners: TUNERS_3_1,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.60, 0.0),
                distance: 1.2,
                azimuth: 0.55,
                elevation: 0.25,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::PdServoTracking => LevelMeta {
            id,
            chapter: ChapterId::MechanismsAndMuscles,
            code: "3.2",
            title: "PD Servo Target Tracking",
            briefing: "A 2-DOF robot arm is driven by a live proportional-derivative controller \
                       tau = kp * (q_des - q) - kd * qvel. Too little kd rings; too little kp sags \
                       under gravity.",
            challenge: "Tune kp/kd so the arm tracks its lifted target within 4 deg and holds steady (|qvel| < 0.20 rad/s) for 0.6 s.",
            hint: "Raise kp (~85) to beat gravity and add kd (~12) to damp oscillation.",
            tuners: TUNERS_3_2,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.75, 0.0),
                distance: 2.1,
                azimuth: 0.45,
                elevation: 0.2,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::AntagonistMuscles => LevelMeta {
            id,
            chapter: ChapterId::MechanismsAndMuscles,
            code: "3.3",
            title: "Antagonist Hill Muscle Arm",
            briefing: "Two opposing Hill-type muscles (agonist & antagonist) span an elbow joint. \
                       Activating one flexes the arm; co-contracting both raises joint stiffness \
                       while keeping net torque balanced.",
            challenge: "Flex the elbow past +35 deg with biceps excitation, or co-contract both activations > 0.50.",
            hint: "Slide biceps excitation to ~0.85 (flexion) or raise both sliders above 0.60 (cocontraction).",
            tuners: TUNERS_3_3,
            camera: CameraPreset {
                target: Vec3::new(0.0, 0.65, 0.0),
                distance: 1.4,
                azimuth: 0.65,
                elevation: 0.25,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::SoftSphereDrop => LevelMeta {
            id,
            chapter: ChapterId::SoftAndCoupled,
            code: "4.1",
            title: "Soft Sphere Drop & Settle",
            briefing: "A Neo-Hookean tetrahedral silicone sphere solved by sim-soft's backward-Euler \
                       Newton solver drops onto a rigid plane and rebounds into equilibrium, replayed \
                       at 10x slow-motion through sim-bevy-soft.",
            challenge: "Complete a finite soft-body drop solve whose settled COM descends into contact equilibrium.",
            hint: "Watch the sphere bounce and settle, or change shear modulus mu (soft vs firm silicone) to re-solve.",
            tuners: TUNERS_4_1,
            camera: CameraPreset {
                target: Vec3::new(0.0, 1.1, 0.0),
                distance: 6.5,
                azimuth: 0.65,
                elevation: 0.35,
                spawn_floor_grid: false,
                floor_y: 0.0,
            },
        },
        LevelId::CompressiveBlock => LevelMeta {
            id,
            chapter: ChapterId::SoftAndCoupled,
            code: "4.2",
            title: "Compressive Block & Bounds",
            briefing: "A Neo-Hookean silicone cube is compressed by a descending rigid plate against \
                       a pinned base. The FEM reaction force F_R must lie between the analytic \
                       uniaxial-stress (free sides) and uniaxial-strain (confined sides) bounds.",
            challenge: "Compress >= 10% strain and observe a finite reaction force bracketed cleanly between analytic bounds.",
            hint: "Increase top-plate compression to 12% and inspect the live analytic-bound telemetry.",
            tuners: TUNERS_4_2,
            camera: CameraPreset {
                target: Vec3::new(0.5, 0.5, 0.5),
                distance: 3.4,
                azimuth: 0.72,
                elevation: 0.38,
                spawn_floor_grid: false,
                floor_y: 0.0,
            },
        },
        LevelId::CoupledImpact => LevelMeta {
            id,
            chapter: ChapterId::SoftAndCoupled,
            code: "4.3",
            title: "Two-Way Coupled Impact",
            briefing: "StaggeredCoupling::step_articulated couples a dynamic MuJoCo striker arm \
                       with a Neo-Hookean silicone buffer: the fist indents the buffer and the \
                       off-COM reaction wrench decelerates and rebounds the rigid arm.",
            challenge: "Tune buffer stiffness/speed so the arm rebounds (min qvel < 0) with peak force < 75 N.",
            hint: "Soften the buffer shear modulus toward 23 kPa (Ecoflex) and lower impact speed to ~6.5 rad/s.",
            tuners: TUNERS_4_3,
            camera: CameraPreset {
                target: Vec3::new(0.4, 1.0, 0.5),
                distance: 4.5,
                azimuth: 0.55,
                elevation: 0.30,
                spawn_floor_grid: true,
                floor_y: 0.0,
            },
        },
        LevelId::BioSolidSculptor => LevelMeta {
            id,
            chapter: ChapterId::DesignToPrint,
            code: "5.1",
            title: "Procedural Bio-Solid Sculptor",
            briefing: "Author organic parts directly in Rust with cf-design::Solid: smooth-union \
                       ellipsoids and capsules, then carve an internal channel with CSG subtraction \
                       and measure exact mesh volume in real time.",
            challenge: "Set blend >= 2.5 mm and carve a bore so mesh volume lands in [1200, 3500] mm^3.",
            hint: "Raise smooth-union blend to 3.0 mm and internal bore radius to 2.5 mm.",
            tuners: TUNERS_5_1,
            camera: CameraPreset {
                target: Vec3::new(0.0, 6.0, 0.0),
                distance: 46.0,
                azimuth: 0.7,
                elevation: 0.4,
                spawn_floor_grid: true,
                floor_y: -12.0,
            },
        },
        LevelId::TendonFinger => LevelMeta {
            id,
            chapter: ChapterId::DesignToPrint,
            code: "5.2",
            title: "Articulated Tendon Finger",
            briefing: "A print-in-place two-segment finger authored in cf-design with a smooth-blended \
                       knuckle pin, 0.3 mm socket clearance, and carved flexor tendon channels — \
                       compiled directly into MuJoCo.",
            challenge: "Pull the flexor tendon so the knuckle joint curls past 30 deg smoothly.",
            hint: "Slide flexor tendon pull up toward +0.9 and watch the distal phalange flex.",
            tuners: TUNERS_5_2,
            camera: CameraPreset {
                target: Vec3::new(-4.0, 18.0, 0.0),
                distance: 95.0,
                azimuth: 0.55,
                elevation: 0.30,
                spawn_floor_grid: true,
                floor_y: -15.0,
            },
        },
        LevelId::FullPipeline => LevelMeta {
            id,
            chapter: ChapterId::DesignToPrint,
            code: "5.3",
            title: "Full Design -> Print Pipeline",
            briefing: "Capstone proving all CortenForge domains compose end-to-end on a 2-finger \
                       gripper: Design solids -> Simulate grip -> Map stress -> Generate \
                       stress-graded gyroid lattice -> Validate FDM printability.",
            challenge: "Advance to Stage 5 (Print) to complete the stress-graded lattice and FDM printability audit.",
            hint: "Step through Stages 1..5 in the selector; Stage 5 runs mesh-printability on the shelled palm.",
            tuners: TUNERS_5_3,
            camera: CameraPreset {
                target: Vec3::new(0.0, 4.0, 0.0),
                distance: 62.0,
                azimuth: 0.65,
                elevation: 0.42,
                spawn_floor_grid: true,
                floor_y: -12.0,
            },
        },
    }
}
