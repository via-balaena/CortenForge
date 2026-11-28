//! Plugin/extension system (§66).
//!
//! MuJoCo supports 4 plugin types: actuator, sensor, passive force, and SDF.
//! Plugins are registered by name before model compilation. The builder resolves
//! MJCF `<plugin>` references against a [`PluginRegistry`] and stores trait
//! objects in [`Model`] for runtime dispatch.
//!
//! # Architecture
//!
//! - **Registration**: [`PluginRegistry`] maps plugin names to `Arc<dyn Plugin>`.
//!   Passed to the builder at model construction time (no global state).
//! - **Dispatch**: Forward pipeline calls [`Plugin::compute()`] with the active
//!   capability bit, matching MuJoCo's `mjpPlugin::compute(m, d, instance, cap)`.
//! - **State**: Plugin state lives in `Data::plugin_state` as contiguous `f64`
//!   slices. Plugin-managed opaque data lives in `Data::plugin_data`.
//!
//! # MuJoCo Reference
//!
//! - `mjpPlugin` struct: `mjplugin.h:97–156`
//! - Registration: `mjp_registerPlugin()` in `engine_plugin.cc`
//! - Dispatch: `engine_forward.c` (actuator/advance), `engine_passive.c`,
//!   `engine_sensor.c`

use std::collections::HashMap;
use std::sync::Arc;

use crate::types::data::Data;
use crate::types::model::Model;

/// Plugin capability flags (matches `mjtPluginCapabilityBit`).
///
/// A plugin can have multiple capabilities (bitfield OR).
/// The `compute()` callback receives the active capability so
/// it knows which role it's fulfilling on each call.
#[repr(u32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PluginCapabilityBit {
    /// Actuator plugin — `compute()` called in `mj_fwd_actuation()`.
    Actuator = 1 << 0,
    /// Sensor plugin — `compute()` called at the stage from `need_stage()`.
    Sensor = 1 << 1,
    /// Passive force plugin — `compute()` called in `mj_fwd_passive()`.
    Passive = 1 << 2,
    /// SDF collision plugin — `sdf_distance()`/`sdf_gradient()`, which MuJoCo
    /// calls in collision; sim-core's collision calls neither (registry
    /// D-GEOM-SDF-PLUGIN).
    Sdf = 1 << 3,
}

/// Combined plugin capabilities (bitfield).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PluginCapabilities(pub u32);

impl PluginCapabilities {
    /// No capabilities.
    pub const NONE: Self = Self(0);

    /// Check if a specific capability is set.
    #[must_use]
    pub fn contains(self, bit: PluginCapabilityBit) -> bool {
        self.0 & (bit as u32) != 0
    }

    /// Return capabilities with an additional bit set.
    #[must_use]
    pub fn with(self, bit: PluginCapabilityBit) -> Self {
        Self(self.0 | bit as u32)
    }
}

impl std::ops::BitOr<PluginCapabilityBit> for PluginCapabilities {
    type Output = Self;
    fn bitor(self, rhs: PluginCapabilityBit) -> Self {
        Self(self.0 | rhs as u32)
    }
}

impl From<PluginCapabilityBit> for PluginCapabilities {
    fn from(bit: PluginCapabilityBit) -> Self {
        Self(bit as u32)
    }
}

/// Computation stage for sensor plugins (matches `mjtStage`).
///
/// `None` means "no specific stage needed" and is dispatched at the `Pos`
/// stage (earliest available), matching MuJoCo's `needstage == mjSTAGE_NONE`
/// → fires at `mjSTAGE_POS` convention.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PluginStage {
    /// No specific stage needed — dispatched at Pos stage (earliest).
    None = 0,
    /// Position-dependent computation (default).
    #[default]
    Pos = 1,
    /// Velocity-dependent computation.
    Vel = 2,
    /// Acceleration-dependent computation.
    Acc = 3,
}

/// A simulation plugin (matches `mjpPlugin`).
///
/// Implement this trait to create custom actuators, sensors, passive forces,
/// or SDF collision geometries. Register instances with [`PluginRegistry`]
/// before building a model.
///
/// # Capabilities
///
/// Return the appropriate capability flags from [`Plugin::capabilities()`]. Only
/// methods matching the declared capabilities will be called:
/// - `ACTUATOR`: `actuator_act_dot()` + `compute()` in actuation
/// - `SENSOR`: `compute()` at the stage from `need_stage()`
/// - `PASSIVE`: `compute()` in passive force computation
/// - `SDF`: `sdf_distance()` / `sdf_gradient()`, which sim-core's collision
///   does not call (registry D-GEOM-SDF-PLUGIN)
///
/// # Thread Safety
///
/// Plugins must be `Send + Sync` for multi-threaded simulation support.
pub trait Plugin: Send + Sync {
    /// Globally unique name (e.g., "mujoco.elasticity.cable").
    fn name(&self) -> &str;

    /// Plugin capabilities (bitfield of [`PluginCapabilityBit`]).
    fn capabilities(&self) -> PluginCapabilities;

    /// Configuration attributes this plugin accepts.
    /// Used for validation during model compilation.
    fn attributes(&self) -> &[&str] {
        &[]
    }

    /// Sensor computation stage (only relevant for SENSOR plugins).
    fn need_stage(&self) -> PluginStage {
        PluginStage::Acc
    }

    /// Number of `f64` state values for this instance.
    /// Called during model compilation to allocate `plugin_state`.
    fn nstate(&self, _model: &Model, _instance: usize) -> usize {
        0
    }

    /// Dimension of sensor output (SENSOR plugins only).
    /// Called during model compilation to set `sensor_dim`.
    fn nsensordata(&self, _model: &Model, _instance: usize, _sensor_id: usize) -> usize {
        0
    }

    /// Initialize plugin data when Data is created.
    /// Called from `make_data()`, before the reset that ends it: what `init`
    /// writes to `data` outside the plugin's state and `plugin_data` is
    /// cleared, as MuJoCo's `mj_makeData` runs `mj_resetData` after
    /// `mj_initPlugin`. Return Err to abort.
    ///
    /// # Errors
    /// Returns an error string if plugin initialization fails.
    fn init(&self, _model: &Model, _data: &mut Data, _instance: usize) -> Result<(), String> {
        Ok(())
    }

    /// Reset the plugin's state. Called at the end of `make_data()` (after
    /// `init`) and of every `Data::reset`, on the plugin's slice of
    /// `plugin_state` as the `Data` had it: a reset keeps the plugin state
    /// rather than zeroing it, as MuJoCo's `_resetData` does
    /// (`engine_io.c:1528-1541`). The default leaves the state unchanged.
    ///
    /// A cloned `Data` has no `plugin_data` (there is no copy hook).
    fn reset(&self, _model: &Model, _state: &mut [f64], _instance: usize) {}

    /// Main computation callback.
    /// `capability` indicates which role is being computed (ACTUATOR/SENSOR/PASSIVE/SDF).
    ///
    /// An ACTUATOR plugin writes the `actuator_force` of its actuators (those
    /// whose `actuator_plugin` is this instance) after every built-in
    /// actuator's force, the plugins in order; each actuator's force, a
    /// sleeping or disabled one's too, is then clamped to its range and mapped
    /// through its transmission (through no moment where the last position
    /// stage left it empty, a sleeping actuator's), as MuJoCo's
    /// (`mj_fwdActuation`).
    fn compute(
        &self,
        _model: &Model,
        _data: &mut Data,
        _instance: usize,
        _capability: PluginCapabilityBit,
    ) {
    }

    /// Time integration of plugin state (optional).
    /// Called after position/velocity/activation integration.
    fn advance(&self, _model: &Model, _data: &mut Data, _instance: usize) {}

    /// Actuator activation derivative (ACTUATOR plugins, optional).
    /// Called during actuation after every actuator's activation derivatives
    /// and before any actuator's force, as MuJoCo's.
    fn actuator_act_dot(&self, _model: &Model, _data: &mut Data, _instance: usize) {}

    /// SDF signed distance (SDF plugins).
    fn sdf_distance(&self, _point: &[f64; 3], _data: &Data, _instance: usize) -> f64 {
        0.0
    }

    /// SDF gradient of distance (SDF plugins).
    fn sdf_gradient(
        &self,
        _gradient: &mut [f64; 3],
        _point: &[f64; 3],
        _data: &Data,
        _instance: usize,
    ) {
    }
}

// Arc<dyn Plugin> needs Debug for PluginRegistry derive
impl std::fmt::Debug for dyn Plugin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Plugin(\"{}\")", self.name())
    }
}

/// Registry for plugin type registration.
///
/// Plugins are registered by name before model compilation.
/// The builder resolves MJCF `<plugin>` references against this registry.
#[derive(Debug, Default, Clone)]
pub struct PluginRegistry {
    plugins: HashMap<String, Arc<dyn Plugin>>,
}

impl PluginRegistry {
    /// Create an empty registry.
    #[must_use]
    pub fn new() -> Self {
        Self {
            plugins: HashMap::new(),
        }
    }

    /// Register a plugin.
    ///
    /// # Panics
    /// Panics if a plugin with the same name is already registered.
    pub fn register(&mut self, plugin: Arc<dyn Plugin>) {
        let name = plugin.name().to_string();
        assert!(
            !self.plugins.contains_key(&name),
            "plugin already registered: {name}"
        );
        self.plugins.insert(name, plugin);
    }

    /// Look up a plugin by name.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&Arc<dyn Plugin>> {
        self.plugins.get(name)
    }

    /// Number of registered plugin types.
    #[must_use]
    pub fn count(&self) -> usize {
        self.plugins.len()
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::float_cmp)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

    /// Minimal test plugin that tracks calls via atomic counters.
    struct TestPlugin {
        plugin_name: String,
        caps: PluginCapabilities,
        stage: PluginStage,
        state_count: usize,
        init_error: Option<String>,
        compute_count: Arc<AtomicU32>,
        advance_count: Arc<AtomicU32>,
        /// The `data.qpos[0]` the last `advance` saw, as `f64` bits.
        advance_qpos: Arc<AtomicU64>,
        capability_bits_seen: Arc<AtomicU32>,
    }

    impl TestPlugin {
        fn new(name: &str, caps: PluginCapabilities) -> Self {
            Self {
                plugin_name: name.to_string(),
                caps,
                stage: PluginStage::Acc,
                state_count: 0,
                init_error: None,
                compute_count: Arc::new(AtomicU32::new(0)),
                advance_count: Arc::new(AtomicU32::new(0)),
                advance_qpos: Arc::new(AtomicU64::new(0)),
                capability_bits_seen: Arc::new(AtomicU32::new(0)),
            }
        }

        fn with_nstate(mut self, n: usize) -> Self {
            self.state_count = n;
            self
        }

        fn with_stage(mut self, stage: PluginStage) -> Self {
            self.stage = stage;
            self
        }

        fn with_init_error(mut self, message: &str) -> Self {
            self.init_error = Some(message.to_string());
            self
        }
    }

    impl Plugin for TestPlugin {
        fn name(&self) -> &str {
            &self.plugin_name
        }

        fn capabilities(&self) -> PluginCapabilities {
            self.caps
        }

        fn need_stage(&self) -> PluginStage {
            self.stage
        }

        fn nstate(&self, _model: &Model, _instance: usize) -> usize {
            self.state_count
        }

        fn init(&self, _model: &Model, _data: &mut Data, _instance: usize) -> Result<(), String> {
            self.init_error.clone().map_or(Ok(()), Err)
        }

        fn compute(
            &self,
            _model: &Model,
            _data: &mut Data,
            _instance: usize,
            capability: PluginCapabilityBit,
        ) {
            self.compute_count.fetch_add(1, Ordering::Relaxed);
            self.capability_bits_seen
                .fetch_or(capability as u32, Ordering::Relaxed);
        }

        fn advance(&self, _model: &Model, data: &mut Data, _instance: usize) {
            self.advance_count.fetch_add(1, Ordering::Relaxed);
            let qpos = data.qpos.get(0).copied().unwrap_or(0.0);
            self.advance_qpos.store(qpos.to_bits(), Ordering::Relaxed);
        }

        #[allow(clippy::cast_precision_loss)]
        fn reset(&self, _model: &Model, state: &mut [f64], _instance: usize) {
            for (i, s) in state.iter_mut().enumerate() {
                *s = (i + 1) as f64;
            }
        }
    }

    // T1: Plugin registry registration and lookup → AC2
    #[test]
    fn t1_registry_register_and_lookup() {
        let mut reg = PluginRegistry::new();
        assert_eq!(reg.count(), 0);

        let plugin = Arc::new(TestPlugin::new(
            "test.actuator",
            PluginCapabilities::from(PluginCapabilityBit::Actuator),
        ));
        reg.register(plugin);

        assert_eq!(reg.count(), 1);
        assert!(reg.get("test.actuator").is_some());
        assert_eq!(reg.get("test.actuator").unwrap().name(), "test.actuator");
        assert!(reg.get("nonexistent").is_none());
    }

    #[test]
    #[should_panic(expected = "plugin already registered")]
    fn t1_registry_duplicate_panics() {
        let mut reg = PluginRegistry::new();
        let p1 = Arc::new(TestPlugin::new("test.dup", PluginCapabilities::NONE));
        let p2 = Arc::new(TestPlugin::new("test.dup", PluginCapabilities::NONE));
        reg.register(p1);
        reg.register(p2);
    }

    // T6: Data plugin state allocation → AC7
    #[test]
    fn t6_data_plugin_state_allocation() {
        let mut model = Model::empty();
        let plugin =
            Arc::new(TestPlugin::new("test.stateful", PluginCapabilities::NONE).with_nstate(5));

        // Manually set up plugin fields (simulates what the builder does)
        model.nplugin = 1;
        model
            .plugin_objects
            .push(Arc::clone(&plugin) as Arc<dyn Plugin>);
        model.plugin_capabilities.push(plugin.capabilities());
        model.plugin_needstage.push(plugin.need_stage());
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(5);
        model.plugin_name.push(Some("test".to_string()));
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = 5;

        let data = model.make_data();
        assert_eq!(data.plugin_state.len(), 5);
        assert_eq!(model.plugin_stateadr[0], 0);
        assert_eq!(model.plugin_statenum[0], 5);
    }

    // T16: Plugin reset restores state → AC15
    #[test]
    fn t16_plugin_reset_restores_state() {
        let mut model = Model::empty();
        let plugin =
            Arc::new(TestPlugin::new("test.resetable", PluginCapabilities::NONE).with_nstate(2));

        model.nplugin = 1;
        model
            .plugin_objects
            .push(Arc::clone(&plugin) as Arc<dyn Plugin>);
        model.plugin_capabilities.push(plugin.capabilities());
        model.plugin_needstage.push(plugin.need_stage());
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(2);
        model.plugin_name.push(Some("test".to_string()));
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = 2;

        let mut data = model.make_data();

        // After init, reset sets state to [1.0, 2.0] (TestPlugin::reset behavior)
        // Verify initial reset happened via make_data -> init (TestPlugin::init is no-op,
        // but reset is called in Data::reset)
        data.plugin_state[0] = 99.0;
        data.plugin_state[1] = 99.0;

        // Call reset
        data.reset(&model);

        assert_eq!(data.plugin_state[0], 1.0);
        assert_eq!(data.plugin_state[1], 2.0);
    }

    // T1 supplement: capabilities bitfield operations
    #[test]
    fn capabilities_bitfield() {
        let caps = PluginCapabilities::NONE
            .with(PluginCapabilityBit::Actuator)
            .with(PluginCapabilityBit::Passive);

        assert!(caps.contains(PluginCapabilityBit::Actuator));
        assert!(caps.contains(PluginCapabilityBit::Passive));
        assert!(!caps.contains(PluginCapabilityBit::Sensor));
        assert!(!caps.contains(PluginCapabilityBit::Sdf));
    }

    // T1 supplement: PluginCapabilities BitOr and From
    #[test]
    fn capabilities_bitor_and_from() {
        let caps: PluginCapabilities = PluginCapabilityBit::Sensor.into();
        assert!(caps.contains(PluginCapabilityBit::Sensor));

        let combined = caps | PluginCapabilityBit::Sdf;
        assert!(combined.contains(PluginCapabilityBit::Sensor));
        assert!(combined.contains(PluginCapabilityBit::Sdf));
    }

    // T13: Plugin with empty config (supplementary) — verified via state allocation
    #[test]
    fn t13_plugin_with_empty_config() {
        let mut model = Model::empty();
        let plugin = Arc::new(TestPlugin::new("test.noconfig", PluginCapabilities::NONE));

        model.nplugin = 1;
        model
            .plugin_objects
            .push(Arc::clone(&plugin) as Arc<dyn Plugin>);
        model.plugin_capabilities.push(plugin.capabilities());
        model.plugin_needstage.push(plugin.need_stage());
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(0);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = 0;

        let data = model.make_data();
        assert_eq!(data.plugin_state.len(), 0);
        assert_eq!(data.plugin_data.len(), 1);
    }

    /// Create a minimal Model with the given plugin installed.
    /// Returns (model, compute_count, advance_count, capability_bits_seen).
    fn model_with_plugin(
        caps: PluginCapabilities,
        nstate: usize,
    ) -> (Model, Arc<AtomicU32>, Arc<AtomicU32>, Arc<AtomicU32>) {
        let mut model = Model::empty();
        let plugin = TestPlugin::new("test.dispatch", caps).with_nstate(nstate);
        let compute_count = Arc::clone(&plugin.compute_count);
        let advance_count = Arc::clone(&plugin.advance_count);
        let capability_bits_seen = Arc::clone(&plugin.capability_bits_seen);
        let plugin: Arc<dyn Plugin> = Arc::new(plugin);

        model.nplugin = 1;
        model.plugin_objects.push(Arc::clone(&plugin));
        model.plugin_capabilities.push(caps);
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(nstate);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = nstate;

        (model, compute_count, advance_count, capability_bits_seen)
    }

    /// Create a 1-link pendulum model with a plugin installed.
    /// The pendulum has 1 joint (1 DOF) and 1 actuator, suitable for
    /// testing all dispatch paths.
    fn pendulum_with_plugin(
        caps: PluginCapabilities,
        nstate: usize,
    ) -> (Model, Arc<AtomicU32>, Arc<AtomicU32>, Arc<AtomicU32>) {
        let mut model = Model::n_link_pendulum(1, 1.0, 0.1);
        let plugin = TestPlugin::new("test.dispatch", caps).with_nstate(nstate);
        let compute_count = Arc::clone(&plugin.compute_count);
        let advance_count = Arc::clone(&plugin.advance_count);
        let capability_bits_seen = Arc::clone(&plugin.capability_bits_seen);
        let plugin: Arc<dyn Plugin> = Arc::new(plugin);

        model.nplugin = 1;
        model.plugin_objects.push(Arc::clone(&plugin));
        model.plugin_capabilities.push(caps);
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(nstate);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = nstate;

        (model, compute_count, advance_count, capability_bits_seen)
    }

    /// Directly exercise the §66 plugin dispatch pattern that is inline in
    /// `mj_fwd_actuation()` and `mj_fwd_passive()`. This mirrors the production
    /// code exactly — looping over `nplugin`, filtering by capability, and calling
    /// `compute()` with the appropriate capability bit.
    fn dispatch_plugin_compute(model: &Model, data: &mut Data, capability: PluginCapabilityBit) {
        for i in 0..model.nplugin {
            if model.plugin_capabilities[i].contains(capability) {
                model.plugin_objects[i].compute(model, data, i, capability);
            }
        }
    }

    // T7: Actuator plugin dispatch end-to-end → AC8
    #[test]
    fn t7_actuator_plugin_dispatch() {
        let caps = PluginCapabilities::from(PluginCapabilityBit::Actuator);
        let (model, compute_count, _, capability_bits_seen) = model_with_plugin(caps, 0);
        let mut data = model.make_data();

        // Exercise the same dispatch pattern used in mj_fwd_actuation §66
        dispatch_plugin_compute(&model, &mut data, PluginCapabilityBit::Actuator);

        assert_eq!(compute_count.load(Ordering::Relaxed), 1);
        assert_eq!(
            capability_bits_seen.load(Ordering::Relaxed),
            PluginCapabilityBit::Actuator as u32
        );
    }

    // T8: Passive plugin dispatch end-to-end → AC9
    #[test]
    fn t8_passive_plugin_dispatch() {
        let caps = PluginCapabilities::from(PluginCapabilityBit::Passive);
        let (model, compute_count, _, capability_bits_seen) = pendulum_with_plugin(caps, 0);
        let mut data = model.make_data();

        // Run full forward pipeline — passive dispatch fires in the velocity
        // stage, at the end of mj_fwd_passive
        data.forward(&model).unwrap();

        assert!(
            compute_count.load(Ordering::Relaxed) >= 1,
            "plugin compute() should have been called at least once"
        );
        assert!(
            capability_bits_seen.load(Ordering::Relaxed) & (PluginCapabilityBit::Passive as u32)
                != 0,
            "plugin should have seen Passive capability"
        );
    }

    // T9: Sensor plugin stage dispatch → AC10
    #[test]
    fn t9_sensor_plugin_stage_dispatch() {
        let caps = PluginCapabilities::from(PluginCapabilityBit::Sensor);
        let mut model = Model::empty();
        let plugin = TestPlugin::new("test.sensor", caps).with_stage(PluginStage::Vel);
        let compute_count = Arc::clone(&plugin.compute_count);
        let plugin: Arc<dyn Plugin> = Arc::new(plugin);

        model.nplugin = 1;
        model.plugin_objects.push(Arc::clone(&plugin));
        model.plugin_capabilities.push(caps);
        model.plugin_needstage.push(PluginStage::Vel);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(0);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = 0;

        let mut data = model.make_data();

        // Pos stage should NOT dispatch (needstage is Vel)
        crate::sensor::compute_plugin_sensors(&model, &mut data, PluginStage::Pos);
        assert_eq!(compute_count.load(Ordering::Relaxed), 0);

        // Vel stage SHOULD dispatch
        crate::sensor::compute_plugin_sensors(&model, &mut data, PluginStage::Vel);
        assert_eq!(compute_count.load(Ordering::Relaxed), 1);

        // Acc stage should NOT dispatch
        crate::sensor::compute_plugin_sensors(&model, &mut data, PluginStage::Acc);
        assert_eq!(compute_count.load(Ordering::Relaxed), 1);
    }

    // T11: Plugin advance in integration → AC12
    #[test]
    fn t11_plugin_advance_in_integration() {
        let caps = PluginCapabilities::NONE; // advance is called regardless of capabilities
        let (model, _, advance_count, _) = pendulum_with_plugin(caps, 1);
        let mut data = model.make_data();

        // Call integrate — plugin advance fires at end
        data.integrate(&model).expect("integrate");

        assert_eq!(advance_count.load(Ordering::Relaxed), 1);
    }

    /// RK4 advances each plugin once per step, after the state and time
    /// advance, as MuJoCo's `mj_RungeKutta` ends in `mj_advance`.
    #[test]
    fn rk4_advances_plugins_once_per_step() {
        let mut model = Model::n_link_pendulum(1, 1.0, 0.1);
        let plugin = TestPlugin::new("test.rk4", PluginCapabilities::NONE);
        let (advance_count, advance_qpos) = (
            Arc::clone(&plugin.advance_count),
            Arc::clone(&plugin.advance_qpos),
        );
        model.nplugin = 1;
        model.plugin_objects.push(Arc::new(plugin));
        model.plugin_capabilities.push(PluginCapabilities::NONE);
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(0);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.integrator = crate::types::Integrator::RungeKutta4;
        let mut data = model.make_data();
        data.qpos[0] = 0.5;
        for _ in 0..10 {
            data.step(&model).unwrap();
        }
        assert_eq!(advance_count.load(Ordering::Relaxed), 10);
        // The advance sees the step's final state.
        assert_eq!(
            f64::from_bits(advance_qpos.load(Ordering::Relaxed)),
            data.qpos[0]
        );
    }

    /// A plugin's `init` error comes back from `try_make_data` with its
    /// instance, and `make_data` panics with the same message.
    #[test]
    fn try_make_data_returns_a_plugin_init_failure() {
        let mut model = Model::empty();
        let plugin = TestPlugin::new("test.failing", PluginCapabilities::NONE)
            .with_init_error("no calibration file");
        model.nplugin = 1;
        model.plugin_objects.push(Arc::new(plugin));
        model.plugin_capabilities.push(PluginCapabilities::NONE);
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(0);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        let err = model.try_make_data().err();
        assert_eq!(
            err,
            Some(crate::MakeDataError::PluginInit {
                instance: 0,
                message: "no calibration file".to_string()
            })
        );
        let panic =
            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| model.make_data())).err();
        let text = panic.as_ref().and_then(|p| p.downcast_ref::<String>());
        assert_eq!(
            text.map(String::as_str),
            Some("plugin init failed for instance 0: no calibration file")
        );
    }

    /// A clone leaves `plugin_data` empty: there is no plugin copy hook.
    #[test]
    fn a_cloned_data_has_no_plugin_data() {
        let (model, _, _, _) = model_with_plugin(PluginCapabilities::NONE, 0);
        let mut data = model.make_data();
        data.plugin_data[0] = Some(Box::new(7_u32));
        let clone = data.clone();
        assert!(clone.plugin_data[0].is_none());
        assert!(data.plugin_data[0].is_some());
    }

    /// A plugin whose `reset` counts, in its one state entry, how often it ran.
    struct ResetCounter;

    impl Plugin for ResetCounter {
        fn name(&self) -> &'static str {
            "test.reset_counter"
        }

        fn capabilities(&self) -> PluginCapabilities {
            PluginCapabilities::NONE
        }

        fn nstate(&self, _model: &Model, _instance: usize) -> usize {
            1
        }

        fn reset(&self, _model: &Model, state: &mut [f64], _instance: usize) {
            state[0] += 1.0;
        }
    }

    fn model_with(plugin: Arc<dyn Plugin>, nstate: usize) -> Model {
        let mut model = Model::empty();
        model.nplugin = 1;
        model.plugin_capabilities.push(plugin.capabilities());
        model.plugin_needstage.push(PluginStage::Acc);
        model.plugin_objects.push(plugin);
        model.plugin_stateadr.push(0);
        model.plugin_statenum.push(nstate);
        model.plugin_name.push(None);
        model.plugin_attradr.push(0);
        model.plugin_attrnum.push(0);
        model.npluginstate = nstate;
        model
    }

    /// `reset` keeps the plugin state for the plugin's own `reset`, as
    /// MuJoCo's `_resetData` restores it before calling the plugin's `reset`.
    #[test]
    fn reset_keeps_plugin_state_for_the_plugin_reset() {
        let model = model_with(Arc::new(ResetCounter), 1);
        let mut data = model.make_data();
        assert_eq!(data.plugin_state, vec![1.0]);
        data.reset(&model);
        assert_eq!(data.plugin_state, vec![2.0]);
    }

    /// `reset` keeps `plugin_data`, as `_resetData` does.
    #[test]
    fn reset_keeps_plugin_data() {
        let model = model_with(Arc::new(ResetCounter), 1);
        let mut data = model.make_data();
        data.plugin_data[0] = Some(Box::new(7_u32));
        data.reset(&model);
        let kept = data.plugin_data[0]
            .as_ref()
            .and_then(|d| d.downcast_ref::<u32>());
        assert_eq!(kept, Some(&7));
    }

    /// A plugin whose `init` writes `time` and its own state, and whose `reset`
    /// adds one to that state.
    struct InitWriter;

    impl Plugin for InitWriter {
        fn name(&self) -> &'static str {
            "test.init_writer"
        }

        fn capabilities(&self) -> PluginCapabilities {
            PluginCapabilities::NONE
        }

        fn nstate(&self, _model: &Model, _instance: usize) -> usize {
            1
        }

        fn init(&self, _model: &Model, data: &mut Data, _instance: usize) -> Result<(), String> {
            data.time = 5.0;
            data.plugin_state[0] = 10.0;
            Ok(())
        }

        fn reset(&self, _model: &Model, state: &mut [f64], _instance: usize) {
            state[0] += 1.0;
        }
    }

    /// `make_data` runs the whole reset after the plugins' `init`, as MuJoCo's
    /// `mj_makeData` runs `mj_resetData` after `mj_initPlugin`
    /// (`engine_io.c:1110-1111`): what `init` wrote outside its state is
    /// cleared, and the plugin's `reset` runs on the state `init` left, so the
    /// `Data` equals a reset one.
    #[test]
    fn make_data_resets_after_plugin_init() {
        let model = model_with(Arc::new(InitWriter), 1);
        let mut data = model.make_data();
        assert_eq!(data.time, 0.0);
        assert_eq!(data.plugin_state, vec![11.0]);
        data.time = 3.0;
        data.plugin_state[0] = 10.0;
        data.reset(&model);
        let want = crate::validation::debug_text_without_nan(&model.make_data())
            .expect("a fresh Data holds no NaN");
        assert_eq!(format!("{data:#?}"), want);
    }

    /// `make_data` resets each plugin after `init`, as MuJoCo's `mj_makeData`
    /// runs `mj_resetData` after `mj_initPlugin`.
    #[test]
    fn make_data_resets_plugins() {
        let (model, _, _, _) = model_with_plugin(PluginCapabilities::NONE, 2);
        let data = model.make_data();
        assert_eq!(data.plugin_state, vec![1.0, 2.0]);
    }

    // T15: Multi-capability plugin dispatched for both capabilities → AC8, AC9
    #[test]
    fn t15_multi_capability_dispatch() {
        let caps = PluginCapabilities::from(PluginCapabilityBit::Actuator)
            .with(PluginCapabilityBit::Passive);
        let (model, compute_count, _, capability_bits_seen) = model_with_plugin(caps, 0);
        let mut data = model.make_data();

        // Exercise both dispatch paths
        dispatch_plugin_compute(&model, &mut data, PluginCapabilityBit::Actuator);
        assert_eq!(compute_count.load(Ordering::Relaxed), 1);

        dispatch_plugin_compute(&model, &mut data, PluginCapabilityBit::Passive);
        assert_eq!(compute_count.load(Ordering::Relaxed), 2);

        // Both capability bits should have been seen
        let bits = capability_bits_seen.load(Ordering::Relaxed);
        assert!(bits & (PluginCapabilityBit::Actuator as u32) != 0);
        assert!(bits & (PluginCapabilityBit::Passive as u32) != 0);
    }

    // T14: Multiple plugin instances — state address computation
    #[test]
    fn t14_multiple_instances_state_addresses() {
        let mut model = Model::empty();
        let p1 = Arc::new(TestPlugin::new("test.a", PluginCapabilities::NONE).with_nstate(3));
        let p2 = Arc::new(TestPlugin::new("test.b", PluginCapabilities::NONE).with_nstate(2));
        let p3 = Arc::new(TestPlugin::new("test.c", PluginCapabilities::NONE).with_nstate(4));

        model.nplugin = 3;
        for (plugin, nstate, adr) in [
            (Arc::clone(&p1) as Arc<dyn Plugin>, 3usize, 0usize),
            (Arc::clone(&p2) as Arc<dyn Plugin>, 2, 3),
            (Arc::clone(&p3) as Arc<dyn Plugin>, 4, 5),
        ] {
            model.plugin_objects.push(plugin);
            model.plugin_capabilities.push(PluginCapabilities::NONE);
            model.plugin_needstage.push(PluginStage::Acc);
            model.plugin_stateadr.push(adr);
            model.plugin_statenum.push(nstate);
            model.plugin_name.push(None);
            model.plugin_attradr.push(0);
            model.plugin_attrnum.push(0);
        }
        model.npluginstate = 9; // 3 + 2 + 4

        let data = model.make_data();
        assert_eq!(data.plugin_state.len(), 9);
        assert_eq!(data.plugin_data.len(), 3);
        assert_eq!(model.plugin_stateadr[0], 0);
        assert_eq!(model.plugin_stateadr[1], 3);
        assert_eq!(model.plugin_stateadr[2], 5);
    }
}
