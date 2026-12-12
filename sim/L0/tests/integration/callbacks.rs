//! User callback tests (DT-79).
//!
//! Verifies `cb_passive`, `cb_control`, `cb_contactfilter`, `cb_sensor`,
//! `cb_act_dyn`, `cb_act_gain`, and `cb_act_bias` hooks.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Test: passive callback adds constant force → verify qfrc_passive changes.
#[test]
fn passive_callback_adds_force() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="ball" pos="0 0 1">
          <freejoint/>
          <geom type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");

    // Baseline: no callback
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    let baseline_qfrc = data.qfrc_passive[0];

    // Set passive callback that adds a constant force
    model.set_passive_callback(|_model, data| {
        data.qfrc_passive[0] += 42.0;
    });

    data.forward(&model).expect("forward");
    let with_callback_qfrc = data.qfrc_passive[0];

    assert!(
        (with_callback_qfrc - baseline_qfrc - 42.0).abs() < 1e-10,
        "Passive callback should add 42.0 to qfrc_passive[0], got delta={}",
        with_callback_qfrc - baseline_qfrc
    );
}

/// Test: control callback sets ctrl → verify actuator response.
#[test]
fn control_callback_sets_ctrl() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.5" mass="1.0"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="m1" joint="hinge" gear="1"/>
      </actuator>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");

    // Set control callback that sets ctrl[0] = 5.0
    model.set_control_callback(|_model, data| {
        data.ctrl[0] = 5.0;
    });

    let mut data = model.make_data();
    data.forward(&model).expect("forward");

    // Actuator should have produced force
    assert!(
        data.qfrc_actuator[0].abs() > 1e-6,
        "Control callback should produce actuator force, got {}",
        data.qfrc_actuator[0]
    );
}

/// Test: contact filter rejects specific pair → verify no contacts.
#[test]
fn contact_filter_rejects_pair() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="ball" pos="0 0 0.11">
          <freejoint/>
          <geom name="ball_geom" type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");

    // Baseline: with contacts
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    let baseline_contacts = data.ncon;

    // Set filter that rejects ALL contacts
    model.set_contactfilter_callback(|_model, _data, _g1, _g2| false);

    let mut data2 = model.make_data();
    data2.forward(&model).expect("forward");

    assert_eq!(
        data2.ncon, 0,
        "Contact filter should reject all contacts, got {} (baseline was {})",
        data2.ncon, baseline_contacts
    );
}

/// Test: None callbacks → simulation identical to baseline.
#[test]
fn none_callbacks_no_effect() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 -9.81"/>
      <worldbody>
        <body name="ball" pos="0 0 1">
          <freejoint/>
          <geom type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let model = sim_mjcf::load_model(xml).expect("load");

    // All callbacks are None by default
    assert!(model.cb_passive.is_none());
    assert!(model.cb_control.is_none());
    assert!(model.cb_contactfilter.is_none());

    let mut data = model.make_data();
    data.forward(&model).expect("forward");

    // Should work normally (sanity check)
    assert!(
        data.qacc[2] < -5.0,
        "Free fall should produce downward acceleration, got {}",
        data.qacc[2]
    );
}

/// Test: clone Model with callbacks → both copies work.
#[test]
fn clone_with_callbacks() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="ball" pos="0 0 1">
          <freejoint/>
          <geom type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");

    let called = Arc::new(AtomicBool::new(false));
    let called_clone = Arc::clone(&called);

    model.set_passive_callback(move |_model, data| {
        called_clone.store(true, Ordering::SeqCst);
        data.qfrc_passive[0] += 1.0;
    });

    // Clone the model
    let model2 = model.clone();

    // Use the clone
    let mut data = model2.make_data();
    data.forward(&model2).expect("forward");

    assert!(
        called.load(Ordering::SeqCst),
        "Callback should have been called on clone"
    );
    assert!(
        data.qfrc_passive[0].abs() > 0.5,
        "Clone's callback should modify qfrc_passive"
    );
}

/// T4/G17: cb_sensor invoked at 3 stages for User sensors with different datatypes.
///
/// Creates 3 User sensors via MJCF, one at each stage (`needstage` pos, vel,
/// acc), each of `dim` 1, as MuJoCo 3.5.0 reads them.
///
/// Verifies that the callback fires at all 3 stages and writes to sensordata.
#[test]
fn sensor_callback_fires_for_user_sensor() {
    use sim_core::{MjSensorDataType, SensorStage};

    let xml = r#"
    <mujoco>
      <option gravity="0 0 -9.81"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.5" mass="1.0"/>
        </body>
      </worldbody>
      <sensor>
        <user name="pos_sensor" dim="1" needstage="pos"/>
        <user name="vel_sensor" dim="1" needstage="vel"/>
        <user name="acc_sensor" dim="1" needstage="acc"/>
      </sensor>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");
    assert_eq!(model.nsensor, 3, "Should have 3 user sensors");
    assert_eq!(
        model.sensor_datatype,
        [
            MjSensorDataType::Position,
            MjSensorDataType::Velocity,
            MjSensorDataType::Acceleration
        ]
    );
    assert_eq!(model.sensor_dim, [1, 1, 1]);
    assert_eq!(model.sensor_adr, [0, 1, 2]);
    assert_eq!(model.nsensordata, 3);

    let mut data = model.make_data();

    // Track which (sensor_id, stage) pairs fire
    let invocations = Arc::new(std::sync::Mutex::new(Vec::new()));
    let inv_clone = Arc::clone(&invocations);

    model.set_sensor_callback(move |model, data, sensor_id, stage| {
        inv_clone
            .lock()
            .unwrap()
            .push((sensor_id, format!("{stage:?}")));

        // Write a known value to sensordata to prove invocation
        let adr = model.sensor_adr[sensor_id];
        if adr < data.sensordata.len() {
            data.sensordata[adr] = match stage {
                SensorStage::Pos => 100.0,
                SensorStage::Vel => 200.0,
                SensorStage::Acc => 300.0,
            };
        }
    });

    data.forward(&model).expect("forward");

    // Verify all 3 stages were invoked
    let inv = invocations.lock().unwrap();
    assert!(
        inv.iter().any(|(_, s)| s == "Pos"),
        "Sensor callback should fire at Pos stage, got: {inv:?}"
    );
    assert!(
        inv.iter().any(|(_, s)| s == "Vel"),
        "Sensor callback should fire at Vel stage, got: {inv:?}"
    );
    assert!(
        inv.iter().any(|(_, s)| s == "Acc"),
        "Sensor callback should fire at Acc stage, got: {inv:?}"
    );

    // Verify sensordata was written by callbacks
    assert!(
        (data.sensordata[0] - 100.0).abs() < 1e-10,
        "Position-stage sensor data should be 100.0, got {}",
        data.sensordata[0]
    );
    assert!(
        (data.sensordata[1] - 200.0).abs() < 1e-10,
        "Velocity-stage sensor data should be 200.0, got {}",
        data.sensordata[1]
    );
    assert!(
        (data.sensordata[2] - 300.0).abs() < 1e-10,
        "Acceleration-stage sensor data should be 300.0, got {}",
        data.sensordata[2]
    );
}

/// A user sensor no callback writes reads 0 after `forward`, at each stage,
/// as MuJoCo clears a user sensor's values before its callback (measured:
/// all 0 from values of 5).
#[test]
fn a_user_sensor_no_callback_writes_reads_zero() {
    let model = sim_mjcf::load_model(
        r#"<mujoco><worldbody><body><joint type="hinge"/><geom size="0.1"/></body></worldbody>
<sensor><user dim="2" needstage="pos"/><user dim="1" needstage="vel"/><user dim="2"/></sensor></mujoco>"#,
    )
    .expect("load");
    let mut data = model.make_data();
    data.sensordata.fill(5.0);
    data.forward(&model).expect("forward");
    assert_eq!(data.sensordata.as_slice(), [0.0; 5]);
}

/// T5/G18: actuator user callbacks — dyntype, gaintype, biastype all User,
/// loaded from `<general dyntype="user" gaintype="user" biastype="user">`
/// (one activation, as MuJoCo 3.5.0 compiles it).
///
/// Verifies:
/// 1. cb_act_dyn fires and act_dot[0] == 1.5
/// 2. cb_act_gain fires with gain=2.0
/// 3. cb_act_bias fires with bias=-0.5
/// 4. force = gain*act + bias = 2.0*0 + (-0.5) = -0.5 (user dynamics: the
///    force reads the activation, 0 on the first step)
#[test]
fn actuator_user_callbacks_invoked() {
    use sim_core::{ActuatorDynamics, BiasType, GainType};

    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.5" mass="1.0"/>
        </body>
      </worldbody>
      <actuator>
        <general name="m1" joint="hinge" gear="1" dyntype="user" gaintype="user" biastype="user"/>
      </actuator>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");
    assert_eq!(model.actuator_dyntype[0], ActuatorDynamics::User);
    assert_eq!(model.actuator_gaintype[0], GainType::User);
    assert_eq!(model.actuator_biastype[0], BiasType::User);
    assert_eq!(
        (
            model.actuator_act_adr[0],
            model.actuator_act_num[0],
            model.na
        ),
        (Some(0), 1, 1)
    );

    let dyn_called = Arc::new(AtomicBool::new(false));
    let gain_called = Arc::new(AtomicBool::new(false));
    let bias_called = Arc::new(AtomicBool::new(false));

    let dyn_flag = Arc::clone(&dyn_called);
    let gain_flag = Arc::clone(&gain_called);
    let bias_flag = Arc::clone(&bias_called);

    model.set_act_dyn_callback(move |_model, _data, _id| {
        dyn_flag.store(true, Ordering::SeqCst);
        1.5 // act_dot
    });
    model.set_act_gain_callback(move |_model, _data, _id| {
        gain_flag.store(true, Ordering::SeqCst);
        2.0 // gain
    });
    model.set_act_bias_callback(move |_model, _data, _id| {
        bias_flag.store(true, Ordering::SeqCst);
        -0.5 // bias
    });

    let mut data = model.make_data();
    data.ctrl[0] = 1.0;
    // Use step() so that act_dot is integrated into act
    data.step(&model).expect("step");

    // Assertion 1: cb_act_dyn fired and act_dot == 1.5
    assert!(
        dyn_called.load(Ordering::SeqCst),
        "cb_act_dyn should have been called for User dyntype"
    );
    assert!(
        (data.act_dot[0] - 1.5).abs() < 1e-10,
        "act_dot[0] should be 1.5 from cb_act_dyn, got {}",
        data.act_dot[0]
    );

    // Assertion 2+3: cb_act_gain and cb_act_bias fired
    assert!(
        gain_called.load(Ordering::SeqCst),
        "cb_act_gain should have been called for User gaintype"
    );
    assert!(
        bias_called.load(Ordering::SeqCst),
        "cb_act_bias should have been called for User biastype"
    );

    // Assertion 4: force = gain*act + bias
    // After one forward: act=0, force = 2.0*0 + (-0.5) = -0.5
    // The spec says gain*ctrl+bias but with User dynamics, the force
    // computation uses `act` (activation state), not `ctrl` directly.
    // We verify the callbacks fired and force is consistent with the formula.
    // With act=0 on first step: qfrc_actuator = gain*0 + bias = -0.5
    assert!(
        (data.qfrc_actuator[0] - (-0.5)).abs() < 1e-8,
        "qfrc_actuator should be gain*act+bias = -0.5 (act=0 on first step), got {}",
        data.qfrc_actuator[0]
    );
}

/// T11/G24: cb_control is skipped when DISABLE_ACTUATION is set.
///
/// Verifies that forward() does NOT invoke the control callback when actuation
/// is disabled, and that no actuator forces are produced.
#[test]
fn control_callback_skipped_when_actuation_disabled() {
    use sim_core::DISABLE_ACTUATION;

    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.5" mass="1.0"/>
        </body>
      </worldbody>
      <actuator>
        <motor name="m1" joint="hinge" gear="1"/>
      </actuator>
    </mujoco>"#;

    let mut model = sim_mjcf::load_model(xml).expect("load");

    let called = Arc::new(AtomicBool::new(false));
    let called_clone = Arc::clone(&called);

    model.set_control_callback(move |_model, data| {
        called_clone.store(true, Ordering::SeqCst);
        data.ctrl[0] = 99.0;
    });

    // Disable actuation
    model.disableflags |= DISABLE_ACTUATION;

    let mut data = model.make_data();
    data.forward(&model).expect("forward");

    // Assertion 1: callback was never invoked
    assert!(
        !called.load(Ordering::SeqCst),
        "cb_control should NOT be invoked when DISABLE_ACTUATION is set"
    );

    // Assertion 2: ctrl untouched (callback would have set it to 99.0)
    assert!(
        data.ctrl[0].abs() < 1e-15,
        "ctrl[0] should be 0.0 (callback not invoked), got {}",
        data.ctrl[0]
    );

    // Assertion 3: no actuator force
    assert!(
        data.qfrc_actuator[0].abs() < 1e-15,
        "qfrc_actuator[0] should be 0.0 with actuation disabled, got {}",
        data.qfrc_actuator[0]
    );
}

/// T5 safe-defaults: no user callbacks → act_dot=0, gain=1 (MuJoCo's), bias=0.
#[test]
fn actuator_user_callbacks_safe_defaults() {
    // User types loaded from MJCF, no callbacks set; gainprm and biasprm are
    // parameters a user gain and bias do not read.
    let xml = r#"
    <mujoco>
      <option gravity="0 0 0"/>
      <worldbody>
        <body name="link" pos="0 0 0">
          <joint name="hinge" type="hinge" axis="0 1 0"/>
          <geom type="capsule" size="0.05 0.5" mass="1.0"/>
        </body>
      </worldbody>
      <actuator>
        <general name="m1" joint="hinge" gear="1" dyntype="user" gaintype="user" biastype="user"
                 gainprm="3" biasprm="0.7"/>
      </actuator>
    </mujoco>"#;

    let model = sim_mjcf::load_model(xml).expect("load");

    let mut data = model.make_data();
    data.ctrl[0] = 1.0;
    data.act[0] = 0.5;
    data.forward(&model).expect("forward");

    // Safe defaults: act_dot = 0.0 (no cb_act_dyn)
    assert!(
        data.act_dot[0].abs() < 1e-15,
        "act_dot[0] should be 0.0 without cb_act_dyn, got {}",
        data.act_dot[0]
    );

    // Safe defaults: gain=1, bias=0 → force = act
    assert_eq!(
        data.qfrc_actuator[0], 0.5,
        "qfrc_actuator should be the activation without gain/bias callbacks"
    );
}

// ============================================================================
// When the callbacks fire: MuJoCo 3.5.0's order and counts
// ============================================================================

/// A damped hinge with a motor and two sensors, under `integrator`.
fn logged_hinge(integrator: &str) -> sim_core::Model {
    let xml = format!(
        r#"<mujoco><option timestep="0.01" integrator="{integrator}"/>
<worldbody><body><joint name="j" type="hinge" axis="0 1 0" damping="0.1"/>
<geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.05" mass="1"/></body></worldbody>
<actuator><motor joint="j"/></actuator>
<sensor><jointpos joint="j"/><jointvel joint="j"/></sensor></mujoco>"#
    );
    sim_mjcf::load_model(&xml).expect("load")
}

/// Installs a passive callback that logs 'P' and a control callback that logs 'C'.
fn log_callbacks(model: &mut sim_core::Model) -> Arc<std::sync::Mutex<String>> {
    let log = Arc::new(std::sync::Mutex::new(String::new()));
    let l = Arc::clone(&log);
    model.set_passive_callback(move |_, _| l.lock().expect("log").push('P'));
    let l = Arc::clone(&log);
    model.set_control_callback(move |_, _| l.lock().expect("log").push('C'));
    log
}

fn take(log: &Arc<std::sync::Mutex<String>>) -> String {
    std::mem::take(&mut *log.lock().expect("log"))
}

/// As MuJoCo 3.5.0 (measured): the passive callback fires in the velocity
/// stage, then the control callback, which actuation being disabled skips except
/// in `step1`; `step2` fires neither; RK4 fires both at each of its four stages.
#[test]
fn callbacks_fire_in_mujoco_order_and_count() {
    use sim_core::{DISABLE_ACTUATION, MjStage};
    for (integrator, step_log, step_log_act_off) in [
        ("Euler", "PC", "P"),
        ("implicit", "PC", "P"),
        ("implicitfast", "PC", "P"),
        ("implicitspringdamper", "PC", "P"),
        ("RK4", "PCPCPCPC", "PPPP"),
    ] {
        for act_off in [false, true] {
            let mut model = logged_hinge(integrator);
            if act_off {
                model.disableflags |= DISABLE_ACTUATION;
            }
            let mut data = model.make_data();
            data.forward(&model).expect("forward");
            let log = log_callbacks(&mut model);
            let (pc, c) = if act_off { ("P", "") } else { ("PC", "C") };
            let ctx = format!("{integrator}, actuation off: {act_off}");
            data.forward(&model).expect("forward");
            assert_eq!(take(&log), pc, "forward, {ctx}");
            for skipsensor in [false, true] {
                data.forward_skip(&model, MjStage::None, skipsensor)
                    .expect("skip");
                assert_eq!(take(&log), pc, "forward_skip(None), {ctx}");
                data.forward_skip(&model, MjStage::Pos, skipsensor)
                    .expect("skip");
                assert_eq!(take(&log), pc, "forward_skip(Pos), {ctx}");
                data.forward_skip(&model, MjStage::Vel, skipsensor)
                    .expect("skip");
                assert_eq!(take(&log), c, "forward_skip(Vel), {ctx}");
            }
            data.step1(&model).expect("step1");
            assert_eq!(
                take(&log),
                "PC",
                "step1 fires both, actuation or not, {ctx}"
            );
            data.step2(&model).expect("step2");
            assert_eq!(take(&log), "", "step2 fires neither, {ctx}");
            data.step(&model).expect("step");
            let want = if act_off { step_log_act_off } else { step_log };
            assert_eq!(take(&log), want, "step, {ctx}");
        }
    }
}

/// MuJoCo's `mj_passive` has no return for a model without degrees of
/// freedom; springs and dampers both disabled still skip the callback.
#[test]
fn passive_callback_fires_on_a_model_without_dofs() {
    use sim_core::{DISABLE_DAMPER, DISABLE_SPRING};
    let mut model = sim_mjcf::load_model(
        r#"<mujoco><worldbody><geom type="sphere" size="0.1"/></worldbody></mujoco>"#,
    )
    .expect("load");
    assert_eq!(model.nv, 0);
    let mut data = model.make_data();
    let log = log_callbacks(&mut model);
    data.step(&model).expect("step");
    assert_eq!(take(&log), "PC");
    model.disableflags |= DISABLE_SPRING | DISABLE_DAMPER;
    data.step(&model).expect("step");
    assert_eq!(take(&log), "C");
    model.disableflags &= !DISABLE_DAMPER;
    data.step(&model).expect("step");
    assert_eq!(take(&log), "PC", "springs alone disabled");
}

/// With springs and dampers both disabled, passive forces are skipped as a
/// whole, callback included, as MuJoCo's `mj_passive` does.
#[test]
fn passive_callback_skipped_when_springs_and_dampers_are_disabled() {
    use sim_core::{DISABLE_DAMPER, DISABLE_SPRING};
    let mut model = logged_hinge("Euler");
    model.disableflags |= DISABLE_SPRING | DISABLE_DAMPER;
    let mut data = model.make_data();
    let log = log_callbacks(&mut model);
    data.step(&model).expect("step");
    assert!(!take(&log).contains('P'));
    model.disableflags &= !DISABLE_DAMPER;
    data.step(&model).expect("step");
    assert!(take(&log).contains('P'));
}

/// A state-dependent controller installed as a callback is evaluated at each
/// RK4 stage's trial state, so it differs from the same law written into `ctrl`
/// once per step. MuJoCo 3.5.0 gives qpos 0.828932973307601 by callback and
/// 0.8288453616987742 by hand after these 200 steps (measured).
#[test]
fn rk4_reevaluates_the_control_callback_at_each_stage() {
    let law = |q: f64, v: f64| -2.0 * q - 0.5 * v;
    let mut by_callback = logged_hinge("RK4");
    by_callback.set_control_callback(move |_, d| d.ctrl[0] = law(d.qpos[0], d.qvel[0]));
    let by_hand = logged_hinge("RK4");
    let (mut a, mut b) = (by_callback.make_data(), by_hand.make_data());
    a.qpos[0] = 0.5;
    b.qpos[0] = 0.5;
    for _ in 0..200 {
        a.step(&by_callback).expect("step");
        b.ctrl[0] = law(b.qpos[0], b.qvel[0]);
        b.step(&by_hand).expect("step");
    }
    assert!(
        (a.qpos[0] - 0.828_932_973_307_601).abs() < 1e-12,
        "{}",
        a.qpos[0]
    );
    assert!(
        (b.qpos[0] - 0.828_845_361_698_774_2).abs() < 1e-12,
        "{}",
        b.qpos[0]
    );
}

/// When the control callback runs, `qfrc_bias` is this pass's: MuJoCo
/// computes it in the velocity stage (`mj_rne` in `mj_fwdVelocity`,
/// `engine_forward.c:254`), before `mjcb_control`. Gravity compensation
/// written as `ctrl = qfrc_bias` holds this pendulum still: MuJoCo 3.5.0 leaves
/// it at exactly 0 after 100 steps under each integrator (measured).
#[test]
fn control_callback_reads_this_pass_bias_force() {
    for integrator in ["Euler", "RK4", "implicit", "implicitfast"] {
        let mut model = logged_hinge(integrator);
        model.set_control_callback(|_, d| d.ctrl[0] = d.qfrc_bias[0]);
        let mut data = model.make_data();
        for _ in 0..100 {
            data.step(&model).expect("step");
        }
        assert_eq!((data.qpos[0], data.qvel[0]), (0.0, 0.0), "{integrator}");
    }
}

/// `step2` and `forward_skip(MjStage::Vel)` do not compute the bias force, as
/// MuJoCo's `mj_step2` and `mj_forwardSkip(mjSTAGE_VEL)` do not call `mj_rne`:
/// a value written to `qfrc_bias` after `step1` is the one they use.
#[test]
fn step2_and_a_velocity_skip_do_not_compute_the_bias_force() {
    use sim_core::MjStage;
    let model = logged_hinge("Euler");
    let mut data = model.make_data();
    data.qpos[0] = 0.4;
    data.step1(&model).expect("step1");
    data.qfrc_bias[0] = 7.0;
    data.step2(&model).expect("step2");
    assert_eq!(data.qfrc_bias[0].to_bits(), 7.0_f64.to_bits(), "step2");
    data.qfrc_bias[0] = -3.0;
    data.forward_skip(&model, MjStage::Vel, true)
        .expect("forward_skip");
    assert_eq!(
        data.qfrc_bias[0].to_bits(),
        (-3.0_f64).to_bits(),
        "forward_skip(Vel)"
    );
}

/// The passive callback runs before the bias force in the velocity stage, as
/// in MuJoCo's `mj_fwdVelocity` (`mj_passive` at `engine_forward.c:250`,
/// `mj_rne` at :254), so it sees the previous pass's `qfrc_bias`: measured,
/// MuJoCo 3.5.0 gives 0 at the first pass, then -2.4525, the bias at the
/// previous qpos.
#[test]
fn passive_callback_runs_before_the_bias_force() {
    let mut model = logged_hinge("Euler");
    let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
    let s = Arc::clone(&seen);
    model.set_passive_callback(move |_, d| s.lock().expect("seen").push(d.qfrc_bias[0]));
    let mut data = model.make_data();
    data.forward(&model).expect("forward");
    data.qpos[0] = 0.5;
    data.forward(&model).expect("forward");
    let seen = seen.lock().expect("seen").clone();
    assert_eq!(seen[0], 0.0);
    assert!((seen[1] + 2.4525).abs() < 1e-12, "{seen:?}");
}

/// As MuJoCo 3.5.0 (measured): the constraint rows are made in the position
/// stage and their references in the velocity stage, both before
/// `mjcb_control`, so the callback sees this pass's rows: at 0.12 rad with
/// qvel 0.3 the upper limit's row, efc_pos -0.01999999999999999, efc_vel
/// -0.3, efc_aref 84.21052631578945; then none once the joint is moved
/// free.
#[test]
fn control_callback_reads_this_pass_constraint_rows() {
    let mut model = logged_hinge("Euler");
    model.jnt_limited[0] = true;
    model.jnt_range[0] = (-0.1, 0.1);
    let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
    let s = Arc::clone(&seen);
    model.set_control_callback(move |_, d| {
        s.lock().expect("seen").push((
            d.efc_pos.clone(),
            d.efc_vel.as_slice().to_vec(),
            d.efc_aref.as_slice().to_vec(),
        ));
    });
    let mut data = model.make_data();
    data.qpos[0] = 0.12;
    data.qvel[0] = 0.3;
    data.forward(&model).expect("forward");
    data.qpos[0] = 0.0;
    data.forward(&model).expect("forward");
    let seen = seen.lock().expect("seen").clone();
    assert_eq!(
        seen,
        vec![
            (
                vec![-0.019_999_999_999_999_99],
                vec![-0.3],
                vec![84.210_526_315_789_45]
            ),
            (vec![], vec![], vec![]),
        ]
    );
}

/// As MuJoCo 3.5.0 (measured with `mjcb_passive`): the rows and their
/// islands are made in the position stage, before the passive forces, so
/// the passive callback sees this pass's rows: at 0.12 rad the upper
/// limit's row, efc_pos -0.01999999999999999, in one island; none once the
/// joint is moved free; and after `step1` at -0.13 rad the lower limit's,
/// efc_pos -0.03.
#[test]
fn passive_callback_reads_this_pass_constraint_rows() {
    let mut model = logged_hinge("Euler");
    model.jnt_limited[0] = true;
    model.jnt_range[0] = (-0.1, 0.1);
    let seen = Arc::new(std::sync::Mutex::new(Vec::new()));
    let s = Arc::clone(&seen);
    model.set_passive_callback(move |_, d| {
        s.lock().expect("seen").push((d.efc_pos.clone(), d.nisland));
    });
    let mut data = model.make_data();
    data.qpos[0] = 0.12;
    data.qvel[0] = 0.3;
    data.forward(&model).expect("forward");
    data.qpos[0] = 0.0;
    data.forward(&model).expect("forward");
    data.qpos[0] = -0.13;
    data.step1(&model).expect("step1");
    let seen = seen.lock().expect("seen").clone();
    assert_eq!(
        seen,
        vec![
            (vec![-0.019_999_999_999_999_99], 1),
            (vec![], 0),
            (vec![-0.03], 1),
        ]
    );
}

/// The thermostat's ctrl-temperature channel is read as written, before the
/// actuation stage runs, even when another channel holds a bad value.
#[test]
fn thermostat_reads_its_own_channel_when_another_is_bad() {
    use nalgebra::DVector;
    use sim_thermostat::{LangevinThermostat, PassiveStack};
    let xml = r#"<mujoco><option timestep="0.001" gravity="0 0 0"/>
<worldbody><body><joint name="a" type="slide" axis="1 0 0"/><geom type="sphere" size="0.1" mass="1"/></body></worldbody>
<actuator><general joint="a" gainprm="0"/><general joint="a" gainprm="0"/></actuator></mujoco>"#;
    let noise = |other: f64| {
        let mut model = sim_mjcf::load_model(xml).expect("load");
        PassiveStack::builder()
            .with(
                LangevinThermostat::new(DVector::from_element(model.nv, 1.0), 1.0, 7, 0)
                    .with_ctrl_temperature(0),
            )
            .build()
            .try_install(&mut model)
            .expect("install");
        let mut data = model.make_data();
        data.ctrl[0] = 2.0;
        data.ctrl[1] = other;
        data.forward(&model).expect("forward");
        data.qfrc_passive[0]
    };
    assert!(noise(0.5).abs() > 0.0);
    assert_eq!(noise(f64::NAN).to_bits(), noise(0.5).to_bits());
}
