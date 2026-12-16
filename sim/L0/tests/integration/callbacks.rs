//! Per-model thread-safe callback tests (`ModelCallbacks`).
//!
//! Verifies `passive`, `control`, `contact_filter`, `sensor`, default `None`,
//! and `MjModel::clone` preservation of registered callbacks.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use mujoco::Stage;
use sim_bridge::{forward_checked, load_xml};

/// Verify a registered `passive` callback adds its force into `qfrc_passive`.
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

    let mut model = load_xml(xml).expect("load");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");
    let baseline = data.qfrc_passive[0];

    model.callbacks.passive = Some(Arc::new(|_m, _d, qfrc_passive| {
        qfrc_passive[0] += 42.0;
    }));

    forward_checked(&model, &mut data).expect("forward");
    let delta = data.qfrc_passive[0] - baseline;
    assert!(
        (delta - 42.0).abs() < 1e-10,
        "Passive callback should add 42.0 to qfrc_passive[0], got delta={delta}"
    );
}

/// Verify a registered `control` callback drives actuator `ctrl` and force.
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

    let mut model = load_xml(xml).expect("load");
    model.callbacks.control = Some(Arc::new(|_m, _d, ctrl| {
        ctrl[0] = 5.0;
    }));

    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    assert!(
        data.qfrc_actuator[0].abs() > 1e-6,
        "Control callback should produce actuator force, got {}",
        data.qfrc_actuator[0]
    );
}

/// Verify a `contact_filter` callback returning `false` suppresses contacts.
#[test]
fn contact_filter_rejects_pair() {
    let xml = r#"
    <mujoco>
      <option gravity="0 0 -9.81"/>
      <worldbody>
        <geom name="floor" type="plane" size="5 5 0.1"/>
        <body name="ball" pos="0 0 0.09">
          <freejoint/>
          <geom name="ball_geom" type="sphere" size="0.1" mass="1.0"/>
        </body>
      </worldbody>
    </mujoco>"#;

    let mut model = load_xml(xml).expect("load");
    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");
    assert!(data.ncon > 0, "baseline should have contact");

    model.callbacks.contact_filter = Some(Arc::new(|_m, _d, _pair| false));

    let mut data2 = mujoco::make_data(&model);
    forward_checked(&model, &mut data2).expect("forward");
    assert_eq!(data2.ncon, 0, "contact filter should reject all contacts");
}

/// Verify an empty `ModelCallbacks` leaves default forward dynamics unchanged.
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

    let model = load_xml(xml).expect("load");
    assert!(model.callbacks.is_empty());

    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");
    assert!(data.qacc[2] < -5.0);
}

#[test]
fn clone_preserves_callbacks() {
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

    let mut model = load_xml(xml).expect("load");
    let called = Arc::new(AtomicBool::new(false));
    let called_clone = Arc::clone(&called);

    model.callbacks.passive = Some(Arc::new(move |_m, _d, qfrc_passive| {
        called_clone.store(true, Ordering::SeqCst);
        qfrc_passive[0] += 1.0;
    }));

    let model2 = model.clone();
    let mut data1 = mujoco::make_data(&model);
    forward_checked(&model, &mut data1).expect("forward original");
    let mut data2 = mujoco::make_data(&model2);
    forward_checked(&model2, &mut data2).expect("forward clone");

    assert!(called.load(Ordering::SeqCst));
    assert!(data1.qfrc_passive[0].abs() > 0.5);
    assert!(data2.qfrc_passive[0].abs() > 0.5);
}

#[test]
fn sensor_callback_fires_at_all_three_stages() {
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

    let mut model = load_xml(xml).expect("load");
    assert_eq!(model.nsensor, 3);
    assert_eq!(model.nsensordata, 3);

    let stages = Arc::new(Mutex::new(Vec::new()));
    let stages_clone = Arc::clone(&stages);

    model.callbacks.sensor = Some(Arc::new(move |_m, _d, stage, sensordata| {
        stages_clone.lock().expect("lock").push(stage);
        match stage {
            Stage::Pos => sensordata[0] = 100.0,
            Stage::Vel => sensordata[1] = 200.0,
            Stage::Acc => sensordata[2] = 300.0,
            Stage::None => {}
        }
    }));

    let mut data = mujoco::make_data(&model);
    forward_checked(&model, &mut data).expect("forward");

    let recorded = stages.lock().expect("lock").clone();
    assert!(recorded.contains(&Stage::Pos));
    assert!(recorded.contains(&Stage::Vel));
    assert!(recorded.contains(&Stage::Acc));
    assert!((data.sensordata[0] - 100.0).abs() < 1e-12);
    assert!((data.sensordata[1] - 200.0).abs() < 1e-12);
    assert!((data.sensordata[2] - 300.0).abs() < 1e-12);
}
