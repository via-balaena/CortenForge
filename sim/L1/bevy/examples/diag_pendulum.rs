//! Quick diagnostic: does n_link_pendulum(1) produce correct MuJoCo-style FK?
//! Run with: cargo run -p sim-bevy --example diag_pendulum --release

use sim_bridge::{
    body_ipos, body_pos, body_xipos, body_xpos, fixtures::n_link_pendulum, forward_checked,
    joint_pos, step_checked,
};
use std::f64::consts::PI;

fn main() {
    let model = n_link_pendulum(1, 1.0, 1.0);
    let mut data = mujoco::make_data(&model);
    data.qpos[0] = PI / 3.0;

    println!(
        "model: nbody={}, njnt={}, nq={}, nv={}",
        model.nbody, model.njnt, model.nq, model.nv
    );
    let bp = body_pos(&model, 0);
    let bip = body_ipos(&model, 0);
    let jp = joint_pos(&model, 0);
    println!("body_pos[1]: [{:.3}, {:.3}, {:.3}]", bp.x, bp.y, bp.z);
    println!("body_ipos[1]: [{:.3}, {:.3}, {:.3}]", bip.x, bip.y, bip.z);
    println!("jnt_pos[0]: [{:.3}, {:.3}, {:.3}]", jp.x, jp.y, jp.z);
    println!();

    match forward_checked(&model, &mut data) {
        Ok(()) => println!("forward() OK"),
        Err(e) => {
            println!("forward() FAILED: {e:?}");
            return;
        }
    }

    println!(
        "qpos[0]={:.4} ({:.1}°)",
        data.qpos[0],
        data.qpos[0].to_degrees()
    );
    let xp1 = body_xpos(&data, 1);
    let xip1 = body_xipos(&data, 1);
    println!(
        "xpos[1]  (body frame): [{:.4}, {:.4}, {:.4}]",
        xp1.x, xp1.y, xp1.z
    );
    println!(
        "xipos[1] (COM):        [{:.4}, {:.4}, {:.4}]",
        xip1.x, xip1.y, xip1.z
    );
    println!();

    // Expected: xpos at (0,0,0), xipos at (-sin(60°), 0, -cos(60°)) = (-0.866, 0, -0.5)
    let expected_x = -(PI / 3.0).sin();
    let expected_z = -(PI / 3.0).cos();
    println!(
        "Expected xipos: [{:.4}, 0.0000, {:.4}]",
        expected_x, expected_z
    );
    println!();

    for i in 0..5 {
        match step_checked(&model, &mut data) {
            Ok(()) => {}
            Err(e) => {
                println!("step {i} FAILED: {e:?}");
                return;
            }
        }
        let xip = body_xipos(&data, 1);
        println!(
            "step {:2}: qpos={:+.6}, qvel={:+.6}, qacc={:+.6}  xipos=[{:.3},{:.3},{:.3}]",
            i, data.qpos[0], data.qvel[0], data.qacc[0], xip.x, xip.y, xip.z
        );
    }
}
