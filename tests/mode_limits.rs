//! Per-joint safety limits and mode control: a position or speed setpoint is clamped and slewed in its own unit and from where the joint is, and only torque joints take the PD output.

use std::time::Instant;

use quantum_control_core::can::ControlMode;
use quantum_control_core::safety::Channel;
use quantum_control_core::traits::Sample;
use quantum_control_core::{Controller, ModeController, PdController, SafetyConfig, Watchdog};

fn sample(position: [f64; 3], velocity: [f64; 3]) -> Sample<3> {
    Sample {
        values: position,
        velocities: velocity,
        captured_at: Instant::now(),
        sequence: 1,
        torques: [f64::NAN; 3],
    }
}

fn controller() -> ModeController<3, PdController<3>> {
    ModeController::new(
        PdController::uniform(4.0, 0.4),
        [
            ControlMode::Position,
            ControlMode::Velocity,
            ControlMode::Torque,
        ],
    )
}

#[test]
fn only_torque_joints_take_the_pd_output() {
    let mut c = controller();
    let out = c.step(&[0.5; 3], &[0.1; 3], &[1.0, -2.0, 1.0], 0.002);
    assert_eq!(out[0], 1.0, "position setpoint passes through");
    assert_eq!(out[1], -2.0, "speed setpoint passes through");
    assert!(
        (out[2] - (4.0 * 0.5 - 0.4 * 0.1)).abs() < 1e-12,
        "PD torque"
    );
}

#[test]
fn a_position_setpoint_is_slewed_from_the_measured_position_in_radians() {
    let c = controller();
    let safety = SafetyConfig::default();
    let mut dog = Watchdog::<3>::new(safety);
    dog.set_channels(c.channels(&safety, 500.0));
    dog.seed(c.start(&sample([2.0, 0.3, 0.0], [0.0, 1.5, 0.0])));

    let mut cmd = [5.0, 10.0, 0.0];
    dog.filter(&mut cmd);
    // 10 rad/s at 500 Hz is 0.02 rad per cycle, from 2 rad and not from 0; speed is limited by 400 rad/s^2 (0.8 rad/s per cycle).
    assert!((cmd[0] - 2.02).abs() < 1e-12, "{cmd:?}");
    assert!((cmd[1] - 2.3).abs() < 1e-12, "{cmd:?}");

    let mut over = [100.0, 100.0, 100.0];
    for _ in 0..1000 {
        over = [100.0; 3];
        dog.filter(&mut over);
    }
    assert_eq!(
        over,
        [6.3, 20.0, 5.0],
        "each channel clamps to its own limit"
    );
}

#[test]
fn channels_can_be_set_to_any_limit() {
    let mut dog = Watchdog::<1>::new(SafetyConfig::default());
    dog.set_channels([Channel {
        max: 1.0,
        max_delta_per_cycle: 0.25,
    }]);
    let mut cmd = [3.0];
    dog.filter(&mut cmd);
    assert_eq!(cmd, [0.25]);
}
