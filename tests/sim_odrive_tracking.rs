//! A simulated ODrive in closed loop follows a position input to its target and a velocity input to its speed at the configured bandwidth, within its torque and speed limits, and reports the result in its encoder estimates, while an axis without tracking still ignores those inputs.

use std::time::{Duration, Instant};

use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::odrive::{AxisState, ODrive};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig, Tracking};
use quantum_control_core::can::{ControlMode, FrameBus, JointCodec, JointCommand, Rx};
use quantum_control_core::sim::shared_plant;

fn tracking() -> Tracking {
    Tracking {
        bandwidth_hz: 10.0,
        torque_limit_nm: 2.0,
        velocity_limit_rad_s: 3.0,
    }
}

/// A drive in closed loop with the position (or velocity) controller selected; returns it, the host side of the bus and the plant.
fn armed(cfg: SimOdriveConfig, mode: ControlMode) -> (SimOdrive, impl FrameBus, ODrive<1>) {
    let hub = MemHub::new();
    let sim = SimOdrive::spawn(hub.endpoint(), [1], shared_plant::<1>(0.02, 0.05), cfg);
    let mut host = hub.endpoint();
    let codec = ODrive::<1>::new([1]).unwrap();
    for f in [
        codec.set_controller_mode(0, mode),
        codec.set_axis_state(0, AxisState::ClosedLoopControl),
    ] {
        host.send(&f).unwrap();
    }
    (sim, host, codec)
}

/// Sends 'cmd' every millisecond for 'secs' and returns the last position and velocity (rad, rad/s) the drive reported.
fn drive_for(
    host: &mut impl FrameBus,
    codec: &ODrive<1>,
    cmd: JointCommand,
    secs: f64,
) -> (f64, f64) {
    let end = Instant::now() + Duration::from_secs_f64(secs);
    let (mut p, mut v) = (0.0, 0.0);
    while Instant::now() < end {
        host.send(&codec.encode_command(0, &cmd)).unwrap();
        while let Ok(Some(f)) = host.recv(Duration::from_millis(1)) {
            if let Some(Rx::Feedback(_, fb)) = codec.decode(&f) {
                (p, v) = (fb.position_rad, fb.velocity_rad_s);
            }
        }
    }
    (p, v)
}

fn config(tracking: Option<Tracking>) -> SimOdriveConfig {
    SimOdriveConfig {
        estimate_period: Duration::from_millis(2),
        tracking,
        ..SimOdriveConfig::default()
    }
}

#[test]
fn a_position_input_is_followed_to_the_target_and_reported() {
    let (sim, mut host, codec) = armed(config(Some(tracking())), ControlMode::Position);
    let (p, v) = drive_for(
        &mut host,
        &codec,
        JointCommand {
            mode: ControlMode::Position,
            position_rad: 1.0,
            ..JointCommand::default()
        },
        1.5,
    );
    assert!(
        (p - 1.0).abs() < 0.02 && v.abs() < 0.1,
        "at {p} rad, {v} rad/s"
    );
    let taken = sim.targets_followed();
    assert!(
        taken > 500,
        "{taken} inputs taken up in 1.5 s of one a millisecond"
    );
}

#[test]
fn a_velocity_input_reaches_its_speed_and_the_speed_limit_holds() {
    let (_sim, mut host, codec) = armed(config(Some(tracking())), ControlMode::Velocity);
    let (_, v) = drive_for(
        &mut host,
        &codec,
        JointCommand {
            mode: ControlMode::Velocity,
            velocity_rad_s: 2.0,
            ..JointCommand::default()
        },
        1.5,
    );
    assert!((v - 2.0).abs() < 0.1, "{v} rad/s");
    let (_, v) = drive_for(
        &mut host,
        &codec,
        JointCommand {
            mode: ControlMode::Velocity,
            velocity_rad_s: 50.0,
            ..JointCommand::default()
        },
        1.5,
    );
    assert!(v < 3.5, "limit 3 rad/s, got {v}");
}

#[test]
fn without_tracking_the_position_input_is_ignored() {
    let (_sim, mut host, codec) = armed(config(None), ControlMode::Position);
    let (p, _) = drive_for(
        &mut host,
        &codec,
        JointCommand {
            mode: ControlMode::Position,
            position_rad: 1.0,
            ..JointCommand::default()
        },
        0.5,
    );
    assert!(p.abs() < 1e-6, "{p}");
}
