//! End-to-end AK servo-mode tracking over a socketpair: position and velocity commands reach a simulated drive that closes its own loop, and its status frames come back through the codec.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::ak_servo::ServoScale;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::SocketBus;
use quantum_control_core::can::{
    AkServo, ControlMode, FrameBus, JointCodec, JointCommand, JointFeedback, Rx,
};

/// Sends `command` to a simulated servo drive every millisecond for `steps` ticks and returns the last feedback the host decoded.
fn track(command: JointCommand, steps: usize) -> JointFeedback {
    let codec = AkServo::<1>::new([1], ServoScale::AK70_10).unwrap();
    let (mut host, mut bus) = SocketBus::pair().unwrap();
    let mut drive = SimDrive::<1>::new(Box::new(codec));
    let mut now = std::time::Instant::now();
    drive.set_time(now);
    let mut last = JointFeedback::default();
    for _ in 0..steps {
        now += Duration::from_millis(1);
        drive.set_time(now);
        host.send(&codec.encode_command(0, &command)).unwrap();
        drive.tick(&mut bus).unwrap();
        while let Some(frame) = host.recv(Duration::ZERO).unwrap() {
            if let Some(Rx::Feedback(0, fb)) = codec.decode(&frame) {
                last = fb;
            }
        }
    }
    last
}

#[test]
fn a_servo_position_command_is_tracked_end_to_end() {
    let fb = track(JointCommand::setpoint(ControlMode::Position, 1.0), 1500);
    assert!(
        (fb.position_rad - 1.0).abs() < 0.05,
        "position {}",
        fb.position_rad
    );
    assert!(
        fb.velocity_rad_s.abs() < 0.2,
        "settled velocity {}",
        fb.velocity_rad_s
    );
}

#[test]
fn a_servo_velocity_command_is_tracked_end_to_end() {
    let fb = track(JointCommand::setpoint(ControlMode::Velocity, 2.0), 1500);
    assert!(
        (fb.velocity_rad_s - 2.0).abs() < 0.2,
        "velocity {}",
        fb.velocity_rad_s
    );
}
