//! End-to-end AK servo-mode tracking over a socketpair: position and velocity commands reach a simulated drive that closes its own loop, and its status frames come back through the codec.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::ak_servo::{tracking_torque, ServoScale};
use quantum_control_core::can::socket::SocketBus;
use quantum_control_core::can::{
    AkServo, ControlMode, DriveMsg, DriveSide, FrameBus, JointCodec, JointCommand, JointFeedback,
    Rx,
};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::traits::{MotorOutput, SensorInput};

/// Runs the simulated servo drive on `drive` for `steps` ticks of 1 ms while the host sends `command` every tick, and returns the last feedback the host decoded.
fn track(command: JointCommand, steps: usize) -> JointFeedback {
    let codec = AkServo::<1>::new([1], ServoScale::default()).unwrap();
    let (mut host, mut drive) = SocketBus::pair().unwrap();
    let plant = shared_plant::<1>(0.02, 0.05);
    let (mut motor, mut sensor) = (SharedMotor(plant.clone()), SimSensor::new(plant));
    let mut target = JointCommand::torque(0.0);
    let mut last = JointFeedback::default();
    for _ in 0..steps {
        host.send(&codec.encode_command(0, &command)).unwrap();
        while let Ok(Some(frame)) = drive.recv(Duration::ZERO) {
            if let Some(DriveMsg::Command(0, c)) = codec.decode_host(&frame) {
                target = c;
            }
        }
        let s = sensor.read().unwrap();
        let torque = [tracking_torque(&target, s.values[0], s.velocities[0])];
        motor.write(&torque).unwrap();
        let s = sensor.read().unwrap();
        drive
            .send(&codec.encode_feedback(
                0,
                &JointFeedback {
                    position_rad: s.values[0],
                    velocity_rad_s: s.velocities[0],
                    torque_nm: torque[0],
                },
            ))
            .unwrap();
        while let Some(frame) = host.recv(Duration::ZERO).unwrap() {
            if let Some(Rx::Feedback(0, fb)) = codec.decode(&frame) {
                last = fb;
            }
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    last
}

#[test]
fn a_servo_position_command_is_tracked_end_to_end() {
    let fb = track(
        JointCommand {
            mode: ControlMode::Position,
            position_rad: 1.0,
            ..JointCommand::torque(0.0)
        },
        1500,
    );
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
    let fb = track(
        JointCommand {
            mode: ControlMode::Velocity,
            velocity_rad_s: 2.0,
            ..JointCommand::torque(0.0)
        },
        1500,
    );
    assert!(
        (fb.velocity_rad_s - 2.0).abs() < 0.2,
        "velocity {}",
        fb.velocity_rad_s
    );
}
