//! Per-joint modes end to end over an in-memory bus: one loop runs a position, a speed and a torque joint at once against a simulated drive of each vendor, and every joint tracks its target.

mod common;

use quantum_control_core::can::ak_servo::ServoScale;
use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::{Ak, AkServo, DriveSide, GenericV1, JointCodec, ODrive, Rmd};

fn run<C: JointCodec + DriveSide + Copy + Send + 'static>(
    codec: C,
    position_tol: f64,
    velocity_tol: f64,
) {
    let hub = MemHub::new();
    let t = common::track(hub.endpoint(), hub.endpoint(), hub.endpoint(), codec);
    common::assert_tracked(&t, position_tol, velocity_tol);
}

#[test]
fn ak_servo_tracks_position_speed_and_torque_together() {
    run(
        AkServo::new([1, 2, 3], ServoScale::AK70_10).unwrap(),
        0.05,
        0.07,
    );
}

#[test]
fn the_vendor_neutral_layout_tracks_every_mode() {
    run(GenericV1, 0.05, 0.07);
}

#[test]
fn odrive_tracks_every_mode() {
    run(ODrive::new([1, 2, 3]).unwrap(), 0.05, 0.07);
}

#[test]
fn ak_mit_mode_tracks_every_mode() {
    run(
        Ak::new([1, 2, 3], Range::AK70_10, Gains::default()).unwrap(),
        0.05,
        0.07,
    );
}

#[test]
fn rmd_tracks_every_mode() {
    run(Rmd::new([1, 2, 3], RMD_X8_NM_PER_A, 0).unwrap(), 0.05, 0.07);
}
