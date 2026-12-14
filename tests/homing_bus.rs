//! Homing over a bus on virtual time: the current-position method takes the position as zero, the hard-stop method finds a stop on either side under its torque cap, a stop never reached aborts on the timeout, and a jammed stop drawing more than the cap aborts on overcurrent.

use std::time::Duration;

use quantum_control_core::can::home_bus::{home, Homed};
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::StepWorld;
use quantum_control_core::can::{CanMotor, CanSensor, GenericV1};
use quantum_control_core::homing::{Abort, Method, Spec};

fn spec(method: Method, direction: f64) -> Spec {
    Spec {
        method,
        direction,
        speed_rad_s: 0.3,
        torque_nm: 0.3,
        timeout: Duration::from_secs(5),
        backoff_rad: 0.0,
        travel_rad: f64::INFINITY,
        dwell: Duration::from_millis(250),
    }
}

fn drive() -> SimDrive<1> {
    SimDrive::new(Box::new(GenericV1))
}

fn run(drive: SimDrive<1>, spec: Spec) -> Homed {
    let world = StepWorld::<1>::with_drive(drive);
    let mut sensor =
        CanSensor::<_, _, 1>::new(world.endpoint(true), GenericV1, Duration::from_millis(2));
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("feedback");
    let mut motor = CanMotor::<_, _, 1>::new(world.endpoint(false), GenericV1);
    home(&world, &mut sensor, &mut motor, spec, 500.0)
}

fn assert_zero_at(result: Homed, stop: f64) {
    match result {
        Homed::Done { zero_rad } => assert!((zero_rad - stop).abs() < 0.01, "zero at {zero_rad}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn the_current_position_becomes_zero() {
    assert_eq!(
        run(drive(), spec(Method::Current, -1.0)),
        Homed::Done { zero_rad: 0.0 }
    );
}

#[test]
fn the_hard_stop_method_finds_the_lower_stop() {
    let d = drive().with_hard_stops(0, -0.3, 0.5);
    assert_zero_at(run(d, spec(Method::HardStop, -1.0)), -0.3);
}

#[test]
fn the_hard_stop_method_finds_the_upper_stop() {
    let d = drive().with_hard_stops(0, -0.5, 0.3);
    assert_zero_at(run(d, spec(Method::HardStop, 1.0)), 0.3);
}

#[test]
fn a_stop_that_is_never_reached_aborts_on_the_timeout() {
    let mut s = spec(Method::HardStop, -1.0);
    s.timeout = Duration::from_millis(300);
    assert_eq!(run(drive(), s), Homed::Aborted(Abort::Timeout));
}

#[test]
fn a_jammed_stop_drawing_more_than_the_cap_aborts_on_overcurrent() {
    // The cap is 0.3 N m, so 1 N m is over the 1.5 x limit.
    let d = drive().with_hard_stops(0, -0.3, 0.3).with_jam(0, 1.0);
    assert_eq!(
        run(d, spec(Method::HardStop, -1.0)),
        Homed::Aborted(Abort::Overcurrent)
    );
}

#[test]
fn a_stop_that_draws_no_more_than_the_cap_does_not_abort() {
    let d = drive().with_hard_stops(0, -0.3, 0.3).with_jam(0, 0.4);
    assert_zero_at(run(d, spec(Method::HardStop, -1.0)), -0.3);
}
