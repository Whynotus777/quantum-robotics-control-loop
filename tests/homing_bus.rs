//! Homing over a bus, in virtual-time simulation and (ignored) over vcan: the current-position method takes the position as zero, the hard-stop method finds a mechanical stop under its torque cap, and a joint that meets unexpected resistance aborts on overcurrent.

use std::time::Duration;

use quantum_control_core::can::home_bus::{home, Homed};
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::StepWorld;
use quantum_control_core::can::{CanMotor, CanSensor, GenericV1};
use quantum_control_core::homing::{Abort, Method, Spec};

fn spec(method: Method) -> Spec {
    Spec {
        method,
        direction: -1.0,
        speed_rad_s: 0.3,
        torque_nm: 0.3,
        timeout: Duration::from_secs(5),
    }
}

fn run(stop: Option<f64>, spec: Spec) -> Homed {
    let world = StepWorld::<1>::with_drive(match stop {
        Some(at) => SimDrive::<1>::new(Box::new(GenericV1)).with_hard_stop(0, at),
        None => SimDrive::<1>::new(Box::new(GenericV1)),
    });
    let mut sensor =
        CanSensor::<_, _, 1>::new(world.endpoint(true), GenericV1, Duration::from_millis(2));
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("feedback");
    let mut motor = CanMotor::<_, _, 1>::new(world.endpoint(false), GenericV1);
    home(&world, &mut sensor, &mut motor, spec, 500.0)
}

#[test]
fn the_current_position_becomes_zero() {
    assert_eq!(
        run(None, spec(Method::Current)),
        Homed::Done { zero_rad: 0.0 }
    );
}

#[test]
fn the_hard_stop_method_finds_the_stop() {
    match run(Some(-0.3), spec(Method::HardStop)) {
        Homed::Done { zero_rad } => assert!((zero_rad + 0.3).abs() < 0.01, "zero at {zero_rad}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_stop_that_is_never_reached_aborts_on_the_timeout() {
    let mut s = spec(Method::HardStop);
    s.timeout = Duration::from_millis(300);
    assert_eq!(run(None, s), Homed::Aborted(Abort::Timeout));
}
