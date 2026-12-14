//! Hard-stop homing of a simulated ODrive over an in-memory bus, on every machine: the joint presses on the stop at the torque cap, backs off the set distance and reports that position, and with no stop in its travel it aborts at the travel limit.

use std::time::Duration;

use quantum_control_core::can::home_bus::{home, Homed};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::odrive::ODrive;
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::homing::{Abort, Method, Spec};
use quantum_control_core::sim::shared_plant;

const STOP_RAD: f64 = 0.6;

fn run(stop: Option<f64>) -> Homed {
    let hub = MemHub::new();
    let _drive = SimOdrive::spawn(
        hub.endpoint(),
        [1],
        shared_plant::<1>(0.02, 0.05),
        SimOdriveConfig {
            hard_stop_at_rad: stop,
            estimate_period: Duration::from_millis(5),
            ..SimOdriveConfig::default()
        },
    );
    let codec = ODrive::<1>::new([1]).unwrap();
    let mut setup = hub.endpoint();
    for f in std::iter::once(codec.clear_errors(0)).chain(codec.arm_frames(0, ControlMode::Torque))
    {
        setup.send(&f).unwrap();
    }
    let mut sensor = CanSensor::<_, _, 1>::new(hub.endpoint(), codec, Duration::from_millis(50));
    sensor.wait_for_feedback(Duration::from_secs(2)).unwrap();
    let mut motor =
        CanMotor::<_, _, 1>::new(hub.endpoint(), codec).with_modes([ControlMode::Torque]);
    let spec = Spec {
        method: Method::HardStop,
        direction: 1.0,
        speed_rad_s: 0.3,
        torque_nm: 0.3,
        timeout: Duration::from_secs(15),
        backoff_rad: 0.05,
        travel_rad: 1.2,
    };
    home(
        &SystemClock::default(),
        &mut sensor,
        &mut motor,
        spec,
        250.0,
    )
}

#[test]
fn a_joint_presses_on_its_stop_backs_off_and_takes_that_as_home() {
    let Homed::Done { zero_rad } = run(Some(STOP_RAD)) else {
        panic!("not homed");
    };
    eprintln!("home at {zero_rad:.4} rad for a stop at {STOP_RAD}");
    assert!((zero_rad - (STOP_RAD - 0.05)).abs() < 0.03, "{zero_rad}");
}

#[test]
fn a_joint_with_no_stop_in_its_travel_aborts_at_the_travel_limit() {
    assert_eq!(run(None), Homed::Aborted(Abort::Travel));
}
