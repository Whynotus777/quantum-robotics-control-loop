//! Hard-stop homing of a simulated ODrive over an in-memory bus, on every machine: the joint presses on the stop at the torque cap, backs off the set distance and reports that position, and with no stop in its travel it aborts at the travel limit.

use std::time::{Duration, Instant};

use quantum_control_core::can::home_bus::{home, Homed};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::odrive::ODrive;
use quantum_control_core::can::sim_odrive::{
    SimOdrive, SimOdriveConfig, SIM_IQ_ENDPOINT, SIM_NM_PER_AMP,
};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::homing::{Abort, Method, Spec};
use quantum_control_core::sim::shared_plant;

const STOP_RAD: f64 = 0.6;

/// Homes against a drive with 'cfg' on top of its defaults; 'iq' makes the drive stream its current to the host.
fn run_with(cfg: SimOdriveConfig, iq: bool, backoff_rad: f64) -> Homed {
    let hub = MemHub::new();
    let _drive = SimOdrive::spawn(
        hub.endpoint(),
        [1],
        shared_plant::<1>(0.02, 0.05),
        SimOdriveConfig {
            estimate_period: Duration::from_millis(5),
            iq_endpoint: iq.then_some(SIM_IQ_ENDPOINT),
            ..cfg
        },
    );
    let codec = if iq {
        ODrive::<1>::with_torque_constants([1], [SIM_NM_PER_AMP])
            .unwrap()
            .with_iq_stream(SIM_IQ_ENDPOINT, 5)
    } else {
        ODrive::<1>::new([1]).unwrap()
    };
    let mut setup = hub.endpoint();
    for f in std::iter::once(codec.clear_errors(0)).chain(codec.arm(0, ControlMode::Torque)) {
        setup.send(&f).unwrap();
    }
    let mut sensor = CanSensor::<_, _, 1>::new(hub.endpoint(), codec, Duration::from_millis(50));
    // Setup only: the simulated drive runs on its own thread, which a loaded host can hold back for seconds before its first frame; the homing assertions below are unchanged.
    let began = Instant::now();
    if let Err(e) = sensor.wait_for_feedback(Duration::from_secs(10)) {
        panic!(
            "simulated ODrive axis 1 sent no feedback within {:.1} s of startup ({}), so homing was not started",
            began.elapsed().as_secs_f64(),
            e.kind
        );
    }
    let mut motor =
        CanMotor::<_, _, 1>::new(hub.endpoint(), codec).with_modes([ControlMode::Torque]);
    let spec = Spec {
        method: Method::HardStop,
        direction: 1.0,
        speed_rad_s: 0.3,
        torque_nm: 0.3,
        timeout: Duration::from_secs(6),
        backoff_rad,
        travel_rad: 1.2,
        dwell: Duration::from_millis(250),
    };
    home(
        &SystemClock::default(),
        &mut sensor,
        &mut motor,
        spec,
        250.0,
    )
}

fn run(stop: Option<f64>) -> Homed {
    run_with(
        SimOdriveConfig {
            hard_stop_at_rad: stop,
            ..SimOdriveConfig::default()
        },
        false,
        0.05,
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

#[test]
fn a_stop_is_found_with_the_drives_current_streamed_and_at_the_cap() {
    let cfg = SimOdriveConfig {
        hard_stop_at_rad: Some(STOP_RAD),
        ..SimOdriveConfig::default()
    };
    let Homed::Done { zero_rad } = run_with(cfg, true, 0.05) else {
        panic!("not homed");
    };
    assert!((zero_rad - (STOP_RAD - 0.05)).abs() < 0.03, "{zero_rad}");
}

#[test]
fn an_axis_held_by_friction_with_its_current_under_80_percent_of_the_cap_is_not_home() {
    // Friction of 0.2 N m from 0.15 rad on; the drive's own limit of 0.1 N m (a third of the 0.3 N m cap) cannot move through it.
    let cfg = SimOdriveConfig {
        friction: Some((0.15, 0.2)),
        current_limit_nm: Some(0.1),
        ..SimOdriveConfig::default()
    };
    assert_eq!(run_with(cfg, true, 0.0), Homed::Aborted(Abort::Timeout));
}

#[test]
fn a_stalled_axis_is_taken_as_home_when_the_drive_reports_no_current_at_all() {
    // The same blocked axis without a current stream is judged on speed alone: the check needs the measurement to veto.
    let cfg = SimOdriveConfig {
        friction: Some((0.15, 0.2)),
        current_limit_nm: Some(0.1),
        ..SimOdriveConfig::default()
    };
    let r = run_with(cfg, false, 0.0);
    assert!(matches!(r, Homed::Done { .. }), "{r:?}");
}
