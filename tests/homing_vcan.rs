//! The drive socket is opened with a match-all filter: an empty filter list makes a socket transmit-only.
//! Ignored end-to-end test of homing over a Linux virtual CAN interface: a simulated generic drive on the bus, and the current-position and hard-stop methods run through the real SocketCAN driver. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::home_bus::{home, Homed};
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, GenericV1, JointCodec};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::homing::{Method, Spec};
use quantum_control_core::traits::SensorInput;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Homes on the vcan bus against a simulated drive, with a hard stop under the joint when `stop` is given.
fn run(method: Method, stop: Option<f64>) -> (Homed, f64) {
    let mut drive_bus =
        SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let alive = alive.clone();
        thread::spawn(move || {
            let mut sim = SimDrive::<1>::new(Box::new(GenericV1));
            if let Some(at) = stop {
                sim = sim.with_hard_stops(0, at, f64::INFINITY);
            }
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                sim.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let filters: Vec<RxFilter> = GenericV1
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, motor_bus) = SocketBus::open_pair(&ifname(), &filters).expect("open_pair");
    let mut sensor = CanSensor::<_, _, 1>::new(sensor_bus, GenericV1, Duration::from_millis(2));
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("feedback");
    let mut motor = CanMotor::<_, _, 1>::new(motor_bus, GenericV1);
    let spec = Spec {
        method,
        direction: -1.0,
        speed_rad_s: 0.3,
        torque_nm: 0.3,
        timeout: Duration::from_secs(5),
        backoff_rad: 0.0,
        travel_rad: f64::INFINITY,
        dwell: Duration::from_millis(250),
    };
    let result = home(
        &SystemClock::default(),
        &mut sensor,
        &mut motor,
        spec,
        1000.0,
    );
    let end = sensor.read().map_or(f64::NAN, |s| s.values[0]);
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
    (result, end)
}

#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn the_current_position_becomes_zero_over_vcan() {
    assert_eq!(run(Method::Current, None).0, Homed::Done { zero_rad: 0.0 });
}

#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn the_hard_stop_method_finds_the_stop_over_vcan() {
    let (result, end) = run(Method::HardStop, Some(-0.3));
    match result {
        Homed::Done { zero_rad } => assert!((zero_rad + 0.3).abs() < 0.03, "zero at {zero_rad}"),
        other => panic!("{other:?}; joint ended at {end}"),
    }
}
