//! Ignored end-to-end test of the CiA 402 driver over a Linux virtual CAN interface: a simulated servo on the bus, confirmed SDO configuration, NMT start, the state machine up to Operation enabled and CSP tracking through the real SocketCAN driver, then the bus_scan binary reading the drive's identity object. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::sim_cia402::{SimCia402, State};
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use quantum_control_core::traits::{MotorOutput, SensorInput};

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_simulated_cia402_servo_reaches_operation_enabled_and_tracks_a_position_on_vcan() {
    let sim =
        SimCia402::new([1], [Units::new(5.0)]).with_identity([0x0A11, 0x402, 0x0001_0002, 99]);
    let mut drive_bus =
        SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let (alive, sim) = (alive.clone(), sim.clone());
        thread::spawn(move || {
            let mut d = SimDrive::<1>::new(Box::new(sim));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                d.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };

    let codec = Cia402::new([1], [Units::new(5.0)], Guard { consumer_ms: 100 }, 1000.0).unwrap();
    let mut setup = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("setup");
    configure(
        &mut setup,
        1,
        ControlMode::Position,
        &Units::new(5.0),
        Guard { consumer_ms: 100 },
        Duration::from_millis(500),
    )
    .expect("configure");
    for f in codec.arm(0, ControlMode::Position) {
        setup.send(&f).unwrap();
    }
    drop(setup);

    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, motor_bus) = SocketBus::open_pair(&ifname(), &filters).expect("open_pair");
    let mut sensor =
        CanSensor::<_, _, 1>::new(sensor_bus, codec.clone(), Duration::from_millis(50));
    let mut motor = CanMotor::<_, _, 1>::new(motor_bus, codec).with_modes([ControlMode::Position]);
    let mut position = 0.0;
    let mut next = Instant::now();
    for _ in 0..2500 {
        motor.write(&[0.3]).expect("write");
        next += Duration::from_millis(1);
        thread::sleep(next.saturating_duration_since(Instant::now()));
        if let Ok(s) = sensor.read() {
            position = s.values[0];
        }
    }
    assert_eq!(sim.state(0), State::OperationEnabled);
    assert!((position - 0.3).abs() < 0.03, "position {position}");

    let layout = std::env::temp_dir().join("cia402_vcan.layout");
    let json = std::env::temp_dir().join("cia402_vcan.json");
    std::fs::write(
        &layout,
        "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=1 mode=position rated=5 bus=0 hz=500\n",
    )
    .unwrap();
    let status = Command::new(env!("CARGO_BIN_EXE_bus_scan"))
        .args(["--can", &ifname(), "--seconds", "0.5", "--layout"])
        .arg(&layout)
        .arg("--json")
        .arg(&json)
        .status()
        .expect("run bus_scan");
    let doc: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&json).unwrap()).unwrap();
    assert_eq!(status.code(), Some(0), "{doc}");
    let node = &doc["nodes"][0];
    assert_eq!(
        (node["vendor"].as_str(), node["serial"].as_u64()),
        (Some("cia402"), Some(99)),
        "{doc}"
    );

    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
}
