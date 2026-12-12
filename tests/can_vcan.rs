//! Ignored integration test of the SocketCAN driver against a Linux virtual CAN interface, run by scripts/run_vcan.sh because creating vcan0 needs root.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::generic::{DriveMsg, GenericV1};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, FrameBus, JointFeedback};
use quantum_control_core::traits::{MotorOutput, SensorInput};

fn bus(filters: &[RxFilter]) -> SocketBus {
    let ifname = std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into());
    SocketBus::open(&ifname, filters)
        .unwrap_or_else(|e| panic!("open {ifname}: {e} (create it with scripts/run_vcan.sh)"))
}

#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn commands_estop_and_feedback_cross_a_real_socket() {
    let mut drive = bus(&[RxFilter {
        id: 0x100,
        mask: 0x700,
    }]);
    let mut motor = CanMotor::<_, _, 2>::new(bus(&[]), GenericV1);
    let mut sensor = CanSensor::<_, _, 2>::new(
        bus(&[RxFilter {
            id: 0x140,
            mask: 0x7C0,
        }]),
        GenericV1,
        Duration::from_millis(50),
    );

    motor.write(&[1.5, -0.5]).unwrap();
    let got: Vec<_> = (0..2)
        .map(|_| {
            GenericV1.decode_host(
                &drive
                    .recv(Duration::from_millis(100))
                    .unwrap()
                    .expect("command frame"),
            )
        })
        .collect();
    assert!(matches!(got[0], Some(DriveMsg::Command(0, c)) if c.torque_nm == 1.5));
    assert!(matches!(got[1], Some(DriveMsg::Command(1, c)) if c.torque_nm == -0.5));

    for j in 0..2 {
        let fb = JointFeedback {
            position_rad: 0.25 * (j + 1) as f64,
            ..Default::default()
        };
        drive.send(&GenericV1.encode_feedback(j, &fb)).unwrap();
    }
    let s = sensor.read().unwrap();
    assert_eq!((s.sequence, s.values), (1, [0.25, 0.5]));
    assert_eq!(
        sensor.read().unwrap().sequence,
        1,
        "no new feedback: the read times out stale"
    );

    motor.emergency_stop().unwrap();
    motor.emergency_stop().unwrap();
    let estops = std::iter::from_fn(|| drive.recv(Duration::from_millis(50)).unwrap())
        .filter(|f| matches!(GenericV1.decode_host(f), Some(DriveMsg::Estop(_))))
        .count();
    assert_eq!(estops, 2, "one frame per joint, sent once");
}
