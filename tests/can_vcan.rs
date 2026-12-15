//! Ignored integration test of the SocketCAN driver against a Linux virtual CAN interface, run by scripts/run_vcan.sh because creating vcan0 needs root.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

mod common;

use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::generic::{DriveMsg, GenericV1};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::Frame;
use quantum_control_core::can::{CanMotor, CanSensor, FrameBus, JointFeedback};
use quantum_control_core::traits::{MotorOutput, SensorInput};

fn bus_on(var: &str, default: &str, filters: &[RxFilter]) -> SocketBus {
    let ifname = std::env::var(var).unwrap_or_else(|_| default.into());
    SocketBus::open(&ifname, filters)
        .unwrap_or_else(|e| panic!("open {ifname}: {e} (create it with scripts/run_vcan.sh)"))
}

fn bus(filters: &[RxFilter]) -> SocketBus {
    bus_on("CAN_IF", "vcan0", filters)
}

fn second_bus(filters: &[RxFilter]) -> SocketBus {
    bus_on("CAN_IF2", "vcan1", filters)
}

/// Sensor and commander handles of one socket, the echo-safe host wiring.
fn pair(filters: &[RxFilter]) -> (SocketBus, quantum_control_core::can::socket::Commander) {
    let ifname = std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into());
    SocketBus::open_pair(&ifname, filters).expect("open_pair")
}

fn second_pair(filters: &[RxFilter]) -> (SocketBus, quantum_control_core::can::socket::Commander) {
    let ifname = std::env::var("CAN_IF2").unwrap_or_else(|_| "vcan1".into());
    SocketBus::open_pair(&ifname, filters).expect("open_pair")
}

#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn commands_estop_and_feedback_cross_a_real_socket() {
    let mut drive = bus(&[RxFilter {
        id: 0x100,
        mask: 0x700,
    }]);
    let mut motor = CanMotor::<_, _, 2>::new(pair(&[]).1, GenericV1);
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

#[test]
#[ignore = "needs two vcan interfaces: run scripts/run_vcan.sh"]
fn one_loop_reads_and_commands_across_two_real_sockets() {
    let feedback = [RxFilter {
        id: 0x140,
        mask: 0x7C0,
    }];
    let (mut drive0, mut drive1) = (bus(&[]), second_bus(&[]));
    let mut sensor = CanSensor::<_, _, 2>::sharded(
        vec![bus(&feedback), second_bus(&feedback)],
        GenericV1,
        Duration::from_millis(50),
    );
    let mut motor =
        CanMotor::<_, _, 2>::sharded(vec![pair(&[]).1, second_pair(&[]).1], [0, 1], GenericV1);

    for (j, drive) in [&mut drive0, &mut drive1].into_iter().enumerate() {
        let fb = JointFeedback {
            position_rad: 0.25 * (j + 1) as f64,
            ..Default::default()
        };
        drive.send(&GenericV1.encode_feedback(j, &fb)).unwrap();
    }
    assert_eq!(
        sensor.read().unwrap().values,
        [0.25, 0.5],
        "one frame from each interface"
    );

    // Opened only now: the 0x140 feedback frames above also match the command filter.
    let mut drive_rx = (
        bus(&[RxFilter {
            id: 0x100,
            mask: 0x700,
        }]),
        second_bus(&[RxFilter {
            id: 0x100,
            mask: 0x700,
        }]),
    );
    motor.write(&[1.5, -0.5]).unwrap();
    let on0 = drive_rx
        .0
        .recv(Duration::from_millis(100))
        .unwrap()
        .expect("joint 0 on bus 0");
    let on1 = drive_rx
        .1
        .recv(Duration::from_millis(100))
        .unwrap()
        .expect("joint 1 on bus 1");
    assert!(matches!(
        GenericV1.decode_host(&on0),
        Some(DriveMsg::Command(0, _))
    ));
    assert!(matches!(
        GenericV1.decode_host(&on1),
        Some(DriveMsg::Command(1, _))
    ));
    assert!(drive_rx
        .0
        .recv(Duration::from_millis(20))
        .unwrap()
        .is_none());
}

#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn a_frame_carries_the_kernels_arrival_stamp_not_the_read_time() {
    let probe = RxFilter {
        id: 0x7F1,
        mask: 0x7FF,
    };
    let (mut tx, mut rx) = (bus(&[]), bus(&[probe]));
    let frame = Frame {
        id: 0x7F1,
        len: 0,
        data: [0; 8],
        extended: false,
    };
    tx.send(&frame).unwrap();
    thread::sleep(Duration::from_millis(40));
    let (got, at) = rx
        .recv_stamped(Duration::from_millis(100))
        .unwrap()
        .expect("the frame");
    let age = Instant::now().saturating_duration_since(at);
    assert_eq!(got, frame);
    assert_eq!(rx.unstamped_frames(), 0, "the kernel attached no timestamp");
    assert!(
        age >= Duration::from_millis(30) && age < Duration::from_millis(200),
        "arrival {age:?} before the read, expected about 40 ms"
    );
}

/// An AK command whose position high byte equals the driver id is byte-compatible with a reply, so a sensor on its own socket, which is
/// looped the host's commands, takes it for feedback; a sensor whose socket the host transmits through does not receive its own sends.
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn the_sensor_socket_does_not_take_the_hosts_own_ak_command_for_feedback() {
    use quantum_control_core::can::cubemars::{Gains, Range};
    use quantum_control_core::can::{Ak, ControlMode, DriveSide, JointCodec, JointCommand, Rx};

    let codec = Ak::<1>::new([1], Range::AK70_10, Gains::default()).unwrap();
    let filters = [RxFilter { id: 1, mask: 0x7FF }];
    // Position -12.402 rad packs to 0x0100: the command starts with 0x01, the driver id.
    let command = codec.encode_command(
        0,
        &JointCommand {
            position_rad: -12.40234375,
            mode: ControlMode::Position,
            ..JointCommand::torque(0.0)
        },
    );
    assert_eq!(command.data[0], 1, "the colliding command");
    assert!(
        matches!(codec.decode(&command), Some(Rx::Feedback(0, _))),
        "the codec alone cannot tell this command from a reply"
    );

    // Old wiring: the host sends from a socket of its own, and the sensor socket is looped the command.
    let mut old_sensor = CanSensor::<_, _, 1>::new(bus(&filters), codec, Duration::from_millis(20));
    let mut separate_host = bus(&[]);
    separate_host.send(&command).unwrap();
    let old = old_sensor.read();
    assert!(
        old.is_ok(),
        "expected the old wiring to mistake the command for feedback: {old:?}"
    );
    println!(
        "separate sockets: the sensor read the host's own command as feedback: {:?}",
        old.unwrap().values
    );
    drop((old_sensor, separate_host));

    // New wiring: the host transmits through a handle of the sensor's socket.
    let sensor_bus = bus(&filters);
    let mut host = sensor_bus.try_clone().unwrap();
    let mut sensor = CanSensor::<_, _, 1>::new(sensor_bus, codec, Duration::from_millis(20));
    let mut drive = bus(&filters);
    host.send(&command).unwrap();
    let seen = drive
        .recv(Duration::from_millis(100))
        .unwrap()
        .expect("the drive still hears the command");
    assert_eq!(seen, command);
    let new = sensor.read();
    assert!(
        new.is_err(),
        "the sensor read the host's own command as feedback: {new:?}"
    );
    println!("shared socket: the sensor did not receive the host's command");

    // A reply that the drive sends still reaches the sensor.
    let reply = codec.encode_feedback(
        0,
        &JointFeedback {
            position_rad: 0.5,
            ..JointFeedback::default()
        },
    );
    drive.send(&reply).unwrap();
    let s = sensor.read().unwrap();
    assert!((s.values[0] - 0.5).abs() < 1e-3, "{:?}", s.values);
}

/// Echo safety through the API: the commander that `open_pair` returns shares the sensor socket, so on an AK drive the sensor
/// never reads the host's own command as feedback, while the drive still hears it.
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn the_commander_from_open_pair_is_echo_safe_on_an_ak_drive() {
    use quantum_control_core::can::cubemars::{Gains, Range};
    use quantum_control_core::can::{Ak, ControlMode, JointCodec, JointCommand, Rx};

    let codec = Ak::<1>::new([1], Range::AK70_10, Gains::default()).unwrap();
    let filters = [RxFilter { id: 1, mask: 0x7FF }];
    // Position -12.402 rad packs to 0x0100: the command starts with the driver id and decodes as feedback.
    let command = codec.encode_command(
        0,
        &JointCommand {
            position_rad: -12.40234375,
            mode: ControlMode::Position,
            ..JointCommand::torque(0.0)
        },
    );
    assert!(matches!(codec.decode(&command), Some(Rx::Feedback(0, _))));

    let (sensor_bus, mut commander) = pair(&filters);
    let mut sensor = CanSensor::<_, _, 1>::new(sensor_bus, codec, Duration::from_millis(20));
    let mut drive = bus(&filters);
    commander.send(&command).unwrap();
    assert_eq!(
        drive.recv(Duration::from_millis(100)).unwrap(),
        Some(command),
        "the drive still hears the command"
    );
    let read = sensor.read();
    assert!(
        read.is_err(),
        "the sensor read the host's own command as feedback: {read:?}"
    );
}

/// Per-joint modes over a real socket: the loop's sensor and commander share one socket, and a position, a speed and a torque joint of an AK servo drive each track their target.
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn ak_servo_joints_track_position_speed_and_torque_over_vcan() {
    use quantum_control_core::can::ak_servo::ServoScale;
    use quantum_control_core::can::{AkServo, JointCodec};

    let codec = AkServo::new([1, 2, 3], ServoScale::AK70_10).unwrap();
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, commander) = pair(&filters);
    let drive = bus(&[RxFilter {
        id: 0x8000_0000,
        mask: 0x8000_0000,
    }]);
    let t = common::track(sensor_bus, commander, drive, codec);
    common::assert_tracked(&t, 0.05, 0.07);
}

/// What the jog's first read met when 90 ms of feedback had queued during its trip check: the oldest frames instead of the newest, which the stale-sensor limit then judged.
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn frames_queued_on_a_real_socket_before_a_read_are_drained_to_the_newest_and_a_frozen_feed_still_fails(
) {
    let mut drive = bus(&[]);
    let mut sensor = CanSensor::<_, _, 1>::new(
        bus(&[RxFilter {
            id: 0x140,
            mask: 0x7C0,
        }]),
        GenericV1,
        Duration::from_millis(5),
    )
    .with_feedback_timeout(Duration::from_millis(20));
    for step in 0..150 {
        let fb = JointFeedback {
            position_rad: step as f64 * 1e-3,
            velocity_rad_s: 0.0,
            torque_nm: 0.0,
        };
        drive.send(&GenericV1.encode_feedback(0, &fb)).unwrap();
    }
    thread::sleep(Duration::from_millis(5));
    let s = sensor.read().unwrap();
    assert!(
        (s.values[0] - 0.149).abs() < 1e-3,
        "the sample is from step {:.0} of 150: the oldest frames of the queue",
        s.values[0] * 1e3
    );
    assert!(
        sensor.leftover_frames() >= 100,
        "drained {} past the budget",
        sensor.leftover_frames()
    );
    // The feed has stopped for good. Reads that keep coming (a loop that is not stalled) must fail it past the 20 ms limit and not before.
    let frozen = Instant::now();
    let failed_after = loop {
        if sensor.read().is_err() {
            break frozen.elapsed();
        }
        assert!(
            frozen.elapsed() < Duration::from_millis(200),
            "a frozen feed was read as healthy for 200 ms"
        );
        thread::sleep(Duration::from_millis(2));
    };
    assert!(
        failed_after >= Duration::from_millis(15),
        "failed after {failed_after:?}, before its limit"
    );
    assert!(
        failed_after <= Duration::from_millis(80),
        "failed after {failed_after:?}, long past its limit"
    );
}

/// The same fault-latency check over a real socket: reads and frames until the fault report, and the slowest read call.
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn a_fault_report_behind_a_queue_on_a_real_socket_is_returned_by_the_read_that_meets_it() {
    use quantum_control_core::can::odrive::{encode_estimates, encode_heartbeat, AxisState};
    let mut drive = bus(&[]);
    let mut sensor = CanSensor::<_, _, 1>::new(
        bus(&[RxFilter { id: 0, mask: 0x7E0 }]),
        quantum_control_core::can::ODrive::new([0]).unwrap(),
        Duration::from_millis(5),
    );
    // One estimate is one frame: its bits calibrate frames from the sensor's bit count.
    drive.send(&encode_estimates(0, 0.0, 0.0)).unwrap();
    thread::sleep(Duration::from_millis(5));
    sensor.read().unwrap();
    let per_frame = sensor.bus_bits();
    // A drive in error: 40 estimates, the fault report (frame 41), 300 more estimates, all queued before the first read.
    for step in 0..340u32 {
        if step == 40 {
            drive
                .send(&encode_heartbeat(0, 0x2, AxisState::Idle))
                .unwrap();
        }
        drive
            .send(&encode_estimates(0, step as f32 * 1e-3, 0.0))
            .unwrap();
    }
    thread::sleep(Duration::from_millis(5));
    let before = sensor.bus_bits();
    let (mut reads, mut slowest) = (0, Duration::ZERO);
    loop {
        let t = Instant::now();
        let r = sensor.read();
        slowest = slowest.max(t.elapsed());
        reads += 1;
        if r.is_err() {
            break;
        }
        assert!(reads < 100, "the fault report was never returned");
    }
    let frames = (sensor.bus_bits() - before) / per_frame;
    println!("fault latency: the fault report was frame 41 of the queue; returned on read {reads}, after {frames} frames read in all, slowest read call {slowest:?}");
    assert_eq!(
        (reads, frames),
        (1, 41),
        "the read that meets the fault ends there"
    );
}
