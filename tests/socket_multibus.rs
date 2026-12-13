//! Multi-bus SocketCAN read path over real file descriptors (Unix datagram socketpairs carrying the same `can_frame` bytes as an interface), so the `ppoll` reader, its fairness under a flooded bus and the sharded driver are tested automatically without vcan or root.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::time::{Duration, Instant};

use quantum_control_core::can::generic::{DriveMsg, GenericV1};
use quantum_control_core::can::socket::{Pair, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, Frame, FrameBus, JointFeedback};
use quantum_control_core::traits::{MotorOutput, SensorInput};

/// `k` buses as (host end, drive end) pairs.
fn buses(k: usize) -> (Vec<SocketBus<Pair>>, Vec<SocketBus<Pair>>) {
    (0..k)
        .map(|_| SocketBus::pair().expect("socketpair"))
        .unzip()
}

fn feedback(joint: usize) -> Frame {
    let fb = JointFeedback {
        position_rad: 0.25 * (joint + 1) as f64,
        ..Default::default()
    };
    GenericV1.encode_feedback(joint, &fb)
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_read_returns_the_frame_of_whichever_bus_has_one_and_times_out_when_none_does() {
    let (mut hosts, mut drives) = buses(3);
    let quiet = Instant::now();
    assert!(SocketBus::recv_many(&mut hosts, Duration::from_millis(20))
        .unwrap()
        .is_none());
    assert!(
        quiet.elapsed() >= Duration::from_millis(15),
        "waited for the timeout"
    );
    drives[2].send(&feedback(1)).unwrap();
    assert_eq!(
        SocketBus::recv_many(&mut hosts, Duration::from_millis(100)).unwrap(),
        Some(feedback(1))
    );
}

#[test]
fn a_sharded_driver_reads_and_commands_every_bus_through_real_descriptors() {
    let (hosts, mut drives) = buses(2);
    let (cmd_hosts, mut cmd_drives) = buses(2);
    let mut sensor = CanSensor::<_, _, 2>::sharded(hosts, GenericV1, Duration::from_millis(50));
    let mut motor = CanMotor::<_, _, 2>::sharded(cmd_hosts, [0, 1], GenericV1);
    drives[0].send(&feedback(0)).unwrap();
    drives[1].send(&feedback(1)).unwrap();
    assert_eq!(sensor.read().unwrap().values, [0.25, 0.5]);

    motor.write(&[1.5, -0.5]).unwrap();
    for (joint, drive) in cmd_drives.iter_mut().enumerate() {
        let frame = drive
            .recv(Duration::from_millis(100))
            .unwrap()
            .expect("command on its own bus");
        assert!(
            matches!(GenericV1.decode_host(&frame), Some(DriveMsg::Command(j, _)) if j == joint)
        );
        assert!(
            drive.recv(Duration::from_millis(10)).unwrap().is_none(),
            "nothing for the other joint"
        );
    }
    motor.emergency_stop().unwrap();
    for drive in &mut cmd_drives {
        let frame = drive
            .recv(Duration::from_millis(100))
            .unwrap()
            .expect("estop on its own bus");
        assert!(matches!(
            GenericV1.decode_host(&frame),
            Some(DriveMsg::Estop(_))
        ));
    }
}

/// Floods bus 0 from its drive end for as long as `stop` stays clear.
fn flood(mut drive: SocketBus<Pair>, stop: &AtomicBool) {
    let frame = feedback(0);
    while !stop.load(Relaxed) {
        let _ = drive.send(&frame);
    }
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_flooded_bus_does_not_delay_the_feedback_of_another() {
    const TRIALS: usize = 20;
    let (mut hosts, mut drives) = buses(2);
    let (flooder, mut quiet) = (drives.remove(0), drives.remove(0));
    let stop = AtomicBool::new(false);
    let (mut latencies, mut behind) = (Vec::new(), Vec::new());
    std::thread::scope(|s| {
        s.spawn(|| flood(flooder, &stop));
        std::thread::sleep(Duration::from_millis(50));
        for _ in 0..TRIALS {
            let sent = Instant::now();
            quiet.send(&feedback(1)).unwrap();
            let mut flooded_frames = 0;
            // The reader's view: take frames one at a time until the other bus's frame shows up.
            while sent.elapsed() < Duration::from_millis(200) {
                match SocketBus::recv_many(&mut hosts, Duration::from_millis(1)).unwrap() {
                    Some(f) if f == feedback(1) => {
                        latencies.push(sent.elapsed());
                        behind.push(flooded_frames);
                        break;
                    }
                    Some(_) => flooded_frames += 1,
                    None => {}
                }
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        stop.store(true, Relaxed);
    });
    latencies.sort();
    behind.sort();
    println!(
        "bus 1 frame behind a flooded bus 0: served {} of {TRIALS}; latency p50 {:?} max {:?}; flood frames served first p50 {:?} max {:?}",
        latencies.len(),
        latencies.get(latencies.len() / 2),
        latencies.last(),
        behind.get(behind.len() / 2),
        behind.last()
    );
    assert_eq!(
        latencies.len(),
        TRIALS,
        "the quiet bus was starved by the flood"
    );
    assert!(behind.last().is_some_and(|&n| n <= 2), "{behind:?}");
    assert!(
        latencies
            .last()
            .is_some_and(|&l| l < Duration::from_millis(20)),
        "{latencies:?}"
    );
}

#[test]
fn a_backlog_on_one_bus_does_not_keep_the_sensor_from_a_complete_sample() {
    let (hosts, mut drives) = buses(2);
    let mut sensor = CanSensor::<_, _, 2>::sharded(hosts, GenericV1, Duration::from_millis(50));
    // Far more frames than one read absorbs (4 per joint) wait on bus 0 before bus 1 reports.
    (0..200).for_each(|_| drives[0].send(&feedback(0)).unwrap());
    drives[1].send(&feedback(1)).unwrap();
    assert_eq!(
        sensor.read().expect("one read sees both buses").values,
        [0.25, 0.5]
    );
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_frame_carries_the_instant_it_arrived() {
    let (mut hosts, mut drives) = buses(1);
    let before = Instant::now();
    drives[0].send(&feedback(0)).unwrap();
    let (frame, at) = hosts[0]
        .recv_stamped(Duration::from_millis(100))
        .unwrap()
        .expect("a frame");
    assert_eq!(frame, feedback(0));
    let slack = Duration::from_millis(1);
    assert!(
        at + slack >= before && at <= Instant::now() + slack,
        "{at:?}"
    );
}
