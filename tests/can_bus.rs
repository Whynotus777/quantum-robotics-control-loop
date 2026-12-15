//! Drives the CAN sensor, motor and the real loop over the in-memory bus to prove feedback decoding, read timeouts, the stale-sensor e-stop and idempotent e-stop frames without hardware.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::generic::{DriveMsg, GenericV1};
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::{
    CanMotor, CanSensor, Frame, FrameBus, JointCodec, JointFeedback, ODrive,
};
use quantum_control_core::safety::EstopReason;
use quantum_control_core::traits::{MotorOutput, SensorInput};
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

const N: usize = 3;
const POSITIONS: [f64; N] = [0.5, -0.25, 1.0];

fn feedback(joint: usize) -> Frame {
    let fb = JointFeedback {
        position_rad: POSITIONS[joint],
        velocity_rad_s: 0.1 * joint as f64,
        torque_nm: 0.0,
    };
    GenericV1.encode_feedback(joint, &fb)
}

fn send_all(drive: &mut MemBus, skip: Option<usize>) {
    for j in (0..N).filter(|&j| Some(j) != skip) {
        drive.send(&feedback(j)).unwrap();
    }
}

fn rig() -> (
    CanSensor<MemBus, GenericV1, N>,
    CanMotor<MemBus, GenericV1, N>,
    MemBus,
    MemHub,
) {
    let hub = MemHub::new();
    let sensor = CanSensor::new(hub.endpoint(), GenericV1, Duration::from_millis(5));
    let motor = CanMotor::new(hub.endpoint(), GenericV1);
    let drive = hub.endpoint();
    (sensor, motor, drive, hub)
}

fn drain(drive: &mut MemBus) -> Vec<DriveMsg> {
    std::iter::from_fn(|| drive.recv(Duration::ZERO).unwrap())
        .filter_map(|f| GenericV1.decode_host(&f))
        .collect()
}

#[test]
fn a_full_set_of_feedback_frames_becomes_one_fresh_sample() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    send_all(&mut drive, None);
    let s = sensor.read().unwrap();
    assert_eq!(s.sequence, 1);
    for (got, want) in s.values.iter().zip(POSITIONS) {
        assert!((got - want).abs() < 1e-3);
    }
    assert!((s.velocities[2] - 0.2).abs() < 1e-2);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_missing_joint_keeps_the_previous_sample_stale_and_never_blocks_past_the_timeout() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    send_all(&mut drive, None);
    let first = sensor.read().unwrap();
    send_all(&mut drive, Some(1));
    let t = std::time::Instant::now();
    let stale = sensor.read().unwrap();
    assert!(t.elapsed() < Duration::from_millis(100));
    assert_eq!(
        (stale.sequence, stale.captured_at),
        (first.sequence, first.captured_at)
    );
    drive.send(&feedback(1)).unwrap();
    assert_eq!(
        sensor.read().unwrap().sequence,
        2,
        "the late joint completes the set"
    );
}

#[test]
fn no_feedback_yet_is_an_error_not_a_sample() {
    let (mut sensor, ..) = rig();
    assert_eq!(sensor.read().unwrap_err().kind, "no CAN feedback yet");
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn startup_waits_for_the_first_feedback_of_every_joint_and_holds_it_for_the_first_reads() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    let sender = thread::spawn(move || {
        thread::sleep(Duration::from_millis(60));
        send_all(&mut drive, None);
        drive
    });
    let began = Instant::now();
    sensor.wait_for_feedback(Duration::from_secs(2)).unwrap();
    assert!(
        began.elapsed() >= Duration::from_millis(50),
        "returned before the feedback was sent"
    );
    let mut drive = sender.join().unwrap();
    let held = sensor
        .read()
        .expect("the startup sample is held until newer feedback");
    assert_eq!((held.sequence, held.values), (1, POSITIONS));
    send_all(&mut drive, None);
    assert_eq!(sensor.read().unwrap().values, POSITIONS);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn startup_fails_with_its_own_error_when_no_feedback_arrives_in_time() {
    let (mut sensor, ..) = rig();
    let began = Instant::now();
    assert_eq!(
        sensor
            .wait_for_feedback(Duration::from_millis(40))
            .unwrap_err()
            .kind,
        "no feedback at startup"
    );
    assert!(began.elapsed() >= Duration::from_millis(40));
}

#[test]
fn a_drive_fault_is_a_read_error() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    drive.send(&GenericV1.encode_fault(0)).unwrap();
    assert_eq!(sensor.read().unwrap_err().kind, "drive fault");
}

#[test]
fn foreign_and_out_of_range_frames_are_ignored() {
    let (mut sensor, mut motor, mut drive, _hub) = rig();
    motor.write(&[0.0; N]).unwrap(); // command frames reach the sensor's queue too
    drive
        .send(&GenericV1.encode_feedback(N, &JointFeedback::default()))
        .unwrap();
    send_all(&mut drive, None);
    assert_eq!(sensor.read().unwrap().sequence, 1);
}

#[test]
fn write_sends_one_torque_frame_per_joint() {
    let (_sensor, mut motor, mut drive, _hub) = rig();
    motor.write(&[1.0, -2.0, 0.5]).unwrap();
    let torques: Vec<_> = drain(&mut drive)
        .into_iter()
        .map(|m| match m {
            DriveMsg::Command(j, c) => (j, c.torque_nm),
            DriveMsg::Estop(_) => panic!("unexpected e-stop"),
        })
        .collect();
    assert_eq!(torques, [(0, 1.0), (1, -2.0), (2, 0.5)]);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn emergency_stop_is_idempotent_and_blocks_further_writes_until_rearmed() {
    let (_sensor, mut motor, mut drive, _hub) = rig();
    for _ in 0..3 {
        motor.emergency_stop().unwrap();
    }
    assert_eq!(
        drain(&mut drive),
        [DriveMsg::Estop(0), DriveMsg::Estop(1), DriveMsg::Estop(2)]
    );
    assert_eq!(motor.write(&[0.0; N]).unwrap_err().kind, "e-stopped");
    assert!(drain(&mut drive).is_empty());
    motor.rearm();
    motor.write(&[0.0; N]).unwrap();
    assert_eq!(drain(&mut drive).len(), N);
}

/// A drive that answers every `period` until `alive` is cleared (a pulled cable).
fn spawn_drive(mut bus: MemBus, alive: Arc<AtomicBool>) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        while alive.load(Ordering::SeqCst) {
            send_all(&mut bus, None);
            thread::sleep(Duration::from_millis(1));
        }
    })
}

fn lenient_watchdog() -> Watchdog<N> {
    // Late cycles on a busy host must not e-stop; only the 50 ms sensor timeout is under test.
    Watchdog::new(SafetyConfig {
        sensor_timeout: Duration::from_millis(50),
        max_consecutive_overruns: 1_000_000,
        ..Default::default()
    })
}

fn run<C: JointCodec>(
    duration_ms: u64,
    sensor: &mut CanSensor<MemBus, C, N>,
    motor: &mut CanMotor<MemBus, C, N>,
) -> (quantum_control_core::LoopReport, Option<[f64; N]>) {
    let cfg = LoopConfig {
        hz: 200.0,
        duration: Duration::from_millis(duration_ms),
        ..Default::default()
    };
    let (report, _, measured) = run_loop(
        &cfg,
        sensor,
        motor,
        &mut PdController::<N>::uniform(4.0, 0.4),
        &mut lenient_watchdog(),
        &mut |_| POSITIONS,
        &StopFlag::new(),
    );
    (report, measured)
}

#[test]
fn the_loop_runs_clean_while_feedback_keeps_arriving() {
    let (mut sensor, mut motor, drive, _hub) = rig();
    let alive = Arc::new(AtomicBool::new(true));
    let feeder = spawn_drive(drive, alive.clone());
    let (report, measured) = run(400, &mut sensor, &mut motor);
    alive.store(false, Ordering::SeqCst);
    feeder.join().unwrap();
    assert_eq!(report.estop_reason, None);
    assert!((measured.unwrap()[0] - POSITIONS[0]).abs() < 1e-3);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn feedback_that_stops_trips_the_stale_sensor_estop_and_sends_the_estop_frames_once() {
    let (mut sensor, mut motor, mut drive, hub) = rig();
    let alive = Arc::new(AtomicBool::new(true));
    let feeder = spawn_drive(hub.endpoint(), alive.clone());
    let cut = thread::spawn({
        let alive = alive.clone();
        move || {
            thread::sleep(Duration::from_millis(200));
            alive.store(false, Ordering::SeqCst);
        }
    });
    let (report, _) = run(800, &mut sensor, &mut motor);
    feeder.join().unwrap();
    cut.join().unwrap();
    assert_eq!(report.estop_reason, Some(EstopReason::StaleSensor));
    assert!(
        report.estop_cycle.unwrap() >= 20,
        "the loop ran healthy before the cable was cut"
    );
    let estops = drain(&mut drive)
        .into_iter()
        .filter(|m| matches!(m, DriveMsg::Estop(_)))
        .count();
    assert_eq!(estops, N);
}

/// ODrive frames as an axis sends them: heartbeat `error | state` and a zeroed encoder estimate.
fn odrive_frames(node: u32, error: u32) -> [Frame; 2] {
    let mut heartbeat = Frame {
        id: (node << 5) | 0x01,
        len: 8,
        data: [0; 8],
        extended: false,
    };
    heartbeat.data[..4].copy_from_slice(&error.to_le_bytes());
    heartbeat.data[4] = 8; // CLOSED_LOOP_CONTROL
    [
        heartbeat,
        Frame {
            id: (node << 5) | 0x09,
            len: 8,
            data: [0; 8],
            extended: false,
        },
    ]
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn an_odrive_axis_error_trips_the_loop_estop_and_sends_one_odrive_estop_per_node() {
    const ESTOP_REQUESTED: u32 = 0x0200_0000;
    let codec = ODrive::new([0, 1, 2]).unwrap();
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, N>::new(hub.endpoint(), codec, Duration::from_millis(5));
    let mut motor = CanMotor::<_, _, N>::new(hub.endpoint(), codec);
    let mut drive = hub.endpoint();
    let mut axes = hub.endpoint();
    let feeder = thread::spawn(move || {
        let start = Instant::now();
        // 300 ms of feeding, so the drive's own queue (1024 frames) still holds the e-stop frames when the test reads them.
        while start.elapsed() < Duration::from_millis(300) {
            // Axis 1 reports the error after 200 ms of healthy operation.
            let error = |node| {
                if node == 1 && start.elapsed() > Duration::from_millis(200) {
                    ESTOP_REQUESTED
                } else {
                    0
                }
            };
            for node in 0..N as u32 {
                odrive_frames(node, error(node))
                    .iter()
                    .for_each(|f| axes.send(f).unwrap());
            }
            thread::sleep(Duration::from_millis(1));
        }
    });
    let (report, _) = run(600, &mut sensor, &mut motor);
    feeder.join().unwrap();
    assert_eq!(report.estop_reason, Some(EstopReason::SensorError));
    assert!(
        report.estop_cycle.unwrap() >= 20,
        "healthy until the axis reported its error"
    );
    let mut estops: Vec<u32> = std::iter::from_fn(|| drive.recv(Duration::ZERO).unwrap())
        .filter(|f| f.id & 0x1F == 0x02 && f.len == 0)
        .map(|f| f.id)
        .collect();
    estops.sort_unstable();
    assert_eq!(estops, [0x002, 0x022, 0x042]);
}

#[test]
fn a_sample_waits_for_every_joint_once_then_only_for_the_required_ones() {
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, N>::new(hub.endpoint(), GenericV1, Duration::from_millis(5))
        .with_required(0b100);
    let mut drive = hub.endpoint();
    // Only the required joint has reported: joints 0 and 1 have no position yet, so there is no sample.
    drive.send(&feedback(2)).unwrap();
    assert!(
        sensor.read().is_err(),
        "a sample before joints 0 and 1 ever reported"
    );
    drive.send(&feedback(0)).unwrap();
    drive.send(&feedback(1)).unwrap();
    drive.send(&feedback(2)).unwrap();
    let s = sensor.read().unwrap();
    assert_eq!(s.values, POSITIONS);
    // From then on the required joint alone makes a sample and the others' latest values are carried.
    drive.send(&feedback(2)).unwrap();
    let s = sensor.read().unwrap();
    assert_eq!(s.sequence, 2);
    assert_eq!(s.values, POSITIONS);
}

#[test]
fn the_sensor_reports_when_its_newest_frame_arrived_not_when_it_was_read() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    assert!(sensor.frame_at().is_none());
    let sent = Instant::now();
    send_all(&mut drive, None);
    // The host stalls before it reads: the frames are 30 ms old when the sample is built.
    thread::sleep(Duration::from_millis(30));
    let s = sensor.read().unwrap();
    let at = sensor.frame_at().expect("feedback arrived");
    assert!(
        at >= sent && s.captured_at.saturating_duration_since(at) >= Duration::from_millis(30),
        "frames at {at:?}, sample at {:?}",
        s.captured_at
    );
}

/// A drive's feedback with joint 0 at 'step' millirad, the other joints held.
fn ramp_step(drive: &mut MemBus, step: usize) {
    for (j, held) in POSITIONS.into_iter().enumerate() {
        let position_rad = if j == 0 { step as f64 * 1e-3 } else { held };
        let fb = JointFeedback {
            position_rad,
            velocity_rad_s: 0.0,
            torque_nm: 0.0,
        };
        drive.send(&GenericV1.encode_feedback(j, &fb)).unwrap();
    }
}

#[test]
fn a_read_after_an_idle_stretch_takes_the_newest_frames_not_the_oldest_four() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    for step in 0..100 {
        ramp_step(&mut drive, step);
    }
    thread::sleep(Duration::from_millis(2));
    let s = sensor.read().unwrap();
    assert!(
        (s.values[0] - 0.099).abs() < 1e-3,
        "the sample is from step {:.0} of 100, the queue's oldest frames",
        s.values[0] * 1e3
    );
    assert_eq!(sensor.leftover_frames(), 300 - 12);
    // A frame stamped after the read began is not drained: a loop that keeps up reads exactly its budget.
    ramp_step(&mut drive, 100);
    sensor.read().unwrap();
    assert_eq!(sensor.leftover_frames(), 300 - 12);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn feedback_that_stops_after_a_queue_was_drained_still_trips_the_stale_sensor_estop_in_time() {
    let (mut sensor, mut motor, mut drive, hub) = rig();
    for step in 0..100 {
        ramp_step(&mut drive, step);
    }
    let alive = Arc::new(AtomicBool::new(true));
    let feeder = spawn_drive(hub.endpoint(), alive.clone());
    let cut = thread::spawn({
        let alive = alive.clone();
        move || {
            thread::sleep(Duration::from_millis(200));
            alive.store(false, Ordering::SeqCst);
        }
    });
    let (report, _) = run(800, &mut sensor, &mut motor);
    feeder.join().unwrap();
    cut.join().unwrap();
    assert!(sensor.leftover_frames() > 0, "the queue was drained");
    assert_eq!(report.estop_reason, Some(EstopReason::StaleSensor));
    // 200 Hz: the cable is cut at cycle 40 and the sensor timeout is 50 ms (10 cycles); 20 cycles of slack for a busy host.
    let cycle = report.estop_cycle.unwrap();
    assert!((40..=70).contains(&cycle), "e-stop at cycle {cycle}");
}

#[test]
fn a_queue_holding_many_fault_reports_fails_one_read_and_the_next_reads_the_newest_feedback() {
    use quantum_control_core::can::odrive::{encode_estimates, encode_heartbeat, AxisState};
    let hub = MemHub::new();
    let codec = ODrive::new([0]).unwrap();
    let mut sensor = CanSensor::<_, _, 1>::new(hub.endpoint(), codec, Duration::from_millis(5));
    let mut drive = hub.endpoint();
    // A drive that tripped its watchdog and kept reporting: an estimate per millisecond, the error in every tenth heartbeat.
    for step in 0..100u32 {
        drive
            .send(&encode_estimates(0, step as f32 * 1e-3, 0.0))
            .unwrap();
        if step % 10 == 9 {
            drive
                .send(&encode_heartbeat(0, 0x2, AxisState::Idle))
                .unwrap();
        }
    }
    thread::sleep(Duration::from_millis(2));
    assert_eq!(sensor.read().unwrap_err().kind, "drive fault");
    let s = sensor
        .read()
        .expect("the faults of the queue were all taken by the first read");
    assert!(
        (s.values[0] - 0.099 * std::f64::consts::TAU).abs() < 1e-3,
        "position {}",
        s.values[0]
    );
}

/// The delay from a fault report to the loop seeing it, in reads and frames, behind a queue of old feedback (printed for the log).
#[test]
fn a_fault_report_behind_a_queue_is_returned_by_the_read_that_meets_it() {
    use quantum_control_core::can::odrive::{encode_estimates, encode_heartbeat, AxisState};
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, 1>::new(
        hub.endpoint(),
        ODrive::new([0]).unwrap(),
        Duration::from_millis(5),
    );
    let mut drive = hub.endpoint();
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

#[test]
fn the_sensor_counts_feedback_gaps_over_2_ms_by_arrival_stamp_and_keeps_the_latest() {
    let (mut sensor, _motor, mut drive, _hub) = rig();
    assert_eq!(sensor.feedback_gaps(), (0, None));
    send_all(&mut drive, None);
    sensor.read().unwrap();
    thread::sleep(Duration::from_millis(6));
    send_all(&mut drive, None);
    sensor.read().unwrap();
    let (count, latest) = sensor.feedback_gaps();
    let (gap, ended) = latest.expect("a 6 ms gap was logged");
    assert_eq!(count, N as u32, "one gap per joint");
    assert!(gap >= Duration::from_millis(6) && ended <= Instant::now());
}

/// A bus of three drives answering 2 frames each per period (6 frames per 1 ms cycle), read by a sensor of the first joint on a 4-frame budget: its queue must not grow.
#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn the_read_queue_stays_bounded_while_the_bus_carries_more_frames_per_cycle_than_the_budget() {
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, 1>::new(hub.endpoint(), GenericV1, Duration::from_millis(5));
    let alive = Arc::new(AtomicBool::new(true));
    let feeder = thread::spawn({
        let (mut bus, alive) = (hub.endpoint(), alive.clone());
        move || {
            while alive.load(Ordering::SeqCst) {
                for _ in 0..2 {
                    send_all(&mut bus, None);
                }
                thread::sleep(Duration::from_millis(1));
            }
        }
    });
    let mut worst = Duration::ZERO;
    for cycle in 0..800 {
        thread::sleep(Duration::from_millis(1));
        sensor.read().unwrap();
        if cycle >= 5 {
            let at = sensor.frame_at().expect("feedback");
            worst = worst.max(Instant::now().saturating_duration_since(at));
        }
    }
    alive.store(false, Ordering::SeqCst);
    feeder.join().unwrap();
    // Growth at 2 frames a cycle would be 1000+ frames (the bus queue's cap) by now, about 170 ms behind.
    assert!(
        worst < Duration::from_millis(20),
        "the newest frame read was {worst:?} old"
    );
}
