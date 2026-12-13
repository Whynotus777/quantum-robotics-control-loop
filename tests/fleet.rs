//! Multi-axis behaviour on one bus or several (budget refusal, automatic bus assignment, cross-bus e-stop, measured against computed load, fault containment per policy, e-stop coordination), so scaling from one joint to a whole arm, drone or base is checked by tests instead of assumed.

use std::time::{Duration, Instant};

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::{CanMotor, CanSensor, FaultPolicy, JointFaults};
use quantum_control_core::can::fleet::{quantile, Fault, FleetRun, Isolation};
use quantum_control_core::can::shard::ShardError;
use quantum_control_core::can::simrun;

/// The wall-clock fleet scenarios on simulated time, so their results do not depend on host load.
fn run<const N: usize>(cfg: RigConfig<N>, sim_seconds: f64) -> Result<FleetRun<N>, ShardError> {
    simrun::run(cfg, sim_seconds, 1).map(|f| f.run)
}

fn isolation<const N: usize>(
    cfg: RigConfig<N>,
    fault: Fault,
    label: &'static str,
    trials: usize,
) -> Result<Isolation, ShardError> {
    simrun::isolation(cfg, fault, label, trials, 1)
}
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::odrive::{
    decode_host, encode_estimates, encode_heartbeat, AxisState, HostMsg, ESTOP_REQUESTED,
};
use quantum_control_core::can::scenarios::RigConfig;
use quantum_control_core::can::CommandBus;
use quantum_control_core::can::{FrameBus, ODrive};
use quantum_control_core::traits::{MotorOutput, SensorInput};

#[test]
fn twelve_axes_at_500_hz_do_not_fit_one_megabit_and_the_error_says_what_does() {
    let err = run(RigConfig::<12>::default(), 1.0)
        .err()
        .expect("12 axes at 500 Hz exceed 70 % of 1 Mbit/s");
    assert!(
        (err.source.load.utilisation - 0.748).abs() < 0.002,
        "{}",
        err.source.load.utilisation
    );
    assert_eq!(err.source.max_axes, 11);
    assert!(
        err.to_string()
            .contains("74.8 % of a 1000 kbit/s bus; the limit is 70 %"),
        "{err}"
    );
    let fits = RigConfig::<12> {
        loop_hz: err.source.max_command_hz.floor(),
        ..Default::default()
    };
    assert!(run(fits, 0.2).is_ok(), "the suggested rate fits");
}

#[test]
fn the_same_axes_need_a_slower_loop_on_a_slower_bus() {
    let half_rate = BusBudget::new(500_000, 0.7);
    assert!(run(
        RigConfig::<2> {
            budget: half_rate,
            ..Default::default()
        },
        0.2
    )
    .is_ok());
    assert!(run(
        RigConfig::<6> {
            budget: half_rate,
            ..Default::default()
        },
        0.2
    )
    .is_err());
}

#[test]
fn measured_bus_load_tracks_the_computed_worst_case_from_below() {
    let run = run(
        RigConfig::<6> {
            meter: true,
            ..Default::default()
        },
        2.0,
    )
    .expect("6 axes fit");
    let measured = run.measured[0];
    assert!(
        measured.bits_per_s <= run.computed_worst_bps,
        "{measured:?} vs {}",
        run.computed_worst_bps
    );
    assert!(
        measured.bits_per_s >= 0.75 * run.computed_worst_bps,
        "stuffing only trims a quarter at most: {measured:?}"
    );
    let frames_off = (measured.frames_per_s / run.expected_frames_per_s - 1.0).abs();
    assert!(
        frames_off < 0.05,
        "{:.0} vs {:.0} frames/s",
        measured.frames_per_s,
        run.expected_frames_per_s
    );
}

#[test]
fn all_axes_policy_stops_every_axis_together() {
    let run = isolation(RigConfig::<6>::default(), Fault::AxisError, "all axes", 3).expect("fits");
    assert_eq!((run.stopped, run.loop_estops), ((6, 6), 3));
    assert!(
        run.skews.iter().all(|s| *s < Duration::from_millis(5)),
        "{:?}",
        run.skews
    );
}

#[test]
fn group_policy_stops_only_the_faulted_group_and_the_loop_keeps_running() {
    let policy = FaultPolicy::AxisGroups([0, 0, 0, 1, 1, 1]);
    let run = isolation(
        RigConfig::<6> {
            policy,
            ..Default::default()
        },
        Fault::AxisError,
        "fault's half",
        3,
    )
    .expect("fits");
    assert_eq!((run.stopped, run.loop_estops), ((3, 3), 0));
}

/// Three drives on a bus, groups {0, 1} and {2}, joint 0 reporting a fault.
fn faulted_bench(
    policy: FaultPolicy<3>,
) -> (
    CanSensor<impl FrameBus, ODrive<3>, 3>,
    CanMotor<impl CommandBus, ODrive<3>, 3>,
    impl FrameBus,
    ODrive<3>,
) {
    let hub = MemHub::new();
    let (codec, faults) = (ODrive::new([1, 2, 3]).unwrap(), JointFaults::default());
    let sensor = CanSensor::new(hub.endpoint(), codec, Duration::from_millis(5))
        .with_fault_policy(policy, faults.clone());
    let motor = CanMotor::new(hub.endpoint(), codec).with_faults(faults);
    let mut drives = hub.endpoint();
    for node in 1..=3 {
        drives.send(&encode_estimates(node, 0.0, 0.0)).unwrap();
    }
    drives
        .send(&encode_heartbeat(1, ESTOP_REQUESTED, AxisState::Idle))
        .unwrap();
    (sensor, motor, drives, codec)
}

#[test]
fn a_fault_fails_the_read_under_all_axes_and_is_contained_under_groups() {
    let (mut sensor, ..) = faulted_bench(FaultPolicy::AllAxes);
    assert_eq!(sensor.read().unwrap_err().kind, "drive fault");

    let (mut sensor, _, mut drives, _) = faulted_bench(FaultPolicy::AxisGroups([0, 0, 1]));
    let first = sensor
        .read()
        .expect("a contained fault is not a read error");
    drives.send(&encode_estimates(3, 0.1, 0.0)).unwrap();
    let second = sensor
        .read()
        .expect("the healthy group alone completes a sample");
    assert!(
        second.sequence > first.sequence,
        "samples keep coming from the healthy axis"
    );
}

#[test]
fn an_isolated_group_gets_one_estop_each_and_no_torque_while_the_rest_keep_their_commands() {
    let (mut sensor, mut motor, mut drives, _) = faulted_bench(FaultPolicy::AxisGroups([0, 0, 1]));
    sensor.read().unwrap();
    fn seen<B: CommandBus>(
        motor: &mut CanMotor<B, ODrive<3>, 3>,
        drives: &mut impl FrameBus,
    ) -> Vec<(u8, bool)> {
        motor.write(&[0.1, 0.2, 0.3]).unwrap();
        let mut msgs = Vec::new();
        while let Some(frame) = drives.recv(Duration::ZERO).unwrap() {
            msgs.extend(
                decode_host(&frame).map(|(node, msg)| (node, matches!(msg, HostMsg::Estop))),
            );
        }
        msgs.sort();
        msgs
    }
    assert_eq!(
        seen(&mut motor, &mut drives),
        [(1, true), (2, true), (3, false)]
    );
    assert_eq!(
        seen(&mut motor, &mut drives),
        [(3, false)],
        "stopped axes are not told twice"
    );
}

fn fast<const N: usize>(loop_hz: f64) -> RigConfig<N> {
    RigConfig {
        loop_hz,
        detection: Detection::FAST,
        ..Default::default()
    }
}

#[test]
fn fast_detection_costs_bus_time_and_the_budget_still_refuses_what_no_longer_fits() {
    let (default, fast6) = (
        run(RigConfig::<6>::default(), 0.2).unwrap(),
        run(fast::<6>(500.0), 0.2).unwrap(),
    );
    assert!(
        fast6.computed_utilisation > default.computed_utilisation + 0.15,
        "{:.3} vs {:.3}",
        fast6.computed_utilisation,
        default.computed_utilisation
    );
    let err = run(fast::<12>(160.0), 0.2)
        .err()
        .expect("12 axes with 6 ms heartbeats exceed 70 %");
    assert!(
        err.to_string().contains("kbit/s bus; the limit is 70 %"),
        "{err}"
    );
    assert!(run(
        RigConfig::<12> {
            detection: Detection {
                heartbeat_period: Duration::from_millis(10),
                ..Detection::FAST
            },
            ..fast(160.0)
        },
        0.2
    )
    .is_ok());
}

#[test]
fn fast_detection_does_not_trip_a_healthy_bus() {
    // A descheduled drive thread on a shared host can trip one run (measured in the README); a detector that trips a healthy bus does so every time.
    let mut attempts = (0..3).map(|_| run(fast::<6>(500.0), 2.0).expect("fits"));
    let healthy = attempts.any(|r| r.report.estop_reason.is_none());
    assert!(healthy, "three healthy runs in a row tripped");
}

#[test]
fn every_fault_class_is_seen_inside_its_bound_and_contained_per_policy() {
    let groups = FaultPolicy::AxisGroups([0, 0, 0, 1, 1, 1]);
    for fault in [Fault::AxisError, Fault::EstimatesLost, Fault::HeartbeatLost] {
        let all = isolation(fast::<6>(500.0), fault, "all axes", 3).expect("fits");
        assert_eq!((all.stopped, all.loop_estops), ((6, 6), 3), "{all}");
        let half = isolation(
            RigConfig {
                policy: groups,
                ..fast::<6>(500.0)
            },
            fault,
            "fault's half",
            3,
        )
        .expect("fits");
        assert_eq!((half.stopped, half.loop_estops), ((3, 3), 0), "{half}");
        for run in [&all, &half] {
            assert!(quantile(&run.latencies, 0.5) < run.bound, "{run}");
        }
    }
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn silent_feedback_is_a_fault_of_that_joint_under_the_policy() {
    let silent = |policy| {
        let hub = MemHub::new();
        let (codec, faults) = (ODrive::new([1, 2, 3]).unwrap(), JointFaults::default());
        let mut sensor = CanSensor::new(hub.endpoint(), codec, Duration::from_millis(2))
            .with_feedback_timeout(Duration::from_millis(20))
            .with_fault_policy(policy, faults.clone());
        let mut drives = hub.endpoint();
        (1..=3).for_each(|n| drives.send(&encode_estimates(n, 0.0, 0.0)).unwrap());
        sensor.read().expect("everyone reported");
        // Joint 3 keeps reporting while the others fall silent, with the loop reading all along.
        let mut last = Ok(0);
        for _ in 0..25 {
            drives.send(&encode_estimates(3, 0.0, 0.0)).unwrap();
            std::thread::sleep(Duration::from_millis(2));
            last = sensor.read().map(|s| s.sequence);
        }
        (last, faults.mask())
    };
    assert_eq!(
        silent(FaultPolicy::AllAxes).0.unwrap_err().kind,
        "feedback lost"
    );
    let (sample, isolated) = silent(FaultPolicy::AxisGroups([0, 0, 1]));
    assert!(
        sample.is_ok(),
        "the healthy group alone still yields samples"
    );
    assert_eq!(isolated, 0b011);
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_stalled_loop_is_not_blamed_on_the_drives() {
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, 1>::new(
        hub.endpoint(),
        ODrive::new([1]).unwrap(),
        Duration::from_millis(2),
    )
    .with_feedback_timeout(Duration::from_millis(20));
    let mut drive = hub.endpoint();
    drive.send(&encode_estimates(1, 0.0, 0.0)).unwrap();
    sensor.read().expect("reported");
    // The host stops reading for longer than the timeout, then resumes before the drive's next frame arrives.
    std::thread::sleep(Duration::from_millis(60));
    sensor
        .read()
        .expect("silence is only judged while the host is listening");
}

fn sharded<const N: usize>(buses: usize) -> RigConfig<N> {
    RigConfig {
        buses,
        ..fast(500.0)
    }
}

#[test]
fn twenty_four_axes_need_four_buses_and_the_refusal_says_so() {
    for buses in [1, 2, 3] {
        let err = run(sharded::<24>(buses), 0.2)
            .err()
            .expect("more than 7 axes per bus");
        assert_eq!(err.min_buses, Some(4), "{err}");
    }
    let run = run(sharded::<24>(4), 1.0).expect("6 axes per bus fit");
    assert_eq!(run.report.estop_reason, None, "{run}");
    assert_eq!(run.per_bus.iter().map(|b| b.0).collect::<Vec<_>>(), [6; 4]);
}

#[test]
fn every_bus_carries_its_computed_share_and_no_more() {
    let run = run(
        RigConfig {
            meter: true,
            ..sharded::<12>(2)
        },
        1.0,
    )
    .expect("6 axes per bus fit");
    assert_eq!((run.per_bus.len(), run.measured.len()), (2, 2));
    for (bus, m) in run.measured.iter().enumerate() {
        let computed = run.per_bus[bus].1.worst_bps;
        assert!(
            m.bits_per_s < computed && m.bits_per_s > 0.5 * computed,
            "bus {bus}: measured {:.0} of {computed:.0} bit/s",
            m.bits_per_s
        );
    }
}

#[test]
fn an_estop_reaches_every_axis_on_every_bus_and_a_group_fault_stays_on_its_bus() {
    let all = isolation(sharded::<12>(2), Fault::AxisError, "all axes", 3).expect("fits");
    assert_eq!((all.stopped, all.loop_estops), ((12, 12), 3), "{all}");
    assert_eq!(
        all.bus_skews.len(),
        3,
        "both buses saw an Estop in every trial"
    );
    let by_bus = RigConfig {
        policy: FaultPolicy::AxisGroups(std::array::from_fn(|i| u8::from(i >= 6))),
        ..sharded::<12>(2)
    };
    let one = isolation(by_bus, Fault::AxisError, "bus 0 group", 3).expect("fits");
    assert_eq!((one.stopped, one.loop_estops), ((6, 6), 0), "{one}");
    assert!(one.bus_skews.is_empty(), "{one}");
}

#[test]
fn a_sharded_sensor_and_motor_use_each_joints_own_bus() {
    let hub = MemHub::new();
    let codec = ODrive::new([1, 2, 3]).unwrap();
    let mut sensor = CanSensor::<_, _, 3>::sharded(
        vec![hub.endpoint_on(0), hub.endpoint_on(1)],
        codec,
        Duration::from_millis(20),
    );
    let mut motor = CanMotor::<_, _, 3>::sharded(
        vec![hub.endpoint_on(0), hub.endpoint_on(1)],
        [0, 0, 1],
        codec,
    );
    let (mut drives0, mut drives1) = (hub.endpoint_on(0), hub.endpoint_on(1));
    drives0.send(&encode_estimates(1, 0.0, 0.0)).unwrap();
    drives0.send(&encode_estimates(2, 0.0, 0.0)).unwrap();
    drives1.send(&encode_estimates(3, 0.0, 0.0)).unwrap();
    sensor.read().expect("feedback from both buses");
    motor.write(&[0.1, 0.2, 0.3]).unwrap();
    let nodes_on = |bus: &mut quantum_control_core::can::mem::MemBus| {
        std::iter::from_fn(|| bus.recv(Duration::ZERO).unwrap())
            .filter_map(|f| decode_host(&f).map(|(node, _)| node))
            .collect::<Vec<_>>()
    };
    assert_eq!(nodes_on(&mut drives0), [1, 2]);
    assert_eq!(nodes_on(&mut drives1), [3]);
    motor.emergency_stop().unwrap();
    assert_eq!(
        (nodes_on(&mut drives0), nodes_on(&mut drives1)),
        (vec![1, 2], vec![3])
    );
}

#[test]
fn a_backlog_on_one_bus_does_not_hide_the_feedback_of_another() {
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, 3>::sharded(
        vec![hub.endpoint_on(0), hub.endpoint_on(1)],
        ODrive::new([1, 2, 3]).unwrap(),
        Duration::from_millis(20),
    );
    let (mut drives0, mut drives1) = (hub.endpoint_on(0), hub.endpoint_on(1));
    drives1.send(&encode_estimates(2, 0.0, 0.0)).unwrap();
    drives1.send(&encode_estimates(3, 0.0, 0.0)).unwrap();
    // Far more than one read absorbs, sent after the other bus's frames.
    (0..50).for_each(|_| drives0.send(&encode_estimates(1, 0.0, 0.0)).unwrap());
    sensor
        .read()
        .expect("frames are taken in the order they were sent");
}

/// A sensor whose drive reported once and then went silent for good, with a 20 ms feedback window.
fn dead_drive_sensor() -> CanSensor<MemBus, ODrive<1>, 1> {
    let hub = MemHub::new();
    let mut sensor = CanSensor::<_, _, 1>::new(
        hub.endpoint(),
        ODrive::new([1]).unwrap(),
        Duration::from_millis(1),
    )
    .with_feedback_timeout(Duration::from_millis(20));
    hub.endpoint().send(&encode_estimates(1, 0.0, 0.0)).unwrap();
    sensor.read().expect("reported");
    sensor
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_dead_drive_still_trips_one_window_after_a_forgiven_stall() {
    let mut sensor = dead_drive_sensor();
    std::thread::sleep(Duration::from_millis(60));
    sensor.read().expect("the stall is forgiven once");
    let resumed = Instant::now();
    while sensor.read().is_ok() {
        assert!(
            resumed.elapsed() < Duration::from_millis(200),
            "never tripped"
        );
    }
    let after = resumed.elapsed();
    assert!(
        after >= Duration::from_millis(15),
        "tripped early: {after:?}"
    );
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_loop_that_keeps_stalling_cannot_hide_a_dead_drive() {
    let mut sensor = dead_drive_sensor();
    // Every gap is over the window, so each read asks for a restart of the silence clocks; only the first is granted.
    let tripped = (0..4).any(|_| {
        std::thread::sleep(Duration::from_millis(25));
        sensor.read().is_err()
    });
    assert!(
        tripped,
        "four stalled reads (100 ms) of a 20 ms window never tripped"
    );
}
