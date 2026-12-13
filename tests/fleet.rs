//! Multi-axis behaviour on one bus (budget refusal, measured against computed load, fault containment per policy, e-stop coordination), so scaling from one joint to a whole arm, drone or base is checked by tests instead of assumed.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::{CanMotor, CanSensor, FaultPolicy, JointFaults};
use quantum_control_core::can::fleet::{isolation, quantile, run, Fault};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::odrive::{
    decode_host, encode_estimates, encode_heartbeat, AxisState, HostMsg, ESTOP_REQUESTED,
};
use quantum_control_core::can::scenarios::RigConfig;
use quantum_control_core::can::{FrameBus, ODrive};
use quantum_control_core::traits::{MotorOutput, SensorInput};

#[test]
fn twelve_axes_at_500_hz_do_not_fit_one_megabit_and_the_error_says_what_does() {
    let err = run(RigConfig::<12>::default(), 1.0)
        .err()
        .expect("12 axes at 500 Hz exceed 70 % of 1 Mbit/s");
    assert!(
        (err.load.utilisation - 0.748).abs() < 0.002,
        "{}",
        err.load.utilisation
    );
    assert_eq!(err.max_axes, 11);
    assert!(
        err.to_string()
            .contains("74.8 % of a 1000 kbit/s bus; the limit is 70 %"),
        "{err}"
    );
    let fits = RigConfig::<12> {
        loop_hz: err.max_command_hz.floor(),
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
    let measured = run.measured.expect("metered");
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
    CanMotor<impl FrameBus, ODrive<3>, 3>,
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
    let mut seen = |motor: &mut CanMotor<_, ODrive<3>, 3>| {
        motor.write(&[0.1, 0.2, 0.3]).unwrap();
        let mut msgs = Vec::new();
        while let Some(frame) = drives.recv(Duration::ZERO).unwrap() {
            msgs.extend(
                decode_host(&frame).map(|(node, msg)| (node, matches!(msg, HostMsg::Estop))),
            );
        }
        msgs.sort();
        msgs
    };
    assert_eq!(seen(&mut motor), [(1, true), (2, true), (3, false)]);
    assert_eq!(
        seen(&mut motor),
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
    let run = run(fast::<6>(500.0), 2.0).expect("fits");
    assert_eq!(run.report.estop_reason, None, "{run}");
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
