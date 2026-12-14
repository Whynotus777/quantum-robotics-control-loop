//! The synchronised trapezoid and jerk-limited S-curve move planner, and its setpoints streamed through the 1 kHz loop's watchdog: joints with different distances and limits leave and arrive together at the shortest duration the tightest joint allows, never exceed a joint's velocity, acceleration or position limit, and bad requests are refused before anything moves.

#![allow(clippy::needless_range_loop)]

use std::time::Duration;

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::safety::EstopReason;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::trajectory::{JointLimits, Plan, PlanError, Quantity};
use quantum_control_core::{run_loop_with, LoopConfig, SafetyConfig, StopFlag, Watchdog};

const fn limits(velocity_rad_s: f64, accel_rad_s2: f64) -> JointLimits {
    JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s,
        accel_rad_s2,
        jerk_rad_s3: 0.0,
    }
}

/// A fast shoulder, a slow wrist and a joint with a tight acceleration limit.
const LIMITS: [JointLimits; 3] = [limits(2.0, 8.0), limits(0.5, 4.0), limits(2.0, 1.0)];
const START: [f64; 3] = [0.0, 0.5, -1.0];
const TARGET: [f64; 3] = [1.5, -0.7, 1.2];

fn plan() -> Plan<3> {
    Plan::trapezoid(&LIMITS, START, TARGET).unwrap()
}

#[test]
fn the_duration_is_the_shortest_one_every_joints_speed_and_acceleration_limits_allow() {
    // Joint 1 (1.2 rad at 0.5 rad/s) fixes the ramp at T - 2.4 s; joint 2 (2.2 rad at 1 rad/s^2) then needs (T - 2.4) * 2.4 >= 2.2, so T = 2.4 + 2.2 / 2.4. Each joint alone would take less (joint 0: 1 s, joint 1: 2.525 s, joint 2: 2 sqrt(2.2) = 2.966 s).
    let expected = 2.4 + 2.2 / 2.4;
    let got = plan().duration_s();
    assert!((got - expected).abs() < 1e-9, "{got} against {expected}");
}

#[test]
fn every_joint_covers_the_same_share_of_its_distance_at_every_instant_and_arrives_at_rest() {
    let (plan, mut cursor) = (plan(), 0);
    let total = plan.duration_s();
    let mut t = 0.0;
    while t <= total {
        let r = plan.sample(t, &mut cursor);
        let shares: Vec<f64> = (0..3)
            .map(|j| (r.position[j] - START[j]) / (TARGET[j] - START[j]))
            .collect();
        assert!(
            shares.iter().all(|s| (s - shares[0]).abs() < 1e-9),
            "t {t}: {shares:?}"
        );
        t += 0.001;
    }
    let end = plan.sample(total + 1.0, &mut cursor);
    for j in 0..3 {
        assert!((end.position[j] - TARGET[j]).abs() < 1e-9, "joint {j}");
        assert!(end.velocity[j].abs() < 1e-9 && end.accel[j].abs() < 1e-9);
    }
    let start = plan.sample(0.0, &mut 0);
    assert!(start.velocity.iter().all(|v| v.abs() < 1e-12));
}

#[test]
fn no_joint_exceeds_its_velocity_acceleration_or_position_limit_and_position_is_continuous() {
    let (plan, mut cursor) = (plan(), 0);
    let mut last = START;
    let mut peak = ([0.0_f64; 3], [0.0_f64; 3]);
    let mut t = 0.0;
    while t <= plan.duration_s() + 0.01 {
        let r = plan.sample(t, &mut cursor);
        for j in 0..3 {
            peak.0[j] = peak.0[j].max(r.velocity[j].abs());
            peak.1[j] = peak.1[j].max(r.accel[j].abs());
            assert!((-3.0..=3.0).contains(&r.position[j]));
            // 1 ms at the fastest joint speed (2 rad/s) is 2 mrad.
            assert!((r.position[j] - last[j]).abs() < 0.0021, "t {t} joint {j}");
        }
        last = r.position;
        t += 0.001;
    }
    for j in 0..3 {
        assert!(
            peak.0[j] <= LIMITS[j].velocity_rad_s + 1e-9,
            "joint {j} speed {:?}",
            peak.0
        );
        assert!(
            peak.1[j] <= LIMITS[j].accel_rad_s2 + 1e-9,
            "joint {j} accel {:?}",
            peak.1
        );
    }
    // The bottleneck joints actually use their limit (the plan is not slower than it must be).
    assert!(
        (peak.0[1] - 0.5).abs() < 1e-6 && (peak.1[2] - 1.0).abs() < 1e-6,
        "{peak:?}"
    );
}

#[test]
fn a_move_in_the_negative_direction_mirrors_the_positive_one() {
    let up = Plan::trapezoid(&LIMITS, [0.0; 3], [1.0, 0.4, 0.8]).unwrap();
    let down = Plan::trapezoid(&LIMITS, [0.0; 3], [-1.0, -0.4, -0.8]).unwrap();
    assert!((up.duration_s() - down.duration_s()).abs() < 1e-12);
    let (a, b) = (up.sample(0.7, &mut 0), down.sample(0.7, &mut 0));
    assert!((0..3).all(|j| (a.position[j] + b.position[j]).abs() < 1e-12));
}

#[test]
fn bad_requests_are_refused_with_the_joint_named() {
    assert_eq!(
        Plan::trapezoid(&LIMITS, START, [0.0, 3.5, 0.0]).unwrap_err(),
        PlanError::Exceeds {
            joint: 1,
            waypoint: 0,
            quantity: Quantity::Position,
            peak: 3.5,
            limit: 3.0
        }
    );
    assert_eq!(
        Plan::trapezoid(&LIMITS, [0.0, 0.0, 3.2], TARGET).unwrap_err(),
        PlanError::Start { joint: 2 }
    );
    assert_eq!(
        Plan::trapezoid(&LIMITS, START, START).unwrap_err(),
        PlanError::NoMotion
    );
    assert!(Plan::trapezoid(&LIMITS, START, [f64::NAN, 0.0, 0.0]).is_err());
}

/// The target goes straight to the drive as a position setpoint, except that call 'slow' takes 'delay' of loop time.
struct Pass {
    clock: VirtualClock,
    calls: u64,
    slow: u64,
    delay: Duration,
}

impl Controller<3> for Pass {
    fn step(&mut self, _: &[f64; 3], _: &[f64; 3], target: &[f64; 3], _: f64) -> [f64; 3] {
        self.calls += 1;
        if self.calls == self.slow {
            self.clock.advance(self.delay);
        }
        *target
    }
}

/// Drives that sit at the start and report a fresh sample every read.
struct Still(VirtualClock, u64);

impl SensorInput<3> for Still {
    fn read(&mut self) -> Result<Sample<3>, IoError> {
        self.1 += 1;
        Ok(Sample {
            values: START,
            velocities: [0.0; 3],
            captured_at: self.0.now(),
            sequence: self.1,
            torques: [0.0; 3],
        })
    }
}

#[derive(Default)]
struct Written {
    commands: Vec<[f64; 3]>,
    stopped_after: Option<usize>,
}

impl MotorOutput<3> for Written {
    fn write(&mut self, c: &[f64; 3]) -> Result<(), IoError> {
        self.commands.push(*c);
        Ok(())
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.stopped_after.get_or_insert(self.commands.len());
        Ok(())
    }
}

fn stream(delay: Duration) -> (Option<EstopReason>, Written) {
    let (plan, mut cursor, clock) = (plan(), 0, VirtualClock::new());
    let mut motor = Written::default();
    let config = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_millis(4000),
        run_after_estop: false,
        ..Default::default()
    };
    let (report, ..) = run_loop_with(
        &clock,
        &config,
        &mut Still(clock.clone(), 0),
        &mut motor,
        &mut Pass {
            clock: clock.clone(),
            calls: 0,
            slow: 500,
            delay,
        },
        &mut Watchdog::new(SafetyConfig::default()),
        &mut |t: Duration| plan.sample(t.as_secs_f64(), &mut cursor).position,
        &StopFlag::new(),
    );
    (report.estop_reason, motor)
}

#[test]
fn streamed_at_1_khz_the_setpoints_are_the_plan_and_a_deadline_miss_stops_the_move_failing_closed()
{
    let (reason, run) = stream(Duration::ZERO);
    let written = &run.commands;
    assert_eq!((reason, run.stopped_after), (None, None));
    assert!(
        (0..3).all(|j| written[1000][j] != START[j]),
        "mid-move it commands motion"
    );
    assert!((0..3).all(|j| (written[3999][j] - TARGET[j]).abs() < 1e-6));

    // A 20 ms stall at 500 ms is far past the five consecutive late cycles the watchdog tolerates: the drives get an emergency stop, nothing is written after it, and the move is left unfinished.
    let (reason, run) = stream(Duration::from_millis(20));
    assert_eq!(reason, Some(EstopReason::DeadlineMisses));
    let stopped = run.stopped_after.expect("emergency stop sent");
    assert!(
        (500..530).contains(&stopped),
        "stopped after {stopped} writes"
    );
    assert_eq!(
        run.commands.len(),
        stopped,
        "nothing is written after the stop"
    );
}

const fn jerked(l: JointLimits, jerk_rad_s3: f64) -> JointLimits {
    JointLimits { jerk_rad_s3, ..l }
}

/// The three-axis move with a jerk limit on every joint (the slow, tight-acceleration joint has the tightest).
fn s_curve() -> Plan<3> {
    let limits = [
        jerked(LIMITS[0], 30.0),
        jerked(LIMITS[1], 12.0),
        jerked(LIMITS[2], 4.0),
    ];
    Plan::trapezoid(&limits, START, TARGET).unwrap()
}

/// One moving joint among resting ones, so the duration has a closed form to check against.
fn single(distance: f64, velocity: f64, accel: f64, jerk: f64) -> Plan<3> {
    let l = jerked(limits(velocity, accel), jerk);
    Plan::trapezoid(&[l; 3], [0.0; 3], [distance, 0.0, 0.0]).unwrap()
}

#[test]
fn a_jerk_limit_that_is_unset_changes_nothing() {
    let unset = [0.0, f64::INFINITY].map(|jerk| {
        let l = LIMITS.map(|l| jerked(l, jerk));
        Plan::trapezoid(&l, START, TARGET).unwrap()
    });
    let base = plan();
    for p in &unset {
        assert!((p.duration_s() - base.duration_s()).abs() < 1e-12);
        let (a, b) = (p.sample(1.3, &mut 0), base.sample(1.3, &mut 0));
        assert!((0..3).all(|j| a.position[j] == b.position[j] && a.accel[j] == b.accel[j]));
    }
}

#[test]
fn the_s_curve_duration_matches_the_closed_form_in_each_regime() {
    // Cruise: ramps of 0.75 s (a/j = 0.25 s jerk phases, 0.25 s flat) cover 0.75 rad of 2, the other 1.25 rad at 1 rad/s.
    assert!((single(2.0, 1.0, 2.0, 8.0).duration_s() - 2.75).abs() < 1e-9);
    // No cruise, acceleration reached: peak speed v solves v (v / a + a / j) = d.
    let v = 0.5 * 2.0 * (-0.25 + (0.0625_f64 + 4.0 * 0.5 / 2.0).sqrt());
    let t = 2.0 * (v / 2.0 + 0.25);
    assert!((single(0.5, 1.0, 2.0, 8.0).duration_s() - t).abs() < 1e-9);
    // Jerk-limited triangle: the acceleration cap is never reached, v^(3/2) = d sqrt(j) / 2.
    let v = (0.1_f64 * 0.1 * 1.0 / 4.0).cbrt();
    assert!((single(0.1, 1.0, 2.0, 1.0).duration_s() - 4.0 * (v / 1.0).sqrt()).abs() < 1e-9);
    // Smoother takes longer: the S-curve is never faster than the trapezoid.
    assert!(single(2.0, 1.0, 2.0, 8.0).duration_s() > single(2.0, 1.0, 2.0, 0.0).duration_s());
    assert!(s_curve().duration_s() > plan().duration_s());
}

#[test]
fn the_s_curve_keeps_every_joint_in_sync_and_inside_every_limit_including_jerk() {
    let (plan, mut cursor) = (s_curve(), 0);
    let total = plan.duration_s();
    let limits = [30.0, 12.0, 4.0];
    let dt = 1e-4;
    let (mut t, mut last) = (0.0, plan.sample(0.0, &mut 0));
    while t <= total + 0.01 {
        let r = plan.sample(t, &mut cursor);
        let shares: Vec<f64> = (0..3)
            .map(|j| (r.position[j] - START[j]) / (TARGET[j] - START[j]))
            .collect();
        if t <= total {
            assert!(shares.iter().all(|s| (s - shares[0]).abs() < 1e-9), "t {t}");
        }
        for j in 0..3 {
            assert!(
                r.velocity[j].abs() <= LIMITS[j].velocity_rad_s + 1e-9,
                "speed {j} at {t}"
            );
            assert!(
                r.accel[j].abs() <= LIMITS[j].accel_rad_s2 + 1e-9,
                "accel {j} at {t}"
            );
            assert!((-3.0..=3.0).contains(&r.position[j]));
            // Acceleration is continuous and ramps no faster than the jerk limit (a step would show as a jump here).
            let jerk = (r.accel[j] - last.accel[j]).abs() / dt;
            assert!(jerk <= limits[j] * (1.0 + 1e-6), "jerk {j} at {t}: {jerk}");
        }
        last = r;
        t += dt;
    }
    let end = plan.sample(total, &mut cursor);
    for j in 0..3 {
        assert!((end.position[j] - TARGET[j]).abs() < 1e-9, "joint {j}");
        assert!(end.velocity[j].abs() < 1e-9 && end.accel[j].abs() < 1e-9);
    }
    // The tightest joint really uses its jerk limit (the plan is not slower than it must be).
    let mut cursor = 0;
    let peak = (0..=(total * 1e4) as usize)
        .map(|k| {
            let (a, b) = (
                plan.sample(k as f64 * 1e-4, &mut cursor),
                plan.sample(k as f64 * 1e-4 + 1e-4, &mut cursor),
            );
            (b.accel[2] - a.accel[2]).abs() / 1e-4
        })
        .fold(0.0_f64, f64::max);
    assert!((peak - 4.0).abs() < 0.05, "{peak}");
}

#[test]
fn a_joint_with_no_usable_speed_or_acceleration_limit_is_refused_only_if_it_moves() {
    let mut l = LIMITS;
    l[1] = limits(0.0, 4.0);
    assert!(matches!(
        Plan::trapezoid(&l, START, TARGET).unwrap_err(),
        PlanError::Exceeds {
            joint: 1,
            quantity: Quantity::Velocity,
            ..
        }
    ));
    let still = [TARGET[0], START[1], TARGET[2]];
    assert!(Plan::trapezoid(&l, START, still).is_ok());
}
