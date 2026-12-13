//! The trajectory follower on the stepped bus: plans past a joint's position, velocity, acceleration or jerk limit are refused with a typed error before any motion, joints with different distances arrive at each waypoint together, a disturbance that pulls one joint off its path logs the tracking error and trips the coordinated safe stop, and a CiA 402 axis and an ODrive axis follow one plan.

use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::driver::{FaultPolicy, JointFaults};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{
    CanMotor, CanSensor, ControlMode, FrameBus, JointCodec, ODrive, Observation,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{
    tap_silent, ObservedMotor, ObservedSensor, Shared, Tapped, Watch,
};
use quantum_control_core::sim::SimMotor;
use quantum_control_core::supervisor::Limits;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::trajectory::{
    Follower, JointLimits, Plan, PlanError, Quantity, Tuning, Waypoint,
};

const MS: Duration = Duration::from_millis(1);
const UNITS: Units = Units::new(5.0);
const GUARD: Guard = Guard { consumer_ms: 50 };
const LIMITS: JointLimits = JointLimits {
    min_rad: -3.0,
    max_rad: 3.0,
    velocity_rad_s: 1.5,
    accel_rad_s2: 3.0,
    jerk_rad_s3: 40.0,
};
/// LIMITS with velocity, acceleration and jerk out of the way, so a test can tighten exactly one.
const LOOSE: JointLimits = JointLimits {
    velocity_rad_s: 100.0,
    accel_rad_s2: 100.0,
    jerk_rad_s3: 100.0,
    ..LIMITS
};
const TUNING: Tuning = Tuning {
    kp: 0.0,
    kd: 0.0,
    inertia_kg_m2: 0.02,
    breach_rad: 0.1,
};

/// 0.5 and -0.3 rad in 2 s, then 0.0 and 0.4 rad two seconds later: the joints travel different distances over the same time.
fn route() -> Vec<Waypoint<2>> {
    vec![
        Waypoint {
            t_s: 2.0,
            position: [0.5, -0.3],
        },
        Waypoint {
            t_s: 4.0,
            position: [0.0, 0.4],
        },
    ]
}

fn plan() -> Plan<2> {
    Plan::new(&[LIMITS; 2], [0.0; 2], &route()).unwrap()
}

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn exceeds(limits: JointLimits, wp: Waypoint<2>) -> PlanError {
    Plan::new(&[LIMITS, limits], [0.0; 2], &[wp]).unwrap_err()
}

#[test]
fn infeasible_plans_are_refused_with_the_joint_the_quantity_and_the_peak() {
    let slow = Waypoint {
        t_s: 1.0,
        position: [0.0, 1.0],
    };
    // 1 rad in 1 s peaks at 1.875 rad/s, 5.77 rad/s^2 and 60 rad/s^3.
    for (limits, quantity, peak) in [
        (
            JointLimits {
                velocity_rad_s: 1.0,
                ..LOOSE
            },
            Quantity::Velocity,
            1.875,
        ),
        (
            JointLimits {
                accel_rad_s2: 5.0,
                ..LOOSE
            },
            Quantity::Acceleration,
            5.773_502_7,
        ),
        (
            JointLimits {
                jerk_rad_s3: 50.0,
                ..LOOSE
            },
            Quantity::Jerk,
            60.0,
        ),
    ] {
        match exceeds(limits, slow) {
            PlanError::Exceeds {
                joint: 1,
                waypoint: 0,
                quantity: q,
                peak: p,
                ..
            } => {
                assert_eq!(q, quantity);
                assert!((p - peak).abs() < 1e-6, "{p}");
            }
            e => panic!("{e:?}"),
        }
    }
    assert!(matches!(
        exceeds(JointLimits { max_rad: 0.5, ..LIMITS }, slow),
        PlanError::Exceeds { joint: 1, quantity: Quantity::Position, limit, .. } if limit == 0.5
    ));
    let at = |t_s| Waypoint {
        t_s,
        position: [0.1, 0.1],
    };
    assert_eq!(
        Plan::new(&[LIMITS; 2], [0.0; 2], &[]).unwrap_err(),
        PlanError::Empty
    );
    assert_eq!(
        Plan::new(&[LIMITS; 2], [0.0; 2], &[at(1.0), at(1.0)]).unwrap_err(),
        PlanError::NotIncreasing { waypoint: 1 }
    );
    assert_eq!(
        Plan::new(&[LIMITS; 2], [9.0, 0.0], &[at(1.0)]).unwrap_err(),
        PlanError::Start { joint: 0 }
    );
    // A later segment is judged on its own distance: the second leg is the fast one.
    let err = Plan::new(
        &[LIMITS; 2],
        [0.0; 2],
        &[
            at(2.0),
            Waypoint {
                t_s: 2.5,
                position: [0.1, 1.0],
            },
        ],
    )
    .unwrap_err();
    assert!(
        matches!(
            err,
            PlanError::Exceeds {
                joint: 1,
                waypoint: 1,
                ..
            }
        ),
        "{err:?}"
    );
}

#[test]
fn the_reference_is_continuous_rests_at_each_waypoint_and_respects_the_limits() {
    let p = plan();
    let (mut cursor, mut last) = (0, [0.0f64; 2]);
    let mut peak = [0.0f64; 2];
    for k in 0..=4000 {
        let r = p.sample(f64::from(k) * 1e-3, &mut cursor);
        for j in 0..2 {
            assert!((r.position[j] - last[j]).abs() < 2e-3, "a step at {k}");
            peak[j] = peak[j].max(r.velocity[j].abs());
        }
        last = r.position;
        if k == 2000 || k == 4000 {
            assert!(
                r.velocity.iter().chain(&r.accel).all(|v| v.abs() < 1e-9),
                "at rest at {k}"
            );
        }
    }
    assert!(peak.iter().all(|v| *v <= LIMITS.velocity_rad_s));
    assert!(last
        .iter()
        .zip([0.0, 0.4])
        .all(|(a, b)| (a - b).abs() < 1e-9));
}

/// Everything one run leaves: the measured samples and the event log.
struct Trace {
    samples: Vec<Sample<2>>,
    lines: Vec<serde_json::Value>,
}

impl Trace {
    fn events(&self, name: &str) -> Vec<&serde_json::Value> {
        self.lines.iter().filter(|l| l["event"] == name).collect()
    }
}

/// Runs the follower for `cycles` 1 ms cycles: command, advance the bus, read.
fn follow<S: SensorInput<2>, M: MotorOutput<2>>(
    sensor: &mut S,
    motor: &mut M,
    follower: &mut Follower<2>,
    advance: &mut dyn FnMut(),
    cycles: usize,
    each: &mut dyn FnMut(usize),
) -> Vec<Sample<2>> {
    let mut last = loop {
        advance();
        if let Ok(s) = sensor.read() {
            break s;
        }
    };
    let mut samples = Vec::with_capacity(cycles);
    for k in 0..cycles {
        each(k);
        let _ = motor.write(&follower.step(&last));
        advance();
        if let Ok(s) = sensor.read() {
            last = s;
            samples.push(s);
        }
    }
    samples
}

fn parse(buffer: &Buffer) -> Vec<serde_json::Value> {
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    text.lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect()
}

fn limits() -> Limits<2> {
    Limits {
        decel_rad_s2: [3.0; 2],
        modes: [ControlMode::Position; 2],
        inertia_kg_m2: [0.02; 2],
        period_s: 1e-3,
    }
}

type Take = fn(&mut CanSensor<StepBus<2>, Cia402<2>, 2>, &mut [Observation; 64]) -> Tapped;

/// Two CiA 402 position joints following the route; 'each' runs before every command (a test's way to disturb the plant).
fn run_cia(cycles: usize, each: &mut dyn FnMut(usize, &Arc<Mutex<SimMotor<2>>>)) -> Trace {
    let drive = SimDrive::new(Box::new(SimCia402::new([1, 2], [UNITS; 2])));
    let plant = drive.plant();
    let world = StepWorld::<2>::with_drive(drive);
    let codec = Cia402::new([1, 2], [UNITS; 2], GUARD, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    for node in [1, 2] {
        configure(
            &mut setup,
            node,
            ControlMode::Position,
            &UNITS,
            GUARD,
            20 * MS,
        )
        .unwrap();
    }
    for joint in 0..2 {
        for f in codec.arm(joint, ControlMode::Position) {
            setup.send(&f).unwrap();
        }
    }
    drop(setup);
    let faults = JointFaults::default();
    let inner = CanSensor::new(world.endpoint(true), codec.clone(), MS)
        .with_fault_policy(FaultPolicy::AxisGroups([0, 1]), faults.clone())
        .with_feedback_timeout(30 * MS)
        .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::new(sink, Watch::default());
    let take: Take = |s, out| tap_silent(s, out, 15 * MS);
    let mut sensor = ObservedSensor::new(inner, shared.clone(), take);
    let mut motor = ObservedMotor::new(
        CanMotor::new(world.endpoint(false), codec)
            .with_modes([ControlMode::Position; 2])
            .with_faults(faults),
        shared.clone(),
    )
    .with_safe_stop(limits())
    .unwrap();
    let mut follower = Follower::new(plan(), [ControlMode::Position; 2], [TUNING; 2], shared, 50);
    let clock = world.clone();
    let samples = follow(
        &mut sensor,
        &mut motor,
        &mut follower,
        &mut || clock.sleep_until(clock.now() + MS, Duration::ZERO),
        cycles,
        &mut |k| each(k, &plant),
    );
    drop((sensor, motor, follower));
    logger.join().unwrap();
    Trace {
        samples,
        lines: parse(&buffer),
    }
}

#[test]
fn joints_with_different_distances_arrive_at_each_waypoint_together_and_log_their_tracking_error() {
    let t = run_cia(4300, &mut |_, _| {});
    for (cycle, goal) in [(2100, [0.5, -0.3]), (4200, [0.0, 0.4])] {
        let s = &t.samples[cycle];
        for (j, g) in goal.iter().enumerate() {
            assert!(
                (s.values[j] - g).abs() < 0.02,
                "joint {j} at {cycle}: {}",
                s.values[j]
            );
        }
    }
    // Midway the joints are still short of the first waypoint: the plan is paced, not each joint at its own best speed.
    let mid = &t.samples[1000];
    assert!(
        mid.values[0] < 0.4 && mid.values[1] > -0.25,
        "{:?}",
        mid.values
    );
    let tracking = t.events("tracking");
    assert!(
        tracking.len() >= 2 * 80,
        "{} tracking records",
        tracking.len()
    );
    assert!(tracking
        .iter()
        .all(|l| l["error_rad"].as_f64().unwrap().abs() < 0.1));
    assert!(t.events("tracking_breach").is_empty() && t.events("supervisor").is_empty());
}

#[test]
fn a_tracking_breach_trips_the_coordinated_safe_stop_and_every_joint_comes_to_rest() {
    // From 1 s on, joint 1 is pulled back by 4 N m: the drive cannot hold the path.
    let t = run_cia(4300, &mut |k, plant| {
        if k == 1000 {
            plant.lock().unwrap().disturbance[1] = -4.0;
        }
    });
    let breach = t.events("tracking_breach");
    assert_eq!(breach.len(), 1, "one breach record");
    assert_eq!(breach[0]["joint"], 1);
    assert!(breach[0]["error_rad"].as_f64().unwrap().abs() > 0.1);
    let engaged: Vec<_> = t
        .events("supervisor")
        .into_iter()
        .filter(|l| l["phase"] == "engaged")
        .collect();
    assert_eq!(
        (
            engaged.len(),
            engaged[0]["trigger"].as_str(),
            engaged[0]["joint"].as_u64()
        ),
        (1, Some("tracking"), Some(1))
    );
    assert!(
        t.events("supervisor")
            .iter()
            .any(|l| l["phase"] == "stopped"),
        "stopped"
    );
    let cycle = engaged[0]["cycle"].as_u64().unwrap() as usize;
    assert!(cycle > 1000 && cycle < 2000, "engaged at {cycle}");
    let tail = &t.samples[cycle + 2000..];
    assert!(
        tail.iter()
            .all(|s| s.velocities.iter().all(|v| v.abs() < 0.05)),
        "both joints at rest and holding"
    );
    // Joint 0 was stopped short of its goal instead of finishing the route.
    assert!(t.samples.last().unwrap().values[0] < 0.45);
}

/// A CiA 402 axis (joint 0) and an ODrive axis (joint 1), each on its own simulated bus, read and written as one two-joint rig.
struct DuoSensor {
    sa: CanSensor<StepBus<1>, Cia402<1>, 1>,
    sb: CanSensor<StepBus<1>, ODrive<1>, 1>,
}

impl SensorInput<2> for DuoSensor {
    fn read(&mut self) -> Result<Sample<2>, IoError> {
        let (a, b) = (self.sa.read()?, self.sb.read()?);
        Ok(Sample {
            values: [a.values[0], b.values[0]],
            velocities: [a.velocities[0], b.velocities[0]],
            captured_at: b.captured_at,
            sequence: a.sequence + b.sequence,
            torques: [a.torques[0], b.torques[0]],
        })
    }
}

struct DuoMotor {
    a: CanMotor<StepBus<1>, Cia402<1>, 1>,
    b: CanMotor<StepBus<1>, ODrive<1>, 1>,
}

impl MotorOutput<2> for DuoMotor {
    fn write(&mut self, c: &[f64; 2]) -> Result<(), IoError> {
        self.a.write(&[c[0]])?;
        self.b.write(&[c[1]])
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.a.emergency_stop()?;
        self.b.emergency_stop()
    }
}

fn tap_duo(d: &mut DuoSensor, out: &mut [Observation; 64]) -> Tapped {
    Tapped {
        observed: d.sa.take_observed(out),
        faults: d.sa.fault_mask() | (d.sb.fault_mask() << 1),
        silent: d.sa.silent_mask(15 * MS),
    }
}

#[test]
fn a_cia402_axis_and_an_odrive_axis_follow_one_plan_together() {
    let a = StepWorld::<1>::new(Box::new(SimCia402::new([1], [UNITS])));
    let b = StepWorld::<1>::new(Box::new(ODrive::<1>::new([1]).unwrap()));
    let cia = Cia402::new([1], [UNITS], GUARD, 1000.0).unwrap();
    let odrive = ODrive::<1>::new([1]).unwrap();
    let mut setup = a.endpoint(true);
    configure(&mut setup, 1, ControlMode::Position, &UNITS, GUARD, 20 * MS).unwrap();
    for f in cia.arm(0, ControlMode::Position) {
        setup.send(&f).unwrap();
    }
    let mut setup_b = b.endpoint(true);
    for f in odrive.arm(0, ControlMode::Position) {
        setup_b.send(&f).unwrap();
    }
    drop((setup, setup_b));
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::new(sink, Watch::default());
    let mut sensor = ObservedSensor::new(
        DuoSensor {
            sa: CanSensor::new(a.endpoint(true), cia.clone(), MS).observe(),
            sb: CanSensor::new(b.endpoint(true), odrive, MS),
        },
        shared.clone(),
        tap_duo,
    );
    let mut motor = ObservedMotor::new(
        DuoMotor {
            a: CanMotor::new(a.endpoint(false), cia).with_modes([ControlMode::Position]),
            b: CanMotor::new(b.endpoint(false), odrive).with_modes([ControlMode::Position]),
        },
        shared.clone(),
    )
    .with_safe_stop(limits())
    .unwrap();
    let mut follower = Follower::new(plan(), [ControlMode::Position; 2], [TUNING; 2], shared, 50);
    let samples = follow(
        &mut sensor,
        &mut motor,
        &mut follower,
        &mut || {
            a.sleep_until(a.now() + MS, Duration::ZERO);
            b.sleep_until(b.now() + MS, Duration::ZERO);
        },
        4300,
        &mut |_| {},
    );
    drop((sensor, motor, follower));
    logger.join().unwrap();
    let lines = parse(&buffer);
    for (cycle, goal) in [(2100, [0.5, -0.3]), (4200, [0.0, 0.4])] {
        for (j, g) in goal.iter().enumerate() {
            let v = samples[cycle].values[j];
            assert!(
                (v - g).abs() < 0.03,
                "joint {j} ({}) at {cycle}: {v}",
                ["cia402", "odrive"][j]
            );
        }
    }
    assert!(lines
        .iter()
        .all(|l| l["event"] != "tracking_breach" && l["event"] != "supervisor"));
}
