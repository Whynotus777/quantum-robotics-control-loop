//! Ignored end-to-end tests of the trajectory follower over a Linux virtual CAN interface: a synchronised three-joint trapezoid move arrives together within each joint's limits and a drive fault mid-move trips the coordinated safe stop; and two simulated CiA 402 position joints follow a two-waypoint plan through the real SocketCAN driver, arrive together at each waypoint, and the event log holds their tracking errors and no breach. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::driver::{FaultPolicy, JointFaults};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{tap, ObservedMotor, ObservedSensor, Shared, Watch};
use quantum_control_core::supervisor::Limits;
use quantum_control_core::traits::{MotorOutput, SensorInput};
use quantum_control_core::trajectory::{Follower, JointLimits, Plan, Tuning, Waypoint};

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl std::io::Write for Buffer {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn two_simulated_joints_follow_a_plan_over_vcan_and_arrive_together() {
    let units = [Units::new(5.0); 2];
    let guard = Guard { consumer_ms: 100 };
    let mut drive_bus =
        SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let alive = alive.clone();
        thread::spawn(move || {
            let mut d = SimDrive::<2>::new(Box::new(SimCia402::new([1, 2], units)));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                d.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let codec = Cia402::new([1, 2], units, guard, 1000.0).unwrap();
    let mut setup = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("setup");
    for node in [1, 2] {
        configure(
            &mut setup,
            node,
            ControlMode::Position,
            &units[0],
            guard,
            Duration::from_millis(500),
        )
        .expect("configure");
    }
    for joint in 0..2 {
        for f in codec.arm(joint, ControlMode::Position) {
            setup.send(&f).unwrap();
        }
    }
    drop(setup);
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, motor_bus) = SocketBus::open_pair(&ifname(), &filters).expect("open_pair");
    let mut sensor =
        CanSensor::<_, _, 2>::new(sensor_bus, codec.clone(), Duration::from_millis(50));
    let mut motor =
        CanMotor::<_, _, 2>::new(motor_bus, codec).with_modes([ControlMode::Position; 2]);

    let limits = JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s: 1.5,
        accel_rad_s2: 3.0,
        jerk_rad_s3: 40.0,
    };
    let route = [
        Waypoint {
            t_s: 1.0,
            position: [0.4, -0.2],
        },
        Waypoint {
            t_s: 2.0,
            position: [0.0, 0.3],
        },
    ];
    let plan = Plan::new(&[limits; 2], [0.0; 2], &route).unwrap();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 4096);
    let shared = Shared::<2>::new(sink, Watch::default());
    let tuning = Tuning {
        kp: 0.0,
        kd: 0.0,
        inertia_kg_m2: 0.02,
        breach_rad: 0.2,
    };
    let mut follower = Follower::new(plan, [ControlMode::Position; 2], [tuning; 2], shared, 50);

    // Let the drives reach Operation enabled and report before time zero.
    let mut last = loop {
        motor.write(&[0.0; 2]).expect("write");
        thread::sleep(Duration::from_millis(1));
        if let Ok(s) = sensor.read() {
            break s;
        }
    };
    let (mut at_first, mut at_end) = ([0.0; 2], [0.0; 2]);
    let t0 = Instant::now();
    let mut next = t0;
    while t0.elapsed() < Duration::from_millis(2200) {
        motor.write(&follower.step(&last)).expect("write");
        next += Duration::from_millis(1);
        thread::sleep(next.saturating_duration_since(Instant::now()));
        if let Ok(s) = sensor.read() {
            last = s;
            let ms = t0.elapsed().as_millis();
            if (1050..1100).contains(&ms) {
                at_first = s.values;
            }
            at_end = s.values;
        }
    }
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
    drop(follower);
    logger.join().unwrap();
    for (j, (a, b)) in [(0.4, 0.0), (-0.2, 0.3)].into_iter().enumerate() {
        assert!(
            (at_first[j] - a).abs() < 0.06,
            "joint {j} at the first waypoint: {}",
            at_first[j]
        );
        assert!(
            (at_end[j] - b).abs() < 0.06,
            "joint {j} at the last waypoint: {}",
            at_end[j]
        );
    }
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    assert!(
        text.contains(r#""event":"tracking""#),
        "tracking errors logged"
    );
    assert!(!text.contains("tracking_breach"), "no breach");
}

const LIMITS3: [JointLimits; 3] = [
    JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s: 1.5,
        accel_rad_s2: 3.0,
        jerk_rad_s3: 0.0,
    },
    JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s: 0.5,
        accel_rad_s2: 3.0,
        jerk_rad_s3: 0.0,
    },
    JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s: 1.5,
        accel_rad_s2: 1.5,
        jerk_rad_s3: 0.0,
    },
];
const TARGET3: [f64; 3] = [0.8, -0.4, 0.5];

/// What a 3-joint run on vcan leaves: (ms since start, position, velocity) per read, and the event log.
struct Run3 {
    samples: Vec<(u128, [f64; 3], [f64; 3])>,
    log: Vec<serde_json::Value>,
    total_s: f64,
}

/// Three simulated CiA 402 drives on the bus (a thread stands in for the hardware); a trapezoid move to TARGET3 under the supervisor; 'fault_at_ms' makes drive 0 fault then. Runs 0.5 s past the planned arrival.
fn run_move3(fault_at_ms: Option<u128>) -> Run3 {
    let units = [Units::new(5.0); 3];
    let guard = Guard { consumer_ms: 100 };
    let sim = SimCia402::new([1, 2, 3], units);
    let mut drive_bus =
        SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let (alive, sim) = (alive.clone(), sim.clone());
        thread::spawn(move || {
            let mut d = SimDrive::<3>::new(Box::new(sim));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                d.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let codec = Cia402::new([1, 2, 3], units, guard, 1000.0).unwrap();
    let mut setup = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("setup");
    for node in [1, 2, 3] {
        configure(
            &mut setup,
            node,
            ControlMode::Position,
            &units[0],
            guard,
            Duration::from_millis(500),
        )
        .expect("configure");
    }
    for joint in 0..3 {
        for f in codec.arm(joint, ControlMode::Position) {
            setup.send(&f).unwrap();
        }
    }
    drop(setup);
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, motor_bus) = SocketBus::open_pair(&ifname(), &filters).expect("open_pair");
    let faults = JointFaults::default();
    let inner = CanSensor::<_, _, 3>::new(sensor_bus, codec.clone(), Duration::from_millis(50))
        .with_fault_policy(FaultPolicy::AxisGroups([0, 1, 2]), faults.clone())
        .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<3>::new(sink, Watch::default());
    let mut sensor = ObservedSensor::new(inner, shared.clone(), tap);
    let mut motor = ObservedMotor::new(
        CanMotor::<_, _, 3>::new(motor_bus, codec)
            .with_modes([ControlMode::Position; 3])
            .with_faults(faults),
        shared.clone(),
    )
    .with_safe_stop(Limits {
        decel_rad_s2: [3.0; 3],
        modes: [ControlMode::Position; 3],
        inertia_kg_m2: [0.02; 3],
        period_s: 1e-3,
    })
    .unwrap();
    let plan = Plan::trapezoid(&LIMITS3, [0.0; 3], TARGET3).unwrap();
    let total_s = plan.duration_s();
    let tuning = Tuning {
        kp: 0.0,
        kd: 0.0,
        inertia_kg_m2: 0.02,
        breach_rad: 0.3,
    };
    let mut follower = Follower::new(plan, [ControlMode::Position; 3], [tuning; 3], shared, 50);

    let mut last = loop {
        motor.write(&[0.0; 3]).expect("write");
        thread::sleep(Duration::from_millis(1));
        if let Ok(s) = sensor.read() {
            break s;
        }
    };
    let mut samples = Vec::new();
    let (t0, mut faulted) = (Instant::now(), false);
    let mut next = t0;
    let run_ms = ((total_s + 0.5) * 1e3) as u128;
    while t0.elapsed().as_millis() < run_ms {
        let ms = t0.elapsed().as_millis();
        if fault_at_ms.is_some_and(|at| ms >= at) && !faulted {
            sim.inject_fault(0);
            faulted = true;
        }
        let _ = motor.write(&follower.step(&last));
        next += Duration::from_millis(1);
        thread::sleep(next.saturating_duration_since(Instant::now()));
        if let Ok(s) = sensor.read() {
            last = s;
            samples.push((ms, s.values, s.velocities));
        }
    }
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
    drop((sensor, motor, follower));
    logger.join().unwrap();
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    Run3 {
        samples,
        log: text
            .lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect(),
        total_s,
    }
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_synchronised_three_joint_move_over_vcan_arrives_together_within_the_limits() {
    let run = run_move3(None);
    let total_ms = (run.total_s * 1e3) as u128;
    for (ms, p, v) in &run.samples {
        let share: Vec<f64> = (0..3).map(|j| p[j] / TARGET3[j]).collect();
        let (lo, hi) = share
            .iter()
            .fold((f64::MAX, f64::MIN), |a, s| (a.0.min(*s), a.1.max(*s)));
        // Drive lag and a 1 ms loop that is not real-time on a shared runner: sync within 12 % of the move.
        assert!(hi - lo < 0.12, "at {ms} ms the joints are at {share:?}");
        for j in 0..3 {
            assert!(
                v[j].abs() < LIMITS3[j].velocity_rad_s * 1.2 + 0.05,
                "joint {j} at {ms} ms: {} rad/s",
                v[j]
            );
            assert!(p[j].abs() <= 3.0);
        }
    }
    // Not early: 0.3 s before the planned arrival no joint is within 3 % of its target; there on time: all are within 0.06 rad 0.3 s after it.
    let at = |ms: u128| run.samples.iter().find(|s| s.0 >= ms).expect("sample");
    let early = at(total_ms.saturating_sub(300));
    assert!(
        (0..3).all(|j| early.1[j] / TARGET3[j] < 0.97),
        "{:?}",
        early.1
    );
    let late = run.samples.last().unwrap();
    assert!(
        (0..3).all(|j| (late.1[j] - TARGET3[j]).abs() < 0.06),
        "{:?}",
        late.1
    );
    assert!(!run.log.iter().any(|l| l["event"] == "tracking_breach"));
    assert!(!run.log.iter().any(|l| l["event"] == "supervisor"));
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_drive_fault_mid_move_over_vcan_trips_the_safe_stop_and_the_healthy_joints_come_to_rest() {
    let run = run_move3(Some(500));
    let engaged: Vec<_> = run
        .log
        .iter()
        .filter(|l| l["event"] == "supervisor" && l["phase"] == "engaged")
        .collect();
    assert_eq!(engaged.len(), 1, "one coordinated stop");
    assert_eq!(engaged[0]["trigger"], "emergency");
    // Joints 1 and 2 were stopped short of their targets and are at rest at the end.
    let last = run.samples.last().unwrap();
    assert!(last.1[1] > -0.38 && last.1[2] < 0.48, "{:?}", last.1);
    assert!(
        last.2[1].abs() < 0.05 && last.2[2].abs() < 0.05,
        "{:?}",
        last.2
    );
}
