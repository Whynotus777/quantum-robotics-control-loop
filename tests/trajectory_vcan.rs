//! Ignored end-to-end test of the trajectory follower over a Linux virtual CAN interface: two simulated CiA 402 position joints follow a two-waypoint plan through the real SocketCAN driver, arrive together at each waypoint, and the event log holds their tracking errors and no breach. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{Shared, Watch};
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
