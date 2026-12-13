//! The guarded first motion in simulation: the watchdog trip is proven before anything moves, the joint then moves its small step within the torque cap, and a joint that strays past its excursion limit is e-stopped.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::bringup::{first_motion, Outcome, Plan, Refused};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::{CanMotor, CanSensor, GenericV1};
use quantum_control_core::safety::{EstopReason, SafetyState};

/// Runs `first_motion` on a simulated generic drive that ticks every millisecond.
fn run(plan: &Plan) -> Result<Outcome, Refused> {
    let hub = MemHub::new();
    let mut drive_bus = hub.endpoint();
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let alive = alive.clone();
        thread::spawn(move || {
            let mut sim = SimDrive::<1>::new(Box::new(GenericV1));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                sim.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let mut sensor = CanSensor::<_, _, 1>::new(hub.endpoint(), GenericV1, Duration::from_millis(5));
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("first feedback");
    let mut motor = CanMotor::<_, _, 1>::new(hub.endpoint(), GenericV1);
    let outcome = first_motion(sensor, &mut motor, plan);
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
    outcome
}

#[test]
fn the_joint_moves_its_step_and_comes_back_within_the_caps() {
    let plan = Plan {
        hold: Duration::from_millis(1500),
        hz: 500.0,
        ..Plan::default()
    };
    let o = run(&plan).expect("first motion");
    assert_eq!((o.safety, o.estop_reason), (SafetyState::Running, None));
    assert!(
        (0.8 * plan.delta_rad..=1.5 * plan.delta_rad).contains(&o.peak_excursion_rad),
        "{o:?}"
    );
    assert!(
        (o.final_rad - o.start_rad).abs() < 0.03,
        "back at {}",
        o.final_rad
    );
}

#[test]
fn a_joint_that_strays_past_the_excursion_limit_is_estopped() {
    let plan = Plan {
        excursion_rad: 0.05,
        hz: 500.0,
        hold: Duration::from_millis(1500),
        ..Plan::default()
    };
    let o = run(&plan).expect("first motion");
    assert_eq!(o.safety, SafetyState::Estopped);
    assert_eq!(
        o.estop_reason,
        Some(EstopReason::SensorError),
        "the soft limit"
    );
    assert!(
        o.peak_excursion_rad < 0.1,
        "stopped at {}",
        o.peak_excursion_rad
    );
}
