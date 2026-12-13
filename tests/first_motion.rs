//! The guarded first motion in simulation on virtual time: the watchdog trip is proven before anything moves, the joint then moves its small step within the torque cap, and a joint that strays past its excursion limit is e-stopped.

use std::time::Duration;

use quantum_control_core::can::bringup::{first_motion_with, Outcome, Plan, Refused};
use quantum_control_core::can::stepped::StepWorld;
use quantum_control_core::can::{CanMotor, CanSensor, GenericV1};
use quantum_control_core::safety::{EstopReason, SafetyState};

/// Runs the first motion on a simulated generic drive that steps inside the host's waits, so the result does not depend on host load.
fn run(plan: &Plan) -> Result<Outcome, Refused> {
    let world = StepWorld::<1>::new(Box::new(GenericV1));
    let mut sensor = CanSensor::<_, _, 1>::new(
        world.endpoint(true),
        GenericV1,
        Duration::from_secs_f64(0.25 / plan.hz),
    );
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("first feedback");
    let mut motor = CanMotor::<_, _, 1>::new(world.endpoint(false), GenericV1);
    first_motion_with(&world, sensor, &mut motor, plan)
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
        hold: Duration::from_millis(1500),
        hz: 500.0,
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

#[test]
fn the_default_plan_at_the_default_rate_moves_the_step_too() {
    let plan = Plan::default();
    let o = run(&plan).expect("first motion");
    assert_eq!(
        (o.safety, o.estop_reason),
        (SafetyState::Running, None),
        "{o:?}"
    );
}
