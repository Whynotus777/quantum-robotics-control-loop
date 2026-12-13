//! Multi-joint arm scenarios with disturbance and fault injection on the simulated plant, checking closed-loop behaviour against analytic expectations rather than hand-tuned numbers.
//!
//! Plant (all scenarios): joints are damped masses with inertia J = 0.02 and damping b = 0.05;
//! control is PD with kp = 4, kd = 0.4 at 500 Hz. These are simulation parameters (assumptions).

use std::f64::consts::PI;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::safety::{EstopReason, SafetyConfig, SafetyState, Watchdog};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimMotor, SimSensor};
use quantum_control_core::{run_loop_with, LoopConfig, LoopReport, PdController, StopFlag};

/// Safety config that never e-stops on late cycles, so these tests check the behaviour they
/// target even when a busy machine delays wake-ups (deadline-miss e-stops have their own tests).
fn tolerant() -> SafetyConfig {
    SafetyConfig {
        max_consecutive_overruns: u64::MAX,
        ..Default::default()
    }
}

const J: f64 = 0.02;
const B: f64 = 0.05;
const KP: f64 = 4.0;
const KD: f64 = 0.4;
const ARM: usize = 6;

type Plant = Arc<Mutex<SimMotor<ARM>>>;

struct Rig {
    plant: Plant,
    sensor: SimSensor<ARM>,
    motor: SharedMotor<ARM>,
    pd: PdController<ARM>,
    wd: Watchdog<ARM>,
    clock: VirtualClock,
}

impl Rig {
    fn new() -> Self {
        let plant = shared_plant::<ARM>(J, B);
        let clock = VirtualClock::new();
        plant.lock().unwrap().follow_clock(clock.shared());
        Self {
            clock,
            sensor: SimSensor::new(plant.clone()),
            motor: SharedMotor(plant.clone()),
            pd: PdController::uniform(KP, KD),
            wd: Watchdog::new(tolerant()),
            plant,
        }
    }

    fn run(
        &mut self,
        seconds: f64,
        mut setpoint: impl FnMut(Duration) -> [f64; ARM],
    ) -> (LoopReport, [f64; ARM], Option<[f64; ARM]>) {
        let cfg = LoopConfig {
            hz: 500.0,
            duration: Duration::from_secs_f64(seconds),
            ..Default::default()
        };
        run_loop_with(
            &self.clock,
            &cfg,
            &mut self.sensor,
            &mut self.motor,
            &mut self.pd,
            &mut self.wd,
            &mut setpoint,
            &StopFlag::new(),
        )
    }
}

const TARGETS: [f64; ARM] = [0.8, -0.5, 0.3, 0.6, -0.9, 0.2];

#[test]
fn six_joint_arm_reaches_distinct_targets() {
    let mut rig = Rig::new();
    let (report, _, pos) = rig.run(1.5, |_| TARGETS);
    assert_eq!(report.final_safety, SafetyState::Running);
    for (p, t) in pos.unwrap().iter().zip(TARGETS) {
        assert!((p - t).abs() < 0.02, "joint at {p}, target {t}");
    }
}

#[test]
fn constant_disturbance_leaves_the_analytic_steady_state_offset() {
    // At rest the PD torque must cancel the disturbance: kp * (target - x) + d = 0,
    // so x = target + d / kp.
    let mut rig = Rig::new();
    let d = [0.8, -0.4, 0.0, 0.2, -0.8, 0.0];
    rig.plant.lock().unwrap().disturbance = d;
    let (report, _, pos) = rig.run(1.5, |_| TARGETS);
    assert_eq!(report.final_safety, SafetyState::Running);
    for i in 0..ARM {
        let expect = TARGETS[i] + d[i] / KP;
        let got = pos.unwrap()[i];
        assert!((got - expect).abs() < 0.02, "joint {i}: {got} vs {expect}");
    }
}

#[test]
fn push_applied_mid_run_is_absorbed_without_a_fault() {
    let mut rig = Rig::new();
    let plant = rig.plant.clone();
    let mut before_push = None;
    let (report, _, pos) = rig.run(2.0, |t| {
        if t >= Duration::from_millis(1000) {
            let mut p = plant.lock().unwrap();
            before_push.get_or_insert(p.position());
            p.disturbance[0] = 1.0;
        }
        TARGETS
    });
    assert_eq!(report.final_safety, SafetyState::Running);
    let before = before_push.expect("push was applied");
    assert!(
        (before[0] - TARGETS[0]).abs() < 0.02,
        "settled before the push"
    );
    let after = pos.unwrap()[0];
    assert!(
        (after - (TARGETS[0] + 1.0 / KP)).abs() < 0.03,
        "joint 0 at {after}"
    );
}

#[test]
fn disturbance_beyond_actuator_authority_saturates_but_never_faults() {
    // 6.0 N·m of disturbance against a 5.0 N·m command limit: the joint cannot hold its target.
    let mut rig = Rig::new();
    rig.plant.lock().unwrap().disturbance[0] = 6.0;
    let (report, _, pos) = rig.run(1.0, |_| TARGETS);
    assert_eq!(report.final_safety, SafetyState::Running);
    assert!(report.clamps > 0, "command limit was hit");
    assert!(pos.unwrap()[0] > TARGETS[0] + 1.0, "joint lost the target");
}

#[test]
fn sinusoidal_reference_is_tracked_within_the_linear_model_error() {
    // Linear model: H(jw) = kp / (kp - J w^2 + j (b + kd) w); steady-state tracking error
    // amplitude is A * |1 - H(jw)|. The bound adds 50% plus 0.01 rad for discretisation.
    let (a, w) = (0.3, 2.0);
    let (re, im) = (KP - J * w * w, (B + KD) * w);
    let h = (
        KP * re / (re * re + im * im),
        -KP * im / (re * re + im * im),
    );
    let bound = 1.5 * a * ((1.0 - h.0).powi(2) + h.1.powi(2)).sqrt() + 0.01;

    let mut rig = Rig::new();
    let plant = rig.plant.clone();
    let mut worst: f64 = 0.0;
    let (report, ..) = rig.run(3.0, |t| {
        let s = t.as_secs_f64();
        let r = std::array::from_fn(|i| a * (w * s + i as f64 * PI / 3.0).sin());
        if s > 1.0 {
            let x = plant.lock().unwrap().position();
            worst = r
                .iter()
                .zip(x)
                .map(|(r, x)| (r - x).abs())
                .fold(worst, f64::max);
        }
        r
    });
    assert_eq!(report.final_safety, SafetyState::Running);
    assert!(worst < bound, "worst error {worst:.4} vs bound {bound:.4}");
}

#[test]
fn frozen_sensor_stops_the_whole_arm() {
    let mut rig = Rig::new();
    rig.sensor.freeze_after = Some(rig.clock.now() + Duration::from_millis(300));
    let (report, last_cmd, _) = rig.run(1.0, |_| TARGETS);
    assert_eq!(report.estop_reason, Some(EstopReason::StaleSensor));
    let at = report.estop_cycle.unwrap();
    assert!((140..=175).contains(&at), "e-stop at cycle {at}");
    assert_eq!(last_cmd, [0.0; ARM]);
    assert!(rig.plant.lock().unwrap().estopped);
}

#[test]
fn motor_write_fault_mid_run_estops_the_arm() {
    let mut rig = Rig::new();
    let plant = rig.plant.clone();
    let (report, last_cmd, _) = rig.run(1.0, |t| {
        if t >= Duration::from_millis(400) {
            plant.lock().unwrap().fail_writes = true;
        }
        TARGETS
    });
    assert_eq!(report.estop_reason, Some(EstopReason::MotorError));
    assert!((190..=215).contains(&report.estop_cycle.unwrap()));
    assert_eq!(last_cmd, [0.0; ARM]);
    assert!(rig.plant.lock().unwrap().estopped);
}

#[test]
fn after_a_fault_reset_and_driver_recovery_the_arm_converges_again() {
    let mut rig = Rig::new();
    rig.sensor.freeze_after = Some(rig.clock.now() + Duration::from_millis(200));
    let (first, ..) = rig.run(0.6, |_| TARGETS);
    assert_eq!(first.final_safety, SafetyState::Estopped);

    // Operator clears the fault: reset the watchdog, release the driver, replace the sensor.
    rig.wd.reset();
    rig.plant.lock().unwrap().estopped = false;
    rig.sensor = SimSensor::new(rig.plant.clone());
    let (second, _, pos) = rig.run(1.5, |_| TARGETS);
    assert_eq!(second.final_safety, SafetyState::Running);
    for (p, t) in pos.unwrap().iter().zip(TARGETS) {
        assert!((p - t).abs() < 0.03, "joint at {p}, target {t}");
    }
}

/// PD plus integral action: a stateful controller supplied through the `Controller` trait.
struct PidController {
    pd: PdController<ARM>,
    ki: f64,
    integral: [f64; ARM],
}

impl Controller<ARM> for PidController {
    fn step(&mut self, x: &[f64; ARM], v: &[f64; ARM], t: &[f64; ARM], dt: f64) -> [f64; ARM] {
        let mut u = self.pd.step(x, v, t, dt);
        for i in 0..ARM {
            self.integral[i] += (t[i] - x[i]) * dt;
            u[i] += self.ki * self.integral[i];
        }
        u
    }
}

#[test]
fn a_custom_stateful_controller_removes_the_disturbance_offset() {
    // Same disturbance as the PD-only test, which leaves an offset of d / kp.
    // Integral action (ki = 8, stable for this plant) drives the offset to zero.
    let d = [0.8, -0.4, 0.0, 0.2, -0.8, 0.0];
    let plant = shared_plant::<ARM>(J, B);
    let clock = VirtualClock::new();
    {
        let mut p = plant.lock().unwrap();
        p.disturbance = d;
        p.follow_clock(clock.shared());
    }
    let mut sensor = SimSensor::new(plant.clone());
    let mut motor = SharedMotor(plant);
    let mut pid = PidController {
        pd: PdController::uniform(KP, KD),
        ki: 8.0,
        integral: [0.0; ARM],
    };
    let mut wd = Watchdog::<ARM>::new(tolerant());
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_secs(4),
        ..Default::default()
    };
    let (report, _, pos) = run_loop_with(
        &clock,
        &cfg,
        &mut sensor,
        &mut motor,
        &mut pid,
        &mut wd,
        &mut |_| TARGETS,
        &StopFlag::new(),
    );
    assert_eq!(report.final_safety, SafetyState::Running);
    for (p, t) in pos.unwrap().iter().zip(TARGETS) {
        assert!((p - t).abs() < 0.02, "joint at {p}, target {t}");
    }
}

#[test]
fn a_coarse_encoder_costs_at_most_its_resolution() {
    // With 0.01 rad quantisation the loop sees the target to within half a step, and the
    // exact velocity keeps the damping term from chattering.
    let res = 0.01;
    let mut rig = Rig::new();
    rig.sensor.resolution = Some(res);
    let (report, _, measured) = rig.run(1.5, |_| TARGETS);
    assert_eq!(report.final_safety, SafetyState::Running);
    for m in measured.unwrap() {
        assert!(
            (m / res - (m / res).round()).abs() < 1e-9,
            "{m} is not a multiple of {res}"
        );
    }
    let truth = rig.plant.lock().unwrap().position();
    for (x, t) in truth.iter().zip(TARGETS) {
        assert!((x - t).abs() <= res, "true position {x}, target {t}");
    }
}
