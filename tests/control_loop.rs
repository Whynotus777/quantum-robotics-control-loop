//! End-to-end tests of the loop on the simulated plant (convergence, rate, e-stop on frozen or failing sensor), catching integration regressions unit tests cannot.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::{Controller, PdController};
use quantum_control_core::safety::{
    EstopReason, SafetyAction, SafetyConfig, SafetyState, Watchdog,
};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimMotor, SimSensor};
use quantum_control_core::stats::LoopStats;
use quantum_control_core::traits::{MotorOutput, SensorInput};
use quantum_control_core::{run_loop, run_loop_with, LoopConfig, StopFlag};

/// Safety config that never e-stops on late cycles, so these tests check the behaviour they
/// target even when a busy machine delays wake-ups (deadline-miss e-stops have their own tests).
fn tolerant() -> SafetyConfig {
    SafetyConfig {
        max_consecutive_overruns: u64::MAX,
        ..Default::default()
    }
}

#[test]
fn pd_drives_toward_target() {
    let mut pd = PdController::<1>::uniform(2.0, 0.1);
    let u = pd.step(&[0.0], &[0.0], &[1.0], 0.002);
    assert!((u[0] - 2.0).abs() < 1e-12);
    let u = pd.step(&[1.0], &[3.0], &[1.0], 0.002);
    assert!((u[0] + 0.3).abs() < 1e-12, "damping term");
}

#[test]
fn watchdog_clamps_magnitude_and_slew() {
    let cfg = SafetyConfig {
        max_command: 5.0,
        max_delta_per_cycle: 1.0,
        ..tolerant()
    };
    let mut wd = Watchdog::<2>::new(cfg);
    let mut c = [100.0, -100.0];
    assert_eq!(wd.filter(&mut c), SafetyAction::Clamped);
    assert_eq!(c, [1.0, -1.0], "slew limit applies on the first cycle");
    for _ in 0..10 {
        let mut c = [100.0, -100.0];
        wd.filter(&mut c);
        assert!(c[0] <= 5.0 && c[1] >= -5.0);
    }
    let mut c = [100.0, -100.0];
    wd.filter(&mut c);
    assert_eq!(c, [5.0, -5.0], "magnitude limit reached");
    assert_eq!(wd.state(), SafetyState::Running);
}

#[test]
fn estop_latches_and_zeroes_output() {
    let mut wd = Watchdog::<1>::new(SafetyConfig::default());
    wd.trip(EstopReason::External);
    let mut c = [3.0];
    assert!(matches!(wd.filter(&mut c), SafetyAction::Estop(_)));
    assert_eq!(c, [0.0]);
    wd.reset();
    assert_eq!(wd.state(), SafetyState::Running);
}

#[test]
fn stats_percentiles() {
    let mut s = LoopStats::default();
    let period = Duration::from_micros(2000);
    for i in 1..=100u64 {
        s.record(Duration::from_micros(i), Duration::from_micros(10), period);
    }
    s.record(
        Duration::from_micros(2500),
        Duration::from_micros(10),
        period,
    );
    let sum = s.summary(0);
    assert_eq!(sum.cycles, 101);
    assert_eq!(sum.jitter_p50_us, 51.0);
    assert_eq!(sum.overruns, 1);
    assert_eq!(sum.late_starts, 1);
}

#[test]
fn sim_sensor_and_motor_roundtrip() {
    let plant: Arc<Mutex<SimMotor<1>>> = shared_plant(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant.clone());
    motor.write(&[1.0]).unwrap();
    clock.advance(Duration::from_millis(20));
    let s = sensor.read().unwrap();
    assert!(s.values[0] > 0.0, "plant should move under positive torque");
    let s2 = sensor.read().unwrap();
    assert_eq!(s2.sequence, s.sequence + 1);
    motor.emergency_stop().unwrap();
    assert!(plant.lock().unwrap().estopped);
}

#[test]
fn loop_converges_to_setpoint_at_500hz() {
    let plant = shared_plant::<2>(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant.clone());
    let mut pd = PdController::<2>::uniform(4.0, 0.4);
    let mut wd = Watchdog::<2>::new(tolerant());
    let mut sp = |_t: Duration| [1.0, -0.5];
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_secs(2),
        ..Default::default()
    };
    let (report, _cmd, pos) = run_loop_with(
        &clock,
        &cfg,
        &mut sensor,
        &mut motor,
        &mut pd,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(report.stats.cycles, 1000);
    assert_eq!(report.final_safety, SafetyState::Running);
    let p = pos.unwrap();
    assert!((p[0] - 1.0).abs() < 0.05, "joint 0 at {p:?}");
    assert!((p[1] + 0.5).abs() < 0.05, "joint 1 at {p:?}");
    assert!(
        report.achieved_hz > 450.0 && report.achieved_hz < 550.0,
        "rate {}",
        report.achieved_hz
    );
}

#[test]
fn loop_estops_when_sensor_freezes() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant.clone());
    sensor.freeze_after = Some(clock.now() + Duration::from_millis(300));
    let mut pd = PdController::<1>::uniform(4.0, 0.4);
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_secs(1),
        ..Default::default()
    };
    let (report, cmd, _pos) = run_loop_with(
        &clock,
        &cfg,
        &mut sensor,
        &mut motor,
        &mut pd,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(report.final_safety, SafetyState::Estopped);
    assert_eq!(report.estop_reason, Some(EstopReason::StaleSensor));
    let c = report.estop_cycle.unwrap();
    assert!((140..=175).contains(&c), "e-stop cycle {c}");
    assert_eq!(cmd, [0.0]);
    assert!(plant.lock().unwrap().estopped);
}

#[test]
fn loop_estops_on_sensor_error() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant.clone());
    sensor.fail_reads = true;
    let mut pd = PdController::<1>::uniform(4.0, 0.4);
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let cfg = LoopConfig {
        hz: 200.0,
        duration: Duration::from_millis(100),
        ..Default::default()
    };
    let (report, _cmd, _pos) = run_loop_with(
        &clock,
        &cfg,
        &mut sensor,
        &mut motor,
        &mut pd,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(report.estop_reason, Some(EstopReason::SensorError));
    assert!(plant.lock().unwrap().estopped);
}

#[test]
fn an_operator_stop_e_stops_the_drives_instead_of_leaving_the_last_command() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let stop = StopFlag::new();
    let stopper = stop.clone();
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(60));
        stopper.stop();
    });
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_secs(5),
        ..Default::default()
    };
    let (report, cmd, _) = run_loop(
        &cfg,
        &mut SimSensor::new(plant.clone()),
        &mut SharedMotor(plant.clone()),
        &mut PdController::<1>::uniform(1.0, 0.1),
        &mut quantum_control_core::Watchdog::new(Default::default()),
        &mut |_| [1.0],
        &stop,
    );
    assert!(
        plant.lock().unwrap().estopped,
        "the drives were not e-stopped: {cmd:?} {}",
        report.summary
    );
    assert!(
        report.summary.cycles < 2000,
        "the loop ran its full duration"
    );
}
