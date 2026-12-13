//! On virtual time, tests the overrun safety policy (N consecutive deadline overruns hold the last safe command and raise an alert, more than M e-stop) on the watchdog alone and in the running loop with injected slow ticks, on the simulated plant and against the simulated ODrive.

use std::ops::Range;
use std::time::{Duration, Instant};

use quantum_control_core::alerts::{evaluate, AlertRules};
use quantum_control_core::can::scenarios::RigConfig;
use quantum_control_core::can::simrun::SimRig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::clock::Clock;
use quantum_control_core::clock::VirtualClock;
use quantum_control_core::controller::Controller;
use quantum_control_core::report::HostInfo;
use quantum_control_core::safety::EstopReason;
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::traits::{IoError, MotorOutput};
use quantum_control_core::{
    run_loop_with, LoopConfig, LoopReport, SafetyConfig, SafetyState, StopFlag, Watchdog,
};

const PERIOD: Duration = Duration::from_millis(2);

fn policy(hold_after: u64, max: u64) -> SafetyConfig {
    SafetyConfig {
        sensor_timeout: Duration::from_secs(1),
        hold_after_overruns: hold_after,
        max_consecutive_overruns: max,
        ..Default::default()
    }
}

fn overrun(w: &mut Watchdog<1>, times: u64) {
    (0..times).for_each(|_| w.record_cycle(true));
}

#[test]
fn the_watchdog_holds_the_last_safe_command_from_the_nth_overrun_until_a_cycle_is_on_time() {
    let mut w = Watchdog::<1>::new(policy(3, 10));
    let mut safe = [0.5];
    w.filter(&mut safe);

    overrun(&mut w, 2);
    let mut fresh = [0.9];
    assert!(!w.hold(&mut fresh), "two overruns are below N = 3");
    assert_eq!(fresh, [0.9]);

    overrun(&mut w, 1);
    assert!(
        w.hold(&mut fresh),
        "the third consecutive overrun starts the hold"
    );
    assert_eq!((fresh, w.held_cycles), ([0.5], 1));

    w.record_cycle(false);
    fresh = [0.9];
    assert!(!w.hold(&mut fresh), "an on-time cycle ends it");
    assert_eq!((w.held_cycles, w.longest_overrun_streak), (1, 3));
}

#[test]
fn only_more_than_m_consecutive_overruns_estop() {
    let mut w = Watchdog::<1>::new(policy(2, 4));
    overrun(&mut w, 4);
    assert_eq!(w.state(), SafetyState::Running, "M overruns are tolerated");
    overrun(&mut w, 1);
    assert_eq!(
        (w.state(), w.reason()),
        (SafetyState::Estopped, Some(EstopReason::DeadlineMisses))
    );
    let mut command = [1.0];
    assert!(
        !w.hold(&mut command),
        "once e-stopped the filter owns the output"
    );
    w.filter(&mut command);
    assert_eq!(command, [0.0]);
}

#[test]
fn holding_can_be_disabled() {
    let mut w = Watchdog::<1>::new(policy(u64::MAX, 100));
    overrun(&mut w, 50);
    let mut command = [0.7];
    assert!(!w.hold(&mut command));
    assert_eq!(w.held_cycles, 0);
}

/// Outputs a distinct command every call and takes `delay` of wall time on the calls in `slow`, which makes those ticks (and the catch-up ticks after them) overrun.
struct Script {
    calls: u64,
    slow: Range<u64>,
    delay: Duration,
    clock: Option<VirtualClock>,
    world: Option<SimWorld>,
}

impl Controller<1> for Script {
    fn step(&mut self, _: &[f64; 1], _: &[f64; 1], _: &[f64; 1], _: f64) -> [f64; 1] {
        let call = self.calls;
        self.calls += 1;
        if self.slow.contains(&call) {
            if let Some(clock) = &self.clock {
                clock.advance(self.delay);
            }
            if let Some(world) = &self.world {
                world.run_until(world.now() + self.delay);
            }
        }
        [call as f64 * 0.001]
    }
}

/// Keeps every command the loop writes, in a buffer sized up front.
struct Recording<M> {
    inner: M,
    written: Vec<f64>,
}

impl<M: MotorOutput<1>> MotorOutput<1> for Recording<M> {
    fn write(&mut self, command: &[f64; 1]) -> Result<(), IoError> {
        self.written.push(command[0]);
        self.inner.write(command)
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.inner.emergency_stop()
    }
}

struct Outcome {
    report: LoopReport,
    written: Vec<f64>,
}

impl Outcome {
    /// Cycles whose command repeated the previous one, which the distinct-valued controller only does when held.
    fn repeated(&self) -> u64 {
        self.written.windows(2).filter(|w| w[0] == w[1]).count() as u64
    }
}

fn config(ticks: u64) -> LoopConfig {
    LoopConfig {
        hz: 1.0 / PERIOD.as_secs_f64(),
        duration: PERIOD * ticks as u32,
        run_after_estop: false,
        ..Default::default()
    }
}

fn script(burst_periods: u32, clock: Option<&VirtualClock>) -> Script {
    script_on(burst_periods, clock, None)
}

fn script_on(burst_periods: u32, clock: Option<&VirtualClock>, world: Option<&SimWorld>) -> Script {
    Script {
        calls: 0,
        slow: 100..101,
        delay: PERIOD * burst_periods,
        clock: clock.cloned(),
        world: world.cloned(),
    }
}

/// A virtual clock and a plant that integrates on it.
fn plant_on_virtual_time() -> (VirtualClock, quantum_control_core::sim::SharedMotor<1>) {
    let clock = VirtualClock::new();
    let plant = shared_plant::<1>(0.02, 0.05);
    plant.lock().unwrap().follow_clock(clock.shared());
    (clock, SharedMotor(plant))
}

fn on_the_sim_plant(burst_periods: u32, safety: SafetyConfig) -> Outcome {
    let (clock, plant) = plant_on_virtual_time();
    let mut motor = Recording {
        inner: plant.clone(),
        written: Vec::with_capacity(400),
    };
    let (report, ..) = run_loop_with(
        &clock,
        &config(300),
        &mut SimSensor::new(plant.0.clone()),
        &mut motor,
        &mut script(burst_periods, Some(&clock)),
        &mut Watchdog::new(safety),
        &mut |_| [0.0],
        &StopFlag::new(),
    );
    Outcome {
        report,
        written: motor.written,
    }
}

fn against_sim_odrive(burst_periods: u32, safety: SafetyConfig) -> (Outcome, Option<Instant>) {
    let mut rig = SimRig::<1>::build(RigConfig::default(), 1).expect("fits");
    let world = rig.world.clone();
    let mut motor = Recording {
        inner: rig.motor,
        written: Vec::with_capacity(400),
    };
    let (report, ..) = run_loop_with(
        &world,
        &config(300),
        &mut rig.sensor,
        &mut motor,
        &mut script_on(burst_periods, None, Some(&world)),
        &mut Watchdog::new(safety),
        &mut |_| [0.0],
        &StopFlag::new(),
    );
    world.run_until(world.now() + Duration::from_millis(20));
    (
        Outcome {
            report,
            written: motor.written,
        },
        world.estop_times()[0],
    )
}

fn assert_held_and_alerted(o: &Outcome) {
    let r = &o.report;
    assert_eq!(r.estop_reason, None, "{}", r.summary);
    assert!(
        r.stats.longest_overrun_streak >= 2,
        "the injected burst overran: {}",
        r.summary
    );
    assert!(r.stats.held_cycles >= 1, "{}", r.summary);
    let (repeated, held) = (o.repeated(), r.stats.held_cycles);
    assert!(
        repeated <= held && repeated + r.stats.coalesced_writes >= held,
        "each held cycle re-sent the previous command or was coalesced, and nothing else re-sent: {repeated} repeats, {held} held, {} coalesced",
        r.stats.coalesced_writes
    );
    let alerts = evaluate(&r.summary, &AlertRules::for_period(PERIOD));
    assert!(
        alerts
            .iter()
            .any(|a| a.rule == "overrun_hold" && a.value == r.stats.held_cycles as f64),
        "{alerts:?}"
    );
    let line = r.to_jsonl("demo", &HostInfo::detect());
    let v: serde_json::Value = serde_json::from_str(&line).unwrap();
    assert_eq!(v["schema"], "control.loop_report/1");
    assert_eq!(v["held_cycles"].as_u64(), Some(r.stats.held_cycles));
    assert_eq!(
        v["longest_overrun_streak"].as_u64(),
        Some(r.stats.longest_overrun_streak)
    );
}

fn assert_estopped_for_overruns(o: &Outcome) {
    let r = &o.report;
    assert_eq!(
        r.estop_reason,
        Some(EstopReason::DeadlineMisses),
        "{}",
        r.summary
    );
    assert!(r.stats.longest_overrun_streak > 3, "{}", r.summary);
    let v: serde_json::Value =
        serde_json::from_str(&r.to_jsonl("demo", &HostInfo::detect())).unwrap();
    assert_eq!(v["estop_reason"], "DeadlineMisses");
}

#[test]
fn a_deadline_estop_reaches_the_motor_even_though_the_loop_ends_on_it() {
    let (clock, plant) = plant_on_virtual_time();
    let mut motor = plant.clone();
    let (report, ..) = run_loop_with(
        &clock,
        &config(300),
        &mut SimSensor::new(plant.0.clone()),
        &mut motor,
        &mut script(12, Some(&clock)),
        &mut Watchdog::new(policy(2, 3)),
        &mut |_| [0.0],
        &StopFlag::new(),
    );
    assert_eq!(report.estop_reason, Some(EstopReason::DeadlineMisses));
    assert!(plant.0.lock().unwrap().estopped, "the motor was told");
    assert!(report.estop_cycle.is_some());
}

#[test]
fn a_burst_of_overruns_holds_the_last_command_and_alerts_without_estop_on_the_sim_plant() {
    assert_held_and_alerted(&on_the_sim_plant(4, policy(2, 1000)));
}

#[test]
fn overruns_beyond_m_estop_on_the_sim_plant() {
    assert_estopped_for_overruns(&on_the_sim_plant(12, policy(2, 3)));
}

#[test]
fn a_burst_of_overruns_holds_and_alerts_against_the_simulated_odrive() {
    let (outcome, estop_frame) = against_sim_odrive(4, policy(2, 1000));
    assert_held_and_alerted(&outcome);
    assert!(estop_frame.is_none(), "the drive saw no e-stop");
}

#[test]
fn overruns_beyond_m_estop_the_simulated_odrive() {
    let (outcome, estop_frame) = against_sim_odrive(12, policy(2, 3));
    assert_estopped_for_overruns(&outcome);
    assert!(estop_frame.is_some(), "the Estop frame reached the drive");
}

/// Runs 300 cycles at 250 Hz (4 ms) on virtual time with one stall of `stall` injected in the controller of cycle 100.
fn one_stall(stall: Duration) -> LoopReport {
    let (clock, plant) = plant_on_virtual_time();
    let mut motor = plant.clone();
    let mut controller = Script {
        calls: 0,
        slow: 100..101,
        delay: stall,
        clock: Some(clock.clone()),
        world: None,
    };
    let cfg = LoopConfig {
        hz: 250.0,
        duration: Duration::from_millis(1200),
        run_after_estop: false,
        ..Default::default()
    };
    run_loop_with(
        &clock,
        &cfg,
        &mut SimSensor::new(plant.0.clone()),
        &mut motor,
        &mut controller,
        &mut Watchdog::new(SafetyConfig::default()),
        &mut |_| [0.0],
        &StopFlag::new(),
    )
    .0
}

#[test]
fn one_stall_of_11_ms_counts_the_periods_it_swallowed_once_not_once_per_late_cycle() {
    let r = one_stall(Duration::from_millis(11));
    assert_eq!(r.deadline_misses, 2, "{}", r.summary);
    assert_eq!(r.estop_reason, None, "{}", r.summary);
}

#[test]
fn one_stall_of_24_ms_still_trips_the_consecutive_miss_limit() {
    let r = one_stall(Duration::from_millis(24));
    assert_eq!(
        r.estop_reason,
        Some(EstopReason::DeadlineMisses),
        "{}",
        r.summary
    );
}
