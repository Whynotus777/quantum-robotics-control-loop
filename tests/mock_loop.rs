//! Deterministic loop tests on scripted I/O with exact assertions on e-stop counts and writes, catching logic regressions that timing-based tests cannot.
//!
//! Only timing-independent quantities are asserted exactly; wall-clock-dependent ones use loose bounds.

use std::time::{Duration, Instant};

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::safety::{EstopReason, SafetyConfig, SafetyState, Watchdog};
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::{
    run_loop, run_loop_with, LoopConfig, LoopReport, PdController, StopFlag,
};

/// Safety config that never e-stops on late cycles, so these tests check the behaviour they
/// target even when a busy machine delays wake-ups (deadline-miss e-stops have their own tests).
fn tolerant() -> SafetyConfig {
    SafetyConfig {
        max_consecutive_overruns: u64::MAX,
        ..Default::default()
    }
}

/// Scripted 1-joint sensor. Position is always 0; behaviour is driven by flags.
struct ScriptSensor {
    reads: u64,
    freeze_after: Option<u64>,
    fail_always: bool,
    /// Read indices during which the sensor repeats its last sample (no new data).
    stall: Option<std::ops::Range<u64>>,
    /// How old each fresh sample already is when it is read (acquisition latency).
    latency: Duration,
    /// The clock the loop runs on, so sample times and loop time agree.
    clock: VirtualClock,
    /// Stamp samples with the system clock, for the one test that runs the loop on it.
    wall: bool,
    frozen: Option<Sample<1>>,
}

impl ScriptSensor {
    fn healthy() -> Self {
        Self {
            reads: 0,
            freeze_after: None,
            fail_always: false,
            stall: None,
            latency: Duration::ZERO,
            clock: VirtualClock::new(),
            wall: false,
            frozen: None,
        }
    }
    fn freezing_after(n: u64) -> Self {
        Self {
            freeze_after: Some(n),
            ..Self::healthy()
        }
    }
    fn failing() -> Self {
        Self {
            fail_always: true,
            ..Self::healthy()
        }
    }
}

impl SensorInput<1> for ScriptSensor {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        if self.fail_always {
            return Err(IoError {
                kind: "scripted read failure",
            });
        }
        if let (Some(n), Some(s)) = (self.freeze_after, self.frozen) {
            if self.reads >= n {
                self.reads += 1;
                return Ok(s); // same sequence number, old timestamp
            }
        }
        if let (Some(range), Some(s)) = (&self.stall, self.frozen) {
            if range.contains(&self.reads) {
                self.reads += 1;
                return Ok(s);
            }
        }
        self.reads += 1;
        let s = Sample {
            values: [0.0],
            velocities: [0.0],
            captured_at: if self.wall {
                Instant::now()
            } else {
                self.clock.now()
            } - self.latency,
            sequence: self.reads,
            torques: [f64::NAN; 1],
        };
        self.frozen = Some(s);
        Ok(s)
    }
}

/// Motor that records every command and counts e-stop calls.
#[derive(Default)]
struct RecordingMotor {
    writes: Vec<[f64; 1]>,
    estops: u32,
    fail_after_writes: Option<usize>,
}

impl MotorOutput<1> for RecordingMotor {
    fn write(&mut self, command: &[f64; 1]) -> Result<(), IoError> {
        if self
            .fail_after_writes
            .is_some_and(|n| self.writes.len() >= n)
        {
            return Err(IoError {
                kind: "scripted write failure",
            });
        }
        self.writes.push(*command);
        Ok(())
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.estops += 1;
        Ok(())
    }
}

/// Controller that returns a fixed command and counts how often it is called.
struct ConstController {
    value: f64,
    calls: u64,
}

impl Controller<1> for ConstController {
    fn step(&mut self, _m: &[f64; 1], _v: &[f64; 1], _t: &[f64; 1], _dt: f64) -> [f64; 1] {
        self.calls += 1;
        [self.value]
    }
}

/// 200 Hz (5 ms period) keeps the tests quick and leaves plenty of headroom per cycle.
fn cfg(duration_ms: u64) -> LoopConfig {
    LoopConfig {
        hz: 200.0,
        duration: Duration::from_millis(duration_ms),
        ..Default::default()
    }
}

fn run(
    cfg: &LoopConfig,
    sensor: &mut ScriptSensor,
    motor: &mut RecordingMotor,
    controller: &mut ConstController,
    safety: SafetyConfig,
) -> LoopReport {
    let mut wd = Watchdog::<1>::new(safety);
    let mut sp = |_t: Duration| [1.0];
    let clock = sensor.clock.clone();
    run_loop_with(
        &clock,
        cfg,
        sensor,
        motor,
        controller,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    )
    .0
}

#[test]
fn runs_the_expected_number_of_cycles_and_writes_every_cycle() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::healthy(),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let r = run(&cfg(200), &mut s, &mut m, &mut c, tolerant());
    assert_eq!(r.stats.cycles, 40);
    assert_eq!(m.writes.len(), 40);
    assert_eq!(c.calls, 40);
    assert_eq!(m.estops, 0);
    assert_eq!(r.final_safety, SafetyState::Running);
    assert_eq!(r.estop_reason, None);
    assert_eq!(r.estop_cycle, None);
}

#[test]
fn preset_stop_flag_runs_zero_cycles() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::healthy(),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let stop = StopFlag::new();
    stop.stop();
    let clock = s.clock.clone();
    let (r, last_cmd, last_pos) = run_loop_with(
        &clock,
        &cfg(200),
        &mut s,
        &mut m,
        &mut c,
        &mut wd,
        &mut sp,
        &stop,
    );
    assert_eq!(r.stats.cycles, 0);
    assert!(m.writes.is_empty());
    assert_eq!(m.estops, 0);
    assert_eq!(last_cmd, [0.0]);
    assert!(last_pos.is_none());
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn stop_flag_set_from_another_thread_ends_the_loop_early() {
    let (mut s, mut m, mut c) = (
        ScriptSensor {
            wall: true,
            ..ScriptSensor::healthy()
        },
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let stop = StopFlag::new();
    let remote = stop.clone();
    let t = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(50));
        remote.stop();
    });
    let long = cfg(5000); // would be 1000 cycles
    let (r, ..) = run_loop(&long, &mut s, &mut m, &mut c, &mut wd, &mut sp, &stop);
    t.join().unwrap();
    assert!(
        r.stats.cycles > 0 && r.stats.cycles < 500,
        "cycles {}",
        r.stats.cycles
    );
    assert!(r.elapsed < Duration::from_secs(2));
    assert_eq!(
        r.final_safety,
        SafetyState::Running,
        "a cooperative stop is not an e-stop"
    );
}

#[test]
fn frozen_sensor_estops_once_and_all_writes_stop() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::freezing_after(20),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let r = run(&cfg(400), &mut s, &mut m, &mut c, tolerant());
    assert_eq!(r.final_safety, SafetyState::Estopped);
    assert_eq!(r.estop_reason, Some(EstopReason::StaleSensor));
    let at = r.estop_cycle.expect("e-stop cycle") as usize;
    assert!((20..=32).contains(&at), "e-stop at cycle {at}");
    assert_eq!(m.estops, 1, "emergency_stop must be called exactly once");
    assert_eq!(m.writes.len(), at, "no writes at or after the e-stop cycle");
    assert_eq!(c.calls as usize, at, "controller is not run once e-stopped");
    assert_eq!(
        r.stats.cycles, 80,
        "run_after_estop keeps cycling to the end"
    );
}

#[test]
fn run_after_estop_false_exits_at_the_estop_cycle() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::freezing_after(20),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let mut config = cfg(400);
    config.run_after_estop = false;
    let r = run(&config, &mut s, &mut m, &mut c, tolerant());
    assert_eq!(r.estop_reason, Some(EstopReason::StaleSensor));
    assert_eq!(r.stats.cycles, r.estop_cycle.unwrap() + 1);
    assert_eq!(m.estops, 1);
}

#[test]
fn sensor_read_error_estops_once_without_any_write() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::failing(),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let r = run(&cfg(100), &mut s, &mut m, &mut c, tolerant());
    assert_eq!(r.estop_reason, Some(EstopReason::SensorError));
    assert_eq!(r.estop_cycle, Some(0));
    assert_eq!(m.estops, 1);
    assert!(m.writes.is_empty());
    assert_eq!(c.calls, 0);
}

#[test]
fn motor_write_error_estops_once() {
    let mut m = RecordingMotor {
        fail_after_writes: Some(5),
        ..Default::default()
    };
    let (mut s, mut c) = (
        ScriptSensor::healthy(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let r = run(&cfg(200), &mut s, &mut m, &mut c, tolerant());
    assert_eq!(r.estop_reason, Some(EstopReason::MotorError));
    assert_eq!(r.estop_cycle, Some(5));
    assert_eq!(m.writes.len(), 5);
    assert_eq!(m.estops, 1);
}

#[test]
fn non_finite_controller_output_is_never_written() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let (mut s, mut m, mut c) = (
            ScriptSensor::healthy(),
            RecordingMotor::default(),
            ConstController {
                value: bad,
                calls: 0,
            },
        );
        let r = run(&cfg(100), &mut s, &mut m, &mut c, tolerant());
        assert_eq!(
            r.estop_reason,
            Some(EstopReason::NonFiniteCommand),
            "value {bad}"
        );
        assert!(m.writes.is_empty(), "value {bad}");
        assert_eq!(m.estops, 1, "value {bad}");
    }
}

#[test]
fn commands_reaching_the_motor_respect_magnitude_and_slew_limits() {
    let safety = SafetyConfig {
        max_command: 3.0,
        max_delta_per_cycle: 0.5,
        ..tolerant()
    };
    let (mut s, mut m, mut c) = (
        ScriptSensor::healthy(),
        RecordingMotor::default(),
        ConstController {
            value: 1000.0,
            calls: 0,
        },
    );
    let r = run(&cfg(200), &mut s, &mut m, &mut c, safety);
    assert_eq!(r.final_safety, SafetyState::Running);
    assert_eq!(m.writes.len(), 40);
    let mut prev = 0.0;
    for w in &m.writes {
        assert!(w[0].abs() <= 3.0 + 1e-12);
        assert!(
            (w[0] - prev).abs() <= 0.5 + 1e-12,
            "slew {} -> {}",
            prev,
            w[0]
        );
        prev = w[0];
    }
    assert_eq!(
        m.writes.last().unwrap()[0],
        3.0,
        "ramps up to the magnitude limit"
    );
    assert_eq!(r.clamps, 40, "every cycle was clamped");
}

#[test]
fn estopped_loop_reports_a_zero_last_command() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::freezing_after(10),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let clock = s.clock.clone();
    let (r, last_cmd, _) = run_loop_with(
        &clock,
        &cfg(300),
        &mut s,
        &mut m,
        &mut c,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(r.final_safety, SafetyState::Estopped);
    assert_eq!(last_cmd, [0.0]);
    assert_eq!(
        wd.state(),
        SafetyState::Estopped,
        "e-stop stays latched after the loop returns"
    );
}

#[test]
fn setpoint_source_is_called_once_per_cycle_with_non_decreasing_time() {
    let (mut s, mut m, mut c) = (
        ScriptSensor::healthy(),
        RecordingMotor::default(),
        ConstController {
            value: 0.0,
            calls: 0,
        },
    );
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut times: Vec<Duration> = Vec::new();
    let mut sp = |t: Duration| {
        times.push(t);
        [0.0]
    };
    let clock = s.clock.clone();
    let (r, ..) = run_loop_with(
        &clock,
        &cfg(100),
        &mut s,
        &mut m,
        &mut c,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(times.len() as u64, r.stats.cycles);
    assert!(times.windows(2).all(|w| w[0] <= w[1]));
}

#[test]
fn full_telemetry_channel_never_stalls_the_loop() {
    let (tx, mut rx) = tokio::sync::mpsc::channel(4);
    let (mut s, mut m, mut c) = (
        ScriptSensor::healthy(),
        RecordingMotor::default(),
        ConstController {
            value: 0.5,
            calls: 0,
        },
    );
    let mut config = cfg(200);
    config.telemetry = Some(tx);
    let r = run(&config, &mut s, &mut m, &mut c, tolerant());
    assert_eq!(
        r.stats.cycles, 40,
        "loop ran to completion with nobody draining the channel"
    );
    let mut received = 0;
    while rx.try_recv().is_ok() {
        received += 1;
    }
    assert_eq!(
        received, 4,
        "only the channel capacity is kept; the rest are dropped"
    );
}

#[test]
fn pd_controller_in_the_loop_pushes_toward_the_target() {
    // With a sensor stuck at 0 and a target of 1, PD output is kp * 1 (velocity is 0),
    // limited by the slew limit on the way up.
    let mut s = ScriptSensor::healthy();
    let mut m = RecordingMotor::default();
    let mut pd = PdController::<1>::uniform(0.8, 0.1);
    let mut wd = Watchdog::<1>::new(tolerant());
    let mut sp = |_t: Duration| [1.0];
    let clock = s.clock.clone();
    let _ = run_loop_with(
        &clock,
        &cfg(100),
        &mut s,
        &mut m,
        &mut pd,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert!(!m.writes.is_empty());
    assert!(
        m.writes.iter().all(|w| (w[0] - 0.8).abs() < 1e-12),
        "{:?}",
        &m.writes[..3]
    );
}

#[test]
fn a_sensor_stall_shorter_than_the_timeout_is_tolerated_and_a_longer_one_is_not() {
    // At 200 Hz, 3 stalled reads leave the data ~15 ms old; 8 leave it ~40 ms old.
    let safety = SafetyConfig {
        sensor_timeout: Duration::from_millis(30),
        ..tolerant()
    };
    for (stall, expect_estop) in [(3u64, false), (8, true)] {
        let mut s = ScriptSensor::healthy();
        s.stall = Some(10..10 + stall);
        let (mut m, mut c) = (
            RecordingMotor::default(),
            ConstController {
                value: 0.5,
                calls: 0,
            },
        );
        let r = run(&cfg(300), &mut s, &mut m, &mut c, safety);
        assert_eq!(
            r.estop_reason.is_some(),
            expect_estop,
            "stall of {stall} reads"
        );
        if !expect_estop {
            assert_eq!(m.writes.len(), 60, "loop kept actuating through the stall");
        }
    }
}

proptest::proptest! {
    #![proptest_config(proptest::prelude::ProptestConfig::with_cases(12))]

    /// Wherever the sensor freezes, the loop e-stops exactly once, shortly afterwards, and
    /// the motor sees no write at or after the e-stop cycle.
    #[test]
    fn freezing_at_any_point_estops_once_and_cleanly(freeze_after in 5u64..40) {
        let (mut s, mut m, mut c) = (
            ScriptSensor::freezing_after(freeze_after),
            RecordingMotor::default(),
            ConstController { value: 0.5, calls: 0 },
        );
        let r = run(&cfg(500), &mut s, &mut m, &mut c, tolerant());
        let at = r.estop_cycle.expect("sensor froze, loop must e-stop");
        proptest::prop_assert_eq!(r.estop_reason, Some(EstopReason::StaleSensor));
        proptest::prop_assert!((freeze_after..=freeze_after + 12).contains(&at), "freeze {} stop {}", freeze_after, at);
        proptest::prop_assert_eq!(m.estops, 1);
        proptest::prop_assert_eq!(m.writes.len() as u64, at);
    }
}

#[test]
fn acquisition_latency_counts_against_sensor_freshness() {
    // Every sample is already `latency` old when read, so latency above the 10 ms timeout is
    // indistinguishable from a stale sensor, while latency below it is tolerated.
    for (latency_ms, expect_estop) in [(4u64, false), (20, true)] {
        let mut s = ScriptSensor::healthy();
        s.latency = Duration::from_millis(latency_ms);
        let (mut m, mut c) = (
            RecordingMotor::default(),
            ConstController {
                value: 0.5,
                calls: 0,
            },
        );
        let r = run(&cfg(100), &mut s, &mut m, &mut c, tolerant());
        assert_eq!(
            r.estop_reason,
            expect_estop.then_some(EstopReason::StaleSensor),
            "latency {latency_ms} ms"
        );
    }
}

/// Controller whose work takes longer than the loop period.
struct SlowController(Duration, VirtualClock);

impl Controller<1> for SlowController {
    fn step(&mut self, _m: &[f64; 1], _v: &[f64; 1], _t: &[f64; 1], _dt: f64) -> [f64; 1] {
        self.1.advance(self.0);
        [0.5]
    }
}

#[test]
fn a_controller_slower_than_the_period_trips_the_deadline_miss_estop() {
    // 8 ms of work in a 5 ms period: every cycle overruns, so the sixth consecutive miss
    // (more than the default limit of 5) latches an e-stop; the next cycle acts on it.
    let (mut s, mut m) = (ScriptSensor::healthy(), RecordingMotor::default());
    let mut c = SlowController(Duration::from_millis(8), s.clock.clone());
    let mut wd = Watchdog::<1>::new(SafetyConfig::default());
    let mut sp = |_t: Duration| [1.0];
    let clock = s.clock.clone();
    let (r, ..) = run_loop_with(
        &clock,
        &cfg(300),
        &mut s,
        &mut m,
        &mut c,
        &mut wd,
        &mut sp,
        &StopFlag::new(),
    );
    assert_eq!(r.estop_reason, Some(EstopReason::DeadlineMisses));
    assert_eq!(r.estop_cycle, Some(6));
    assert_eq!(
        m.writes.len(),
        6,
        "cycles 0..=5 actuated, nothing after the e-stop"
    );
    assert_eq!(m.estops, 1);
    assert!(r.deadline_misses >= 6);
}
