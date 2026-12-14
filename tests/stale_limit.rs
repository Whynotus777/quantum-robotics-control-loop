//! The drive-aware stale limit on virtual time at 1 kHz: a drive that reports every cycle is stopped about 5 ms after it goes silent, a drive that reports every 10 ms runs normally under the limit derived from its period (where a fixed 5-cycle limit would stop it) and is stopped about 30 ms after it goes silent, and the period is measured from the frames' arrival times.

use std::time::{Duration, Instant};

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::read_budget::{stale_limit, Budgeted, FeedbackPeriod, READ_SHARE};
use quantum_control_core::safety::EstopReason;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::{
    run_loop_with, LoopConfig, LoopReport, SafetyConfig, StopFlag, Watchdog,
};

const PERIOD: Duration = Duration::from_millis(1);
const PER_READ: Duration = Duration::from_micros(250);

/// A drive on virtual time: every read costs PER_READ and brings a new sample only when 'report' has passed since the last one; from 'silent_at' on it brings none.
struct Drive {
    clock: VirtualClock,
    t0: Instant,
    report: Duration,
    silent_at: Duration,
    last: Option<Sample<1>>,
}

impl SensorInput<1> for Drive {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        self.clock.advance(PER_READ);
        let now = self.clock.now();
        let alive = now.saturating_duration_since(self.t0) < self.silent_at;
        let due = self
            .last
            .is_none_or(|l| now.saturating_duration_since(l.captured_at) >= self.report);
        if (alive && due) || self.last.is_none() {
            let sequence = self.last.map_or(1, |l| l.sequence + 1);
            self.last = Some(Sample {
                values: [0.0],
                velocities: [0.0],
                captured_at: now,
                sequence,
                torques: [0.0],
            });
        }
        Ok(self.last.unwrap())
    }
}

struct Zero;
impl Controller<1> for Zero {
    fn step(&mut self, _: &[f64; 1], _: &[f64; 1], _: &[f64; 1], _: f64) -> [f64; 1] {
        [0.0]
    }
}

struct Sink;
impl MotorOutput<1> for Sink {
    fn write(&mut self, _: &[f64; 1]) -> Result<(), IoError> {
        Ok(())
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        Ok(())
    }
}

/// Two seconds of the loop against a drive reporting every 'report', silent from 'silent_ms', stopping on 'limit' of silence; returns the report and the cycle the drive went silent.
fn run(report: Duration, silent_ms: u64, limit: Duration) -> (LoopReport, u64) {
    let clock = VirtualClock::new();
    let drive = Drive {
        clock: clock.clone(),
        t0: clock.now(),
        report,
        silent_at: Duration::from_millis(silent_ms),
        last: None,
    };
    let mut sensor = Budgeted {
        inner: drive,
        clock: clock.clone(),
        budget: PERIOD.mul_f64(READ_SHARE),
        per_read: PER_READ,
        reads: 8,
    };
    let config = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_secs(2),
        run_after_estop: false,
        ..Default::default()
    };
    let safety = SafetyConfig {
        sensor_timeout: limit,
        ..Default::default()
    };
    let r = run_loop_with(
        &clock,
        &config,
        &mut sensor,
        &mut Sink,
        &mut Zero,
        &mut Watchdog::new(safety),
        &mut |_| [0.0],
        &StopFlag::new(),
    )
    .0;
    (r, silent_ms)
}

/// The period the jog would measure from the frames of a drive reporting every 'report'.
fn measured(report: Duration) -> Option<Duration> {
    let clock = VirtualClock::new();
    let mut drive = Drive {
        clock: clock.clone(),
        t0: clock.now(),
        report,
        silent_at: Duration::MAX,
        last: None,
    };
    let mut est = FeedbackPeriod::default();
    for _ in 0..400 {
        est.observe(drive.read().unwrap().captured_at);
    }
    est.period()
}

#[test]
fn the_limit_follows_the_drives_period_and_is_never_looser_than_30_ms() {
    assert_eq!(stale_limit(PERIOD, Some(PERIOD)), PERIOD * 5);
    assert_eq!(
        stale_limit(PERIOD, Some(Duration::from_millis(10))),
        Duration::from_millis(30)
    );
    assert_eq!(stale_limit(PERIOD, None), Duration::from_millis(30));
    assert_eq!(
        stale_limit(PERIOD, Some(Duration::from_millis(100))),
        Duration::from_millis(30)
    );
}

#[test]
fn the_period_is_the_median_gap_of_fresh_frames_and_unknown_until_enough_were_seen() {
    for ms in [1, 2, 10] {
        let got = measured(Duration::from_millis(ms)).unwrap();
        // Frames are noticed on the 250 us read grid.
        assert!(
            got >= Duration::from_millis(ms) && got <= Duration::from_millis(ms) + PER_READ,
            "{ms} ms: {got:?}"
        );
    }
    let mut est = FeedbackPeriod::default();
    let t = Instant::now();
    for i in 0..7 {
        est.observe(t + Duration::from_millis(i));
    }
    assert_eq!(est.period(), None, "6 gaps are too few");
    // One late frame does not move the median.
    for ms in [7, 8, 9, 10, 30, 31] {
        est.observe(t + Duration::from_millis(ms));
    }
    assert_eq!(est.period(), Some(Duration::from_millis(1)));
}

#[test]
fn a_drive_reporting_every_cycle_is_stopped_within_5_cycles_of_going_silent() {
    let limit = stale_limit(PERIOD, measured(PERIOD));
    let (ok, _) = run(PERIOD, 10_000, limit);
    assert_eq!(
        (ok.estop_reason, ok.deadline_misses),
        (None, 0),
        "{}",
        ok.summary
    );
    let (r, silent_ms) = run(PERIOD, 500, limit);
    assert_eq!(
        r.estop_reason,
        Some(EstopReason::StaleSensor),
        "{}",
        r.summary
    );
    let after = r.estop_cycle.unwrap().saturating_sub(silent_ms);
    assert!(
        (4..=7).contains(&after),
        "stopped {after} cycles after the silence began"
    );
}

#[test]
fn a_drive_reporting_every_10_ms_runs_under_its_derived_limit_and_a_fixed_5_cycles_would_stop_it() {
    let slow = Duration::from_millis(10);
    let limit = stale_limit(PERIOD, measured(slow));
    assert_eq!(limit, Duration::from_millis(30));
    let (ok, _) = run(slow, 10_000, limit);
    assert_eq!(
        (ok.estop_reason, ok.deadline_misses),
        (None, 0),
        "{}",
        ok.summary
    );
    let (fixed, _) = run(slow, 10_000, PERIOD * 5);
    assert_eq!(
        fixed.estop_reason,
        Some(EstopReason::StaleSensor),
        "a fixed 5 ms limit stops a healthy 10 ms drive"
    );
}

#[test]
fn a_slow_drive_that_goes_silent_is_stopped_within_its_limit() {
    let slow = Duration::from_millis(10);
    let limit = stale_limit(PERIOD, measured(slow));
    let (r, silent_ms) = run(slow, 500, limit);
    assert_eq!(
        r.estop_reason,
        Some(EstopReason::StaleSensor),
        "{}",
        r.summary
    );
    let after = r.estop_cycle.unwrap().saturating_sub(silent_ms);
    // The last frame was up to one period before the silence was noticed; the stop comes within the 30 ms limit plus that and a cycle.
    assert!(
        after <= 30 + 10 + 2,
        "stopped {after} ms after the silence began"
    );
    assert!(after >= 20, "not before the limit: {after} ms");
}
