//! The read budget on virtual time at 1 kHz: a drive whose replies keep trickling in overruns the loop into a deadline-miss stop without the budget and causes no overrun with it, and a silent drive is stopped for stale feedback within the 5-cycle limit, no later than the overrun watchdog stops the trickle today.

use std::time::Duration;

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::read_budget::{Budgeted, READ_SHARE, STALE_CYCLES};
use quantum_control_core::safety::EstopReason;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::{
    run_loop_with, LoopConfig, LoopReport, SafetyConfig, StopFlag, Watchdog,
};

const PERIOD: Duration = Duration::from_millis(1);
/// Each read waits this long, as the jog's CAN sensor does (a quarter period).
const PER_READ: Duration = Duration::from_micros(250);
/// Reads per cycle, as the jog's burst.
const READS: usize = 8;

/// A drive on virtual time: every read costs PER_READ; 'trickle' brings a new sample on every read (frames keep arriving), otherwise the drive went silent at 'silent_at' and reads return its last sample.
struct Drive {
    clock: VirtualClock,
    sequence: u64,
    trickle: bool,
    silent_at: Duration,
    t0: std::time::Instant,
    last: Option<Sample<1>>,
}

impl SensorInput<1> for Drive {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        self.clock.advance(PER_READ);
        let now = self.clock.now();
        if self.trickle
            || now.saturating_duration_since(self.t0) < self.silent_at
            || self.last.is_none()
        {
            self.sequence += 1;
            self.last = Some(Sample {
                values: [0.0],
                velocities: [0.0],
                captured_at: now,
                sequence: self.sequence,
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

/// One second at 1 kHz; 'budgeted' wraps the drive in the read budget; 'stale' is the stale-feedback limit.
fn run(trickle: bool, silent_at: Duration, budgeted: bool, stale: Duration) -> LoopReport {
    let clock = VirtualClock::new();
    let drive = Drive {
        clock: clock.clone(),
        sequence: 0,
        trickle,
        silent_at,
        t0: clock.now(),
        last: None,
    };
    let budget = if budgeted {
        PERIOD.mul_f64(READ_SHARE)
    } else {
        Duration::MAX / 2
    };
    let mut sensor = Budgeted {
        inner: drive,
        clock: clock.clone(),
        budget,
        per_read: PER_READ,
        reads: READS,
    };
    let config = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_secs(1),
        run_after_estop: false,
        ..Default::default()
    };
    let safety = SafetyConfig {
        sensor_timeout: stale,
        ..Default::default()
    };
    run_loop_with(
        &clock,
        &config,
        &mut sensor,
        &mut Sink,
        &mut Zero,
        &mut Watchdog::new(safety),
        &mut |_| [0.0],
        &StopFlag::new(),
    )
    .0
}

const TODAY_STALE: Duration = Duration::from_millis(30);

#[test]
fn a_trickling_drive_overruns_into_a_stop_without_the_budget_and_never_overruns_with_it() {
    let today = run(true, Duration::MAX, false, TODAY_STALE);
    assert_eq!(
        today.estop_reason,
        Some(EstopReason::DeadlineMisses),
        "{}",
        today.summary
    );
    let budgeted = run(true, Duration::MAX, true, PERIOD * STALE_CYCLES);
    assert_eq!(budgeted.estop_reason, None, "{}", budgeted.summary);
    assert_eq!((budgeted.deadline_misses, budgeted.stats.cycles), (0, 1000));
}

#[test]
fn a_silent_drive_is_stopped_for_stale_feedback_no_later_than_the_overrun_watchdog_stops_today() {
    // Today's overrun stop: the trickling drive stalls the loop from the first cycle; the cycle it is stopped in.
    let overrun_stop = run(true, Duration::MAX, false, TODAY_STALE)
        .estop_cycle
        .unwrap();
    // With the budget the drive goes silent at 100 ms; the stale limit is STALE_CYCLES periods.
    let r = run(
        false,
        Duration::from_millis(100),
        true,
        PERIOD * STALE_CYCLES,
    );
    assert_eq!(
        r.estop_reason,
        Some(EstopReason::StaleSensor),
        "{}",
        r.summary
    );
    let stop_after = r.estop_cycle.unwrap() - 100;
    println!("silent drive stopped {stop_after} cycles after its last frame; the overrun watchdog stops a stalled loop in cycle {overrun_stop}, {:?} in", run(true, Duration::MAX, false, TODAY_STALE).elapsed);
    assert!(
        stop_after <= u64::from(STALE_CYCLES) + 1,
        "stopped {stop_after} cycles after the silence"
    );
    // Each of today's stalled cycles takes 2 ms (8 reads of 250 us), so the overrun stop in cycle k is k * 2 ms in: the stale stop is no slower.
    assert!(
        stop_after as f64 <= overrun_stop as f64 * 2.0 + 1.0,
        "{stop_after} against {overrun_stop}"
    );
    assert_eq!(r.deadline_misses, 0);
}
