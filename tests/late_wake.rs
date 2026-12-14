//! What the loop does about a late wake, on virtual time at 1 kHz: a read that overshoots its poll timeout ends the cycle's reads at once (the read budget), so one late wake costs the periods it swallowed and no more; a stall counts one missed period per period it swallowed, so 5.9 ms passes and 6.1 ms is the watchdog's stop, the bound that stays.

use std::time::Duration;

use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::controller::Controller;
use quantum_control_core::read_budget::{Budgeted, READ_SHARE};
use quantum_control_core::safety::EstopReason;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};
use quantum_control_core::{
    run_loop_with, LoopConfig, LoopReport, SafetyConfig, StopFlag, Watchdog,
};

const PERIOD: Duration = Duration::from_millis(1);
const PER_READ: Duration = Duration::from_micros(250);

/// Every read brings a new frame and costs PER_READ, except read number 'late_read', whose poll returns 'overshoot' late.
struct Drive {
    clock: VirtualClock,
    reads: u64,
    late_read: u64,
    overshoot: Duration,
}

impl SensorInput<1> for Drive {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        self.reads += 1;
        self.clock.advance(PER_READ);
        if self.reads == self.late_read {
            self.clock.advance(self.overshoot);
        }
        Ok(Sample {
            values: [0.0],
            velocities: [0.0],
            captured_at: self.clock.now(),
            sequence: self.reads,
            torques: [0.0],
        })
    }
}

/// A controller that stalls the loop for 'stall' on call 'at'.
struct Stall {
    clock: VirtualClock,
    calls: u64,
    at: u64,
    stall: Duration,
}

impl Controller<1> for Stall {
    fn step(&mut self, _: &[f64; 1], _: &[f64; 1], _: &[f64; 1], _: f64) -> [f64; 1] {
        self.calls += 1;
        if self.calls == self.at {
            self.clock.advance(self.stall);
        }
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

fn run(budget: Duration, overshoot: Duration, stall: Duration) -> LoopReport {
    let clock = VirtualClock::new();
    let drive = Drive {
        clock: clock.clone(),
        reads: 0,
        late_read: 300,
        overshoot,
    };
    let mut sensor = Budgeted {
        inner: drive,
        clock: clock.clone(),
        budget,
        per_read: PER_READ,
        reads: 8,
    };
    let mut controller = Stall {
        clock: clock.clone(),
        calls: 0,
        at: 150,
        stall,
    };
    let config = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_millis(300),
        run_after_estop: false,
        ..Default::default()
    };
    let safety = SafetyConfig {
        sensor_timeout: Duration::from_secs(1),
        ..Default::default()
    };
    run_loop_with(
        &clock,
        &config,
        &mut sensor,
        &mut Sink,
        &mut controller,
        &mut Watchdog::new(safety),
        &mut |_| [0.0],
        &StopFlag::new(),
    )
    .0
}

#[test]
fn a_poll_that_returns_2_3_ms_late_ends_the_cycles_reads_and_costs_two_periods_not_more() {
    let overshoot = Duration::from_micros(2300);
    let budgeted = run(PERIOD.mul_f64(READ_SHARE), overshoot, Duration::ZERO);
    assert_eq!(budgeted.estop_reason, None, "{}", budgeted.summary);
    assert!(
        budgeted.stats.longest_overrun_streak <= 2,
        "{}",
        budgeted.summary
    );
    // The slow cycle took the late poll and nothing after it: the read before it (250 us) and the late one (250 us plus the overshoot).
    assert!(
        (2700.0..2900.0).contains(&budgeted.summary.exec_max_us),
        "{}",
        budgeted.summary.exec_max_us
    );
}

#[test]
fn a_stall_counts_the_periods_it_swallows_so_5_9_ms_passes_and_6_1_ms_is_the_watchdogs_stop() {
    let budget = PERIOD.mul_f64(READ_SHARE);
    let ok = run(budget, Duration::ZERO, Duration::from_micros(5400));
    assert_eq!(
        (ok.estop_reason, ok.stats.longest_overrun_streak),
        (None, 5),
        "{}",
        ok.summary
    );
    let stopped = run(budget, Duration::ZERO, Duration::from_micros(5900));
    assert_eq!(
        stopped.estop_reason,
        Some(EstopReason::DeadlineMisses),
        "{}",
        stopped.summary
    );
    assert!(stopped.stats.longest_overrun_streak >= 6);
}
