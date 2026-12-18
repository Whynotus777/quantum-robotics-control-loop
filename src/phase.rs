//! Where a control cycle's time goes (CAN send syscall, receive syscall, wait for a frame, everything else), kept in fixed thread-local counters so timing a cycle allocates nothing, with a max and a small histogram per phase the share of cycles over 70%, 90% and 100% of the period, and the full split of the slowest cycle, for naming the phase that stalls a missed deadline.

use std::cell::{Cell, RefCell};
use std::time::{Duration, Instant};

/// The timed phases; 'compute' is the rest of the cycle and is derived, not timed.
#[derive(Clone, Copy)]
pub enum Phase {
    /// The frame write.
    Send = 0,
    /// The nonblocking frame read once one is waiting.
    Recv = 1,
    /// The poll that blocks until a frame arrives or the timeout ends.
    Wait = 2,
}

const NAMES: [&str; 4] = ["send", "recv", "wait", "compute"];
/// Histogram edges (ns): a phase took up to 50 us, 500 us, 2 ms, or longer.
pub const EDGES_NS: [u64; 3] = [50_000, 500_000, 2_000_000];

/// One phase over a run.
#[derive(Clone, Copy, Default)]
struct Spread {
    max_ns: u64,
    hist: [u64; 4],
}

/// Everything since the last [reset].
#[derive(Clone, Copy, Default)]
pub struct Summary {
    phases: [Spread; 4],
    /// The slowest cycle: its total and the four phases' share of it (ns).
    worst: [u64; 5],
    /// Cycles that took more than 70%, 90% and 100% of the period, and all cycles.
    util: [u64; 4],
    /// Waits that ran out their timeout and then woke late: the worst lateness (ns) and how many were later than [OVERRUN_NS].
    wait_late_max_ns: u64,
    wait_overruns: u64,
}

thread_local! {
    static CYCLE: [Cell<u64>; 3] = const { [Cell::new(0), Cell::new(0), Cell::new(0)] };
    static RUN: RefCell<Summary> = const { RefCell::new(Summary { phases: [Spread { max_ns: 0, hist: [0; 4] }; 4], worst: [0; 5], util: [0; 4], wait_late_max_ns: 0, wait_overruns: 0 }) };
}

/// Runs 'f' and charges its duration to 'phase' for the current cycle.
pub fn timed<T>(phase: Phase, f: impl FnOnce() -> T) -> T {
    let start = Instant::now();
    let out = f();
    let ns = start.elapsed().as_nanos() as u64;
    CYCLE.with(|c| c[phase as usize].set(c[phase as usize].get() + ns));
    out
}

/// A timed-out wait woke this much past its timeout (ns) before it counts as an overrun: the histogram's last edge, 1 ms. Every ppoll that times out wakes a little late (CI runners: 20 to 70 us at worst over a 1.8k-cycle jog), so a lower line counts almost every cycle (1400 to 1870 of 1826 at 10 us); the runner stalls that stop a jog were 1 ms to 6.8 ms.
pub const OVERRUN_NS: u64 =
    crate::stats::LATENESS_EDGES_NS[crate::stats::LATENESS_EDGES_NS.len() - 1];

/// Records that a wait with 'timeout' ran 'took' before it returned empty-handed: a wake past the timeout is a stall of the runner, which the loop's own release lateness does not see when it happens inside the wait.
pub fn wait_timed_out(timeout: Duration, took: Duration) {
    let late = took.saturating_sub(timeout).as_nanos() as u64;
    RUN.with(|r| {
        let mut r = r.borrow_mut();
        r.wait_late_max_ns = r.wait_late_max_ns.max(late);
        r.wait_overruns += u64::from(late > OVERRUN_NS);
    });
}

/// Starts a cycle's accounting from zero.
pub fn start_cycle() {
    CYCLE.with(|c| c.iter().for_each(|p| p.set(0)));
}

/// Closes a cycle that took 'exec' of a 'period': the time not spent in a timed phase is its compute.
pub fn end_cycle(exec: Duration, period: Duration) {
    let exec = exec.as_nanos() as u64;
    let timed: [u64; 3] = CYCLE.with(|c| std::array::from_fn(|i| c[i].get()));
    let compute = exec.saturating_sub(timed.iter().sum());
    let split = [timed[0], timed[1], timed[2], compute];
    RUN.with(|r| {
        let mut r = r.borrow_mut();
        for (spread, ns) in r.phases.iter_mut().zip(split) {
            spread.max_ns = spread.max_ns.max(ns);
            spread.hist[EDGES_NS.iter().take_while(|e| ns > **e).count()] += 1;
        }
        let used = exec as f64 / period.as_nanos().max(1) as f64;
        r.util[3] += 1;
        for (count, share) in r.util.iter_mut().zip([0.7, 0.9, 1.0]) {
            *count += u64::from(used > share);
        }
        if exec > r.worst[0] {
            r.worst = [exec, split[0], split[1], split[2], split[3]];
        }
    });
}

/// Forgets what this thread has recorded.
pub fn reset() {
    RUN.with(|r| *r.borrow_mut() = Summary::default());
    start_cycle();
}

/// What this thread has recorded since [reset].
pub fn summary() -> Summary {
    RUN.with(|r| *r.borrow())
}

impl Summary {
    /// The longest wait (us) of the slowest cycle, and how far past its timeout any timed-out wait woke (us). A slowest-cycle wait far above that lateness ended because a frame arrived, not because a timed-out wait woke late.
    pub fn worst_wait_us(&self) -> u64 {
        self.worst[3] / 1000
    }

    /// The latest a timed-out wait woke past its timeout (us).
    pub fn wait_late_max_us(&self) -> f64 {
        self.wait_late_max_ns as f64 / 1000.0
    }

    /// How many timed-out waits woke more than [OVERRUN_NS] late.
    pub fn wait_overruns(&self) -> u64 {
        self.wait_overruns
    }

    /// The longest time any cycle spent in the named phase (us): send, recv, wait or compute.
    pub fn max_us(&self, name: &str) -> u64 {
        NAMES
            .iter()
            .position(|n| *n == name)
            .map_or(0, |i| self.phases[i].max_ns / 1000)
    }

    /// The slowest cycle's total time (ns).
    pub fn worst_cycle_ns(&self) -> u64 {
        self.worst[0]
    }

    /// The phase that took the most time in the slowest cycle, by name.
    pub fn worst_cycle_phase(&self) -> &'static str {
        let top = (1..5).max_by_key(|&i| self.worst[i]).unwrap_or(1);
        NAMES[top - 1]
    }

    /// The phases as one JSON object: per phase the max (us) and histogram, and the slowest cycle's split.
    pub fn json(&self) -> String {
        let phase = |i: usize| {
            format!(
                r#""{}":{{"max_us":{},"hist":{:?}}}"#,
                NAMES[i],
                self.phases[i].max_ns / 1000,
                self.phases[i].hist
            )
        };
        let w = self.worst.map(|ns| ns / 1000);
        format!(
            r#"{{"edges_us":[50,500,2000],{},{},{},{},"worst_cycle_us":{{"total":{},"send":{},"recv":{},"wait":{},"compute":{}}},"cycles":{},"over_70_pct":{},"over_90_pct":{},"over_100_pct":{},"wait_late_max_us":{},"wait_overruns":{}}}"#,
            phase(0),
            phase(1),
            phase(2),
            phase(3),
            w[0],
            w[1],
            w[2],
            w[3],
            w[4],
            self.util[3],
            self.util[0],
            self.util[1],
            self.util[2],
            self.wait_late_max_ns / 1000,
            self.wait_overruns
        )
    }
}

#[cfg(test)]
mod worst_wait_tests {
    use super::*;

    #[test]
    fn worst_wait_us_converts_the_slowest_cycles_nanosecond_wait_to_microseconds() {
        reset();
        // Slowest cycle: 7,018,000 ns total, of which 6,997,000 ns in the wait.
        start_cycle();
        CYCLE.with(|c| c[Phase::Wait as usize].set(6_997_000));
        end_cycle(Duration::from_nanos(7_018_000), Duration::from_millis(1));
        assert_eq!(summary().worst_wait_us(), 6997);
        // A later, faster cycle does not replace the slowest one.
        start_cycle();
        CYCLE.with(|c| c[Phase::Wait as usize].set(558_000));
        end_cycle(Duration::from_nanos(563_000), Duration::from_millis(1));
        assert_eq!(summary().worst_wait_us(), 6997);
        reset();
        assert_eq!(summary().worst_wait_us(), 0);
    }
}
