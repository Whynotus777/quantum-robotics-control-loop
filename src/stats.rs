//! Per-cycle jitter, execution-time and overrun accounting into pre-sized buffers, so the loop measures its own timing without allocating.

use std::time::Duration;

/// Upper edges (ns) of the release-lateness histogram buckets; the last bucket holds everything above the last edge.
pub const LATENESS_EDGES_NS: [u64; 4] = [10_000, 50_000, 200_000, 1_000_000];
pub const BUCKETS: usize = LATENESS_EDGES_NS.len() + 1;

/// Index of the histogram bucket a release lateness falls in.
pub fn lateness_bucket(ns: u64) -> usize {
    LATENESS_EDGES_NS
        .iter()
        .position(|&edge| ns <= edge)
        .unwrap_or(BUCKETS - 1)
}

#[derive(Debug, Clone, Default)]
pub struct LoopStats {
    /// Wake-up latency relative to the scheduled release time (ns).
    pub jitter_ns: Vec<u64>,
    /// Time spent doing sensor->control->motor work (ns).
    pub exec_ns: Vec<u64>,
    /// Thread CPU time per cycle (ns); empty unless the loop ran with `cpu_time`.
    pub compute_ns: Vec<u64>,
    /// Cycles whose output was held at the last safe command by the overrun policy.
    pub held_cycles: u64,
    /// Longest run of consecutive overruns.
    pub longest_overrun_streak: u64,
    /// Catch-up cycles after a stall whose command was dropped because the cycle before it had just written one.
    pub coalesced_writes: u64,
    /// Cycles whose work finished after the next release time (deadline miss).
    pub overruns: u64,
    /// Cycles that started more than one period late (skipped releases).
    pub late_starts: u64,
    pub cycles: u64,
    /// Release lateness histogram: cycles whose wake was within 10 us, 50 us, 200 us, 1 ms, or later than 1 ms.
    pub lateness: [u64; BUCKETS],
    /// Longest time (ns) spent in each stage of a cycle: sense, control and safety, actuate.
    pub stage_max_ns: [u64; 3],
    /// Total time (ns) spent in each stage, for the mean.
    pub stage_sum_ns: [u64; 3],
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StatsSummary {
    pub cycles: u64,
    pub jitter_min_us: f64,
    pub jitter_p50_us: f64,
    pub jitter_p99_us: f64,
    pub jitter_p999_us: f64,
    pub jitter_max_us: f64,
    pub exec_p50_us: f64,
    pub exec_p99_us: f64,
    pub exec_max_us: f64,
    /// False unless thread CPU time was recorded; the `compute_*` fields are then zero.
    pub compute_measured: bool,
    pub compute_p50_us: f64,
    pub compute_p99_us: f64,
    pub compute_max_us: f64,
    pub held_cycles: u64,
    pub longest_overrun_streak: u64,
    pub coalesced_writes: u64,
    pub overruns: u64,
    pub late_starts: u64,
    /// Cycles per release-lateness bucket (edges in LATENESS_EDGES_NS), counted from cycle 0 so a stall in the warmup window shows.
    pub lateness: [u64; BUCKETS],
    /// Worst wake lateness over every cycle, warmup included, counting a wait that ran past its timeout ([crate::phase::wait_timed_out]).
    pub wake_max_all_us: f64,
    /// Mean microseconds per stage: sense, control and safety, actuate.
    pub stage_mean_us: [f64; 3],
    pub stage_max_us: [f64; 3],
}

fn pct(sorted: &[u64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() as f64 - 1.0) * p).round() as usize;
    sorted[idx] as f64 / 1000.0
}

/// An empty vector whose `n` slots are already backed by touched pages, so recording never page-faults in the loop.
fn prefaulted(n: usize) -> Vec<u64> {
    let mut v = Vec::with_capacity(n);
    v.resize(n, u64::MAX);
    std::hint::black_box(&mut v);
    v.clear();
    v
}

impl LoopStats {
    pub fn with_capacity(n: usize) -> Self {
        Self {
            jitter_ns: prefaulted(n),
            exec_ns: prefaulted(n),
            ..Default::default()
        }
    }

    /// Also record thread CPU time per cycle, in a buffer sized for `n` cycles.
    pub fn with_compute(mut self, n: usize) -> Self {
        self.compute_ns = prefaulted(n);
        self
    }

    pub fn record_compute(&mut self, cpu: Duration) {
        self.compute_ns.push(cpu.as_nanos() as u64);
    }

    pub fn record(&mut self, jitter: Duration, exec: Duration, period: Duration) {
        self.cycles += 1;
        self.jitter_ns.push(jitter.as_nanos() as u64);
        self.exec_ns.push(exec.as_nanos() as u64);
        if jitter + exec > period {
            self.overruns += 1;
        }
        if jitter >= period {
            self.late_starts += 1;
        }
        self.lateness[lateness_bucket(jitter.as_nanos() as u64)] += 1;
    }

    /// Adds one cycle's stage durations (sense, control and safety, actuate).
    pub fn record_stages(&mut self, stages: [Duration; 3]) {
        for (i, d) in stages.iter().enumerate() {
            let ns = d.as_nanos() as u64;
            self.stage_sum_ns[i] += ns;
            self.stage_max_ns[i] = self.stage_max_ns[i].max(ns);
        }
    }

    /// Skip the first `warmup` samples (cold caches / first-touch page faults).
    pub fn summary(&self, warmup: usize) -> StatsSummary {
        let w = warmup.min(self.jitter_ns.len());
        let mut j = self.jitter_ns[w..].to_vec();
        let mut e = self.exec_ns[w..].to_vec();
        let mut c = self.compute_ns[w.min(self.compute_ns.len())..].to_vec();
        j.sort_unstable();
        e.sort_unstable();
        c.sort_unstable();
        StatsSummary {
            cycles: self.cycles,
            jitter_min_us: j.first().map(|v| *v as f64 / 1000.0).unwrap_or(0.0),
            jitter_p50_us: pct(&j, 0.50),
            jitter_p99_us: pct(&j, 0.99),
            jitter_p999_us: pct(&j, 0.999),
            jitter_max_us: j.last().map(|v| *v as f64 / 1000.0).unwrap_or(0.0),
            exec_p50_us: pct(&e, 0.50),
            exec_p99_us: pct(&e, 0.99),
            exec_max_us: e.last().map(|v| *v as f64 / 1000.0).unwrap_or(0.0),
            compute_measured: !c.is_empty(),
            compute_p50_us: pct(&c, 0.50),
            compute_p99_us: pct(&c, 0.99),
            compute_max_us: c.last().map(|v| *v as f64 / 1000.0).unwrap_or(0.0),
            held_cycles: self.held_cycles,
            longest_overrun_streak: self.longest_overrun_streak,
            coalesced_writes: self.coalesced_writes,
            overruns: self.overruns,
            late_starts: self.late_starts,
            lateness: self.lateness,
            // The loop's own release lateness, or a wait that woke past its timeout if that was later: one number for both kinds of runner stall.
            wake_max_all_us: self
                .jitter_ns
                .iter()
                .max()
                .map_or(0.0, |v| *v as f64 / 1000.0)
                .max(crate::phase::summary().wait_late_max_us()),
            stage_mean_us: std::array::from_fn(|i| {
                self.stage_sum_ns[i] as f64 / self.cycles.max(1) as f64 / 1000.0
            }),
            stage_max_us: std::array::from_fn(|i| self.stage_max_ns[i] as f64 / 1000.0),
        }
    }
}

impl StatsSummary {
    /// One line of where a run's time went: the lateness histogram, the worst stage costs and the longest overrun streak, for a failure message.
    pub fn timing_brief(&self) -> String {
        format!(
            "lateness {:?} (edges {:?} ns), stage max us sense/control/actuate {:.0}/{:.0}/{:.0}, wake jitter max {:.0} us, longest overrun streak {}",
            self.lateness,
            LATENESS_EDGES_NS,
            self.stage_max_us[0],
            self.stage_max_us[1],
            self.stage_max_us[2],
            self.jitter_max_us,
            self.longest_overrun_streak
        )
    }
}

impl std::fmt::Display for StatsSummary {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        writeln!(f, "cycles            : {}", self.cycles)?;
        writeln!(
            f,
            "wake jitter  (us) : min {:.1}  p50 {:.1}  p99 {:.1}  p99.9 {:.1}  max {:.1}",
            self.jitter_min_us,
            self.jitter_p50_us,
            self.jitter_p99_us,
            self.jitter_p999_us,
            self.jitter_max_us
        )?;
        writeln!(
            f,
            "cycle exec   (us) : p50 {:.1}  p99 {:.1}  max {:.1}",
            self.exec_p50_us, self.exec_p99_us, self.exec_max_us
        )?;
        if self.compute_measured {
            writeln!(
                f,
                "cycle cpu    (us) : p50 {:.1}  p99 {:.1}  max {:.1}   (thread CPU time)",
                self.compute_p50_us, self.compute_p99_us, self.compute_max_us
            )?;
        }
        if self.longest_overrun_streak > 0 {
            writeln!(
                f,
                "overrun policy    : {} cycles held, longest streak {}, {} catch-up commands coalesced",
                self.held_cycles, self.longest_overrun_streak, self.coalesced_writes
            )?;
        }
        write!(
            f,
            "overruns          : {}   late starts (>= 1 period): {}",
            self.overruns, self.late_starts
        )
    }
}
