//! Per-CPU steal and softirq time and NET_RX counts read from /proc, so a jog's missed deadlines can be matched against the host taking a CPU away or serving interrupts on it.

use crate::report::{arr, epoch_s};
use crate::stats::StatsSummary;

/// One reading of the counters, one entry per CPU.
pub struct HostLoad {
    steal_ticks: Vec<u64>,
    softirq_ticks: Vec<u64>,
    net_rx: Vec<u64>,
}

impl HostLoad {
    /// Reads /proc/stat (ticks of 10 ms) and /proc/softirqs; None where they are missing.
    pub fn now() -> Option<Self> {
        let stat = std::fs::read_to_string("/proc/stat").ok()?;
        let (mut softirq_ticks, mut steal_ticks) = (Vec::new(), Vec::new());
        for line in stat
            .lines()
            .filter(|l| l.starts_with("cpu") && !l.starts_with("cpu "))
        {
            let f: Vec<u64> = line
                .split_whitespace()
                .skip(1)
                .filter_map(|v| v.parse().ok())
                .collect();
            softirq_ticks.push(*f.get(6)?);
            steal_ticks.push(*f.get(7)?);
        }
        let net_rx = std::fs::read_to_string("/proc/softirqs")
            .ok()?
            .lines()
            .find(|l| l.trim_start().starts_with("NET_RX:"))?
            .split_whitespace()
            .skip(1)
            .filter_map(|v| v.parse().ok())
            .collect();
        Some(Self {
            steal_ticks,
            softirq_ticks,
            net_rx,
        })
    }

    /// One jog_host JSON line: what each CPU gained since the earlier reading, next to the jog's worst wake lateness, longest overrun streak and the CPU the loop was pinned to.
    pub fn jog_line(
        &self,
        before: &Self,
        timing: &StatsSummary,
        pinned_cpu: Option<usize>,
        ok: bool,
    ) -> String {
        let diff = |a: &[u64], b: &[u64]| -> Vec<u64> {
            a.iter().zip(b).map(|(x, y)| x.saturating_sub(*y)).collect()
        };
        format!(
            r#"{{"ts":{:.3},"event":"jog_host","ok":{ok},"pinned_cpu":{},"steal_ticks":{},"softirq_ticks":{},"net_rx":{},"wake_max_all_us":{:.0},"longest_overrun_streak":{},"lateness_hist":{}}}"#,
            epoch_s(),
            pinned_cpu.map_or("null".to_string(), |c| c.to_string()),
            arr(&diff(&self.steal_ticks, &before.steal_ticks)),
            arr(&diff(&self.softirq_ticks, &before.softirq_ticks)),
            arr(&diff(&self.net_rx, &before.net_rx)),
            timing.wake_max_all_us,
            timing.longest_overrun_streak,
            arr(&timing.lateness),
        )
    }
}
