//! Per-CPU steal and softirq time and NET_RX counts read from /proc, so a jog's missed deadlines can be matched against the host taking a CPU away or serving interrupts on it.

use crate::report::{arr, epoch_s};
use crate::stats::StatsSummary;

/// A stop is the runner's when the loop's own compute (control and safety stage) stayed under this and a wake was later than [RUNNER_WAKE_US]: the time went to waiting, not to work.
const RUNNER_COMPUTE_US: f64 = 50.0;
const RUNNER_WAKE_US: f64 = 1000.0;

/// Whether a jog's timing shows the runner stalling rather than the controller running long: control stage max under 50 us and a worst wake (the loop's release lateness or a ppoll that woke past its timeout) over 1 ms.
pub fn runner_stalled(timing: &StatsSummary) -> bool {
    timing.stage_max_us[1] < RUNNER_COMPUTE_US && timing.wake_max_all_us > RUNNER_WAKE_US
}

/// How long each idle cycle's wait lasts: the jog's own per-read wait (0.25 / hz at 1 kHz).
const PROBE_WAIT: std::time::Duration = std::time::Duration::from_micros(250);

/// A sensor that waits in ppoll like the CAN read does, so a wake past that timeout shows in the same wake metric the jog reports.
struct PolledSensor<S>(S);

impl<S: crate::traits::SensorInput<1>> crate::traits::SensorInput<1> for PolledSensor<S> {
    fn read(&mut self) -> Result<crate::traits::Sample<1>, crate::traits::IoError> {
        let ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: PROBE_WAIT.subsec_nanos() as libc::c_long,
        };
        let started = std::time::Instant::now();
        // SAFETY: no descriptors are polled (nfds is zero), 'ts' is valid for the call and no signal mask changes.
        unsafe { libc::ppoll(std::ptr::null_mut(), 0, &ts, std::ptr::null()) };
        crate::phase::wait_timed_out(PROBE_WAIT, started.elapsed());
        self.0.read()
    }
}

/// Runs an idle 1 kHz loop on the real loop path (run_loop with its spin-tail wake, SCHED_FIFO where granted, each cycle waiting in ppoll) for 'duration' and returns its summary: the wake lateness the runner preflight and the readiness check judge a host by.
pub fn idle_wake_probe(duration: std::time::Duration) -> StatsSummary {
    use crate::sim::{shared_plant, SharedMotor, SimSensor};
    let plant = shared_plant::<1>(0.02, 0.05);
    let cfg = crate::LoopConfig {
        hz: 1000.0,
        duration,
        ..Default::default()
    };
    crate::run_loop(
        &cfg,
        &mut PolledSensor(SimSensor::new(plant.clone())),
        &mut SharedMotor(plant),
        &mut crate::PdController::<1>::uniform(1.0, 0.1),
        &mut crate::Watchdog::new(Default::default()),
        &mut |_| [0.0],
        &crate::StopFlag::new(),
    )
    .0
    .summary
}

/// One reading of the counters, one entry per CPU.
pub struct HostLoad {
    steal_ticks: Vec<u64>,
    softirq_ticks: Vec<u64>,
    net_rx: Vec<u64>,
    /// Nanoseconds the calling thread spent waiting for a CPU while runnable (/proc/thread-self/schedstat), None where the kernel does not keep it.
    run_delay_ns: Option<u64>,
    /// Involuntary context switches of the calling thread, None where /proc does not say.
    involuntary: Option<u64>,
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
        let schedstat: Vec<u64> = std::fs::read_to_string("/proc/thread-self/schedstat")
            .map(|t| {
                t.split_whitespace()
                    .filter_map(|v| v.parse().ok())
                    .collect()
            })
            .unwrap_or_default();
        let run_delay_ns = (schedstat.len() == 3 && schedstat[2] > 0).then(|| schedstat[1]);
        let involuntary = std::fs::read_to_string("/proc/thread-self/status")
            .ok()
            .and_then(|t| {
                t.lines()
                    .find_map(|l| l.strip_prefix("nonvoluntary_ctxt_switches:"))
                    .and_then(|v| v.trim().parse().ok())
            });
        Some(Self {
            steal_ticks,
            softirq_ticks,
            net_rx,
            run_delay_ns,
            involuntary,
        })
    }

    /// One jog_host JSON line: what each CPU gained since the earlier reading, next to the jog's worst wake lateness, longest overrun streak, per-phase cycle timing ([crate::phase]), the stop reason (null when the jog ran to the end) and the CPU the loop was pinned to.
    pub fn jog_line(
        &self,
        before: &Self,
        timing: &StatsSummary,
        phases: &crate::phase::Summary,
        pinned_cpu: Option<usize>,
        ok: bool,
        stop: Option<crate::safety::EstopReason>,
    ) -> String {
        let diff = |a: &[u64], b: &[u64]| -> Vec<u64> {
            a.iter().zip(b).map(|(x, y)| x.saturating_sub(*y)).collect()
        };
        format!(
            r#"{{"ts":{:.3},"event":"jog_host","ok":{ok},"pinned_cpu":{},"steal_ticks":{},"softirq_ticks":{},"net_rx":{},"wake_max_all_us":{:.0},"longest_overrun_streak":{},"lateness_hist":{},"thread_run_delay_us":{},"involuntary_switches":{},"stop":{},"phases":{}}}"#,
            epoch_s(),
            pinned_cpu.map_or("null".to_string(), |c| c.to_string()),
            arr(&diff(&self.steal_ticks, &before.steal_ticks)),
            arr(&diff(&self.softirq_ticks, &before.softirq_ticks)),
            arr(&diff(&self.net_rx, &before.net_rx)),
            timing.wake_max_all_us,
            timing.longest_overrun_streak,
            arr(&timing.lateness),
            self.run_delay_ns
                .zip(before.run_delay_ns)
                .map_or("null".to_string(), |(a, b)| (a.saturating_sub(b) / 1000)
                    .to_string()),
            self.involuntary
                .zip(before.involuntary)
                .map_or("null".to_string(), |(a, b)| a.saturating_sub(b).to_string()),
            stop.map_or("null".to_string(), |r| format!("\"{r:?}\"")),
            phases.json(),
        )
    }

    /// What the host did during the jog, in one line for a failure message, and whether it fits a host stall: [runner_stalled] (a wake over 1 ms, from the loop's release or a ppoll that woke late, with idle compute) without a second late release, the thread runnable for under 1 ms, no steal or softirq ticks on any CPU (docs/jog-deadline-stalls.md). A failure that fits is the virtual CPU not running beneath the guest; one that does not is for the code to explain.
    pub fn stall_brief(&self, before: &Self, timing: &StatsSummary) -> String {
        let gained = |a: &[u64], b: &[u64]| -> u64 {
            a.iter().zip(b).map(|(x, y)| x.saturating_sub(*y)).sum()
        };
        let steal = gained(&self.steal_ticks, &before.steal_ticks);
        let softirq = gained(&self.softirq_ticks, &before.softirq_ticks);
        let run_delay_us = self
            .run_delay_ns
            .zip(before.run_delay_ns)
            .map(|(a, b)| a.saturating_sub(b) / 1000);
        let switches = self
            .involuntary
            .zip(before.involuntary)
            .map(|(a, b)| a.saturating_sub(b));
        let late_wakes = timing.lateness.last().copied().unwrap_or(0);
        let fits = runner_stalled(timing)
            && late_wakes <= 1
            && steal == 0
            && softirq == 0
            && run_delay_us.is_some_and(|d| d < 1000);
        format!(
            "host: steal {steal} ticks, softirq {softirq} ticks, thread run delay {} us, involuntary switches {}, {late_wakes} wake(s) of 1 ms or more (worst {:.0} us): {}",
            run_delay_us.map_or("unknown".into(), |d| d.to_string()),
            switches.map_or("unknown".into(), |s| s.to_string()),
            timing.wake_max_all_us,
            if fits {
                "fits a host stall (docs/jog-deadline-stalls.md)"
            } else {
                "does NOT fit a host stall: look in the code"
            }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn load(steal: u64, softirq: u64, run_delay_ns: Option<u64>) -> HostLoad {
        HostLoad {
            steal_ticks: vec![steal, 0],
            softirq_ticks: vec![0, softirq],
            net_rx: vec![0, 0],
            run_delay_ns,
            involuntary: Some(0),
        }
    }

    fn timing(late_wakes: u64) -> StatsSummary {
        StatsSummary {
            lateness: [1385, 1, 0, 0, late_wakes],
            wake_max_all_us: 5813.0,
            ..StatsSummary::default()
        }
    }

    /// The stall inside a ppoll: no release was late (the loop's own histogram is clean), the poll woke 6.6 ms past its timeout.
    fn ppoll_stall(wake_max_all_us: f64, control_us: f64) -> StatsSummary {
        StatsSummary {
            lateness: [403, 0, 0, 0, 0],
            stage_max_us: [6855.0, control_us, 12.0],
            wake_max_all_us,
            ..StatsSummary::default()
        }
    }

    #[test]
    fn a_stall_inside_a_ppoll_fits_a_host_stall_and_a_slow_controller_or_a_short_wake_does_not() {
        let before = load(10, 20, Some(1_000_000));
        let after = || load(10, 20, Some(1_025_000));
        let fits = after().stall_brief(&before, &ppoll_stall(6600.0, 3.0));
        assert!(fits.contains("fits a host stall"), "{fits}");
        assert!(
            fits.contains("0 wake(s) of 1 ms or more (worst 6600 us)"),
            "{fits}"
        );
        for (name, t) in [
            ("compute ran long", ppoll_stall(6600.0, 80.0)),
            ("no wake over 1 ms", ppoll_stall(900.0, 3.0)),
        ] {
            let brief = after().stall_brief(&before, &t);
            assert!(
                brief.contains("does NOT fit a host stall"),
                "{name}: {brief}"
            );
        }
    }

    #[test]
    fn only_a_late_wake_with_idle_compute_is_the_runners() {
        let t = |control_us, wake_us| StatsSummary {
            stage_max_us: [6855.0, control_us, 12.0],
            wake_max_all_us: wake_us,
            ..StatsSummary::default()
        };
        assert!(runner_stalled(&t(3.0, 6600.0)));
        assert!(
            !runner_stalled(&t(80.0, 6600.0)),
            "compute ran long: the controller's"
        );
        assert!(!runner_stalled(&t(3.0, 900.0)), "no wake over 1 ms");
    }

    #[test]
    fn one_late_wake_with_an_idle_host_fits_a_host_stall_and_anything_else_does_not() {
        let before = load(10, 20, Some(1_000_000));
        let verdict = |after: HostLoad, late| after.stall_brief(&before, &timing(late));
        let fits = verdict(load(10, 20, Some(1_025_000)), 1);
        assert!(fits.contains("fits a host stall"), "{fits}");
        assert!(fits.contains("run delay 25 us"), "{fits}");
        assert!(
            fits.contains("1 wake(s) of 1 ms or more (worst 5813 us)"),
            "{fits}"
        );
        for (name, brief) in [
            ("steal", verdict(load(11, 20, Some(1_025_000)), 1)),
            ("softirq", verdict(load(10, 21, Some(1_025_000)), 1)),
            ("run delay", verdict(load(10, 20, Some(6_000_000)), 1)),
            ("unknown run delay", verdict(load(10, 20, None), 1)),
            ("two late wakes", verdict(load(10, 20, Some(1_025_000)), 2)),
        ] {
            assert!(
                brief.contains("does NOT fit a host stall"),
                "{name}: {brief}"
            );
        }
    }
}
