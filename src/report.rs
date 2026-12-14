//! Versioned one-line JSON loop report with host and load context, so every soak, demo and step response is machine-readable and comparable across machines.
//!
//! Everything here runs after `run_loop` returns, never on the hot path.

use std::fs::OpenOptions;
use std::io::{self, Write};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crate::alerts::{self, AlertRules};
use crate::loop_rt::LoopReport;

/// Schema id of [`LoopReport::to_jsonl`]; readers must reject other majors. Fields are only ever added within a major.
pub const SCHEMA: &str = "control.loop_report/1";

/// The machine and load a run happened on.
#[derive(Debug, Clone)]
pub struct HostInfo {
    pub git_sha: &'static str,
    pub cpu: String,
    pub cores: usize,
    /// `None` where /proc/loadavg does not exist.
    pub loadavg_1m: Option<f64>,
}

impl HostInfo {
    /// Reads /proc/cpuinfo and /proc/loadavg; `GIT_SHA` comes from the build environment.
    pub fn detect() -> Self {
        let cpuinfo = std::fs::read_to_string("/proc/cpuinfo").unwrap_or_default();
        let loadavg = std::fs::read_to_string("/proc/loadavg").unwrap_or_default();
        Self {
            git_sha: option_env!("GIT_SHA").unwrap_or("unknown"),
            cpu: cpu_model(&cpuinfo).to_owned(),
            cores: std::thread::available_parallelism().map_or(1, |n| n.get()),
            loadavg_1m: loadavg_1m(&loadavg),
        }
    }
}

fn cpu_model(cpuinfo: &str) -> &str {
    cpuinfo
        .lines()
        .find_map(|l| l.strip_prefix("model name"))
        .and_then(|l| l.split_once(':'))
        .map_or("unknown", |(_, v)| v.trim())
}

fn loadavg_1m(loadavg: &str) -> Option<f64> {
    loadavg.split_whitespace().next()?.parse().ok()
}

/// UTC epoch seconds (wall time).
pub(crate) fn epoch_s() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64())
}

pub(crate) fn json_str(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if c.is_control() => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// A JSON array of numbers.
pub(crate) fn arr<T: std::fmt::Display>(v: &[T]) -> String {
    let items: Vec<String> = v.iter().map(|x| x.to_string()).collect();
    format!("[{}]", items.join(","))
}

impl LoopReport {
    /// One `control.loop_report/1` line (no trailing newline). `event` is `soak`, `demo` or `step_response`.
    pub fn to_jsonl(&self, event: &str, host: &HostInfo) -> String {
        let s = &self.summary;
        let compute = |us: f64| {
            if s.compute_measured {
                format!("{us:.3}")
            } else {
                "null".into()
            }
        };
        format!(
            concat!(
                r#"{{"schema":"{}","ts":{:.3},"component":"control_loop","event":{},"git_sha":{},"cpu":{},"cores":{},"#,
                r#""loadavg_1m":{},"hz":{:.3},"jitter_p50_us":{:.3},"jitter_p99_us":{:.3},"jitter_max_us":{:.3},"#,
                r#""exec_p99_us":{:.3},"deadline_misses":{},"estop_reason":{},"#,
                r#""held_cycles":{},"longest_overrun_streak":{},"coalesced_writes":{},"#,
                r#""compute_p50_us":{},"compute_p99_us":{},"compute_max_us":{},"#,
                r#""lateness_hist":{},"lateness_edges_ns":{},"stage_mean_us":{},"stage_max_us":{}}}"#
            ),
            SCHEMA,
            epoch_s(),
            json_str(event),
            json_str(host.git_sha),
            json_str(&host.cpu),
            host.cores,
            host.loadavg_1m.map_or("null".into(), |l| format!("{l:.2}")),
            self.achieved_hz,
            s.jitter_p50_us,
            s.jitter_p99_us,
            s.jitter_max_us,
            s.exec_p99_us,
            self.deadline_misses,
            self.estop_reason
                .map_or("null".into(), |r| json_str(&format!("{r:?}"))),
            s.held_cycles,
            s.longest_overrun_streak,
            s.coalesced_writes,
            compute(s.compute_p50_us),
            compute(s.compute_p99_us),
            compute(s.compute_max_us),
            arr(&s.lateness),
            arr(&crate::stats::LATENESS_EDGES_NS),
            arr(&s.stage_mean_us),
            arr(&s.stage_max_us),
        )
    }

    /// Prints any broken alert rule to stderr as JSON lines, then appends the report line (fsync'd) to `jsonl` if given.
    pub fn publish(&self, event: &str, jsonl: Option<&str>, period: Duration) -> io::Result<()> {
        for alert in alerts::evaluate(&self.summary, &AlertRules::for_period(period)) {
            eprintln!("{}", alert.to_jsonl());
        }
        jsonl.map_or(Ok(()), |path| {
            append_line(path, &self.to_jsonl(event, &HostInfo::detect()))
        })
    }
}

fn append_line(path: &str, line: &str) -> io::Result<()> {
    let mut f = OpenOptions::new().create(true).append(true).open(path)?;
    writeln!(f, "{line}")?;
    f.sync_all()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::loop_rt::LoopReport;
    use crate::safety::{EstopReason, SafetyState};
    use crate::stats::{LoopStats, StatsSummary};

    fn report(estop_reason: Option<EstopReason>) -> LoopReport {
        LoopReport {
            stats: LoopStats::default(),
            summary: StatsSummary {
                cycles: 100,
                jitter_p50_us: 1.5,
                jitter_p99_us: 20.25,
                jitter_max_us: 90.0,
                exec_p99_us: 2.0,
                ..Default::default()
            },
            elapsed: Duration::from_secs(1),
            achieved_hz: 499.5,
            final_safety: SafetyState::Running,
            estop_reason,
            estop_cycle: None,
            deadline_misses: 3,
            clamps: 0,
        }
    }

    fn host() -> HostInfo {
        HostInfo {
            git_sha: "abc1234",
            cpu: "Quote\"CPU\\9".into(),
            cores: 8,
            loadavg_1m: Some(1.25),
        }
    }

    #[test]
    fn line_round_trips_every_field() {
        let line = report(Some(EstopReason::DeadlineMisses)).to_jsonl("soak", &host());
        assert!(!line.contains('\n'));
        let v: serde_json::Value = serde_json::from_str(&line).unwrap();
        assert_eq!(v["schema"], SCHEMA);
        assert_eq!(
            (
                v["component"].as_str(),
                v["event"].as_str(),
                v["git_sha"].as_str()
            ),
            (Some("control_loop"), Some("soak"), Some("abc1234"))
        );
        assert_eq!(v["cpu"], "Quote\"CPU\\9");
        assert_eq!(
            (v["cores"].as_u64(), v["loadavg_1m"].as_f64()),
            (Some(8), Some(1.25))
        );
        assert_eq!(
            (
                v["hz"].as_f64(),
                v["jitter_p50_us"].as_f64(),
                v["jitter_p99_us"].as_f64()
            ),
            (Some(499.5), Some(1.5), Some(20.25))
        );
        assert_eq!(
            (
                v["jitter_max_us"].as_f64(),
                v["exec_p99_us"].as_f64(),
                v["deadline_misses"].as_u64()
            ),
            (Some(90.0), Some(2.0), Some(3))
        );
        assert_eq!(v["estop_reason"], "DeadlineMisses");
        assert!(v["ts"].as_f64().unwrap() > 1.7e9);
    }

    #[test]
    fn no_estop_and_no_loadavg_are_null() {
        let host = HostInfo {
            loadavg_1m: None,
            ..host()
        };
        let v: serde_json::Value =
            serde_json::from_str(&report(None).to_jsonl("demo", &host)).unwrap();
        assert!(v["estop_reason"].is_null() && v["loadavg_1m"].is_null());
    }

    #[test]
    fn policy_and_compute_fields_are_numbers_when_measured_and_null_when_not() {
        let mut r = report(None);
        let v: serde_json::Value = serde_json::from_str(&r.to_jsonl("demo", &host())).unwrap();
        assert_eq!(
            (
                v["held_cycles"].as_u64(),
                v["longest_overrun_streak"].as_u64()
            ),
            (Some(0), Some(0))
        );
        assert!(
            v["compute_p50_us"].is_null()
                && v["compute_p99_us"].is_null()
                && v["compute_max_us"].is_null()
        );

        r.summary = StatsSummary {
            compute_measured: true,
            compute_p50_us: 6.5,
            compute_p99_us: 14.25,
            compute_max_us: 120.0,
            held_cycles: 4,
            longest_overrun_streak: 6,
            coalesced_writes: 2,
            ..r.summary
        };
        let v: serde_json::Value = serde_json::from_str(&r.to_jsonl("demo", &host())).unwrap();
        assert_eq!(
            (
                v["held_cycles"].as_u64(),
                v["longest_overrun_streak"].as_u64(),
                v["coalesced_writes"].as_u64()
            ),
            (Some(4), Some(6), Some(2))
        );
        assert_eq!(
            (
                v["compute_p50_us"].as_f64(),
                v["compute_p99_us"].as_f64(),
                v["compute_max_us"].as_f64()
            ),
            (Some(6.5), Some(14.25), Some(120.0))
        );
    }

    #[test]
    fn host_files_parse() {
        assert_eq!(
            cpu_model("processor\t: 0\nmodel name\t: Fast CPU @ 3GHz\n"),
            "Fast CPU @ 3GHz"
        );
        assert_eq!(cpu_model("processor : 0\n"), "unknown");
        assert_eq!(loadavg_1m("0.52 0.40 0.31 1/200 999\n"), Some(0.52));
        assert_eq!(loadavg_1m(""), None);
    }

    #[test]
    fn publish_appends_one_valid_line_per_call() {
        let path = std::env::temp_dir().join(format!("qr_report_{}.jsonl", std::process::id()));
        let _ = std::fs::remove_file(&path);
        let p = path.to_str().unwrap();
        for event in ["soak", "demo"] {
            report(None)
                .publish(event, Some(p), Duration::from_millis(2))
                .unwrap();
        }
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        let events: Vec<_> = text
            .lines()
            .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap()["event"].clone())
            .collect();
        assert_eq!(events, ["soak", "demo"]);
    }
}
