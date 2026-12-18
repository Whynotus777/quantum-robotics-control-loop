//! Summarizes a series of day-one receipts (control.day_one/1) as control.day_one_trend/1: run count, pass rate, readiness status counts, and per-joint ok/warn/fault/no_response counts with each joint classed healthy, flaky (failed in some runs) or persistent (failed in every run it was seen).

use std::collections::BTreeMap;

use serde_json::{json, Value};

pub const SCHEMA: &str = "control.day_one_trend/1";

/// One receipt with the per-joint statuses read from its bus_diag snapshots (path, or beside the receipt when the recorded path has moved).
pub struct Run {
    pub receipt: Value,
    /// (bus, vendor, id, status) for every joint the snapshots rated.
    pub joints: Vec<(u64, String, u64, String)>,
    /// Where the receipt was read from; orders runs whose timestamps (whole seconds) tie.
    pub path: std::path::PathBuf,
    /// The run's readiness report (control.readiness/1), from the recorded path or beside the receipt; Null when missing.
    pub readiness: Value,
}

fn read_json(path: &std::path::Path) -> Result<Value, String> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{} is not JSON: {e}", path.display()))
}

/// Loads one receipt and its snapshots; a missing snapshot falls back to the receipt's failed_joints for that bus.
pub fn load(path: &std::path::Path) -> Result<Run, String> {
    let receipt = read_json(path)?;
    if receipt["schema"] != "control.day_one/1" {
        return Err(format!(
            "{} is not a control.day_one/1 receipt",
            path.display()
        ));
    }
    let mut joints = Vec::new();
    for b in receipt["buses"].as_array().into_iter().flatten() {
        let bus = b["bus"].as_u64().unwrap_or(0);
        let recorded = std::path::PathBuf::from(b["path"].as_str().unwrap_or(""));
        let beside = path
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .join(recorded.file_name().unwrap_or_default());
        let snapshot = read_json(&recorded).or_else(|_| read_json(&beside));
        match snapshot {
            Ok(s) if s["schema"] == "control.bus_diag/1" => {
                for j in s["joints"].as_array().into_iter().flatten() {
                    joints.push((
                        bus,
                        j["vendor"].as_str().unwrap_or("").to_string(),
                        j["id"].as_u64().unwrap_or(0),
                        j["status"].as_str().unwrap_or("").to_string(),
                    ));
                }
            }
            _ => {
                for j in b["failed_joints"].as_array().into_iter().flatten() {
                    joints.push((
                        bus,
                        j["vendor"].as_str().unwrap_or("").to_string(),
                        j["id"].as_u64().unwrap_or(0),
                        j["rating"].as_str().unwrap_or("").to_string(),
                    ));
                }
            }
        }
    }
    let readiness = {
        let recorded = std::path::PathBuf::from(receipt["readiness_path"].as_str().unwrap_or(""));
        let beside = path
            .parent()
            .unwrap_or(std::path::Path::new("."))
            .join("readiness.json");
        read_json(&recorded)
            .or_else(|_| read_json(&beside))
            .unwrap_or(Value::Null)
    };
    Ok(Run {
        receipt,
        joints,
        path: path.to_path_buf(),
        readiness,
    })
}

/// Receipts in a directory: every file named summary.json directly inside it or one level down (one artifact dir per run).
pub fn receipts_in(dir: &std::path::Path) -> Result<Vec<std::path::PathBuf>, String> {
    let mut out = Vec::new();
    let entries =
        std::fs::read_dir(dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_dir() {
            let s = p.join("summary.json");
            if s.is_file() {
                out.push(s);
            }
        } else if p.file_name().is_some_and(|n| n == "summary.json") {
            out.push(p);
        }
    }
    Ok(out)
}

/// Orders runs by receipt timestamp; runs in the same second are ordered by receipt path, which for archived runs carries the archive time to the nanosecond.
pub fn chronological(runs: &mut [Run]) {
    runs.sort_by(|a, b| {
        a.receipt["timestamp"]
            .as_str()
            .unwrap_or("")
            .cmp(b.receipt["timestamp"].as_str().unwrap_or(""))
            .then_with(|| a.path.cmp(&b.path))
    });
}

/// Parses a rolling-window size: a positive integer.
pub fn parse_keep(n: &str) -> Result<usize, String> {
    match n.parse::<usize>() {
        Ok(k) if k >= 1 => Ok(k),
        _ => Err(format!("--keep needs a positive integer, got {n:?}")),
    }
}

/// The most recent 'keep' runs of a chronological series (all of them when keep is None or larger).
pub fn window(runs: Vec<Run>, keep: Option<usize>) -> Vec<Run> {
    let skip = keep.map_or(0, |k| runs.len().saturating_sub(k));
    runs.into_iter().skip(skip).collect()
}

/// The trend over runs, ordered by receipt timestamp (ties keep input order); 'total' is the archived run count before any window was applied.
pub fn trend(mut runs: Vec<Run>) -> Value {
    chronological(&mut runs);
    trend_windowed(runs, None, None)
}

/// The trend over an already chronological series, recording the window size, the total archived runs, the requested --keep ('requested'), and the verdict as 'healthy' and the 'exit_code' the CLI returns (0 healthy, 1 unhealthy).
pub fn trend_windowed(runs: Vec<Run>, total: Option<usize>, requested: Option<usize>) -> Value {
    let passed = runs.iter().filter(|r| r.receipt["ok"] == true).count();
    let mut readiness = BTreeMap::from([("ready", 0), ("not_ready", 0), ("fail", 0)]);
    for r in &runs {
        *readiness
            .entry(match r.receipt["readiness_status"].as_str() {
                Some("ready") => "ready",
                Some("not_ready") => "not_ready",
                _ => "fail",
            })
            .or_default() += 1;
    }
    let mut joints: BTreeMap<(u64, String, u64), [u64; 5]> = BTreeMap::new();
    for r in &runs {
        for (bus, vendor, id, status) in &r.joints {
            let c = joints.entry((*bus, vendor.clone(), *id)).or_default();
            c[match status.as_str() {
                "ok" => 0,
                "warn" => 1,
                "fault" => 2,
                "no_response" => 3,
                _ => 4,
            }] += 1;
        }
    }
    let joints: Vec<Value> = joints
        .into_iter()
        .map(|((bus, vendor, id), c)| {
            let seen: u64 = c.iter().sum();
            let failed = c[2] + c[3];
            let class = if failed == 0 {
                "healthy"
            } else if failed == seen {
                "persistent"
            } else {
                "flaky"
            };
            json!({"bus": bus, "vendor": vendor, "id": id, "seen": seen, "ok": c[0], "warn": c[1],
                "fault": c[2], "no_response": c[3], "class": class})
        })
        .collect();
    let unhealthy = joints.iter().any(|j| j["class"] != "healthy");
    let failed_runs: Vec<&Run> = runs.iter().filter(|r| r.receipt["ok"] != true).collect();
    let timing_only = failed_runs
        .iter()
        .filter(|r| {
            matches!(
                crate::can::day_one_receipt::classify_receipt(&r.receipt, &r.readiness),
                crate::can::day_one_receipt::ReceiptVerdict::RunnerTimingNoise(_)
            )
        })
        .count();
    json!({
        "schema": SCHEMA,
        "runs": runs.len(),
        "passed": passed,
        "pass_rate": if runs.is_empty() { 0.0 } else { (passed as f64 / runs.len() as f64 * 1000.0).round() / 1000.0 },
        "readiness": readiness,
        "joints": joints,
        "window_size": runs.len(),
        "total_archived_runs": total.unwrap_or(runs.len()),
        "requested_keep": requested,
        "failed_runs": failed_runs.len(),
        "timing_only_failures": timing_only,
        "hardware_failures": failed_runs.len() - timing_only,
        "healthy": !unhealthy,
        "exit_code": u8::from(unhealthy),
        "first": runs.first().map(|r| r.receipt["timestamp"].clone()),
        "last": runs.last().map(|r| r.receipt["timestamp"].clone()),
        "unhealthy": unhealthy,
    })
}

/// Which failures make the trend exit 1: Any keeps the joint-class verdict (exit 1 only when a joint is flaky or persistently failed); Hardware also exits 1 when hardware_failures > 0, while timing-only failures stay non-fatal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FailOn {
    Any,
    Hardware,
}

/// Parses --fail-on: any or hardware.
pub fn parse_fail_on(v: &str) -> Result<FailOn, String> {
    match v {
        "any" => Ok(FailOn::Any),
        "hardware" => Ok(FailOn::Hardware),
        _ => Err(format!("--fail-on needs any or hardware, got {v:?}")),
    }
}

/// Records fail_on and, for hardware, recomputes exit_code as 1 when a joint is flaky or persistently failed or hardware_failures > 0; healthy and unhealthy keep the joint-class verdict.
pub fn apply_fail_on(mut t: Value, fail_on: FailOn) -> Value {
    let joints_unhealthy = t["unhealthy"] == true;
    let hardware = t["hardware_failures"].as_u64().unwrap_or(0) > 0;
    let fail = match fail_on {
        FailOn::Any => joints_unhealthy,
        FailOn::Hardware => joints_unhealthy || hardware,
    };
    t["fail_on"] = json!(match fail_on {
        FailOn::Any => "any",
        FailOn::Hardware => "hardware",
    });
    t["exit_code"] = json!(u8::from(fail));
    t
}

/// The trend as an operator summary: totals, then one line per joint that is not healthy, then the verdict.
pub fn render(t: &Value) -> String {
    let mut out = format!(
        "runs {} passed {} pass rate {:.1}% readiness ready {} not_ready {} fail {}\n",
        t["runs"],
        t["passed"],
        t["pass_rate"].as_f64().unwrap_or(0.0) * 100.0,
        t["readiness"]["ready"],
        t["readiness"]["not_ready"],
        t["readiness"]["fail"]
    );
    if t["failed_runs"].as_u64().unwrap_or(0) > 0 {
        out += &format!(
            "failed runs {}: {} timing-only, {} hardware\n",
            t["failed_runs"], t["timing_only_failures"], t["hardware_failures"]
        );
    }
    for j in t["joints"].as_array().into_iter().flatten() {
        out += &format!(
            "{:<10} bus {} {} id {}: ok {} warn {} fault {} no_response {} (seen {})\n",
            j["class"].as_str().unwrap_or("").to_uppercase(),
            j["bus"],
            j["vendor"].as_str().unwrap_or(""),
            j["id"],
            j["ok"],
            j["warn"],
            j["fault"],
            j["no_response"],
            j["seen"]
        );
    }
    if t["fail_on"] == "hardware" && t["timing_only_failures"].as_u64().unwrap_or(0) > 0 {
        out += &format!(
            "fail-on hardware: {} timing-only failure(s) not counted as failures\n",
            t["timing_only_failures"]
        );
    }
    if t["fail_on"] == "hardware" && t["exit_code"] == 1 && t["unhealthy"] != true {
        out += "HARDWARE FAILURE: a run failed for a reason other than runner loop timing\n";
        return out;
    }
    out += if t["unhealthy"] == true {
        "UNHEALTHY: at least one joint was flaky or persistently failed\n"
    } else {
        "HEALTHY: no joint was faulted or silent in any run\n"
    };
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(ts: &str, rmd: &str) -> Run {
        Run {
            receipt: json!({"timestamp": ts, "ok": rmd == "ok", "readiness_status": "ready"}),
            joints: vec![(0, "rmd".into(), 3, rmd.into())],
            path: ts.into(),
            readiness: Value::Null,
        }
    }

    #[test]
    fn the_window_keeps_the_most_recent_runs_after_sorting() {
        let mut runs = vec![run("t3", "ok"), run("t1", "fault"), run("t2", "ok")];
        chronological(&mut runs);
        let w = window(runs, Some(2));
        let ts: Vec<&str> = w
            .iter()
            .map(|r| r.receipt["timestamp"].as_str().unwrap())
            .collect();
        assert_eq!(ts, ["t2", "t3"]);
    }

    #[test]
    fn keep_must_be_a_positive_integer_and_a_large_window_keeps_everything() {
        assert_eq!(parse_keep("2"), Ok(2));
        for bad in ["0", "x", "-1", ""] {
            assert!(parse_keep(bad).is_err(), "{bad}");
        }
        let runs = vec![run("t1", "ok"), run("t2", "ok")];
        assert_eq!(window(runs, Some(5)).len(), 2);
    }

    #[test]
    fn failed_runs_split_into_runner_timing_noise_and_hardware_failures() {
        let with = |ts: &str, ok: bool, bus_exit: u64, checks: Value| Run {
            receipt: json!({"schema": "control.day_one/1", "timestamp": ts, "ok": ok, "readiness_status": if ok { "not_ready" } else { "fail" },
                "bus_up_exit": 0, "enumerate_exit": 0, "buses": [{"bus": 0, "exit": bus_exit}],
                "failed_joints": if bus_exit == 0 { json!([]) } else { json!([{"vendor": "rmd", "id": 3, "rating": "no_response"}]) }}),
            joints: vec![],
            path: ts.into(),
            readiness: json!({"schema": "control.readiness/1", "checks": checks}),
        };
        let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
            "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
        let pass = json!([{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": ""}]);
        let counts = |t: &Value| {
            (
                t["failed_runs"].clone(),
                t["timing_only_failures"].clone(),
                t["hardware_failures"].clone(),
                t["exit_code"].clone(),
            )
        };
        assert_eq!(
            counts(&trend(vec![
                with("t1", true, 0, pass.clone()),
                with("t2", true, 0, pass.clone())
            ])),
            (json!(0), json!(0), json!(0), json!(0))
        );
        assert_eq!(
            counts(&trend(vec![
                with("t1", true, 0, pass.clone()),
                with("t2", false, 0, timing.clone())
            ])),
            (json!(1), json!(1), json!(0), json!(0))
        );
        assert_eq!(
            counts(&trend(vec![
                with("t1", true, 0, pass.clone()),
                with("t2", false, 1, pass.clone())
            ])),
            (json!(1), json!(0), json!(1), json!(0))
        );
        let mixed = trend(vec![
            with("t1", false, 0, timing.clone()),
            with("t2", false, 1, pass.clone()),
            with("t3", true, 0, pass),
        ]);
        assert_eq!(counts(&mixed), (json!(2), json!(1), json!(1), json!(0)));
        // The window applies to the breakdown too.
        let mut runs = vec![
            with("t1", false, 1, timing.clone()),
            with("t2", false, 0, timing.clone()),
            with("t3", true, 0, timing),
        ];
        chronological(&mut runs);
        assert_eq!(
            counts(&trend_windowed(window(runs, Some(2)), Some(3), Some(2))),
            (json!(1), json!(1), json!(0), json!(0))
        );
    }

    #[test]
    fn a_fault_ages_out_of_the_window_and_metadata_records_both_counts() {
        let mut runs = vec![run("t1", "fault"), run("t2", "ok"), run("t3", "ok")];
        chronological(&mut runs);
        let all = trend_windowed(window(runs, None), Some(3), None);
        assert_eq!(all["unhealthy"], true, "{all}");
        let mut runs = vec![run("t1", "fault"), run("t2", "ok"), run("t3", "ok")];
        chronological(&mut runs);
        let w = trend_windowed(window(runs, Some(2)), Some(3), Some(2));
        assert_eq!(w["unhealthy"], false, "{w}");
        assert_eq!(w["runs"], 2);
        assert_eq!(w["window_size"], 2);
        assert_eq!(w["total_archived_runs"], 3);
        assert_eq!(w["joints"][0]["class"], "healthy");
    }

    #[test]
    fn requested_keep_and_the_verdict_fields_tell_a_windowed_trend_from_a_full_one() {
        let series = || vec![run("t1", "fault"), run("t2", "ok"), run("t3", "ok")];
        let full = trend(series());
        assert_eq!(full["requested_keep"], serde_json::Value::Null, "{full}");
        assert_eq!(
            (full["healthy"].clone(), full["exit_code"].clone()),
            (json!(false), json!(1))
        );
        // A window larger than the history still records that a window was requested.
        let wide = trend_windowed(window(series(), Some(5)), Some(3), Some(5));
        assert_eq!(wide["requested_keep"], 5, "{wide}");
        assert_eq!(wide["total_archived_runs"], wide["window_size"]);
        let w = trend_windowed(window(series(), Some(2)), Some(3), Some(2));
        assert_eq!(w["requested_keep"], 2, "{w}");
        assert_eq!(
            (w["healthy"].clone(), w["exit_code"].clone()),
            (json!(true), json!(0))
        );
        assert_eq!(w["healthy"], !w["unhealthy"].as_bool().unwrap());
    }
}
