//! Summarizes a series of day-one receipts (control.day_one/1) as control.day_one_trend/1: run count, pass rate, readiness status counts, and per-joint ok/warn/fault/no_response counts with each joint classed healthy, flaky (failed in some runs) or persistent (failed in every run it was seen).

use std::collections::BTreeMap;

use serde_json::{json, Value};

pub const SCHEMA: &str = "control.day_one_trend/1";

/// One receipt with the per-joint statuses read from its bus_diag snapshots (path, or beside the receipt when the recorded path has moved).
pub struct Run {
    pub receipt: Value,
    /// (bus, vendor, id, status) for every joint the snapshots rated.
    pub joints: Vec<(u64, String, u64, String)>,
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
    Ok(Run { receipt, joints })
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

/// The trend over runs, ordered by receipt timestamp (ties keep input order).
pub fn trend(mut runs: Vec<Run>) -> Value {
    runs.sort_by(|a, b| {
        a.receipt["timestamp"]
            .as_str()
            .unwrap_or("")
            .cmp(b.receipt["timestamp"].as_str().unwrap_or(""))
    });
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
    json!({
        "schema": SCHEMA,
        "runs": runs.len(),
        "passed": passed,
        "pass_rate": if runs.is_empty() { 0.0 } else { (passed as f64 / runs.len() as f64 * 1000.0).round() / 1000.0 },
        "readiness": readiness,
        "joints": joints,
        "first": runs.first().map(|r| r.receipt["timestamp"].clone()),
        "last": runs.last().map(|r| r.receipt["timestamp"].clone()),
        "unhealthy": unhealthy,
    })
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
    out += if t["unhealthy"] == true {
        "UNHEALTHY: at least one joint was flaky or persistently failed\n"
    } else {
        "HEALTHY: no joint was faulted or silent in any run\n"
    };
    out
}
