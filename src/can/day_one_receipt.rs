//! Builds the typed day-one bring-up receipt (schema control.day_one/1) from the readiness report (control.readiness/1) and each bus_diag snapshot (control.bus_diag/1), so summary.json is always valid JSON and names every faulted or silent joint without opening the snapshot files.

use serde_json::{json, Value};

pub const SCHEMA: &str = "control.day_one/1";

/// One layout bus as day_one.sh ran it: where it was read, where its snapshot went, and the snapshot tool's exit code.
#[derive(Debug, Clone)]
pub struct BusInput {
    pub bus: u64,
    pub interface: String,
    pub path: String,
    pub exit: i64,
}

/// Everything day_one.sh knows besides the report files.
#[derive(Debug, Clone)]
pub struct Inputs {
    pub timestamp: String,
    pub layout: String,
    pub interfaces: Vec<String>,
    pub bus_up_exit: i64,
    pub enumerate_exit: Option<i64>,
    pub readiness_exit: Option<i64>,
    pub readiness_path: String,
    pub buses: Vec<BusInput>,
}

fn read_json(path: &str) -> Result<Value, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
    serde_json::from_str(&text).map_err(|e| format!("{path} is not JSON: {e}"))
}

fn count(v: &Value, key: &str) -> u64 {
    v["summary"][key].as_u64().unwrap_or(0)
}

/// The receipt and whether the bring-up is ok: bus up, every snapshot present, healthy and exit 0, and readiness not 'fail'.
pub fn build(inputs: &Inputs) -> (Value, bool) {
    let readiness_status = match read_json(&inputs.readiness_path) {
        Ok(v) if v["schema"] == "control.readiness/1" => {
            v["status"].as_str().unwrap_or("fail").to_string()
        }
        _ => "fail".to_string(),
    };
    let mut ok = inputs.bus_up_exit == 0 && readiness_status != "fail";
    let mut total = json!({"total": 0, "ok": 0, "warn": 0, "fault": 0, "no_response": 0});
    let mut buses = Vec::new();
    for b in &inputs.buses {
        let mut entry =
            json!({"bus": b.bus, "interface": b.interface, "path": b.path, "exit": b.exit});
        match read_json(&b.path) {
            Ok(v) if v["schema"] == "control.bus_diag/1" => {
                let failed: Vec<Value> = v["joints"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter(|j| matches!(j["status"].as_str(), Some("fault" | "no_response")))
                    .map(|j| json!({"vendor": j["vendor"], "id": j["id"], "rating": j["status"]}))
                    .collect();
                let mut summary = json!({});
                for k in ["total", "ok", "warn", "fault", "no_response"] {
                    summary[k] = json!(count(&v, k));
                    total[k] = json!(total[k].as_u64().unwrap_or(0) + count(&v, k));
                }
                if b.exit != 0 || !failed.is_empty() {
                    ok = false;
                }
                entry["summary"] = summary;
                entry["failed_joints"] = json!(failed);
            }
            other => {
                ok = false;
                entry["error"] = json!(other
                    .err()
                    .unwrap_or_else(|| format!("{} is not a control.bus_diag/1 snapshot", b.path)));
                entry["summary"] = Value::Null;
                entry["failed_joints"] = json!([]);
            }
        }
        buses.push(entry);
    }
    let failed_joints: Vec<Value> = buses
        .iter()
        .flat_map(|b| b["failed_joints"].as_array().cloned().unwrap_or_default())
        .collect();
    let receipt = json!({
        "schema": SCHEMA,
        "timestamp": inputs.timestamp,
        "layout": inputs.layout,
        "interfaces": inputs.interfaces,
        "bus_up_exit": inputs.bus_up_exit,
        "enumerate_exit": inputs.enumerate_exit,
        "buses": buses,
        "bus_summary": total,
        "failed_joints": failed_joints,
        "readiness_exit": inputs.readiness_exit,
        "readiness_status": readiness_status,
        "readiness_path": inputs.readiness_path,
        "ok": ok,
    });
    (receipt, ok)
}

/// Seconds since the Unix epoch as UTC 'YYYY-MM-DDTHH:MM:SSZ' (civil date from days, Howard Hinnant's algorithm).
pub fn utc_timestamp(unix_secs: u64) -> String {
    let (days, rem) = ((unix_secs / 86400) as i64, unix_secs % 86400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem % 3600 / 60,
        rem % 60
    )
}

/// How a day-one receipt (control.day_one/1) and its readiness report (control.readiness/1) came out, for tests that must tell runner timing noise from a real regression.
#[derive(Debug, PartialEq)]
pub enum ReceiptVerdict {
    /// The receipt is ok.
    Ok,
    /// The receipt is not ok only because the readiness loop-timing check failed on idle 1 kHz wake jitter; carries that check's detail.
    RunnerTimingNoise(String),
    /// Any other failure; carries why.
    Failed(String),
}

const TIMING_CHECK: &str = "loop timing";
const TIMING_DETAIL: &str = "idle 1 kHz wakes over 10 us late";

/// Classifies a receipt with its readiness report. The bus must be up, every bus exit 0, no joint faulted or silent, and enumerate not failed. When the receipt is not ok, the only tolerated cause is readiness 'fail' whose failed checks are all the loop-timing check with the idle-wake jitter detail.
pub fn classify_receipt(receipt: &Value, readiness: &Value) -> ReceiptVerdict {
    let mut problems = Vec::new();
    if receipt["schema"] != "control.day_one/1" {
        problems.push("not a control.day_one/1 receipt".to_string());
    }
    if !matches!(receipt["bus_up_exit"].as_i64(), None | Some(0)) {
        problems.push(format!("bus up exit {}", receipt["bus_up_exit"]));
    }
    if !matches!(receipt["enumerate_exit"].as_i64(), None | Some(0))
        && !receipt["enumerate_exit"].is_null()
    {
        problems.push(format!("enumerate exit {}", receipt["enumerate_exit"]));
    }
    for b in receipt["buses"].as_array().into_iter().flatten() {
        if !matches!(b["exit"].as_i64(), None | Some(0)) {
            problems.push(format!("bus {} exit {}", b["bus"], b["exit"]));
        }
        if b.get("error").is_some() {
            problems.push(format!("bus {} snapshot: {}", b["bus"], b["error"]));
        }
    }
    if receipt["buses"].as_array().is_none_or(|b| b.is_empty()) {
        problems.push("no bus snapshots".to_string());
    }
    if !receipt["failed_joints"]
        .as_array()
        .is_none_or(|f| f.is_empty())
    {
        problems.push(format!("failed joints {}", receipt["failed_joints"]));
    }
    if readiness["schema"] != "control.readiness/1" {
        problems.push("not a control.readiness/1 report".to_string());
    }
    let failed: Vec<&Value> = readiness["checks"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|c| c["status"] == "fail")
        .collect();
    let timing_only = !failed.is_empty()
        && failed.iter().all(|c| {
            c["name"]
                .as_str()
                .is_some_and(|n| n.starts_with(TIMING_CHECK))
                && c["detail"]
                    .as_str()
                    .is_some_and(|d| d.contains(TIMING_DETAIL))
        });
    if receipt["ok"] == true {
        return if problems.is_empty() {
            ReceiptVerdict::Ok
        } else {
            ReceiptVerdict::Failed(problems.join("; "))
        };
    }
    if receipt["readiness_status"] != "fail" {
        problems.push(format!(
            "receipt not ok with readiness {}",
            receipt["readiness_status"]
        ));
    }
    if !timing_only {
        let names: Vec<&str> = failed
            .iter()
            .map(|c| c["name"].as_str().unwrap_or("?"))
            .collect();
        problems.push(format!("readiness failed checks: {names:?}"));
    }
    if !problems.is_empty() {
        return ReceiptVerdict::Failed(problems.join("; "));
    }
    ReceiptVerdict::RunnerTimingNoise(
        failed
            .iter()
            .map(|c| c["detail"].as_str().unwrap_or(""))
            .collect::<Vec<_>>()
            .join("; "),
    )
}

/// Checks a healthy-bus run's exit code against its receipt verdict: Ok needs exit 0, runner timing noise needs exit 1 (returns its detail so the caller can log it), and any real failure is an error naming why and the exit code.
pub fn check_healthy_exit(code: i32, verdict: &ReceiptVerdict) -> Result<Option<String>, String> {
    match verdict {
        ReceiptVerdict::Ok if code == 0 => Ok(None),
        ReceiptVerdict::Ok => Err(format!("receipt ok but exit {code}, expected 0")),
        ReceiptVerdict::RunnerTimingNoise(detail) if code == 1 => Ok(Some(detail.clone())),
        ReceiptVerdict::RunnerTimingNoise(detail) => Err(format!(
            "receipt ok false only from readiness loop timing ({detail}) but exit {code}, expected 1"
        )),
        ReceiptVerdict::Failed(why) => Err(format!("receipt failed: {why}; exit {code}")),
    }
}

/// Checks a healthy-bus run's readiness.json status against its receipt verdict: Ok needs "not_ready" (no --yes leaves the safe-stop item UNKNOWN), runner timing noise needs "fail" (the loop-timing check failed), and a real failure is always an error.
pub fn check_healthy_readiness_status(
    status: Option<&str>,
    verdict: &ReceiptVerdict,
) -> Result<(), String> {
    let (expected, why) = match verdict {
        ReceiptVerdict::Ok => ("not_ready", "receipt ok"),
        ReceiptVerdict::RunnerTimingNoise(_) => {
            ("fail", "receipt ok false only from readiness loop timing")
        }
        ReceiptVerdict::Failed(why) => return Err(format!("receipt failed: {why}")),
    };
    match status {
        Some(s) if s == expected => Ok(()),
        other => Err(format!(
            "{why}, so readiness status should be {expected:?}, got {}",
            other.map_or("none".to_string(), |s| format!("{s:?}"))
        )),
    }
}

#[cfg(test)]
mod receipt_verdict_tests {
    use super::*;

    fn receipt(ok: bool, readiness: &str) -> Value {
        json!({"schema": "control.day_one/1", "bus_up_exit": 0, "enumerate_exit": 0,
            "buses": [{"bus": 0, "exit": 0, "failed_joints": []}], "failed_joints": [],
            "readiness_status": readiness, "ok": ok})
    }

    fn readiness(checks: &[(&str, &str, &str)]) -> Value {
        let checks: Vec<Value> = checks
            .iter()
            .map(|(n, s, d)| json!({"name": n, "status": s, "detail": d}))
            .collect();
        json!({"schema": "control.readiness/1", "checks": checks})
    }

    const TIMING: (&str, &str, &str) = (
        "loop timing against the preflight thresholds",
        "fail",
        "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%), worst wake 251 us",
    );

    #[test]
    fn an_ok_receipt_with_a_healthy_bus_passes() {
        let r = readiness(&[("loop timing against the preflight thresholds", "pass", "ok")]);
        assert_eq!(
            classify_receipt(&receipt(true, "not_ready"), &r),
            ReceiptVerdict::Ok
        );
    }

    #[test]
    fn a_timing_jitter_only_failure_is_runner_timing_noise() {
        let v = classify_receipt(
            &receipt(false, "fail"),
            &readiness(&[TIMING, ("drive keeps sending", "pass", "")]),
        );
        assert!(
            matches!(&v, ReceiptVerdict::RunnerTimingNoise(d) if d.contains(TIMING_DETAIL)),
            "{v:?}"
        );
    }

    #[test]
    fn real_regressions_still_fail() {
        let timing = readiness(&[TIMING]);
        let mut bus = receipt(false, "fail");
        bus["failed_joints"] = json!([{"vendor": "rmd", "id": 3, "rating": "no_response"}]);
        assert!(
            matches!(classify_receipt(&bus, &timing), ReceiptVerdict::Failed(_)),
            "bus failure"
        );
        let mut bus_ok_false = receipt(true, "not_ready");
        bus_ok_false["buses"][0]["exit"] = json!(1);
        assert!(
            matches!(
                classify_receipt(&bus_ok_false, &timing),
                ReceiptVerdict::Failed(_)
            ),
            "bus exit on an ok receipt"
        );
        let other = readiness(&[("drive keeps sending (drive-side silence)", "fail", "silent")]);
        assert!(
            matches!(
                classify_receipt(&receipt(false, "fail"), &other),
                ReceiptVerdict::Failed(_)
            ),
            "non-timing readiness failure"
        );
        let both = readiness(&[TIMING, ("encoder feedback rate and age", "fail", "slow")]);
        assert!(
            matches!(
                classify_receipt(&receipt(false, "fail"), &both),
                ReceiptVerdict::Failed(_)
            ),
            "timing plus another failure"
        );
        let mut up = receipt(false, "fail");
        up["bus_up_exit"] = json!(1);
        assert!(
            matches!(classify_receipt(&up, &timing), ReceiptVerdict::Failed(_)),
            "bus up failure"
        );
        let no_checks = readiness(&[]);
        assert!(
            matches!(
                classify_receipt(&receipt(false, "fail"), &no_checks),
                ReceiptVerdict::Failed(_)
            ),
            "fail with no failed check named"
        );
    }
}

#[cfg(test)]
mod healthy_exit_tests {
    use super::*;

    #[test]
    fn a_healthy_bus_exit_code_must_match_the_receipt_verdict() {
        let noise =
            ReceiptVerdict::RunnerTimingNoise("25 of 1000 idle 1 kHz wakes over 10 us late".into());
        let failed = ReceiptVerdict::Failed("bus 0 exit 1".into());
        assert_eq!(check_healthy_exit(0, &ReceiptVerdict::Ok), Ok(None));
        assert!(check_healthy_exit(1, &ReceiptVerdict::Ok).is_err());
        assert_eq!(
            check_healthy_exit(1, &noise),
            Ok(Some("25 of 1000 idle 1 kHz wakes over 10 us late".into()))
        );
        assert!(check_healthy_exit(2, &noise).is_err());
        assert!(check_healthy_exit(0, &noise).is_err());
        for code in [0, 1] {
            let e = check_healthy_exit(code, &failed).unwrap_err();
            assert!(
                e.contains("bus 0 exit 1") && e.contains(&format!("exit {code}")),
                "{e}"
            );
        }
    }
}

#[cfg(test)]
mod healthy_readiness_status_tests {
    use super::*;

    #[test]
    fn a_healthy_bus_readiness_status_must_match_the_receipt_verdict() {
        let noise =
            ReceiptVerdict::RunnerTimingNoise("11 of 1000 idle 1 kHz wakes over 10 us late".into());
        let failed = ReceiptVerdict::Failed("bus 0 exit 1".into());
        let statuses = [
            Some("not_ready"),
            Some("fail"),
            Some("ready"),
            Some("bogus"),
            None,
        ];
        for s in statuses {
            assert_eq!(
                check_healthy_readiness_status(s, &ReceiptVerdict::Ok).is_ok(),
                s == Some("not_ready"),
                "{s:?} ok"
            );
            assert_eq!(
                check_healthy_readiness_status(s, &noise).is_ok(),
                s == Some("fail"),
                "{s:?} noise"
            );
            let e = check_healthy_readiness_status(s, &failed).unwrap_err();
            assert!(e.contains("bus 0 exit 1"), "{e}");
        }
        let e = check_healthy_readiness_status(None, &noise).unwrap_err();
        assert!(e.contains("got none"), "{e}");
    }
}
