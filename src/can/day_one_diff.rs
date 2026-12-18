//! Compares a baseline day-one receipt with a current one (both control.day_one/1) and reports regressions (new faulted or silent joints, worse readiness, newly missing buses, ok true to false) and recoveries, so an operator sees what changed between two bring-ups.

use serde_json::{json, Value};

pub const SCHEMA: &str = "control.day_one_diff/1";

/// Reads and checks one receipt; the error text names the file.
pub fn load(path: &str) -> Result<Value, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
    let v: Value = serde_json::from_str(&text).map_err(|e| format!("{path} is not JSON: {e}"))?;
    if v["schema"] != "control.day_one/1" {
        return Err(format!("{path} is not a control.day_one/1 receipt"));
    }
    Ok(v)
}

/// The run's readiness report (control.readiness/1), from the recorded path or beside the receipt at 'path'; Null when missing.
pub fn load_readiness(path: &str, receipt: &Value) -> Value {
    let read = |p: &std::path::Path| {
        std::fs::read_to_string(p)
            .ok()
            .and_then(|t| serde_json::from_str::<Value>(&t).ok())
    };
    let recorded = std::path::PathBuf::from(receipt["readiness_path"].as_str().unwrap_or(""));
    let beside = std::path::Path::new(path)
        .parent()
        .unwrap_or(std::path::Path::new("."))
        .join("readiness.json");
    read(&recorded)
        .or_else(|| read(&beside))
        .unwrap_or(Value::Null)
}

/// The run's verdict from classify_receipt: ("ok", None), ("timing_only", Some(detail)) or ("hardware_failure", Some(why)). An ok receipt whose readiness report was not kept stays "ok", since its checks cannot be re-read.
pub fn verdict(receipt: &Value, readiness: &Value) -> (&'static str, Option<String>) {
    use crate::can::day_one_receipt::{classify_receipt, ReceiptVerdict};
    if receipt["ok"] == true && readiness.is_null() {
        return ("ok", None);
    }
    match classify_receipt(receipt, readiness) {
        ReceiptVerdict::Ok => ("ok", None),
        ReceiptVerdict::RunnerTimingNoise(d) => ("timing_only", Some(d)),
        ReceiptVerdict::Failed(why) => ("hardware_failure", Some(why)),
    }
}

/// Adds before_verdict and after_verdict (plus a _detail field for each run that is not ok) to a diff; existing fields are untouched.
pub fn with_verdicts(
    mut d: Value,
    before: (&str, Option<String>),
    after: (&str, Option<String>),
) -> Value {
    for (side, (name, detail)) in [("before", before), ("after", after)] {
        d[format!("{side}_verdict")] = json!(name);
        if let Some(detail) = detail {
            d[format!("{side}_verdict_detail")] = json!(detail);
        }
    }
    d
}

fn readiness_rank(status: &str) -> u8 {
    match status {
        "ready" => 0,
        "not_ready" => 1,
        _ => 2,
    }
}

/// Failed joints of a receipt keyed by (bus, vendor, id) to their rating, read from the per-bus lists.
fn failed(receipt: &Value) -> Vec<(u64, String, u64, String)> {
    let mut out = Vec::new();
    for b in receipt["buses"].as_array().into_iter().flatten() {
        for j in b["failed_joints"].as_array().into_iter().flatten() {
            out.push((
                b["bus"].as_u64().unwrap_or(0),
                j["vendor"].as_str().unwrap_or("").to_string(),
                j["id"].as_u64().unwrap_or(0),
                j["rating"].as_str().unwrap_or("").to_string(),
            ));
        }
    }
    out
}

fn bus_failed(b: &Value) -> bool {
    b.get("error").is_some()
}

/// The diff object (schema control.day_one_diff/1); 'regressed' is true when the regressions list is not empty.
pub fn diff(before: &Value, after: &Value) -> Value {
    let (fb, fa) = (failed(before), failed(after));
    let mut regressions = Vec::new();
    let mut recoveries = Vec::new();
    for (bus, vendor, id, rating) in &fa {
        let prev = fb
            .iter()
            .find(|f| f.0 == *bus && f.1 == *vendor && f.2 == *id);
        if prev.is_none_or(|p| p.3 != *rating) {
            regressions.push(
                json!({"kind": "joint", "bus": bus, "vendor": vendor, "id": id,
                "before": prev.map_or("ok", |p| p.3.as_str()), "after": rating}),
            );
        }
    }
    for (bus, vendor, id, rating) in &fb {
        if !fa
            .iter()
            .any(|f| f.0 == *bus && f.1 == *vendor && f.2 == *id)
        {
            recoveries.push(
                json!({"kind": "joint", "bus": bus, "vendor": vendor, "id": id,
                "before": rating, "after": "ok"}),
            );
        }
    }
    let buses = |r: &Value| r["buses"].as_array().cloned().unwrap_or_default();
    for b in buses(after) {
        let n = b["bus"].as_u64().unwrap_or(0);
        let was_failed = buses(before)
            .iter()
            .find(|p| p["bus"].as_u64() == Some(n))
            .is_some_and(bus_failed);
        if bus_failed(&b) && !was_failed {
            regressions.push(
                json!({"kind": "bus", "bus": n, "before": "read", "after": "missing_or_failed"}),
            );
        }
    }
    for b in buses(before) {
        let n = b["bus"].as_u64().unwrap_or(0);
        let now = buses(after)
            .into_iter()
            .find(|p| p["bus"].as_u64() == Some(n));
        if bus_failed(&b) && now.as_ref().is_some_and(|p| !bus_failed(p)) {
            recoveries.push(
                json!({"kind": "bus", "bus": n, "before": "missing_or_failed", "after": "read"}),
            );
        }
    }
    let (rb, ra) = (
        before["readiness_status"].as_str().unwrap_or("fail"),
        after["readiness_status"].as_str().unwrap_or("fail"),
    );
    match readiness_rank(ra).cmp(&readiness_rank(rb)) {
        std::cmp::Ordering::Greater => {
            regressions.push(json!({"kind": "readiness", "before": rb, "after": ra}))
        }
        std::cmp::Ordering::Less => {
            recoveries.push(json!({"kind": "readiness", "before": rb, "after": ra}))
        }
        std::cmp::Ordering::Equal => {}
    }
    let (ob, oa) = (before["ok"] == true, after["ok"] == true);
    if ob && !oa {
        regressions.push(json!({"kind": "ok", "before": true, "after": false}));
    } else if !ob && oa {
        recoveries.push(json!({"kind": "ok", "before": false, "after": true}));
    }
    let mut delta = json!({});
    for k in ["total", "ok", "warn", "fault", "no_response"] {
        let d = |r: &Value| r["bus_summary"][k].as_i64().unwrap_or(0);
        delta[k] = json!(d(after) - d(before));
    }
    json!({
        "schema": SCHEMA,
        "regressed": !regressions.is_empty(),
        "regressions": regressions,
        "recoveries": recoveries,
        "bus_summary_delta": delta,
    })
}

/// Which failures make the diff exit 1: Any keeps the regression verdict; Hardware exits 1 on a joint regression, an after run whose verdict is hardware_failure, or any regression the after run's timing-only verdict does not explain, while an after run that failed only on runner loop timing (and has no joint regression) is non-fatal.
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

/// Records fail_on, and for hardware the exit_code it implies; regressed and the exit code under any are unchanged.
pub fn apply_fail_on(mut d: Value, fail_on: FailOn) -> Value {
    let joint_regression = d["regressions"]
        .as_array()
        .into_iter()
        .flatten()
        .any(|r| r["kind"] == "joint");
    let fail = match fail_on {
        FailOn::Any => d["regressed"] == true,
        // A regression is excused only when the after run failed solely on runner loop timing.
        FailOn::Hardware => {
            joint_regression
                || d["after_verdict"] == "hardware_failure"
                || (d["regressed"] == true && d["after_verdict"] != "timing_only")
        }
    };
    d["fail_on"] = json!(match fail_on {
        FailOn::Any => "any",
        FailOn::Hardware => "hardware",
    });
    if fail_on == FailOn::Hardware {
        d["exit_code"] = json!(u8::from(fail));
    }
    d
}

/// The exit code for a diff that went through apply_fail_on.
pub fn exit_code(d: &Value) -> i32 {
    d["exit_code"]
        .as_i64()
        .unwrap_or(i64::from(d["regressed"] == true)) as i32
}

/// The diff as an operator summary: one line per regression and recovery, then the verdict.
pub fn render(d: &Value) -> String {
    let line = |tag: &str, e: &Value| match e["kind"].as_str() {
        Some("joint") => format!(
            "{tag} bus {} {} id {}: {} -> {}\n",
            e["bus"],
            e["vendor"].as_str().unwrap_or(""),
            e["id"],
            e["before"].as_str().unwrap_or(""),
            e["after"].as_str().unwrap_or("")
        ),
        Some("bus") => format!(
            "{tag} bus {}: {} -> {}\n",
            e["bus"],
            e["before"].as_str().unwrap_or(""),
            e["after"].as_str().unwrap_or("")
        ),
        _ => format!(
            "{tag} {}: {} -> {}\n",
            e["kind"].as_str().unwrap_or(""),
            e["before"],
            e["after"]
        ),
    };
    let mut out = String::new();
    for e in d["regressions"].as_array().into_iter().flatten() {
        out += &line("REGRESSED", e);
    }
    for e in d["recoveries"].as_array().into_iter().flatten() {
        out += &line("RECOVERED", e);
    }
    let s = &d["bus_summary_delta"];
    out += &format!(
        "bus summary delta: ok {:+} warn {:+} fault {:+} no_response {:+}\n",
        s["ok"].as_i64().unwrap_or(0),
        s["warn"].as_i64().unwrap_or(0),
        s["fault"].as_i64().unwrap_or(0),
        s["no_response"].as_i64().unwrap_or(0)
    );
    let (vb, va) = (
        d["before_verdict"].as_str().unwrap_or("ok"),
        d["after_verdict"].as_str().unwrap_or("ok"),
    );
    if vb != "ok" || va != "ok" {
        out += &format!("run verdict: {vb} -> {va}\n");
    }
    if d["fail_on"] == "hardware" && d["after_verdict"] == "timing_only" && exit_code(d) == 0 {
        out += "fail-on hardware: the current run failed only on runner loop timing, not counted as a failure\n";
    }
    out += if d["regressed"] == true {
        "REGRESSED: the current bring-up is worse than the baseline\n"
    } else {
        "NO REGRESSION: nothing got worse since the baseline\n"
    };
    out
}

#[cfg(test)]
mod verdict_tests {
    use super::*;

    fn receipt(ok: bool, readiness: &str, failed: Value) -> Value {
        json!({"schema": "control.day_one/1", "ok": ok, "readiness_status": readiness, "bus_up_exit": 0,
            "buses": [{"bus": 0, "exit": 0, "failed_joints": failed}], "failed_joints": failed})
    }

    #[test]
    fn verdicts_name_ok_timing_only_and_hardware_failure_and_leave_the_diff_unchanged() {
        let pass = json!({"schema": "control.readiness/1", "checks": [{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": "fine"}]});
        let timing = json!({"schema": "control.readiness/1", "checks": [{"name": "loop timing against the preflight thresholds", "status": "fail",
            "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]});
        let ok = verdict(&receipt(true, "not_ready", json!([])), &pass);
        let timing_only = verdict(&receipt(false, "fail", json!([])), &timing);
        let hardware = verdict(
            &receipt(
                false,
                "not_ready",
                json!([{"vendor": "rmd", "id": 3, "rating": "no_response"}]),
            ),
            &Value::Null,
        );
        assert_eq!(ok, ("ok", None));
        assert_eq!(
            verdict(&receipt(true, "not_ready", json!([])), &Value::Null),
            ("ok", None)
        );
        assert_eq!(timing_only.0, "timing_only");
        assert!(timing_only
            .1
            .as_deref()
            .unwrap_or("")
            .contains("idle 1 kHz wakes over 10 us late"));
        assert_eq!(hardware.0, "hardware_failure");
        assert!(hardware.1.is_some());

        let base = receipt(true, "not_ready", json!([]));
        let plain = diff(&base, &base);
        for (b, a) in [
            (&ok, &ok),
            (&ok, &timing_only),
            (&ok, &hardware),
            (&hardware, &ok),
        ] {
            let d = with_verdicts(plain.clone(), b.clone(), a.clone());
            for k in [
                "schema",
                "regressed",
                "regressions",
                "recoveries",
                "bus_summary_delta",
            ] {
                assert_eq!(d[k], plain[k], "{k}");
            }
            assert_eq!(d["before_verdict"], b.0);
            assert_eq!(d["after_verdict"], a.0);
            let human = render(&d);
            if b.0 == "ok" && a.0 == "ok" {
                assert!(!human.contains("run verdict"), "{human}");
                assert!(
                    d.get("before_verdict_detail").is_none()
                        && d.get("after_verdict_detail").is_none()
                );
            } else {
                assert!(
                    human.contains(&format!("run verdict: {} -> {}\n", b.0, a.0)),
                    "{human}"
                );
            }
        }
    }
}
