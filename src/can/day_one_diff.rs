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
    out += if d["regressed"] == true {
        "REGRESSED: the current bring-up is worse than the baseline\n"
    } else {
        "NO REGRESSION: nothing got worse since the baseline\n"
    };
    out
}
