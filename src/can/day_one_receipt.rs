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
