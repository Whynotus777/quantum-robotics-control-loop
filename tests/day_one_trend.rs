//! The day-one trend tool: an all-healthy series exits 0, a joint that fails in some runs is flaky and one that fails in every run it was seen is persistent (both exit 1), empty or malformed input exits 2, and receipts are ordered by timestamp regardless of argument order.

use std::path::{Path, PathBuf};
use std::process::Command;

use serde_json::{json, Value};

/// A run directory with summary.json and its bus_diag-bus0.json snapshot; joints are (vendor, id, status).
fn run_dir(
    root: &Path,
    name: &str,
    ts: &str,
    ok: bool,
    readiness: &str,
    joints: &[(&str, u8, &str)],
) -> PathBuf {
    let dir = root.join(name);
    std::fs::create_dir_all(&dir).unwrap();
    let snap: Vec<Value> = joints
        .iter()
        .map(|(v, id, s)| json!({"vendor": v, "id": id, "status": s}))
        .collect();
    let failed: Vec<Value> = joints
        .iter()
        .filter(|j| matches!(j.2, "fault" | "no_response"))
        .map(|(v, id, s)| json!({"vendor": v, "id": id, "rating": s}))
        .collect();
    std::fs::write(
        dir.join("bus_diag-bus0.json"),
        json!({"schema": "control.bus_diag/1", "joints": snap}).to_string(),
    )
    .unwrap();
    std::fs::write(
        dir.join("summary.json"),
        json!({"schema": "control.day_one/1", "timestamp": ts, "ok": ok, "readiness_status": readiness,
            "buses": [{"bus": 0, "path": dir.join("bus_diag-bus0.json"), "failed_joints": failed}]})
        .to_string(),
    )
    .unwrap();
    dir
}

fn trend(args: &[&str]) -> (String, i32) {
    let out = Command::new(env!("CARGO_BIN_EXE_day_one_trend"))
        .args(args)
        .output()
        .expect("run day_one_trend");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap_or(-1),
    )
}

fn root(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("qrcl_day_one_trend_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn joint(t: &Value, id: u64) -> &Value {
    t["joints"]
        .as_array()
        .unwrap()
        .iter()
        .find(|j| j["id"] == id)
        .expect("joint")
}

const HEALTHY: &[(&str, u8, &str)] = &[("odrive", 1, "ok"), ("rmd", 3, "ok"), ("ak", 7, "warn")];

#[test]
fn an_all_healthy_series_exits_zero_with_pass_rate_and_readiness_counts() {
    let r = root("healthy");
    run_dir(&r, "a", "2026-12-18T01:00:00Z", true, "not_ready", HEALTHY);
    run_dir(&r, "b", "2026-12-18T02:00:00Z", true, "ready", HEALTHY);
    let (out, code) = trend(&[r.to_str().unwrap(), "--json"]);
    let t: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 0, "{out}");
    assert_eq!(t["schema"], "control.day_one_trend/1");
    assert_eq!(t["runs"], 2);
    assert_eq!(t["pass_rate"], 1.0);
    assert_eq!(t["readiness"]["ready"], 1);
    assert_eq!(t["readiness"]["not_ready"], 1);
    assert_eq!(joint(&t, 7)["warn"], 2);
    assert_eq!(joint(&t, 7)["class"], "healthy");
    let (out, code) = trend(&[r.to_str().unwrap()]);
    assert_eq!(code, 0);
    assert!(out.contains("HEALTHY"), "{out}");
}

#[test]
fn a_joint_failing_in_some_runs_is_flaky_and_one_failing_in_all_is_persistent() {
    let r = root("flaky");
    run_dir(&r, "a", "2026-12-18T01:00:00Z", true, "ready", HEALTHY);
    run_dir(
        &r,
        "b",
        "2026-12-18T02:00:00Z",
        false,
        "ready",
        &[
            ("odrive", 1, "ok"),
            ("rmd", 3, "no_response"),
            ("ak", 7, "fault"),
        ],
    );
    run_dir(
        &r,
        "c",
        "2026-12-18T03:00:00Z",
        false,
        "fail",
        &[("odrive", 1, "ok"), ("rmd", 3, "ok"), ("ak", 7, "fault")],
    );
    let (out, code) = trend(&[r.to_str().unwrap(), "--json"]);
    let t: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 1, "{out}");
    assert_eq!(t["passed"], 1);
    assert_eq!(t["pass_rate"], 0.333);
    assert_eq!(t["readiness"]["fail"], 1);
    assert_eq!(joint(&t, 1)["class"], "healthy");
    assert_eq!(joint(&t, 3)["class"], "flaky");
    assert_eq!(joint(&t, 3)["no_response"], 1);
    // Run a rated the AK warn, so it failed in 2 of 3 runs: flaky, not persistent.
    assert_eq!(joint(&t, 7)["class"], "flaky");
    assert_eq!(joint(&t, 7)["fault"], 2);
    assert_eq!(joint(&t, 7)["seen"], 3);
    let (out, code) = trend(&[r.to_str().unwrap()]);
    assert_eq!(code, 1);
    assert!(out.contains("FLAKY      bus 0 rmd id 3"), "{out}");
    assert!(out.contains("FLAKY      bus 0 ak id 7"), "{out}");
}

#[test]
fn a_persistent_fault_alone_exits_one_and_a_missing_snapshot_falls_back_to_failed_joints() {
    let r = root("persistent");
    for (n, ts) in [("a", "2026-12-18T01:00:00Z"), ("b", "2026-12-18T02:00:00Z")] {
        let d = run_dir(r.as_path(), n, ts, false, "ready", &[("ak", 7, "fault")]);
        std::fs::remove_file(d.join("bus_diag-bus0.json")).unwrap();
    }
    let (out, code) = trend(&[r.to_str().unwrap(), "--json"]);
    let t: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 1, "{out}");
    assert_eq!(joint(&t, 7)["class"], "persistent");
}

#[test]
fn empty_or_malformed_input_exits_two() {
    let r = root("bad");
    assert_eq!(trend(&[r.to_str().unwrap()]).1, 2);
    assert_eq!(trend(&[]).1, 2);
    std::fs::write(r.join("summary.json"), "not json").unwrap();
    assert_eq!(trend(&[r.join("summary.json").to_str().unwrap()]).1, 2);
    std::fs::write(r.join("summary.json"), r#"{"schema":"control.bus_diag/1"}"#).unwrap();
    assert_eq!(trend(&[r.join("summary.json").to_str().unwrap()]).1, 2);
    assert_eq!(trend(&["/nonexistent/summary.json"]).1, 2);
}

#[test]
fn receipts_are_ordered_by_timestamp_whatever_the_argument_order() {
    let r = root("order");
    let late = run_dir(&r, "late", "2026-12-18T05:00:00Z", true, "ready", HEALTHY);
    let early = run_dir(&r, "early", "2026-12-18T01:00:00Z", true, "ready", HEALTHY);
    let (out, code) = trend(&[
        late.join("summary.json").to_str().unwrap(),
        early.join("summary.json").to_str().unwrap(),
        "--json",
    ]);
    let t: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 0, "{out}");
    assert_eq!(t["first"], "2026-12-18T01:00:00Z");
    assert_eq!(t["last"], "2026-12-18T05:00:00Z");
}

#[test]
fn keep_limits_the_trend_to_the_most_recent_runs_and_rejects_a_bad_count() {
    let r = root("keep");
    run_dir(
        &r,
        "a",
        "2026-12-18T01:00:00Z",
        false,
        "fail",
        &[("rmd", 3, "no_response")],
    );
    run_dir(
        &r,
        "b",
        "2026-12-18T02:00:00Z",
        true,
        "ready",
        &[("rmd", 3, "ok")],
    );
    run_dir(
        &r,
        "c",
        "2026-12-18T03:00:00Z",
        true,
        "ready",
        &[("rmd", 3, "ok")],
    );
    let dir = r.to_str().unwrap();
    let (out, code) = trend(&[dir, "--json"]);
    let all: Value = serde_json::from_str(out.trim()).unwrap();
    assert_eq!(code, 1, "{out}");
    assert_eq!(all["window_size"], 3);
    assert_eq!(all["total_archived_runs"], 3);
    assert_eq!(all["requested_keep"], Value::Null, "{all}");
    assert_eq!(all["healthy"], false, "{all}");
    assert_eq!(all["exit_code"], 1, "{all}");
    let (out, code) = trend(&[dir, "--json", "--keep", "2"]);
    let w: Value = serde_json::from_str(out.trim()).unwrap();
    assert_eq!(code, 0, "{out}");
    assert_eq!(w["runs"], 2);
    assert_eq!(w["window_size"], 2);
    assert_eq!(w["total_archived_runs"], 3);
    assert_eq!(w["first"], "2026-12-18T02:00:00Z");
    assert_eq!(w["requested_keep"], 2, "{w}");
    assert_eq!(w["healthy"], true, "{w}");
    assert_eq!(w["exit_code"], code, "{w}");
    let (out, code) = trend(&[dir, "--json", "--keep", "9"]);
    let wide: Value = serde_json::from_str(out.trim()).unwrap();
    assert_eq!(code, 1, "{out}");
    assert_eq!(wide["requested_keep"], 9, "{wide}");
    assert_eq!(wide["window_size"], 3, "{wide}");
    assert_eq!(wide["exit_code"], 1, "{wide}");
    for bad in [&["--keep", "0"][..], &["--keep", "x"][..], &["--keep"][..]] {
        let mut args = vec![dir];
        args.extend_from_slice(bad);
        let (out, code) = trend(&args);
        assert_eq!(code, 2, "{bad:?}: {out}");
    }
}
