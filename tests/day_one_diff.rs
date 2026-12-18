//! The day-one receipt diff (CLI built for the test's own profile, debug or release): identical receipts exit 0, a newly faulted or silent joint, a readiness regression or ok true to false exit 1, a recovery alone exits 0, and a missing, unreadable or wrong-schema receipt exits 2.

use std::path::PathBuf;
use std::process::Command;

use serde_json::{json, Value};

fn receipt(ok: bool, readiness: &str, failed: &[(&str, u8, &str)], bus_error: bool) -> String {
    let joints: Vec<Value> = failed
        .iter()
        .map(|(v, id, r)| json!({"vendor": v, "id": id, "rating": r}))
        .collect();
    let mut bus = json!({"bus": 0, "interface": "vcan0", "path": "bus_diag-bus0.json", "exit": i32::from(!failed.is_empty()), "failed_joints": joints,
        "summary": {"total": 4, "ok": 4 - failed.len(), "warn": 0,
            "fault": failed.iter().filter(|f| f.2 == "fault").count(),
            "no_response": failed.iter().filter(|f| f.2 == "no_response").count()}});
    if bus_error {
        bus["error"] = json!("cannot read bus_diag-bus0.json");
        bus["summary"] = Value::Null;
    }
    json!({"schema": "control.day_one/1", "ok": ok, "readiness_status": readiness, "buses": [bus],
        "bus_summary": bus["summary"], "failed_joints": joints})
    .to_string()
}

fn run(baseline: Option<&str>, current: Option<&str>, extra: &[&str]) -> (String, i32) {
    let dir = std::env::temp_dir().join(format!(
        "qrcl_day_one_diff_{}_{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    let put = |name: &str, text: Option<&str>| -> PathBuf {
        let p = dir.join(name);
        let _ = std::fs::remove_file(&p);
        if let Some(t) = text {
            std::fs::write(&p, t).unwrap();
        }
        p
    };
    let (b, c) = (put("baseline.json", baseline), put("current.json", current));
    // cargo test --all-targets compiles examples but leaves only hashed files, so build the example for this profile, then run it from beside this test binary's deps dir.
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    let mut build = Command::new(env!("CARGO"));
    build.args(["build", "-q", "--example", "day_one_diff"]);
    if profile == "release" {
        build.arg("--release");
    }
    assert!(build
        .status()
        .expect("cargo build --example day_one_diff")
        .success());
    let exe = std::env::current_exe().unwrap();
    let out = Command::new(
        exe.parent()
            .unwrap()
            .parent()
            .unwrap()
            .join("examples/day_one_diff"),
    )
    .arg(&b)
    .arg(&c)
    .args(extra)
    .output()
    .expect("run day_one_diff");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap_or(-1),
    )
}

#[test]
fn identical_receipts_have_no_regression() {
    let r = receipt(true, "not_ready", &[], false);
    let (out, code) = run(Some(&r), Some(&r), &[]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("NO REGRESSION"), "{out}");
    let (out, code) = run(Some(&r), Some(&r), &["--json"]);
    let d: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 0);
    assert_eq!(d["schema"], "control.day_one_diff/1");
    assert_eq!(d["regressed"], false);
}

#[test]
fn a_newly_faulted_or_silent_joint_is_a_regression() {
    let base = receipt(true, "not_ready", &[], false);
    let now = receipt(
        false,
        "not_ready",
        &[("rmd", 3, "no_response"), ("ak", 7, "fault")],
        false,
    );
    let (out, code) = run(Some(&base), Some(&now), &["--json"]);
    let d: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 1, "{out}");
    assert_eq!(d["regressed"], true);
    assert_eq!(
        d["regressions"][0],
        json!({"kind": "joint", "bus": 0, "vendor": "rmd", "id": 3, "before": "ok", "after": "no_response"})
    );
    assert_eq!(d["regressions"][1]["vendor"], "ak");
    assert_eq!(d["bus_summary_delta"]["fault"], 1);
    assert_eq!(d["bus_summary_delta"]["no_response"], 1);
    let (out, code) = run(Some(&base), Some(&now), &[]);
    assert_eq!(code, 1);
    assert!(
        out.contains("REGRESSED bus 0 rmd id 3: ok -> no_response"),
        "{out}"
    );
}

#[test]
fn a_readiness_regression_a_newly_errored_bus_and_ok_true_to_false_regress() {
    let base = receipt(true, "ready", &[], false);
    let (_, code) = run(
        Some(&base),
        Some(&receipt(true, "not_ready", &[], false)),
        &[],
    );
    assert_eq!(code, 1);
    let (_, code) = run(
        Some(&receipt(true, "not_ready", &[], false)),
        Some(&receipt(true, "fail", &[], false)),
        &[],
    );
    assert_eq!(code, 1);
    let (out, code) = run(
        Some(&base),
        Some(&receipt(true, "ready", &[], true)),
        &["--json"],
    );
    let d: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 1);
    assert!(d["regressions"]
        .as_array()
        .unwrap()
        .iter()
        .any(|e| e["kind"] == "bus"));
    let (_, code) = run(Some(&base), Some(&receipt(false, "ready", &[], false)), &[]);
    assert_eq!(code, 1);
}

#[test]
fn a_recovery_alone_exits_zero() {
    let base = receipt(false, "fail", &[("ak", 7, "fault")], false);
    let now = receipt(true, "not_ready", &[], false);
    let (out, code) = run(Some(&base), Some(&now), &["--json"]);
    let d: Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(code, 0, "{out}");
    assert_eq!(d["regressed"], false);
    assert_eq!(d["recoveries"].as_array().unwrap().len(), 3, "{d}");
}

#[test]
fn a_missing_unreadable_or_wrong_schema_receipt_exits_two() {
    let good = receipt(true, "ready", &[], false);
    assert_eq!(run(Some(&good), None, &[]).1, 2);
    assert_eq!(run(Some("not json"), Some(&good), &[]).1, 2);
    assert_eq!(
        run(Some(&good), Some(r#"{"schema":"control.bus_diag/1"}"#), &[]).1,
        2
    );
}
