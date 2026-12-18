//! The day-one receipt diff (CLI built as a bin alongside the tests, in debug or release): identical receipts exit 0, a newly faulted or silent joint, a readiness regression or ok true to false exit 1, a recovery alone exits 0, and a missing, unreadable or wrong-schema receipt exits 2.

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
    let out = Command::new(env!("CARGO_BIN_EXE_day_one_diff"))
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

/// Writes one archived run (summary.json plus, when given, readiness.json) in its own directory and returns the summary path.
fn archived(
    root: &std::path::Path,
    name: &str,
    ok: bool,
    readiness_status: &str,
    failed: &[(&str, u8, &str)],
    checks: Option<Value>,
) -> PathBuf {
    let dir = root.join(name);
    std::fs::create_dir_all(&dir).unwrap();
    let mut r: Value = serde_json::from_str(&receipt(ok, readiness_status, failed, false)).unwrap();
    r["readiness_path"] = json!(dir.join("readiness.json"));
    let summary = dir.join("summary.json");
    std::fs::write(&summary, r.to_string()).unwrap();
    if let Some(checks) = checks {
        std::fs::write(
            dir.join("readiness.json"),
            json!({"schema": "control.readiness/1", "checks": checks}).to_string(),
        )
        .unwrap();
    }
    summary
}

fn diff_cli(
    baseline: &std::path::Path,
    current: &std::path::Path,
    extra: &[&str],
) -> (String, i32) {
    let out = Command::new(env!("CARGO_BIN_EXE_day_one_diff"))
        .arg(baseline)
        .arg(current)
        .args(extra)
        .output()
        .expect("run day_one_diff");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap_or(-1),
    )
}

#[test]
fn run_verdicts_classify_each_side_in_json_and_human_output() {
    let root =
        std::env::temp_dir().join(format!("qrcl_day_one_diff_verdicts_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let pass = json!([{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": "fine"}]);
    let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
        "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
    let ok = archived(&root, "ok", true, "not_ready", &[], Some(pass));
    let timing_only = archived(&root, "timing", false, "fail", &[], Some(timing.clone()));
    let hardware = archived(
        &root,
        "hardware",
        false,
        "not_ready",
        &[("rmd", 3, "no_response")],
        None,
    );
    let cases = [
        (&ok, &ok, "ok", "ok", None),
        (
            &ok,
            &timing_only,
            "ok",
            "timing_only",
            Some("run verdict: ok -> timing_only\n"),
        ),
        (
            &ok,
            &hardware,
            "ok",
            "hardware_failure",
            Some("run verdict: ok -> hardware_failure\n"),
        ),
        (
            &hardware,
            &ok,
            "hardware_failure",
            "ok",
            Some("run verdict: hardware_failure -> ok\n"),
        ),
    ];
    for (before, after, vb, va, line) in cases {
        let (out, code) = diff_cli(before, after, &["--json"]);
        let d: Value = serde_json::from_str(out.trim()).expect("json");
        assert_eq!(d["schema"], "control.day_one_diff/1", "{d}");
        assert_eq!(d["before_verdict"], vb, "{d}");
        assert_eq!(d["after_verdict"], va, "{d}");
        assert_eq!(d.get("before_verdict_detail").is_some(), vb != "ok", "{d}");
        assert_eq!(d.get("after_verdict_detail").is_some(), va != "ok", "{d}");
        assert_eq!(code, i32::from(d["regressed"] == true), "{d}");
        let (human, hcode) = diff_cli(before, after, &[]);
        assert_eq!(hcode, code, "{human}");
        match line {
            Some(l) => assert!(human.contains(l), "{human}"),
            None => assert!(!human.contains("run verdict"), "{human}"),
        }
    }
    // A timing-only run regresses only through the existing readiness and ok rules; verdicts do not change the exit code.
    let (_, code) = diff_cli(&ok, &timing_only, &[]);
    assert_eq!(code, 1);
    let (_, code) = diff_cli(&hardware, &ok, &[]);
    assert_eq!(code, 0);
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn fail_on_hardware_ignores_a_timing_only_after_run_and_fails_joint_or_hardware_failures() {
    let root =
        std::env::temp_dir().join(format!("qrcl_day_one_diff_fail_on_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let pass = json!([{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": "fine"}]);
    let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
        "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
    let other =
        json!([{"name": "encoder feedback rate and age", "status": "fail", "detail": "slow"}]);
    let ok = archived(&root, "ok", true, "not_ready", &[], Some(pass));
    let timing_only = archived(&root, "timing", false, "fail", &[], Some(timing.clone()));
    let hw_receipt = archived(&root, "hw_receipt", false, "fail", &[], Some(other));
    let joint = archived(
        &root,
        "joint",
        false,
        "not_ready",
        &[("rmd", 3, "no_response")],
        None,
    );

    // (after, any exit, hardware exit, after_verdict)
    let cases = [
        (&ok, 0, 0, "ok"),
        (&timing_only, 1, 0, "timing_only"),
        (&hw_receipt, 1, 1, "hardware_failure"),
        (&joint, 1, 1, "hardware_failure"),
    ];
    for (after, any_code, hw_code, verdict) in cases {
        for (extra, mode, code) in [
            (vec!["--json"], "any", any_code),
            (vec!["--json", "--fail-on", "any"], "any", any_code),
            (vec!["--json", "--fail-on", "hardware"], "hardware", hw_code),
        ] {
            let (out, got) = diff_cli(&ok, after, &extra);
            let d: Value =
                serde_json::from_str(out.trim()).unwrap_or_else(|e| panic!("{e}: {out}"));
            assert_eq!(got, code, "{extra:?}: {d}");
            assert_eq!(d["fail_on"], mode, "{d}");
            assert_eq!(d["after_verdict"], verdict, "{d}");
            assert_eq!(d["regressed"], any_code == 1, "{d}");
            assert_eq!(d.get("exit_code").is_some(), mode == "hardware", "{d}");
            if mode == "hardware" {
                assert_eq!(d["exit_code"], code, "{d}");
            }
        }
        let (human, got) = diff_cli(&ok, after, &["--fail-on", "hardware"]);
        assert_eq!(got, hw_code, "{human}");
        assert_eq!(
            human.contains("fail-on hardware: the current run failed only on runner loop timing"),
            verdict == "timing_only" && hw_code == 0,
            "{human}"
        );
        let (human, got) = diff_cli(&ok, after, &[]);
        assert_eq!(got, any_code, "{human}");
        assert!(!human.contains("fail-on hardware"), "{human}");
    }
    // A timing-only after run that also has a joint regression still fails under hardware.
    let timing_joint = archived(
        &root,
        "timing_joint",
        false,
        "fail",
        &[("rmd", 3, "no_response")],
        Some(timing),
    );
    let (_, code) = diff_cli(&ok, &timing_joint, &["--fail-on", "hardware"]);
    assert_eq!(code, 1);
    for bad in [&["--fail-on", "sometimes"][..], &["--fail-on"][..]] {
        let (out, code) = diff_cli(&ok, &ok, bad);
        assert_eq!(code, 2, "{bad:?}: {out}");
        assert!(out.contains("--fail-on needs any or hardware"), "{out}");
    }
    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn fail_on_hardware_still_fails_a_readiness_regression_whose_after_verdict_is_ok() {
    let root = std::env::temp_dir().join(format!("qrcl_day_one_diff_ready_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let pass = json!([{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": "fine"}]);
    let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
        "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
    let ok = archived(&root, "ok", true, "not_ready", &[], Some(pass.clone()));
    // Readiness got worse (not_ready -> fail) but the receipt is still ok, so the after verdict is ok.
    let readiness_worse = archived(&root, "ready_worse", true, "fail", &[], Some(pass));
    let timing_only = archived(&root, "timing", false, "fail", &[], Some(timing));

    let (out, code) = diff_cli(&ok, &readiness_worse, &["--json"]);
    let d: Value = serde_json::from_str(out.trim()).unwrap();
    assert_eq!(d["regressed"], true, "{d}");
    assert_eq!(d["after_verdict"], "ok", "{d}");
    assert_eq!(code, 1, "{d}");
    for extra in [
        vec![],
        vec!["--fail-on", "any"],
        vec!["--fail-on", "hardware"],
    ] {
        let (out, code) = diff_cli(&ok, &readiness_worse, &extra);
        assert_eq!(code, 1, "{extra:?}: {out}");
        let (out, code) = diff_cli(
            &ok,
            &readiness_worse,
            &[extra.as_slice(), &["--json"]].concat(),
        );
        let d: Value = serde_json::from_str(out.trim()).unwrap();
        assert_eq!(code, 1, "{extra:?}: {d}");
    }
    let (out, code) = diff_cli(&ok, &timing_only, &["--fail-on", "hardware", "--json"]);
    let d: Value = serde_json::from_str(out.trim()).unwrap();
    assert_eq!(d["after_verdict"], "timing_only", "{d}");
    assert_eq!(d["regressed"], true, "{d}");
    assert_eq!(code, 0, "{d}");
    let (_, code) = diff_cli(&ok, &timing_only, &[]);
    assert_eq!(code, 1);
    let _ = std::fs::remove_dir_all(&root);
}
