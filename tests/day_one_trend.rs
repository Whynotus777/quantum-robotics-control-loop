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

#[test]
fn trend_json_splits_failed_runs_into_timing_only_and_hardware_failures() {
    let r = root("failures");
    let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
        "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
    let okc = json!([{"name": "loop timing against the preflight thresholds", "status": "pass", "detail": "fine"}]);
    let healthy = [("odrive", 1, "ok"), ("rmd", 3, "ok")];
    let faulted = [("odrive", 1, "ok"), ("rmd", 3, "no_response")];
    let counts = |dir: &Path| {
        let (out, code) = trend(&[dir.to_str().unwrap(), "--json"]);
        let t: Value = serde_json::from_str(out.trim()).unwrap();
        (
            t["failed_runs"].clone(),
            t["timing_only_failures"].clone(),
            t["hardware_failures"].clone(),
            code,
        )
    };
    // All ok.
    let a = r.join("all_ok");
    for (n, ts) in [("a", "2026-12-18T01:00:00Z"), ("b", "2026-12-18T02:00:00Z")] {
        let d = run_dir(&a, n, ts, true, "not_ready", &healthy);
        std::fs::write(
            d.join("readiness.json"),
            json!({"schema": "control.readiness/1", "checks": okc}).to_string(),
        )
        .unwrap();
    }
    assert_eq!(counts(&a), (json!(0), json!(0), json!(0), 0));
    // One run failed only on readiness loop timing.
    let b = r.join("timing");
    let d = run_dir(&b, "a", "2026-12-18T01:00:00Z", true, "not_ready", &healthy);
    std::fs::write(
        d.join("readiness.json"),
        json!({"schema": "control.readiness/1", "checks": okc}).to_string(),
    )
    .unwrap();
    let d = run_dir(&b, "b", "2026-12-18T02:00:00Z", false, "fail", &healthy);
    std::fs::write(
        d.join("readiness.json"),
        json!({"schema": "control.readiness/1", "checks": timing}).to_string(),
    )
    .unwrap();
    assert_eq!(counts(&b), (json!(1), json!(1), json!(0), 0));
    // One run failed on a silent joint.
    let c = r.join("hardware");
    run_dir(&c, "a", "2026-12-18T01:00:00Z", true, "not_ready", &healthy);
    run_dir(&c, "b", "2026-12-18T02:00:00Z", false, "fail", &faulted);
    assert_eq!(counts(&c), (json!(1), json!(0), json!(1), 1));
    // Mixed: one timing-only, one hardware.
    let m = r.join("mixed");
    let d = run_dir(&m, "a", "2026-12-18T01:00:00Z", false, "fail", &healthy);
    std::fs::write(
        d.join("readiness.json"),
        json!({"schema": "control.readiness/1", "checks": timing}).to_string(),
    )
    .unwrap();
    run_dir(&m, "b", "2026-12-18T02:00:00Z", false, "fail", &faulted);
    assert_eq!(counts(&m), (json!(2), json!(1), json!(1), 1));
    // Human output names the breakdown only when a run failed.
    let human = |dir: &Path| trend(&[dir.to_str().unwrap()]).0;
    assert!(!human(&a).contains("failed runs"), "{}", human(&a));
    assert!(
        human(&b).contains("\nfailed runs 1: 1 timing-only, 0 hardware\n"),
        "{}",
        human(&b)
    );
    assert!(
        human(&c).contains("\nfailed runs 1: 0 timing-only, 1 hardware\n"),
        "{}",
        human(&c)
    );
    assert!(
        human(&m).contains("\nfailed runs 2: 1 timing-only, 1 hardware\n"),
        "{}",
        human(&m)
    );
}

#[test]
fn fail_on_hardware_fails_hardware_failures_and_tolerates_timing_only_failures() {
    let r = root("fail_on");
    let timing = json!([{"name": "loop timing against the preflight thresholds", "status": "fail",
        "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]);
    let other =
        json!([{"name": "encoder feedback rate and age", "status": "fail", "detail": "slow"}]);
    let healthy = [("odrive", 1, "ok"), ("rmd", 3, "ok")];
    let faulted = [("odrive", 1, "ok"), ("rmd", 3, "no_response")];
    let ok_run = |dir: &Path, n: &str, ts: &str| run_dir(dir, n, ts, true, "not_ready", &healthy);
    let timing_run = |dir: &Path, n: &str, ts: &str| {
        let d = run_dir(dir, n, ts, false, "fail", &healthy);
        std::fs::write(
            d.join("readiness.json"),
            json!({"schema": "control.readiness/1", "checks": timing}).to_string(),
        )
        .unwrap();
    };
    // A receipt that failed for a non-timing readiness reason while every joint stayed ok.
    let hw_receipt_run = |dir: &Path, n: &str, ts: &str| {
        let d = run_dir(dir, n, ts, false, "fail", &healthy);
        std::fs::write(
            d.join("readiness.json"),
            json!({"schema": "control.readiness/1", "checks": other}).to_string(),
        )
        .unwrap();
    };
    let clean = r.join("clean");
    ok_run(&clean, "a", "2026-12-18T01:00:00Z");
    ok_run(&clean, "b", "2026-12-18T02:00:00Z");
    let timing_only = r.join("timing");
    ok_run(&timing_only, "a", "2026-12-18T01:00:00Z");
    timing_run(&timing_only, "b", "2026-12-18T02:00:00Z");
    let hardware = r.join("hardware");
    ok_run(&hardware, "a", "2026-12-18T01:00:00Z");
    hw_receipt_run(&hardware, "b", "2026-12-18T02:00:00Z");
    let joint = r.join("joint");
    ok_run(&joint, "a", "2026-12-18T01:00:00Z");
    run_dir(
        &joint,
        "b",
        "2026-12-18T02:00:00Z",
        false,
        "not_ready",
        &faulted,
    );
    let mixed = r.join("mixed");
    timing_run(&mixed, "a", "2026-12-18T01:00:00Z");
    hw_receipt_run(&mixed, "b", "2026-12-18T02:00:00Z");

    // (dir, any exit, hardware exit, timing_only, hardware_failures)
    let cases = [
        (&clean, 0, 0, 0, 0),
        (&timing_only, 0, 0, 1, 0),
        (&hardware, 0, 1, 0, 1),
        (&joint, 1, 1, 0, 1),
        (&mixed, 0, 1, 1, 1),
    ];
    for (dir, any_code, hw_code, t, h) in cases {
        let d = dir.to_str().unwrap();
        for (args, mode, code) in [
            (vec![d, "--json"], "any", any_code),
            (vec![d, "--json", "--fail-on", "any"], "any", any_code),
            (
                vec![d, "--json", "--fail-on", "hardware"],
                "hardware",
                hw_code,
            ),
        ] {
            let (out, got) = trend(&args);
            let v: Value =
                serde_json::from_str(out.trim()).unwrap_or_else(|e| panic!("{e}: {out}"));
            assert_eq!(got, code, "{d} {args:?}: {v}");
            assert_eq!(v["exit_code"], code, "{d} {args:?}: {v}");
            assert_eq!(v["fail_on"], mode, "{v}");
            assert_eq!(v["timing_only_failures"], t, "{v}");
            assert_eq!(v["hardware_failures"], h, "{v}");
            assert_eq!(v["healthy"], any_code == 0, "{v}");
        }
        let (human, got) = trend(&[d, "--fail-on", "hardware"]);
        assert_eq!(got, hw_code, "{human}");
        assert_eq!(
            human.contains("timing-only failure(s) not counted as failures"),
            t > 0,
            "{human}"
        );
        assert_eq!(
            human.contains("HARDWARE FAILURE"),
            hw_code == 1 && any_code == 0,
            "{human}"
        );
        let (human, got) = trend(&[d]);
        assert_eq!(got, any_code, "{human}");
        assert!(!human.contains("fail-on hardware"), "{human}");
    }
    for bad in [&["--fail-on", "sometimes"][..], &["--fail-on"][..]] {
        let mut args = vec![clean.to_str().unwrap()];
        args.extend_from_slice(bad);
        let (out, code) = trend(&args);
        assert_eq!(code, 2, "{bad:?}: {out}");
        assert!(out.contains("--fail-on needs any or hardware"), "{out}");
    }
}
