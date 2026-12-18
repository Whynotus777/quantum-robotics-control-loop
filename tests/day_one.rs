//! The day-one bring-up script's dry run: it prints each step in order (including the layout-driven odrive_diag snapshot plan), handles mixed-vendor layouts cleanly, prints the control.readiness/1 report and control.day_one/1 receipt paths it would write, refuses unknown options and a missing baseline, names the diff it would write against a baseline, and sends nothing.

use std::process::Command;

fn day_one(args: &[&str]) -> (String, i32) {
    let out = Command::new("bash")
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts/day_one.sh"))
        .args(args)
        .output()
        .expect("run scripts/day_one.sh");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap(),
    )
}

#[test]
fn the_dry_run_prints_the_steps_in_order_and_sends_nothing() {
    let (out, code) = day_one(&["--if", "can0", "--assign", "0x0102030405:3"]);
    assert_eq!(code, 0, "{out}");
    let steps = [
        "== build",
        "== 1. bus up",
        "== 2. drives on the bus",
        "== 3. health snapshot",
        "== 4. what readiness",
        "== 5. readiness",
    ];
    let mut at = 0;
    for s in steps {
        at += out[at..]
            .find(s)
            .unwrap_or_else(|| panic!("missing or out of order: {s}\n{out}"));
    }
    for want in [
        "ip link set can0 type can bitrate 1000000",
        "odrive_address enumerate",
        "DRY RUN: would send id 0x7e6",
        "odrive_diag plan for can0 (dry run",
        "odrive_diag --can can0 --layout layouts/odrive-3-bringup.layout --report json",
        "bus_diag --can can0 --layout layouts/odrive-3-bringup.layout --bus 0 --report json > day-one-artifacts/bus_diag-bus0.json",
        "readiness plan for can0 (dry run",
        "would write day-one-artifacts/readiness.json (control.readiness/1) and day-one-artifacts/summary.json (control.day_one/1) on --live",
        "dry run only: nothing was sent",
    ] {
        assert!(out.contains(want), "missing {want:?}\n{out}");
    }
    assert!(
        out.contains("no --yes: nothing moves"),
        "the dry run offers motion\n{out}"
    );
}

#[test]
fn the_dry_run_handles_a_mixed_vendor_layout_cleanly() {
    let (out, code) = day_one(&["--if", "can0", "--layout", "layouts/mixed-6.layout"]);
    assert_eq!(code, 0, "{out}");
    for want in [
        "bus_diag plan for can0 bus 0",
        "joint 2 ak id=1",
        "bus_diag --can can1 --layout layouts/mixed-6.layout --bus 1",
        "bus_diag --can can2 --layout layouts/mixed-6.layout --bus 2",
        "bus_diag-bus2.json",
    ] {
        assert!(
            out.contains(want),
            "missing {want:?}
{out}"
        );
    }
    assert!(!out.contains("odrive_diag plan"), "{out}");
}

#[test]
fn a_cia402_only_layout_uses_bus_diag_and_skips_the_odrive_serial_step() {
    let dir = std::env::temp_dir().join("qrcl_day_one_cia402.layout");
    std::fs::write(&dir, "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=1 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3 rated=5\n").unwrap();
    let (out, code) = day_one(&["--if", "can0", "--layout", dir.to_str().unwrap()]);
    let _ = std::fs::remove_file(&dir);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("joint 0 cia402 id=1"), "{out}");
    assert!(out.contains("bus_diag-bus0.json"), "{out}");
    assert!(!out.contains("odrive_address enumerate"), "{out}");
    assert!(!out.contains("odrive_diag plan"), "{out}");
}

#[test]
fn an_unknown_option_is_refused() {
    let (out, code) = day_one(&["--bogus"]);
    assert_eq!(code, 64, "{out}");
}

#[test]
fn the_dry_run_names_the_receipt_under_the_given_out_dir_and_writes_nothing() {
    let out_dir = std::env::temp_dir().join(format!("qrcl_day_one_dry_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&out_dir);
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--layout",
        "layouts/mixed-6.layout",
        "--out",
        out_dir.to_str().unwrap(),
    ]);
    assert_eq!(code, 0, "{out}");
    let want = format!(
        "would write {}/readiness.json (control.readiness/1) and {}/summary.json (control.day_one/1) on --live",
        out_dir.display(),
        out_dir.display()
    );
    assert!(out.contains(&want), "missing {want:?}\n{out}");
    assert!(
        !out_dir.exists(),
        "the dry run must not create {}",
        out_dir.display()
    );
}

#[test]
fn the_baseline_flag_names_the_diff_it_would_write_and_a_missing_baseline_is_refused() {
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--out",
        "/tmp/qrcl_day_one_baseline_dry",
        "--baseline",
        "scripts/day_one.sh",
    ]);
    assert_eq!(code, 0, "{out}");
    let want = "would write /tmp/qrcl_day_one_baseline_dry/diff.json (control.day_one_diff/1) against baseline scripts/day_one.sh on --live";
    assert!(out.contains(want), "missing {want:?}\n{out}");
    assert!(!std::path::Path::new("/tmp/qrcl_day_one_baseline_dry").exists());

    let (out, code) = day_one(&["--baseline", "/nonexistent/summary.json"]);
    assert_eq!(code, 64, "{out}");
    assert!(
        out.contains("baseline /nonexistent/summary.json not found"),
        "{out}"
    );
}

#[test]
fn the_history_flag_names_the_trend_it_would_write_and_writes_nothing() {
    let base =
        std::env::temp_dir().join(format!("qrcl_day_one_history_dry_{}", std::process::id()));
    let (out_dir, history) = (base.join("out"), base.join("history"));
    let _ = std::fs::remove_dir_all(&base);
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--out",
        out_dir.to_str().unwrap(),
        "--history",
        history.to_str().unwrap(),
    ]);
    assert_eq!(code, 0, "{out}");
    let want = format!(
        "would archive {}/summary.json into {} and write {}/trend.json (control.day_one_trend/1) over it on --live",
        out_dir.display(),
        history.display(),
        out_dir.display()
    );
    assert!(out.contains(&want), "missing {want:?}\n{out}");
    assert!(
        !base.exists(),
        "the dry run must not create {}",
        base.display()
    );
}

#[test]
fn a_history_that_is_a_file_or_missing_its_argument_is_refused() {
    let (out, code) = day_one(&["--history", "scripts/day_one.sh"]);
    assert_eq!(code, 64, "{out}");
    assert!(
        out.contains("history scripts/day_one.sh is not a directory"),
        "{out}"
    );
    let (out, code) = day_one(&["--history"]);
    assert_eq!(code, 64, "{out}");
    assert!(out.contains("--history needs a directory"), "{out}");
}

#[test]
fn the_dry_run_says_trend_fail_is_armed_and_writes_nothing() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_day_one_trend_fail_dry_{}",
        std::process::id()
    ));
    let (out_dir, history) = (base.join("out"), base.join("history"));
    let _ = std::fs::remove_dir_all(&base);
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--out",
        out_dir.to_str().unwrap(),
        "--history",
        history.to_str().unwrap(),
        "--trend-fail",
    ]);
    assert_eq!(code, 0, "{out}");
    let want = format!(
        "--trend-fail is armed: a live run would exit 1 if the history in {} has a flaky or persistently failed joint",
        history.display()
    );
    assert!(out.contains(&want), "missing {want:?}\n{out}");
    assert!(
        !base.exists(),
        "the dry run must not create {}",
        base.display()
    );
    let (out, _) = day_one(&["--if", "can0", "--history", history.to_str().unwrap()]);
    assert!(!out.contains("--trend-fail is armed"), "{out}");
}

#[test]
fn trend_fail_without_history_is_refused() {
    let (out, code) = day_one(&["--trend-fail"]);
    assert_eq!(code, 64, "{out}");
    assert!(out.contains("--trend-fail needs --history DIR"), "{out}");
}

#[test]
fn the_dry_run_names_the_history_window_and_writes_nothing() {
    let base = std::env::temp_dir().join(format!("qrcl_day_one_keep_dry_{}", std::process::id()));
    let (out_dir, history) = (base.join("out"), base.join("history"));
    let _ = std::fs::remove_dir_all(&base);
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--out",
        out_dir.to_str().unwrap(),
        "--history",
        history.to_str().unwrap(),
        "--history-keep",
        "2",
    ]);
    assert_eq!(code, 0, "{out}");
    let want = format!(
        "the trend would cover only the 2 most recent archived runs in {} (--history-keep 2)",
        history.display()
    );
    assert!(out.contains(&want), "missing {want:?}\n{out}");
    assert!(
        !base.exists(),
        "the dry run must not create {}",
        base.display()
    );
}

#[test]
fn history_keep_without_history_or_with_an_invalid_count_is_refused() {
    let (out, code) = day_one(&["--history-keep", "2"]);
    assert_eq!(code, 64, "{out}");
    assert!(out.contains("--history-keep needs --history DIR"), "{out}");
    for bad in ["0", "two", "-1"] {
        let (out, code) = day_one(&["--history", "/tmp/qrcl_keep_unused", "--history-keep", bad]);
        assert_eq!(code, 64, "{bad}: {out}");
        assert!(
            out.contains("--history-keep needs a positive integer"),
            "{out}"
        );
    }
    let (out, code) = day_one(&["--history", "/tmp/qrcl_keep_unused", "--history-keep"]);
    assert_eq!(code, 64, "{out}");
}

/// Writes one archived run whose receipt is not ok only because readiness failed on idle-loop timing.
fn history_timing_run(history: &std::path::Path, name: &str, ts: &str) {
    history_run(history, name, ts, "ok");
    let dir = history.join(name);
    let summary = dir.join("summary.json");
    let mut r: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&summary).unwrap()).unwrap();
    r["ok"] = serde_json::json!(false);
    r["readiness_status"] = serde_json::json!("fail");
    std::fs::write(&summary, r.to_string()).unwrap();
    std::fs::write(
        dir.join("readiness.json"),
        serde_json::json!({"schema": "control.readiness/1", "checks": [{"name": "loop timing against the preflight thresholds", "status": "fail",
            "detail": "25 of 1000 idle 1 kHz wakes over 10 us late (2.50% against 1%)"}]})
        .to_string(),
    )
    .unwrap();
}

fn trend_text(history: &std::path::Path) -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_day_one_trend"))
        .arg(history)
        .output()
        .expect("run day_one_trend");
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn trend_json_file(history: &std::path::Path, name: &str) -> std::path::PathBuf {
    let out = Command::new(env!("CARGO_BIN_EXE_day_one_trend"))
        .arg(history)
        .arg("--json")
        .output()
        .expect("run day_one_trend");
    let path = history.join(name);
    std::fs::write(&path, out.stdout).unwrap();
    path
}

#[test]
fn the_failure_breakdown_shows_in_human_trend_output_and_the_trend_line() {
    let base = std::env::temp_dir().join(format!("qrcl_day_one_breakdown_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let case = |name: &str| {
        let d = base.join(name);
        std::fs::create_dir_all(&d).unwrap();
        d
    };
    // 0 failures.
    let clean = case("clean");
    history_run(&clean, "a", "2026-12-18T01:00:00Z", "ok");
    history_run(&clean, "b", "2026-12-18T02:00:00Z", "ok");
    assert!(
        !trend_text(&clean).contains("failed runs"),
        "{}",
        trend_text(&clean)
    );
    assert_eq!(
        trend_line(&trend_json_file(&clean, "t.json")),
        "trend: healthy (window 2 of 2 archived runs, requested_keep all)"
    );
    // Timing-only failure: the receipt failed, no joint did.
    let timing = case("timing");
    history_run(&timing, "a", "2026-12-18T01:00:00Z", "ok");
    history_timing_run(&timing, "b", "2026-12-18T02:00:00Z");
    assert!(
        trend_text(&timing).contains("\nfailed runs 1: 1 timing-only, 0 hardware\n"),
        "{}",
        trend_text(&timing)
    );
    assert_eq!(
        trend_line(&trend_json_file(&timing, "t.json")),
        "trend: healthy (window 2 of 2 archived runs, requested_keep all, failed runs 1 (1 timing-only, 0 hardware))"
    );
    // Hardware failure.
    let hardware = case("hardware");
    history_run(&hardware, "a", "2026-12-18T01:00:00Z", "ok");
    history_run(&hardware, "b", "2026-12-18T02:00:00Z", "no_response");
    assert!(
        trend_text(&hardware).contains("\nfailed runs 1: 0 timing-only, 1 hardware\n"),
        "{}",
        trend_text(&hardware)
    );
    assert_eq!(
        trend_line(&trend_json_file(&hardware, "t.json")),
        "trend: unhealthy (window 2 of 2 archived runs, requested_keep all, failed runs 1 (0 timing-only, 1 hardware))"
    );
    // Mixed.
    let mixed = case("mixed");
    history_timing_run(&mixed, "a", "2026-12-18T01:00:00Z");
    history_run(&mixed, "b", "2026-12-18T02:00:00Z", "no_response");
    history_run(&mixed, "c", "2026-12-18T03:00:00Z", "ok");
    assert!(
        trend_text(&mixed).contains("\nfailed runs 2: 1 timing-only, 1 hardware\n"),
        "{}",
        trend_text(&mixed)
    );
    assert_eq!(
        trend_line(&trend_json_file(&mixed, "t.json")),
        "trend: unhealthy (window 3 of 3 archived runs, requested_keep all, failed runs 2 (1 timing-only, 1 hardware))"
    );
    let _ = std::fs::remove_dir_all(&base);
}

/// Writes a minimal day-one receipt (and its snapshot) for one run directory of a history.
fn history_run(history: &std::path::Path, name: &str, ts: &str, rmd: &str) {
    let dir = history.join(name);
    std::fs::create_dir_all(&dir).unwrap();
    let snap = dir.join("bus_diag-bus0.json");
    std::fs::write(
        &snap,
        serde_json::json!({"schema": "control.bus_diag/1", "joints": [{"vendor": "rmd", "id": 3, "status": rmd}]})
            .to_string(),
    )
    .unwrap();
    std::fs::write(
        dir.join("summary.json"),
        serde_json::json!({"schema": "control.day_one/1", "timestamp": ts, "ok": rmd == "ok", "readiness_status": "ready",
            "buses": [{"bus": 0, "path": snap, "failed_joints": []}]})
        .to_string(),
    )
    .unwrap();
}

#[test]
fn trend_json_records_the_requested_window_and_the_gate_verdict() {
    let history = std::env::temp_dir().join(format!("qrcl_day_one_verdict_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&history);
    history_run(&history, "a", "2026-12-18T01:00:00Z", "no_response");
    history_run(&history, "b", "2026-12-18T02:00:00Z", "ok");
    history_run(&history, "c", "2026-12-18T03:00:00Z", "ok");
    let trend = |extra: &[&str]| {
        let out = Command::new(env!("CARGO_BIN_EXE_day_one_trend"))
            .arg(&history)
            .arg("--json")
            .args(extra)
            .output()
            .expect("run day_one_trend");
        let t: serde_json::Value = serde_json::from_slice(&out.stdout).expect("trend json");
        (t, out.status.code().unwrap())
    };
    let (full, code) = trend(&[]);
    assert_eq!(code, 1, "{full}");
    assert_eq!(full["requested_keep"], serde_json::Value::Null, "{full}");
    assert_eq!(full["healthy"], false, "{full}");
    assert_eq!(full["exit_code"], 1, "{full}");
    let (windowed, code) = trend(&["--keep", "2"]);
    assert_eq!(code, 0, "{windowed}");
    assert_eq!(windowed["requested_keep"], 2, "{windowed}");
    assert_eq!(windowed["healthy"], true, "{windowed}");
    assert_eq!(windowed["exit_code"], 0, "{windowed}");
    let _ = std::fs::remove_dir_all(&history);
}

/// Runs the trend_line function exactly as scripts/day_one.sh defines it, on a trend.json written by day_one_trend.
fn trend_line(trend_json: &std::path::Path) -> String {
    let script =
        std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts/day_one.sh"))
            .unwrap();
    let start = script
        .find("trend_line() {")
        .expect("trend_line in scripts/day_one.sh");
    let end = start + script[start..].find("\n}\n").unwrap() + 3;
    let out = Command::new("bash")
        .arg("-c")
        .arg(format!("{}\ntrend_line \"$1\"", &script[start..end]))
        .arg("bash")
        .arg(trend_json)
        .output()
        .expect("run trend_line");
    String::from_utf8_lossy(&out.stdout).trim().to_string()
}

#[test]
fn the_trend_summary_line_names_the_verdict_window_and_requested_keep() {
    let history = std::env::temp_dir().join(format!("qrcl_day_one_line_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&history);
    history_run(&history, "a", "2026-12-18T01:00:00Z", "no_response");
    history_run(&history, "b", "2026-12-18T02:00:00Z", "ok");
    history_run(&history, "c", "2026-12-18T03:00:00Z", "ok");
    let write = |name: &str, extra: &[&str]| {
        let out = Command::new(env!("CARGO_BIN_EXE_day_one_trend"))
            .arg(&history)
            .arg("--json")
            .args(extra)
            .output()
            .expect("run day_one_trend");
        let path = history.join(name);
        std::fs::write(&path, out.stdout).unwrap();
        path
    };
    assert_eq!(
        trend_line(&write("full.json", &[])),
        "trend: unhealthy (window 3 of 3 archived runs, requested_keep all, failed runs 1 (0 timing-only, 1 hardware))"
    );
    assert_eq!(
        trend_line(&write("window.json", &["--keep", "2"])),
        "trend: healthy (window 2 of 3 archived runs, requested_keep 2)"
    );
    let _ = std::fs::remove_dir_all(&history);
}

#[test]
fn the_dry_run_says_it_would_print_the_trend_summary_line_and_writes_nothing() {
    let base = std::env::temp_dir().join(format!("qrcl_day_one_line_dry_{}", std::process::id()));
    let (out_dir, history) = (base.join("out"), base.join("history"));
    let _ = std::fs::remove_dir_all(&base);
    let (out, code) = day_one(&[
        "--if",
        "can0",
        "--out",
        out_dir.to_str().unwrap(),
        "--history",
        history.to_str().unwrap(),
    ]);
    assert_eq!(code, 0, "{out}");
    let want = format!(
        "would print a trend summary line from {}/trend.json: trend: healthy|unhealthy (window W of T archived runs, requested_keep all|N)",
        out_dir.display()
    );
    assert!(out.contains(&want), "missing {want:?}\n{out}");
    assert!(
        !base.exists(),
        "the dry run must not create {}",
        base.display()
    );
    let (out, _) = day_one(&["--if", "can0"]);
    assert!(!out.contains("trend summary line"), "{out}");
}

#[test]
fn trend_fail_on_accepts_any_or_hardware_only_together_with_trend_fail() {
    for bad in ["sometimes", ""] {
        let (out, code) = day_one(&[
            "--history",
            "/tmp/qrcl_fail_on_unused",
            "--trend-fail",
            "--trend-fail-on",
            bad,
        ]);
        assert_eq!(code, 64, "{bad}: {out}");
        assert!(
            out.contains("--trend-fail-on needs any or hardware"),
            "{out}"
        );
    }
    let (out, code) = day_one(&[
        "--history",
        "/tmp/qrcl_fail_on_unused",
        "--trend-fail",
        "--trend-fail-on",
    ]);
    assert_eq!(code, 64, "{out}");
    let (out, code) = day_one(&[
        "--history",
        "/tmp/qrcl_fail_on_unused",
        "--trend-fail-on",
        "hardware",
    ]);
    assert_eq!(code, 64, "{out}");
    assert!(out.contains("--trend-fail-on needs --trend-fail"), "{out}");
    for ok in ["any", "hardware"] {
        let (out, code) = day_one(&[
            "--history",
            "/tmp/qrcl_fail_on_unused",
            "--trend-fail",
            "--trend-fail-on",
            ok,
        ]);
        assert_eq!(code, 0, "{ok}: {out}");
    }
}

#[test]
fn diff_fail_on_accepts_any_or_hardware_only_together_with_baseline() {
    let base_path = std::env::temp_dir().join(format!(
        "qrcl_diff_fail_on_base_{}.json",
        std::process::id()
    ));
    std::fs::write(&base_path, "{}").unwrap();
    let base = base_path.to_str().unwrap().to_string();
    for bad in ["sometimes", ""] {
        let (out, code) = day_one(&["--baseline", base.as_str(), "--diff-fail-on", bad]);
        assert_eq!(code, 64, "{bad}: {out}");
        assert!(
            out.contains("--diff-fail-on needs any or hardware"),
            "{out}"
        );
    }
    let (out, code) = day_one(&["--baseline", base.as_str(), "--diff-fail-on"]);
    assert_eq!(code, 64, "{out}");
    let (out, code) = day_one(&["--diff-fail-on", "hardware"]);
    assert_eq!(code, 64, "{out}");
    assert!(out.contains("--diff-fail-on needs --baseline"), "{out}");
    for ok in ["any", "hardware"] {
        let (out, code) = day_one(&["--baseline", base.as_str(), "--diff-fail-on", ok]);
        assert_eq!(code, 0, "{ok}: {out}");
    }
}

#[test]
fn fail_on_sets_both_trend_and_diff_modes_unless_an_explicit_flag_conflicts() {
    let base_path =
        std::env::temp_dir().join(format!("qrcl_fail_on_base_{}.json", std::process::id()));
    std::fs::write(&base_path, "{}").unwrap();
    let base = base_path.to_str().unwrap().to_string();
    let history = "/tmp/qrcl_fail_on_unused";
    let accepted: [&[&str]; 3] = [
        &[
            "--history",
            history,
            "--trend-fail",
            "--fail-on",
            "hardware",
        ],
        &["--baseline", &base, "--fail-on", "hardware"],
        &[
            "--history",
            history,
            "--trend-fail",
            "--baseline",
            &base,
            "--fail-on",
            "hardware",
        ],
    ];
    for args in accepted {
        let (out, code) = day_one(args);
        assert_eq!(code, 0, "{args:?}: {out}");
    }
    for args in [
        &[
            "--history",
            history,
            "--trend-fail",
            "--fail-on",
            "hardware",
            "--trend-fail-on",
            "hardware",
        ][..],
        &[
            "--baseline",
            &base,
            "--fail-on",
            "hardware",
            "--diff-fail-on",
            "hardware",
        ][..],
    ] {
        let (out, code) = day_one(args);
        assert_eq!(code, 0, "{args:?}: {out}");
    }
    let refused: [(&[&str], &str); 6] = [
        (
            &["--fail-on", "hardware"],
            "--fail-on needs --trend-fail or --baseline",
        ),
        (
            &["--fail-on", "sometimes", "--baseline", &base],
            "--fail-on needs any or hardware",
        ),
        (&["--fail-on"], "--fail-on needs any or hardware"),
        (
            &[
                "--history",
                history,
                "--trend-fail",
                "--fail-on",
                "hardware",
                "--trend-fail-on",
                "any",
            ],
            "conflicts with --trend-fail-on any",
        ),
        (
            &[
                "--baseline",
                &base,
                "--fail-on",
                "hardware",
                "--diff-fail-on",
                "any",
            ],
            "conflicts with --diff-fail-on any",
        ),
        (
            &["--history", history, "--fail-on", "hardware"],
            "--fail-on needs --trend-fail or --baseline",
        ),
    ];
    for (args, msg) in refused {
        let (out, code) = day_one(args);
        assert_eq!(code, 64, "{args:?}: {out}");
        assert!(out.contains(msg), "{args:?}: {out}");
    }
    let _ = std::fs::remove_file(&base_path);
}
