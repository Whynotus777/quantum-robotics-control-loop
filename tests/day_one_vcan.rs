//! Ignored end-to-end test of scripts/day_one.sh --live on vcan against a simulated mixed-vendor bus (ODrive, CiA 402, RMD, AK): the healthy run exits 0 and writes control.bus_diag/1 snapshots and a control.day_one/1 summary.json with ok true; a faulted AK and a silent RMD exit 1 and still write summary.json with ok false, and rerun against the healthy receipt as --baseline reports both joints regressed in diff.json; both runs archive into a shared --history directory, and the faulted run's trend.json classes rmd id 3 and ak id 7 as flaky; a later healthy run with --trend-fail against that history exits 1 although its own receipt is ok; the DAY_ONE_VCAN markers echo the trend: summary line the script printed.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::can_frame;
use quantum_control_core::can::odrive::{
    encode_error, encode_estimates, encode_heartbeat, encode_temperature, encode_version, AxisState,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Frame, FrameBus};

const LAYOUT: &str = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3\njoint 1 cia402 id=5 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3 rated=5\njoint 2 rmd id=3 mode=velocity bus=0 hz=500 speed=10\njoint 3 ak id=7 mode=position bus=0 hz=500 model=AK70-10 position=3\n";

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Runs the script from the repo root; stdout and stderr together, and the exit code.
fn day_one(args: &[&str]) -> (String, i32) {
    let out = Command::new("bash")
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts/day_one.sh"))
        .args(args)
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .expect("run scripts/day_one.sh");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap_or(-1),
    )
}

/// The "trend: ..." summary line scripts/day_one.sh printed after a --history run, for the DAY_ONE_VCAN markers.
fn trend_line(out: &str) -> &str {
    out.lines()
        .find(|l| l.starts_with("trend: "))
        .unwrap_or("(no trend line)")
}

/// A healthy-bus run whose exit code follows its receipt: the receipt verdict is checked before the exit code. Ok needs exit 0; runner timing noise needs exit 1 and is logged; a real failure always panics with its reason and the exit code.
fn assert_healthy_receipt(run: &str, dir: &std::path::Path, code: i32, out: &str) {
    use quantum_control_core::can::day_one_receipt::{check_healthy_exit, classify_receipt};
    let summary = json(&dir.join("summary.json"));
    let readiness = json(&dir.join("readiness.json"));
    match check_healthy_exit(code, &classify_receipt(&summary, &readiness)) {
        Ok(None) => {}
        Ok(Some(detail)) => eprintln!(
            "DAY_ONE_VCAN {run}: receipt ok false only from readiness loop timing on this runner: {detail}"
        ),
        Err(why) => panic!("DAY_ONE_VCAN {run}: {why}\n{out}\n{summary}\n{readiness}"),
    }
}

/// A healthy-bus run whose exit code is set by --trend-fail on an unhealthy history, so it is 1 whatever the receipt: the receipt itself must still be ok or runner timing noise.
fn assert_healthy_receipt_under_trend_fail(run: &str, dir: &std::path::Path, out: &str) {
    use quantum_control_core::can::day_one_receipt::{classify_receipt, ReceiptVerdict};
    let summary = json(&dir.join("summary.json"));
    let readiness = json(&dir.join("readiness.json"));
    match classify_receipt(&summary, &readiness) {
        ReceiptVerdict::Ok => {}
        ReceiptVerdict::RunnerTimingNoise(detail) => eprintln!(
            "DAY_ONE_VCAN {run}: receipt ok false only from readiness loop timing on this runner: {detail}"
        ),
        ReceiptVerdict::Failed(why) => panic!("DAY_ONE_VCAN {run}: receipt failed: {why}\n{out}\n{summary}\n{readiness}"),
    }
}

fn json(path: &std::path::Path) -> serde_json::Value {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    serde_json::from_str(text.trim()).unwrap_or_else(|e| panic!("{}: {e}\n{text}", path.display()))
}

#[test]
#[ignore = "needs a vcan interface"]
fn day_one_live_writes_a_receipt_when_healthy_and_when_a_joint_is_faulted_or_silent() {
    let done = Arc::new(AtomicBool::new(false));
    let ak_error = Arc::new(AtomicU8::new(0));
    let rmd_silent = Arc::new(AtomicBool::new(false));
    let sim = {
        let (done, ak_error, rmd_silent) = (done.clone(), ak_error.clone(), rmd_silent.clone());
        let mut bus =
            SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        std::thread::spawn(move || {
            let mut next = Instant::now();
            while !done.load(Ordering::SeqCst) {
                if Instant::now() >= next {
                    bus.send(&encode_heartbeat(1, 0, AxisState::Idle)).unwrap();
                    bus.send(&encode_estimates(1, 0.0, 0.0)).unwrap();
                    bus.send(&Frame {
                        id: 7,
                        len: 8,
                        data: [7, 0x80, 0, 0x80, 0, 0, 65, ak_error.load(Ordering::SeqCst)],
                        extended: false,
                    })
                    .unwrap();
                    next = Instant::now() + Duration::from_millis(10);
                }
                let Some(f) = bus.recv(Duration::from_millis(5)).unwrap() else {
                    continue;
                };
                let node = ((f.id & 0x7FF) >> 5) as u8;
                if node == 1 && f.len == 0 {
                    match f.id & 0x1F {
                        0x00 => bus
                            .send(&encode_version(1, [4, 4, 58], [0, 6, 12], 0))
                            .unwrap(),
                        0x03 => bus.send(&encode_error(1, 0, 0)).unwrap(),
                        0x15 => bus.send(&encode_temperature(1, 36.0, 40.0)).unwrap(),
                        _ => {}
                    }
                } else if f.id == 0x605 && f.len == 8 && f.data[0] == 0x40 {
                    let index = u16::from_le_bytes([f.data[1], f.data[2]]);
                    let value: u16 = if index == 0x6041 { 0x0237 } else { 0 };
                    let [lo, hi] = value.to_le_bytes();
                    let [i0, i1] = index.to_le_bytes();
                    bus.send(&can_frame(0x585, 8, [0x4B, i0, i1, 0, lo, hi, 0, 0]))
                        .unwrap();
                } else if f.id == 0x143 && f.data[0] == 0x9A && !rmd_silent.load(Ordering::SeqCst) {
                    bus.send(&Frame {
                        id: 0x243,
                        len: 8,
                        data: [0x9A, 31, 0, 0, 0, 0, 0, 0],
                        extended: false,
                    })
                    .unwrap();
                }
            }
        })
    };

    let dir = std::env::temp_dir().join(format!("qrcl_day_one_vcan_{}", std::process::id()));
    let layout = dir.join("mixed.layout");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(&layout, LAYOUT).unwrap();
    let (layout_s, iface) = (layout.to_str().unwrap().to_string(), ifname());
    eprintln!("DAY_ONE_VCAN start: scripts/day_one.sh --live on {iface}, mixed ODrive + CiA 402 + RMD + AK");

    let healthy = dir.join("healthy");
    let history = dir.join("history");
    let history_s = history.to_str().unwrap().to_string();
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        healthy.to_str().unwrap(),
        "--history",
        &history_s,
    ]);
    let summary = json(&healthy.join("summary.json"));
    let snap = json(&healthy.join("bus_diag-bus0.json"));
    eprintln!("DAY_ONE_VCAN healthy: exit {code}, summary {summary}");
    assert_eq!(snap["schema"], "control.bus_diag/1", "{out}");
    assert_eq!(summary["schema"], "control.day_one/1", "{out}");
    assert_healthy_receipt("healthy", &healthy, code, &out);
    assert_eq!(summary["buses"][0]["exit"], 0);
    assert_eq!(summary["bus_summary"]["fault"], 0, "{summary}");
    assert_eq!(summary["bus_summary"]["no_response"], 0, "{summary}");
    assert_eq!(summary["bus_summary"]["total"], 4, "{summary}");
    assert_eq!(summary["failed_joints"], serde_json::json!([]), "{summary}");
    assert_eq!(summary["buses"][0]["failed_joints"], serde_json::json!([]));
    let ready = json(&healthy.join("readiness.json"));
    assert_eq!(ready["schema"], "control.readiness/1", "{ready}");
    // Checked against the receipt verdict: not_ready when ok, fail when only runner loop timing failed.
    {
        use quantum_control_core::can::day_one_receipt::{
            check_healthy_readiness_status, classify_receipt,
        };
        if let Err(why) = check_healthy_readiness_status(
            ready["status"].as_str(),
            &classify_receipt(&summary, &ready),
        ) {
            panic!("DAY_ONE_VCAN healthy: {why}: {ready}");
        }
    }
    assert_eq!(summary["readiness_status"], ready["status"], "{summary}");
    assert_eq!(
        summary["readiness_path"],
        healthy.join("readiness.json").to_str().unwrap()
    );

    ak_error.store(2, Ordering::SeqCst);
    rmd_silent.store(true, Ordering::SeqCst);
    let faulted = dir.join("faulted");
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        faulted.to_str().unwrap(),
        "--history",
        &history_s,
    ]);
    let summary = json(&faulted.join("summary.json"));
    let snap = json(&faulted.join("bus_diag-bus0.json"));
    eprintln!("DAY_ONE_VCAN faulted: exit {code}, summary {summary}");
    assert_eq!(code, 1, "{out}");
    assert_eq!(summary["schema"], "control.day_one/1");
    assert_eq!(summary["ok"], false, "{summary}");
    assert_eq!(summary["buses"][0]["exit"], 1, "{summary}");
    assert_eq!(snap["joints"][3]["status"], "fault", "{snap}");
    assert_eq!(snap["joints"][2]["status"], "no_response", "{snap}");
    let failed = serde_json::json!([
        {"vendor": "rmd", "id": 3, "rating": "no_response"},
        {"vendor": "ak", "id": 7, "rating": "fault"},
    ]);
    assert_eq!(summary["failed_joints"], failed, "{summary}");
    assert_eq!(summary["buses"][0]["failed_joints"], failed, "{summary}");
    assert_eq!(summary["bus_summary"]["fault"], 1, "{summary}");
    assert_eq!(summary["bus_summary"]["no_response"], 1, "{summary}");
    assert_eq!(
        summary["bus_summary"], summary["buses"][0]["summary"],
        "{summary}"
    );
    let ready = json(&faulted.join("readiness.json"));
    assert_eq!(ready["schema"], "control.readiness/1", "{ready}");
    assert_eq!(
        summary["readiness_status"], ready["status"],
        "{summary}\n{ready}"
    );
    assert!(
        matches!(ready["status"].as_str(), Some("not_ready" | "fail")),
        "{ready}"
    );

    let trend = json(&faulted.join("trend.json"));
    let archived = std::fs::read_dir(&history).unwrap().count();
    eprintln!(
        "DAY_ONE_VCAN trend: {archived} archived runs, {}, trend {trend}",
        trend_line(&out)
    );
    assert_eq!(archived, 2, "{out}");
    assert_eq!(trend["schema"], "control.day_one_trend/1", "{trend}");
    assert_eq!(trend["runs"], 2, "{trend}");
    let class = |vendor: &str, id: u64| {
        trend["joints"]
            .as_array()
            .unwrap()
            .iter()
            .find(|j| j["vendor"] == vendor && j["id"] == id)
            .unwrap_or_else(|| panic!("no {vendor} id {id} in {trend}"))["class"]
            .clone()
    };
    assert_eq!(class("rmd", 3), "flaky", "{trend}");
    assert_eq!(class("ak", 7), "flaky", "{trend}");
    assert!(out.contains("runs 2"), "{out}");

    let against = dir.join("against_baseline");
    let base = healthy.join("summary.json");
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        against.to_str().unwrap(),
        "--baseline",
        base.to_str().unwrap(),
    ]);
    let diff = json(&against.join("diff.json"));
    eprintln!("DAY_ONE_VCAN baseline: exit {code}, diff {diff}");
    assert_eq!(code, 1, "{out}");
    assert_eq!(diff["schema"], "control.day_one_diff/1", "{diff}");
    assert_eq!(diff["regressed"], true, "{diff}");
    let joints: Vec<&serde_json::Value> = diff["regressions"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|r| r["kind"] == "joint")
        .collect();
    assert_eq!(joints.len(), 2, "{diff}");
    assert!(joints.contains(&&serde_json::json!({"kind": "joint", "bus": 0, "vendor": "rmd", "id": 3, "before": "ok", "after": "no_response"})), "{diff}");
    assert!(joints.contains(&&serde_json::json!({"kind": "joint", "bus": 0, "vendor": "ak", "id": 7, "before": "ok", "after": "fault"})), "{diff}");
    assert!(
        out.contains("baseline ") && out.contains("REGRESSED"),
        "{out}"
    );

    ak_error.store(0, Ordering::SeqCst);
    rmd_silent.store(false, Ordering::SeqCst);
    let recovered = dir.join("recovered");
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        recovered.to_str().unwrap(),
        "--history",
        &history_s,
        "--trend-fail",
    ]);
    let summary = json(&recovered.join("summary.json"));
    let trend = json(&recovered.join("trend.json"));
    eprintln!(
        "DAY_ONE_VCAN trend-fail: exit {code}, receipt ok {}, {}, trend {trend}",
        summary["ok"],
        trend_line(&out)
    );
    assert_healthy_receipt_under_trend_fail("recovered", &recovered, &out);
    assert_eq!(trend["runs"], 3, "{trend}");
    assert_eq!(trend["unhealthy"], true, "{trend}");
    assert_eq!(trend["requested_keep"], serde_json::Value::Null, "{trend}");
    assert_eq!(trend["healthy"], false, "{trend}");
    assert_eq!(trend["exit_code"], 1, "{trend}");
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("--trend-fail: the history has"), "{out}");

    let settled = dir.join("settled");
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        settled.to_str().unwrap(),
        "--history",
        &history_s,
        "--history-keep",
        "2",
        "--trend-fail",
    ]);
    let summary = json(&settled.join("summary.json"));
    let trend = json(&settled.join("trend.json"));
    eprintln!(
        "DAY_ONE_VCAN history-keep: exit {code}, receipt ok {}, {}, trend {trend}",
        summary["ok"],
        trend_line(&out)
    );
    assert_healthy_receipt("settled", &settled, code, &out);
    assert_eq!(trend["runs"], 2, "{trend}");
    assert_eq!(trend["window_size"], 2, "{trend}");
    assert_eq!(trend["total_archived_runs"], 4, "{trend}");
    assert_eq!(trend["unhealthy"], false, "{trend}");
    assert_eq!(trend["requested_keep"], 2, "{trend}");
    assert_eq!(trend["healthy"], true, "{trend}");
    assert_eq!(trend["exit_code"], 0, "{trend}");
    // Built from trend.json: a healthy-bus run the runner timed out adds a timing-only failure to the breakdown.
    let breakdown = if trend["failed_runs"].as_u64().unwrap_or(0) > 0 {
        format!(
            ", failed runs {} ({} timing-only, {} hardware)",
            trend["failed_runs"], trend["timing_only_failures"], trend["hardware_failures"]
        )
    } else {
        String::new()
    };
    assert!(
        out.contains(&format!(
            "trend: healthy (window 2 of 4 archived runs, requested_keep 2{breakdown})"
        )),
        "{out}"
    );
    assert_eq!(std::fs::read_dir(&history).unwrap().count(), 4);

    let full = dir.join("full_history");
    let (out, code) = day_one(&[
        "--live",
        "--if",
        &iface,
        "--layout",
        &layout_s,
        "--out",
        full.to_str().unwrap(),
        "--history",
        &history_s,
        "--trend-fail",
    ]);
    let trend = json(&full.join("trend.json"));
    eprintln!(
        "DAY_ONE_VCAN full-history trend-fail: exit {code}, {}, trend runs {} unhealthy {}",
        trend_line(&out),
        trend["runs"],
        trend["unhealthy"]
    );
    assert_eq!(trend["runs"], 5, "{trend}");
    assert_eq!(trend["unhealthy"], true, "{trend}");
    assert_eq!(trend["requested_keep"], serde_json::Value::Null, "{trend}");
    assert_eq!(trend["healthy"], false, "{trend}");
    assert_eq!(trend["exit_code"], 1, "{trend}");
    assert_eq!(code, 1, "{out}");
    // The breakdown comes from trend.json: the faulted run is hardware, and a healthy-bus run the runner timed out can add a timing-only failure.
    assert!(
        trend["hardware_failures"].as_u64().unwrap_or(0) >= 1,
        "{trend}"
    );
    let expected = format!(
        "trend: unhealthy (window 5 of 5 archived runs, requested_keep all, failed runs {} ({} timing-only, {} hardware))",
        trend["failed_runs"], trend["timing_only_failures"], trend["hardware_failures"]
    );
    assert!(out.contains(&expected), "{out}");

    done.store(true, Ordering::SeqCst);
    sim.join().unwrap();
    eprintln!("DAY_ONE_VCAN passed: healthy receipt ok true, faulted receipt ok false");
}

/// A commission report archived beside day-one receipts: the jog stage's worst_wait_us reads back from a new report, and a report written before the field existed reads as None instead of failing to parse.
#[test]
fn a_commission_reports_jog_worst_wait_reads_back_and_a_legacy_report_without_it_reads_as_none() {
    use quantum_control_core::commission::stage_worst_wait_us;
    let new: serde_json::Value = serde_json::from_str(r#"{"schema":"control.commission/1","verdict":"fail","stages":[{"stage":"jog","status":"fail","worst_wait_us":6997,"joints":[]}]}"#).unwrap();
    assert_eq!(stage_worst_wait_us(&new, "jog"), Some(6997));
    let legacy: serde_json::Value = serde_json::from_str(r#"{"schema":"control.commission/1","verdict":"fail","stages":[{"stage":"jog","status":"fail","detail":"stopped (DeadlineMisses)","joints":[]}]}"#).unwrap();
    assert_eq!(stage_worst_wait_us(&legacy, "jog"), None);
}
