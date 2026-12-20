//! Ignored end-to-end test of the bench bring-up over a Linux virtual CAN interface against three simulated ODrives that follow position inputs: one clean pass (all four stages, the tracking error reported) and one injected failure per stage, each failing closed at its own stage with every later stage skipped (no feedback id, wrong firmware, and drives that go silent mid-move). Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use quantum_control_core::bringup::{run, Bus, Config};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, Tracking, SIM_WATCHDOG_ENDPOINTS,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::Options;
use quantum_control_core::sim::{shared_plant, SimMotor};
use quantum_control_core::trajectory::JointLimits;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

const LIMIT: JointLimits = JointLimits {
    min_rad: -3.0,
    max_rad: 3.0,
    velocity_rad_s: 1.5,
    accel_rad_s2: 3.0,
    jerk_rad_s3: 20.0,
};

fn config(feedback: Vec<u32>, search_first: bool) -> Config {
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        let home = " home=index home_timeout=1";
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3{home}\n",
            i + 1
        );
    }
    Config {
        buses: vec![Bus {
            iface: ifname(),
            feedback,
        }],
        layout: Layout::parse(&text).expect("layout"),
        enforce_timing: false,
        commission: Options {
            yes: true,
            scan_seconds: 0.6,
            hz: 250.0,
            endpoints: Some(sim_flat_endpoints_json()),
            ..Options::default()
        },
        iq: None,
        search_first,
        target_rad: [0.8, -0.4, 0.5],
        limits: [LIMIT; 3],
    }
}

/// The axes' own state after the host's e-stop, read from the plant (not from the muted CAN feedback): the largest speed when the feedback was cut and when the e-stop frame arrived, and how long until every axis was at rest.
#[derive(Debug, Clone, Copy)]
struct Rest {
    speed_at_mute_rad_s: f64,
    speed_at_estop_rad_s: f64,
    time_to_rest: Duration,
}

/// Where the simulated encoder index pulse sits (rad).
const INDEX_AT_RAD: f64 = 0.35;

/// Speed under which an axis counts as at rest (the supervisor's own threshold).
const REST_RAD_S: f64 = 0.05;

/// Runs the sequence against fresh drives; 'silent_after_inputs': once the drives have taken up that many position inputs (the move is under way: the host streams one to three a millisecond) they stop reporting.
fn bring_up(
    firmware: [u8; 3],
    feedback: Vec<u32>,
    silent_after_inputs: Option<u64>,
) -> serde_json::Value {
    bring_up_with_rest(firmware, feedback, silent_after_inputs, None, None).0
}

/// As 'bring_up', and when the drives are silenced also how the axes came to rest after the e-stop, from the plant.
fn bring_up_with_rest(
    firmware: [u8; 3],
    feedback: Vec<u32>,
    silent_after_inputs: Option<u64>,
    lose_index_of: Option<usize>,
    power_up_rad: Option<[f64; 3]>,
) -> (serde_json::Value, Option<Rest>) {
    let plant = shared_plant::<3>(0.02, 0.05);
    if let (Some(at), Ok(mut p)) = (power_up_rad, plant.lock()) {
        (0..3).for_each(|i| p.place(i, at[i]));
    }
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let sim = Arc::new(SimOdrive::spawn(
        bus,
        [1, 2, 3],
        plant.clone(),
        SimOdriveConfig {
            version: ([4, 4, 58], firmware, 0),
            index_search: Some(Duration::from_millis(300)),
            index_at_rad: Some(INDEX_AT_RAD),
            heartbeat_period: Duration::from_millis(20),
            estimate_period: Duration::from_millis(5),
            watchdog_endpoints: Some(SIM_WATCHDOG_ENDPOINTS),
            tracking: Some(Tracking {
                bandwidth_hz: 20.0,
                torque_limit_nm: 5.0,
                velocity_limit_rad_s: 6.0,
            }),
            ..SimOdriveConfig::default()
        },
    ));
    let done = Arc::new(AtomicBool::new(false));
    let injector = silent_after_inputs.map(|inputs| {
        let (sim, done, plant) = (sim.clone(), done.clone(), plant.clone());
        std::thread::spawn(move || {
            let end = Instant::now() + Duration::from_secs(60);
            while !done.load(Ordering::SeqCst) && Instant::now() < end {
                if sim.targets_followed() >= inputs {
                    let muted_at = Instant::now();
                    (0..3).for_each(|i| sim.mute_estimates(i, true));
                    return Some(rest_after_estop(&sim, &plant, muted_at));
                }
                std::thread::sleep(Duration::from_millis(2));
            }
            None
        })
    });
    // Commissioning has found every index by the time all three searches have finished; from then on this axis's index is gone, so only the homing stage notices.
    let lost = lose_index_of.map(|axis| {
        let (sim, done) = (sim.clone(), done.clone());
        std::thread::spawn(move || {
            while !done.load(Ordering::SeqCst) {
                if (0..3).all(|i| sim.index_found(i)) {
                    sim.lose_index(axis);
                    return;
                }
                std::thread::sleep(Duration::from_millis(2));
            }
        })
    });
    let seq = run(&config(feedback, power_up_rad.is_some()), &mut |_| true);
    done.store(true, Ordering::SeqCst);
    let rest = injector.and_then(|t| t.join().unwrap());
    if let Some(t) = lost {
        t.join().unwrap();
    }
    let json = seq.to_json();
    eprintln!("{json}");
    (serde_json::from_str(&json).unwrap(), rest)
}

/// Waits for the host's e-stop to reach the drives, then follows the plant's speeds until every axis is at rest (or 5 s pass).
fn rest_after_estop(sim: &SimOdrive, plant: &Arc<Mutex<SimMotor<3>>>, muted_at: Instant) -> Rest {
    let speeds = || plant.lock().map_or([f64::NAN; 3], |mut p| p.velocity());
    let fastest = |v: [f64; 3]| v.iter().fold(0.0, |m: f64, v| m.max(v.abs()));
    let speed_at_mute_rad_s = fastest(speeds());
    let give_up = Instant::now() + Duration::from_secs(5);
    let at = loop {
        // Every axis's latest e-stop, so the one commissioning's drill sent earlier does not count.
        let stops = sim.estop_times();
        if stops.iter().all(|s| s.is_some_and(|s| s >= muted_at)) {
            break stops.into_iter().flatten().min().unwrap_or(muted_at);
        }
        if Instant::now() > give_up {
            return Rest {
                speed_at_mute_rad_s,
                speed_at_estop_rad_s: f64::NAN,
                time_to_rest: Duration::MAX,
            };
        }
        std::thread::sleep(Duration::from_millis(1));
    };
    let speed_at_estop_rad_s = fastest(speeds());
    while speeds().iter().any(|v| v.abs() >= REST_RAD_S) && Instant::now() < give_up {
        std::thread::sleep(Duration::from_millis(1));
    }
    Rest {
        speed_at_mute_rad_s,
        speed_at_estop_rad_s,
        time_to_rest: Instant::now().saturating_duration_since(at),
    }
}

fn statuses(v: &serde_json::Value) -> Vec<String> {
    v["stages"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| s["status"].as_str().unwrap().to_string())
        .collect()
}

const FEEDBACK: [u32; 3] = [0x29, 0x49, 0x69];
const GOOD: [u8; 3] = [0, 6, 12];

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_clean_bring_up_passes_every_stage_and_reports_the_tracking_error() {
    let v = bring_up(GOOD, FEEDBACK.to_vec(), None);
    assert_eq!(statuses(&v), ["pass"; 5], "{v}");
    assert_eq!(v["stop_reason"], "completed");
    assert!(
        v["stages"][3]["detail"]
            .as_str()
            .unwrap()
            .contains("max tracking error rad"),
        "{v}"
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_feedback_id_that_never_arrives_fails_the_bench_check_and_nothing_else_runs() {
    let v = bring_up(GOOD, vec![0x7F9], None);
    assert_eq!(
        statuses(&v),
        ["fail", "skipped", "skipped", "skipped", "skipped"],
        "{v}"
    );
    assert!(
        v["stages"][0]["detail"].as_str().unwrap().contains("0x7F9"),
        "{v}"
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_wrong_firmware_fails_commissioning_and_the_move_never_starts() {
    let v = bring_up([0, 6, 11], FEEDBACK.to_vec(), None);
    assert_eq!(
        statuses(&v),
        ["pass", "fail", "skipped", "skipped", "skipped"],
        "{v}"
    );
    assert!(
        v["stages"][1]["detail"]
            .as_str()
            .unwrap()
            .contains("firmware"),
        "{v}"
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn drives_that_go_silent_mid_move_fail_the_move_and_stop_the_axes() {
    let (v, rest) = bring_up_with_rest(GOOD, FEEDBACK.to_vec(), Some(600), None, None);
    assert_eq!(
        statuses(&v),
        ["pass", "pass", "pass", "fail", "skipped"],
        "{v}"
    );
    assert_eq!(v["stop_reason"], "comm_loss", "{v}");
    let rest = rest.expect("the injector ran");
    eprintln!("ground truth after the e-stop: {rest:?}");
    // The e-stop disarms the drive, so the axes coast down on the plant's damping: speed falls with time constant J/b (0.02 / 0.05 = 0.4 s). The budget is that coast, with 30 % and 100 ms on top.
    let coast_s = 0.4 * (rest.speed_at_estop_rad_s.max(2.0 * REST_RAD_S) / REST_RAD_S).ln();
    assert!(
        rest.time_to_rest.as_secs_f64() <= coast_s * 1.3 + 0.1,
        "{rest:?}, coast budget {coast_s:.2} s"
    );
    assert!(
        rest.speed_at_mute_rad_s > 0.3,
        "the axes were moving when the feedback was cut: {rest:?}"
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn homing_finds_every_index_and_the_move_starts_from_that_reference() {
    let v = bring_up(GOOD, FEEDBACK.to_vec(), None);
    let homing = v["stages"][2]["detail"].as_str().unwrap();
    eprintln!("homing: {homing}");
    assert_eq!(v["stages"][2]["stage"], "home", "{v}");
    for j in 0..3 {
        assert!(
            homing.contains(&format!(
                "joint {j} odrive encoder index: at {INDEX_AT_RAD:.4} rad"
            )),
            "{v}"
        );
    }
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn an_axis_whose_index_is_missing_fails_homing_and_the_move_never_starts() {
    let (v, _) = bring_up_with_rest(GOOD, FEEDBACK.to_vec(), None, Some(1), None);
    assert_eq!(
        statuses(&v),
        ["pass", "pass", "fail", "skipped", "skipped"],
        "{v}"
    );
    let detail = v["stages"][2]["detail"].as_str().unwrap();
    assert!(
        detail.contains("joint 1 did not home") && detail.contains("index"),
        "{v}"
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_search_from_a_random_power_up_position_reports_the_true_distance_to_the_index() {
    let seed = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(1, |d| d.subsec_nanos())
        .wrapping_mul(2_654_435_761);
    let start: [f64; 3] =
        std::array::from_fn(|i| f64::from(seed.rotate_left(9 * i as u32) % 2000) / 1000.0 - 1.0);
    eprintln!("power-up positions {start:?} rad, index at {INDEX_AT_RAD} rad");
    let (v, _) = bring_up_with_rest(GOOD, FEEDBACK.to_vec(), None, None, Some(start));
    assert_eq!(statuses(&v), ["pass"; 5], "{v}");
    assert_eq!(v["stages"][1]["stage"], "home", "{v}");
    let homing = v["stages"][1]["detail"].as_str().unwrap();
    eprintln!("homing from power-up: {homing}");
    for (j, from) in start.iter().enumerate() {
        let found: f64 = homing
            .split("; ")
            .nth(j)
            .and_then(|line| line.split("offset found ").nth(1))
            .and_then(|rest| rest.split(" rad").next())
            .and_then(|n| n.parse().ok())
            .unwrap_or(f64::NAN);
        assert!(
            (found - (INDEX_AT_RAD - from)).abs() < 0.02,
            "joint {j}: {found} from {from}: {v}"
        );
    }
}

/// bench_bringup --summary FILE renders a saved report as an operator summary without a bus: a pass exits 0, a failed commission shows its jog waits, skipped stages are listed, and a report written before jog_worst_wait_us existed renders without them.
#[test]
fn the_summary_flag_renders_saved_reports_and_exits_with_their_verdict() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // The example sits beside the deps directory of this test binary, in whichever profile built it.
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let render = |name: &str, json: &str| {
        let path = dir.join(name);
        std::fs::write(&path, json).unwrap();
        let out = std::process::Command::new(&example)
            .arg("--summary")
            .arg(&path)
            .output()
            .expect("run bench_bringup --summary");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let pass = r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"bench_check","status":"pass","ms":10.0,"detail":"fine"},{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: pass","jog_worst_wait_us":[525,480]}]}"#;
    let (text, code) = render("pass.json", pass);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.starts_with("bench bring-up pass: stop reason completed\n"),
        "{text}"
    );
    assert!(
        text.contains("jog worst wait per bus (us): [525, 480]"),
        "{text}"
    );
    let failed = r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":null,"stages":[{"stage":"commission","status":"fail","ms":600.1,"detail":"bus 0: jog stopped (DeadlineMisses)","jog_worst_wait_us":[6997]},{"stage":"home","status":"skipped","ms":0.0,"detail":"an earlier stage did not pass"}]}"#;
    let (text, code) = render("failed.json", failed);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("jog stopped (DeadlineMisses); jog worst wait per bus (us): [6997]"),
        "{text}"
    );
    assert!(text.contains("home         skipped"), "{text}");
    let legacy = r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":null,"stages":[{"stage":"commission","status":"fail","ms":600.1,"detail":"bus 0: jog stopped (DeadlineMisses)"}]}"#;
    let (text, code) = render("legacy.json", legacy);
    assert_eq!(code, Some(1), "{text}");
    assert!(!text.contains("jog worst wait"), "{text}");
    let (_, code) = render("other.json", r#"{"schema":"control.commission/1"}"#);
    assert_eq!(code, Some(2));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff BEFORE AFTER compares two saved reports without a bus: human output by default and control.bench_bringup_diff/1 with --json; exit 0 when improved or unchanged, 1 when regressed, 2 on missing or foreign input; older reports without jog_worst_wait_us give no jog deltas.
#[test]
fn the_diff_flag_compares_saved_reports_with_human_or_json_output_and_clean_exit_codes() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let write = |name: &str, json: &str| {
        let p = dir.join(name);
        std::fs::write(&p, json).unwrap();
        p
    };
    let pass = write(
        "pass.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[525,480]}]}"#,
    );
    let fail = write(
        "fail.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"commission","status":"fail","ms":650.5,"detail":"stopped","jog_worst_wait_us":[6997,558]}]}"#,
    );
    let legacy = write(
        "legacy.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"commission","status":"fail","ms":600.1,"detail":"stopped"}]}"#,
    );
    let foreign = write("foreign.json", r#"{"schema":"control.commission/1"}"#);
    let diff = |args: &[&std::path::Path], extra: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--diff")
            .args(args)
            .args(extra)
            .output()
            .expect("run bench_bringup --diff");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = diff(&[&pass, &fail], &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: pass -> fail (regressed)\n"),
        "{text}"
    );
    assert!(
        text.contains("jog worst wait bus 0: 525 -> 6997 us (+6472)"),
        "{text}"
    );
    let (json, code) = diff(&[&pass, &fail], &["--json"]);
    let d: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1));
    assert_eq!(d["schema"], "control.bench_bringup_diff/1");
    assert_eq!(
        (
            &d["transition"],
            &d["before_verdict"],
            &d["after_verdict"],
            &d["regressed"],
            &d["exit_code"]
        ),
        (
            &serde_json::json!("regressed"),
            &serde_json::json!("pass"),
            &serde_json::json!("fail"),
            &serde_json::json!(true),
            &serde_json::json!(1)
        ),
        "{d}"
    );
    assert_eq!(d["stages"][0]["ms_delta"], 50.5, "{d}");
    assert_eq!(d["jog_worst_wait_us_delta"][1]["delta"], 78, "{d}");
    let (json, code) = diff(&[&fail, &pass], &["--json"]);
    assert_eq!(code, Some(0), "{json}");
    assert!(json.contains(r#""transition":"improved""#), "{json}");
    assert_eq!(diff(&[&pass, &pass], &[]).1, Some(0));
    let (text, code) = diff(&[&fail, &legacy], &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: fail -> fail (unchanged_fail)\n"),
        "{text}"
    );
    assert!(!text.contains("jog worst wait"), "{text}");
    assert_eq!(diff(&[&pass, &legacy], &["--json"]).1, Some(1));
    assert_eq!(diff(&[&pass, &foreign], &[]).1, Some(2));
    assert_eq!(diff(&[&pass, &dir.join("missing.json")], &[]).1, Some(2));
    assert_eq!(diff(&[&pass], &[]).1, Some(2));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend FILE... summarizes saved reports without a bus: human output by default and control.bench_bringup_trend/1 with --json; exit 0 when all passed, 1 when any failed, 2 with no files or missing or foreign input; older reports without jog_worst_wait_us add no jog samples.
#[test]
fn the_trend_flag_summarizes_saved_reports_with_human_or_json_output_and_clean_exit_codes() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let write = |name: &str, json: &str| {
        let p = dir.join(name);
        std::fs::write(&p, json).unwrap();
        p
    };
    let p1 = write(
        "p1.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[525,480]}]}"#,
    );
    let p2 = write(
        "p2.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":610.0,"detail":"ok","jog_worst_wait_us":[540,470]}]}"#,
    );
    let fail = write(
        "fail.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"commission","status":"fail","ms":650.5,"detail":"stopped","jog_worst_wait_us":[6997,558]}]}"#,
    );
    let legacy = write(
        "legacy.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stages":[{"stage":"commission","status":"fail","ms":600.1,"detail":"stopped"}]}"#,
    );
    let foreign = write("foreign.json", r#"{"schema":"control.commission/1"}"#);
    let trend = |args: &[&std::path::Path], extra: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--trend")
            .args(args)
            .args(extra)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = trend(&[&p1, &p2], &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.starts_with(
            "bench bring-up trend: 2 runs, 2 passed, 0 failed, pass rate 100.0%, latest pass\n"
        ),
        "{text}"
    );
    assert!(
        text.ends_with("ALL PASSED: every bring-up passed\n"),
        "{text}"
    );
    let (text, code) = trend(&[&p1, &fail, &legacy, &p2], &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("jog worst wait bus 0: samples 3, min 525 us, max 6997 us, latest 540 us"),
        "{text}"
    );
    assert!(
        text.contains("jog worst wait bus 1: samples 3, min 470 us, max 558 us, latest 470 us"),
        "{text}"
    );
    let (json, code) = trend(&[&p1, &fail, &legacy, &p2], &["--json"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1));
    assert_eq!(t["schema"], "control.bench_bringup_trend/1");
    assert_eq!(
        (
            &t["run_count"],
            &t["passed_count"],
            &t["failed_count"],
            &t["pass_rate_pct"],
            &t["latest_verdict"],
            &t["all_passed"],
            &t["latest_passed"],
            &t["exit_code"]
        ),
        (
            &serde_json::json!(4),
            &serde_json::json!(2),
            &serde_json::json!(2),
            &serde_json::json!(50.0),
            &serde_json::json!("pass"),
            &serde_json::json!(false),
            &serde_json::json!(true),
            &serde_json::json!(1)
        ),
        "{t}"
    );
    assert_eq!(t["stages"][0]["fail"], 2, "{t}");
    assert_eq!(
        t["jog_worst_wait_us"][0],
        serde_json::json!({"bus": 0, "samples": 3, "min_us": 525, "max_us": 6997, "latest_us": 540}),
        "{t}"
    );
    let (text, code) = trend(&[&legacy], &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(!text.contains("jog worst wait"), "{text}");
    assert_eq!(trend(&[], &[]).1, Some(2));
    assert_eq!(trend(&[], &["--json"]).1, Some(2));
    assert_eq!(trend(&[&p1, &foreign], &[]).1, Some(2));
    assert_eq!(trend(&[&p1, &dir.join("missing.json")], &[]).1, Some(2));
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend ... --max-jog-wait-us US gates every bus's recorded jog wait max: met exits 0, a breach exits 1 even when all runs passed and names the bus in human output and JSON, older reports without jog waits do not breach, and a missing, zero or non-numeric budget exits 2.
#[test]
fn the_trend_jog_wait_budget_exits_one_on_a_breach_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_slo_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let write = |name: &str, json: &str| {
        let p = dir.join(name);
        std::fs::write(&p, json).unwrap();
        p
    };
    let p1 = write(
        "p1.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[525,480]}]}"#,
    );
    let p2 = write(
        "p2.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":610.0,"detail":"ok","jog_worst_wait_us":[540,470]}]}"#,
    );
    let legacy = write(
        "legacy.json",
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.1,"detail":"ok"}]}"#,
    );
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--trend")
            .arg(&p1)
            .arg(&p2)
            .args(args)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = trend(&["--max-jog-wait-us", "540"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("jog wait SLO met: no bus exceeded 540 us"),
        "{text}"
    );
    let (text, code) = trend(&["--max-jog-wait-us", "500"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("SLO BREACH: bus 0 jog worst wait max 540 us is over the budget 500 us"),
        "{text}"
    );
    assert!(!text.contains("bus 1 jog worst wait max"), "{text}");
    let (json, code) = trend(&["--max-jog-wait-us", "500", "--json"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1));
    assert_eq!(
        (
            &t["max_jog_wait_budget_us"],
            &t["slo_breached"],
            &t["breaching_buses"],
            &t["all_passed"],
            &t["exit_code"]
        ),
        (
            &serde_json::json!(500),
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "max_us": 540}]),
            &serde_json::json!(true),
            &serde_json::json!(1)
        ),
        "{t}"
    );
    let (json, _) = trend(&["--json"]);
    assert!(
        !json.contains("slo_breached"),
        "default JSON stays unchanged: {json}"
    );
    let out = std::process::Command::new(&example)
        .args(["--trend"])
        .arg(&legacy)
        .args(["--max-jog-wait-us", "1"])
        .output()
        .unwrap();
    assert_eq!(
        out.status.code(),
        Some(0),
        "{}",
        String::from_utf8_lossy(&out.stdout)
    );
    for bad in [
        vec!["--max-jog-wait-us", "0"],
        vec!["--max-jog-wait-us", "abc"],
        vec!["--max-jog-wait-us", "-3"],
        vec!["--max-jog-wait-us"],
    ] {
        assert_eq!(trend(&bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend ... --max-jog-wait-delta-us US exits 1 when a bus's jog wait rose by more than US between consecutive runs even if every run passed (human and --json, files or a directory), 0 when every rise is within US, and 2 for a missing or non-numeric budget; it combines with --max-jog-wait-us, and without the flag the trend output is unchanged.
#[test]
fn the_trend_jog_wait_delta_budget_exits_one_on_a_jump_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_delta_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, wait) in [("01.json", 500), ("02.json", 520), ("03.json", 900)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[{wait}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(["--trend", "."])
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = trend(&[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(!text.contains("delta"), "{text}");
    let (text, code) = trend(&["--max-jog-wait-delta-us", "100"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("ALL PASSED")
            && text.contains("JOG WAIT REGRESSION: run 3 bus 0 jog worst wait rose +380 us from run 2, over the delta budget 100 us"),
        "{text}"
    );
    let (text, code) = trend(&["--max-jog-wait-delta-us", "380"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains(
            "jog wait delta met: no bus rose by more than 380 us between consecutive runs"
        ),
        "{text}"
    );
    let (json, code) = trend(&["--json", "--max-jog-wait-delta-us", "0"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (&t["jog_wait_delta_breached"], &t["delta_breaching_jumps"]),
        (
            &serde_json::json!(true),
            &serde_json::json!([
                {"run": 2, "from_run": 1, "bus": 0, "delta_us": 20},
                {"run": 3, "from_run": 2, "bus": 0, "delta_us": 380}
            ])
        ),
        "{t}"
    );
    let (json, _) = trend(&["--json"]);
    assert!(
        !json.contains("delta"),
        "default JSON stays unchanged: {json}"
    );
    assert_eq!(
        trend(&[
            "--max-jog-wait-delta-us",
            "380",
            "--max-jog-wait-us",
            "1000"
        ])
        .1,
        Some(0)
    );
    assert_eq!(
        trend(&["--max-jog-wait-delta-us", "380", "--max-jog-wait-us", "800"]).1,
        Some(1)
    );
    for bad in [
        &["--max-jog-wait-delta-us", "x"][..],
        &["--max-jog-wait-delta-us", "-1"],
        &["--max-jog-wait-delta-us"],
    ] {
        assert_eq!(trend(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend ... --max-jog-wait-drift-us US exits 1 when a bus's jog wait rose by more than US from its first recording run to its latest even if every run passed and no single step exceeds a delta budget (human and --json, a directory), 0 when the rise is within US, and 2 for a missing or non-numeric budget; it combines with --max-jog-wait-us and --max-jog-wait-delta-us, and without the flag the trend output is unchanged.
#[test]
fn the_trend_jog_wait_drift_budget_exits_one_on_creep_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_drift_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, wait) in [("01.json", 500), ("02.json", 560), ("03.json", 620)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[{wait}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(["--trend", "."])
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = trend(&[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(!text.contains("drift"), "{text}");
    let (text, code) = trend(&[
        "--max-jog-wait-drift-us",
        "100",
        "--max-jog-wait-delta-us",
        "100",
    ]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("ALL PASSED")
            && text.contains("jog wait delta met")
            && text.contains("JOG WAIT DRIFT: bus 0 jog worst wait rose +120 us from run 1 (500 us) to run 3 (620 us), over the drift budget 100 us"),
        "{text}"
    );
    let (text, code) = trend(&["--max-jog-wait-drift-us", "120"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("jog wait drift met: no bus rose by more than 120 us from its first recording run to its latest"),
        "{text}"
    );
    let (json, code) = trend(&["--json", "--max-jog-wait-drift-us", "0"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (&t["jog_wait_drift_breached"], &t["drift_breaching_buses"]),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "first_run": 1, "first_us": 500, "latest_run": 3, "latest_us": 620, "drift_us": 120}])
        ),
        "{t}"
    );
    let (json, _) = trend(&["--json"]);
    assert!(
        !json.contains("drift"),
        "default JSON stays unchanged: {json}"
    );
    assert_eq!(
        trend(&[
            "--max-jog-wait-drift-us",
            "120",
            "--max-jog-wait-us",
            "1000"
        ])
        .1,
        Some(0)
    );
    assert_eq!(
        trend(&["--max-jog-wait-drift-us", "120", "--max-jog-wait-us", "600"]).1,
        Some(1)
    );
    for bad in [
        &["--max-jog-wait-drift-us", "x"][..],
        &["--max-jog-wait-drift-us", "-1"],
        &["--max-jog-wait-drift-us"],
    ] {
        assert_eq!(trend(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend DIR --last N trends only the latest N reports in series order (human and --json report the window and the total), so the jog-wait budget, delta and drift gates judge only those runs; N larger than the series keeps every run, N == 0, a missing or non-numeric N exits 2, and without --last the output is unchanged.
#[test]
fn the_trend_last_window_keeps_the_latest_runs_and_rejects_a_zero_or_invalid_count() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_last_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    // The oldest run is slow; the latest three creep 500 -> 560 -> 620.
    for (name, wait) in [
        ("01.json", 5000),
        ("02.json", 500),
        ("03.json", 560),
        ("04.json", 620),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[{wait}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(["--trend", "."])
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, _) = trend(&[]);
    assert!(!text.contains("window"), "{text}");
    assert_eq!(trend(&["--max-jog-wait-us", "1000"]).1, Some(1));
    let (text, code) = trend(&["--last", "3", "--max-jog-wait-us", "1000"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(text.starts_with("window: last 3 of 4 runs\n"), "{text}");
    assert_eq!(
        trend(&["--last", "3", "--max-jog-wait-delta-us", "100"]).1,
        Some(0)
    );
    assert_eq!(
        trend(&["--last", "3", "--max-jog-wait-drift-us", "100"]).1,
        Some(1)
    );
    assert_eq!(
        trend(&["--last", "3", "--max-jog-wait-drift-us", "120"]).1,
        Some(0)
    );
    let (json, code) = trend(&["--json", "--last", "2"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(
        (&t["run_count"], &t["total_runs"]),
        (&serde_json::json!(2), &serde_json::json!(4)),
        "{t}"
    );
    let (json, _) = trend(&["--json", "--last", "9"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(
        (&t["run_count"], &t["total_runs"]),
        (&serde_json::json!(4), &serde_json::json!(4)),
        "{t}"
    );
    let (json, _) = trend(&["--json"]);
    assert!(
        !json.contains("total_runs"),
        "default JSON stays unchanged: {json}"
    );
    for bad in [
        &["--last", "0"][..],
        &["--last", "x"],
        &["--last", "-1"],
        &["--last"],
    ] {
        assert_eq!(trend(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend ... --csv prints a header and one row per run and bus, honours --last N, keeps the exit code of the jog-wait budget, delta and drift gates and marks breaching rows, and exits 2 with --json or without --trend.
#[test]
fn the_trend_csv_flag_prints_rows_keeps_slo_exit_codes_and_rejects_bad_combos() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_csv_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, wait) in [
        ("01.json", 5000),
        ("02.json", 500),
        ("03.json", 560),
        ("04.json", 620),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok","jog_worst_wait_us":[{wait}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(["--trend", "."])
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (csv, _, code) = trend(&["--csv"]);
    assert_eq!(code, Some(0), "{csv}");
    assert_eq!(
        csv,
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n1,pass,0,5000,,\n2,pass,0,500,-4500,\n3,pass,0,560,60,\n4,pass,0,620,60,\n"
    );
    let (csv, _, code) = trend(&["--csv", "--last", "3"]);
    assert_eq!(code, Some(0), "{csv}");
    assert_eq!(
        csv,
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n1,pass,0,500,,\n2,pass,0,560,60,\n3,pass,0,620,60,\n"
    );
    let (csv, _, code) = trend(&[
        "--csv",
        "--last",
        "3",
        "--max-jog-wait-drift-us",
        "100",
        "--max-jog-wait-delta-us",
        "100",
    ]);
    assert_eq!(code, Some(1), "{csv}");
    assert!(csv.ends_with("3,pass,0,620,60,drift_breach\n"), "{csv}");
    let (_, _, code) = trend(&["--csv", "--max-jog-wait-us", "1000"]);
    assert_eq!(code, Some(1));
    let (_, err, code) = trend(&["--csv", "--json"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("--json and --csv cannot be combined"), "{err}");
    let out = std::process::Command::new(&example)
        .args(["--csv", "01.json"])
        .current_dir(&dir)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("--csv needs --summary, --trend or --diff")
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend ... --bus SEL (index or interface name) keeps only that bus in text, JSON and CSV, and the jog-wait budget, delta and drift gates judge only it, with --last N; an unmatched bus, an empty --bus, or --bus without --trend exits 2, and without --bus the output is unchanged.
#[test]
fn the_trend_bus_filter_isolates_one_bus_across_outputs_and_gates() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_bus_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, w0, w1) in [
        ("01.json", 500, 900),
        ("02.json", 520, 950),
        ("03.json", 540, 990),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine; bus 1 (can1): fine","jog_worst_wait_us":[{w0},{w1}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let trend = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(["--trend", "."])
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (text, _, code) = trend(&["--bus", "0", "--max-jog-wait-us", "600"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("jog worst wait bus 0") && !text.contains("jog worst wait bus 1"),
        "{text}"
    );
    assert_eq!(
        trend(&["--bus", "can1", "--max-jog-wait-us", "600"]).2,
        Some(1)
    );
    assert_eq!(trend(&["--max-jog-wait-us", "600"]).2, Some(1));
    assert_eq!(
        trend(&["--bus", "0", "--max-jog-wait-delta-us", "30"]).2,
        Some(0)
    );
    assert_eq!(
        trend(&["--bus", "1", "--max-jog-wait-delta-us", "30"]).2,
        Some(1)
    );
    assert_eq!(
        trend(&["--bus", "0", "--max-jog-wait-drift-us", "50"]).2,
        Some(0)
    );
    assert_eq!(
        trend(&["--bus", "1", "--max-jog-wait-drift-us", "50"]).2,
        Some(1)
    );
    assert_eq!(
        trend(&["--bus", "1", "--last", "2", "--max-jog-wait-drift-us", "50"]).2,
        Some(0)
    );
    let (json, _, code) = trend(&["--json", "--bus", "1"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(t["jog_worst_wait_us"].as_array().unwrap().len(), 1);
    assert_eq!(t["jog_worst_wait_us"][0]["bus"], 1);
    let (csv, _, _) = trend(&["--csv", "--bus", "1"]);
    assert_eq!(
        csv,
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n1,pass,1,900,,\n2,pass,1,950,50,\n3,pass,1,990,40,\n"
    );
    let (plain, _, _) = trend(&[]);
    assert!(
        plain.contains("jog worst wait bus 0") && plain.contains("jog worst wait bus 1"),
        "{plain}"
    );
    for bad in [
        &["--bus", "can7"][..],
        &["--bus", "5"],
        &["--bus"],
        &["--bus", "--json"],
    ] {
        assert_eq!(trend(bad).2, Some(2), "{bad:?}");
    }
    let out = std::process::Command::new(&example)
        .args(["--bus", "0", "01.json"])
        .current_dir(&dir)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("--bus needs --summary, --trend or --diff")
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff ... --bus SEL (index or interface name) keeps only that bus's jog-wait delta in text and JSON, and the jog-wait budget and delta gates judge only it, for files or a directory; an unmatched bus, an empty --bus, or --bus without --trend or --diff exits 2, and without --bus the output is unchanged.
#[test]
fn the_diff_bus_filter_isolates_one_bus_across_outputs_and_gates() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_bus_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, w0, w1) in [("01.json", 500, 400), ("02.json", 520, 700)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine; bus 1 (can1): fine","jog_worst_wait_us":[{w0},{w1}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let diff = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--diff")
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --diff");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let pair = ["01.json", "02.json"];
    let (text, _, code) = diff(&[
        pair[0],
        pair[1],
        "--bus",
        "0",
        "--max-jog-wait-delta-us",
        "100",
    ]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("jog worst wait bus 0") && !text.contains("jog worst wait bus 1"),
        "{text}"
    );
    assert_eq!(
        diff(&[
            pair[0],
            pair[1],
            "--bus",
            "can1",
            "--max-jog-wait-delta-us",
            "100"
        ])
        .2,
        Some(1)
    );
    assert_eq!(
        diff(&[pair[0], pair[1], "--bus", "0", "--max-jog-wait-us", "600"]).2,
        Some(0)
    );
    assert_eq!(
        diff(&[pair[0], pair[1], "--bus", "1", "--max-jog-wait-us", "600"]).2,
        Some(1)
    );
    assert_eq!(
        diff(&[".", "--bus", "0", "--max-jog-wait-delta-us", "100"]).2,
        Some(0)
    );
    let (json, _, code) = diff(&[pair[0], pair[1], "--json", "--bus", "1"]);
    let d: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(
        d["jog_worst_wait_us_delta"],
        serde_json::json!([{"bus": 1, "before": 400, "after": 700, "delta": 300}])
    );
    let (plain, _, _) = diff(&[pair[0], pair[1]]);
    assert!(
        plain.contains("jog worst wait bus 0") && plain.contains("jog worst wait bus 1"),
        "{plain}"
    );
    for bad in [
        &[pair[0], pair[1], "--bus", "can7"][..],
        &[pair[0], pair[1], "--bus", "5"],
        &[pair[0], pair[1], "--bus"],
        &[pair[0], pair[1], "--bus", "--json"],
    ] {
        assert_eq!(diff(bad).2, Some(2), "{bad:?}");
    }
    let out = std::process::Command::new(&example)
        .args(["--bus", "0", "01.json"])
        .current_dir(&dir)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("--bus needs --summary, --trend or --diff")
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend accepts directories: their .json files are taken in sorted filename order, unrelated .json and non-.json files are skipped, a directory mixes with explicit files and with --max-jog-wait-us and --json, an explicit bad file still exits 2, and a directory with no control.bench_bringup/1 report exits 2.
#[test]
fn the_trend_flag_reads_directories_in_sorted_order_and_rejects_directories_without_reports() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_trend_dir_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let runs = dir.join("runs");
    std::fs::create_dir_all(&runs).unwrap();
    let report = |verdict: &str, wait: u64| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"d","jog_worst_wait_us":[{wait}]}}]}}"#
        )
    };
    std::fs::write(runs.join("01-a.json"), report("pass", 525)).unwrap();
    std::fs::write(runs.join("02-b.json"), report("fail", 6997)).unwrap();
    std::fs::write(runs.join("03-c.json"), report("pass", 540)).unwrap();
    std::fs::write(
        runs.join("trend.json"),
        r#"{"schema":"control.bench_bringup_trend/1"}"#,
    )
    .unwrap();
    std::fs::write(runs.join("notes.txt"), "not json").unwrap();
    let explicit = dir.join("explicit.json");
    std::fs::write(&explicit, report("fail", 600)).unwrap();
    let empty = dir.join("empty");
    std::fs::create_dir_all(&empty).unwrap();
    let junk = dir.join("junk");
    std::fs::create_dir_all(&junk).unwrap();
    std::fs::write(junk.join("x.json"), "{}").unwrap();

    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let trend = |args: &[&std::path::Path], extra: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--trend")
            .args(args)
            .args(extra)
            .output()
            .expect("run bench_bringup --trend");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let parse = |json: &str| {
        serde_json::from_str::<serde_json::Value>(json).unwrap_or_else(|e| panic!("{e}: {json}"))
    };

    let (json, _, code) = trend(&[&runs], &["--json"]);
    let t = parse(&json);
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (&t["run_count"], &t["passed_count"], &t["latest_verdict"]),
        (
            &serde_json::json!(3),
            &serde_json::json!(2),
            &serde_json::json!("pass")
        ),
        "{t}"
    );
    assert_eq!(
        t["jog_worst_wait_us"][0],
        serde_json::json!({"bus": 0, "samples": 3, "min_us": 525, "max_us": 6997, "latest_us": 540}),
        "sorted order ends at 03-c: {t}"
    );

    let (json, _, code) = trend(
        &[&explicit, &runs],
        &["--max-jog-wait-us", "1000", "--json"],
    );
    let t = parse(&json);
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (&t["run_count"], &t["failed_count"], &t["slo_breached"]),
        (
            &serde_json::json!(4),
            &serde_json::json!(2),
            &serde_json::json!(true)
        ),
        "{t}"
    );
    assert_eq!(t["jog_worst_wait_us"][0]["samples"], 4, "{t}");

    let (_, err, code) = trend(&[&empty], &[]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("holds no control.bench_bringup/1 reports"),
        "{err}"
    );
    assert_eq!(trend(&[&junk], &[]).2, Some(2));
    let (_, err, code) = trend(&[&runs.join("trend.json")], &[]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("is not a control.bench_bringup/1 report"),
        "{err}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR renders each control.bench_bringup/1 report in the directory under a filename header, in sorted filename order, skipping unrelated files: exit 0 when all passed, 1 when any failed, 2 for a directory with no report; a single-file --summary FILE keeps its output without a header.
#[test]
fn the_summary_flag_renders_every_report_in_a_directory_in_sorted_order() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_dir_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let mixed = dir.join("mixed");
    let allpass = dir.join("allpass");
    let empty = dir.join("empty");
    for d in [&mixed, &allpass, &empty] {
        std::fs::create_dir_all(d).unwrap();
    }
    let report = |verdict: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"d"}}]}}"#
        )
    };
    std::fs::write(mixed.join("01-a.json"), report("pass")).unwrap();
    std::fs::write(mixed.join("02-b.json"), report("fail")).unwrap();
    std::fs::write(mixed.join("03-c.json"), report("pass")).unwrap();
    std::fs::write(
        mixed.join("trend.json"),
        r#"{"schema":"control.bench_bringup_trend/1"}"#,
    )
    .unwrap();
    std::fs::write(mixed.join("notes.txt"), "not json").unwrap();
    std::fs::write(allpass.join("a.json"), report("pass")).unwrap();
    std::fs::write(allpass.join("b.json"), report("pass")).unwrap();

    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let summary = |path: &std::path::Path| {
        let out = std::process::Command::new(&example)
            .arg("--summary")
            .arg(path)
            .output()
            .expect("run bench_bringup --summary");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let headers = |text: &str| -> Vec<String> {
        text.lines()
            .filter_map(|l| l.strip_prefix("== "))
            .map(|p| p.rsplit('/').next().unwrap().to_string())
            .collect()
    };

    let (text, code) = summary(&allpass);
    assert_eq!(code, Some(0), "{text}");
    assert_eq!(headers(&text), ["a.json", "b.json"], "{text}");
    let (text, code) = summary(&mixed);
    assert_eq!(code, Some(1), "{text}");
    assert_eq!(
        headers(&text),
        ["01-a.json", "02-b.json", "03-c.json"],
        "{text}"
    );
    assert!(
        text.contains("bench bring-up fail: stop reason none"),
        "{text}"
    );
    assert_eq!(summary(&empty).1, Some(2));
    let (text, code) = summary(&mixed.join("02-b.json"));
    assert_eq!(code, Some(1));
    assert_eq!(
        text,
        "bench bring-up fail: stop reason none\ncommission   fail        600.0 ms  d\n"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff DIR compares the second-latest report in DIR with its latest in sorted filename order, skipping unrelated files (exit 0 when not regressed, 1 when regressed, 2 with fewer than 2 reports or a single file); --diff BEFORE AFTER takes directories as their latest report and keeps file behavior.
#[test]
fn the_diff_flag_compares_the_latest_reports_of_directories() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_dir_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let improved = dir.join("improved");
    let regressed = dir.join("regressed");
    let one = dir.join("one");
    for d in [&improved, &regressed, &one] {
        std::fs::create_dir_all(d).unwrap();
    }
    let report = |verdict: &str, wait: u64| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"d","jog_worst_wait_us":[{wait}]}}]}}"#
        )
    };
    std::fs::write(improved.join("01-a.json"), report("pass", 525)).unwrap();
    std::fs::write(improved.join("02-b.json"), report("fail", 6997)).unwrap();
    std::fs::write(improved.join("03-c.json"), report("pass", 540)).unwrap();
    std::fs::write(
        improved.join("trend.json"),
        r#"{"schema":"control.bench_bringup_trend/1"}"#,
    )
    .unwrap();
    std::fs::write(improved.join("notes.txt"), "not json").unwrap();
    std::fs::write(regressed.join("01.json"), report("pass", 525)).unwrap();
    std::fs::write(regressed.join("02.json"), report("pass", 540)).unwrap();
    std::fs::write(regressed.join("03.json"), report("fail", 6997)).unwrap();
    std::fs::write(one.join("01.json"), report("pass", 525)).unwrap();

    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let diff = |args: &[&std::path::Path], extra: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--diff")
            .args(args)
            .args(extra)
            .output()
            .expect("run bench_bringup --diff");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let parse = |json: &str| {
        serde_json::from_str::<serde_json::Value>(json).unwrap_or_else(|e| panic!("{e}: {json}"))
    };

    let (text, _, code) = diff(&[&improved], &[]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: fail -> pass (improved)\n"),
        "{text}"
    );
    assert!(
        text.contains("jog worst wait bus 0: 6997 -> 540 us (-6457)"),
        "{text}"
    );
    let (text, _, code) = diff(&[&regressed], &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: pass -> fail (regressed)\n"),
        "{text}"
    );
    let (_, err, code) = diff(&[&one], &[]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("holds fewer than 2 control.bench_bringup/1 reports"),
        "{err}"
    );
    assert_eq!(diff(&[&dir.join("missing")], &[]).2, Some(2));
    std::fs::create_dir_all(dir.join("empty")).unwrap();
    let (_, err, code) = diff(&[&dir.join("empty")], &[]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("holds no control.bench_bringup/1 reports"),
        "{err}"
    );
    assert_eq!(diff(&[&improved.join("01-a.json")], &[]).2, Some(2));

    let (json, _, code) = diff(&[&regressed, &improved], &["--json"]);
    let d = parse(&json);
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(d["schema"], "control.bench_bringup_diff/1");
    assert_eq!(
        (&d["before_verdict"], &d["after_verdict"], &d["transition"]),
        (
            &serde_json::json!("fail"),
            &serde_json::json!("pass"),
            &serde_json::json!("improved")
        ),
        "{d}"
    );
    let (text, _, code) = diff(&[&improved.join("01-a.json"), &regressed], &[]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: pass -> fail (regressed)\n"),
        "{text}"
    );
    let (text, _, code) = diff(
        &[&improved.join("01-a.json"), &improved.join("02-b.json")],
        &[],
    );
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.starts_with("bench bring-up diff: pass -> fail (regressed)\n"),
        "{text}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff ... --max-jog-wait-us US exits 1 when the later report's jog wait is over US even if the diff did not regress (human and --json, files or a directory), 0 when within budget, and 2 for a missing, zero or non-numeric budget; without the flag the diff output is unchanged.
#[test]
fn the_diff_jog_wait_budget_exits_one_on_a_breach_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_slo_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let report = |verdict: &str, wait: u64| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"d","jog_worst_wait_us":[{wait}]}}]}}"#
        )
    };
    std::fs::write(dir.join("01-slow.json"), report("fail", 6997)).unwrap();
    std::fs::write(dir.join("02-quick.json"), report("pass", 540)).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let diff = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--diff")
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --diff");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = diff(&["01-slow.json", "02-quick.json"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(!text.contains("SLO"), "{text}");
    let (text, code) = diff(&["01-slow.json", "02-quick.json", "--max-jog-wait-us", "500"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("NOT REGRESSED")
            && text.contains("SLO BREACH: bus 0 jog worst wait 540 us is over the budget 500 us"),
        "{text}"
    );
    let (text, code) = diff(&["--max-jog-wait-us", "540", "01-slow.json", "02-quick.json"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.contains("jog wait SLO met: no bus exceeded 540 us"),
        "{text}"
    );
    let (json, code) = diff(&[
        "01-slow.json",
        "02-quick.json",
        "--json",
        "--max-jog-wait-us",
        "500",
    ]);
    let d: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (
            &d["schema"],
            &d["slo_breached"],
            &d["max_jog_wait_budget_us"]
        ),
        (
            &serde_json::json!("control.bench_bringup_diff/1"),
            &serde_json::json!(true),
            &serde_json::json!(500)
        ),
        "{d}"
    );
    let (_, code) = diff(&[".", "--max-jog-wait-us", "500"]);
    assert_eq!(code, Some(1));
    for bad in [
        &["01-slow.json", "02-quick.json", "--max-jog-wait-us", "0"][..],
        &["01-slow.json", "02-quick.json", "--max-jog-wait-us", "x"],
        &["01-slow.json", "02-quick.json", "--max-jog-wait-us"],
    ] {
        assert_eq!(diff(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff ... --max-jog-wait-delta-us US exits 1 when a bus's jog wait rose by more than US from before to after even if the diff did not regress (human and --json, files or a directory), 0 when the rise is within US or 0 allows no rise and none happened, and 2 for a missing or non-numeric budget; it combines with --max-jog-wait-us.
#[test]
fn the_diff_jog_wait_delta_budget_exits_one_on_a_rise_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_delta_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let report = |wait: u64| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"d","jog_worst_wait_us":[{wait}]}}]}}"#
        )
    };
    std::fs::write(dir.join("01-quick.json"), report(500)).unwrap();
    std::fs::write(dir.join("02-slower.json"), report(700)).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let diff = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--diff")
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --diff");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let pair = ["01-quick.json", "02-slower.json"];
    let (text, code) = diff(&pair);
    assert_eq!(code, Some(0), "{text}");
    let (text, code) = diff(&[pair[0], pair[1], "--max-jog-wait-delta-us", "100"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.contains("NOT REGRESSED")
            && text.contains("JOG WAIT REGRESSION: bus 0 jog worst wait rose +200 us, over the delta budget 100 us"),
        "{text}"
    );
    for ok in [
        &[pair[0], pair[1], "--max-jog-wait-delta-us", "200"][..],
        &["--max-jog-wait-delta-us", "0", pair[1], pair[0]],
        &[".", "--max-jog-wait-delta-us", "200"],
    ] {
        assert_eq!(diff(ok).1, Some(0), "{ok:?}");
    }
    let (json, code) = diff(&[pair[0], pair[1], "--json", "--max-jog-wait-delta-us", "0"]);
    let d: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json}"));
    assert_eq!(code, Some(1), "{json}");
    assert_eq!(
        (&d["jog_wait_delta_breached"], &d["delta_breaching_buses"]),
        (
            &serde_json::json!(true),
            &serde_json::json!([{"bus": 0, "delta": 200}])
        ),
        "{d}"
    );
    let (_, code) = diff(&[
        ".",
        "--max-jog-wait-delta-us",
        "100",
        "--max-jog-wait-us",
        "900",
    ]);
    assert_eq!(code, Some(1));
    for bad in [
        &[pair[0], pair[1], "--max-jog-wait-delta-us", "x"][..],
        &[pair[0], pair[1], "--max-jog-wait-delta-us", "-1"],
        &[pair[0], pair[1], "--max-jog-wait-delta-us"],
    ] {
        assert_eq!(diff(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary FILE|DIR --max-jog-wait-us US exits 0 when every report passed and met the budget (a wait equal to US included), 1 when a passing report breaches it (in a directory, one breaching report fails the directory), and 2 for a missing, zero or non-numeric budget; without the flag the summary output is unchanged.
#[test]
fn the_summary_jog_wait_budget_exits_one_on_a_breach_and_two_on_an_invalid_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_slo_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let report = |wait: u64| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"d","jog_worst_wait_us":[{wait}]}}]}}"#
        )
    };
    std::fs::write(dir.join("01.json"), report(525)).unwrap();
    std::fs::write(dir.join("02.json"), report(540)).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let summary = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .arg("--summary")
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup --summary");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            out.status.code(),
        )
    };
    let (text, code) = summary(&["02.json"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(!text.contains("SLO"), "{text}");
    let (text, code) = summary(&["02.json", "--max-jog-wait-us", "540"]);
    assert_eq!(code, Some(0), "{text}");
    assert!(
        text.ends_with("jog wait SLO met: no bus exceeded 540 us\n"),
        "{text}"
    );
    let (text, code) = summary(&["--max-jog-wait-us", "539", "02.json"]);
    assert_eq!(code, Some(1), "{text}");
    assert!(
        text.starts_with("bench bring-up pass")
            && text.contains("SLO BREACH: bus 0 jog worst wait 540 us is over the budget 539 us"),
        "{text}"
    );
    let (text, code) = summary(&["."]);
    assert_eq!(code, Some(0), "{text}");
    assert!(!text.contains("SLO"), "{text}");
    let (_, code) = summary(&[".", "--max-jog-wait-us", "540"]);
    assert_eq!(code, Some(0));
    let (text, code) = summary(&[".", "--max-jog-wait-us", "530"]);
    assert_eq!(code, Some(1), "{text}");
    assert_eq!(text.matches("SLO BREACH").count(), 1, "{text}");
    for bad in [
        &["02.json", "--max-jog-wait-us", "0"][..],
        &[".", "--max-jog-wait-us", "x"],
        &["02.json", "--max-jog-wait-us"],
    ] {
        assert_eq!(summary(bad).1, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A live bench_bringup --max-jog-wait-us US rejects a missing, zero or non-numeric budget with exit 2 before touching a bus, and offline --summary keeps its own budget handling.
#[test]
fn a_live_jog_wait_budget_that_is_missing_zero_or_not_a_number_exits_two() {
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for bad in [
        &["--max-jog-wait-us", "0"][..],
        &["--max-jog-wait-us", "abc"],
        &["--max-jog-wait-us"],
    ] {
        let out = std::process::Command::new(&example)
            .args([
                "--can",
                &ifname(),
                "--layout",
                "layouts/odrive-3-bringup.layout",
                "--target",
                "0.8,-0.4,0.5",
            ])
            .args(bad)
            .output()
            .expect("run bench_bringup");
        let err = String::from_utf8_lossy(&out.stderr);
        assert_eq!(out.status.code(), Some(2), "{bad:?}: {err}");
        assert!(
            err.contains("--max-jog-wait-us needs a positive integer"),
            "{bad:?}: {err}"
        );
    }
}

/// A live bench_bringup against three simulated ODrives with --max-jog-wait-us US: the stdout report stays control.bench_bringup/1 without budget fields, the SLO line goes to stderr, a budget at or above every bus's jog wait exits with the bring-up verdict, and a budget of 1 us exits 1 even when the bring-up passed.
#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_live_jog_wait_budget_gates_the_exit_code_and_leaves_the_report_unchanged() {
    // Fresh drives per run: a finished bring-up leaves the ODrive watchdog enabled, so once the host is gone it expires and the next run's scan refuses the latched WATCHDOG_TIMER_EXPIRED.
    let spawn = || {
        let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        SimOdrive::spawn(
            bus,
            [1, 2, 3],
            shared_plant::<3>(0.02, 0.05),
            SimOdriveConfig {
                version: ([4, 4, 58], GOOD, 0),
                index_search: Some(Duration::from_millis(300)),
                index_at_rad: Some(INDEX_AT_RAD),
                heartbeat_period: Duration::from_millis(20),
                estimate_period: Duration::from_millis(5),
                watchdog_endpoints: Some(SIM_WATCHDOG_ENDPOINTS),
                tracking: Some(Tracking {
                    bandwidth_hz: 20.0,
                    torque_limit_nm: 5.0,
                    velocity_limit_rad_s: 6.0,
                }),
                ..SimOdriveConfig::default()
            },
        )
    };
    let dir = std::env::temp_dir().join(format!("qrcl_bench_live_slo_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let endpoints = dir.join("endpoints.json");
    std::fs::write(&endpoints, sim_flat_endpoints_json()).unwrap();
    // The same rig as the library bring-up tests: index homing configured, unlike layouts/odrive-3-bringup.layout.
    let layout = dir.join("rig.layout");
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!("joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=index home_timeout=1\n", i + 1);
    }
    std::fs::write(&layout, text).unwrap();
    // The vcan job builds the bench_bringup example, but a test binary can sit in a different target directory than the examples, so take the first candidate that exists.
    let mut beside = std::env::current_exe().unwrap();
    beside.pop();
    if beside.ends_with("deps") {
        beside.pop();
    }
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let example = [
        beside.join("examples/bench_bringup"),
        manifest.join("target/release/examples/bench_bringup"),
        manifest.join("target/debug/examples/bench_bringup"),
    ]
    .into_iter()
    .find(|p| p.exists())
    .expect("the bench_bringup example is built");
    let live = |extra: &[&str]| {
        let _sim = spawn();
        let out = std::process::Command::new(&example)
            .args([
                "--can",
                &ifname(),
                "--layout",
                layout.to_str().unwrap(),
                "--target",
                "0.8,-0.4,0.5",
                "--yes",
                "--feedback",
                "0x29,0x49,0x69",
                "--endpoints",
            ])
            .arg(&endpoints)
            // Like the library config's enforce_timing: false, so a shared runner's wake jitter is reported, not a failed verdict.
            .args(["--timing", "report"])
            .args(extra)
            .output()
            .expect("run bench_bringup");
        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        let report: serde_json::Value =
            serde_json::from_str(stdout.trim()).unwrap_or_else(|e| panic!("{e}: {stdout}"));
        (
            report,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (plain, err, code) = live(&["--summary"]);
    assert_eq!(plain["verdict"], "pass", "{plain} {err}");
    assert_eq!(code, Some(0), "{err}");
    assert!(!err.contains("SLO"), "{err}");
    let waits = quantum_control_core::bench::jog_worst_wait_us(&plain).expect("jog waits recorded");
    let worst = *waits.iter().max().unwrap();
    assert!(
        plain.get("slo_breached").is_none() && plain.get("max_jog_wait_budget_us").is_none(),
        "{plain}"
    );

    // Each run jogs on fresh drives, so its own wait can exceed the plain run's: judge the budget against this run's wait (equal passes).
    let budget = worst.max(1);
    let (report, err, code) = live(&["--summary", "--max-jog-wait-us", &budget.to_string()]);
    let own = *quantum_control_core::bench::jog_worst_wait_us(&report)
        .expect("jog waits recorded")
        .iter()
        .max()
        .unwrap();
    if own <= budget {
        assert_eq!(code, Some(0), "{report} {err}");
        assert!(
            err.contains(&format!("jog wait SLO met: no bus exceeded {budget} us")),
            "{err}"
        );
    } else {
        assert_eq!(code, Some(1), "{report} {err}");
        assert!(
            err.contains("SLO BREACH: bus")
                && err.contains(&format!("is over the budget {budget} us")),
            "{err}"
        );
    }
    assert!(report.get("slo_breached").is_none(), "{report}");

    let (report, err, code) = live(&["--max-jog-wait-us", "1"]);
    assert_eq!(report["schema"], "control.bench_bringup/1");
    if worst > 1 {
        assert_eq!(code, Some(1), "{report} {err}");
        assert!(
            err.contains("SLO BREACH: bus") && err.contains("is over the budget 1 us"),
            "{err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend/--diff --bus IFACE resolves the interface name from reports' bus_ifaces on passing reports (whose stage details never name the interface), still resolves legacy reports without bus_ifaces through "bus N (iface)" details, and a mix resolves by name; an unknown name still exits 2.
#[test]
fn bus_ifaces_resolve_trend_and_diff_bus_names_on_passing_reports_and_legacy_reports_still_resolve()
{
    let dir = std::env::temp_dir().join(format!("qrcl_bench_bus_ifaces_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |w0: u64, w1: u64, tail: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine; bus 1: fine","jog_worst_wait_us":[{w0},{w1}]}}]{tail}}}"#
        )
    };
    std::fs::write(
        dir.join("n1.json"),
        report(500, 900, r#","bus_ifaces":["vcan0","vcan1"]"#),
    )
    .unwrap();
    std::fs::write(
        dir.join("n2.json"),
        report(520, 950, r#","bus_ifaces":["vcan0","vcan1"]"#),
    )
    .unwrap();
    std::fs::write(
        dir.join("legacy.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":null,"stages":[{"stage":"bench_check","status":"fail","ms":10.0,"detail":"bus 1 (vcan1): no heartbeat"},{"stage":"commission","status":"pass","ms":600.0,"detail":"fine","jog_worst_wait_us":[510,930]}]}"#,
    )
    .unwrap();
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (csv, err, code) = run(&["--trend", "n1.json", "n2.json", "--csv", "--bus", "vcan1"]);
    assert_eq!(code, Some(0), "{csv} {err}");
    assert_eq!(
        csv,
        "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n1,pass,1,900,,\n2,pass,1,950,50,\n"
    );
    let (by_index, _, _) = run(&["--trend", "n1.json", "n2.json", "--csv", "--bus", "1"]);
    assert_eq!(csv, by_index);
    let (json, err, code) = run(&["--trend", "n1.json", "n2.json", "--json", "--bus", "vcan0"]);
    let t: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(t["jog_worst_wait_us"].as_array().unwrap().len(), 1);
    assert_eq!(t["jog_worst_wait_us"][0]["bus"], 0);

    let (json, err, code) = run(&["--diff", "n1.json", "n2.json", "--json", "--bus", "vcan1"]);
    let d: serde_json::Value =
        serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
    assert_eq!(code, Some(0), "{json}");
    assert_eq!(
        d["jog_worst_wait_us_delta"],
        serde_json::json!([{"bus": 1, "before": 900, "after": 950, "delta": 50}])
    );

    // Legacy reports keep resolving through stage details, alone and mixed with new reports.
    let (csv, err, code) = run(&[
        "--trend",
        "legacy.json",
        "legacy.json",
        "--csv",
        "--bus",
        "vcan1",
    ]);
    assert_ne!(code, Some(2), "{csv} {err}");
    let (_, err, code) = run(&[
        "--trend",
        "legacy.json",
        "n1.json",
        "--json",
        "--bus",
        "vcan0",
    ]);
    assert_ne!(code, Some(2), "{err}");
    let (_, err, code) = run(&[
        "--diff",
        "legacy.json",
        "n2.json",
        "--json",
        "--bus",
        "vcan1",
    ]);
    assert_ne!(code, Some(2), "{err}");
    for args in [
        &["--trend", "n1.json", "n2.json", "--bus", "vcan7"][..],
        &["--diff", "n1.json", "n2.json", "--bus", "vcan7"],
    ] {
        assert_eq!(run(args).2, Some(2), "{args:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A live passing bench_bringup records its CAN interface in the report's bus_ifaces, so --trend --bus IFACE and --diff --bus IFACE on the saved passing reports resolve by name exactly as by index; the same reports with bus_ifaces removed (as written before the field) are refused by name but still resolve by index.
#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn live_passing_reports_record_bus_ifaces_and_resolve_trend_and_diff_bus_by_name() {
    let spawn = || {
        let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        SimOdrive::spawn(
            bus,
            [1, 2, 3],
            shared_plant::<3>(0.02, 0.05),
            SimOdriveConfig {
                version: ([4, 4, 58], GOOD, 0),
                index_search: Some(Duration::from_millis(300)),
                index_at_rad: Some(INDEX_AT_RAD),
                heartbeat_period: Duration::from_millis(20),
                estimate_period: Duration::from_millis(5),
                watchdog_endpoints: Some(SIM_WATCHDOG_ENDPOINTS),
                tracking: Some(Tracking {
                    bandwidth_hz: 20.0,
                    torque_limit_nm: 5.0,
                    velocity_limit_rad_s: 6.0,
                }),
                ..SimOdriveConfig::default()
            },
        )
    };
    let dir = std::env::temp_dir().join(format!("qrcl_bench_live_ifaces_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("legacy")).unwrap();
    let endpoints = dir.join("endpoints.json");
    std::fs::write(&endpoints, sim_flat_endpoints_json()).unwrap();
    let layout = dir.join("rig.layout");
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!("joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=index home_timeout=1\n", i + 1);
    }
    std::fs::write(&layout, text).unwrap();
    let mut beside = std::env::current_exe().unwrap();
    beside.pop();
    if beside.ends_with("deps") {
        beside.pop();
    }
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let example = [
        beside.join("examples/bench_bringup"),
        manifest.join("target/release/examples/bench_bringup"),
        manifest.join("target/debug/examples/bench_bringup"),
    ]
    .into_iter()
    .find(|p| p.exists())
    .expect("the bench_bringup example is built");
    for name in ["01.json", "02.json"] {
        let _sim = spawn();
        let out = std::process::Command::new(&example)
            .args([
                "--can",
                &ifname(),
                "--layout",
                layout.to_str().unwrap(),
                "--target",
                "0.8,-0.4,0.5",
                "--yes",
                "--feedback",
                "0x29,0x49,0x69",
                "--endpoints",
            ])
            .arg(&endpoints)
            .args(["--timing", "report"])
            .output()
            .expect("run bench_bringup");
        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        let report: serde_json::Value =
            serde_json::from_str(stdout.trim()).unwrap_or_else(|e| panic!("{e}: {stdout}"));
        assert_eq!(report["verdict"], "pass", "{stdout}");
        assert_eq!(
            report["bus_ifaces"],
            serde_json::json!([ifname()]),
            "{stdout}"
        );
        std::fs::write(dir.join(name), stdout.trim()).unwrap();
        let mut legacy = report.clone();
        legacy.as_object_mut().unwrap().remove("bus_ifaces");
        std::fs::write(dir.join("legacy").join(name), legacy.to_string()).unwrap();
    }
    let cli = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup offline");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let iface = ifname();
    for mode in [
        &["--trend", "01.json", "02.json"][..],
        &["--diff", "01.json", "02.json"],
    ] {
        let mut by_name = mode.to_vec();
        by_name.extend(["--json", "--bus", iface.as_str()]);
        let mut by_index = mode.to_vec();
        by_index.extend(["--json", "--bus", "0"]);
        let (named, err, code) = cli(&by_name);
        let (indexed, _, icode) = cli(&by_index);
        assert_eq!(code, icode, "{by_name:?}: {err}");
        assert_ne!(code, Some(2), "{by_name:?}: {err}");
        assert_eq!(named, indexed, "{by_name:?}");
        let v: serde_json::Value = serde_json::from_str(&named).unwrap();
        let key = if mode[0] == "--trend" {
            "jog_worst_wait_us"
        } else {
            "jog_worst_wait_us_delta"
        };
        assert!(
            v[key]
                .as_array()
                .is_some_and(|a| a.iter().all(|e| e["bus"] == 0)),
            "{named}"
        );
    }
    for args in [
        &[
            "--trend",
            "legacy/01.json",
            "legacy/02.json",
            "--bus",
            iface.as_str(),
        ][..],
        &[
            "--diff",
            "legacy/01.json",
            "legacy/02.json",
            "--bus",
            iface.as_str(),
        ],
    ] {
        assert_eq!(cli(args).2, Some(2), "{args:?}");
        let mut indexed = args[..args.len() - 1].to_vec();
        indexed.push("0");
        assert_ne!(cli(&indexed).2, Some(2), "{indexed:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --diff ... --csv prints one CSV row per bus for two files or a directory, keeps the diff's exit code under --bus and the jog-wait budget and delta gates, and rejects --json with --csv; without --csv the text and JSON output are unchanged.
#[test]
fn the_diff_csv_flag_prints_per_bus_rows_keeps_exit_codes_and_rejects_bad_combos() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_diff_csv_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [
        ("01.json", "pass", 500, 400),
        ("02.json", "pass", 520, 700),
        ("03.json", "fail", 520, 700),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let header = "before_verdict,after_verdict,transition,bus,before_us,after_us,delta_us,slo\n";
    let files = ["--diff", "01.json", "02.json"];
    let both = format!(
        "{header}pass,pass,unchanged_pass,0,500,520,20,\npass,pass,unchanged_pass,1,400,700,300,\n"
    );
    let (csv, err, code) = run(&[files.as_slice(), &["--csv"]].concat());
    assert_eq!((csv.as_str(), code), (both.as_str(), Some(0)), "{err}");
    // --diff DIR compares its second-latest report with its latest: 02 -> 03 here.
    let (dir_csv, _, code) = run(&["--diff", ".", "--csv"]);
    let (pair_csv, _, pair_code) = run(&["--diff", "02.json", "03.json", "--csv"]);
    assert_eq!((dir_csv, code), (pair_csv, pair_code));
    let (bus1, _, code) = run(&[files.as_slice(), &["--csv", "--bus", "vcan1"]].concat());
    assert_eq!(code, Some(0));
    assert_eq!(
        bus1,
        format!("{header}pass,pass,unchanged_pass,1,400,700,300,\n")
    );

    let (gated, _, code) = run(&[
        files.as_slice(),
        &[
            "--csv",
            "--max-jog-wait-us",
            "600",
            "--max-jog-wait-delta-us",
            "100",
        ],
    ]
    .concat());
    assert_eq!(code, Some(1));
    assert_eq!(
        gated,
        format!("{header}pass,pass,unchanged_pass,0,500,520,20,ok\npass,pass,unchanged_pass,1,400,700,300,over_budget;delta_breach\n")
    );
    let (_, _, code) = run(&[
        files.as_slice(),
        &[
            "--csv",
            "--bus",
            "0",
            "--max-jog-wait-us",
            "600",
            "--max-jog-wait-delta-us",
            "100",
        ],
    ]
    .concat());
    assert_eq!(code, Some(0), "--bus 0 drops bus 1's breaches");

    let (regressed, _, code) = run(&["--diff", "02.json", "03.json", "--csv"]);
    assert_eq!(code, Some(1));
    assert_eq!(
        regressed,
        format!("{header}pass,fail,regressed,0,520,520,0,\npass,fail,regressed,1,700,700,0,\n")
    );

    for bad in [
        &[files.as_slice(), &["--csv", "--json"]].concat()[..],
        &["--diff", ".", "--csv", "--json"],
        &["--csv", "01.json"],
    ] {
        assert_eq!(run(bad).2, Some(2), "{bad:?}");
    }
    assert!(run(&["--csv", "01.json"])
        .1
        .contains("--csv needs --summary, --trend or --diff"));
    let (text, _, _) = run(&files);
    assert!(
        text.starts_with("bench bring-up diff: pass -> pass"),
        "{text}"
    );
    let (json, _, _) = run(&[files.as_slice(), &["--json"]].concat());
    assert!(
        json.contains(r#""schema":"control.bench_bringup_diff/1""#),
        "{json}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend/--diff --out PATH writes exactly the stdout output (text, --json or --csv, after --bus, --last and the SLO gates) to PATH atomically, overwriting an older file and leaving no temporary file, keeps the exit code (1 on an SLO breach or regression, with the file still written), fails with exit 2 when PATH's directory is missing, and rejects --out without a path, with an empty path, or outside --trend/--diff.
#[test]
fn the_out_flag_writes_trend_and_diff_output_atomically_and_keeps_exit_codes() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_out_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [
        ("01.json", "pass", 500, 400),
        ("02.json", "pass", 520, 700),
        ("03.json", "fail", 520, 700),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let file = |name: &str| std::fs::read_to_string(dir.join(name)).unwrap();
    let cases: [&[&str]; 8] = [
        &["--trend", ".", "--last", "2"],
        &["--trend", ".", "--json", "--bus", "vcan1"],
        &["--trend", ".", "--csv"],
        &["--trend", ".", "--max-jog-wait-us", "600"],
        &["--diff", "01.json", "02.json"],
        &["--diff", ".", "--json", "--bus", "1"],
        &[
            "--diff",
            "01.json",
            "02.json",
            "--csv",
            "--max-jog-wait-delta-us",
            "100",
        ],
        &["--diff", "02.json", "03.json", "--csv"],
    ];
    let mut codes = Vec::new();
    for (i, case) in cases.iter().enumerate() {
        let (stdout, err, code) = run(case);
        assert!(err.is_empty(), "{case:?}: {err}");
        let name = format!("o{i}.txt");
        std::fs::write(
            dir.join(&name),
            "stale content that must be replaced entirely\n",
        )
        .unwrap();
        let mut with_out = case.to_vec();
        with_out.extend(["--out", name.as_str()]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(out_stdout, "", "{case:?} wrote to stdout with --out");
        assert_eq!((out_code, err.as_str()), (code, ""), "{case:?}");
        assert_eq!(file(&name), stdout, "{case:?}");
        codes.push(code);
    }
    assert_eq!(
        codes,
        [
            Some(1),
            Some(1),
            Some(1),
            Some(1),
            Some(0),
            Some(1),
            Some(1),
            Some(1)
        ],
    );
    let leftovers: Vec<String> = std::fs::read_dir(&dir)
        .unwrap()
        .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".tmp"))
        .collect();
    assert!(leftovers.is_empty(), "{leftovers:?}");

    let (_, err, code) = run(&["--trend", ".", "--out", "missing/o.txt"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("does not exist"), "{err}");
    assert!(!dir.join("missing").exists());
    for (bad, msg) in [
        (&["--trend", ".", "--out"][..], "--out needs a file path"),
        (
            &["--diff", "01.json", "02.json", "--out", ""],
            "--out needs a file path",
        ),
        (
            &["--out", "o.txt", "01.json"],
            "--out needs --summary, --trend or --diff",
        ),
        (
            &["--can", "vcan0", "--out", "o.txt"],
            "--out needs --summary, --trend or --diff",
        ),
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(err.contains(msg), "{bad:?}: {err}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary FILE_OR_DIR --out PATH writes exactly the summary stdout (including the jog-wait budget lines) to PATH atomically, overwriting an older file, keeps the exit code (1 on a failed verdict or budget breach, with the file still written), fails with exit 2 when PATH's directory is missing, and --out with a live --can run is still rejected.
#[test]
fn the_summary_out_flag_writes_the_summary_atomically_and_keeps_exit_codes() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_out_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w) in [("01.json", "pass", 500), ("02.json", "fail", 700)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let cases: [(&[&str], Option<i32>); 5] = [
        (&["--summary", "01.json"], Some(0)),
        (&["--summary", "02.json"], Some(1)),
        (&["--summary", "."], Some(1)),
        (
            &["--summary", "01.json", "--max-jog-wait-us", "600"],
            Some(0),
        ),
        (
            &["--summary", "01.json", "--max-jog-wait-us", "400"],
            Some(1),
        ),
    ];
    for (i, (case, want)) in cases.iter().enumerate() {
        let (stdout, err, code) = run(case);
        assert_eq!((code, err.as_str()), (*want, ""), "{case:?}");
        assert!(!stdout.is_empty());
        let name = format!("s{i}.txt");
        std::fs::write(
            dir.join(&name),
            "stale content that must be replaced entirely\n",
        )
        .unwrap();
        let mut with_out = case.to_vec();
        with_out.extend(["--out", name.as_str()]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join(&name)).unwrap(),
            stdout,
            "{case:?}"
        );
        // --out before the report path is not mistaken for the report.
        let mut before = vec!["--summary", "--out", name.as_str()];
        before.extend(&case[1..]);
        assert_eq!(
            run(&before),
            (String::new(), String::new(), code),
            "{before:?}"
        );
    }
    let leftovers = std::fs::read_dir(&dir)
        .unwrap()
        .any(|e| e.unwrap().file_name().to_string_lossy().ends_with(".tmp"));
    assert!(!leftovers);
    let (_, err, code) = run(&["--summary", "01.json", "--out", "missing/s.txt"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("does not exist"), "{err}");
    for bad in [
        &["--summary", "01.json", "--out"][..],
        &["--summary", "01.json", "--out", ""],
        &["--can", "vcan0", "--summary", "--out", "s.txt"],
    ] {
        assert_eq!(run(bad).2, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// A live passing bench_bringup saves real reports; --trend and --diff --out PATH on them, with and without --bus <vcan interface>, write files identical to the stdout output and keep its exit code, leaving no temporary file.
#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn live_passing_reports_trend_and_diff_out_files_match_stdout_including_bus_by_name() {
    let spawn = || {
        let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        SimOdrive::spawn(
            bus,
            [1, 2, 3],
            shared_plant::<3>(0.02, 0.05),
            SimOdriveConfig {
                version: ([4, 4, 58], GOOD, 0),
                index_search: Some(Duration::from_millis(300)),
                index_at_rad: Some(INDEX_AT_RAD),
                heartbeat_period: Duration::from_millis(20),
                estimate_period: Duration::from_millis(5),
                watchdog_endpoints: Some(SIM_WATCHDOG_ENDPOINTS),
                tracking: Some(Tracking {
                    bandwidth_hz: 20.0,
                    torque_limit_nm: 5.0,
                    velocity_limit_rad_s: 6.0,
                }),
                ..SimOdriveConfig::default()
            },
        )
    };
    let dir = std::env::temp_dir().join(format!("qrcl_bench_live_out_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let endpoints = dir.join("endpoints.json");
    std::fs::write(&endpoints, sim_flat_endpoints_json()).unwrap();
    let layout = dir.join("rig.layout");
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!("joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=index home_timeout=1\n", i + 1);
    }
    std::fs::write(&layout, text).unwrap();
    let mut beside = std::env::current_exe().unwrap();
    beside.pop();
    if beside.ends_with("deps") {
        beside.pop();
    }
    let manifest = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let example = [
        beside.join("examples/bench_bringup"),
        manifest.join("target/release/examples/bench_bringup"),
        manifest.join("target/debug/examples/bench_bringup"),
    ]
    .into_iter()
    .find(|p| p.exists())
    .expect("the bench_bringup example is built");
    for name in ["01.json", "02.json"] {
        let _sim = spawn();
        let out = std::process::Command::new(&example)
            .args([
                "--can",
                &ifname(),
                "--layout",
                layout.to_str().unwrap(),
                "--target",
                "0.8,-0.4,0.5",
                "--yes",
                "--feedback",
                "0x29,0x49,0x69",
                "--endpoints",
            ])
            .arg(&endpoints)
            .args(["--timing", "report"])
            .output()
            .expect("run bench_bringup");
        let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
        let report: serde_json::Value =
            serde_json::from_str(stdout.trim()).unwrap_or_else(|e| panic!("{e}: {stdout}"));
        assert_eq!(report["verdict"], "pass", "{stdout}");
        std::fs::write(dir.join(name), stdout.trim()).unwrap();
    }
    let cli = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup offline");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let iface = ifname();
    let cases: [&[&str]; 6] = [
        &["--trend", "01.json", "02.json"],
        &[
            "--trend",
            "01.json",
            "02.json",
            "--json",
            "--bus",
            iface.as_str(),
        ],
        &[
            "--trend",
            "01.json",
            "02.json",
            "--csv",
            "--bus",
            iface.as_str(),
        ],
        &["--diff", "01.json", "02.json"],
        &[
            "--diff",
            "01.json",
            "02.json",
            "--json",
            "--bus",
            iface.as_str(),
        ],
        &[
            "--diff",
            "01.json",
            "02.json",
            "--csv",
            "--bus",
            iface.as_str(),
        ],
    ];
    for (i, case) in cases.iter().enumerate() {
        let (stdout, err, code) = cli(case);
        assert_eq!(
            (code, err.as_str()),
            (Some(0), ""),
            "{case:?}: {stdout} {err}"
        );
        assert!(!stdout.is_empty());
        let name = format!("out{i}.txt");
        let mut with_out = case.to_vec();
        with_out.extend(["--out", name.as_str()]);
        let (out_stdout, err, out_code) = cli(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join(&name)).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    let leftovers = std::fs::read_dir(&dir)
        .unwrap()
        .any(|e| e.unwrap().file_name().to_string_lossy().ends_with(".tmp"));
    assert!(!leftovers);
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary FILE_OR_DIR --json prints control.bench_bringup_summary/1 (a directory: control.bench_bringup_summaries/1 with one entry per report, each naming its file), includes the jog-wait budget status, keeps the text summary's exit code (1 on a failed verdict or breach), writes the same JSON atomically with --out PATH, and --json on a live --can run exits 2.
#[test]
fn the_summary_json_flag_prints_structured_summaries_keeps_exit_codes_and_writes_out() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_json_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w) in [("01.json", "pass", 500), ("02.json", "fail", 700)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w}]}}],"bus_ifaces":["vcan0"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let parse = |s: &str| {
        serde_json::from_str::<serde_json::Value>(s).unwrap_or_else(|e| panic!("{e}: {s}"))
    };
    let (json, err, code) = run(&["--summary", "01.json", "--json"]);
    let s = parse(&json);
    assert_eq!((code, err.as_str()), (Some(0), ""));
    assert_eq!(s["schema"], "control.bench_bringup_summary/1");
    assert_eq!(s["bus_ifaces"], serde_json::json!(["vcan0"]));
    assert_eq!(s["jog_worst_wait_us"], serde_json::json!([500]));
    assert_eq!(s["exit_code"], 0);
    let (_, _, code) = run(&["--summary", "02.json", "--json"]);
    assert_eq!(code, Some(1));
    let (json, _, code) = run(&["--summary", "01.json", "--json", "--max-jog-wait-us", "400"]);
    let s = parse(&json);
    assert_eq!(code, Some(1));
    assert_eq!(
        s["breaching_buses"],
        serde_json::json!([{"bus": 0, "wait_us": 500}])
    );
    assert_eq!(
        run(&["--summary", "01.json", "--json", "--max-jog-wait-us", "500"]).2,
        Some(0)
    );

    let (json, _, code) = run(&["--summary", ".", "--json"]);
    let d = parse(&json);
    assert_eq!(code, Some(1));
    assert_eq!(d["schema"], "control.bench_bringup_summaries/1");
    assert_eq!(d["reports"].as_array().unwrap().len(), 2);
    assert_eq!(d["reports"][0]["file"], "./01.json");
    assert_eq!(d["reports"][1]["verdict"], "fail");
    assert_eq!(d["exit_code"], 1);

    for case in [
        &["--summary", "01.json", "--json"][..],
        &["--summary", ".", "--json"],
        &["--summary", "01.json", "--json", "--max-jog-wait-us", "400"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "j.json"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("j.json")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    let (_, err, code) = run(&["--summary", "01.json", "--json", "--out", "missing/j.json"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("does not exist"), "{err}");
    let (_, err, code) = run(&["--can", "vcan0", "--summary", "--json"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("--json needs an offline --summary"), "{err}");
    // Without --json the text summary is unchanged.
    let (text, _, _) = run(&["--summary", "01.json"]);
    assert!(
        text.starts_with("bench bring-up pass: stop reason completed"),
        "{text}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary FILE_OR_DIR --csv prints one row per bus (a directory prefixes each report's path), marks over_budget buses when --max-jog-wait-us is given, keeps the text summary's exit code (1 on a failed verdict or breach), writes the same CSV atomically with --out PATH, and rejects --json with --csv and --csv on a live --can run with exit 2.
#[test]
fn the_summary_csv_flag_prints_per_bus_rows_keeps_exit_codes_and_writes_out() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_csv_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [("01.json", "pass", 500, 700), ("02.json", "fail", 450, 480)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let header = "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n";
    let (csv, err, code) = run(&["--summary", "01.json", "--csv"]);
    assert_eq!((err.as_str(), code), ("", Some(0)));
    assert_eq!(
        csv,
        format!("{header}01.json,pass,completed,0,500,\n01.json,pass,completed,1,700,\n")
    );
    let (csv, _, code) = run(&["--summary", "01.json", "--csv", "--max-jog-wait-us", "600"]);
    assert_eq!(code, Some(1));
    assert_eq!(
        csv,
        format!(
            "{header}01.json,pass,completed,0,500,ok\n01.json,pass,completed,1,700,over_budget\n"
        )
    );
    assert_eq!(
        run(&["--summary", "01.json", "--csv", "--max-jog-wait-us", "700"]).2,
        Some(0)
    );
    let (csv, _, code) = run(&["--summary", "02.json", "--csv"]);
    assert_eq!(code, Some(1));
    assert_eq!(
        csv,
        format!("{header}02.json,fail,completed,0,450,\n02.json,fail,completed,1,480,\n")
    );
    let (csv, _, code) = run(&["--summary", ".", "--csv"]);
    assert_eq!(code, Some(1));
    assert_eq!(
        csv,
        format!(
            "{header}./01.json,pass,completed,0,500,\n./01.json,pass,completed,1,700,\n./02.json,fail,completed,0,450,\n./02.json,fail,completed,1,480,\n"
        )
    );
    for case in [
        &["--summary", "01.json", "--csv"][..],
        &["--summary", ".", "--csv"],
        &["--summary", "01.json", "--csv", "--max-jog-wait-us", "600"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "s.csv"]);
        std::fs::write(dir.join("s.csv"), "stale\n").unwrap();
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("s.csv")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    let (_, err, code) = run(&["--summary", "01.json", "--csv", "--out", "missing/s.csv"]);
    assert_eq!(code, Some(2));
    assert!(err.contains("does not exist"), "{err}");
    for bad in [
        &["--summary", "01.json", "--csv", "--json"][..],
        &["--can", "vcan0", "--summary", "--csv"],
        &["--can", "vcan0", "--csv"],
    ] {
        assert_eq!(run(bad).2, Some(2), "{bad:?}");
    }
    let (text, _, _) = run(&["--summary", "01.json"]);
    assert!(
        text.starts_with("bench bring-up pass: stop reason completed"),
        "{text}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary FILE_OR_DIR --bus SEL (index or bus_ifaces name) shows only that bus in text, --json and --csv, the jog-wait budget judges only it, --out writes the same output, exit codes follow the verdict and the selected bus's breach, an unmatched or missing selector exits 2, and --bus on a live --can run exits 2.
#[test]
fn the_summary_bus_flag_filters_every_summary_format_and_the_budget() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_bus_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [("01.json", "pass", 500, 700), ("02.json", "fail", 450, 480)] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (text, _, code) = run(&["--summary", "01.json", "--bus", "vcan1"]);
    assert_eq!(code, Some(0));
    assert!(
        text.contains("; jog worst wait bus 1 (us): [700]"),
        "{text}"
    );
    assert_eq!(text, run(&["--summary", "01.json", "--bus", "1"]).0);

    let (json, _, code) = run(&[
        "--summary",
        "01.json",
        "--json",
        "--bus",
        "0",
        "--max-jog-wait-us",
        "600",
    ]);
    let j: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(code, Some(0), "bus 0 is within budget");
    assert_eq!(j["breaching_buses"], serde_json::json!([]));
    assert_eq!(
        run(&["--summary", "01.json", "--json", "--max-jog-wait-us", "600"]).2,
        Some(1)
    );
    let (_, err, code) = run(&[
        "--summary",
        "01.json",
        "--bus",
        "vcan1",
        "--max-jog-wait-us",
        "600",
    ]);
    assert_eq!(code, Some(1));
    assert!(err.is_empty());

    let header = "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n";
    let (csv, _, code) = run(&["--summary", ".", "--csv", "--bus", "vcan1"]);
    assert_eq!(code, Some(1), "02.json failed its verdict");
    assert_eq!(
        csv,
        format!("{header}./01.json,pass,completed,1,700,\n./02.json,fail,completed,1,480,\n")
    );
    let (csv, _, code) = run(&["--summary", "02.json", "--csv", "--bus", "0"]);
    assert_eq!(code, Some(1));
    assert_eq!(csv, format!("{header}02.json,fail,completed,0,450,\n"));

    for case in [
        &["--summary", "01.json", "--bus", "1"][..],
        &["--summary", ".", "--json", "--bus", "vcan0"],
        &[
            "--summary",
            ".",
            "--csv",
            "--bus",
            "1",
            "--max-jog-wait-us",
            "600",
        ],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "b.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("b.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    for bad in [
        &["--summary", "01.json", "--bus", "vcan7"][..],
        &["--summary", "01.json", "--bus", "5"],
        &["--summary", "01.json", "--bus"],
        &["--summary", "01.json", "--bus", "--json"],
        &["--can", "vcan0", "--summary", "--bus", "0"],
    ] {
        assert_eq!(run(bad).2, Some(2), "{bad:?}");
    }
    let (_, err, _) = run(&["--can", "vcan0", "--summary", "--bus", "0"]);
    assert!(
        err.contains("--bus needs --summary, --trend or --diff"),
        "{err}"
    );
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --last N and --trend DIR --last N keep only the latest N reports in sorted filename order (all when N is at least the count), across text, --json, --csv, --out and --bus, with the budget and exit code judged on the kept reports only; --last without a positive integer, on a single file, with --diff, or on a live --can run exits 2.
#[test]
fn the_last_window_limits_directory_summaries_and_trends_to_the_latest_reports() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_last_dir_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [
        ("01.json", "fail", 900, 950),
        ("02.json", "pass", 500, 520),
        ("03.json", "pass", 510, 530),
        ("04.json", "pass", 520, 540),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    assert_eq!(run(&["--summary", "."]).2, Some(1));
    let (text, _, code) = run(&["--summary", ".", "--last", "3"]);
    assert_eq!(code, Some(0), "the failed 01.json is outside the window");
    assert!(
        !text.contains("01.json") && text.contains("02.json"),
        "{text}"
    );
    let (json, _, code) = run(&["--summary", ".", "--json", "--last", "2"]);
    let j: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(code, Some(0));
    assert_eq!(j["reports"].as_array().unwrap().len(), 2);
    assert_eq!(j["reports"][0]["file"], "./03.json");
    let (csv, _, _) = run(&["--summary", ".", "--csv", "--last", "1", "--bus", "vcan1"]);
    assert_eq!(
        csv,
        "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n./04.json,pass,completed,1,540,\n"
    );
    assert_eq!(
        run(&["--summary", ".", "--last", "9"]).0,
        run(&["--summary", "."]).0
    );
    // Budget judged only inside the window: 01.json's 950 is excluded by --last 3.
    assert_eq!(
        run(&["--summary", ".", "--max-jog-wait-us", "800"]).2,
        Some(1)
    );
    assert_eq!(
        run(&["--summary", ".", "--last", "3", "--max-jog-wait-us", "800"]).2,
        Some(0)
    );

    assert_eq!(run(&["--trend", ".", "--last", "3"]).2, Some(0));
    let (json, _, _) = run(&["--trend", ".", "--json", "--last", "2"]);
    let t: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(t["run_count"], 2, "{json}");

    for case in [
        &["--summary", ".", "--last", "2"][..],
        &["--summary", ".", "--csv", "--last", "2", "--bus", "1"],
        &["--trend", ".", "--json", "--last", "2"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "l.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("l.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    for bad in [
        &["--summary", ".", "--last"][..],
        &["--summary", ".", "--last", "0"],
        &["--summary", ".", "--last", "x"],
        &["--summary", "02.json", "--last", "1"],
        &["--trend", "02.json", "--last", "1"],
        &["--diff", ".", "--last", "1"],
        &["--can", "vcan0", "--last", "1"],
    ] {
        assert_eq!(run(bad).2, Some(2), "{bad:?}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --only-failed keeps only reports whose verdict failed or whose jog-wait budget (judged on the --bus selection) was breached, after --last N; text, --json and --csv (and --out) show only those, exit 1 when any remain and 0 with an empty summary when none do; --only-failed on a single file, with --trend or --diff, or on a live --can run exits 2.
#[test]
fn the_summary_only_failed_flag_keeps_failed_or_breaching_reports() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_only_failed_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [
        ("01.json", "pass", 500, 520),
        ("02.json", "fail", 510, 530),
        ("03.json", "pass", 520, 900),
        ("04.json", "pass", 530, 540),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let (text, _, code) = run(&["--summary", ".", "--only-failed"]);
    assert_eq!(code, Some(1));
    assert!(
        !text.contains("01.json") && text.contains("02.json") && !text.contains("03.json"),
        "{text}"
    );

    let (json, _, code) = run(&[
        "--summary",
        ".",
        "--json",
        "--only-failed",
        "--max-jog-wait-us",
        "800",
    ]);
    let j: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(code, Some(1));
    let files: Vec<&str> = j["reports"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| r["file"].as_str().unwrap())
        .collect();
    assert_eq!(files, ["./02.json", "./03.json"]);
    assert_eq!(j["exit_code"], 1);

    // --bus 0: bus 1's 900 does not count, so only the failed 02.json remains.
    let header = "file,verdict,stop_reason,bus,jog_worst_wait_us,slo\n";
    let (csv, _, code) = run(&[
        "--summary",
        ".",
        "--csv",
        "--only-failed",
        "--max-jog-wait-us",
        "800",
        "--bus",
        "0",
    ]);
    assert_eq!(code, Some(1));
    assert_eq!(csv, format!("{header}./02.json,fail,completed,0,510,ok\n"));

    // --last 2 keeps 03 and 04, both passing and within budget: empty outputs, exit 0.
    let (text, _, code) = run(&[
        "--summary",
        ".",
        "--only-failed",
        "--last",
        "2",
        "--max-jog-wait-us",
        "1000",
    ]);
    assert_eq!((text.as_str(), code), ("", Some(0)));
    let (json, _, code) = run(&["--summary", ".", "--json", "--only-failed", "--last", "2"]);
    let j: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!(code, Some(0));
    assert_eq!(j["reports"], serde_json::json!([]));
    assert_eq!(j["exit_code"], 0);
    let (csv, _, code) = run(&["--summary", ".", "--csv", "--only-failed", "--last", "1"]);
    assert_eq!((csv.as_str(), code), (header, Some(0)));

    for case in [
        &["--summary", ".", "--only-failed"][..],
        &["--summary", ".", "--json", "--only-failed", "--last", "2"],
        &["--summary", ".", "--csv", "--only-failed", "--bus", "vcan1"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "f.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("f.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    for bad in [
        &["--summary", "02.json", "--only-failed"][..],
        &["--trend", "02.json", "--only-failed"],
        &["--diff", ".", "--only-failed"],
        &["--can", "vcan0", "--only-failed"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.contains("--only-failed needs --summary DIR or --trend DIR"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend DIR --only-failed keeps only reports whose verdict failed or whose jog-wait budget (judged on the --bus selection) was breached, after --last N; text, --json and --csv (and --out) trend only those, exit 1 when any remain and 0 with an empty trend when none do; --only-failed with single trend files exits 2.
#[test]
fn the_trend_only_failed_flag_keeps_failed_or_breaching_reports() {
    let dir = std::env::temp_dir().join(format!(
        "qrcl_bench_trend_only_failed_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, w0, w1) in [
        ("01.json", "pass", 500, 520),
        ("02.json", "fail", 510, 530),
        ("03.json", "pass", 520, 900),
        ("04.json", "pass", 530, 540),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{w0},{w1}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let count = |args: &[&str]| {
        let (json, err, code) = run(args);
        let t: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        (t["run_count"].as_u64().unwrap(), code)
    };
    assert_eq!(
        count(&["--trend", ".", "--json", "--only-failed"]),
        (1, Some(1))
    );
    assert_eq!(
        count(&[
            "--trend",
            ".",
            "--json",
            "--only-failed",
            "--max-jog-wait-us",
            "800"
        ]),
        (2, Some(1))
    );
    // --bus 0: bus 1's 900 does not count, so only the failed 02.json remains.
    assert_eq!(
        count(&[
            "--trend",
            ".",
            "--json",
            "--only-failed",
            "--max-jog-wait-us",
            "800",
            "--bus",
            "0",
        ]),
        (1, Some(1))
    );
    assert_eq!(
        count(&[
            "--trend",
            ".",
            "--json",
            "--only-failed",
            "--bus",
            "vcan1",
            "--max-jog-wait-us",
            "800"
        ]),
        (2, Some(1))
    );
    // --last 2 keeps 03 and 04, both passing: with a budget above every kept wait, nothing remains.
    assert_eq!(
        count(&[
            "--trend",
            ".",
            "--json",
            "--only-failed",
            "--last",
            "2",
            "--max-jog-wait-us",
            "1000"
        ]),
        (0, Some(0))
    );
    let (text, _, code) = run(&["--trend", ".", "--only-failed", "--last", "1"]);
    assert_eq!(code, Some(0));
    let (empty_text, _, _) = run(&["--trend", ".", "--only-failed", "--last", "1", "--json"]);
    assert!(empty_text.contains(r#""run_count":0"#), "{empty_text}");
    let _ = text;
    let (csv, _, code) = run(&["--trend", ".", "--csv", "--only-failed", "--last", "1"]);
    assert_eq!(code, Some(0));
    assert_eq!(csv, "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n");
    let (csv, _, code) = run(&["--trend", ".", "--csv", "--only-failed"]);
    assert_eq!(code, Some(1));
    assert!(
        csv.starts_with("run,verdict,bus,") && csv.lines().count() == 3,
        "{csv}"
    );

    for case in [
        &["--trend", ".", "--only-failed"][..],
        &["--trend", ".", "--json", "--only-failed", "--last", "1"],
        &["--trend", ".", "--csv", "--only-failed", "--bus", "vcan1"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "t.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("t.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    for bad in [
        &["--trend", "02.json", "--only-failed"][..],
        &["--trend", "01.json", "02.json", "--only-failed"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.contains("--only-failed needs --summary DIR or --trend DIR"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --sort name|worst-wait: name keeps sorted filename order, worst-wait orders the kept reports by their highest jog worst wait (on the --bus selection) descending, reports without jog waits last, filename ascending on ties; --last N picks the newest runs before --only-failed and --sort; text, --json, --csv and --out follow that order; a missing value, unknown key, single file, --trend, --diff or live --can exits 2.
#[test]
fn the_summary_sort_flag_orders_directory_reports_by_name_or_worst_wait() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_sort_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let order = |args: &[&str], want: &[&str], code: i32| {
        let (got, c) = files(args);
        assert_eq!(
            (got, c),
            (
                want.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
                Some(code)
            ),
            "{args:?}"
        );
    };
    let all = ["01.json", "02.json", "03.json", "04.json", "05.json"];
    order(&["--summary", "."], &all, 1);
    order(&["--summary", ".", "--sort", "name"], &all, 1);
    // 02 and 03 tie at 900? no: 02 max 900, 03 max 700, 01 max 500, 05 max 300, 04 none.
    order(
        &["--summary", ".", "--sort", "worst-wait"],
        &["02.json", "03.json", "01.json", "05.json", "04.json"],
        1,
    );
    // --bus 0: 03 700, 01 500, then 02 and 05 tie at 300 (filename order), 04 none.
    order(
        &["--summary", ".", "--sort", "worst-wait", "--bus", "0"],
        &["03.json", "01.json", "02.json", "05.json", "04.json"],
        1,
    );
    order(
        &["--summary", ".", "--sort", "worst-wait", "--bus", "vcan1"],
        &["02.json", "03.json", "01.json", "05.json", "04.json"],
        1,
    );
    // --last 3 keeps 03, 04, 05; then orders them.
    order(
        &["--summary", ".", "--last", "3", "--sort", "worst-wait"],
        &["03.json", "05.json", "04.json"],
        0,
    );
    // --only-failed keeps 02, and with budget 600 also 03 and 05? 05 max 300 no, 01 500 no.
    order(
        &["--summary", ".", "--only-failed", "--sort", "worst-wait"],
        &["02.json"],
        1,
    );
    order(
        &[
            "--summary",
            ".",
            "--only-failed",
            "--max-jog-wait-us",
            "600",
            "--sort",
            "worst-wait",
        ],
        &["02.json", "03.json"],
        1,
    );
    order(
        &[
            "--summary",
            ".",
            "--only-failed",
            "--max-jog-wait-us",
            "1000",
            "--last",
            "1",
            "--sort",
            "worst-wait",
        ],
        &[],
        0,
    );

    for case in [
        &["--summary", ".", "--sort", "worst-wait"][..],
        &[
            "--summary",
            ".",
            "--csv",
            "--sort",
            "worst-wait",
            "--bus",
            "0",
        ],
        &["--summary", ".", "--json", "--sort", "name"],
        &[
            "--summary",
            ".",
            "--sort",
            "worst-wait",
            "--last",
            "2",
            "--only-failed",
        ],
    ] {
        let (stdout, _, code) = run(case);
        if case.contains(&"worst-wait") && !case.contains(&"--csv") {
            let text_order: Vec<&str> = stdout
                .lines()
                .filter_map(|l| l.strip_prefix("== ./"))
                .collect();
            let (want, _) = files(case);
            if !case.contains(&"--json") {
                assert_eq!(text_order, want, "{case:?}");
            }
        }
        if case.contains(&"--csv") {
            let rows: Vec<&str> = stdout
                .lines()
                .skip(1)
                .map(|l| l.split(',').next().unwrap().trim_start_matches("./"))
                .collect();
            let mut uniq: Vec<&str> = Vec::new();
            for r in rows {
                if uniq.last() != Some(&r) {
                    uniq.push(r);
                }
            }
            assert_eq!(
                uniq,
                ["03.json", "01.json", "02.json", "05.json", "04.json"],
                "{stdout}"
            );
        }
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "s.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("s.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    for bad in [
        &["--summary", ".", "--sort"][..],
        &["--summary", ".", "--sort", "slowest"],
        &["--summary", "01.json", "--sort", "worst-wait"],
        &["--trend", ".", "--sort", "worst-wait"],
        &["--diff", ".", "--sort", "name"],
        &["--can", "vcan0", "--sort", "name"],
        &["--sort", "name"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(err.contains("--sort needs"), "{bad:?}: {err}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --top N keeps only the first N rows after --last, --only-failed and --sort, in text, --json, --csv and --out, with --bus and --max-jog-wait-us; N above the row count keeps every row; 0, negative, non-integer or missing values, a single file, --trend, --diff, live --can, or --top without --summary exits 2 with a message starting --top needs.
#[test]
fn the_summary_top_flag_keeps_the_first_rows_after_last_only_failed_and_sort() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_summary_top_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let json_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--top", "2"],
            &["01.json", "02.json"],
            1,
        ),
        (
            &["--summary", ".", "--sort", "name", "--top", "3"],
            &["01.json", "02.json", "03.json"],
            1,
        ),
        (
            &["--summary", ".", "--sort", "worst-wait", "--top", "2"],
            &["02.json", "03.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--bus",
                "0",
                "--top",
                "2",
            ],
            &["03.json", "01.json"],
            0,
        ),
        // --last 3 keeps 03..05; worst-wait orders 03, 05, 04; top 1 keeps 03.
        (
            &[
                "--summary",
                ".",
                "--last",
                "3",
                "--sort",
                "worst-wait",
                "--top",
                "1",
            ],
            &["03.json"],
            0,
        ),
        (
            &["--summary", ".", "--only-failed", "--top", "5"],
            &["02.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--only-failed",
                "--max-jog-wait-us",
                "600",
                "--sort",
                "worst-wait",
                "--top",
                "1",
            ],
            &["02.json"],
            1,
        ),
        (
            &["--summary", ".", "--top", "50"],
            &["01.json", "02.json", "03.json", "04.json", "05.json"],
            1,
        ),
    ];
    for (args, want, code) in cases {
        let want: Vec<String> = want.iter().map(|s| s.to_string()).collect();
        let (got, c) = json_files(args);
        assert_eq!((got.clone(), c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let text_order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((text_order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want.clone(), Some(*code)), "{args:?}: {csv}");
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = args.to_vec();
            a.extend(extra);
            let (stdout, _, c) = run(&a);
            a.extend(["--out", "t.txt"]);
            let (out_stdout, err, out_code) = run(&a);
            assert_eq!(
                (out_stdout.as_str(), err.as_str(), out_code),
                ("", "", c),
                "{a:?}"
            );
            assert_eq!(
                std::fs::read_to_string(dir.join("t.txt")).unwrap(),
                stdout,
                "{a:?}"
            );
        }
    }
    for bad in [
        &["--summary", ".", "--top", "0"][..],
        &["--summary", ".", "--top", "-1"],
        &["--summary", ".", "--top", "two"],
        &["--summary", ".", "--top"],
        &["--summary", "01.json", "--top", "1"],
        &["--trend", ".", "--top", "1"],
        &["--diff", ".", "--top", "1"],
        &["--can", "vcan0", "--top", "1"],
        &["--top", "1"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--top needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --min-wait-us US keeps only reports whose worst jog wait (on the --bus selection) is at least US, after --last and --only-failed and before --sort and --top, in text, --json, --csv and --out, with --max-jog-wait-us; missing, negative or non-integer values, a single file, --trend, --diff, live --can, or --min-wait-us without --summary exits 2 with a message starting --min-wait-us needs.
#[test]
fn the_summary_min_wait_flag_keeps_reports_at_or_above_the_wait() {
    let dir = std::env::temp_dir().join(format!(
        "qrcl_bench_summary_min_wait_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900, 03 700, 04 none, 05 300.
    for (name, verdict, waits) in [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let json_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--min-wait-us", "500"],
            &["01.json", "02.json", "03.json"],
            1,
        ),
        (
            &["--summary", ".", "--min-wait-us", "0"],
            &["01.json", "02.json", "03.json", "05.json"],
            1,
        ),
        (&["--summary", ".", "--min-wait-us", "5000"], &[], 0),
        // --bus 0: 01 500, 02 300, 03 700, 05 300.
        (
            &["--summary", ".", "--bus", "0", "--min-wait-us", "500"],
            &["01.json", "03.json"],
            0,
        ),
        (
            &["--summary", ".", "--bus", "vcan1", "--min-wait-us", "150"],
            &["02.json", "03.json"],
            1,
        ),
        (
            &["--summary", ".", "--last", "3", "--min-wait-us", "301"],
            &["03.json"],
            0,
        ),
        (
            &["--summary", ".", "--only-failed", "--min-wait-us", "100"],
            &["02.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "300",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["02.json", "03.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "300",
                "--sort",
                "name",
                "--top",
                "3",
            ],
            &["01.json", "02.json", "03.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "400",
                "--max-jog-wait-us",
                "600",
            ],
            &["01.json", "02.json", "03.json"],
            1,
        ),
    ];
    for (args, want, code) in cases {
        let want: Vec<String> = want.iter().map(|s| s.to_string()).collect();
        let (got, c) = json_files(args);
        assert_eq!((got.clone(), c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let text_order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((text_order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want.clone(), Some(*code)), "{args:?}: {csv}");
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = args.to_vec();
            a.extend(extra);
            let (stdout, _, c) = run(&a);
            a.extend(["--out", "m.txt"]);
            let (out_stdout, err, out_code) = run(&a);
            assert_eq!(
                (out_stdout.as_str(), err.as_str(), out_code),
                ("", "", c),
                "{a:?}"
            );
            assert_eq!(
                std::fs::read_to_string(dir.join("m.txt")).unwrap(),
                stdout,
                "{a:?}"
            );
        }
    }
    for bad in [
        &["--summary", ".", "--min-wait-us"][..],
        &["--summary", ".", "--min-wait-us", "-1"],
        &["--summary", ".", "--min-wait-us", "lots"],
        &["--summary", "01.json", "--min-wait-us", "1"],
        &["--trend", "01.json", "--min-wait-us", "1"],
        &["--diff", ".", "--min-wait-us", "1"],
        &["--can", "vcan0", "--min-wait-us", "1"],
        &["--min-wait-us", "1"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--min-wait-us needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --trend DIR --min-wait-us US keeps only reports whose worst jog wait (on the --bus selection) is at least US, after --last and --only-failed, in text, --json, --csv and --out, with --max-jog-wait-us; 0 drops only reports with no jog waits; a threshold nothing meets gives an empty trend and exit 0; a single-file --trend exits 2 with a message starting --min-wait-us needs.
#[test]
fn the_trend_min_wait_flag_keeps_reports_at_or_above_the_wait() {
    let dir =
        std::env::temp_dir().join(format!("qrcl_bench_trend_min_wait_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900, 03 700, 04 none, 05 300.
    for (name, verdict, waits) in [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    // (args, kept runs, exit code, CSV jog waits in row order)
    let cases: &[(&[&str], u64, i32, &[u64])] = &[
        (
            &["--trend", ".", "--min-wait-us", "500"],
            3,
            1,
            &[500, 100, 300, 900, 700, 200],
        ),
        (
            &["--trend", ".", "--min-wait-us", "0"],
            4,
            1,
            &[500, 100, 300, 900, 700, 200, 300, 50],
        ),
        (&["--trend", ".", "--min-wait-us", "5000"], 0, 0, &[]),
        // --bus 0: 01 500, 02 300, 03 700, 05 300.
        (
            &["--trend", ".", "--bus", "0", "--min-wait-us", "500"],
            2,
            0,
            &[500, 700],
        ),
        (
            &["--trend", ".", "--bus", "vcan1", "--min-wait-us", "150"],
            2,
            1,
            &[900, 200],
        ),
        // --last 3 keeps 03..05; 04 has no waits.
        (
            &["--trend", ".", "--last", "3", "--min-wait-us", "301"],
            1,
            0,
            &[700, 200],
        ),
        (
            &["--trend", ".", "--only-failed", "--min-wait-us", "100"],
            1,
            1,
            &[300, 900],
        ),
        (
            &[
                "--trend",
                ".",
                "--only-failed",
                "--min-wait-us",
                "100",
                "--max-jog-wait-us",
                "600",
            ],
            2,
            1,
            &[300, 900, 700, 200],
        ),
        (
            &[
                "--trend",
                ".",
                "--min-wait-us",
                "400",
                "--max-jog-wait-us",
                "600",
            ],
            3,
            1,
            &[500, 100, 300, 900, 700, 200],
        ),
    ];
    for (args, kept, code, waits) in cases {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, c) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        assert_eq!(
            (v["run_count"].as_u64(), c),
            (Some(*kept), Some(*code)),
            "{args:?}"
        );
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(*code), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let got: Vec<u64> = csv
            .lines()
            .skip(1)
            .map(|l| l.split(',').nth(3).unwrap().parse().unwrap())
            .collect();
        assert_eq!((got, cc), (waits.to_vec(), Some(*code)), "{args:?}: {csv}");
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = args.to_vec();
            a.extend(extra);
            let (stdout, _, c) = run(&a);
            a.extend(["--out", "m.txt"]);
            let (out_stdout, err, out_code) = run(&a);
            assert_eq!(
                (out_stdout.as_str(), err.as_str(), out_code),
                ("", "", c),
                "{a:?}"
            );
            assert_eq!(
                std::fs::read_to_string(dir.join("m.txt")).unwrap(),
                stdout,
                "{a:?}"
            );
        }
    }
    for bad in [
        &["--trend", "01.json", "--min-wait-us", "1"][..],
        &["--trend", "01.json", "02.json", "--min-wait-us", "1"],
        &["--trend", ".", "--min-wait-us", "-1"],
        &["--trend", ".", "--min-wait-us"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--min-wait-us needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --only-passed and --trend DIR --only-passed keep only passing reports (verdict pass and, with --max-jog-wait-us, no breach on the --bus selection), after --last and before --min-wait-us, --sort and --top, in text, --json, --csv and --out; an all-failed directory gives an empty result and exit 0; --only-passed with --only-failed exits 2 saying so; a single file, multi-file --trend, --diff, live --can, or standalone --only-passed exits 2 with a message starting --only-passed needs.
#[test]
fn the_only_passed_flag_keeps_passing_reports_in_summaries_and_trends() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_only_passed_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let failed_dir = base.join("failed");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&failed_dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 none, 05 300.
    let fixtures = [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
    ];
    for (name, verdict, waits) in fixtures {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
        std::fs::write(failed_dir.join(name), report("fail", waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let trend_runs = |args: &[&str]| -> (u64, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        (v["run_count"].as_u64().unwrap(), code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();

    let summary_cases: &[(&[&str], &[&str])] = &[
        (
            &["--summary", ".", "--only-passed"],
            &["01.json", "03.json", "04.json", "05.json"],
        ),
        // budget 600: 03 breaches (700), 02 failed.
        (
            &[
                "--summary",
                ".",
                "--only-passed",
                "--max-jog-wait-us",
                "600",
            ],
            &["01.json", "04.json", "05.json"],
        ),
        // --bus 0: 03's bus 0 wait is 700 > 600, 02 failed.
        (
            &[
                "--summary",
                ".",
                "--only-passed",
                "--max-jog-wait-us",
                "600",
                "--bus",
                "0",
            ],
            &["01.json", "04.json", "05.json"],
        ),
        // --bus vcan1: 02 failed; 03 bus 1 is 200.
        (
            &[
                "--summary",
                ".",
                "--only-passed",
                "--max-jog-wait-us",
                "600",
                "--bus",
                "vcan1",
            ],
            &["01.json", "03.json", "04.json", "05.json"],
        ),
        // --last 3 keeps 03..05.
        (
            &["--summary", ".", "--last", "3", "--only-passed"],
            &["03.json", "04.json", "05.json"],
        ),
        (
            &["--summary", ".", "--only-passed", "--min-wait-us", "400"],
            &["01.json", "03.json"],
        ),
        (
            &[
                "--summary",
                ".",
                "--only-passed",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["03.json", "01.json"],
        ),
        (
            &[
                "--summary",
                ".",
                "--only-passed",
                "--sort",
                "name",
                "--top",
                "1",
            ],
            &["01.json"],
        ),
    ];
    for (args, want) in summary_cases {
        let (got, code) = summary_files(args);
        assert_eq!((got, code), (names(want), Some(0)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (names(want), Some(0)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (names(want), Some(0)), "{args:?}: {csv}");
    }

    let trend_cases: &[(&[&str], u64)] = &[
        (&["--trend", ".", "--only-passed"], 4),
        (
            &["--trend", ".", "--only-passed", "--max-jog-wait-us", "600"],
            3,
        ),
        (
            &[
                "--trend",
                ".",
                "--only-passed",
                "--max-jog-wait-us",
                "600",
                "--bus",
                "vcan1",
            ],
            4,
        ),
        (
            &[
                "--trend",
                ".",
                "--only-passed",
                "--max-jog-wait-us",
                "600",
                "--bus",
                "0",
            ],
            3,
        ),
        (&["--trend", ".", "--last", "2", "--only-passed"], 2),
        (
            &["--trend", ".", "--only-passed", "--min-wait-us", "400"],
            2,
        ),
        (&["--trend", ".", "--only-passed", "--min-wait-us", "0"], 3),
    ];
    for (args, kept) in trend_cases {
        assert_eq!(trend_runs(args), (*kept, Some(0)), "{args:?}");
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(0), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let runs: std::collections::BTreeSet<&str> = csv
            .lines()
            .skip(1)
            .map(|l| l.split(',').next().unwrap())
            .collect();
        assert_eq!((runs.len() as u64, cc), (*kept, Some(0)), "{args:?}: {csv}");
    }

    // --out matches stdout in every format.
    for case in [
        &["--summary", ".", "--only-passed"][..],
        &[
            "--summary",
            ".",
            "--json",
            "--only-passed",
            "--sort",
            "worst-wait",
        ],
        &["--summary", ".", "--csv", "--only-passed", "--top", "2"],
        &["--trend", ".", "--only-passed"],
        &["--trend", ".", "--json", "--only-passed", "--last", "3"],
        &["--trend", ".", "--csv", "--only-passed", "--bus", "0"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "p.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("p.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }

    // An all-failed directory gives an empty result and exit 0.
    let (json, _, code) = run_in(&failed_dir, &["--summary", ".", "--json", "--only-passed"]);
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!((v["reports"].as_array().unwrap().len(), code), (0, Some(0)));
    let (csv, _, code) = run_in(&failed_dir, &["--summary", ".", "--csv", "--only-passed"]);
    assert_eq!((csv.lines().count(), code), (1, Some(0)), "{csv}");
    let (json, _, code) = run_in(&failed_dir, &["--trend", ".", "--json", "--only-passed"]);
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!((v["run_count"].as_u64(), code), (Some(0), Some(0)));
    let (csv, _, code) = run_in(&failed_dir, &["--trend", ".", "--csv", "--only-passed"]);
    assert_eq!(
        (csv, code),
        (
            "run,verdict,bus,jog_worst_wait_us,delta_us,slo\n".to_string(),
            Some(0)
        )
    );

    for both in [
        &["--summary", ".", "--only-passed", "--only-failed"][..],
        &["--trend", ".", "--only-failed", "--only-passed"],
    ] {
        let (_, err, code) = run(both);
        assert_eq!(code, Some(2), "{both:?}: {err}");
        assert!(
            err.contains("--only-passed cannot be used with --only-failed"),
            "{both:?}: {err}"
        );
    }
    for bad in [
        &["--summary", "01.json", "--only-passed"][..],
        &["--trend", "01.json", "--only-passed"],
        &["--trend", "01.json", "02.json", "--only-passed"],
        &["--diff", ".", "--only-passed"],
        &["--can", "vcan0", "--only-passed"],
        &["--only-passed"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--only-passed needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup --summary DIR --max-wait-us US and --trend DIR --max-wait-us US keep only reports whose worst jog wait (on the --bus selection) is at most US, dropping reports with no jog waits; with --min-wait-us they select the band [min, max]; both run after --last and --only-failed/--only-passed and before --sort and --top, in text, --json, --csv and --out, with --max-jog-wait-us; --min-wait-us above --max-wait-us, missing, negative or non-integer values, a single file, multi-file --trend, --diff, live --can, or standalone --max-wait-us exits 2.
#[test]
fn the_max_wait_flag_keeps_reports_at_or_below_the_wait() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_max_wait_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        let waits = if waits.is_empty() {
            String::new()
        } else {
            format!(r#","jog_worst_wait_us":[{waits}]"#)
        };
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine"{waits}}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 none, 05 300, 06 0.
    for (name, verdict, waits) in [
        ("01.json", "pass", "500,100"),
        ("02.json", "fail", "300,900"),
        ("03.json", "pass", "700,200"),
        ("04.json", "pass", ""),
        ("05.json", "pass", "300,50"),
        ("06.json", "pass", "0,0"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let summary_cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--max-wait-us", "500"],
            &["01.json", "05.json", "06.json"],
            0,
        ),
        (&["--summary", ".", "--max-wait-us", "0"], &["06.json"], 0),
        (
            &["--summary", ".", "--max-wait-us", "5000"],
            &["01.json", "02.json", "03.json", "05.json", "06.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "300",
                "--max-wait-us",
                "700",
            ],
            &["01.json", "03.json", "05.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "500",
                "--max-wait-us",
                "500",
            ],
            &["01.json"],
            0,
        ),
        // --bus 0: 01 500, 02 300, 03 700, 05 300, 06 0.
        (
            &["--summary", ".", "--bus", "0", "--max-wait-us", "300"],
            &["02.json", "05.json", "06.json"],
            1,
        ),
        // --bus vcan1: 01 100, 02 900, 03 200, 05 50, 06 0.
        (
            &["--summary", ".", "--bus", "vcan1", "--max-wait-us", "150"],
            &["01.json", "05.json", "06.json"],
            0,
        ),
        // --last 3 keeps 04..06.
        (
            &["--summary", ".", "--last", "3", "--max-wait-us", "400"],
            &["05.json", "06.json"],
            0,
        ),
        (
            &["--summary", ".", "--only-passed", "--max-wait-us", "900"],
            &["01.json", "03.json", "05.json", "06.json"],
            0,
        ),
        (
            &["--summary", ".", "--only-failed", "--max-wait-us", "900"],
            &["02.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--max-wait-us",
                "900",
                "--max-jog-wait-us",
                "600",
            ],
            &["01.json", "02.json", "03.json", "05.json", "06.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--max-wait-us",
                "900",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["02.json", "03.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--max-wait-us",
                "900",
                "--sort",
                "name",
                "--top",
                "1",
            ],
            &["01.json"],
            0,
        ),
    ];
    for (args, want, code) in summary_cases {
        let want = names(want);
        let (got, c) = summary_files(args);
        assert_eq!((got, c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want, Some(*code)), "{args:?}: {csv}");
    }

    let trend_cases: &[(&[&str], u64, i32)] = &[
        (&["--trend", ".", "--max-wait-us", "500"], 3, 0),
        (&["--trend", ".", "--max-wait-us", "0"], 1, 0),
        (
            &[
                "--trend",
                ".",
                "--min-wait-us",
                "300",
                "--max-wait-us",
                "700",
            ],
            3,
            0,
        ),
        (
            &["--trend", ".", "--bus", "0", "--max-wait-us", "300"],
            3,
            1,
        ),
        (
            &["--trend", ".", "--bus", "vcan1", "--max-wait-us", "150"],
            3,
            0,
        ),
        (
            &["--trend", ".", "--last", "3", "--max-wait-us", "400"],
            2,
            0,
        ),
        (
            &["--trend", ".", "--only-passed", "--max-wait-us", "900"],
            4,
            0,
        ),
        (
            &["--trend", ".", "--only-failed", "--max-wait-us", "900"],
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--max-wait-us",
                "900",
                "--max-jog-wait-us",
                "600",
            ],
            5,
            1,
        ),
    ];
    for (args, kept, code) in trend_cases {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, c) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        assert_eq!(
            (v["run_count"].as_u64(), c),
            (Some(*kept), Some(*code)),
            "{args:?}"
        );
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(*code), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let runs: std::collections::BTreeSet<&str> = csv
            .lines()
            .skip(1)
            .map(|l| l.split(',').next().unwrap())
            .collect();
        assert_eq!(
            (runs.len() as u64, cc),
            (*kept, Some(*code)),
            "{args:?}: {csv}"
        );
    }

    for case in [
        &["--summary", ".", "--max-wait-us", "500"][..],
        &[
            "--summary",
            ".",
            "--json",
            "--min-wait-us",
            "300",
            "--max-wait-us",
            "700",
        ],
        &[
            "--summary",
            ".",
            "--csv",
            "--max-wait-us",
            "900",
            "--sort",
            "worst-wait",
        ],
        &["--trend", ".", "--max-wait-us", "500"],
        &["--trend", ".", "--json", "--max-wait-us", "0"],
        &[
            "--trend",
            ".",
            "--csv",
            "--max-wait-us",
            "900",
            "--bus",
            "0",
        ],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "x.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("x.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }

    for band in [
        &[
            "--summary",
            ".",
            "--min-wait-us",
            "600",
            "--max-wait-us",
            "500",
        ][..],
        &[
            "--trend",
            ".",
            "--max-wait-us",
            "500",
            "--min-wait-us",
            "501",
        ],
    ] {
        let (_, err, code) = run(band);
        assert_eq!(code, Some(2), "{band:?}: {err}");
        assert!(
            err.contains("--min-wait-us cannot exceed --max-wait-us"),
            "{band:?}: {err}"
        );
    }
    for bad in [
        &["--summary", ".", "--max-wait-us"][..],
        &["--summary", ".", "--max-wait-us", "-1"],
        &["--summary", ".", "--max-wait-us", "lots"],
        &["--trend", ".", "--max-wait-us", "1.5"],
        &["--summary", "01.json", "--max-wait-us", "1"],
        &["--trend", "01.json", "--max-wait-us", "1"],
        &["--trend", "01.json", "02.json", "--max-wait-us", "1"],
        &["--diff", ".", "--max-wait-us", "1"],
        &["--can", "vcan0", "--max-wait-us", "1"],
        &["--max-wait-us", "1"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--max-wait-us needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --match SUBSTR and --trend DIR --match SUBSTR keep only report files whose basename contains SUBSTR (case-sensitive). Pipeline order: directory reports in sorted filename order, then --match, then --last N (the last N matching reports), then --only-failed/--only-passed, then --min-wait-us/--max-wait-us, then --sort, then --top; works with --bus, --json, --csv, --out and --max-jog-wait-us; no match gives an empty result and exit 0; an empty or missing value, a single file, multi-file --trend, --diff, live --can, or standalone --match exits 2 with a message starting --match needs.
#[test]
fn the_match_flag_keeps_reports_whose_filename_contains_the_substring() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_match_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 200, 05 300, 06 800 (fail).
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
        ("05-alpha.json", "pass", "300,50"),
        ("06-Alpha.json", "fail", "800,100"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let summary_cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--match", "alpha"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        // case-sensitive: "Alpha" matches only 06.
        (
            &["--summary", ".", "--match", "Alpha"],
            &["06-Alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--match", "beta"],
            &["02-beta.json", "04-beta.json"],
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], &[], 0),
        // --match before --last: matching are 01, 03, 05; the last 2 are 03 and 05.
        (
            &["--summary", ".", "--match", "alpha", "--last", "2"],
            &["03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--match", "a", "--only-failed"],
            &["02-beta.json", "06-Alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--only-passed"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-wait-us", "400"],
            &["01-alpha.json", "03-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--max-wait-us", "500"],
            &["01-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "beta",
                "--bus",
                "0",
                "--max-wait-us",
                "250",
            ],
            &["04-beta.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["03-alpha.json", "01-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--match", "a", "--max-jog-wait-us", "600"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
                "06-Alpha.json",
            ],
            1,
        ),
    ];
    for (args, want, code) in summary_cases {
        let want = names(want);
        let (got, c) = summary_files(args);
        assert_eq!((got, c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want, Some(*code)), "{args:?}: {csv}");
    }

    let trend_cases: &[(&[&str], u64, i32)] = &[
        (&["--trend", ".", "--match", "alpha"], 3, 0),
        (&["--trend", ".", "--match", "Alpha"], 1, 1),
        (&["--trend", ".", "--match", "beta"], 2, 1),
        (&["--trend", ".", "--match", "nomatch"], 0, 0),
        (&["--trend", ".", "--match", "alpha", "--last", "2"], 2, 0),
        (&["--trend", ".", "--match", "a", "--only-failed"], 2, 1),
        (&["--trend", ".", "--match", "alpha", "--only-passed"], 3, 0),
        (
            &["--trend", ".", "--match", "alpha", "--min-wait-us", "400"],
            2,
            0,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--max-wait-us", "500"],
            2,
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "beta",
                "--bus",
                "vcan1",
                "--min-wait-us",
                "100",
            ],
            1,
            1,
        ),
        (
            &["--trend", ".", "--match", "a", "--max-jog-wait-us", "600"],
            6,
            1,
        ),
    ];
    for (args, kept, code) in trend_cases {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, c) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        assert_eq!(
            (v["run_count"].as_u64(), c),
            (Some(*kept), Some(*code)),
            "{args:?}"
        );
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(*code), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (_, _, cc) = run(&csv_args);
        assert_eq!(cc, Some(*code), "{args:?}");
    }
    // --trend --match alpha --last 2 keeps 03 and 05 (worst 700 and 300), not 01.
    let (csv, _, _) = run(&["--trend", ".", "--csv", "--match", "alpha", "--last", "2"]);
    let waits: Vec<&str> = csv
        .lines()
        .skip(1)
        .map(|l| l.split(',').nth(3).unwrap())
        .collect();
    assert_eq!(waits, ["700", "200", "300", "50"], "{csv}");

    for case in [
        &["--summary", ".", "--match", "alpha"][..],
        &["--summary", ".", "--json", "--match", "nomatch"],
        &[
            "--summary",
            ".",
            "--csv",
            "--match",
            "alpha",
            "--sort",
            "worst-wait",
        ],
        &["--trend", ".", "--match", "beta"],
        &["--trend", ".", "--json", "--match", "nomatch"],
        &["--trend", ".", "--csv", "--match", "alpha", "--last", "1"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "x.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("x.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }
    let (json, _, code) = run(&["--summary", ".", "--json", "--match", "nomatch"]);
    let v: serde_json::Value = serde_json::from_str(&json).unwrap();
    assert_eq!((v["reports"].as_array().unwrap().len(), code), (0, Some(0)));

    for bad in [
        &["--summary", ".", "--match", ""][..],
        &["--summary", ".", "--match"],
        &["--trend", ".", "--match", ""],
        &["--trend", ".", "--match"],
        &["--summary", "01-alpha.json", "--match", "alpha"],
        &["--trend", "01-alpha.json", "--match", "alpha"],
        &["--trend", "01-alpha.json", "02-beta.json", "--match", "a"],
        &["--diff", ".", "--match", "alpha"],
        &["--can", "vcan0", "--match", "alpha"],
        &["--match", "alpha"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--match needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --exclude SUBSTR and --trend DIR --exclude SUBSTR drop report files whose basename contains SUBSTR (case-sensitive). Pipeline order: directory reports in sorted filename order, then --match and --exclude, then --last N (the last N surviving reports), then --only-failed/--only-passed, then --min-wait-us/--max-wait-us, then --sort, then --top; works with --bus, --json, --csv, --out and --max-jog-wait-us; excluding everything gives an empty result and exit 0; an empty or missing value, a single file, multi-file --trend, --diff, live --can, or standalone --exclude exits 2 with a message starting --exclude needs.
#[test]
fn the_exclude_flag_drops_reports_whose_filename_contains_the_substring() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_exclude_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 200, 05 300, 06 800 (fail).
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
        ("05-alpha.json", "pass", "300,50"),
        ("06-Alpha.json", "fail", "800,100"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let summary_cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--exclude", "alpha"],
            &["02-beta.json", "04-beta.json", "06-Alpha.json"],
            1,
        ),
        // case-sensitive: "Alpha" drops only 06.
        (
            &["--summary", ".", "--exclude", "Alpha"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            1,
        ),
        (&["--summary", ".", "--exclude", ".json"], &[], 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "beta"],
            &[
                "01-alpha.json",
                "03-alpha.json",
                "05-alpha.json",
                "06-Alpha.json",
            ],
            1,
        ),
        // --exclude before --last: survivors are 01, 03, 05, 06; the last 2 are 05 and 06.
        (
            &["--summary", ".", "--exclude", "beta", "--last", "2"],
            &["05-alpha.json", "06-Alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--exclude", "beta", "--only-failed"],
            &["06-Alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--exclude", "beta", "--only-passed"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "beta",
                "--min-wait-us",
                "400",
            ],
            &["01-alpha.json", "03-alpha.json", "06-Alpha.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "beta",
                "--max-wait-us",
                "500",
            ],
            &["01-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "alpha",
                "--bus",
                "vcan1",
                "--max-wait-us",
                "150",
            ],
            &["04-beta.json", "06-Alpha.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "beta",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["06-Alpha.json", "03-alpha.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "beta",
                "--max-jog-wait-us",
                "600",
            ],
            &[
                "01-alpha.json",
                "03-alpha.json",
                "05-alpha.json",
                "06-Alpha.json",
            ],
            1,
        ),
    ];
    for (args, want, code) in summary_cases {
        let want = names(want);
        let (got, c) = summary_files(args);
        assert_eq!((got, c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want, Some(*code)), "{args:?}: {csv}");
    }

    let trend_cases: &[(&[&str], u64, i32)] = &[
        (&["--trend", ".", "--exclude", "alpha"], 3, 1),
        (&["--trend", ".", "--exclude", "Alpha"], 5, 1),
        (&["--trend", ".", "--exclude", ".json"], 0, 0),
        (&["--trend", ".", "--match", "a", "--exclude", "beta"], 4, 1),
        (&["--trend", ".", "--exclude", "beta", "--last", "2"], 2, 1),
        (
            &["--trend", ".", "--exclude", "beta", "--only-failed"],
            1,
            1,
        ),
        (
            &["--trend", ".", "--exclude", "beta", "--only-passed"],
            3,
            0,
        ),
        (
            &["--trend", ".", "--exclude", "beta", "--min-wait-us", "400"],
            3,
            1,
        ),
        (
            &["--trend", ".", "--exclude", "beta", "--max-wait-us", "500"],
            2,
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "alpha",
                "--bus",
                "0",
                "--min-wait-us",
                "250",
            ],
            2,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "beta",
                "--max-jog-wait-us",
                "600",
            ],
            4,
            1,
        ),
    ];
    for (args, kept, code) in trend_cases {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, c) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        assert_eq!(
            (v["run_count"].as_u64(), c),
            (Some(*kept), Some(*code)),
            "{args:?}"
        );
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(*code), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (_, _, cc) = run(&csv_args);
        assert_eq!(cc, Some(*code), "{args:?}");
    }
    // --trend --exclude beta --last 2 keeps 05 and 06 (worst 300 and 800).
    let (csv, _, _) = run(&["--trend", ".", "--csv", "--exclude", "beta", "--last", "2"]);
    let waits: Vec<&str> = csv
        .lines()
        .skip(1)
        .map(|l| l.split(',').nth(3).unwrap())
        .collect();
    assert_eq!(waits, ["300", "50", "800", "100"], "{csv}");

    for case in [
        &["--summary", ".", "--exclude", "alpha"][..],
        &["--summary", ".", "--json", "--exclude", ".json"],
        &[
            "--summary",
            ".",
            "--csv",
            "--exclude",
            "beta",
            "--sort",
            "worst-wait",
        ],
        &["--trend", ".", "--exclude", "beta"],
        &["--trend", ".", "--json", "--exclude", ".json"],
        &["--trend", ".", "--csv", "--match", "a", "--exclude", "beta"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "x.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("x.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }

    for bad in [
        &["--summary", ".", "--exclude", ""][..],
        &["--summary", ".", "--exclude"],
        &["--trend", ".", "--exclude", ""],
        &["--trend", ".", "--exclude"],
        &["--summary", "01-alpha.json", "--exclude", "alpha"],
        &["--trend", "01-alpha.json", "--exclude", "alpha"],
        &["--trend", "01-alpha.json", "02-beta.json", "--exclude", "a"],
        &["--diff", ".", "--exclude", "alpha"],
        &["--can", "vcan0", "--exclude", "alpha"],
        &["--exclude", "alpha"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--exclude needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --first N and --trend DIR --first N keep only the first N reports in sorted filename order, after --match and --exclude and before --only-failed/--only-passed, --min-wait-us/--max-wait-us, --sort and --top; works with --bus, --json, --csv, --out and --max-jog-wait-us; N above the report count keeps every surviving report; --first with --last exits 2 saying so; missing, zero, negative or non-integer N, a single file, multi-file --trend, --diff, live --can, or standalone --first exits 2 with a message starting --first needs.
#[test]
fn the_first_flag_keeps_the_first_reports_after_match_and_exclude() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_first_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 200, 05 300, 06 800 (fail).
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
        ("05-alpha.json", "pass", "300,50"),
        ("06-Alpha.json", "fail", "800,100"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let summary_cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--first", "2"],
            &["01-alpha.json", "02-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "50"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
                "06-Alpha.json",
            ],
            1,
        ),
        // --match alpha leaves 01, 03, 05; the first 2 are 01 and 03.
        (
            &["--summary", ".", "--match", "alpha", "--first", "2"],
            &["01-alpha.json", "03-alpha.json"],
            0,
        ),
        // --exclude alpha leaves 02, 04, 06.
        (
            &["--summary", ".", "--exclude", "alpha", "--first", "2"],
            &["02-beta.json", "04-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "4", "--only-failed"],
            &["02-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "3", "--only-passed"],
            &["01-alpha.json", "03-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--first", "4", "--min-wait-us", "400"],
            &["01-alpha.json", "02-beta.json", "03-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "4", "--max-wait-us", "500"],
            &["01-alpha.json", "04-beta.json"],
            0,
        ),
        (
            &["--summary", ".", "--first", "3", "--bus", "0"],
            &["01-alpha.json", "02-beta.json", "03-alpha.json"],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--first",
                "4",
                "--sort",
                "worst-wait",
                "--top",
                "2",
            ],
            &["02-beta.json", "03-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "3", "--max-jog-wait-us", "600"],
            &["01-alpha.json", "02-beta.json", "03-alpha.json"],
            1,
        ),
    ];
    for (args, want, code) in summary_cases {
        let want = names(want);
        let (got, c) = summary_files(args);
        assert_eq!((got, c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want, Some(*code)), "{args:?}: {csv}");
    }

    let trend_cases: &[(&[&str], u64, i32)] = &[
        (&["--trend", ".", "--first", "2"], 2, 1),
        (&["--trend", ".", "--first", "50"], 6, 1),
        (&["--trend", ".", "--match", "alpha", "--first", "2"], 2, 0),
        (
            &["--trend", ".", "--exclude", "alpha", "--first", "2"],
            2,
            1,
        ),
        (&["--trend", ".", "--first", "4", "--only-failed"], 1, 1),
        (&["--trend", ".", "--first", "3", "--only-passed"], 2, 0),
        (
            &["--trend", ".", "--first", "4", "--min-wait-us", "400"],
            3,
            1,
        ),
        (
            &["--trend", ".", "--first", "4", "--max-wait-us", "500"],
            2,
            0,
        ),
        (&["--trend", ".", "--first", "3", "--bus", "vcan1"], 3, 1),
        (
            &["--trend", ".", "--first", "3", "--max-jog-wait-us", "600"],
            3,
            1,
        ),
    ];
    for (args, kept, code) in trend_cases {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, c) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        assert_eq!(
            (v["run_count"].as_u64(), c),
            (Some(*kept), Some(*code)),
            "{args:?}"
        );
        let (text, _, tc) = run(args);
        assert_eq!(tc, Some(*code), "{args:?}");
        assert!(
            text.contains(&format!("bench bring-up trend: {kept} runs")),
            "{args:?}: {text}"
        );
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (_, _, cc) = run(&csv_args);
        assert_eq!(cc, Some(*code), "{args:?}");
    }
    // --trend --match alpha --first 2 keeps 01 and 03 (worst 500 and 700), not 05.
    let (csv, _, _) = run(&["--trend", ".", "--csv", "--match", "alpha", "--first", "2"]);
    let waits: Vec<&str> = csv
        .lines()
        .skip(1)
        .map(|l| l.split(',').nth(3).unwrap())
        .collect();
    assert_eq!(waits, ["500", "100", "700", "200"], "{csv}");

    for case in [
        &["--summary", ".", "--first", "2"][..],
        &[
            "--summary",
            ".",
            "--json",
            "--first",
            "3",
            "--sort",
            "worst-wait",
        ],
        &["--summary", ".", "--csv", "--first", "4", "--top", "2"],
        &["--trend", ".", "--first", "2"],
        &["--trend", ".", "--json", "--first", "50"],
        &[
            "--trend",
            ".",
            "--csv",
            "--exclude",
            "alpha",
            "--first",
            "1",
        ],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "x.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("x.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }

    for both in [
        &["--summary", ".", "--first", "2", "--last", "2"][..],
        &["--trend", ".", "--last", "1", "--first", "1"],
    ] {
        let (_, err, code) = run(both);
        assert_eq!(code, Some(2), "{both:?}: {err}");
        assert!(
            err.contains("--first cannot be used with --last"),
            "{both:?}: {err}"
        );
    }
    for bad in [
        &["--summary", ".", "--first"][..],
        &["--summary", ".", "--first", "0"],
        &["--summary", ".", "--first", "-1"],
        &["--summary", ".", "--first", "two"],
        &["--trend", ".", "--first", "1.5"],
        &["--summary", "01-alpha.json", "--first", "1"],
        &["--trend", "01-alpha.json", "--first", "1"],
        &["--trend", "01-alpha.json", "02-beta.json", "--first", "1"],
        &["--diff", ".", "--first", "1"],
        &["--can", "vcan0", "--first", "1"],
        &["--first", "1"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--first needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --reverse reverses the displayed report order after --sort and before --top, so --sort worst-wait --reverse --top N selects the N lowest-wait reports and plain --reverse lists newest first; --trend DIR --reverse keeps trend aggregates, deltas and exit codes chronological and only lists CSV rows newest run first, each run's bus rows kept together; works with --match, --exclude, --first/--last, --only-failed/--only-passed, --min-wait-us/--max-wait-us, --bus, --json, --csv, --out and --max-jog-wait-us; a single file, multi-file --trend, --diff, live --can, or standalone --reverse exits 2 with a message starting --reverse needs.
#[test]
fn the_reverse_flag_reverses_summary_order_and_trend_csv_rows() {
    let dir = std::env::temp_dir().join(format!("qrcl_bench_reverse_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // worst waits: 01 500, 02 900 (fail), 03 700, 04 200, 05 300, 06 800 (fail).
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
        ("05-alpha.json", "pass", "300,50"),
        ("06-Alpha.json", "fail", "800,100"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let summary_files = |args: &[&str]| -> (Vec<String>, Option<i32>) {
        let mut a = args.to_vec();
        a.push("--json");
        let (json, err, code) = run(&a);
        let v: serde_json::Value =
            serde_json::from_str(&json).unwrap_or_else(|e| panic!("{e}: {json} {err}"));
        let names = v["reports"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| {
                r["file"]
                    .as_str()
                    .unwrap()
                    .trim_start_matches("./")
                    .to_string()
            })
            .collect();
        (names, code)
    };
    let names = |want: &[&str]| want.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let summary_cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", ".", "--reverse"],
            &[
                "06-Alpha.json",
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        // worst-wait order: 02 900, 06 800, 03 700, 01 500, 05 300, 04 200.
        (
            &["--summary", ".", "--sort", "worst-wait", "--reverse"],
            &[
                "04-beta.json",
                "05-alpha.json",
                "01-alpha.json",
                "03-alpha.json",
                "06-Alpha.json",
                "02-beta.json",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            &["04-beta.json", "05-alpha.json"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "name",
                "--reverse",
                "--top",
                "1",
            ],
            &["06-Alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--reverse"],
            &["05-alpha.json", "03-alpha.json", "01-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--exclude", "alpha", "--reverse"],
            &["06-Alpha.json", "04-beta.json", "02-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "3", "--reverse"],
            &["03-alpha.json", "02-beta.json", "01-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--last", "3", "--reverse"],
            &["06-Alpha.json", "05-alpha.json", "04-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--only-failed", "--reverse"],
            &["06-Alpha.json", "02-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--only-passed", "--reverse"],
            &[
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "01-alpha.json",
            ],
            0,
        ),
        (
            &["--summary", ".", "--min-wait-us", "400", "--reverse"],
            &[
                "06-Alpha.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (
            &["--summary", ".", "--max-wait-us", "500", "--reverse"],
            &["05-alpha.json", "04-beta.json", "01-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--bus", "0", "--reverse"],
            &[
                "06-Alpha.json",
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (
            &["--summary", ".", "--reverse", "--max-jog-wait-us", "600"],
            &[
                "06-Alpha.json",
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (
            &["--summary", ".", "--match", "nomatch", "--reverse"],
            &[],
            0,
        ),
    ];
    for (args, want, code) in summary_cases {
        let want = names(want);
        let (got, c) = summary_files(args);
        assert_eq!((got, c), (want.clone(), Some(*code)), "{args:?}");
        let (text, _, tc) = run(args);
        let order: Vec<String> = text
            .lines()
            .filter_map(|l| l.strip_prefix("== ./"))
            .map(str::to_string)
            .collect();
        assert_eq!((order, tc), (want.clone(), Some(*code)), "{args:?}");
        let mut csv_args = args.to_vec();
        csv_args.push("--csv");
        let (csv, _, cc) = run(&csv_args);
        let mut rows: Vec<String> = Vec::new();
        for r in csv.lines().skip(1) {
            let f = r
                .split(',')
                .next()
                .unwrap()
                .trim_start_matches("./")
                .to_string();
            if rows.last() != Some(&f) {
                rows.push(f);
            }
        }
        assert_eq!((rows, cc), (want, Some(*code)), "{args:?}: {csv}");
    }

    // Trend: text and JSON are aggregates, so --reverse leaves them unchanged; CSV lists runs newest first.
    for case in [
        &["--trend", "."][..],
        &["--trend", ".", "--match", "alpha"],
        &["--trend", ".", "--exclude", "alpha"],
        &["--trend", ".", "--first", "3"],
        &["--trend", ".", "--last", "3"],
        &["--trend", ".", "--only-failed"],
        &["--trend", ".", "--only-passed"],
        &["--trend", ".", "--min-wait-us", "400"],
        &["--trend", ".", "--max-wait-us", "500"],
        &["--trend", ".", "--bus", "0"],
        &["--trend", ".", "--max-jog-wait-us", "600"],
        &["--trend", ".", "--match", "nomatch"],
    ] {
        let mut rev = case.to_vec();
        rev.push("--reverse");
        for extra in [&[][..], &["--json"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let plain = run(&a);
            a.push("--reverse");
            assert_eq!(run(&a), plain, "{a:?}");
        }
        let mut a = case.to_vec();
        a.push("--csv");
        let (csv, _, code) = run(&a);
        a.push("--reverse");
        let (rcsv, _, rcode) = run(&a);
        assert_eq!(rcode, code, "{a:?}");
        let mut groups: Vec<Vec<&str>> = Vec::new();
        for line in csv.lines().skip(1) {
            match groups.last_mut() {
                Some(g) if g[0].split(',').next() == line.split(',').next() => g.push(line),
                _ => groups.push(vec![line]),
            }
        }
        let mut want = String::from("run,verdict,bus,jog_worst_wait_us,delta_us,slo\n");
        for g in groups.iter().rev() {
            for l in g {
                want += l;
                want.push('\n');
            }
        }
        assert_eq!(rcsv, want, "{a:?}");
    }
    let (csv, _, _) = run(&["--trend", ".", "--csv", "--reverse"]);
    let runs: Vec<&str> = csv
        .lines()
        .skip(1)
        .map(|l| l.split(',').next().unwrap())
        .collect();
    assert_eq!(
        runs,
        ["6", "6", "5", "5", "4", "4", "3", "3", "2", "2", "1", "1"],
        "{csv}"
    );
    // Deltas stay chronological: run 2 bus 0 is 300 - 500 = -200 even when listed after run 3.
    assert!(csv.contains("\n2,fail,0,300,-200,"), "{csv}");

    for case in [
        &["--summary", ".", "--reverse"][..],
        &[
            "--summary",
            ".",
            "--json",
            "--sort",
            "worst-wait",
            "--reverse",
            "--top",
            "2",
        ],
        &["--summary", ".", "--csv", "--reverse"],
        &["--trend", ".", "--reverse"],
        &["--trend", ".", "--json", "--reverse"],
        &["--trend", ".", "--csv", "--reverse", "--bus", "0"],
    ] {
        let (stdout, _, code) = run(case);
        let mut with_out = case.to_vec();
        with_out.extend(["--out", "x.txt"]);
        let (out_stdout, err, out_code) = run(&with_out);
        assert_eq!(
            (out_stdout.as_str(), err.as_str(), out_code),
            ("", "", code),
            "{case:?}"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("x.txt")).unwrap(),
            stdout,
            "{case:?}"
        );
    }

    for bad in [
        &["--summary", "01-alpha.json", "--reverse"][..],
        &["--trend", "01-alpha.json", "--reverse"],
        &["--trend", "01-alpha.json", "02-beta.json", "--reverse"],
        &["--diff", ".", "--reverse"],
        &["--can", "vcan0", "--reverse"],
        &["--reverse"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--reverse needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// bench_bringup --summary DIR --fail-on-empty and --trend DIR --fail-on-empty exit 1 when no report survives filtering (--match, --exclude, --only-failed, --only-passed, --min-wait-us, --max-wait-us) or the directory holds no reports, while still producing the normal empty text, JSON, CSV and --out output; with survivors the normal exit code is unchanged (0 on pass, 1 on failure or --max-jog-wait-us breach); a single file, multi-file --trend, --diff, live --can, or standalone --fail-on-empty exits 2 with a message starting --fail-on-empty needs.
#[test]
fn the_fail_on_empty_flag_exits_one_when_no_report_survives() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_fail_on_empty_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // Empty results: same output as without the flag, but exit 1 instead of 0.
    let empty_cases: &[&[&str]] = &[
        &["--summary", ".", "--match", "nomatch"],
        &["--summary", ".", "--exclude", ".json"],
        &["--summary", ".", "--only-failed", "--max-wait-us", "1"],
        &["--summary", ".", "--only-passed", "--min-wait-us", "5000"],
        &["--summary", ".", "--min-wait-us", "5000"],
        &["--summary", ".", "--max-wait-us", "1"],
        &["--trend", ".", "--match", "nomatch"],
        &["--trend", ".", "--exclude", ".json"],
        &["--trend", ".", "--only-failed", "--max-wait-us", "1"],
        &["--trend", ".", "--only-passed", "--min-wait-us", "5000"],
        &["--trend", ".", "--min-wait-us", "5000"],
        &["--trend", ".", "--max-wait-us", "1"],
    ];
    for case in empty_cases {
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let (plain, _, code) = run(&a);
            a.push("--fail-on-empty");
            let (foe, err, foe_code) = run(&a);
            assert_eq!(
                (foe, err.as_str(), foe_code),
                (plain.clone(), "", Some(1)),
                "{a:?} (was {code:?})"
            );
            a.extend(["--out", "x.txt"]);
            let (out_stdout, err, out_code) = run(&a);
            assert_eq!(
                (out_stdout.as_str(), err.as_str(), out_code),
                ("", "", Some(1)),
                "{a:?}"
            );
            assert_eq!(
                std::fs::read_to_string(dir.join("x.txt")).unwrap(),
                plain,
                "{a:?}"
            );
        }
    }
    // A directory holding no reports exits 2 normally; with --fail-on-empty it prints the empty result and exits 1.
    for case in [
        &["--summary", "."][..],
        &["--summary", ".", "--json"],
        &["--summary", ".", "--csv"],
        &["--trend", "."],
        &["--trend", ".", "--json"],
        &["--trend", ".", "--csv"],
    ] {
        let (_, _, code) = run_in(&empty, case);
        assert_eq!(code, Some(2), "{case:?}");
        let mut a = case.to_vec();
        a.push("--fail-on-empty");
        let (stdout, err, code) = run_in(&empty, &a);
        assert_eq!((err.as_str(), code), ("", Some(1)), "{a:?}");
        let _ = stdout;
    }

    // Survivors: exit code unchanged.
    for (case, code) in [
        (&["--summary", ".", "--match", "alpha"][..], 0),
        (&["--summary", "."], 1),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (&["--summary", ".", "--only-failed"], 1),
        (&["--trend", ".", "--match", "alpha"], 0),
        (&["--trend", "."], 1),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--first",
                "1",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "1",
                "--bus",
                "0",
            ],
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "beta",
                "--last",
                "2",
                "--only-passed",
            ],
            0,
        ),
    ] {
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let plain = run(&a);
            assert_eq!(plain.2, Some(code), "{a:?}");
            a.push("--fail-on-empty");
            assert_eq!(run(&a), plain, "{a:?}");
        }
    }

    for bad in [
        &["--summary", "01-alpha.json", "--fail-on-empty"][..],
        &["--trend", "01-alpha.json", "--fail-on-empty"],
        &[
            "--trend",
            "01-alpha.json",
            "02-beta.json",
            "--fail-on-empty",
        ],
        &["--diff", ".", "--fail-on-empty"],
        &["--can", "vcan0", "--fail-on-empty"],
        &["--fail-on-empty"],
    ] {
        let (_, err, code) = run(bad);
        assert_eq!(code, Some(2), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--fail-on-empty needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup --summary DIR --quiet and --trend DIR --quiet print nothing to stdout in text, --json and --csv while keeping the exit code of the same run without --quiet (0 on pass, 1 on failure, --max-jog-wait-us breach, or --fail-on-empty with no survivors); --quiet --out PATH writes the normal report byte-for-byte and keeps stdout empty; it composes with --match, --exclude, --first, --last, --only-failed, --only-passed, --min-wait-us, --max-wait-us, --bus, --sort, --reverse and --top; stderr errors are unchanged; a single file, multi-file --trend, --diff, live --can, or standalone --quiet exits 2 with a message starting --quiet needs.
#[test]
fn the_quiet_flag_silences_stdout_and_keeps_exit_codes() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_quiet_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    let cases: &[(&[&str], i32)] = &[
        (&["--summary", ".", "--match", "alpha"], 0),
        (&["--summary", "."], 1),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            1,
        ),
        (&["--trend", ".", "--match", "alpha"], 0),
        (&["--trend", "."], 1),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            1,
        ),
        (&["--summary", ".", "--match", "a", "--exclude", "beta"], 0),
        (&["--summary", ".", "--first", "1"], 0),
        (&["--summary", ".", "--last", "2", "--only-failed"], 0),
        (
            &["--summary", ".", "--only-passed", "--min-wait-us", "300"],
            0,
        ),
        (&["--summary", ".", "--max-wait-us", "250", "--bus", "0"], 0),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "alpha",
                "--first",
                "1",
                "--bus",
                "vcan1",
            ],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--last",
                "3",
                "--only-passed",
                "--max-wait-us",
                "600",
            ],
            0,
        ),
        (
            &["--trend", ".", "--min-wait-us", "100", "--only-failed"],
            1,
        ),
    ];
    for (case, code) in cases {
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let (plain, plain_err, plain_code) = run(&a);
            assert_eq!(plain_code, Some(*code), "{a:?}");
            let mut q = a.clone();
            q.push("--quiet");
            let (qout, qerr, qcode) = run(&q);
            assert_eq!(
                (qout.len(), qerr, qcode),
                (0, plain_err.clone(), Some(*code)),
                "{q:?}"
            );
            q.extend(["--out", "q.txt"]);
            let (qout, qerr, qcode) = run(&q);
            assert_eq!(
                (qout.len(), qerr, qcode),
                (0, plain_err, Some(*code)),
                "{q:?}"
            );
            assert_eq!(std::fs::read(dir.join("q.txt")).unwrap(), plain, "{q:?}");
        }
    }
    // --fail-on-empty on a directory holding no reports: quiet still exits 1 and prints nothing.
    for case in [
        &["--summary", ".", "--fail-on-empty"][..],
        &["--trend", ".", "--fail-on-empty"],
    ] {
        let mut q = case.to_vec();
        q.push("--quiet");
        let (qout, _, qcode) = run_in(&empty, &q);
        assert_eq!((qout.len(), qcode), (0, Some(1)), "{q:?}");
    }

    for bad in [
        &["--summary", "01-alpha.json", "--quiet"][..],
        &["--trend", "01-alpha.json", "--quiet"],
        &["--trend", "01-alpha.json", "02-beta.json", "--quiet"],
        &["--diff", ".", "--quiet"],
        &["--can", "vcan0", "--quiet"],
        &["--quiet"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--quiet needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_min_reports_flag_exits_one_when_fewer_than_n_reports_survive() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_min_reports_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, N, exit code without --min-reports, exit code with it)
    let cases: &[(&[&str], &str, i32, i32)] = &[
        (&["--summary", "."], "4", 1, 1),
        (&["--summary", "."], "5", 1, 1),
        (&["--summary", ".", "--match", "alpha"], "2", 0, 0),
        (&["--summary", ".", "--match", "alpha"], "3", 0, 1),
        (
            &["--summary", ".", "--match", "alpha", "--exclude", "03"],
            "1",
            0,
            0,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--exclude", "03"],
            "2",
            0,
            1,
        ),
        (&["--summary", ".", "--first", "1"], "1", 0, 0),
        (&["--summary", ".", "--first", "1"], "2", 0, 1),
        (&["--summary", ".", "--last", "2"], "3", 0, 1),
        (&["--summary", ".", "--only-failed"], "1", 1, 1),
        (&["--summary", ".", "--only-failed"], "2", 1, 1),
        (&["--summary", ".", "--only-passed"], "3", 0, 0),
        (&["--summary", ".", "--only-passed"], "4", 0, 1),
        (&["--summary", ".", "--min-wait-us", "300"], "3", 1, 1),
        (&["--summary", ".", "--min-wait-us", "300"], "4", 1, 1),
        (&["--summary", ".", "--max-wait-us", "500"], "2", 0, 0),
        (
            &["--summary", ".", "--max-wait-us", "250", "--bus", "0"],
            "1",
            0,
            0,
        ),
        (
            &["--summary", ".", "--max-wait-us", "250", "--bus", "0"],
            "2",
            0,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            "2",
            0,
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            "3",
            0,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "2",
            1,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "3",
            1,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "800",
            ],
            "3",
            0,
            1,
        ),
        (&["--trend", "."], "4", 1, 1),
        (&["--trend", "."], "5", 1, 1),
        (&["--trend", ".", "--match", "alpha"], "2", 0, 0),
        (&["--trend", ".", "--match", "alpha"], "3", 0, 1),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "alpha",
                "--first",
                "1",
                "--bus",
                "vcan1",
            ],
            "1",
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "alpha",
                "--first",
                "1",
                "--bus",
                "vcan1",
            ],
            "2",
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--last",
                "3",
                "--only-passed",
                "--max-wait-us",
                "600",
            ],
            "1",
            0,
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--last",
                "3",
                "--only-passed",
                "--max-wait-us",
                "600",
            ],
            "3",
            0,
            1,
        ),
        (
            &["--trend", ".", "--min-wait-us", "100", "--only-failed"],
            "1",
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "800",
            ],
            "3",
            0,
            1,
        ),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            "1",
            1,
            1,
        ),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            "1",
            1,
            1,
        ),
    ];
    for (case, n, plain_expect, min_expect) in cases {
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let (plain, plain_err, plain_code) = run(&a);
            assert_eq!(plain_code, Some(*plain_expect), "{a:?}");
            let mut m = a.clone();
            m.extend(["--min-reports", n]);
            let (mout, merr, mcode) = run(&m);
            assert_eq!(
                (mout, merr, mcode),
                (plain.clone(), plain_err.clone(), Some(*min_expect)),
                "{m:?}"
            );
            // --quiet silences stdout but keeps the --min-reports exit code; --out still gets the normal report.
            let mut q = m.clone();
            q.push("--quiet");
            let (qout, qerr, qcode) = run(&q);
            assert_eq!(
                (qout.len(), qerr, qcode),
                (0, plain_err.clone(), Some(*min_expect)),
                "{q:?}"
            );
            m.extend(["--quiet", "--out", "m.txt"]);
            let (qout, _, qcode) = run(&m);
            assert_eq!((qout.len(), qcode), (0, Some(*min_expect)), "{m:?}");
            assert_eq!(std::fs::read(dir.join("m.txt")).unwrap(), plain, "{m:?}");
            let mut o = a.clone();
            o.extend(["--min-reports", n, "--out", "m.txt"]);
            let (oout, _, ocode) = run(&o);
            assert_eq!((oout.len(), ocode), (0, Some(*min_expect)), "{o:?}");
            assert_eq!(std::fs::read(dir.join("m.txt")).unwrap(), plain, "{o:?}");
        }
    }

    // A directory holding no reports prints the empty result and exits 1, like --fail-on-empty.
    for case in [&["--summary", "."][..], &["--trend", "."]] {
        for extra in [&[][..], &["--json"], &["--csv"]] {
            let mut a = case.to_vec();
            a.extend(extra);
            let mut f = a.clone();
            f.push("--fail-on-empty");
            let empty_out = run_in(&empty, &f);
            assert_eq!(empty_out.2, Some(1), "{f:?}");
            a.extend(["--min-reports", "1"]);
            assert_eq!(run_in(&empty, &a), empty_out, "{a:?}");
        }
    }

    for (bad, msg) in [
        (
            &["--summary", ".", "--min-reports", "0"][..],
            "--min-reports needs",
        ),
        (
            &["--summary", ".", "--min-reports", "-1"],
            "--min-reports needs",
        ),
        (
            &["--summary", ".", "--min-reports", "two"],
            "--min-reports needs",
        ),
        (&["--summary", ".", "--min-reports"], "--min-reports needs"),
        (
            &["--summary", ".", "--min-reports", "--json"],
            "--min-reports needs",
        ),
        (
            &["--trend", ".", "--min-reports", "1.5"],
            "--min-reports needs",
        ),
        (
            &["--summary", "01-alpha.json", "--min-reports", "1"],
            "--min-reports needs",
        ),
        (
            &["--trend", "01-alpha.json", "--min-reports", "1"],
            "--min-reports needs",
        ),
        (
            &[
                "--trend",
                "01-alpha.json",
                "02-beta.json",
                "--min-reports",
                "1",
            ],
            "--min-reports needs",
        ),
        (
            &[
                "--diff",
                "01-alpha.json",
                "02-beta.json",
                "--min-reports",
                "1",
            ],
            "--min-reports needs",
        ),
        (
            &["--can", "vcan0", "--min-reports", "1"],
            "--min-reports needs",
        ),
        (&["--min-reports", "1"], "--min-reports needs"),
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ").starts_with(msg),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_no_header_flag_drops_only_the_csv_header_line() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_no_header_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "pass", "200,50"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);
    let strip = |csv: &[u8]| match csv.iter().position(|b| *b == b'\n') {
        Some(i) => csv[i + 1..].to_vec(),
        None => Vec::new(),
    };

    let cases: &[(&[&str], i32)] = &[
        (&["--summary", ".", "--csv", "--match", "alpha"], 0),
        (&["--summary", ".", "--csv"], 1),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (&["--summary", ".", "--csv", "--match", "nomatch"], 0),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--match",
                "nomatch",
                "--fail-on-empty",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--match",
                "alpha",
                "--min-reports",
                "3",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--match",
                "a",
                "--exclude",
                "beta",
            ],
            0,
        ),
        (&["--summary", ".", "--csv", "--first", "1"], 0),
        (
            &["--summary", ".", "--csv", "--last", "2", "--only-failed"],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--only-passed",
                "--min-wait-us",
                "300",
            ],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--max-wait-us",
                "250",
                "--bus",
                "0",
            ],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--csv",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            0,
        ),
        (&["--trend", ".", "--csv", "--match", "alpha"], 0),
        (&["--trend", ".", "--csv"], 1),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--match",
                "nomatch",
                "--fail-on-empty",
            ],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--match",
                "alpha",
                "--min-reports",
                "3",
            ],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--exclude",
                "alpha",
                "--first",
                "1",
                "--bus",
                "vcan1",
            ],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--last",
                "3",
                "--only-passed",
                "--max-wait-us",
                "600",
            ],
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--csv",
                "--min-wait-us",
                "100",
                "--only-failed",
            ],
            1,
        ),
        (&["--trend", ".", "--csv", "--reverse"], 1),
    ];
    for (case, code) in cases {
        let (plain, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut n = case.to_vec();
        n.push("--no-header");
        let want = strip(&plain);
        let (nout, nerr, ncode) = run(&n);
        assert_eq!(
            (nout, nerr, ncode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{n:?}"
        );
        // --out gets the same headerless rows; --quiet prints nothing and keeps the exit code.
        let mut o = n.clone();
        o.extend(["--out", "n.csv"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("n.csv")).unwrap(), want, "{o:?}");
        n.push("--quiet");
        let (qout, qerr, qcode) = run(&n);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{n:?}"
        );
        n.extend(["--out", "n.csv"]);
        let (qout, _, qcode) = run(&n);
        assert_eq!((qout.len(), qcode), (0, Some(*code)), "{n:?}");
        assert_eq!(std::fs::read(dir.join("n.csv")).unwrap(), want, "{n:?}");
    }

    // A directory holding no reports: --fail-on-empty / --min-reports exit 1 and the CSV body is empty.
    for case in [
        &["--summary", ".", "--csv", "--fail-on-empty"][..],
        &["--trend", ".", "--csv", "--fail-on-empty"],
        &["--summary", ".", "--csv", "--min-reports", "1"],
        &["--trend", ".", "--csv", "--min-reports", "1"],
    ] {
        let (plain, _, plain_code) = run_in(&empty, case);
        assert_eq!(plain_code, Some(1), "{case:?}");
        assert!(!plain.is_empty() && strip(&plain).is_empty(), "{case:?}");
        let mut n = case.to_vec();
        n.push("--no-header");
        let (nout, _, ncode) = run_in(&empty, &n);
        assert_eq!((nout.len(), ncode), (0, Some(1)), "{n:?}");
        n.extend(["--out", "n.csv"]);
        run_in(&empty, &n);
        assert!(
            std::fs::read(empty.join("n.csv")).unwrap().is_empty(),
            "{n:?}"
        );
    }

    for bad in [
        &["--summary", ".", "--no-header"][..],
        &["--trend", ".", "--no-header"],
        &["--summary", ".", "--json", "--no-header"],
        &["--summary", ".", "--json", "--csv", "--no-header"],
        &["--trend", ".", "--json", "--no-header"],
        &["--summary", "01-alpha.json", "--csv", "--no-header"],
        &["--trend", "01-alpha.json", "--csv", "--no-header"],
        &[
            "--trend",
            "01-alpha.json",
            "02-beta.json",
            "--csv",
            "--no-header",
        ],
        &[
            "--diff",
            "01-alpha.json",
            "02-beta.json",
            "--csv",
            "--no-header",
        ],
        &["--can", "vcan0", "--csv", "--no-header"],
        &["--no-header"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--no-header needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_max_failed_flag_tolerates_up_to_n_failed_reports() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_max_failed_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,50"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, N, exit code without --max-failed, exit code with it); output must be identical.
    let cases: &[(&[&str], &str, i32, i32)] = &[
        (&["--summary", ".", "--match", "alpha"], "0", 0, 0),
        (&["--summary", ".", "--exclude", "04-beta"], "0", 1, 1),
        (&["--summary", ".", "--exclude", "04-beta"], "1", 1, 0),
        (&["--summary", ".", "--exclude", "04-beta"], "2", 1, 0),
        (&["--summary", "."], "1", 1, 1),
        (&["--summary", "."], "2", 1, 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            "1",
            1,
            1,
        ),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            "2",
            1,
            0,
        ),
        (&["--summary", ".", "--first", "2"], "1", 1, 0),
        (&["--summary", ".", "--last", "3"], "1", 1, 0),
        (&["--summary", ".", "--only-failed"], "1", 1, 1),
        (&["--summary", ".", "--only-failed"], "2", 1, 0),
        (&["--summary", ".", "--only-passed"], "0", 0, 0),
        (&["--summary", ".", "--min-wait-us", "300"], "1", 1, 0),
        (&["--summary", ".", "--max-wait-us", "500"], "1", 1, 0),
        (&["--summary", ".", "--bus", "0"], "2", 1, 0),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "3",
            ],
            "0",
            1,
            1,
        ),
        (&["--trend", ".", "--match", "alpha"], "0", 0, 0),
        (&["--trend", ".", "--exclude", "04-beta"], "0", 1, 1),
        (&["--trend", ".", "--exclude", "04-beta"], "1", 1, 0),
        (&["--trend", ".", "--exclude", "04-beta"], "2", 1, 0),
        (&["--trend", "."], "1", 1, 1),
        (&["--trend", "."], "2", 1, 0),
        (&["--trend", ".", "--first", "2"], "1", 1, 0),
        (&["--trend", ".", "--last", "3"], "1", 1, 0),
        (&["--trend", ".", "--only-failed"], "1", 1, 1),
        (&["--trend", ".", "--only-failed"], "2", 1, 0),
        (&["--trend", ".", "--only-passed"], "0", 0, 0),
        (&["--trend", ".", "--min-wait-us", "300"], "1", 1, 0),
        (
            &["--trend", ".", "--max-wait-us", "500", "--bus", "0"],
            "2",
            1,
            0,
        ),
        (&["--trend", ".", "--reverse"], "2", 1, 0),
        // Independent gates still exit 1 when failed <= N.
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "5",
            1,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--exclude",
                "04-beta",
                "--max-jog-wait-us",
                "600",
            ],
            "5",
            1,
            1,
        ),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            "5",
            1,
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            "5",
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "5",
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "04-beta",
                "--max-jog-wait-us",
                "600",
            ],
            "5",
            1,
            1,
        ),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            "5",
            1,
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            "5",
            1,
            1,
        ),
    ];
    for (case, n, plain_expect, max_expect) in cases {
        for extra in [&[][..], &["--json"], &["--csv"], &["--csv", "--no-header"]] {
            let mut a = case.to_vec();
            a.retain(|x| !(extra.contains(&"--csv") && *x == "--csv"));
            a.extend(extra);
            let (plain, plain_err, plain_code) = run(&a);
            assert_eq!(plain_code, Some(*plain_expect), "{a:?}");
            let mut m = a.clone();
            m.extend(["--max-failed", n]);
            let (mout, merr, mcode) = run(&m);
            assert_eq!(
                (mout, merr, mcode),
                (plain.clone(), plain_err.clone(), Some(*max_expect)),
                "{m:?}"
            );
            let mut o = m.clone();
            o.extend(["--out", "f.txt"]);
            let (oout, _, ocode) = run(&o);
            assert_eq!((oout.len(), ocode), (0, Some(*max_expect)), "{o:?}");
            assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), plain, "{o:?}");
            m.push("--quiet");
            let (qout, qerr, qcode) = run(&m);
            assert_eq!(
                (qout.len(), qerr, qcode),
                (0, plain_err, Some(*max_expect)),
                "{m:?}"
            );
        }
    }

    // An empty directory: exit 2 as before without the empty gates; exit 1 with them.
    for case in [&["--summary", "."][..], &["--trend", "."]] {
        let mut m = case.to_vec();
        m.extend(["--max-failed", "3"]);
        let (out, err, code) = run_in(&empty, &m);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{m:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{m:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = m.clone();
            g.extend(gate);
            let (gout, _, gcode) = run_in(&empty, &g);
            let mut plain = case.to_vec();
            plain.extend(gate);
            assert_eq!((gout, gcode), (run_in(&empty, &plain).0, Some(1)), "{g:?}");
        }
    }

    for bad in [
        &["--summary", ".", "--max-failed", "-1"][..],
        &["--summary", ".", "--max-failed", "abc"],
        &["--summary", ".", "--max-failed"],
        &["--trend", ".", "--max-failed", "--json"],
        &["--trend", ".", "--max-failed", "1.5"],
        &["--summary", "01-alpha.json", "--max-failed", "1"],
        &["--trend", "01-alpha.json", "--max-failed", "1"],
        &[
            "--trend",
            "01-alpha.json",
            "02-beta.json",
            "--max-failed",
            "1",
        ],
        &[
            "--diff",
            "01-alpha.json",
            "02-beta.json",
            "--max-failed",
            "1",
        ],
        &["--can", "vcan0", "--max-failed", "1"],
        &["--max-failed", "1"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--max-failed needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_max_fail_rate_flag_tolerates_a_failed_share_up_to_pct() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_max_fail_rate_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed (40%).
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "500,100"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,50"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, extra budget flags, exit code without them, exit code with them); output must be identical.
    let cases: &[(&[&str], &[&str], i32, i32)] = &[
        // 0% failed: a 0% budget holds.
        (
            &["--summary", ".", "--match", "alpha"],
            &["--max-fail-rate", "0"],
            0,
            0,
        ),
        (
            &["--trend", ".", "--match", "alpha"],
            &["--max-fail-rate", "0"],
            0,
            0,
        ),
        // 1 of 4 failed = 25%.
        (
            &["--summary", ".", "--exclude", "04-beta"],
            &["--max-fail-rate", "25"],
            1,
            0,
        ),
        (
            &["--summary", ".", "--exclude", "04-beta"],
            &["--max-fail-rate", "24.999"],
            1,
            1,
        ),
        (
            &["--summary", ".", "--exclude", "04-beta"],
            &["--max-fail-rate", "0"],
            1,
            1,
        ),
        (
            &["--trend", ".", "--exclude", "04-beta"],
            &["--max-fail-rate", "25"],
            1,
            0,
        ),
        (
            &["--trend", ".", "--exclude", "04-beta"],
            &["--max-fail-rate", "24.9"],
            1,
            1,
        ),
        // 2 of 5 failed = 40%.
        (&["--summary", "."], &["--max-fail-rate", "40"], 1, 0),
        (&["--summary", "."], &["--max-fail-rate", "39.99"], 1, 1),
        (&["--summary", "."], &["--max-fail-rate", "100"], 1, 0),
        (&["--trend", "."], &["--max-fail-rate", "40"], 1, 0),
        (&["--trend", "."], &["--max-fail-rate", "39.9"], 1, 1),
        (&["--trend", "."], &["--max-fail-rate", "100"], 1, 0),
        // 2 of 4 failed = 50%.
        (
            &["--summary", ".", "--last", "4"],
            &["--max-fail-rate", "50"],
            1,
            0,
        ),
        (
            &["--summary", ".", "--last", "4"],
            &["--max-fail-rate", "49.9"],
            1,
            1,
        ),
        (
            &["--trend", ".", "--first", "4"],
            &["--max-fail-rate", "50"],
            1,
            0,
        ),
        (
            &["--trend", ".", "--first", "4"],
            &["--max-fail-rate", "49.9"],
            1,
            1,
        ),
        // Filters, slices and sorts.
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            &["--max-fail-rate", "100"],
            1,
            0,
        ),
        (
            &["--summary", ".", "--only-failed"],
            &["--max-fail-rate", "100"],
            1,
            0,
        ),
        (
            &["--summary", ".", "--only-failed"],
            &["--max-fail-rate", "99"],
            1,
            1,
        ),
        (
            &["--summary", ".", "--only-passed"],
            &["--max-fail-rate", "0"],
            0,
            0,
        ),
        (
            &["--summary", ".", "--min-wait-us", "300"],
            &["--max-fail-rate", "33.3"],
            1,
            0,
        ),
        (
            &["--summary", ".", "--max-wait-us", "500"],
            &["--max-fail-rate", "33.34"],
            1,
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--bus",
                "0",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "3",
            ],
            &["--max-fail-rate", "66.67"],
            1,
            0,
        ),
        (
            &["--trend", ".", "--only-failed"],
            &["--max-fail-rate", "100"],
            1,
            0,
        ),
        (
            &["--trend", ".", "--min-wait-us", "300", "--bus", "1"],
            &["--max-fail-rate", "100"],
            1,
            0,
        ),
        (
            &["--trend", ".", "--reverse"],
            &["--max-fail-rate", "40"],
            1,
            0,
        ),
        // With --max-failed both budgets must hold.
        (
            &["--summary", "."],
            &["--max-fail-rate", "50", "--max-failed", "1"],
            1,
            1,
        ),
        (
            &["--summary", "."],
            &["--max-fail-rate", "30", "--max-failed", "2"],
            1,
            1,
        ),
        (
            &["--summary", "."],
            &["--max-fail-rate", "40", "--max-failed", "2"],
            1,
            0,
        ),
        (
            &["--trend", "."],
            &["--max-fail-rate", "50", "--max-failed", "1"],
            1,
            1,
        ),
        (
            &["--trend", "."],
            &["--max-fail-rate", "30", "--max-failed", "2"],
            1,
            1,
        ),
        (
            &["--trend", "."],
            &["--max-fail-rate", "40", "--max-failed", "2"],
            1,
            0,
        ),
        // Nothing survives: the rate does not fire on its own, and --fail-on-empty / --min-reports still do.
        (
            &["--summary", ".", "--match", "nomatch"],
            &["--max-fail-rate", "0"],
            0,
            0,
        ),
        (
            &["--trend", ".", "--match", "nomatch"],
            &["--max-fail-rate", "0"],
            0,
            0,
        ),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        // --max-jog-wait-us breaches still exit 1.
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--exclude",
                "02-beta",
                "--max-jog-wait-delta-us",
                "0",
            ],
            &["--max-fail-rate", "100"],
            1,
            1,
        ),
    ];
    for (case, budget, plain_expect, rate_expect) in cases {
        for extra in [&[][..], &["--json"], &["--csv"], &["--csv", "--no-header"]] {
            let mut a = case.to_vec();
            a.retain(|x| !(extra.contains(&"--csv") && *x == "--csv"));
            a.extend(extra);
            let (plain, plain_err, plain_code) = run(&a);
            assert_eq!(plain_code, Some(*plain_expect), "{a:?}");
            let mut m = a.clone();
            m.extend(*budget);
            let (mout, merr, mcode) = run(&m);
            assert_eq!(
                (mout, merr, mcode),
                (plain.clone(), plain_err.clone(), Some(*rate_expect)),
                "{m:?}"
            );
            let mut o = m.clone();
            o.extend(["--out", "r.txt"]);
            let (oout, _, ocode) = run(&o);
            assert_eq!((oout.len(), ocode), (0, Some(*rate_expect)), "{o:?}");
            assert_eq!(std::fs::read(dir.join("r.txt")).unwrap(), plain, "{o:?}");
            m.push("--quiet");
            let (qout, qerr, qcode) = run(&m);
            assert_eq!(
                (qout.len(), qerr, qcode),
                (0, plain_err, Some(*rate_expect)),
                "{m:?}"
            );
        }
    }

    // An empty directory: exit 2 as before without the empty gates; exit 1 with them.
    for case in [&["--summary", "."][..], &["--trend", "."]] {
        let mut m = case.to_vec();
        m.extend(["--max-fail-rate", "0"]);
        let (out, err, code) = run_in(&empty, &m);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{m:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{m:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = m.clone();
            g.extend(gate);
            let (gout, _, gcode) = run_in(&empty, &g);
            let mut plain = case.to_vec();
            plain.extend(gate);
            assert_eq!((gout, gcode), (run_in(&empty, &plain).0, Some(1)), "{g:?}");
        }
    }

    for bad in [
        &["--summary", ".", "--max-fail-rate", "-1"][..],
        &["--summary", ".", "--max-fail-rate", "100.1"],
        &["--summary", ".", "--max-fail-rate", "NaN"],
        &["--summary", ".", "--max-fail-rate", "inf"],
        &["--summary", ".", "--max-fail-rate", "abc"],
        &["--summary", ".", "--max-fail-rate"],
        &["--trend", ".", "--max-fail-rate", "--json"],
        &["--summary", "01-alpha.json", "--max-fail-rate", "50"],
        &["--trend", "01-alpha.json", "--max-fail-rate", "50"],
        &[
            "--trend",
            "01-alpha.json",
            "02-beta.json",
            "--max-fail-rate",
            "50",
        ],
        &[
            "--diff",
            "01-alpha.json",
            "02-beta.json",
            "--max-fail-rate",
            "50",
        ],
        &["--can", "vcan0", "--max-fail-rate", "50"],
        &["--max-fail-rate", "50"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--max-fail-rate needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_count_flag_prints_only_the_surviving_report_count() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_count_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, surviving reports, exit code of the normal run)
    let cases: &[(&[&str], usize, i32)] = &[
        (&["--summary", "."], 5, 1),
        (&["--summary", ".", "--match", "alpha"], 3, 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            2,
            1,
        ),
        (&["--summary", ".", "--first", "2"], 2, 1),
        (&["--summary", ".", "--last", "3"], 3, 1),
        (&["--summary", ".", "--only-failed"], 2, 1),
        (&["--summary", ".", "--only-passed"], 3, 0),
        (&["--summary", ".", "--min-wait-us", "300"], 3, 1),
        (&["--summary", ".", "--max-wait-us", "400"], 3, 1),
        (
            &["--summary", ".", "--bus", "1", "--max-wait-us", "80"],
            3,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            2,
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], 0, 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            3,
            1,
        ),
        (&["--summary", ".", "--max-failed", "2"], 5, 0),
        (&["--summary", ".", "--max-failed", "1"], 5, 1),
        (&["--summary", ".", "--max-fail-rate", "40"], 5, 0),
        (&["--summary", ".", "--max-fail-rate", "39"], 5, 1),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            3,
            1,
        ),
        (&["--trend", "."], 5, 1),
        (&["--trend", ".", "--match", "alpha"], 3, 0),
        (&["--trend", ".", "--exclude", "beta"], 3, 0),
        (&["--trend", ".", "--first", "2"], 2, 1),
        (&["--trend", ".", "--last", "3"], 3, 1),
        (&["--trend", ".", "--only-failed"], 2, 1),
        (&["--trend", ".", "--only-passed"], 3, 0),
        (&["--trend", ".", "--min-wait-us", "300"], 3, 1),
        (&["--trend", ".", "--max-wait-us", "80", "--bus", "1"], 3, 1),
        (&["--trend", ".", "--reverse"], 5, 1),
        (&["--trend", ".", "--match", "nomatch"], 0, 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            3,
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], 5, 0),
        (&["--trend", ".", "--max-fail-rate", "40"], 5, 0),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            3,
            1,
        ),
        // Drift breach on passing runs: exit 1 even when the failure budgets allow the (zero) failures.
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-fail-rate",
                "100",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "300",
            ],
            3,
            0,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--count");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "c.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("c.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--count"][..],
        &["--trend", ".", "--count"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"0\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--count", "--json"][..],
        &["--summary", ".", "--count", "--csv"],
        &["--trend", ".", "--count", "--csv"],
        &["--trend", ".", "--count", "--csv", "--no-header"],
        &["--summary", ".", "--count", "--no-header"],
        &["--summary", "01-alpha.json", "--count"],
        &["--trend", "01-alpha.json", "--count"],
        &["--trend", "01-alpha.json", "02-beta.json", "--count"],
        &["--diff", "01-alpha.json", "02-beta.json", "--count"],
        &["--can", "vcan0", "--count"],
        &["--count"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--count needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_names_flag_prints_only_the_surviving_report_names() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_names_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);
    let lines = |names: &[&str]| {
        names.iter().fold(String::new(), |mut out, n| {
            out += &format!("./{n}\n");
            out
        })
    };

    // (case, surviving names in output order, exit code of the normal run)
    let cases: &[(&[&str], &[&str], i32)] = &[
        (
            &["--summary", "."],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            &["02-beta.json", "04-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--first", "2"],
            &["01-alpha.json", "02-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--last", "3"],
            &["03-alpha.json", "04-beta.json", "05-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--only-failed"],
            &["02-beta.json", "04-beta.json"],
            1,
        ),
        (
            &["--summary", ".", "--only-passed"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--summary", ".", "--min-wait-us", "300"],
            &["02-beta.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            &["01-alpha.json", "04-beta.json", "05-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--reverse"],
            &[
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (
            &["--summary", ".", "--sort", "worst-wait"],
            &[
                "02-beta.json",
                "03-alpha.json",
                "05-alpha.json",
                "04-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            &["01-alpha.json", "04-beta.json"],
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], &[], 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            &[],
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &["--summary", ".", "--max-failed", "2"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            0,
        ),
        (
            &["--summary", ".", "--max-fail-rate", "40"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &["--trend", "."],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--trend", ".", "--exclude", "beta"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--trend", ".", "--first", "2"],
            &["01-alpha.json", "02-beta.json"],
            1,
        ),
        (
            &["--trend", ".", "--last", "3"],
            &["03-alpha.json", "04-beta.json", "05-alpha.json"],
            1,
        ),
        (
            &["--trend", ".", "--only-failed", "--last", "3"],
            &["04-beta.json"],
            1,
        ),
        (
            &["--trend", ".", "--only-passed"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            0,
        ),
        (
            &["--trend", ".", "--min-wait-us", "300"],
            &["02-beta.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &["--trend", ".", "--max-wait-us", "80", "--bus", "1"],
            &["01-alpha.json", "04-beta.json", "05-alpha.json"],
            1,
        ),
        (
            &["--trend", ".", "--reverse"],
            &[
                "05-alpha.json",
                "04-beta.json",
                "03-alpha.json",
                "02-beta.json",
                "01-alpha.json",
            ],
            1,
        ),
        (&["--trend", ".", "--match", "nomatch"], &[], 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            &[],
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &["--trend", ".", "--max-failed", "2"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            0,
        ),
        (
            &["--trend", ".", "--max-fail-rate", "40"],
            &[
                "01-alpha.json",
                "02-beta.json",
                "03-alpha.json",
                "04-beta.json",
                "05-alpha.json",
            ],
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-fail-rate",
                "100",
            ],
            &["01-alpha.json", "03-alpha.json", "05-alpha.json"],
            1,
        ),
    ];
    for (case, want, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--names");
        let want = lines(want).into_bytes();
        let (nout, nerr, ncode) = run(&c);
        assert_eq!(
            (nout, nerr, ncode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "n.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("n.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, nothing and exit 1.
    for case in [
        &["--summary", ".", "--names"][..],
        &["--trend", ".", "--names"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (Vec::new(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--names", "--count"][..],
        &["--trend", ".", "--names", "--count"],
        &["--summary", ".", "--names", "--json"],
        &["--summary", ".", "--names", "--csv"],
        &["--trend", ".", "--names", "--csv"],
        &["--trend", ".", "--names", "--csv", "--no-header"],
        &["--summary", ".", "--names", "--no-header"],
        &["--summary", "01-alpha.json", "--names"],
        &["--trend", "01-alpha.json", "--names"],
        &["--trend", "01-alpha.json", "02-beta.json", "--names"],
        &["--diff", "01-alpha.json", "02-beta.json", "--names"],
        &["--can", "vcan0", "--names"],
        &["--names"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--names needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn the_failed_count_flag_prints_only_the_failed_surviving_report_count() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_failed_count_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, failed surviving reports, exit code of the normal run)
    let cases: &[(&[&str], usize, i32)] = &[
        (&["--summary", "."], 2, 1),
        (&["--summary", ".", "--match", "alpha"], 0, 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            2,
            1,
        ),
        (&["--summary", ".", "--first", "2"], 1, 1),
        (&["--summary", ".", "--last", "3"], 1, 1),
        (&["--summary", ".", "--only-failed"], 2, 1),
        (&["--summary", ".", "--only-passed"], 0, 0),
        (&["--summary", ".", "--min-wait-us", "300"], 1, 1),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            1,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            1,
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], 0, 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            0,
            1,
        ),
        (&["--summary", ".", "--max-failed", "2"], 2, 0),
        (&["--summary", ".", "--max-failed", "1"], 2, 1),
        (&["--summary", ".", "--max-fail-rate", "40"], 2, 0),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            0,
            1,
        ),
        (&["--trend", "."], 2, 1),
        (&["--trend", ".", "--match", "alpha"], 0, 0),
        (&["--trend", ".", "--exclude", "beta"], 0, 0),
        (&["--trend", ".", "--first", "2"], 1, 1),
        (&["--trend", ".", "--last", "3"], 1, 1),
        (&["--trend", ".", "--only-failed", "--last", "3"], 1, 1),
        (&["--trend", ".", "--only-passed"], 0, 0),
        (&["--trend", ".", "--min-wait-us", "300"], 1, 1),
        (&["--trend", ".", "--reverse"], 2, 1),
        (&["--trend", ".", "--match", "nomatch"], 0, 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            0,
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], 2, 0),
        (&["--trend", ".", "--max-fail-rate", "40"], 2, 0),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            0,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            0,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            0,
            1,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--failed-count");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "f.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--failed-count"][..],
        &["--trend", ".", "--failed-count"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"0\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--failed-count", "--count"][..],
        &["--summary", ".", "--failed-count", "--names"],
        &["--trend", ".", "--failed-count", "--names"],
        &["--summary", ".", "--failed-count", "--json"],
        &["--summary", ".", "--failed-count", "--csv"],
        &["--trend", ".", "--failed-count", "--csv", "--no-header"],
        &["--summary", ".", "--failed-count", "--no-header"],
        &["--summary", "01-alpha.json", "--failed-count"],
        &["--trend", "01-alpha.json", "--failed-count"],
        &["--trend", "01-alpha.json", "02-beta.json", "--failed-count"],
        &["--diff", "01-alpha.json", "02-beta.json", "--failed-count"],
        &["--can", "vcan0", "--failed-count"],
        &["--failed-count"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--failed-count needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}
#[test]
fn the_passed_count_flag_prints_only_the_passed_surviving_report_count() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_passed_count_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, passed surviving reports, exit code of the normal run)
    let cases: &[(&[&str], usize, i32)] = &[
        (&["--summary", "."], 3, 1),
        (&["--summary", ".", "--match", "alpha"], 3, 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            0,
            1,
        ),
        (&["--summary", ".", "--first", "2"], 1, 1),
        (&["--summary", ".", "--last", "3"], 2, 1),
        (&["--summary", ".", "--only-failed"], 0, 1),
        (&["--summary", ".", "--only-passed"], 3, 0),
        (&["--summary", ".", "--min-wait-us", "300"], 2, 1),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            2,
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            1,
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], 0, 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            3,
            1,
        ),
        (&["--summary", ".", "--max-failed", "2"], 3, 0),
        (&["--summary", ".", "--max-failed", "1"], 3, 1),
        (&["--summary", ".", "--max-fail-rate", "40"], 3, 0),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            3,
            1,
        ),
        (&["--trend", "."], 3, 1),
        (&["--trend", ".", "--match", "alpha"], 3, 0),
        (&["--trend", ".", "--exclude", "beta"], 3, 0),
        (&["--trend", ".", "--first", "2"], 1, 1),
        (&["--trend", ".", "--last", "3"], 2, 1),
        (&["--trend", ".", "--only-failed", "--last", "3"], 0, 1),
        (&["--trend", ".", "--only-passed"], 3, 0),
        (&["--trend", ".", "--min-wait-us", "300"], 2, 1),
        (&["--trend", ".", "--reverse"], 3, 1),
        (&["--trend", ".", "--match", "nomatch"], 0, 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            0,
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            3,
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], 3, 0),
        (&["--trend", ".", "--max-fail-rate", "40"], 3, 0),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            3,
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            3,
            1,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--passed-count");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "f.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--passed-count"][..],
        &["--trend", ".", "--passed-count"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"0\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--passed-count", "--failed-count"][..],
        &["--summary", ".", "--passed-count", "--count"],
        &["--summary", ".", "--passed-count", "--names"],
        &["--trend", ".", "--passed-count", "--names"],
        &["--summary", ".", "--passed-count", "--json"],
        &["--summary", ".", "--passed-count", "--csv"],
        &["--trend", ".", "--passed-count", "--csv", "--no-header"],
        &["--summary", ".", "--passed-count", "--no-header"],
        &["--summary", "01-alpha.json", "--passed-count"],
        &["--trend", "01-alpha.json", "--passed-count"],
        &["--trend", "01-alpha.json", "02-beta.json", "--passed-count"],
        &["--diff", "01-alpha.json", "02-beta.json", "--passed-count"],
        &["--can", "vcan0", "--passed-count"],
        &["--passed-count"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--passed-count needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}
#[test]
fn the_p95_wait_flag_prints_only_the_p95_worst_jog_wait_of_the_surviving_reports() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_p95_wait_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, nearest-rank p95 of the surviving reports' worst jog waits, or "-" when none survive; exit code of the normal run)
    let cases: &[(&[&str], &str, i32)] = &[
        (&["--summary", "."], "900", 1),
        (&["--summary", ".", "--match", "alpha"], "700", 0),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            "900",
            1,
        ),
        (&["--summary", ".", "--first", "2"], "900", 1),
        (&["--summary", ".", "--last", "3"], "700", 1),
        (&["--summary", ".", "--only-failed"], "900", 1),
        (&["--summary", ".", "--only-passed"], "700", 0),
        (&["--summary", ".", "--min-wait-us", "300"], "900", 1),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            "80",
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            "200",
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], "-", 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            "700",
            1,
        ),
        (&["--summary", ".", "--max-failed", "2"], "900", 0),
        (&["--summary", ".", "--max-failed", "1"], "900", 1),
        (&["--summary", ".", "--max-fail-rate", "40"], "900", 0),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "700",
            1,
        ),
        (&["--trend", "."], "900", 1),
        (&["--trend", ".", "--match", "alpha"], "700", 0),
        (&["--trend", ".", "--exclude", "beta"], "700", 0),
        (&["--trend", ".", "--first", "2"], "900", 1),
        (&["--trend", ".", "--last", "3"], "700", 1),
        (&["--trend", ".", "--only-failed", "--last", "3"], "200", 1),
        (&["--trend", ".", "--only-passed"], "700", 0),
        (&["--trend", ".", "--min-wait-us", "300"], "900", 1),
        (&["--trend", ".", "--reverse"], "900", 1),
        (&["--trend", ".", "--match", "nomatch"], "-", 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            "700",
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], "900", 0),
        (&["--trend", ".", "--max-fail-rate", "40"], "900", 0),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "700",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            "700",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            "700",
            1,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--p95-wait-us");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "f.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--p95-wait-us"][..],
        &["--trend", ".", "--p95-wait-us"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"-\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--p95-wait-us", "--failed-count"][..],
        &["--trend", ".", "--p95-wait-us", "--passed-count"],
        &["--summary", ".", "--p95-wait-us", "--count"],
        &["--summary", ".", "--p95-wait-us", "--names"],
        &["--trend", ".", "--p95-wait-us", "--names"],
        &["--summary", ".", "--p95-wait-us", "--json"],
        &["--summary", ".", "--p95-wait-us", "--csv"],
        &["--trend", ".", "--p95-wait-us", "--csv", "--no-header"],
        &["--summary", ".", "--p95-wait-us", "--no-header"],
        &["--summary", "01-alpha.json", "--p95-wait-us"],
        &["--trend", "01-alpha.json", "--p95-wait-us"],
        &["--trend", "01-alpha.json", "02-beta.json", "--p95-wait-us"],
        &["--diff", "01-alpha.json", "02-beta.json", "--p95-wait-us"],
        &["--can", "vcan0", "--p95-wait-us"],
        &["--p95-wait-us"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--p95-wait-us needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}
#[test]
fn the_worst_name_flag_prints_only_the_name_of_the_surviving_report_with_the_worst_jog_wait() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_worst_name_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, name of the surviving report with the highest worst jog wait, or "-" when none has one; exit code of the normal run)
    let cases: &[(&[&str], &str, i32)] = &[
        (&["--summary", "."], "./02-beta.json", 1),
        (
            &["--summary", ".", "--match", "alpha"],
            "./03-alpha.json",
            0,
        ),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            "./02-beta.json",
            1,
        ),
        (&["--summary", ".", "--first", "2"], "./02-beta.json", 1),
        (&["--summary", ".", "--last", "3"], "./03-alpha.json", 1),
        (&["--summary", ".", "--only-failed"], "./02-beta.json", 1),
        (&["--summary", ".", "--only-passed"], "./03-alpha.json", 0),
        (
            &["--summary", ".", "--min-wait-us", "300"],
            "./02-beta.json",
            1,
        ),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            "./05-alpha.json",
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            "./04-beta.json",
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], "-", 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            "./03-alpha.json",
            1,
        ),
        (
            &["--summary", ".", "--max-failed", "2"],
            "./02-beta.json",
            0,
        ),
        (
            &["--summary", ".", "--max-failed", "1"],
            "./02-beta.json",
            1,
        ),
        (
            &["--summary", ".", "--max-fail-rate", "40"],
            "./02-beta.json",
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "./03-alpha.json",
            1,
        ),
        (&["--trend", "."], "./02-beta.json", 1),
        (&["--trend", ".", "--match", "alpha"], "./03-alpha.json", 0),
        (&["--trend", ".", "--exclude", "beta"], "./03-alpha.json", 0),
        (&["--trend", ".", "--first", "2"], "./02-beta.json", 1),
        (&["--trend", ".", "--last", "3"], "./03-alpha.json", 1),
        (
            &["--trend", ".", "--only-failed", "--last", "3"],
            "./04-beta.json",
            1,
        ),
        (&["--trend", ".", "--only-passed"], "./03-alpha.json", 0),
        (
            &["--trend", ".", "--min-wait-us", "300"],
            "./02-beta.json",
            1,
        ),
        (&["--trend", ".", "--reverse"], "./02-beta.json", 1),
        (&["--trend", ".", "--match", "nomatch"], "-", 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            "./03-alpha.json",
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], "./02-beta.json", 0),
        (
            &["--trend", ".", "--max-fail-rate", "40"],
            "./02-beta.json",
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "./03-alpha.json",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            "./03-alpha.json",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            "./03-alpha.json",
            1,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--worst-name");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "f.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--worst-name"][..],
        &["--trend", ".", "--worst-name"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"-\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--worst-name", "--failed-count"][..],
        &["--summary", ".", "--worst-name", "--p95-wait-us"],
        &["--trend", ".", "--worst-name", "--passed-count"],
        &["--summary", ".", "--worst-name", "--count"],
        &["--summary", ".", "--worst-name", "--names"],
        &["--trend", ".", "--worst-name", "--names"],
        &["--summary", ".", "--worst-name", "--json"],
        &["--summary", ".", "--worst-name", "--csv"],
        &["--trend", ".", "--worst-name", "--csv", "--no-header"],
        &["--summary", ".", "--worst-name", "--no-header"],
        &["--summary", "01-alpha.json", "--worst-name"],
        &["--trend", "01-alpha.json", "--worst-name"],
        &["--trend", "01-alpha.json", "02-beta.json", "--worst-name"],
        &["--diff", "01-alpha.json", "02-beta.json", "--worst-name"],
        &["--can", "vcan0", "--worst-name"],
        &["--worst-name"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--worst-name needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}
#[test]
fn the_latest_name_flag_prints_only_the_latest_surviving_report_name() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_latest_name_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    let empty = base.join("empty");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::create_dir_all(&empty).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    // 5 reports, 2 failed; bus 0 waits rise from 100 (01) to 400 (05), a drift of 300 us.
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
        ("04-beta.json", "fail", "200,60"),
        ("05-alpha.json", "pass", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run_in = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let run = |args: &[&str]| run_in(&dir, args);

    // (case, latest surviving report name in sorted filename order, or "-" when none survives; exit code of the normal run)
    let cases: &[(&[&str], &str, i32)] = &[
        (&["--summary", "."], "./05-alpha.json", 1),
        (
            &["--summary", ".", "--match", "alpha"],
            "./05-alpha.json",
            0,
        ),
        (
            &["--summary", ".", "--match", "a", "--exclude", "alpha"],
            "./04-beta.json",
            1,
        ),
        (&["--summary", ".", "--first", "2"], "./02-beta.json", 1),
        (&["--summary", ".", "--last", "3"], "./05-alpha.json", 1),
        (&["--summary", ".", "--only-failed"], "./04-beta.json", 1),
        (&["--summary", ".", "--only-passed"], "./05-alpha.json", 0),
        (
            &["--summary", ".", "--min-wait-us", "300"],
            "./05-alpha.json",
            1,
        ),
        (
            &["--summary", ".", "--max-wait-us", "80", "--bus", "1"],
            "./05-alpha.json",
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            "./04-beta.json",
            1,
        ),
        (&["--summary", ".", "--match", "nomatch"], "-", 0),
        (
            &["--summary", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--summary", ".", "--match", "alpha", "--min-reports", "4"],
            "./05-alpha.json",
            1,
        ),
        (
            &["--summary", ".", "--max-failed", "2"],
            "./05-alpha.json",
            0,
        ),
        (
            &["--summary", ".", "--max-failed", "1"],
            "./05-alpha.json",
            1,
        ),
        (
            &["--summary", ".", "--max-fail-rate", "40"],
            "./05-alpha.json",
            0,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "./05-alpha.json",
            1,
        ),
        (&["--trend", "."], "./05-alpha.json", 1),
        (&["--trend", ".", "--match", "alpha"], "./05-alpha.json", 0),
        (&["--trend", ".", "--exclude", "beta"], "./05-alpha.json", 0),
        (&["--trend", ".", "--first", "2"], "./02-beta.json", 1),
        (&["--trend", ".", "--last", "3"], "./05-alpha.json", 1),
        (
            &["--trend", ".", "--only-failed", "--last", "3"],
            "./04-beta.json",
            1,
        ),
        (&["--trend", ".", "--only-passed"], "./05-alpha.json", 0),
        (
            &["--trend", ".", "--min-wait-us", "300"],
            "./05-alpha.json",
            1,
        ),
        (&["--trend", ".", "--reverse"], "./05-alpha.json", 1),
        (&["--trend", ".", "--match", "nomatch"], "-", 0),
        (
            &["--trend", ".", "--match", "nomatch", "--fail-on-empty"],
            "-",
            1,
        ),
        (
            &["--trend", ".", "--match", "alpha", "--min-reports", "4"],
            "./05-alpha.json",
            1,
        ),
        (&["--trend", ".", "--max-failed", "2"], "./05-alpha.json", 0),
        (
            &["--trend", ".", "--max-fail-rate", "40"],
            "./05-alpha.json",
            0,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-us",
                "600",
            ],
            "./05-alpha.json",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-delta-us",
                "0",
            ],
            "./05-alpha.json",
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "alpha",
                "--max-jog-wait-drift-us",
                "0",
                "--max-failed",
                "5",
            ],
            "./05-alpha.json",
            1,
        ),
    ];
    for (case, n, code) in cases {
        let (_, plain_err, plain_code) = run(case);
        assert_eq!(plain_code, Some(*code), "{case:?}");
        let mut c = case.to_vec();
        c.push("--latest-name");
        let want = format!("{n}\n").into_bytes();
        let (cout, cerr, ccode) = run(&c);
        assert_eq!(
            (cout, cerr, ccode),
            (want.clone(), plain_err.clone(), Some(*code)),
            "{c:?}"
        );
        let mut o = c.clone();
        o.extend(["--out", "f.txt"]);
        let (oout, _, ocode) = run(&o);
        assert_eq!((oout.len(), ocode), (0, Some(*code)), "{o:?}");
        assert_eq!(std::fs::read(dir.join("f.txt")).unwrap(), want, "{o:?}");
        c.push("--quiet");
        let (qout, qerr, qcode) = run(&c);
        assert_eq!(
            (qout.len(), qerr, qcode),
            (0, plain_err, Some(*code)),
            "{c:?}"
        );
    }

    // An empty directory: exit 2 as before without the empty gates; with them, "0" and exit 1.
    for case in [
        &["--summary", ".", "--latest-name"][..],
        &["--trend", ".", "--latest-name"],
    ] {
        let (out, err, code) = run_in(&empty, case);
        assert_eq!((out, code), (Vec::new(), Some(2)), "{case:?}");
        assert!(
            err.contains("holds no control.bench_bringup/1 reports"),
            "{case:?}: {err}"
        );
        for gate in [&["--fail-on-empty"][..], &["--min-reports", "1"]] {
            let mut g = case.to_vec();
            g.extend(gate);
            assert_eq!(
                run_in(&empty, &g),
                (b"-\n".to_vec(), String::new(), Some(1)),
                "{g:?}"
            );
        }
    }

    for bad in [
        &["--summary", ".", "--latest-name", "--failed-count"][..],
        &["--summary", ".", "--latest-name", "--p95-wait-us"],
        &["--trend", ".", "--latest-name", "--worst-name"],
        &["--trend", ".", "--latest-name", "--passed-count"],
        &["--summary", ".", "--latest-name", "--count"],
        &["--summary", ".", "--latest-name", "--names"],
        &["--trend", ".", "--latest-name", "--names"],
        &["--summary", ".", "--latest-name", "--json"],
        &["--summary", ".", "--latest-name", "--csv"],
        &["--trend", ".", "--latest-name", "--csv", "--no-header"],
        &["--summary", ".", "--latest-name", "--no-header"],
        &["--summary", "01-alpha.json", "--latest-name"],
        &["--trend", "01-alpha.json", "--latest-name"],
        &["--trend", "01-alpha.json", "02-beta.json", "--latest-name"],
        &["--diff", "01-alpha.json", "02-beta.json", "--latest-name"],
        &["--can", "vcan0", "--latest-name"],
        &["--latest-name"],
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.trim_start_matches("bench_bringup: ")
                .starts_with("--latest-name needs"),
            "{bad:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn an_unknown_option_on_summary_exits_two_instead_of_being_ignored() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_unknown_option_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |cwd: &std::path::Path, args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(cwd)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Every known --summary option still works, alone and combined, on a directory and on a file.
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", ".", "--json"], 1),
        (&["--summary", ".", "--csv", "--no-header"], 1),
        (&["--summary", ".", "--bus", "vcan1"], 1),
        (&["--summary", ".", "--last", "2", "--only-failed"], 1),
        (&["--summary", ".", "--only-passed", "--reverse"], 0),
        (&["--summary", ".", "--sort", "worst-wait", "--top", "1"], 1),
        (
            &[
                "--summary",
                ".",
                "--min-wait-us",
                "1",
                "--max-wait-us",
                "999",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--match",
                "a",
                "--exclude",
                "beta",
                "--first",
                "2",
            ],
            0,
        ),
        (&["--summary", ".", "--count"], 1),
        (&["--summary", ".", "--names"], 1),
        (&["--summary", ".", "--failed-count"], 1),
        (&["--summary", ".", "--passed-count"], 1),
        (&["--summary", ".", "--p95-wait-us"], 1),
        (&["--summary", ".", "--worst-name"], 1),
        (&["--summary", ".", "--latest-name"], 1),
        (&["--summary", ".", "--max-failed", "1"], 0),
        (&["--summary", ".", "--max-fail-rate", "40"], 0),
        (&["--summary", ".", "--min-reports", "2"], 1),
        (&["--summary", ".", "--fail-on-empty", "--quiet"], 1),
        (&["--summary", ".", "--max-jog-wait-us", "1000"], 1),
        (&["--summary", ".", "--out", "known.txt"], 1),
        (&["--summary", "01-alpha.json", "--json", "--bus", "0"], 0),
        (&["--json", "--summary", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(&dir, case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
        assert!(!err.contains("unknown option"), "{case:?}: {err}");
    }

    // A misspelled or foreign option exits 2, prints nothing, and names the option.
    for (cwd, bad, option) in [
        (
            &dir,
            &["--summary", ".", "--only-failled"][..],
            "--only-failled",
        ),
        (&dir, &["--summary", ".", "--mach", "alpha"], "--mach"),
        (&dir, &["--summary", "--mach", "alpha", "."], "--mach"),
        (&dir, &["--summary", ".", "--cout"], "--cout"),
        (
            &dir,
            &["--summary", ".", "--max-jog-wait-delta-us", "5"],
            "--max-jog-wait-delta-us",
        ),
        (&dir, &["--summary", ".", "--trend", "."], "--trend"),
        (&dir, &["--summary", "01-alpha.json", "--jsn"], "--jsn"),
        (
            &dir,
            &["--summary", ".", "--match", "alpha", "--only-pased"],
            "--only-pased",
        ),
        (&dir, &["--summary", ".", "--json", "--bogus"], "--bogus"),
    ] {
        let (out, err, code) = run(cwd, bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.contains(&format!("unknown option {option:?} for --summary")),
            "{bad:?}: {err}"
        );
    }

    // --trend and --diff never reach the summary check, and keep their own handling.
    for other in [
        &["--trend", ".", "--latest-name"][..],
        &["--diff", ".", "--csv"],
    ] {
        let (_, err, _) = run(&dir, other);
        assert!(!err.contains("unknown option"), "{other:?}: {err}");
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn an_unknown_option_on_trend_or_diff_exits_two_and_names_the_option() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_unknown_trend_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Valid --trend and --diff invocations keep their exit codes and never report an unknown option.
    for (case, code) in [
        (&["--trend", "."][..], 1),
        (&["--trend", "."][..], 1),
        (&["--trend", ".", "--json"], 1),
        (&["--trend", ".", "--csv", "--no-header"], 1),
        (&["--trend", ".", "--bus", "vcan1"], 1),
        (&["--trend", ".", "--last", "2", "--only-failed"], 1),
        (&["--trend", ".", "--only-passed", "--reverse"], 0),
        (
            &["--trend", ".", "--min-wait-us", "1", "--max-wait-us", "999"],
            1,
        ),
        (
            &[
                "--trend",
                ".",
                "--match",
                "a",
                "--exclude",
                "beta",
                "--first",
                "2",
            ],
            0,
        ),
        (&["--trend", ".", "--count"], 1),
        (&["--trend", ".", "--names"], 1),
        (&["--trend", ".", "--failed-count"], 1),
        (&["--trend", ".", "--passed-count"], 1),
        (&["--trend", ".", "--p95-wait-us"], 1),
        (&["--trend", ".", "--worst-name"], 1),
        (&["--trend", ".", "--latest-name"], 1),
        (&["--trend", ".", "--max-failed", "1"], 0),
        (&["--trend", ".", "--max-fail-rate", "40"], 0),
        (
            &["--trend", ".", "--min-reports", "2", "--fail-on-empty"],
            1,
        ),
        (&["--trend", ".", "--quiet"], 1),
        (&["--trend", ".", "--max-jog-wait-us", "1000"], 1),
        (
            &[
                "--trend",
                ".",
                "--max-jog-wait-delta-us",
                "1000",
                "--max-jog-wait-drift-us",
                "1000",
            ],
            1,
        ),
        (&["--trend", ".", "--out", "known.txt"], 1),
        (
            &["--trend", "01-alpha.json", "02-beta.json", "03-alpha.json"],
            1,
        ),
        (&["--diff", "."], 0),
        (&["--diff", ".", "--json", "--bus", "0"], 0),
        (&["--diff", ".", "--csv", "--out", "known.csv"], 0),
        (&["--diff", ".", "--max-jog-wait-us", "1000"], 0),
        (&["--diff", ".", "--max-jog-wait-delta-us", "1000"], 0),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
        (&["--diff", ".", "03-alpha.json", "--json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
        assert!(!err.contains("unknown option"), "{case:?}: {err}");
    }

    // A misspelled option exits 2, prints nothing, and names the option and the mode.
    for (bad, option, mode) in [
        (&["--trend", ".", "--cout"][..], "--cout", "--trend"),
        (
            &["--trend", ".", "--only-failled"],
            "--only-failled",
            "--trend",
        ),
        (&["--trend", "01-alpha.json", "--cout"], "--cout", "--trend"),
        (
            &["--trend", "01-alpha.json", "02-beta.json", "--nmaes"],
            "--nmaes",
            "--trend",
        ),
        (
            &["--trend", ".", "--match", "alpha", "--lastt", "2"],
            "--lastt",
            "--trend",
        ),
        (&["--diff", ".", "--jsno"], "--jsno", "--diff"),
        (&["--diff", ".", "--cout"], "--cout", "--diff"),
        (
            &["--diff", "01-alpha.json", "02-beta.json", "--cout"],
            "--cout",
            "--diff",
        ),
        (
            &["--diff", ".", "03-alpha.json", "--buus", "0"],
            "--buus",
            "--diff",
        ),
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.contains(&format!("unknown option {option:?} for {mode}")),
            "{bad:?}: {err}"
        );
    }

    // Known options that --trend or --diff reject keep their own messages.
    for (case, message) in [
        (
            &["--trend", ".", "--top", "1"][..],
            "--top needs --summary DIR",
        ),
        (
            &["--trend", ".", "--sort", "name"],
            "--sort needs --summary DIR",
        ),
        (
            &["--diff", ".", "--match", "alpha"],
            "--match needs --summary DIR or --trend DIR",
        ),
        (
            &["--diff", ".", "--quiet"],
            "--quiet needs --summary DIR or --trend DIR",
        ),
    ] {
        let (_, err, code) = run(case);
        assert_eq!(code, Some(2), "{case:?}: {err}");
        assert!(err.contains(message), "{case:?}: {err}");
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn an_option_given_more_than_once_exits_two_instead_of_using_the_first() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_repeated_option_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Each option once, across all three offline modes, keeps its exit code.
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (
            &[
                "--summary",
                ".",
                "--bus",
                "0",
                "--match",
                "a",
                "--last",
                "3",
            ],
            1,
        ),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--reverse",
                "--top",
                "2",
            ],
            0,
        ),
        (
            &["--summary", ".", "--max-failed", "5", "--out", "ok.txt"],
            0,
        ),
        (&["--summary", "01-alpha.json", "--json"], 0),
        (&["--trend", ".", "--bus", "1", "--last", "2", "--csv"], 1),
        (&["--trend", ".", "--last", "2", "--reverse", "--names"], 1),
        (&["--diff", ".", "--bus", "0", "--json"], 0),
        (&["--diff", "01-alpha.json", "03-alpha.json", "--csv"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
        assert!(!err.contains("more than once"), "{case:?}: {err}");
    }

    // A repeated option exits 2, prints nothing, writes no --out file, and names the option and mode.
    for (bad, option, mode) in [
        (
            &["--summary", ".", "--bus", "0", "--bus", "1"][..],
            "--bus",
            "--summary",
        ),
        (
            &["--summary", ".", "--match", "alpha", "--match", "beta"],
            "--match",
            "--summary",
        ),
        (
            &["--summary", ".", "--out", "a.txt", "--out", "b.txt"],
            "--out",
            "--summary",
        ),
        (
            &["--summary", ".", "--max-failed", "5", "--max-failed", "0"],
            "--max-failed",
            "--summary",
        ),
        (
            &["--summary", ".", "--count", "--count"],
            "--count",
            "--summary",
        ),
        (
            &["--summary", ".", "--summary", "."],
            "--summary",
            "--summary",
        ),
        (
            &["--trend", ".", "--last", "2", "--last", "3"],
            "--last",
            "--trend",
        ),
        (
            &["--trend", ".", "--bus", "0", "--bus", "1"],
            "--bus",
            "--trend",
        ),
        (
            &["--trend", ".", "--count", "--count"],
            "--count",
            "--trend",
        ),
        (
            &["--diff", ".", "--bus", "0", "--bus", "1"],
            "--bus",
            "--diff",
        ),
        (&["--diff", ".", "--json", "--json"], "--json", "--diff"),
    ] {
        let (out, err, code) = run(bad);
        assert_eq!((out.len(), code), (0, Some(2)), "{bad:?}: {err}");
        assert!(
            err.contains(&format!("{option} given more than once for {mode}")),
            "{bad:?}: {err}"
        );
    }
    assert!(!dir.join("a.txt").exists() && !dir.join("b.txt").exists());

    // An unknown option repeated is still reported as unknown.
    let (_, err, code) = run(&["--summary", ".", "--only-failled", "--only-failled"]);
    assert_eq!(code, Some(2));
    assert!(
        err.contains("unknown option \"--only-failled\" for --summary"),
        "{err}"
    );
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_stray_argument_beside_the_summary_path_exits_two_instead_of_being_ignored() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_stray_argument_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // One report path, with option values that are not paths, keeps its exit code.
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--json", "--summary", "."], 1),
        (&["--summary", "01-alpha.json", "--json"], 0),
        (&["--summary", ".", "--match", "alpha", "--names"], 0),
        (
            &[
                "--summary",
                ".",
                "--sort",
                "worst-wait",
                "--top",
                "2",
                "--bus",
                "0",
            ],
            1,
        ),
        (&["--summary", ".", "--out", "stray-ok.txt", "--quiet"], 1),
        (&["--summary", "missing.json"], 2),
        (&["--trend", "01-alpha.json", "02-beta.json"], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
        assert!(!err.contains("unexpected argument"), "{case:?}: {err}");
    }

    // A stray argument exits 2, prints nothing, and names the argument, whether or not it is a report.
    for (case, stray) in [
        (&["--summary", ".", "extra"][..], "extra"),
        (&["--summary", ".", "extra", "--names"], "extra"),
        (&["extra", "--summary", ".", "--count"], "extra"),
        (&["--summary", ".", "01-alpha.json"], "01-alpha.json"),
        (&["--summary", "01-alpha.json", "."], "."),
        (
            &["--summary", ".", "--match", "alpha", "02-beta.json"],
            "02-beta.json",
        ),
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(&format!("unexpected argument {stray:?} for --summary")),
            "{case:?}: {err}"
        );
    }
    assert!(!dir.join("extra").exists());
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn an_out_path_that_is_a_saved_report_exits_two_and_leaves_the_report_unchanged() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_out_report_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };
    let saved = || {
        ["01-alpha.json", "02-beta.json", "03-alpha.json"]
            .map(|n| std::fs::read_to_string(dir.join(n)).unwrap())
    };
    let before = saved();

    // --out to a new file, or again to an earlier --out file, keeps its exit code.
    for (case, code) in [
        (&["--summary", ".", "--out", "s.txt"][..], 1),
        (&["--summary", ".", "--out", "s.txt"], 1),
        (&["--trend", ".", "--json", "--out", "t.txt"], 1),
        (
            &["--diff", "01-alpha.json", "02-beta.json", "--out", "d.txt"],
            1,
        ),
        (&["--summary", "01-alpha.json", "--out", "f.txt"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }
    assert_eq!(saved(), before);

    // --out naming a report it reads exits 2, prints nothing, names the report, and leaves every report as it was.
    for case in [
        &["--summary", ".", "--out", "01-alpha.json"][..],
        &["--summary", ".", "--out", "./02-beta.json", "--quiet"],
        &[
            "--summary",
            "01-alpha.json",
            "--json",
            "--out",
            "01-alpha.json",
        ],
        &["--trend", ".", "--out", "03-alpha.json"],
        &[
            "--trend",
            "01-alpha.json",
            "02-beta.json",
            "--out",
            "02-beta.json",
        ],
        &["--diff", ".", "--out", "02-beta.json"],
        &[
            "--diff",
            "01-alpha.json",
            "03-alpha.json",
            "--out",
            "01-alpha.json",
        ],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("would overwrite the saved report"),
            "{case:?}: {err}"
        );
        assert_eq!(saved(), before, "{case:?}");
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_damaged_report_in_a_directory_exits_two_instead_of_being_skipped() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_damaged_report_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Unrelated or unparsable .json files that do not name the report schema are still skipped.
    std::fs::write(dir.join("notes.json"), "{\"schema\":\"other/1\"").unwrap();
    std::fs::write(
        dir.join("trend.json"),
        r#"{"schema":"control.bench_bringup_trend/1"}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--trend", "."], 1),
        (&["--diff", "."], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A cut-off report exits 2 in every directory mode, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-cut.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","#,
    )
    .unwrap();
    for case in [
        &["--summary", "."][..],
        &["--summary", ".", "--names"],
        &["--trend", "."],
        &["--trend", ".", "--json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-cut.json is a damaged control.bench_bringup/1 report"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_verdict_is_not_pass_or_fail_exits_two_instead_of_counting_as_failed() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_bad_verdict_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    let report = |verdict: &str, waits: &str| {
        format!(
            r#"{{"schema":"control.bench_bringup/1",{verdict}"stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
        )
    };
    for (name, verdict, waits) in [
        ("01-alpha.json", "\"verdict\":\"pass\",", "100,50"),
        ("02-beta.json", "\"verdict\":\"fail\",", "300,900"),
        ("03-alpha.json", "\"verdict\":\"pass\",", "700,200"),
        ("05-legacy.json", "", "400,80"),
    ] {
        std::fs::write(dir.join(name), report(verdict, waits)).unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // pass, fail, and a report with no verdict keep their exit codes.
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "05-legacy.json"], 1),
        (&["--trend", "."], 1),
        (&["--diff", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A verdict that is neither pass nor fail exits 2, prints nothing, and names the file and verdict.
    std::fs::write(
        dir.join("04-odd.json"),
        report("\"verdict\":\"okay\",", "50,50"),
    )
    .unwrap();
    for case in [
        &["--summary", "04-odd.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-odd.json"],
        &["--diff", "01-alpha.json", "04-odd.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-odd.json has verdict \"okay\", not \"pass\" or \"fail\""),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_stages_are_not_an_array_exits_two_instead_of_rendering_no_stages() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_bad_stages_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // A report with no stages field, and one with an empty stages array, keep their exit codes.
    std::fs::write(
        dir.join("05-nostages.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass"}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("06-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "05-nostages.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // stages that are not an array exit 2, print nothing, and name the file.
    std::fs::write(
        dir.join("04-obj.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":{}}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-obj.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-obj.json"],
        &["--diff", "01-alpha.json", "04-obj.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-obj.json has stages an object, not an array"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stages_entry_that_is_not_an_object_exits_two_instead_of_rendering_a_question_mark(
) {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bad_stage_entry_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are objects, or an empty array, keep their exit codes.
    std::fs::write(
        dir.join("06-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stages entry that is not an object exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-entry.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":1.0},"commission"]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-entry.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-entry.json"],
        &["--diff", "01-alpha.json", "04-entry.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-entry.json has a stages entry at index 1 that is not an object"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_jog_worst_wait_is_not_an_array_of_microseconds_exits_two_instead_of_dropping_the_waits(
) {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bad_jog_waits_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with integer jog waits, and a legacy report without them, keep their exit codes.
    std::fs::write(
        dir.join("05-legacy.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (
            &["--summary", "05-legacy.json", "--max-jog-wait-us", "1"],
            0,
        ),
        (&["--summary", ".", "--max-jog-wait-us", "1000"], 1),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // jog_worst_wait_us that is not an array of microseconds exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-bad.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[5000,"x"]}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-bad.json", "--max-jog-wait-us", "1"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-bad.json"],
        &["--diff", "01-alpha.json", "04-bad.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-bad.json has jog_worst_wait_us that is not an array of microseconds"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_bus_ifaces_are_not_an_array_of_names_exits_two_instead_of_losing_bus_names() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bad_bus_ifaces_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with named buses, and a legacy report without bus_ifaces, keep their exit codes.
    std::fs::write(
        dir.join("05-legacy.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[400,80]}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", ".", "--bus", "vcan0", "--names"], 1),
        (&["--summary", "05-legacy.json", "--bus", "0"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // bus_ifaces that is not an array of names exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-bad.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}],"bus_ifaces":"vcan0"}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-bad.json", "--bus", "vcan0"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-bad.json"],
        &["--diff", "01-alpha.json", "04-bad.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-bad.json has bus_ifaces that is not an array of interface names"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_that_has_no_stage_name_exits_two_instead_of_rendering_a_question_mark() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bad_stage_name_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are named, and one with an empty stages array, keep their exit codes.
    std::fs::write(
        dir.join("06-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage with no stage name exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-unnamed.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-unnamed.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-unnamed.json"],
        &["--diff", "01-alpha.json", "04-unnamed.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-unnamed.json has a stage at index 0 with no stage name"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_that_has_no_status_exits_two_instead_of_rendering_a_question_mark() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_bad_stage_status_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages have a status, and one with an empty stages array, keep their exit codes.
    std::fs::write(
        dir.join("06-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage with no status exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-nostatus.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-nostatus.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-nostatus.json"],
        &["--diff", "01-alpha.json", "04-nostatus.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-nostatus.json has a stage at index 0 with no status"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_ms_is_not_a_non_negative_number_exits_two() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_bad_stage_ms_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with numeric stage times, and one whose stage has no ms, keep their exit codes.
    std::fs::write(
        dir.join("06-noms.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-noms.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage ms that is not a non-negative number exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-badms.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[{"stage":"commission","status":"pass","ms":"slow","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-badms.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-badms.json"],
        &["--diff", "01-alpha.json", "04-badms.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-badms.json has a stage at index 0 whose ms is not a non-negative number"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_stop_reason_is_not_a_string_or_null_exits_two() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bad_stop_reason_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stop_reason is a string, null or absent keep their exit codes.
    std::fs::write(
        dir.join("06-nullstop.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":null,"stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-nullstop.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stop_reason that is not a string or null exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-badstop.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":5,"stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-badstop.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-badstop.json"],
        &["--diff", "01-alpha.json", "04-badstop.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-badstop.json has stop_reason that is not a string or null"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_detail_is_not_a_string_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_bad_stage_detail_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stage details are strings, and one whose stage has no detail, keep their exit codes.
    std::fs::write(
        dir.join("06-nodetail.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-nodetail.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail that is not a string exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-baddetail.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":5}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-baddetail.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-baddetail.json"],
        &["--diff", "01-alpha.json", "04-baddetail.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-baddetail.json has a stage at index 0 whose detail is not a string"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_status_is_not_pass_fail_or_skipped_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_unknown_stage_status_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stage statuses are pass or fail, and one whose stage is skipped, keep their exit codes.
    std::fs::write(
        dir.join("06-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-skipped.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage status that is not pass, fail or skipped exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-weird.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"weird","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-weird.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-weird.json"],
        &["--diff", "01-alpha.json", "04-weird.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-weird.json has a stage at index 0 whose status is not \"pass\", \"fail\" or \"skipped\""
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_stage_name_is_empty_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_empty_stage_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are named keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // An empty stage name exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-emptyname.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-emptyname.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-emptyname.json"],
        &["--diff", "01-alpha.json", "04-emptyname.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-emptyname.json has a stage at index 0 whose stage name is empty"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_stage_name_is_blank_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_blank_stage_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are named keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A whitespace-only stage name exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-blankname.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":" ","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-blankname.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-blankname.json"],
        &["--diff", "01-alpha.json", "04-blankname.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-blankname.json has a stage at index 0 whose stage name is blank"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_stage_name_has_leading_or_trailing_whitespace_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_padded_stage_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are named keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage name with leading or trailing whitespace exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-paddedname.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":" commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-paddedname.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-paddedname.json"],
        &["--diff", "01-alpha.json", "04-paddedname.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-paddedname.json has a stage at index 0 whose stage name has leading or trailing whitespace"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_stage_name_is_not_a_bench_bring_up_stage_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_unknown_stage_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages are named keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage name that is not a bench bring-up stage exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-unknownname.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commisssion","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-unknownname.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-unknownname.json"],
        &["--diff", "01-alpha.json", "04-unknownname.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-unknownname.json has a stage at index 0 whose stage name is not a bench bring-up stage"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_stop_reason_is_empty_or_blank_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_blank_stop_reason_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stop_reason is a non-empty string keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // An empty or blank stop_reason exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-emptystop.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-emptystop.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-emptystop.json"],
        &["--diff", "01-alpha.json", "04-emptystop.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-emptystop.json has stop_reason that is empty or blank"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_bus_ifaces_has_an_empty_blank_or_padded_name_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_bad_bus_iface_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose bus_ifaces hold real interface names keep their exit codes.
    std::fs::write(
        dir.join("06-named.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-named.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A bus_ifaces entry that is empty, blank or padded exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-emptybus.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","bus_ifaces":[""],"stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-emptybus.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-emptybus.json"],
        &["--diff", "01-alpha.json", "04-emptybus.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-emptybus.json has bus_ifaces at index 0 that is empty, blank or padded with whitespace"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_stage_name_repeats_an_earlier_stage_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_duplicate_stage_name_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stages each appear once, and one with an empty stages array, keep their exit codes.
    std::fs::write(
        dir.join("06-distinct.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"bench_check","status":"pass","ms":10.0,"detail":"ok"},{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"},{"stage":"home","status":"pass","ms":5.0,"detail":"ok"},{"stage":"move","status":"pass","ms":900.0,"detail":"ok"},{"stage":"safe_stop","status":"pass","ms":2.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-distinct.json"], 0),
        (&["--summary", "07-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage whose name repeats an earlier stage exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-dupstage.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]},{"stage":"commission","status":"fail","ms":1.0,"detail":"x"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-dupstage.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-dupstage.json"],
        &["--diff", "01-alpha.json", "04-dupstage.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-dupstage.json has a stage at index 1 whose stage name repeats an earlier stage"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_bus_ifaces_repeats_an_interface_name_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_duplicate_bus_iface_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose bus_ifaces names are distinct, one with a stage that has no ms, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-noms.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}],"bus_ifaces":["vcan0"]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-noms.json"], 0),
        (&["--summary", "07-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A bus_ifaces list that repeats an interface name exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-dupbus.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}],"bus_ifaces":["vcan0","vcan0"]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-dupbus.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-dupbus.json"],
        &["--diff", "01-alpha.json", "04-dupbus.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-dupbus.json has bus_ifaces at index 1 that repeats an earlier interface name"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_stop_reason_has_leading_or_trailing_whitespace_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_padded_stop_reason_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports whose stop_reason is unpadded, null or absent, one with a stage that has no ms, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-noms.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":null,"stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-noms.json"], 0),
        (&["--summary", "07-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A blank stop_reason keeps its existing message.
    std::fs::write(
        dir.join("08-blankstop.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"  ","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    let (_, err, got) = run(&["--summary", "08-blankstop.json"]);
    assert_eq!(got, Some(2), "{err}");
    assert!(
        err.contains("08-blankstop.json has stop_reason that is empty or blank"),
        "{err}"
    );
    std::fs::remove_file(dir.join("08-blankstop.json")).unwrap();

    // A stop_reason with leading or trailing whitespace exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("04-padstop.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":" completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-padstop.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-padstop.json"],
        &["--diff", "01-alpha.json", "04-padstop.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-padstop.json has stop_reason with leading or trailing whitespace"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_verdict_pass_but_a_failed_stage_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_pass_with_failed_stage_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Passing reports, a failed report, a passing report with a skipped stage, one with a stage that has no ms, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-noms.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("08-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "02-beta.json"], 1),
        (&["--summary", "06-skipped.json"], 0),
        (&["--summary", "07-noms.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A verdict of pass with a failed stage exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-passfail.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"bench_check","status":"pass","ms":10.0,"detail":"ok"},{"stage":"commission","status":"fail","ms":600.0,"detail":"bus 0: jog stopped"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-passfail.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-passfail.json"],
        &["--diff", "01-alpha.json", "04-passfail.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                r#"04-passfail.json has verdict "pass" but a stage at index 1 whose status is "fail""#
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_stage_whose_jog_worst_wait_us_is_empty_exits_two() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_empty_jog_waits_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with jog waits, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-nowaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("08-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage whose jog_worst_wait_us is an empty array exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-emptywaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[]}],"bus_ifaces":["vcan0","vcan1"]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-emptywaits.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-emptywaits.json"],
        &["--diff", "01-alpha.json", "04-emptywaits.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-emptywaits.json has a stage at index 0 whose jog_worst_wait_us is empty"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_jog_worst_wait_us_on_a_stage_other_than_commission_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_jog_waits_off_commission_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with jog waits on commission, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-nowaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","detail":"ok"},{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("08-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // jog_worst_wait_us on a stage other than commission exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-homewaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","ms":5.0,"detail":"ok","jog_worst_wait_us":[100,50]}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-homewaits.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-homewaits.json"],
        &["--diff", "01-alpha.json", "04-homewaits.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-homewaits.json has a stage at index 0 whose jog_worst_wait_us is on a stage other than commission"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_control_character_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_control_char_text_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-nowaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("08-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with a newline exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-detailnl.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok\nX"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-detailnl.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-detailnl.json"],
        &["--diff", "01-alpha.json", "04-detailnl.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "04-detailnl.json has a stage at index 0 whose detail contains a control character"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_file(dir.join("04-detailnl.json")).unwrap();

    // A stop_reason with a newline exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopnl.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\nb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopnl.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopnl.json"],
        &["--diff", "01-alpha.json", "05-stopnl.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopnl.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_report_with_a_key_more_than_once_in_an_object_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_duplicate_json_key_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports naming each key once, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    std::fs::write(
        dir.join("06-nowaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("07-skipped.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
    )
    .unwrap();
    std::fs::write(
        dir.join("08-empty.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
    )
    .unwrap();
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A key named more than once in an object exits 2, prints nothing, and names the file and key.
    std::fs::write(
        dir.join("04-dupkey.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","verdict":"fail","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-dupkey.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-dupkey.json"],
        &["--diff", "01-alpha.json", "04-dupkey.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(r#"04-dupkey.json has the key "verdict" more than once in an object"#),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_trend_of_reports_with_a_very_large_finite_stage_ms_prints_it_as_a_finite_number() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_trend_huge_ms_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for name in ["01-huge.json", "02-huge.json"] {
        std::fs::write(
            dir.join(name),
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":1e308,"detail":"bus 0: fine"}]}"#,
        )
        .unwrap();
    }
    std::fs::write(
        dir.join("03-normal.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}]}"#,
    )
    .unwrap();
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // A normal stage time keeps its one-decimal formatting.
    let (out, err, got) = run(&["--trend", "03-normal.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(
        out.contains("commission   pass 1 fail 0 skipped 0  median 600.0 ms max 600.0 ms"),
        "{out}"
    );

    // A finite stage ms too large to multiply by 10 is printed as a finite number, not as "- ms".
    for case in [
        &["--trend", "01-huge.json"][..],
        &["--trend", "01-huge.json", "02-huge.json"],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(0), "{case:?}: {err}");
        assert!(!out.contains("median - ms"), "{case:?}: {out}");
        assert!(
            out.contains("10000000000000000") && out.contains(".0 ms"),
            "{case:?}: {out}"
        );
    }
    let (out, err, got) = run(&["--trend", "01-huge.json", "--json"]);
    assert_eq!(got, Some(0), "{err}");
    let trend: serde_json::Value = serde_json::from_str(&out).unwrap();
    assert_eq!(trend["stages"][0]["median_ms"], serde_json::json!(1e308));
    assert_eq!(trend["stages"][0]["max_ms"], serde_json::json!(1e308));
    std::fs::remove_dir_all(&base).unwrap();
}

#[test]
fn a_diff_with_a_very_large_finite_stage_ms_prints_the_delta_as_a_finite_number() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_diff_huge_ms_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, ms) in [
        ("01-normal.json", "600.0"),
        ("02-later.json", "650.5"),
        ("03-huge.json", "1e308"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":{ms},"detail":"bus 0: fine"}}]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Normal stage times keep their one-decimal delta.
    let (out, err, got) = run(&["--diff", "01-normal.json", "02-later.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(
        out.contains("commission   pass -> pass (unchanged) +50.5 ms"),
        "{out}"
    );

    // A finite delta too large to multiply by 10 is printed as a finite number, not as +0.0 ms.
    let (out, err, got) = run(&["--diff", "01-normal.json", "03-huge.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(
        !out.contains("(unchanged) +0.0 ms"),
        "huge delta printed as zero: {out}"
    );
    assert!(out.contains("(unchanged) +10000000000000000"), "{out}");
    let (out, err, got) = run(&["--diff", "03-huge.json", "01-normal.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(out.contains("(unchanged) -10000000000000000"), "{out}");
    let (out, err, got) = run(&["--diff", "01-normal.json", "03-huge.json", "--json"]);
    assert_eq!(got, Some(0), "{err}");
    let diff: serde_json::Value = serde_json::from_str(&out).unwrap();
    assert!(
        diff["stages"][0]["ms_delta"]
            .as_f64()
            .is_some_and(|d| d > 1e307),
        "{diff}"
    );
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup text output prints a stage ms of -0.0 (or -0) as 0.0, not -0.0: the --summary stage line, the --trend median and max, and the --diff ms delta, which exits 0; positive values and negative deltas keep their sign and one decimal.
#[test]
fn a_stage_ms_of_negative_zero_prints_as_zero_in_text() {
    let base = std::env::temp_dir().join(format!("qrcl_bench_neg_zero_ms_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, ms) in [
        ("01-negzero.json", "-0.0"),
        ("02-negzero-int.json", "-0"),
        ("03-zero.json", "0.0"),
        ("04-normal.json", "600.0"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":{ms},"detail":"bus 0: fine"}}]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            String::from_utf8_lossy(&out.stdout).into_owned(),
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // A negative zero duration is accepted and printed as 0.0 in the summary, trend and diff.
    for file in ["01-negzero.json", "02-negzero-int.json"] {
        let (out, err, got) = run(&["--summary", file]);
        assert_eq!(got, Some(0), "{file}: {err}");
        assert!(
            out.contains(" 0.0 ms") && !out.contains("-0.0 ms"),
            "{file}: {out}"
        );
        let (out, err, got) = run(&["--trend", file]);
        assert_eq!(got, Some(0), "{file}: {err}");
        assert!(
            out.contains("median 0.0 ms max 0.0 ms") && !out.contains("-0.0"),
            "{file}: {out}"
        );
        let (out, err, got) = run(&["--diff", "03-zero.json", file]);
        assert_eq!(got, Some(0), "{file}: {err}");
        assert!(
            out.contains("(unchanged) +0.0 ms") && !out.contains("-0.0 ms"),
            "{file}: {out}"
        );
    }

    // Positive times and a negative delta keep their sign and one decimal.
    let (out, err, got) = run(&["--summary", "04-normal.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(out.contains("600.0 ms"), "{out}");
    let (out, err, got) = run(&["--diff", "04-normal.json", "03-zero.json"]);
    assert_eq!(got, Some(0), "{err}");
    assert!(out.contains("-600.0 ms"), "{out}");
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose commission jog_worst_wait_us lists more buses than its bus_ifaces, with exit 2, no stdout and a message naming the file and stage index; waits equal to or fewer than bus_ifaces, waits with no bus_ifaces, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_jog_worst_wait_us_lists_more_buses_than_bus_ifaces_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_jog_waits_beyond_bus_ifaces_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Fewer waits than bus_ifaces, waits with no bus_ifaces, no jog_worst_wait_us with a stage that has no ms, a passing report with a skipped stage, and an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-fewer.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100]}],"bus_ifaces":["vcan0","vcan1"]}"#,
        ),
        (
            "07-nobus.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50,7]}]}"#,
        ),
        (
            "08-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","detail":"ok"},{"stage":"commission","status":"pass","detail":"bus 0: fine"}],"bus_ifaces":["vcan0"]}"#,
        ),
        (
            "09-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "10-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-fewer.json"], 0),
        (&["--summary", "07-nobus.json"], 0),
        (&["--summary", "08-nowaits.json"], 0),
        (&["--summary", "09-skipped.json"], 0),
        (&["--summary", "10-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // jog_worst_wait_us with more buses than bus_ifaces exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-extrabus.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50,7]}],"bus_ifaces":["vcan0","vcan1"]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-extrabus.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-extrabus.json"],
        &["--diff", "01-alpha.json", "04-extrabus.json"],
        &["--diff", "04-extrabus.json", "01-alpha.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-extrabus.json has a stage at index 0 whose jog_worst_wait_us lists more buses than bus_ifaces"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose skipped commission stage carries jog_worst_wait_us, with exit 2, no stdout and a message naming the file and stage index; jog waits on a commission stage that ran, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_with_jog_worst_wait_us_on_a_skipped_commission_stage_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_jog_waits_on_skipped_commission_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Jog waits on a commission stage that failed, a skipped commission stage with no jog_worst_wait_us, no jog_worst_wait_us with a stage that has no ms, a passing report with a skipped stage, and an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-failed.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":"completed","stages":[{"stage":"commission","status":"fail","ms":600.0,"detail":"bus 0: stopped","jog_worst_wait_us":[100,50]}],"bus_ifaces":["vcan0","vcan1"]}"#,
        ),
        (
            "07-skipcomm.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":"completed","stages":[{"stage":"bench_check","status":"fail","ms":10.0,"detail":"late"},{"stage":"commission","status":"skipped","ms":0.0,"detail":"an earlier stage did not pass"}]}"#,
        ),
        (
            "08-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","detail":"ok"},{"stage":"commission","status":"pass","detail":"bus 0: fine"}],"bus_ifaces":["vcan0"]}"#,
        ),
        (
            "09-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "10-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-failed.json"], 1),
        (&["--summary", "07-skipcomm.json"], 1),
        (&["--summary", "08-nowaits.json"], 0),
        (&["--summary", "09-skipped.json"], 0),
        (&["--summary", "10-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // jog_worst_wait_us on a skipped commission stage exits 2, prints nothing, and names the file and index.
    std::fs::write(
        dir.join("04-skipwaits.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"fail","stop_reason":"completed","stages":[{"stage":"bench_check","status":"fail","ms":10.0,"detail":"late"},{"stage":"commission","status":"skipped","ms":0.0,"detail":"an earlier stage did not pass","jog_worst_wait_us":[100,50]}],"bus_ifaces":["vcan0","vcan1"]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "04-skipwaits.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "04-skipwaits.json"],
        &["--diff", "01-alpha.json", "04-skipwaits.json"],
        &["--diff", "04-skipwaits.json", "01-alpha.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("04-skipwaits.json has a stage at index 1 whose jog_worst_wait_us is on a skipped commission stage"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose bus_ifaces names an interface no Linux system can have (over 15 bytes, "." or "..", or containing "/", ":", a space or a NUL), with exit 2, no stdout and a message naming the file and index; a 15-byte name, an empty bus_ifaces array, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_bus_ifaces_names_an_invalid_linux_interface_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_invalid_bus_iface_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // A 15-byte bus_ifaces name, an empty bus_ifaces array, no jog_worst_wait_us with a stage that has no ms, a passing report with a skipped stage, and an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-len15.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}],"bus_ifaces":["vcan01234567890","vcan1"]}"#,
        ),
        (
            "07-emptybus.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}],"bus_ifaces":[]}"#,
        ),
        (
            "08-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","detail":"ok"},{"stage":"commission","status":"pass","detail":"bus 0: fine"}],"bus_ifaces":["vcan0"]}"#,
        ),
        (
            "09-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "10-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-len15.json"], 0),
        (&["--summary", "07-emptybus.json"], 0),
        (&["--summary", "08-nowaits.json"], 0),
        (&["--summary", "09-skipped.json"], 0),
        (&["--summary", "10-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A bus_ifaces name that is not a valid Linux interface name exits 2, prints nothing, and names the file and index.
    for bad in [
        r"vcan/0",
        "vcan:0",
        "vc an0",
        ".",
        "..",
        "vcan012345678901",
        r"vcan0\u0000",
    ] {
        std::fs::write(
            dir.join("04-badiface.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}}],"bus_ifaces":["{bad}","vcan1"]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-badiface.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-badiface.json"],
            &["--diff", "01-alpha.json", "04-badiface.json"],
            &["--diff", "04-badiface.json", "01-alpha.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{bad} {case:?}: {err}");
            assert!(out.is_empty(), "{bad} {case:?}");
            assert!(
                err.contains("04-badiface.json has bus_ifaces at index 0 that is not a valid Linux interface name"),
                "{bad} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains U+2028 LINE SEPARATOR or U+2029 PARAGRAPH SEPARATOR, with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_unicode_line_separator_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_unicode_line_separator_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with U+2028 or U+2029 exits 2, prints nothing, and names the file and index.
    for sep in [r"\u2028", r"\u2029"] {
        std::fs::write(
            dir.join("04-detaills.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detaills.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detaills.json"],
            &["--diff", "01-alpha.json", "04-detaills.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detaills.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detaills.json")).unwrap();

    // A stop_reason with U+2028 exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopls.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u2028b","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopls.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopls.json"],
        &["--diff", "01-alpha.json", "05-stopls.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopls.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains a bidi override or isolate (U+202A..U+202E, U+2066..U+2069), with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_bidi_override_exits_two() {
    let base =
        std::env::temp_dir().join(format!("qrcl_bench_bidi_override_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with a bidi override or isolate exits 2, prints nothing, and names the file and index.
    for sep in [
        r"\u202a", r"\u202b", r"\u202c", r"\u202d", r"\u202e", r"\u2066", r"\u2067", r"\u2068",
        r"\u2069",
    ] {
        std::fs::write(
            dir.join("04-detailbidi.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detailbidi.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detailbidi.json"],
            &["--diff", "01-alpha.json", "04-detailbidi.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detailbidi.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detailbidi.json")).unwrap();

    // A stop_reason with U+202E RIGHT-TO-LEFT OVERRIDE exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopbidi.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u202eb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopbidi.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopbidi.json"],
        &["--diff", "01-alpha.json", "05-stopbidi.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopbidi.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose bus_ifaces name contains a hidden character (a control character such as escape or DEL, or an invisible format character such as a bidi override, zero-width space or BOM), with exit 2, no stdout and a message naming the file and index; plain names, a 15-byte name, an empty bus_ifaces array, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_bus_ifaces_name_contains_a_hidden_character_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_hidden_bus_iface_char_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // A 15-byte bus_ifaces name, an empty bus_ifaces array, no jog_worst_wait_us with a stage that has no ms, a passing report with a skipped stage, and an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-len15.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}],"bus_ifaces":["vcan01234567890","vcan1"]}"#,
        ),
        (
            "07-emptybus.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine"}],"bus_ifaces":[]}"#,
        ),
        (
            "08-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"pass","detail":"ok"},{"stage":"commission","status":"pass","detail":"bus 0: fine"}],"bus_ifaces":["vcan0"]}"#,
        ),
        (
            "09-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "10-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "06-len15.json"], 0),
        (&["--summary", "07-emptybus.json"], 0),
        (&["--summary", "08-nowaits.json"], 0),
        (&["--summary", "09-skipped.json"], 0),
        (&["--summary", "10-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A bus_ifaces name containing a hidden character exits 2, prints nothing, and names the file and index.
    for bad in [
        r"vcan0\u001b",
        r"vcan0\u007f",
        r"vcan0\u202e",
        r"vcan0\u200b",
        r"\ufeffvcan0",
        r"vcan0\u00ad",
    ] {
        std::fs::write(
            dir.join("04-hiddeniface.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[100,50]}}],"bus_ifaces":["{bad}","vcan1"]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-hiddeniface.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-hiddeniface.json"],
            &["--diff", "01-alpha.json", "04-hiddeniface.json"],
            &["--diff", "04-hiddeniface.json", "01-alpha.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{bad} {case:?}: {err}");
            assert!(out.is_empty(), "{bad} {case:?}");
            assert!(
                err.contains("04-hiddeniface.json has bus_ifaces at index 0 that is not a valid Linux interface name"),
                "{bad} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains an invisible format character (zero-width space, BOM, soft hyphen, word joiner or a directional mark), with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_an_invisible_format_character_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_invisible_format_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with an invisible format character exits 2, prints nothing, and names the file and index.
    for sep in [r"\u200b", r"\ufeff", r"\u00ad", r"\u2060", r"\u200e"] {
        std::fs::write(
            dir.join("04-detailinvis.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detailinvis.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detailinvis.json"],
            &["--diff", "01-alpha.json", "04-detailinvis.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detailinvis.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detailinvis.json")).unwrap();

    // A stop_reason with U+200B ZERO WIDTH SPACE exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopinvis.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u200bb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopinvis.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopinvis.json"],
        &["--diff", "01-alpha.json", "05-stopinvis.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopinvis.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains a deprecated invisible format character (U+206A..U+206F, such as inhibit symmetric swapping or nominal digit shapes), with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_deprecated_format_character_exits_two() {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_deprecated_format_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with a deprecated format character exits 2, prints nothing, and names the file and index.
    for sep in [
        r"\u206a", r"\u206b", r"\u206c", r"\u206d", r"\u206e", r"\u206f",
    ] {
        std::fs::write(
            dir.join("04-detaildeprecated.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detaildeprecated.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detaildeprecated.json"],
            &["--diff", "01-alpha.json", "04-detaildeprecated.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detaildeprecated.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detaildeprecated.json")).unwrap();

    // A stop_reason with U+206F NOMINAL DIGIT SHAPES exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopdeprecated.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u206fb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopdeprecated.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopdeprecated.json"],
        &["--diff", "01-alpha.json", "05-stopdeprecated.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains(
                "05-stopdeprecated.json has stop_reason that contains a control character"
            ),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains an invisible format character such as U+180E MONGOLIAN VOWEL SEPARATOR or an interlinear annotation character (U+FFF9..U+FFFB), with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_mongolian_vowel_separator_or_interlinear_annotation_character_exits_two(
) {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_mongolian_annotation_format_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with U+180E or an interlinear annotation character exits 2, prints nothing, and names the file and index.
    for sep in [r"\u180e", r"\ufff9", r"\ufffa", r"\ufffb"] {
        std::fs::write(
            dir.join("04-detailmongolian.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detailmongolian.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detailmongolian.json"],
            &["--diff", "01-alpha.json", "04-detailmongolian.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detailmongolian.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detailmongolian.json")).unwrap();

    // A stop_reason with U+180E MONGOLIAN VOWEL SEPARATOR exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopmongolian.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u180eb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopmongolian.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopmongolian.json"],
        &["--diff", "01-alpha.json", "05-stopmongolian.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopmongolian.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains an invisible format character such as an Arabic number sign (U+0600..U+0605), a tag character (U+E0001, U+E0020..U+E007F) or a musical format character (U+1D173..U+1D17A), with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_an_arabic_number_sign_tag_or_musical_format_character_exits_two(
) {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_tag_musical_format_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with an Arabic number sign, a tag character or a musical format character exits 2, prints nothing, and names the file and index.
    for sep in [
        r"\u0600",
        r"\u0605",
        r"\udb40\udc01",
        r"\udb40\udc41",
        r"\udb40\udc7f",
        r"\ud834\udd73",
        r"\ud834\udd7a",
    ] {
        std::fs::write(
            dir.join("04-detailtags.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detailtags.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detailtags.json"],
            &["--diff", "01-alpha.json", "04-detailtags.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detailtags.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detailtags.json")).unwrap();

    // A stop_reason with U+E0001 LANGUAGE TAG exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stoptags.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\udb40\udc01b","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stoptags.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stoptags.json"],
        &["--diff", "01-alpha.json", "05-stoptags.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stoptags.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}

/// bench_bringup offline --summary, --trend and --diff reject a report whose stage detail or stop_reason contains one of the remaining invisible format characters, such as U+06DD, U+070F, a Kaithi number sign, an Egyptian hieroglyph format control or a shorthand format control, with exit 2, no stdout and the existing control-character message naming the file (and stage index); ordinary single-line text, no jog_worst_wait_us, a stage with no ms, a passing report with a skipped stage and an empty stages array keep their exit codes.
#[test]
fn a_report_whose_stage_detail_or_stop_reason_contains_a_remaining_invisible_format_character_exits_two(
) {
    let base = std::env::temp_dir().join(format!(
        "qrcl_bench_remaining_format_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&base);
    let dir = base.join("mixed");
    std::fs::create_dir_all(&dir).unwrap();
    let mut example = std::env::current_exe().unwrap();
    example.pop();
    if example.ends_with("deps") {
        example.pop();
    }
    let example = example.join("examples/bench_bringup");
    for (name, verdict, waits) in [
        ("01-alpha.json", "pass", "100,50"),
        ("02-beta.json", "fail", "300,900"),
        ("03-alpha.json", "pass", "700,200"),
    ] {
        std::fs::write(
            dir.join(name),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"{verdict}","stop_reason":"completed","stages":[{{"stage":"commission","status":"{verdict}","ms":600.0,"detail":"bus 0: fine","jog_worst_wait_us":[{waits}]}}],"bus_ifaces":["vcan0","vcan1"]}}"#
            ),
        )
        .unwrap();
    }
    let run = |args: &[&str]| {
        let out = std::process::Command::new(&example)
            .args(args)
            .current_dir(&dir)
            .output()
            .expect("run bench_bringup");
        (
            out.stdout,
            String::from_utf8_lossy(&out.stderr).into_owned(),
            out.status.code(),
        )
    };

    // Reports with single-line details, one with no jog_worst_wait_us and a stage that has no ms, one passing report with a skipped stage, and one with an empty stages array keep their exit codes.
    for (name, body) in [
        (
            "06-nowaits.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"commission","status":"pass","detail":"bus 0: fine"}]}"#,
        ),
        (
            "07-skipped.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{"stage":"home","status":"skipped","ms":0.0,"detail":"not reached"}]}"#,
        ),
        (
            "08-empty.json",
            r#"{"schema":"control.bench_bringup/1","verdict":"pass","stages":[]}"#,
        ),
    ] {
        std::fs::write(dir.join(name), body).unwrap();
    }
    for (case, code) in [
        (&["--summary", "."][..], 1),
        (&["--summary", "01-alpha.json"], 0),
        (&["--summary", "06-nowaits.json"], 0),
        (&["--summary", "07-skipped.json"], 0),
        (&["--summary", "08-empty.json"], 0),
        (&["--trend", "."], 1),
        (&["--diff", "01-alpha.json", "03-alpha.json"], 0),
    ] {
        let (_, err, got) = run(case);
        assert_eq!(got, Some(code), "{case:?}: {err}");
    }

    // A stage detail with one of the remaining invisible format characters exits 2, prints nothing, and names the file and index.
    for sep in [
        r"\u06dd",
        r"\u070f",
        r"\u0890",
        r"\u0891",
        r"\u08e2",
        r"\ud804\udcbd",
        r"\ud804\udccd",
        r"\ud80d\udc30",
        r"\ud80d\udc3f",
        r"\ud82f\udca0",
        r"\ud82f\udca3",
    ] {
        std::fs::write(
            dir.join("04-detailremaining.json"),
            format!(
                r#"{{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"completed","stages":[{{"stage":"commission","status":"pass","ms":600.0,"detail":"ok{sep}X"}}]}}"#
            ),
        )
        .unwrap();
        for case in [
            &["--summary", "04-detailremaining.json"][..],
            &["--summary", "."],
            &["--trend", "."],
            &["--trend", "01-alpha.json", "04-detailremaining.json"],
            &["--diff", "01-alpha.json", "04-detailremaining.json"],
            &["--diff", "."],
        ] {
            let (out, err, got) = run(case);
            assert_eq!(got, Some(2), "{sep} {case:?}: {err}");
            assert!(out.is_empty(), "{sep} {case:?}");
            assert!(
                err.contains("04-detailremaining.json has a stage at index 0 whose detail contains a control character"),
                "{sep} {case:?}: {err}"
            );
        }
    }
    std::fs::remove_file(dir.join("04-detailremaining.json")).unwrap();

    // A stop_reason with U+06DD ARABIC END OF AYAH exits 2, prints nothing, and names the file.
    std::fs::write(
        dir.join("05-stopremaining.json"),
        r#"{"schema":"control.bench_bringup/1","verdict":"pass","stop_reason":"a\u06ddb","stages":[{"stage":"commission","status":"pass","ms":600.0,"detail":"ok"}]}"#,
    )
    .unwrap();
    for case in [
        &["--summary", "05-stopremaining.json"][..],
        &["--summary", "."],
        &["--trend", "."],
        &["--trend", "01-alpha.json", "05-stopremaining.json"],
        &["--diff", "01-alpha.json", "05-stopremaining.json"],
        &["--diff", "."],
    ] {
        let (out, err, got) = run(case);
        assert_eq!(got, Some(2), "{case:?}: {err}");
        assert!(out.is_empty(), "{case:?}");
        assert!(
            err.contains("05-stopremaining.json has stop_reason that contains a control character"),
            "{case:?}: {err}"
        );
    }
    std::fs::remove_dir_all(&base).unwrap();
}
