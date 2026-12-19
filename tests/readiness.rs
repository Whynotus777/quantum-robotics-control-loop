//! Runs the readiness check over the in-memory ODrive simulation: a healthy rig passes every proved item, and a rig whose encoder feedback has stopped fails the feedback and watchdog items and is not ready.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{sim_flat_endpoints_json, SimOdrive, SimOdriveConfig};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{Options, Site};
use quantum_control_core::readiness::{
    check, plan, render, render_json, safe_to_run, status, timing_verdict, Config, Row, Verdict,
};
use quantum_control_core::sim::shared_plant;
use quantum_control_core::stats::StatsSummary;
use std::time::Duration;

struct Mem(MemHub);

impl Site for Mem {
    type Rx = MemBus;
    type Tx = MemBus;
    type Clk = SystemClock;
    fn rx(&self) -> Result<MemBus, String> {
        Ok(self.0.endpoint())
    }
    fn pair(&self) -> Result<(MemBus, MemBus), String> {
        Ok((self.0.endpoint(), self.0.endpoint()))
    }
    fn clock(&self) -> SystemClock {
        SystemClock::default()
    }
}

/// The checklist over the in-memory sim: 'mute_feedback' silences the encoder stream from the start, 'stop_after' silences every frame after that much simulated drive time, 'error' puts an Axis_Error word on every axis.
fn rig_with(
    rtr: bool,
    mute_feedback: bool,
    allow_motion: bool,
    stop_after: Option<(Duration, &[usize])>,
    error: u32,
) -> Vec<Row> {
    let hub = MemHub::new();
    // With its feedback muted a drive sends only 100 ms heartbeats, so where the listen ends falls 0-100 ms after the last one; a heartbeat every 10 ms keeps that inside the 50 ms frame gap, and a heartbeat the sim sends late by more than that still reads as silence.
    let sim = SimOdriveConfig {
        heartbeat_period: if mute_feedback {
            Duration::from_millis(10)
        } else {
            SimOdriveConfig::default().heartbeat_period
        },
        ..SimOdriveConfig::default()
    };
    let drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        sim,
    );
    if mute_feedback {
        (0..3).for_each(|a| drives.mute_estimates(a, true));
    }
    (0..3).for_each(|a| drives.inject_axis_error(a, error));
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).unwrap_or_else(|e| panic!("{e:?}"));
    let cfg = Config {
        observe: Duration::from_millis(600),
        hz: 250.0,
        allow_motion,
        get_error_rtr: rtr,
        ..Config::default()
    };
    let opts = Options {
        scan_seconds: 0.5,
        hz: 250.0,
        endpoints: Some(sim_flat_endpoints_json()),
        ..Options::default()
    };
    let drives = &drives;
    // 'stop_after' counts simulated drive time, not wall time: the drives go quiet once they have sent as many estimates as 'after' holds at the 10 ms estimate period, however late the sim thread or this thread is scheduled.
    let quiet_after = stop_after.map(|(after, dying)| {
        let per_axis = after.as_millis() / SimOdriveConfig::default().estimate_period.as_millis();
        (u64::try_from(per_axis).unwrap() * 3, dying)
    });
    let done = std::sync::atomic::AtomicBool::new(false);
    let done = &done;
    let rows = std::thread::scope(|s| {
        if let Some((estimates, dying)) = quiet_after {
            s.spawn(move || {
                while drives.stats().estimates_sent < estimates
                    && !done.load(std::sync::atomic::Ordering::Relaxed)
                {
                    std::thread::sleep(Duration::from_millis(1));
                }
                dying.iter().for_each(|&a| {
                    drives.mute_heartbeats(a, true);
                    drives.mute_estimates(a, true);
                });
            });
        }
        let rows = check(&Mem(hub), &layout, &cfg, &opts, "mem");
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        rows
    });
    print!("{}", render(&rows));
    rows
}

fn rig(
    mute_feedback: bool,
    allow_motion: bool,
    stop_after: Option<(Duration, &[usize])>,
    error: u32,
) -> Vec<Row> {
    rig_with(false, mute_feedback, allow_motion, stop_after, error)
}

fn row<'a>(rows: &'a [Row], item: &str) -> &'a Row {
    rows.iter()
        .find(|r| r.item == item)
        .unwrap_or_else(|| panic!("no row {item}"))
}

#[test]
fn a_healthy_rig_passes_every_proved_item_and_lists_the_open_hardware_questions_as_unknown() {
    let rows = rig(false, true, None, 0);
    for item in [
        "heartbeat and axis state",
        "drive error fields (Get_Error)",
        "encoder feedback rate and age",
        "drive keeps sending (drive-side silence)",
        "safe stop within its decel limit",
        "watchdog trips when feedback stops",
    ] {
        assert_eq!(
            row(&rows, item).verdict,
            Verdict::Pass,
            "{item}: {}",
            row(&rows, item).detail
        );
    }
    // Timing is this host's own and may fail on a loaded machine; it is reported, not asserted.
    for item in [
        "ODrive model",
        "e-stop cuts DC power",
        "encoder index wired",
    ] {
        assert_eq!(row(&rows, item).verdict, Verdict::Unknown, "{item}");
        assert!(row(&rows, item).detail.contains("not set"), "{item}");
    }
}

#[test]
fn feedback_that_stops_fails_the_feedback_and_watchdog_items_and_the_rig_is_not_ready() {
    let rows = rig(true, false, None, 0);
    assert_eq!(
        row(&rows, "heartbeat and axis state").verdict,
        Verdict::Pass,
        "heartbeats still flow"
    );
    assert_eq!(
        row(&rows, "encoder feedback rate and age").verdict,
        Verdict::Fail
    );
    assert_eq!(
        row(&rows, "watchdog trips when feedback stops").verdict,
        Verdict::Fail
    );
    assert_eq!(
        row(&rows, "safe stop within its decel limit").verdict,
        Verdict::Unknown,
        "motion not allowed"
    );
    assert!(!safe_to_run(&rows));
}

#[test]
fn a_drive_that_goes_quiet_mid_listen_fails_the_silence_item_apart_from_the_software_freeze() {
    let rows = rig(
        false,
        false,
        Some((Duration::from_millis(250), &[0, 1, 2])),
        0,
    );
    let silence = row(&rows, "drive keeps sending (drive-side silence)");
    assert_eq!(silence.verdict, Verdict::Fail);
    assert!(
        silence.detail.contains("the drive side is silent"),
        "{}",
        silence.detail
    );
    assert_eq!(
        row(&rows, "watchdog trips when feedback stops").verdict,
        Verdict::Fail,
        "the drive's own silence is not the software freeze"
    );
    // Feedback alone stopping is named as that, not as a silent drive.
    let rows = rig(true, false, None, 0);
    assert!(row(&rows, "drive keeps sending (drive-side silence)")
        .detail
        .contains("heartbeats continue but feedback has been silent"));
}

#[test]
fn an_axis_error_is_printed_decoded_and_fails_the_heartbeat_item() {
    let rows = rig(false, false, None, 0x0200_0000 | 0x2000 | 0x80);
    let beat = row(&rows, "heartbeat and axis state");
    assert_eq!(beat.verdict, Verdict::Fail);
    for text in ["MOTOR_OVER_TEMP", "ESTOP_REQUESTED", "unnamed bits 0x80"] {
        assert!(beat.detail.contains(text), "{text}: {}", beat.detail);
    }
}

#[test]
fn one_drive_dying_while_the_others_keep_the_bus_busy_is_named_silent_and_the_others_are_not() {
    let rows = rig(false, false, Some((Duration::from_millis(250), &[1])), 0);
    let silence = row(&rows, "drive keeps sending (drive-side silence)");
    assert_eq!(silence.verdict, Verdict::Fail);
    assert!(
        silence.detail.contains("node 2: the drive side is silent"),
        "{}",
        silence.detail
    );
    assert!(
        silence.detail.contains("node 1: sending") && silence.detail.contains("node 3: sending"),
        "{}",
        silence.detail
    );
    let errors = row(&rows, "drive error fields (Get_Error)");
    assert_eq!(errors.verdict, Verdict::Fail);
    assert!(
        errors.detail.contains("node 2: no reply"),
        "{}",
        errors.detail
    );
    assert!(
        errors.detail.contains("node 1: active errors none"),
        "{}",
        errors.detail
    );
}

#[test]
fn get_error_reads_and_decodes_the_drive_error_fields() {
    let rows = rig(false, false, None, 0x0200_0000 | 0x2000 | 0x80);
    let errors = row(&rows, "drive error fields (Get_Error)");
    assert_eq!(errors.verdict, Verdict::Fail);
    for text in [
        "active errors 0x2002080 = MOTOR_OVER_TEMP | ESTOP_REQUESTED (unnamed bits 0x80)",
        "disarm reason",
    ] {
        assert!(errors.detail.contains(text), "{text}: {}", errors.detail);
    }
    assert_eq!(
        row(
            &rig(false, false, None, 0),
            "drive error fields (Get_Error)"
        )
        .verdict,
        Verdict::Pass
    );
}

#[test]
fn the_timing_verdict_passes_a_healthy_idle_loop_and_fails_a_stalled_host() {
    let probe = |lateness: [u64; 5], wake_max_us: f64| StatsSummary {
        cycles: 3000,
        lateness,
        wake_max_all_us: wake_max_us,
        ..StatsSummary::default()
    };
    assert!(
        timing_verdict(&probe([2990, 8, 2, 0, 0], 180.0)).0,
        "0.33% late, worst 180 us"
    );
    let (ok, why) = timing_verdict(&probe([2999, 0, 0, 0, 1], 6600.0));
    assert!(
        !ok && why.contains("worst wake 6600 us"),
        "one 6.6 ms stall (a ppoll that woke late): {why}"
    );
    assert!(
        !timing_verdict(&probe([2800, 150, 50, 0, 0], 400.0)).0,
        "a host whose wakes are routinely late"
    );
    assert!(
        !timing_verdict(&StatsSummary::default()).0,
        "no cycles proves nothing"
    );
}

/// The per-node texts of a row's detail ("node N: ..."), in node order.
fn per_node(detail: &str) -> Vec<&str> {
    detail
        .split("; ")
        .filter(|s| s.starts_with("node"))
        .collect()
}

#[test]
fn only_the_dead_drive_fails_the_feedback_item_and_the_healthy_ones_pass_it() {
    // Judged against the end of the listen, not against the time the later items (the Get_Error wait) took.
    let rows = rig(false, false, Some((Duration::from_millis(250), &[1])), 0);
    let detail = &row(&rows, "encoder feedback rate and age").detail;
    let nodes = per_node(detail);
    assert_eq!(nodes.len(), 3, "{detail}");
    assert!(!nodes[0].contains("below the floor"), "{detail}");
    assert!(nodes[1].contains("below the floor"), "{detail}");
    assert!(!nodes[2].contains("below the floor"), "{detail}");
}

#[test]
fn get_error_is_answered_in_either_framing() {
    for rtr in [false, true] {
        let rows = rig_with(rtr, false, false, None, 0x0200_0000);
        let errors = row(&rows, "drive error fields (Get_Error)");
        assert!(
            errors.detail.contains("ESTOP_REQUESTED"),
            "rtr {rtr}: {}",
            errors.detail
        );
        assert!(
            !errors.detail.contains("no reply"),
            "rtr {rtr}: {}",
            errors.detail
        );
    }
}

#[test]
fn the_json_report_carries_every_item_and_the_overall_verdict() {
    let rows = rig(true, false, None, 0);
    let v: serde_json::Value = serde_json::from_str(&render_json(&rows)).expect("valid json");
    assert_eq!(v["schema"], "control.readiness/1");
    assert_eq!(v["safe_to_run"], false);
    let items = v["items"].as_array().expect("items");
    assert_eq!(items.len(), rows.len());
    let feedback = items
        .iter()
        .find(|i| i["item"] == "encoder feedback rate and age")
        .expect("feedback");
    assert_eq!(feedback["verdict"], "fail");
    assert!(items.iter().any(|i| i["verdict"] == "unknown"));
}

#[test]
fn the_timing_item_says_what_else_was_running() {
    let detail = quantum_control_core::readiness::timing_row().detail;
    for text in [
        "probe ran before the listen and any motion",
        "other threads in this process",
        "load average",
    ] {
        assert!(detail.contains(text), "{text}: {detail}");
    }
}

#[test]
fn the_dry_run_plan_names_each_nodes_ids_and_what_would_move_without_a_bus() {
    let layout = Layout::parse(
        "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 kp=20 kd=1 torque=1\njoint 1 odrive id=3 mode=torque bus=0 hz=500 kp=20 kd=1 torque=1\n",
    )
    .unwrap();
    let text = plan(&layout, &Config::default(), "can0");
    for want in [
        "node 1: heartbeat 0x021, encoder feedback 0x029, Get_Error request 0x023 (remote frame)",
        "node 3: heartbeat 0x061",
        "nothing moves",
        "UNKNOWN e-stop cuts DC power",
    ] {
        assert!(text.contains(want), "{want:?} missing from:\n{text}");
    }
    let moving = plan(
        &layout,
        &Config {
            allow_motion: true,
            get_error_rtr: false,
            ..Config::default()
        },
        "can0",
    );
    assert!(
        moving.contains("MOVE") && moving.contains("(data frame)"),
        "{moving}"
    );
}

#[test]
fn the_json_report_derives_ready_not_ready_and_fail_from_the_proved_items() {
    let row = |item, verdict| Row {
        item,
        verdict,
        detail: "d\"q".into(),
    };
    let parse = |rows: &[Row]| -> serde_json::Value {
        serde_json::from_str(&render_json(rows)).expect("valid json")
    };
    let proved = |safe_stop, feedback| {
        let mut rows: Vec<Row> = [
            "heartbeat and axis state",
            "drive error fields (Get_Error)",
            "encoder feedback rate and age",
            "drive keeps sending (drive-side silence)",
            "safe stop within its decel limit",
            "watchdog trips when feedback stops",
            "loop timing against the preflight thresholds",
        ]
        .into_iter()
        .map(|i| row(i, Verdict::Pass))
        .collect();
        rows[4].verdict = safe_stop;
        rows[2].verdict = feedback;
        rows.push(row("ODrive model", Verdict::Unknown));
        rows
    };
    let v = parse(&proved(Verdict::Pass, Verdict::Pass));
    assert_eq!(v["status"], "ready");
    assert_eq!(
        v["summary"],
        serde_json::json!({"pass": 7, "fail": 0, "unknown": 1})
    );
    assert_eq!(v["checks"][7]["name"], "ODrive model");
    assert_eq!(v["checks"][7]["status"], "unknown");
    assert_eq!(v["checks"][0]["detail"], "d\"q");

    let not_ready = proved(Verdict::Unknown, Verdict::Pass);
    assert_eq!(status(&not_ready), "not_ready");
    assert_eq!(parse(&not_ready)["status"], "not_ready");

    let failed = proved(Verdict::Unknown, Verdict::Fail);
    let v = parse(&failed);
    assert_eq!(v["status"], "fail");
    assert_eq!(v["summary"]["fail"], 1);
    assert_eq!(v["safe_to_run"], false);
}
