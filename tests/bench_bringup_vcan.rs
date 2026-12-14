//! Ignored end-to-end test of the bench bring-up over a Linux virtual CAN interface against three simulated ODrives that follow position inputs: one clean pass (all four stages, the tracking error reported) and one injected failure per stage, each failing closed at its own stage with every later stage skipped (no feedback id, wrong firmware, and drives that go silent mid-move). Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::bringup::{run, Config};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, Tracking, SIM_WATCHDOG_ENDPOINTS,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::Options;
use quantum_control_core::sim::shared_plant;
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

fn config(feedback: Vec<u32>) -> Config {
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        let home = if i == 0 {
            " home=index home_timeout=1"
        } else {
            ""
        };
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3{home}\n",
            i + 1
        );
    }
    Config {
        iface: ifname(),
        layout: Layout::parse(&text).expect("layout"),
        feedback,
        enforce_timing: false,
        commission: Options {
            yes: true,
            scan_seconds: 0.6,
            hz: 250.0,
            endpoints: Some(sim_flat_endpoints_json()),
            ..Options::default()
        },
        target_rad: [0.8, -0.4, 0.5],
        limits: [LIMIT; 3],
    }
}

/// Runs the sequence against fresh drives; 'silent_after_rad': once axis 0 is that far out the drives stop reporting. Commissioning's own spins stay within about 0.5 rad of the start and the move goes to 0.8, so 0.65 is reached only in the move.
fn bring_up(
    firmware: [u8; 3],
    feedback: Vec<u32>,
    silent_after_rad: Option<f64>,
) -> serde_json::Value {
    let plant = shared_plant::<3>(0.02, 0.05);
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let sim = Arc::new(SimOdrive::spawn(
        bus,
        [1, 2, 3],
        plant.clone(),
        SimOdriveConfig {
            version: ([4, 4, 58], firmware, 0),
            index_search: Some(Duration::from_millis(300)),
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
    let injector = silent_after_rad.map(|limit| {
        let (plant, sim, done) = (plant.clone(), sim.clone(), done.clone());
        std::thread::spawn(move || {
            let end = Instant::now() + Duration::from_secs(60);
            while !done.load(Ordering::SeqCst) && Instant::now() < end {
                if plant.lock().is_ok_and(|p| p.position()[0].abs() > limit) {
                    (0..3).for_each(|i| sim.mute_estimates(i, true));
                    return;
                }
                std::thread::sleep(Duration::from_millis(2));
            }
        })
    });
    let seq = run(&config(feedback), &mut |_| true);
    done.store(true, Ordering::SeqCst);
    if let Some(t) = injector {
        t.join().unwrap();
    }
    let json = seq.to_json();
    eprintln!("{json}");
    serde_json::from_str(&json).unwrap()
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
    assert_eq!(statuses(&v), ["pass"; 4], "{v}");
    assert_eq!(v["stop_reason"], "completed");
    assert!(
        v["stages"][2]["detail"]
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
        ["fail", "skipped", "skipped", "skipped"],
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
    assert_eq!(statuses(&v), ["pass", "fail", "skipped", "skipped"], "{v}");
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
    let v = bring_up(GOOD, FEEDBACK.to_vec(), Some(0.65));
    assert_eq!(statuses(&v), ["pass", "pass", "fail", "skipped"], "{v}");
    assert_ne!(v["stop_reason"], "completed", "{v}");
}
