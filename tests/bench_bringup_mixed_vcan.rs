//! Ignored end-to-end test of the bench bring-up over two Linux virtual CAN interfaces, one per vendor: two simulated ODrives on the first and a simulated CiA 402 servo on the second run all five stages together, with per-joint tracking error, and drives that all go silent mid-move stop the move and fail the run. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::bringup::{run, Bus, Config};
use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, Tracking, SIM_WATCHDOG_ENDPOINTS,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::Options;
use quantum_control_core::sim::shared_plant;
use quantum_control_core::trajectory::JointLimits;

fn odrive_bus() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

fn cia_bus() -> String {
    std::env::var("CAN_IF2").unwrap_or_else(|_| "vcan1".into())
}

/// Where the simulated encoder index pulse sits (rad).
const INDEX_AT_RAD: f64 = 0.35;
/// Object 0x6060 holds this once the move has switched the CiA 402 drive to cyclic synchronous position.
const MODE_CSP: u32 = 8;

fn config() -> Config {
    let mut text = String::from(
        "layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\nbus 1 classic 1000000\n",
    );
    for i in 0..2 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=index home_timeout=1\n",
            i + 1
        );
    }
    text += "joint 2 cia402 id=3 mode=torque rated=5 bus=1 hz=250 kp=40 kd=2 torque=3 home_method=17 home_timeout=2\n";
    Config {
        buses: vec![
            Bus {
                iface: odrive_bus(),
                feedback: vec![0x29, 0x49],
            },
            Bus {
                iface: cia_bus(),
                feedback: vec![0x703],
            },
        ],
        layout: Layout::parse(&text).expect("layout"),
        enforce_timing: false,
        commission: Options {
            yes: true,
            scan_seconds: 0.6,
            endpoints: Some(sim_flat_endpoints_json()),
            ..Options::default()
        },
        iq: None,
        search_first: false,
        target_rad: [0.8, -0.4, 0.5],
        limits: [JointLimits {
            min_rad: -3.0,
            max_rad: 3.0,
            velocity_rad_s: 1.5,
            accel_rad_s2: 3.0,
            jerk_rad_s3: 20.0,
        }; 3],
    }
}

/// Runs the bring-up against both simulated buses; 'silence_in_move' mutes every drive 400 ms after the CiA 402 drive has been switched to CSP.
fn bring_up(silence_in_move: bool) -> serde_json::Value {
    let any = [RxFilter { id: 0, mask: 0 }];
    let odrives = Arc::new(SimOdrive::spawn(
        SocketBus::open(&odrive_bus(), &any).expect("odrive side"),
        [1, 2],
        shared_plant::<2>(0.02, 0.05),
        SimOdriveConfig {
            version: ([4, 4, 58], [0, 6, 12], 0),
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
    let servo = SimCia402::new([3], [Units::new(5.0)])
        .with_heartbeat(4)
        .with_home_at(0.25);
    let mut cia_side = SocketBus::open(&cia_bus(), &any).expect("cia402 side");
    let (muted, done) = (
        Arc::new(AtomicBool::new(false)),
        Arc::new(AtomicBool::new(false)),
    );
    let drive = {
        let (servo, muted, done) = (servo.clone(), muted.clone(), done.clone());
        std::thread::spawn(move || {
            let mut d = SimDrive::<1>::new(Box::new(servo));
            let mut next = Instant::now();
            while !done.load(Ordering::SeqCst) {
                if !muted.load(Ordering::SeqCst) {
                    d.tick(&mut cia_side).expect("drive tick");
                }
                next += Duration::from_millis(1);
                std::thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let muter = silence_in_move.then(|| {
        let (servo, odrives, muted, done) =
            (servo.clone(), odrives.clone(), muted.clone(), done.clone());
        std::thread::spawn(move || {
            while !done.load(Ordering::SeqCst) {
                if servo.object(0, 0x6060, 0) == Some(MODE_CSP) {
                    std::thread::sleep(Duration::from_millis(400));
                    muted.store(true, Ordering::SeqCst);
                    (0..2).for_each(|i| odrives.mute_estimates(i, true));
                    return;
                }
                std::thread::sleep(Duration::from_millis(2));
            }
        })
    });
    let seq = run(&config(), &mut |_| true);
    done.store(true, Ordering::SeqCst);
    drive.join().unwrap();
    if let Some(m) = muter {
        m.join().unwrap();
    }
    let json = seq.to_json();
    eprintln!("{json}\n  CiA 402 drive as it saw it: {}", servo.report());
    if serde_json::from_str::<serde_json::Value>(&json).is_ok_and(|v| v["verdict"] != "pass") {
        eprintln!(
            "  commission jog worst wait per bus (us): {}; compare with the send gaps below: a jog wait near a send gap points at the simulator thread, a jog wait well above every send gap at delivery or the host",
            quantum_control_core::bench::jog_worst_wait_us(&serde_json::from_str(&json).unwrap())
                .map_or("not recorded".to_string(), |w| format!("{w:?}"))
        );
        eprintln!(
            "  simulated ODrive longest send gap per axis (us): {:?}; a gap near a long host ppoll wait means the simulator thread was late, a small gap means the frame was sent on time",
            odrives.max_send_gap_us()
        );
    }
    serde_json::from_str(&json).unwrap()
}

fn statuses(v: &serde_json::Value) -> Vec<&str> {
    v["stages"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| s["status"].as_str().unwrap())
        .collect()
}

/// The numbers in the brackets after 'label' in a move report, e.g. "max tracking error rad [0.01, 0.02, 0.03]".
fn per_joint(detail: &str, label: &str) -> Vec<f64> {
    let list = detail.split(label).nth(1).unwrap_or("");
    list.trim_start_matches(|c| c != '[')
        .trim_start_matches('[')
        .split(']')
        .next()
        .unwrap_or("")
        .split(',')
        .filter_map(|n| n.trim().parse().ok())
        .collect()
}

#[test]
#[ignore = "needs two vcan interfaces; run by scripts/run_vcan.sh"]
fn an_odrive_bus_and_a_cia402_bus_run_all_five_stages_together_and_report_each_joints_tracking() {
    let v = bring_up(false);
    assert_eq!(statuses(&v), ["pass"; 5], "{v}");
    assert_eq!(v["stop_reason"], "completed", "{v}");
    let commission = v["stages"][1]["detail"].as_str().unwrap();
    assert!(
        commission.contains("bus 0") && commission.contains("bus 1"),
        "{commission}"
    );
    let detail = v["stages"][3]["detail"].as_str().unwrap();
    let (max, rms) = (
        per_joint(detail, "max tracking error rad"),
        per_joint(detail, "rms"),
    );
    eprintln!("mixed rig tracking error: max {max:?} rad, rms {rms:?} rad");
    assert_eq!((max.len(), rms.len()), (3, 3), "{detail}");
    assert!(max.iter().all(|e| *e < 0.2), "{detail}");
    assert!(rms.iter().zip(&max).all(|(r, m)| r <= m), "{detail}");
}

#[test]
#[ignore = "needs two vcan interfaces; run by scripts/run_vcan.sh"]
fn drives_on_both_buses_that_go_silent_mid_move_stop_the_move_and_fail_the_run() {
    let v = bring_up(true);
    assert_eq!(
        statuses(&v),
        ["pass", "pass", "pass", "fail", "skipped"],
        "{v}"
    );
    assert_eq!(v["stop_reason"], "comm_loss", "{v}");
}
