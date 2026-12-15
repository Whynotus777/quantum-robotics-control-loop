//! Ignored end-to-end test of the bench bring-up over a Linux virtual CAN interface against three simulated CiA 402 servos: a clean pass through all five stages with the per-joint tracking error of the cyclic-synchronous-position move, and a drive set that goes silent mid-move, which stops the move and fails the run. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::bringup::{run, Bus, Config};
use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::Options;
use quantum_control_core::trajectory::JointLimits;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// The drives' heartbeats (every 4 ms) are the traffic the bench check sees before the host sends a SYNC.
const FEEDBACK: [u32; 3] = [0x701, 0x702, 0x703];
/// Object 0x6060 holds this once the move has switched the drives to cyclic synchronous position.
const MODE_CSP: u32 = 8;

fn config() -> Config {
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} cia402 id={} mode=torque rated=5 bus=0 hz=250 kp=40 kd=2 torque=3 home_method=17 home_timeout=2\n",
            i + 1
        );
    }
    Config {
        buses: vec![Bus {
            iface: ifname(),
            feedback: FEEDBACK.to_vec(),
        }],
        layout: Layout::parse(&text).expect("layout"),
        enforce_timing: false,
        commission: Options {
            yes: true,
            scan_seconds: 0.6,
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

/// Runs the bring-up against simulated servos; 'silence_in_move' mutes them 400 ms after the move has switched them to CSP.
fn bring_up(silence_in_move: bool) -> serde_json::Value {
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3])
        .with_heartbeat(4)
        .with_home_at(0.25);
    let mut bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let muted = Arc::new(AtomicBool::new(false));
    let done = Arc::new(AtomicBool::new(false));
    let drive = {
        let (sim, muted, done) = (sim.clone(), muted.clone(), done.clone());
        std::thread::spawn(move || {
            quantum_control_core::rt::enter_sim_thread();
            let mut d = SimDrive::<3>::new(Box::new(sim));
            let mut next = Instant::now();
            // Lateness of this thread, in microseconds: wake past its deadline, gap between tick starts, tick duration.
            let (mut ticks, mut late, mut worst) = (0u32, 0u32, [0u128; 3]);
            let mut last = next;
            while !done.load(Ordering::SeqCst) {
                let start = Instant::now();
                if !muted.load(Ordering::SeqCst) {
                    d.tick(&mut bus).expect("drive tick");
                }
                let spent = start.elapsed().as_micros();
                let gap = start.duration_since(last).as_micros();
                let wake = start.saturating_duration_since(next).as_micros();
                last = start;
                ticks += 1;
                worst = [worst[0].max(wake), worst[1].max(gap), worst[2].max(spent)];
                if wake > 2000 || gap > 3000 || spent > 2000 {
                    late += 1;
                    eprintln!("SIM_INPROC_LATE wake_us={wake} gap_us={gap} tick_us={spent}");
                }
                next += Duration::from_millis(1);
                std::thread::sleep(next.saturating_duration_since(Instant::now()));
            }
            eprintln!(
                "SIM_INPROC ticks={ticks} late={late} worst_wake_us={} worst_gap_us={} worst_tick_us={}",
                worst[0], worst[1], worst[2]
            );
        })
    };
    let muter = silence_in_move.then(|| {
        let (sim, muted, done) = (sim.clone(), muted.clone(), done.clone());
        std::thread::spawn(move || {
            while !done.load(Ordering::SeqCst) {
                if sim.object(0, 0x6060, 0) == Some(MODE_CSP) {
                    std::thread::sleep(Duration::from_millis(400));
                    muted.store(true, Ordering::SeqCst);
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
    eprintln!("{json}");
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

/// The three numbers after 'label' in a move report, e.g. "max tracking error rad [0.01, 0.02, 0.03]".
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
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_clean_cia402_bring_up_passes_every_stage_and_reports_each_joints_tracking_error() {
    let v = bring_up(false);
    assert_eq!(statuses(&v), ["pass"; 5], "{v}");
    assert_eq!(v["stop_reason"], "completed", "{v}");
    let detail = v["stages"][3]["detail"].as_str().unwrap();
    let (max, rms) = (
        per_joint(detail, "max tracking error rad"),
        per_joint(detail, "rms"),
    );
    eprintln!("CiA 402 tracking error: max {max:?} rad, rms {rms:?} rad");
    assert_eq!((max.len(), rms.len()), (3, 3), "{detail}");
    assert!(max.iter().all(|e| *e < 0.2), "{detail}");
    assert!(rms.iter().zip(&max).all(|(r, m)| r <= m), "{detail}");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn cia402_drives_that_go_silent_mid_move_stop_the_move_and_fail_the_run() {
    let v = bring_up(true);
    assert_eq!(
        statuses(&v),
        ["pass", "pass", "pass", "fail", "skipped"],
        "{v}"
    );
    assert_eq!(v["verdict"], "fail", "{v}");
    assert_eq!(v["stop_reason"], "comm_loss", "{v}");
}
