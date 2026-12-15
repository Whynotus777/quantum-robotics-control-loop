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

/// Where the sim thread's time goes, against its absolute 1 ms schedule: a sleep that returned more than 2 ms late is a stall (catch-up ticks after it are counted, not called late), with the CPU time the thread ran and the time it waited runnable in between (/proc/thread-self/schedstat), which separates being preempted (wait ~ overshoot) from a late timer wake (wait ~ 0).
struct StallWatch {
    schedstat: Option<std::fs::File>,
    ticks: u32,
    catch_up: u32,
    stalls: u32,
    worst_us: [u128; 2],
}

impl StallWatch {
    fn new() -> Self {
        Self {
            schedstat: std::fs::File::open("/proc/thread-self/schedstat").ok(),
            ticks: 0,
            catch_up: 0,
            stalls: 0,
            worst_us: [0; 2],
        }
    }

    /// (ns on CPU, ns runnable and waiting) so far.
    fn sched(&self) -> (u64, u64) {
        use std::os::unix::fs::FileExt;
        let mut text = [0u8; 64];
        let n = self
            .schedstat
            .as_ref()
            .and_then(|f| f.read_at(&mut text, 0).ok())
            .unwrap_or(0);
        let mut it = std::str::from_utf8(&text[..n])
            .unwrap_or("")
            .split_whitespace()
            .map(|v| v.parse().unwrap_or(0));
        (it.next().unwrap_or(0), it.next().unwrap_or(0))
    }

    fn ticked(&mut self, spent: Duration) {
        self.ticks += 1;
        self.worst_us[1] = self.worst_us[1].max(spent.as_micros());
        if spent > Duration::from_millis(2) {
            eprintln!("SIM_STALL kind=tick tick_us={}", spent.as_micros());
        }
    }

    fn woke(&mut self, slept: bool, over: Duration, before: (u64, u64)) {
        if !slept {
            self.catch_up += 1;
            return;
        }
        self.worst_us[0] = self.worst_us[0].max(over.as_micros());
        if over > Duration::from_millis(2) {
            let after = self.sched();
            self.stalls += 1;
            eprintln!(
                "SIM_STALL kind=wake over_us={} ran_us={} waited_us={}",
                over.as_micros(),
                after.0.saturating_sub(before.0) / 1000,
                after.1.saturating_sub(before.1) / 1000
            );
        }
    }

    fn report(&self) {
        eprintln!(
            "SIM_STALLS ticks={} catch_up={} stalls={} worst_over_us={} worst_tick_us={}",
            self.ticks, self.catch_up, self.stalls, self.worst_us[0], self.worst_us[1]
        );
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
            let mut watch = StallWatch::new();
            while !done.load(Ordering::SeqCst) {
                let started = Instant::now();
                if !muted.load(Ordering::SeqCst) {
                    d.tick(&mut bus).expect("drive tick");
                }
                watch.ticked(started.elapsed());
                next += Duration::from_millis(1);
                let before = watch.sched();
                let sleep = next.saturating_duration_since(Instant::now());
                std::thread::sleep(sleep);
                // A tick that runs behind its schedule is a catch-up tick; only a sleep that returned late is a stall.
                watch.woke(
                    !sleep.is_zero(),
                    Instant::now().saturating_duration_since(next),
                    before,
                );
            }
            watch.report();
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
