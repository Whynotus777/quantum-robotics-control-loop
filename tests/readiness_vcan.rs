//! Ignored test of the readiness check over a Linux virtual CAN interface against the simulated ODrive, through SocketSite: a healthy rig passes the proved items, and a drive sim that stops sending mid-listen fails the silence, feedback and watchdog items. Prints each run's checklist for the CI log. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::{Options, SocketSite};
use quantum_control_core::readiness::{check, render, safe_to_run, Config, Row, Verdict};
use quantum_control_core::sim::shared_plant;

/// The checklist over vcan; 'stop_after' makes the drive sim go quiet after that much simulated drive time.
fn rig(stop_after: Option<(Duration, &[usize])>) -> Vec<Row> {
    let ifc = std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into());
    let bus = SocketBus::open(&ifc, &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    let drives = SimOdrive::spawn(
        bus,
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            heartbeat_period: Duration::from_millis(20),
            ..SimOdriveConfig::default()
        },
    );
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).expect("layout");
    let cfg = Config {
        observe: Duration::from_millis(800),
        hz: 250.0,
        ..Config::default()
    };
    let drives = &drives;
    // 'stop_after' counts simulated drive time, not wall time: the drives go quiet once they have sent as many estimates as 'after' holds at the 10 ms estimate period, however late the sim thread is scheduled.
    let quiet_after = stop_after.map(|(after, dying)| {
        let per_axis = after.as_millis() / SimOdriveConfig::default().estimate_period.as_millis();
        // check() runs its 1 s idle timing probe before it listens, and the drives send through it, so those estimates come first.
        let probe = Duration::from_secs(1).as_millis()
            / SimOdriveConfig::default().estimate_period.as_millis();
        (u64::try_from(probe + per_axis).unwrap() * 3, dying)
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
        let rows = check(
            &SocketSite(ifc.clone()),
            &layout,
            &cfg,
            &Options::default(),
            &ifc,
        );
        done.store(true, std::sync::atomic::Ordering::Relaxed);
        rows
    });
    println!(
        "--- readiness over {ifc}, drive sim {} ---\n{}",
        stop_after.map_or("sending throughout".to_string(), |(d, who)| format!(
            "axes {who:?} stop sending {d:?} into the listen"
        )),
        render(&rows)
    );
    rows
}

fn verdict(rows: &[Row], item: &str) -> Verdict {
    rows.iter()
        .find(|r| r.item == item)
        .unwrap_or_else(|| panic!("no row {item}"))
        .verdict
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_healthy_sim_passes_and_one_that_stops_sending_fails_silence_feedback_and_watchdog() {
    // A shared runner can have a noisy second (14 of 1000 late wakes, 1.4% against a 1% cutoff, once): up to three tries for a quiet one; the thresholds stay.
    let mut rows = rig(None);
    for _ in 1..3 {
        if verdict(&rows, "loop timing against the preflight thresholds") == Verdict::Pass {
            break;
        }
        rows = rig(None);
    }
    for item in [
        "heartbeat and axis state",
        "drive error fields (Get_Error)",
        "encoder feedback rate and age",
        "drive keeps sending (drive-side silence)",
        "watchdog trips when feedback stops",
    ] {
        assert_eq!(verdict(&rows, item), Verdict::Pass, "healthy: {item}");
    }
    // With SCHED_FIFO the real loop path must be healthy on a runner that passed its own preflight.
    if quantum_control_core::rt::enter_once().fifo.is_ok() {
        assert_eq!(
            verdict(&rows, "loop timing against the preflight thresholds"),
            Verdict::Pass,
            "healthy host with SCHED_FIFO"
        );
    }
    let rows = rig(Some((Duration::from_millis(300), &[0, 1, 2])));
    for item in [
        "drive keeps sending (drive-side silence)",
        "encoder feedback rate and age",
        "watchdog trips when feedback stops",
    ] {
        assert_eq!(verdict(&rows, item), Verdict::Fail, "drive stopped: {item}");
    }
    assert!(!safe_to_run(&rows));
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn one_drive_dying_while_the_others_keep_the_bus_busy_is_named_silent() {
    let rows = rig(Some((Duration::from_millis(300), &[1])));
    let silence = rows
        .iter()
        .find(|r| r.item == "drive keeps sending (drive-side silence)")
        .expect("row");
    assert_eq!(silence.verdict, Verdict::Fail);
    assert!(
        silence.detail.contains("node 2: the drive side is silent")
            && silence.detail.contains("node 1: sending"),
        "{}",
        silence.detail
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn only_the_dead_drive_fails_the_feedback_item_over_vcan() {
    let rows = rig(Some((Duration::from_millis(300), &[1])));
    let detail = &rows
        .iter()
        .find(|r| r.item == "encoder feedback rate and age")
        .expect("row")
        .detail;
    let nodes: Vec<&str> = detail
        .split("; ")
        .filter(|s| s.starts_with("node"))
        .collect();
    assert_eq!(nodes.len(), 3, "{detail}");
    assert!(
        !nodes[0].contains("below the floor")
            && nodes[1].contains("below the floor")
            && !nodes[2].contains("below the floor"),
        "{detail}"
    );
}
