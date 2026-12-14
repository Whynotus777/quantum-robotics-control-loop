//! Ignored end-to-end test of the commissioning library over a Linux virtual CAN interface against the simulated ODrive: the firmware gate, index homing and the hardware e-stop check each run once through real SocketCAN framing and timing, with one failing case each (wrong firmware, homing timeout, a drive that keeps beating after the press), plus a drive already holding an axis error. The operator is the test's confirm closure, so no flag in the CLI is involved. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::{run, Options, Report, SocketSite};
use quantum_control_core::sim::shared_plant;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

fn drives(fw: [u8; 3], search: Option<Duration>) -> SimOdrive {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    SimOdrive::spawn(
        bus,
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            version: ([4, 4, 58], fw, 0),
            index_search: search,
            heartbeat_period: Duration::from_millis(20),
            ..SimOdriveConfig::default()
        },
    )
}

/// Three ODrives with joint 0 on index homing (1 s search limit).
fn layout() -> Layout {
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
    Layout::parse(&text).expect("layout")
}

/// A commissioning run over the interface with the e-stop check; 'press' acts on the drives 300 ms after the operator confirms the e-stop prompt.
fn commission(sim: &SimOdrive, press: impl Fn(&SimOdrive) + Sync) -> Report {
    let opts = Options {
        yes: true,
        scan_seconds: 0.6,
        hz: 250.0,
        verify_estop: true,
        estop_window: Duration::from_secs(2),
        estop_silence: Duration::from_millis(300),
        ..Options::default()
    };
    let ifc = ifname();
    std::thread::scope(|s| {
        let mut confirm = |prompt: &str| {
            if prompt.starts_with("Hardware e-stop check") {
                s.spawn(|| {
                    std::thread::sleep(Duration::from_millis(300));
                    press(sim);
                });
            }
            true
        };
        run(
            &SocketSite(ifc.clone()),
            &layout(),
            &opts,
            &ifc,
            &mut confirm,
        )
    })
}

fn status<'a>(r: &'a Report, stage: &str) -> &'a str {
    r.stages
        .iter()
        .find(|s| s.name == stage)
        .map_or("absent", |s| s.status.name())
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn firmware_index_and_estop_pass_end_to_end_over_vcan() {
    let sim = drives([0, 6, 12], Some(Duration::from_millis(300)));
    let r = commission(&sim, |d| (0..3).for_each(|i| d.mute_heartbeats(i, true)));
    let got = (
        status(&r, "firmware"),
        status(&r, "index"),
        status(&r, "estop"),
    );
    assert_eq!(got, ("pass", "pass", "pass"), "{}", r.to_json());
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn wrong_firmware_fails_the_gate_over_vcan_before_anything_moves() {
    let sim = drives([0, 6, 11], Some(Duration::from_millis(300)));
    let r = commission(&sim, |_| {});
    assert_eq!(status(&r, "firmware"), "fail", "{}", r.to_json());
    assert_eq!(
        (
            status(&r, "configure"),
            status(&r, "index"),
            status(&r, "jog")
        ),
        ("skipped", "absent", "skipped"),
        "{}",
        r.to_json()
    );
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn an_index_search_that_never_finishes_fails_the_run_over_vcan() {
    let sim = drives([0, 6, 12], None);
    let r = commission(&sim, |_| {});
    assert_eq!(status(&r, "index"), "fail", "{}", r.to_json());
    assert_eq!(
        (status(&r, "jog"), status(&r, "estop")),
        ("skipped", "absent"),
        "{}",
        r.to_json()
    );
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn drives_that_keep_beating_after_the_press_fail_the_estop_check_over_vcan() {
    let sim = drives([0, 6, 12], Some(Duration::from_millis(300)));
    let r = commission(&sim, |_| {});
    assert_eq!(status(&r, "estop"), "fail", "{}", r.to_json());
    assert!(
        r.to_json().contains("was still sending heartbeats"),
        "{}",
        r.to_json()
    );
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_drive_already_holding_an_axis_error_is_refused_over_vcan() {
    let sim = drives([0, 6, 12], Some(Duration::from_millis(300)));
    sim.inject_axis_error(1, 0x200);
    let r = commission(&sim, |_| {});
    assert_eq!(status(&r, "scan"), "fail", "{}", r.to_json());
    assert_eq!(status(&r, "jog"), "absent", "{}", r.to_json());
    assert_eq!(r.status_line(), "status            : refused (exit 2)");
}
