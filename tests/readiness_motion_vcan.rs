//! Ignored test of the readiness check with motion allowed, over a Linux virtual CAN interface through SocketSite against the simulated ODrive: the safe-stop item must pass. Kept apart from the other readiness vcan tests, and run non-gating by scripts/run_vcan.sh, so a jog flake cannot block the gate.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{sim_flat_endpoints_json, SimOdrive, SimOdriveConfig};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::commission::{Options, SocketSite};
use quantum_control_core::readiness::{check, render, Config, Verdict};
use quantum_control_core::sim::shared_plant;

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn with_motion_allowed_the_safe_stop_item_passes_over_vcan() {
    let ifc = std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into());
    let bus = SocketBus::open(&ifc, &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    let _drives = SimOdrive::spawn(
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
        allow_motion: true,
        ..Config::default()
    };
    let opts = Options {
        scan_seconds: 0.6,
        hz: 250.0,
        endpoints: Some(sim_flat_endpoints_json()),
        ..Options::default()
    };
    let rows = check(&SocketSite(ifc.clone()), &layout, &cfg, &opts, &ifc);
    println!("--- readiness with --yes over {ifc} ---\n{}", render(&rows));
    let stop = rows
        .iter()
        .find(|r| r.item == "safe stop within its decel limit")
        .expect("row");
    assert_eq!(stop.verdict, Verdict::Pass, "{}", stop.detail);
    // The probe runs before the listen and the drill, so the check's own load no longer fails it.
    let timing = rows
        .iter()
        .find(|r| r.item == "loop timing against the preflight thresholds")
        .expect("row");
    if quantum_control_core::rt::enter_once().fifo.is_ok() {
        assert_eq!(timing.verdict, Verdict::Pass, "{}", timing.detail);
    }
}
