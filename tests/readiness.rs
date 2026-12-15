//! Runs the readiness check over the in-memory ODrive simulation: a healthy rig passes every proved item, and a rig whose encoder feedback has stopped fails the feedback and watchdog items and is not ready.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{sim_flat_endpoints_json, SimOdrive, SimOdriveConfig};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{Options, Site};
use quantum_control_core::readiness::{check, render, safe_to_run, Config, Row, Verdict};
use quantum_control_core::sim::shared_plant;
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

fn rig(mute_feedback: bool, allow_motion: bool) -> Vec<Row> {
    let hub = MemHub::new();
    let drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig::default(),
    );
    if mute_feedback {
        (0..3).for_each(|a| drives.mute_estimates(a, true));
    }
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
        ..Config::default()
    };
    let opts = Options {
        scan_seconds: 0.5,
        hz: 250.0,
        endpoints: Some(sim_flat_endpoints_json()),
        ..Options::default()
    };
    let rows = check(&Mem(hub), &layout, &cfg, &opts, "mem");
    print!("{}", render(&rows));
    rows
}

fn row<'a>(rows: &'a [Row], item: &str) -> &'a Row {
    rows.iter()
        .find(|r| r.item == item)
        .unwrap_or_else(|| panic!("no row {item}"))
}

#[test]
fn a_healthy_rig_passes_every_proved_item_and_lists_the_open_hardware_questions_as_unknown() {
    let rows = rig(false, true);
    for item in [
        "heartbeat and axis state",
        "encoder feedback rate and age",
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
    let rows = rig(true, false);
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
