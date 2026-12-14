//! Commissioning against simulated ODrives over an in-memory bus when the hardware is not in its clean starting state: a drive missing at startup, a drive already holding an axis error (DC bus undervoltage after an e-stop), and a drive that goes silent after the operator confirms. Each must fail the run closed with no joint moved on the faulted drive.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Report, Site};
use quantum_control_core::sim::shared_plant;

struct Mem<'a>(&'a MemHub);

impl Site for Mem<'_> {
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

/// Runs a full commissioning of the three-joint layout against 'nodes' drives; 'before' prepares them, 'confirm' is the operator.
fn commission<const N: usize>(
    nodes: [u8; N],
    before: impl Fn(&SimOdrive),
    confirm: impl Fn(&SimOdrive) -> bool,
) -> Report {
    let hub = MemHub::new();
    let drives = SimOdrive::spawn(
        hub.endpoint(),
        nodes,
        shared_plant::<N>(0.02, 0.05),
        SimOdriveConfig {
            version: ([4, 4, 58], [0, 6, 12], 0),
            heartbeat_period: std::time::Duration::from_millis(20),
            ..SimOdriveConfig::default()
        },
    );
    before(&drives);
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3\n",
            i + 1
        );
    }
    let opts = Options {
        yes: false,
        scan_seconds: 0.5,
        hz: 250.0,
        ..Options::default()
    };
    run(
        &Mem(&hub),
        &Layout::parse(&text).unwrap(),
        &opts,
        "mem",
        &mut |_| confirm(&drives),
    )
}

/// The axis stops sending anything, as a drive that lost power or its CAN link does.
fn silence(d: &SimOdrive, axis: usize) {
    d.mute_heartbeats(axis, true);
    d.mute_estimates(axis, true);
}

fn status<'a>(r: &'a Report, stage: &str) -> &'a str {
    r.stages
        .iter()
        .find(|s| s.name == stage)
        .map_or("absent", |s| s.status.name())
}

#[test]
fn a_drive_missing_at_startup_fails_the_scan_and_nothing_is_configured_or_moved() {
    let r = commission([1, 2], |_| {}, |_| true);
    assert_eq!(status(&r, "scan"), "fail", "{}", r.to_json());
    assert_eq!(
        (status(&r, "configure"), status(&r, "jog")),
        ("absent", "absent"),
        "{}",
        r.to_json()
    );
    assert_eq!(r.status_line(), "status            : refused (exit 2)");
}

#[test]
fn a_drive_already_holding_an_axis_error_is_refused_by_name_before_any_jog() {
    let r = commission([1, 2, 3], |d| d.inject_axis_error(1, 0x200), |_| true);
    assert_eq!(status(&r, "scan"), "fail", "{}", r.to_json());
    assert!(r.to_json().contains("id: 2, error: 512"), "{}", r.to_json());
    assert_eq!(status(&r, "jog"), "absent", "{}", r.to_json());
    assert_eq!(r.status_line(), "status            : refused (exit 2)");
}

#[test]
fn a_drive_that_goes_silent_after_the_confirm_fails_its_jog() {
    let r = commission(
        [1, 2, 3],
        |_| {},
        |d| {
            silence(d, 0);
            true
        },
    );
    assert_eq!(status(&r, "jog"), "fail", "{}", r.to_json());
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}
