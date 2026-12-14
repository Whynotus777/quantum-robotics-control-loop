//! The hardware e-stop check against the threaded ODrive simulation over an in-memory bus: it passes only when every drive is silent or reports a DC-bus undervoltage after the operator's press, and fails closed when a drive keeps beating, is never heard or the operator does not confirm.

use std::time::Duration;

use quantum_control_core::can::estop_check::{verify_power_cut, DC_BUS_UNDER_VOLTAGE};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Report, Site};
use quantum_control_core::sim::shared_plant;

fn drives(hub: &MemHub) -> SimOdrive {
    SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            heartbeat_period: Duration::from_millis(20),
            ..SimOdriveConfig::default()
        },
    )
}

/// Runs the check while 'press' acts as the operator pressing the e-stop 300 ms in.
fn check(press: impl Fn(&SimOdrive) + Sync) -> Result<String, String> {
    let hub = MemHub::new();
    let sim = drives(&hub);
    let mut bus = hub.endpoint();
    std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_millis(300));
            press(&sim);
        });
        verify_power_cut(
            &mut bus,
            &SystemClock::default(),
            &[1, 2, 3],
            Duration::from_millis(1500),
            Duration::from_millis(300),
        )
    })
}

#[test]
fn silent_drives_or_undervoltage_errors_show_the_power_cut() {
    let silent = check(|d| (0..3).for_each(|i| d.mute_heartbeats(i, true)));
    assert!(silent.is_ok(), "{silent:?}");
    let undervolt = check(|d| (0..3).for_each(|i| d.inject_axis_error(i, DC_BUS_UNDER_VOLTAGE)));
    assert!(undervolt.is_ok(), "{undervolt:?}");
    let mixed = check(|d| {
        d.mute_heartbeats(0, true);
        d.inject_axis_error(1, DC_BUS_UNDER_VOLTAGE);
        d.mute_heartbeats(2, true);
    });
    assert!(mixed.is_ok(), "{mixed:?}");
}

#[test]
fn a_drive_that_keeps_beating_or_other_errors_fail_the_check() {
    let none = check(|_| {});
    assert!(none
        .unwrap_err()
        .contains("node 1 was still sending heartbeats"));
    let partial = check(|d| {
        d.mute_heartbeats(0, true);
        d.mute_heartbeats(1, true);
    });
    let why = partial.unwrap_err();
    assert!(
        why.contains("node 3") && !why.contains("node 1") && !why.contains("node 2"),
        "{why}"
    );
    // An error that is not an undervoltage (here an e-stop request over CAN) is not a power cut.
    let other = check(|d| (0..3).for_each(|i| d.inject_axis_error(i, 0x0200_0000)));
    assert!(other.is_err());
}

#[test]
fn a_drive_that_was_never_heard_fails_closed() {
    let hub = MemHub::new();
    let mut bus = hub.endpoint();
    let why = verify_power_cut(
        &mut bus,
        &SystemClock::default(),
        &[1],
        Duration::from_millis(200),
        Duration::from_millis(100),
    )
    .unwrap_err();
    assert!(why.contains("never heard"), "{why}");
}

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

/// A full commissioning run with the e-stop check; 'confirm_estop' answers its prompt and 'press' acts on the drives once it was confirmed.
fn commission(confirm_estop: bool, press: impl Fn(&SimOdrive) + Sync) -> Report {
    let hub = MemHub::new();
    let sim = drives(&hub);
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).unwrap();
    let opts = Options {
        yes: true,
        scan_seconds: 0.5,
        hz: 250.0,
        verify_estop: true,
        estop_window: Duration::from_millis(1500),
        estop_silence: Duration::from_millis(300),
        ..Options::default()
    };
    std::thread::scope(|s| {
        let mut confirm = |prompt: &str| {
            if !prompt.starts_with("Hardware e-stop check") {
                return true;
            }
            s.spawn(|| {
                std::thread::sleep(Duration::from_millis(300));
                press(&sim);
            });
            confirm_estop
        };
        run(&Mem(&hub), &layout, &opts, "mem", &mut confirm)
    })
}

fn status(r: &Report) -> &str {
    r.stages
        .iter()
        .find(|s| s.name == "estop")
        .map_or("absent", |s| s.status.name())
}

#[test]
fn the_estop_stage_passes_when_every_drive_loses_power_and_fails_otherwise() {
    let pass = commission(true, |d| (0..3).for_each(|i| d.mute_heartbeats(i, true)));
    assert_eq!(status(&pass), "pass", "{}", pass.to_json());
    let nothing = commission(true, |_| {});
    assert_eq!(status(&nothing), "fail", "{}", nothing.to_json());
    assert_eq!(nothing.status_line(), "status            : fail (exit 1)");
    let declined = commission(false, |_| {});
    assert_eq!(status(&declined), "fail");
    assert!(declined
        .to_json()
        .contains("did not confirm the e-stop check"));
}
