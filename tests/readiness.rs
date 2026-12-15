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

/// The checklist over the in-memory sim: 'mute_feedback' silences the encoder stream from the start, 'stop_after' silences every frame that long into the listen, 'error' puts an Axis_Error word on every axis.
fn rig(
    mute_feedback: bool,
    allow_motion: bool,
    stop_after: Option<Duration>,
    error: u32,
) -> Vec<Row> {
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
    (0..3).for_each(|a| drives.inject_axis_error(a, error));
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
    let drives = &drives;
    let rows = std::thread::scope(|s| {
        if let Some(after) = stop_after {
            s.spawn(move || {
                std::thread::sleep(after);
                (0..3).for_each(|a| {
                    drives.mute_heartbeats(a, true);
                    drives.mute_estimates(a, true);
                });
            });
        }
        check(&Mem(hub), &layout, &cfg, &opts, "mem")
    });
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
    let rows = rig(false, true, None, 0);
    for item in [
        "heartbeat and axis state",
        "encoder feedback rate and age",
        "drive keeps sending (drive-side silence)",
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
    let rows = rig(true, false, None, 0);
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

#[test]
fn a_drive_that_goes_quiet_mid_listen_fails_the_silence_item_apart_from_the_software_freeze() {
    let rows = rig(false, false, Some(Duration::from_millis(250)), 0);
    let silence = row(&rows, "drive keeps sending (drive-side silence)");
    assert_eq!(silence.verdict, Verdict::Fail);
    assert!(
        silence.detail.contains("the drive side is silent"),
        "{}",
        silence.detail
    );
    assert_eq!(
        row(&rows, "watchdog trips when feedback stops").verdict,
        Verdict::Fail,
        "the drive's own silence is not the software freeze"
    );
    // Feedback alone stopping is named as that, not as a silent drive.
    let rows = rig(true, false, None, 0);
    assert!(row(&rows, "drive keeps sending (drive-side silence)")
        .detail
        .contains("heartbeats continue but feedback has been silent"));
}

#[test]
fn an_axis_error_is_printed_decoded_and_fails_the_heartbeat_item() {
    let rows = rig(false, false, None, 0x0200_0000 | 0x2000 | 0x80);
    let beat = row(&rows, "heartbeat and axis state");
    assert_eq!(beat.verdict, Verdict::Fail);
    for text in ["MOTOR_OVER_TEMP", "ESTOP_REQUESTED", "unnamed bits 0x80"] {
        assert!(beat.detail.contains(text), "{text}: {}", beat.detail);
    }
}
