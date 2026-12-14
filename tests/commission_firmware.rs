//! The commissioning firmware gate against simulated ODrives over an in-memory bus: 0.6.12 passes, any other or unreleased firmware or a drive that never answers Get_Version fails the run closed before anything is configured or moved.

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

/// A commissioning run against three drives with the given version and Get_Version behaviour; 'dry_run' stops after the checks.
fn commission(fw: [u8; 3], unreleased: u8, answers_version: bool, dry_run: bool) -> Report {
    let hub = MemHub::new();
    let _drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            version: ([4, 4, 58], fw, unreleased),
            answers_version,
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
    let layout = Layout::parse(&text).unwrap();
    let opts = Options {
        yes: true,
        dry_run,
        scan_seconds: 0.5,
        hz: 250.0,
        ..Options::default()
    };
    run(&Mem(&hub), &layout, &opts, "mem", &mut |_| true)
}

fn status<'a>(r: &'a Report, stage: &str) -> &'a str {
    r.stages
        .iter()
        .find(|s| s.name == stage)
        .map_or("absent", |s| s.status.name())
}

#[test]
fn firmware_0_6_12_passes_the_gate() {
    let r = commission([0, 6, 12], 0, true, true);
    assert_eq!(status(&r, "firmware"), "pass", "{}", r.to_json());
}

#[test]
fn another_release_fails_the_gate_before_anything_is_configured_or_moved() {
    let r = commission([0, 6, 11], 0, true, false);
    assert_eq!(status(&r, "firmware"), "fail", "{}", r.to_json());
    assert!(
        r.to_json()
            .contains("not one this crate was checked against"),
        "{}",
        r.to_json()
    );
    for later in ["configure", "confirm", "jog", "host_silence", "safe_stop"] {
        assert_eq!(status(&r, later), "skipped", "{later}: {}", r.to_json());
    }
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}

#[test]
fn an_unreleased_build_is_refused_at_the_scan_before_any_stage_runs() {
    let r = commission([0, 6, 12], 1, true, false);
    assert_eq!(status(&r, "scan"), "fail", "{}", r.to_json());
    assert!(r.to_json().contains("unreleased build"), "{}", r.to_json());
    assert_eq!(status(&r, "jog"), "absent");
    assert_eq!(r.status_line(), "status            : refused (exit 2)");
}

#[test]
fn a_drive_that_never_answers_get_version_fails_the_gate() {
    let r = commission([0, 6, 12], 0, false, false);
    assert_ne!(status(&r, "firmware"), "pass", "{}", r.to_json());
    assert_ne!(r.status_line(), "status            : pass (exit 0)");
    assert_eq!(status(&r, "jog"), "skipped", "{}", r.to_json());
}
