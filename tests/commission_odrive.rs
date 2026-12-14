//! Commissions the threaded ODrive simulation over an in-memory bus in real time, so the safe-stop drill of an ODrive whose estimates arrive every 10 ms is exercised on every machine without a vcan interface.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, SIM_WATCHDOG_ENDPOINTS,
};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Report, Site};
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

/// The report and how many times the simulated drives' watchdogs expired during the run.
fn commission_counting(
    drive_honours_watchdog: bool,
    endpoints: Option<&str>,
    estimate_period: Duration,
) -> (Report, u64) {
    let hub = MemHub::new();
    let drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            watchdog_endpoints: drive_honours_watchdog.then_some(SIM_WATCHDOG_ENDPOINTS),
            estimate_period,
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
    let layout = Layout::parse(&text).unwrap_or_else(|e| panic!("{e:?}"));
    let opts = Options {
        yes: true,
        endpoints: endpoints.map(String::from),
        scan_seconds: 0.5,
        hz: 250.0,
        ..Options::default()
    };
    let report = run(&Mem(hub), &layout, &opts, "mem", &mut |_| true);
    (report, drives.watchdog_trips())
}

fn commission(drive_honours_watchdog: bool, endpoints: Option<&str>) -> Report {
    commission_counting(
        drive_honours_watchdog,
        endpoints,
        SimOdriveConfig::default().estimate_period,
    )
    .0
}

#[test]
fn an_odrive_rig_reporting_at_100_hz_is_stopped_within_its_limit() {
    let r = commission(false, None);
    // The jog is left out: it fails on a loaded machine whose 1 kHz loop misses deadlines, which says nothing about the drive.
    let stop = r.stages.iter().find(|s| s.name == "safe_stop").unwrap();
    assert_eq!(stop.status.name(), "pass", "{}", r.to_json());
}

fn status<'a>(r: &'a Report, stage: &str) -> &'a str {
    r.stages
        .iter()
        .find(|s| s.name == stage)
        .unwrap()
        .status
        .name()
}

#[test]
fn an_odrive_watchdog_is_set_from_the_builds_endpoint_file_and_proved_by_silence() {
    let r = commission(true, Some(&sim_flat_endpoints_json()));
    assert_eq!(
        (
            status(&r, "configure"),
            status(&r, "host_silence"),
            status(&r, "safe_stop")
        ),
        ("pass", "pass", "pass"),
        "{}",
        r.to_json()
    );
}

#[test]
fn an_odrive_that_does_not_act_on_its_watchdog_fails_the_silence_proof() {
    let r = commission(false, Some(&sim_flat_endpoints_json()));
    assert_eq!(status(&r, "host_silence"), "fail", "{}", r.to_json());
}

#[test]
fn an_endpoint_file_of_another_build_is_refused_before_anything_is_written() {
    let other = sim_flat_endpoints_json().replace("0.6.12", "0.6.11");
    let r = commission(true, Some(&other));
    assert_eq!(status(&r, "configure"), "fail", "{}", r.to_json());
    assert!(r
        .to_json()
        .contains("the endpoints file is for firmware 0.6.11"));
}

#[test]
fn every_stage_feeds_a_200_ms_watchdog_so_only_the_silence_proof_trips_it() {
    let (r, trips) = commission_counting(
        true,
        Some(&sim_flat_endpoints_json()),
        SimOdriveConfig::default().estimate_period,
    );
    let all: Vec<_> = r.stages.iter().map(|s| (s.name, s.status.name())).collect();
    assert!(
        all.iter().all(|(_, s)| *s != "fail"),
        "{all:?} {}",
        r.to_json()
    );
    // One expiry per joint, each the host-silence stage's own doing; a stage that left a drive unfed would add more.
    assert_eq!(trips, 3, "{all:?}");
}

#[test]
fn drives_reporting_every_2_ms_are_commissioned_from_their_freshest_sample() {
    let (r, _) = commission_counting(
        true,
        Some(&sim_flat_endpoints_json()),
        Duration::from_millis(2),
    );
    let all: Vec<_> = r.stages.iter().map(|s| (s.name, s.status.name())).collect();
    assert!(
        all.iter().all(|(_, s)| *s != "fail"),
        "{all:?} {}",
        r.to_json()
    );
}
