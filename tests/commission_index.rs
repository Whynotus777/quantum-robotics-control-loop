//! Commissioning an ODrive whose layout opts joint 0 into index homing, against the threaded ODrive simulation over an in-memory bus: a search that finishes lets the run continue, one that never does fails the run closed with the axis idle and no jog.

use std::time::Duration;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::odrive::decode_heartbeat;
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::FrameBus;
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

/// Commissions three ODrives with joint 0 on 'home=index' (1 s search limit) whose simulated search takes 'search'; also returns node 1's newest (error, axis state) afterwards.
fn commission_indexed(search: Option<Duration>) -> (Report, Option<(u32, u8)>) {
    let hub = MemHub::new();
    let _drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            index_search: search,
            ..SimOdriveConfig::default()
        },
    );
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        let home = if i == 0 {
            "home=index home_timeout=1"
        } else {
            ""
        };
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 {home}\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).unwrap_or_else(|e| panic!("{e:?}"));
    let opts = Options {
        yes: true,
        scan_seconds: 0.5,
        hz: 250.0,
        ..Options::default()
    };
    let report = run(&Mem(&hub), &layout, &opts, "mem", &mut |_| true);
    let mut bus = hub.endpoint();
    let end = std::time::Instant::now() + Duration::from_millis(250);
    let mut last = None;
    while std::time::Instant::now() < end {
        if let Ok(Some(f)) = bus.recv(Duration::from_millis(5)) {
            if let Some((1, error, state)) = decode_heartbeat(&f) {
                last = Some((error, state));
            }
        }
    }
    (report, last)
}

fn status<'a>(r: &'a Report, stage: &str) -> &'a str {
    r.stages
        .iter()
        .find(|s| s.name == stage)
        .map_or("absent", |s| s.status.name())
}

#[test]
fn a_finished_index_search_passes_its_stage_and_the_run_goes_on_to_the_jog() {
    let (r, _) = commission_indexed(Some(Duration::from_millis(300)));
    assert_eq!(status(&r, "index"), "pass", "{}", r.to_json());
    assert_ne!(status(&r, "jog"), "skipped", "{}", r.to_json());
}

#[test]
fn an_index_search_that_never_finishes_fails_the_run_with_the_axis_idle_and_no_jog() {
    let (r, state) = commission_indexed(None);
    assert_eq!(status(&r, "index"), "fail", "{}", r.to_json());
    assert_eq!(
        (
            status(&r, "jog"),
            status(&r, "host_silence"),
            status(&r, "safe_stop")
        ),
        ("skipped", "skipped", "skipped"),
        "{}",
        r.to_json()
    );
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
    assert_eq!(
        state,
        Some((0, 1)),
        "the axis must be idle, not still searching"
    );
}
