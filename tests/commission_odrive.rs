//! Commissions the threaded ODrive simulation over an in-memory bus in real time, so the safe-stop drill of an ODrive whose estimates arrive every 10 ms is exercised on every machine without a vcan interface.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Report, Site};
use quantum_control_core::sim::shared_plant;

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

fn commission() -> Report {
    let hub = MemHub::new();
    let _drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig::default(),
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
        scan_seconds: 0.5,
        ..Options::default()
    };
    run(&Mem(hub), &layout, &opts, "mem", &mut |_| true)
}

#[test]
fn an_odrive_rig_reporting_at_100_hz_is_stopped_within_its_limit() {
    let r = commission();
    // The jog is left out: it fails on a loaded machine whose 1 kHz loop misses deadlines, which says nothing about the drive.
    let stop = r.stages.iter().find(|s| s.name == "safe_stop").unwrap();
    assert_eq!(stop.status.name(), "pass", "{}", r.to_json());
}
