//! Commissioning when the CAN controller goes bus-off after the operator confirms, simulated over an in-memory bus whose reads and writes fail the way the SocketCAN bus does ("CAN bus off"): the run must fail closed, no stage after the confirm may pass, and every write after it is refused, so the drives hear no command once the bus is off.

use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::{CommandBus, Frame, FrameBus};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Report};
use quantum_control_core::sim::shared_plant;
use quantum_control_core::traits::IoError;

/// A bus that fails every read and write once 'off' is set.
struct Switched {
    bus: MemBus,
    off: Arc<AtomicBool>,
}

impl FrameBus for Switched {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        if self.off.load(SeqCst) {
            return Err(IoError {
                kind: "CAN bus off: waiting for restart and operator re-enable",
            });
        }
        self.bus.send(frame)
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        if self.off.load(SeqCst) {
            return Err(IoError {
                kind: "CAN bus off",
            });
        }
        self.bus.recv_stamped(timeout)
    }
}

impl CommandBus for Switched {}

struct SwitchedSite<'a> {
    hub: &'a MemHub,
    off: Arc<AtomicBool>,
}

impl SwitchedSite<'_> {
    fn bus(&self) -> Switched {
        Switched {
            bus: self.hub.endpoint(),
            off: self.off.clone(),
        }
    }
}

impl quantum_control_core::commission::Site for SwitchedSite<'_> {
    type Rx = Switched;
    type Tx = Switched;
    type Clk = SystemClock;
    fn rx(&self) -> Result<Switched, String> {
        Ok(self.bus())
    }
    fn pair(&self) -> Result<(Switched, Switched), String> {
        Ok((self.bus(), self.bus()))
    }
    fn clock(&self) -> SystemClock {
        SystemClock::default()
    }
}

fn commission() -> Report {
    let hub = MemHub::new();
    let drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            version: ([4, 4, 58], [0, 6, 12], 0),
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
    let opts = Options {
        yes: false,
        scan_seconds: 0.5,
        hz: 250.0,
        ..Options::default()
    };
    let site = SwitchedSite {
        hub: &hub,
        off: Arc::new(AtomicBool::new(false)),
    };
    let off = site.off.clone();
    let report = run(
        &site,
        &Layout::parse(&text).unwrap(),
        &opts,
        "mem",
        &mut |_| {
            off.store(true, SeqCst);
            true
        },
    );
    drop(drives);
    report
}

#[test]
fn a_bus_off_after_the_confirm_fails_the_run_and_no_later_stage_passes() {
    let r = commission();
    let name = |s: &str| {
        r.stages
            .iter()
            .find(|x| x.name == s)
            .map_or("absent", |x| x.status.name())
    };
    assert_eq!(name("jog"), "fail", "{}", r.to_json());
    assert_ne!(name("host_silence"), "pass", "{}", r.to_json());
    assert_ne!(name("safe_stop"), "pass", "{}", r.to_json());
    assert_eq!(r.status_line(), "status            : fail (exit 1)");
}
