//! Commissions the simulated CiA 402 drives over an in-memory bus in real time, with a host loop that can fall behind on a busy machine, so a drive that oscillates between power states instead of reaching Operation enabled shows up without a vcan interface and prints what each drive saw.

use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Site};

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

#[test]
fn three_cia402_drives_settle_in_operation_enabled_without_oscillating_on_a_real_time_bus() {
    let hub = MemHub::new();
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]).with_heartbeat(20);
    let stop = Arc::new(AtomicBool::new(false));
    let drive = std::thread::spawn({
        let (stop, mut bus, sim) = (stop.clone(), hub.endpoint(), sim.clone());
        move || {
            let mut drive = SimDrive::<3>::new(Box::new(sim));
            let mut next = Instant::now();
            while !stop.load(Relaxed) {
                drive.tick(&mut bus).expect("sim drive tick");
                next += Duration::from_millis(1);
                std::thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        }
    });
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} cia402 id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 rated=5\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).unwrap_or_else(|e| panic!("{e:?}"));
    let opts = Options {
        yes: true,
        scan_seconds: 0.6,
        ..Options::default()
    };
    let report = run(&Mem(hub), &layout, &opts, "mem", &mut |_| true);
    stop.store(true, Relaxed);
    drive.join().expect("drive thread");
    let seen = format!(
        "{}\n  drives as they saw it:\n  {}",
        report.to_json(),
        sim.report()
    );
    // A host that reads its feedback late must not make the power state machine oscillate: a clean bring-up is about a dozen changes per drive, the oscillation was over a thousand.
    for j in 0..3 {
        assert!(
            sim.state_changes(j) < 60,
            "joint {j} changed state {} times: {seen}",
            sim.state_changes(j)
        );
    }
    // A busy machine can still make a jog miss deadlines; a drive that never became ready is what this test is about.
    assert!(
        !seen.contains("not ready to act") && !seen.contains("did not move"),
        "{seen}"
    );
}
