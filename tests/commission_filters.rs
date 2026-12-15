//! Commissions three simulated CiA 402 drives over an in-memory bus through a site that records every kernel filter a stage asks for, and checks that each stage that hears one joint's frames asks for that node's exact ids and no other node's.

use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Site};

/// A site that serves from one hub and notes the filters of every `pair_for`.
struct Recording(MemHub, Mutex<Vec<Vec<(u32, u32)>>>);

impl Site for Recording {
    type Rx = MemBus;
    type Tx = MemBus;
    type Clk = SystemClock;
    fn rx(&self) -> Result<MemBus, String> {
        Ok(self.0.endpoint())
    }
    fn pair(&self) -> Result<(MemBus, MemBus), String> {
        Ok((self.0.endpoint(), self.0.endpoint()))
    }
    fn pair_for(&self, filters: &[(u32, u32)]) -> Result<(MemBus, MemBus), String> {
        self.1.lock().expect("filters").push(filters.to_vec());
        self.pair()
    }
    fn clock(&self) -> SystemClock {
        SystemClock::default()
    }
}

#[test]
fn every_stage_that_hears_one_joint_asks_for_that_nodes_exact_ids_only() {
    let hub = MemHub::new();
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]).with_heartbeat(20);
    let stop = Arc::new(AtomicBool::new(false));
    let drive = std::thread::spawn({
        let (stop, mut bus) = (stop.clone(), hub.endpoint());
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
    let site = Recording(hub, Mutex::default());
    let _ = run(&site, &layout, &opts, "mem", &mut |_| true);
    stop.store(true, Relaxed);
    drive.join().expect("drive thread");
    let asked = site.1.lock().expect("filters").clone();
    // Per joint a jog, a silence stage (sensor, then the statusword query) and the resume listen; then the coordinated safe stop on all three.
    assert!(
        asked.len() >= 7,
        "stages asked for {} filtered sockets: {asked:?}",
        asked.len()
    );
    for filters in &asked {
        assert!(
            filters.iter().all(|&(_, mask)| mask == 0x7FF),
            "a mask that spans nodes: {filters:?}"
        );
        assert!(
            filters
                .iter()
                .all(|&(id, _)| (1..=3).contains(&(id & 0x7F))),
            "an id of a node outside the layout: {filters:?}"
        );
    }
    let nodes = |f: &[(u32, u32)]| {
        let mut n: Vec<_> = f.iter().map(|&(id, _)| id & 0x7F).collect();
        n.sort_unstable();
        n.dedup();
        n.len()
    };
    assert!(
        asked.iter().any(|f| nodes(f) == 1),
        "no stage listened to one node: {asked:?}"
    );
    assert!(
        asked.iter().any(|f| nodes(f) == 3),
        "the safe stop did not listen to its three: {asked:?}"
    );
}
