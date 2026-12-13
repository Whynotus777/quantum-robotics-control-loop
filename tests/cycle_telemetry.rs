//! Per-cycle telemetry: a CAN loop emits one versioned JSON line per cycle with its latency, bus load and stale feedback count, and the bus bit counters behind it are exact.

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::bus_load::{
    exact_fd_bits, worst_case_bits, worst_case_bits_extended, BusBudget,
};
use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::{AkServo, CanMotor, CanSensor, FrameBus, GenericV1};
use quantum_control_core::telemetry::{spawn_jsonl_collector, SCHEMA};
use quantum_control_core::traits::MotorOutput;
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

/// A writer the test can read back after the collector thread has flushed it.
#[derive(Clone, Default)]
struct Sink(Arc<Mutex<Vec<u8>>>);

impl Write for Sink {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(buf);
        Ok(buf.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn the_motor_counts_the_worst_case_bits_of_every_frame_it_sends() {
    let hub = MemHub::new();
    let mut standard = CanMotor::<_, _, 3>::new(hub.endpoint(), GenericV1);
    standard.write(&[0.0; 3]).unwrap();
    assert_eq!(standard.bus_bits(), 3 * u64::from(worst_case_bits(8)));

    let servo = AkServo::new([1, 2, 3], Default::default()).unwrap();
    let mut extended = CanMotor::<_, _, 3>::new(hub.endpoint(), servo);
    extended.write(&[0.0; 3]).unwrap();
    assert_eq!(
        extended.bus_bits(),
        3 * u64::from(worst_case_bits_extended(4))
    );
}

#[test]
fn a_motor_on_a_can_fd_bus_counts_each_frame_with_its_data_phase_at_the_data_rate() {
    let budget = BusBudget::fd(1_000_000, 5_000_000, 0.7);
    let hub = MemHub::new();
    let mut classic = CanMotor::<_, _, 3>::new(hub.endpoint(), GenericV1);
    let mut fd = CanMotor::<_, _, 3>::new(hub.endpoint(), GenericV1).with_budgets(vec![budget]);
    let mut frames = hub.endpoint();
    let command = [0.5; 3];
    classic.write(&command).unwrap();
    fd.write(&command).unwrap();
    let expect: u64 = std::iter::from_fn(|| frames.recv(Duration::ZERO).unwrap())
        .take(3)
        .map(|f| {
            let (nominal, data) = exact_fd_bits(&f);
            (f64::from(nominal) + f64::from(data) / 5.0).ceil() as u64
        })
        .sum();
    assert_eq!(fd.bus_bits(), expect);
    assert!(
        fd.bus_bits() < classic.bus_bits() / 2,
        "{} {}",
        fd.bus_bits(),
        classic.bus_bits()
    );
}

#[test]
fn every_cycle_reports_latency_bus_load_and_stale_feedback_as_a_versioned_line() {
    let hub = MemHub::new();
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let (alive, mut bus) = (alive.clone(), hub.endpoint());
        thread::spawn(move || {
            let mut sim = SimDrive::<3>::new(Box::new(GenericV1));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                sim.tick(&mut bus).unwrap();
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let mut sensor = CanSensor::<_, _, 3>::new(hub.endpoint(), GenericV1, Duration::from_millis(2));
    let mut motor = CanMotor::<_, _, 3>::new(hub.endpoint(), GenericV1);
    sensor.wait_for_feedback(Duration::from_secs(2)).unwrap();
    let sink = Sink::default();
    let (tx, collector) = spawn_jsonl_collector(sink.clone());
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_millis(400),
        bus_bps: 1e6,
        telemetry: Some(tx),
        ..LoopConfig::default()
    };
    let safety = SafetyConfig {
        max_consecutive_overruns: 50,
        ..SafetyConfig::default()
    };
    let (_, _, _) = run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut PdController::<3>::uniform(4.0, 0.4),
        &mut Watchdog::<3>::new(safety),
        &mut |_: Duration| [0.5; 3],
        &StopFlag::new(),
    );
    drop(cfg);
    let summary = collector.join().unwrap();
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();

    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    let lines: Vec<serde_json::Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(lines.len() as u64, summary.received);
    assert!(lines.len() >= 150, "{} cycles", lines.len());
    assert!(lines
        .iter()
        .all(|l| l["schema"] == SCHEMA && l["event"] == "cycle"));
    assert!(lines.iter().all(|l| l["latency_ns"].as_u64().unwrap() > 0));
    // Three commands out and about two feedback rounds of three frames in per 2 ms cycle, each 135 bits worst case, on a 1 Mbit/s bus.
    let load: f64 = lines
        .iter()
        .map(|l| l["bus_load"].as_f64().unwrap())
        .sum::<f64>()
        / lines.len() as f64;
    assert!((0.3..0.9).contains(&load), "mean bus load {load}");
    let stale: Vec<u64> = lines
        .iter()
        .map(|l| l["stale_feedback"].as_u64().unwrap())
        .collect();
    assert!(stale.windows(2).all(|w| w[0] <= w[1]), "a running count");
    assert_eq!(*stale.last().unwrap(), summary.stale_feedback);
}
