//! The event log on the stepped bus with a simulated CiA 402 servo: schema round trip, comm loss, quick stop, emergency frames, drive state changes, jam and hard stop, the fixed telemetry rate, and that a stalled logger never holds the control thread.

use std::io::Write;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{
    CanMotor, CanSensor, ControlMode, FrameBus, JointCodec, Observation,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::events::{spawn_logger, Event, EventSink, Record, Trigger, SCHEMA};
use quantum_control_core::events_tap::{
    tap_silent, ObservedMotor, ObservedSensor, Shared, Tapped, Watch,
};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const FREE: [(f64, f64); 1] = [(f64::NEG_INFINITY, f64::INFINITY)];
const UNITS: [Units; 1] = [Units::new(5.0)];
const GUARD: Guard = Guard { consumer_ms: 50 };

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

impl Buffer {
    fn lines(&self) -> Vec<serde_json::Value> {
        String::from_utf8(self.0.lock().unwrap().clone())
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str(l).expect("json line"))
            .collect()
    }
}

fn events(lines: &[serde_json::Value], name: &str) -> Vec<serde_json::Value> {
    lines
        .iter()
        .filter(|l| l["event"] == name)
        .cloned()
        .collect()
}

type Take = fn(&mut CanSensor<StepBus<1>, Cia402<1>, 1>, &mut [Observation; 64]) -> Tapped;

struct Rig {
    world: StepWorld<1>,
    sim: SimCia402<1>,
    sensor: ObservedSensor<CanSensor<StepBus<1>, Cia402<1>, 1>, Take, 1>,
    motor: ObservedMotor<CanMotor<StepBus<1>, Cia402<1>, 1>, 1>,
    buffer: Buffer,
    logger: Option<std::thread::JoinHandle<quantum_control_core::events::LogSummary>>,
    sink: EventSink,
}

fn rig(mode: ControlMode, watch: Watch, drive: Option<SimDrive<1>>, stops: [(f64, f64); 1]) -> Rig {
    let sim = SimCia402::new([1], UNITS);
    let world = match drive {
        Some(d) => StepWorld::<1>::with_drive(d),
        None => StepWorld::<1>::new(Box::new(sim.clone())),
    };
    let codec = Cia402::new([1], UNITS, GUARD, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    configure(&mut setup, 1, mode, &UNITS[0], GUARD, 20 * MS).expect("configure");
    for f in codec.arm(0, mode) {
        setup.send(&f).unwrap();
    }
    drop(setup);
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 4096);
    let shared = Shared::<1>::with_stops(sink.clone(), watch, stops);
    let sensor = CanSensor::new(world.endpoint(true), codec.clone(), 20 * MS).observe();
    let take: Take = |s, out| tap_silent(s, out, 15 * MS);
    Rig {
        sensor: ObservedSensor::new(sensor, shared.clone(), take),
        motor: ObservedMotor::new(
            CanMotor::new(world.endpoint(false), codec).with_modes([mode]),
            shared,
        ),
        world,
        sim,
        buffer,
        logger: Some(logger),
        sink,
    }
}

impl Rig {
    fn cycle(&mut self, value: f64) {
        let _ = self.motor.write(&[value]);
        self.world
            .sleep_until(self.world.now() + MS, Duration::ZERO);
        let _ = self.sensor.read();
    }

    fn run(&mut self, value: f64, cycles: usize) {
        for _ in 0..cycles {
            self.cycle(value);
        }
    }

    /// Drops the sink so the logger finishes, and returns the lines it wrote.
    fn finish(mut self) -> Vec<serde_json::Value> {
        drop(self.sink);
        drop(self.sensor);
        drop(self.motor);
        self.logger.take().unwrap().join().unwrap();
        self.buffer.lines()
    }
}

#[test]
fn every_event_kind_round_trips_through_its_json_line() {
    let base = Record {
        cycle: 7,
        t_ns: 123,
        joint: 1,
        event: Event::Telemetry,
        position_rad: 0.5,
        velocity_rad_s: -1.25,
        torque_nm: f64::NAN,
        state: 0x27,
    };
    let kinds = [
        Event::CommLoss,
        Event::QuickStop,
        Event::Jam,
        Event::HardStop,
        Event::Emergency { code: 0x1000 },
        Event::StateChange {
            from: 0x21,
            to: 0x27,
        },
        Event::Telemetry,
        Event::Supervisor {
            trigger: Trigger::Jam,
            stopped: true,
        },
    ];
    for event in kinds {
        let r = Record { event, ..base };
        let v: serde_json::Value = serde_json::from_str(&r.to_jsonl()).unwrap();
        assert_eq!(v["schema"], SCHEMA);
        assert_eq!(v["event"], event.name());
        assert_eq!(v["cycle"], 7);
        assert_eq!(v["t_ns"], 123);
        assert_eq!(v["joint"], 1);
        assert_eq!(v["position_rad"], 0.5);
        assert_eq!(v["velocity_rad_s"], -1.25);
        assert!(v["torque_nm"].is_null(), "a non-finite value is null");
        assert_eq!(v["state"], 0x27);
        match event {
            Event::Emergency { code } => assert_eq!(v["code"], code),
            Event::StateChange { from, to } => {
                assert_eq!(v["from"], from);
                assert_eq!(v["to"], to);
            }
            Event::Supervisor { .. } => {
                assert_eq!(v["trigger"], "jam");
                assert_eq!(v["phase"], "stopped");
            }
            _ => {}
        }
    }
    let doc = std::fs::read_to_string("docs/event_log_schema.md").expect("schema doc");
    assert!(doc.contains(SCHEMA));
    for event in kinds {
        assert!(
            doc.contains(event.name()),
            "schema doc names {}",
            event.name()
        );
    }
}

#[test]
fn telemetry_is_logged_per_joint_at_the_configured_rate() {
    let mut r = rig(
        ControlMode::Velocity,
        Watch {
            telemetry_every: 10,
            ..Watch::default()
        },
        None,
        FREE,
    );
    r.run(1.0, 101);
    let lines = r.finish();
    let t = events(&lines, "telemetry");
    assert_eq!(t.len(), 11, "cycles 0, 10, .. 100");
    let cycles: Vec<u64> = t.iter().map(|l| l["cycle"].as_u64().unwrap()).collect();
    assert_eq!(cycles, (0..=10).map(|i| i * 10 + 1).collect::<Vec<_>>());
    assert!(t.iter().all(|l| l["joint"] == 0));
    assert!(t.last().unwrap()["velocity_rad_s"].as_f64().unwrap() > 0.5);
}

#[test]
fn the_drive_states_on_the_way_to_enabled_are_logged_as_changes() {
    let mut r = rig(ControlMode::Velocity, Watch::default(), None, FREE);
    r.run(1.0, 30);
    let lines = r.finish();
    let changes = events(&lines, "state_change");
    assert!(changes.len() >= 2, "{changes:?}");
    assert_eq!(
        changes.last().unwrap()["to"].as_u64().unwrap() & 0x6f,
        0x27,
        "ends in Operation enabled"
    );
}

#[test]
fn a_fault_logs_an_emergency_frame_and_the_state_change_to_fault() {
    let mut r = rig(ControlMode::Velocity, Watch::default(), None, FREE);
    r.run(1.0, 30);
    r.sim.inject_fault(0);
    r.run(1.0, 10);
    let lines = r.finish();
    let emcy = events(&lines, "emergency");
    assert_eq!(emcy.len(), 1, "{lines:?}");
    assert_eq!(emcy[0]["code"], 0x1000);
    assert!(events(&lines, "state_change")
        .iter()
        .any(|c| c["to"].as_u64().unwrap() & 0x4f == 0x08));
}

#[test]
fn a_drive_that_stops_answering_is_logged_as_comm_loss() {
    let mut r = rig(ControlMode::Velocity, Watch::default(), None, FREE);
    r.run(1.0, 30);
    // The host keeps cycling but sends no more commands or SYNC, so the SYNC-paced drive sends no more feedback.
    for _ in 0..30 {
        r.world.sleep_until(r.world.now() + MS, Duration::ZERO);
        let _ = r.sensor.read();
    }
    let lines = r.finish();
    assert_eq!(events(&lines, "comm_loss").len(), 1, "{lines:?}");
}

#[test]
fn a_host_that_stops_commanding_leaves_the_drive_in_quick_stop_which_is_logged() {
    let mut r = rig(ControlMode::Velocity, Watch::default(), None, FREE);
    r.run(1.0, 800);
    // The host keeps reading but stops sending commands, SYNC and heartbeats; it asks for the state with a SYNC from another endpoint.
    let mut tx = r.world.endpoint(false);
    let sync = quantum_control_core::can::cia402::can_frame(0x080, 0, [0; 8]);
    for _ in 0..120 {
        tx.send(&sync).unwrap();
        r.world.sleep_until(r.world.now() + MS, Duration::ZERO);
        let _ = r.sensor.read();
    }
    let lines = r.finish();
    assert_eq!(events(&lines, "quick_stop").len(), 1, "{lines:?}");
}

fn drive_with(stops: Option<(f64, f64)>, jam: Option<f64>) -> SimDrive<1> {
    let mut d = SimDrive::new(Box::new(SimCia402::new([1], UNITS)));
    if let Some((lo, hi)) = stops {
        d = d.with_hard_stops(0, lo, hi);
    }
    if let Some(nm) = jam {
        d = d.with_jam(0, nm);
    }
    d
}

#[test]
fn a_joint_pinned_against_a_hard_stop_is_logged_as_hard_stop() {
    let mut r = rig(
        ControlMode::Torque,
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
        Some(drive_with(Some((-0.1, 0.1)), None)),
        [(-0.1, 0.1)],
    );
    r.run(1.0, 400);
    let lines = r.finish();
    assert_eq!(events(&lines, "hard_stop").len(), 1, "{lines:?}");
    assert!(events(&lines, "jam").is_empty());
}

#[test]
fn a_stalled_logger_never_holds_the_control_thread_and_drops_are_counted() {
    let gate = Arc::new((Mutex::new(false), std::sync::Condvar::new()));
    struct Slow(Arc<(Mutex<bool>, std::sync::Condvar)>);
    impl Write for Slow {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            let (lock, cv) = &*self.0;
            let mut open = lock.lock().unwrap();
            while !*open {
                open = cv.wait(open).unwrap();
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let (sink, logger) = spawn_logger(Slow(gate.clone()), 8);
    let record = Record {
        cycle: 1,
        t_ns: 0,
        joint: 0,
        event: Event::Telemetry,
        position_rad: 0.0,
        velocity_rad_s: 0.0,
        torque_nm: 0.0,
        state: 0,
    };
    // The logger is blocked inside its first write, so the queue fills and stays full.
    let started = std::time::Instant::now();
    for _ in 0..100_000 {
        sink.emit(record);
    }
    let elapsed = started.elapsed();
    assert!(sink.dropped() > 90_000, "dropped {}", sink.dropped());
    assert!(
        elapsed < Duration::from_secs(2),
        "100k emits took {elapsed:?} against a stalled logger"
    );
    *gate.0.lock().unwrap() = true;
    gate.1.notify_all();
    drop(sink);
    let summary = logger.join().unwrap();
    assert_eq!(summary.dropped + summary.written, 100_000);
}
