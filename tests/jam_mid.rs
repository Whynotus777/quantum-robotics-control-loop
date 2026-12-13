//! A simulated joint that binds mid-travel, away from any stop, and keeps creeping while the drive pushes: the event log must call it a jam, not a hard stop.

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
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{ObservedMotor, ObservedSensor, Shared, Watch};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const UNITS: [Units; 1] = [Units::new(5.0)];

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

type Take = fn(&mut CanSensor<StepBus<1>, Cia402<1>, 1>, &mut [Observation; 64]) -> usize;

#[test]
fn a_jam_mid_travel_is_logged_as_a_jam_and_not_as_a_hard_stop() {
    let sim = SimCia402::new([1], UNITS);
    // No stops anywhere: the joint seizes at 0.3 rad and creeps on slowly.
    let drive = SimDrive::new(Box::new(sim)).with_mid_jam(0, 0.3, 0.03);
    let world = StepWorld::<1>::with_drive(drive);
    let codec = Cia402::new([1], UNITS, Guard { consumer_ms: 50 }, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    configure(
        &mut setup,
        1,
        ControlMode::Velocity,
        &UNITS[0],
        Guard { consumer_ms: 50 },
        20 * MS,
    )
    .unwrap();
    for f in codec.arm(0, ControlMode::Velocity) {
        setup.send(&f).unwrap();
    }
    drop(setup);
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 4096);
    let shared = Shared::<1>::new(
        sink.clone(),
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
    );
    let take: Take = |s, out| s.take_observed(out);
    let mut sensor = ObservedSensor::new(
        CanSensor::new(world.endpoint(true), codec.clone(), 20 * MS).observe(),
        shared.clone(),
        take,
    );
    let mut motor = ObservedMotor::new(
        CanMotor::new(world.endpoint(false), codec).with_modes([ControlMode::Velocity]),
        shared,
    );
    let mut position = 0.0;
    for _ in 0..600 {
        motor.write(&[1.0]).unwrap();
        world.sleep_until(world.now() + MS, Duration::ZERO);
        if let Ok(s) = sensor.read() {
            position = s.values[0];
        }
    }
    drop(sink);
    drop(sensor);
    drop(motor);
    logger.join().unwrap();
    let lines: Vec<serde_json::Value> = String::from_utf8(buffer.0.lock().unwrap().clone())
        .unwrap()
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let named = |n: &str| lines.iter().filter(|l| l["event"] == n).count();
    assert!(position > 0.3, "the joint passed the jam point: {position}");
    assert_eq!(named("jam"), 1, "{lines:?}");
    assert_eq!(named("hard_stop"), 0, "{lines:?}");
}
