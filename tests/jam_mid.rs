//! Jam versus hard stop in the event log: a joint that binds mid-travel, creeping or fully locked, is a jam; one pinned against a known stop limit it pushes toward is a hard stop.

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
use quantum_control_core::events_tap::{tap, ObservedMotor, ObservedSensor, Shared, Tapped, Watch};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const UNITS: [Units; 1] = [Units::new(5.0)];
const FREE: [(f64, f64); 1] = [(f64::NEG_INFINITY, f64::INFINITY)];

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

type Take = fn(&mut CanSensor<StepBus<1>, Cia402<1>, 1>, &mut [Observation; 64]) -> Tapped;

/// Drives joint 0 at 1 rad/s for 600 ms into 'drive' and returns the (jam, hard stop) records logged, given the stop limits the log knows.
fn run(drive: SimDrive<1>, known_stops: [(f64, f64); 1]) -> (usize, usize) {
    let world = StepWorld::<1>::with_drive(drive);
    let guard = Guard { consumer_ms: 50 };
    let codec = Cia402::new([1], UNITS, guard, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    configure(
        &mut setup,
        1,
        ControlMode::Velocity,
        &UNITS[0],
        guard,
        20 * MS,
    )
    .unwrap();
    for f in codec.arm(0, ControlMode::Velocity) {
        setup.send(&f).unwrap();
    }
    drop(setup);
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 4096);
    let shared = Shared::<1>::with_stops(
        sink.clone(),
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
        known_stops,
    );
    let take: Take = tap;
    let mut sensor = ObservedSensor::new(
        CanSensor::new(world.endpoint(true), codec.clone(), 20 * MS).observe(),
        shared.clone(),
        take,
    );
    let mut motor = ObservedMotor::new(
        CanMotor::new(world.endpoint(false), codec).with_modes([ControlMode::Velocity]),
        shared,
    );
    for _ in 0..600 {
        motor.write(&[1.0]).unwrap();
        world.sleep_until(world.now() + MS, Duration::ZERO);
        let _ = sensor.read();
    }
    drop((sink, sensor, motor));
    logger.join().unwrap();
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    let named = |n: &str| {
        text.lines()
            .filter(|l| l.contains(&format!("\"event\":\"{n}\"")))
            .count()
    };
    (named("jam"), named("hard_stop"))
}

fn drive() -> SimDrive<1> {
    SimDrive::new(Box::new(SimCia402::new([1], UNITS)))
}

#[test]
fn a_jam_that_creeps_mid_travel_is_a_jam() {
    assert_eq!(run(drive().with_mid_jam(0, 0.3, 0.03), FREE), (1, 0));
}

#[test]
fn a_fully_locked_jam_mid_travel_is_a_jam_whether_or_not_the_stop_limits_are_known() {
    assert_eq!(run(drive().with_mid_jam(0, 0.3, 0.0), FREE), (1, 0));
    assert_eq!(
        run(drive().with_mid_jam(0, 0.3, 0.0), [(-1.0, 1.0)]),
        (1, 0)
    );
}

#[test]
fn a_joint_pushing_against_a_known_stop_is_a_hard_stop() {
    assert_eq!(
        run(drive().with_hard_stops(0, -1.0, 0.3), [(-1.0, 0.3)]),
        (0, 1)
    );
}

#[test]
fn a_locked_joint_near_a_stop_it_is_pushing_away_from_is_a_jam() {
    // Pushing up at 0.3 rad with the known stop at the lower limit 0.3 - not the one it pushes toward.
    assert_eq!(run(drive().with_mid_jam(0, 0.3, 0.0), [(0.3, 5.0)]), (1, 0));
}
