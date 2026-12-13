//! Comm loss is logged only for the joint that went silent: two CiA 402 joints, joint 0 stops reporting while joint 1 keeps answering, and only joint 0 gets a comm_loss record.

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{
    CanMotor, CanSensor, ControlMode, DriveMsg, DriveSide, Frame, FrameBus, JointCodec,
    JointFeedback, Observation,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{
    tap_silent, ObservedMotor, ObservedSensor, Shared, Tapped, Watch,
};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const UNITS: Units = Units::new(5.0);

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

/// Joint 0 can be silenced: its feedback then goes out under an id nobody listens to.
struct Mute {
    inner: SimCia402<2>,
    muted: Arc<AtomicBool>,
}

impl Mute {
    fn gag(&self, joint: usize, mut f: Frame) -> Frame {
        if joint == 0 && self.muted.load(Relaxed) {
            f.id = 0x7F0;
        }
        f
    }
}

impl DriveSide for Mute {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        self.inner.decode_host(f)
    }
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        self.gag(joint, self.inner.encode_feedback(joint, fb))
    }
    fn respond(&self, f: &Frame) -> Option<Frame> {
        self.inner.respond(f)
    }
    fn encode_aux(&self, joint: usize, fb: &JointFeedback) -> Option<Frame> {
        self.inner.encode_aux(joint, fb).map(|f| self.gag(joint, f))
    }
    fn feedback_due(&self) -> bool {
        self.inner.feedback_due()
    }
    fn on_tick(&self, now: std::time::Instant) -> (Vec<Frame>, Vec<DriveMsg>) {
        self.inner.on_tick(now)
    }
}

type Take =
    Box<dyn FnMut(&mut CanSensor<StepBus<2>, Cia402<2>, 2>, &mut [Observation; 64]) -> Tapped>;

#[test]
fn only_the_joint_that_went_silent_logs_comm_loss() {
    let sim = SimCia402::new([1, 2], [UNITS; 2]);
    let muted = Arc::new(AtomicBool::new(false));
    let world = StepWorld::<2>::with_drive(SimDrive::new(Box::new(Mute {
        inner: sim,
        muted: muted.clone(),
    })));
    let guard = Guard { consumer_ms: 50 };
    let codec = Cia402::new([1, 2], [UNITS; 2], guard, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    for node in [1, 2] {
        configure(
            &mut setup,
            node,
            ControlMode::Velocity,
            &UNITS,
            guard,
            20 * MS,
        )
        .unwrap();
    }
    for joint in 0..2 {
        for f in codec.arm(joint, ControlMode::Velocity) {
            setup.send(&f).unwrap();
        }
    }
    drop(setup);
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::new(sink.clone(), Watch::default());
    let take: Take = Box::new(|s, out| tap_silent(s, out, 15 * MS));
    let mut sensor = ObservedSensor::new(
        CanSensor::new(world.endpoint(true), codec.clone(), MS).observe(),
        shared.clone(),
        take,
    );
    let mut motor = ObservedMotor::new(
        CanMotor::new(world.endpoint(false), codec).with_modes([ControlMode::Velocity; 2]),
        shared,
    );
    for k in 0..700 {
        if k == 400 {
            muted.store(true, Relaxed);
        }
        motor.write(&[1.0, 1.0]).unwrap();
        world.sleep_until(world.now() + MS, Duration::ZERO);
        let _ = sensor.read();
    }
    drop((sink, sensor, motor));
    logger.join().unwrap();
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    let lines: Vec<serde_json::Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let lost: Vec<u64> = lines
        .iter()
        .filter(|l| l["event"] == "comm_loss")
        .map(|l| l["joint"].as_u64().unwrap())
        .collect();
    assert_eq!(lost, vec![0], "{lines:?}");
}
