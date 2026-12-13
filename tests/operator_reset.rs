//! The operator reset of the coordinated safe stop: refused while a joint is faulted or silent, accepted once every joint is healthy and reporting again, and each request is logged as a reset event.

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
use quantum_control_core::can::driver::{FaultPolicy, JointFaults};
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
use quantum_control_core::sim::SimMotor;
use quantum_control_core::supervisor::Limits;
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const UNITS: Units = Units::new(5.0);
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

type Take = fn(&mut CanSensor<StepBus<2>, Cia402<2>, 2>, &mut [Observation; 64]) -> Tapped;

struct Rig {
    world: StepWorld<2>,
    sim: SimCia402<2>,
    muted: Arc<AtomicBool>,
    plant: Arc<Mutex<SimMotor<2>>>,
    reset_bus: StepBus<2>,
    codec: Cia402<2>,
    shared: Arc<Shared<2>>,
    sensor: ObservedSensor<CanSensor<StepBus<2>, Cia402<2>, 2>, Take, 2>,
    motor: ObservedMotor<CanMotor<StepBus<2>, Cia402<2>, 2>, 2>,
    buffer: Buffer,
    logger: std::thread::JoinHandle<quantum_control_core::events::LogSummary>,
}

const FREE: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

fn rig() -> Rig {
    rig_with(|d| d, [FREE; 2])
}

fn rig_with(tune: impl FnOnce(SimDrive<2>) -> SimDrive<2>, stops: [(f64, f64); 2]) -> Rig {
    let sim = SimCia402::new([1, 2], [UNITS; 2]);
    let muted = Arc::new(AtomicBool::new(false));
    let drive = tune(SimDrive::new(Box::new(Mute {
        inner: sim.clone(),
        muted: muted.clone(),
    })));
    let plant = drive.plant();
    let world = StepWorld::<2>::with_drive(drive);
    let codec = Cia402::new([1, 2], [UNITS; 2], GUARD, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    for node in [1, 2] {
        configure(
            &mut setup,
            node,
            ControlMode::Velocity,
            &UNITS,
            GUARD,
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
    let faults = JointFaults::default();
    let inner = CanSensor::new(world.endpoint(true), codec.clone(), MS)
        .with_fault_policy(FaultPolicy::AxisGroups([0, 1]), faults.clone())
        .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::with_stops(
        sink,
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
        stops,
    );
    let take: Take = |s, out| tap_silent(s, out, 15 * MS);
    let limits = Limits {
        decel_rad_s2: [5.0, 3.0],
        modes: [ControlMode::Velocity; 2],
        inertia_kg_m2: [0.02; 2],
        period_s: 1e-3,
    };
    Rig {
        sensor: ObservedSensor::new(inner, shared.clone(), take),
        motor: ObservedMotor::new(
            CanMotor::new(world.endpoint(false), codec.clone())
                .with_modes([ControlMode::Velocity; 2])
                .with_faults(faults.clone()),
            shared.clone(),
        )
        .with_isolated(faults)
        .with_safe_stop(limits)
        .unwrap(),
        reset_bus: world.endpoint(true),
        codec: codec.clone(),
        world,
        sim,
        muted,
        plant,
        shared,
        buffer,
        logger,
    }
}

impl Rig {
    fn run(&mut self, cycles: usize) {
        for _ in 0..cycles {
            self.motor.write(&[1.0, 1.0]).unwrap();
            self.world
                .sleep_until(self.world.now() + MS, Duration::ZERO);
            let _ = self.sensor.read();
        }
    }

    /// Asks for a reset and runs one cycle so the motor answers it; returns whether it was accepted.
    fn reset(&mut self) -> bool {
        self.shared.request_reset();
        self.run(1);
        self.shared.tripped().is_none()
    }

    fn finish(self) -> Vec<serde_json::Value> {
        drop((self.sensor, self.motor, self.shared));
        self.logger.join().unwrap();
        let text = String::from_utf8(self.buffer.0.lock().unwrap().clone()).unwrap();
        text.lines()
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    }
}

fn resets(lines: &[serde_json::Value]) -> Vec<bool> {
    lines
        .iter()
        .filter(|l| l["event"] == "reset")
        .map(|l| l["accepted"].as_bool().unwrap())
        .collect()
}

#[test]
fn reset_is_refused_while_a_joint_is_faulted_and_accepted_after_it_recovers() {
    let mut r = rig();
    r.run(400);
    r.sim.inject_fault(0);
    r.run(200);
    assert!(
        r.shared.tripped().is_some(),
        "the fault tripped the safe stop"
    );
    assert!(!r.reset(), "refused while joint 0 is faulted");
    assert!(r.shared.tripped().is_some());
    // The operator clears the cause and resets the drive's fault; the drive walks back to Operation enabled.
    r.sim.clear_fault_cause(0);
    r.run(5);
    r.reset_bus.send(&r.codec.fault_reset(0)).unwrap();
    r.run(800);
    use quantum_control_core::can::sim_cia402::State;
    assert_eq!(
        r.sim.state(0),
        State::SwitchOnDisabled,
        "reset of the drive's fault leaves it disabled until re-armed"
    );
    let accepted = r.reset();
    r.run(300);
    let state = r.sim.state(0);
    let lines = r.finish();
    assert_eq!(
        state,
        State::OperationEnabled,
        "the accepted reset lets the drive walk back up"
    );
    assert!(accepted, "accepted once joint 0's fault is cleared");
    assert_eq!(resets(&lines), vec![false, true]);
}

#[test]
fn reset_is_refused_while_a_joint_is_silent_and_accepted_after_it_reports_again() {
    let mut r = rig();
    r.run(400);
    r.muted.store(true, Relaxed);
    r.run(200);
    assert!(
        r.shared.tripped().is_some(),
        "the silence tripped the safe stop"
    );
    assert!(!r.reset(), "refused while joint 0 is silent");
    r.muted.store(false, Relaxed);
    r.run(300);
    let accepted = r.reset();
    let lines = r.finish();
    assert_eq!(resets(&lines), vec![false, accepted]);
    assert!(accepted, "accepted once joint 0 reports again: {lines:?}");
}

/// Runs until the stop trips, checks the reset is refused while the joint stays pinned, has the operator free it and push it by hand, and checks the reset is then accepted.
fn pinned_joint_blocks_the_reset(
    tune: impl FnOnce(SimDrive<2>) -> SimDrive<2>,
    stops: [(f64, f64); 2],
    release: impl FnOnce(&mut SimMotor<2>),
) {
    let mut r = rig_with(tune, stops);
    r.run(1500);
    assert!(
        r.shared.tripped().is_some(),
        "the pinned joint tripped the safe stop"
    );
    assert!(!r.reset(), "refused while joint 0 is still pinned");
    // The operator frees the mechanism and pushes the joint by hand: it reports motion again.
    release(&mut r.plant.lock().unwrap());
    r.run(200);
    r.plant.lock().unwrap().disturbance = [0.0; 2];
    r.run(300);
    assert!(r.reset(), "accepted once joint 0 is free and moving");
    r.run(300);
    assert!(
        r.shared.tripped().is_none(),
        "the stop stays re-armed while joint 0 moves"
    );
    assert_eq!(resets(&r.finish()), vec![false, true]);
}

#[test]
fn reset_is_refused_while_a_joint_is_jammed_and_accepted_once_it_is_free() {
    pinned_joint_blocks_the_reset(
        |d| d.with_mid_jam(0, 0.3, 0.0),
        [FREE; 2],
        |plant| {
            plant.jam_at[0] = None;
            plant.disturbance[0] = -2.0;
        },
    );
}

#[test]
fn reset_is_refused_while_a_joint_is_hard_stopped_and_accepted_once_it_is_free() {
    pinned_joint_blocks_the_reset(
        |d| d.with_hard_stops(0, -1.0, 0.3),
        [(-1.0, 0.3), FREE],
        |plant| {
            plant.stops[0] = (-1.0, 10.0);
            plant.disturbance[0] = -2.0;
        },
    );
}
