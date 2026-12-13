//! Shared end-to-end harness for per-joint modes: a host loop over any three buses against a simulated drive on a thread, so the in-memory and vcan tests assert the same tracking.

// Each test file uses only part of this harness.
#![allow(dead_code)]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::schedule::Schedule;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::StepWorld;
use quantum_control_core::can::{
    CanMotor, CanSensor, CommandBus, ControlMode, DriveSide, FrameBus, JointCodec,
};
use quantum_control_core::safety::SafetyState;
use quantum_control_core::traits::SensorInput;
use quantum_control_core::{
    run_loop, run_loop_with, LoopConfig, ModeController, PdController, SafetyConfig, StopFlag,
    Watchdog,
};

pub const MODES: [ControlMode; 3] = [
    ControlMode::Position,
    ControlMode::Velocity,
    ControlMode::Torque,
];
/// Joint 0 moves to 1 rad, joint 1 turns at -0.5 rad/s, and joint 2 (PD torque) moves to 0.25 rad, all after 0.2 s.
pub const TARGET: [f64; 3] = [1.0, -0.5, 0.25];

pub struct Tracked {
    pub position: [f64; 3],
    pub velocity: [f64; 3],
    pub safety: SafetyState,
}

/// Runs the loop for 2.5 s at 500 Hz with each joint in its mode in [`MODES`], against a drive of `codec`'s vendor ticking every millisecond on `drive_bus`.
pub fn track<S, M, D, C>(sensor_bus: S, motor_bus: M, drive_bus: D, codec: C) -> Tracked
where
    S: FrameBus,
    M: CommandBus,
    D: FrameBus + Send + 'static,
    C: JointCodec + DriveSide + Copy + Send + 'static,
{
    track_scheduled(
        sensor_bus,
        motor_bus,
        drive_bus,
        codec,
        Schedule::EVERY_CYCLE,
    )
}

/// [`track`] with the joints commanded in the cycles of `schedule` instead of every cycle.
pub fn track_scheduled<S, M, D, C>(
    sensor_bus: S,
    motor_bus: M,
    mut drive_bus: D,
    codec: C,
    schedule: Schedule<3>,
) -> Tracked
where
    S: FrameBus,
    M: CommandBus,
    D: FrameBus + Send + 'static,
    C: JointCodec + DriveSide + Copy + Send + 'static,
{
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let alive = alive.clone();
        thread::spawn(move || {
            let mut sim = SimDrive::<3>::new(Box::new(codec));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                sim.tick(&mut drive_bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let hz = 500.0;
    let mut sensor = CanSensor::<_, _, 3>::new(sensor_bus, codec, Duration::from_millis(2))
        .with_schedule(&schedule);
    let mut motor = CanMotor::<_, _, 3>::new(motor_bus, codec)
        .with_modes(MODES)
        .with_schedule(schedule);
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("first feedback");
    let mut controller = ModeController::new(PdController::<3>::uniform(4.0, 0.4), MODES);
    let safety = SafetyConfig {
        max_consecutive_overruns: 50,
        ..SafetyConfig::default()
    };
    let mut watchdog = Watchdog::<3>::new(safety);
    watchdog.set_channels(controller.channels(&safety, hz));
    watchdog.seed(controller.start(&sensor.read().expect("first sample")));
    let mut setpoints = |t: Duration| {
        if t.as_secs_f64() < 0.2 {
            [0.0; 3]
        } else {
            TARGET
        }
    };
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_millis(2500),
        ..LoopConfig::default()
    };
    let (report, _, _) = run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut controller,
        &mut watchdog,
        &mut setpoints,
        &StopFlag::new(),
    );
    let end = sensor.read().expect("final sample");
    alive.store(false, Ordering::SeqCst);
    drive.join().expect("drive thread");
    Tracked {
        position: end.values,
        velocity: end.velocities,
        safety: report.final_safety,
    }
}

/// `track_scheduled` on virtual time: the drive steps inside the loop's own waits, so the result does not depend on host load.
pub fn track_stepped<C>(codec: C, schedule: Schedule<3>) -> Tracked
where
    C: JointCodec + DriveSide + Copy + Send + 'static,
{
    let world = StepWorld::<3>::new(Box::new(codec));
    let hz = 500.0;
    let mut sensor =
        CanSensor::<_, _, 3>::new(world.endpoint(true), codec, Duration::from_millis(2))
            .with_schedule(&schedule);
    let mut motor = CanMotor::<_, _, 3>::new(world.endpoint(false), codec)
        .with_modes(MODES)
        .with_schedule(schedule);
    sensor
        .wait_for_feedback(Duration::from_secs(2))
        .expect("first feedback");
    let mut controller = ModeController::new(PdController::<3>::uniform(4.0, 0.4), MODES);
    let safety = SafetyConfig {
        max_consecutive_overruns: 50,
        ..SafetyConfig::default()
    };
    let mut watchdog = Watchdog::<3>::new(safety);
    watchdog.set_channels(controller.channels(&safety, hz));
    watchdog.seed(controller.start(&sensor.read().expect("first sample")));
    let mut setpoints = |t: Duration| {
        if t.as_secs_f64() < 0.2 {
            [0.0; 3]
        } else {
            TARGET
        }
    };
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_millis(2500),
        ..LoopConfig::default()
    };
    let (report, _, _) = run_loop_with(
        &world,
        &cfg,
        &mut sensor,
        &mut motor,
        &mut controller,
        &mut watchdog,
        &mut setpoints,
        &StopFlag::new(),
    );
    let end = sensor.read().expect("final sample");
    Tracked {
        position: end.values,
        velocity: end.velocities,
        safety: report.final_safety,
    }
}

/// The tracking every mode must meet: position and PD-torque joints settle on their target, and the speed joint within the drive's P droop.
pub fn assert_tracked(t: &Tracked, position_tol: f64, velocity_tol: f64) {
    assert_eq!(t.safety, SafetyState::Running, "the loop e-stopped");
    assert!(
        (t.position[0] - TARGET[0]).abs() < position_tol,
        "position joint at {}",
        t.position[0]
    );
    assert!(
        (t.velocity[1] - TARGET[1]).abs() < velocity_tol,
        "speed joint at {}",
        t.velocity[1]
    );
    assert!(
        (t.position[2] - TARGET[2]).abs() < position_tol,
        "torque joint at {}",
        t.position[2]
    );
}
