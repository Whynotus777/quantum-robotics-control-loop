//! A simulated joint drive on a CAN bus: it reads one vendor's host frames, tracks the commanded mode on a plant with its own control law, and answers with that vendor's feedback, so the example drive and the end-to-end tests share one drive.

use std::time::{Duration, Instant};

use super::{ControlMode, DriveMsg, DriveSide, FrameBus, JointCommand, JointFeedback};
use crate::sim::{shared_plant, SharedMotor, SimSensor};
use crate::traits::{IoError, MotorOutput, SensorInput};

/// Plant inertia (kg m^2) and viscous damping (N m s/rad) of every simulated joint.
const INERTIA: f64 = 0.02;
const DAMPING: f64 = 0.05;
/// Torque limit of the drive's own loops (N m).
const MAX_TORQUE: f64 = 5.0;

/// Torque the drive applies to follow `c` from its measured state: the command itself in torque mode, a P law on speed in velocity
/// mode (a 9 % droop against the plant's damping) and a PD law in position mode, within [`MAX_TORQUE`].
pub fn tracking_torque(c: &JointCommand, position_rad: f64, velocity_rad_s: f64) -> f64 {
    match c.mode {
        ControlMode::Torque => c.torque_nm,
        ControlMode::Velocity => 0.5 * (c.velocity_rad_s - velocity_rad_s),
        ControlMode::Position => 20.0 * (c.position_rad - position_rad) - 0.5 * velocity_rad_s,
    }
    .clamp(-MAX_TORQUE, MAX_TORQUE)
}

/// `N` simulated joints of one vendor on one bus.
pub struct SimDrive<const N: usize> {
    side: Box<dyn DriveSide + Send>,
    motor: SharedMotor<N>,
    sensor: SimSensor<N>,
    target: [JointCommand; N],
}

impl<const N: usize> SimDrive<N> {
    pub fn new(side: Box<dyn DriveSide + Send>) -> Self {
        let plant = shared_plant::<N>(INERTIA, DAMPING);
        Self {
            side,
            motor: SharedMotor(plant.clone()),
            sensor: SimSensor::new(plant),
            target: [JointCommand::default(); N],
        }
    }

    /// Puts a mechanical hard stop under joint `joint` at `at_rad`, for homing tests.
    pub fn with_hard_stop(self, joint: usize, at_rad: f64) -> Self {
        self.motor.0.lock().expect("plant poisoned").hard_stop[joint] = Some(at_rad);
        self
    }

    /// Makes the plant integrate on a virtual clock whose time `tick` reads from the bus (see `set_clock` on the plant).
    pub fn on_bus_clock(&mut self, now: Instant) {
        self.motor.0.lock().expect("plant poisoned").set_clock(now);
    }

    /// One tick, meant to run every millisecond: takes the host frames waiting on `bus`, applies each joint's tracking torque to the
    /// plant and sends every joint's feedback. An e-stop frame cuts the plant's torque for good.
    pub fn tick<B: FrameBus>(&mut self, bus: &mut B) -> Result<(), IoError> {
        if let Ok(mut p) = self.motor.0.lock() {
            if p.clock.is_some() {
                p.set_clock(bus.now());
            }
        }
        while let Some(frame) = bus.recv(Duration::ZERO)? {
            match self.side.decode_host(&frame) {
                Some(DriveMsg::Command(j, c)) if j < N => self.target[j] = c,
                Some(DriveMsg::Estop(_)) => self.motor.emergency_stop()?,
                _ => {}
            }
        }
        let s = self.sensor.read()?;
        let mut torque = [0.0; N];
        for (j, c) in self.target.iter().enumerate() {
            torque[j] = tracking_torque(c, s.values[j], s.velocities[j]);
        }
        self.motor.write(&torque)?;
        let s = self.sensor.read()?;
        for (j, &torque_nm) in torque.iter().enumerate() {
            let fb = JointFeedback {
                position_rad: s.values[j],
                velocity_rad_s: s.velocities[j],
                torque_nm,
            };
            bus.send(&self.side.encode_feedback(j, &fb))?;
        }
        Ok(())
    }
}
