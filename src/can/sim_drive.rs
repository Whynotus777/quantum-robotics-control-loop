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
    /// Per joint, the torque (N m) a jammed mechanism makes the drive draw while the joint is pinned against a stop; 0 for none.
    jam_nm: [f64; N],
    /// Per joint, the communication-interruption protection time the host configured (0: none), the time since the drive last heard that joint's command, and when the last tick ran.
    watchdog: [Duration; N],
    quiet: [Duration; N],
    last_tick: Option<Instant>,
    /// The plant's time is set by the caller through set_time, not read from the bus.
    manual_time: bool,
}

impl<const N: usize> SimDrive<N> {
    pub fn new(side: Box<dyn DriveSide + Send>) -> Self {
        let plant = shared_plant::<N>(INERTIA, DAMPING);
        Self {
            side,
            motor: SharedMotor(plant.clone()),
            sensor: SimSensor::new(plant),
            target: [JointCommand::default(); N],
            jam_nm: [0.0; N],
            watchdog: [Duration::ZERO; N],
            quiet: [Duration::ZERO; N],
            last_tick: None,
            manual_time: false,
        }
    }

    /// Puts mechanical hard stops around joint `joint` at `lower_rad` and `upper_rad`, for homing tests.
    pub fn with_hard_stops(self, joint: usize, lower_rad: f64, upper_rad: f64) -> Self {
        self.motor.0.lock().expect("plant poisoned").stops[joint] = (lower_rad, upper_rad);
        self
    }

    /// Makes joint `joint` draw at least `nm` in the direction it pushes whenever it is pinned against a stop, as a seized or jammed mechanism does.
    pub fn with_jam(mut self, joint: usize, nm: f64) -> Self {
        self.jam_nm[joint] = nm;
        self
    }

    /// Seizes joint 'joint' once it reaches 'at_rad', away from any stop: it keeps creeping at 'creep_rad_s' while the drive pushes, as a mechanism that binds mid-travel does.
    pub fn with_mid_jam(self, joint: usize, at_rad: f64, creep_rad_s: f64) -> Self {
        self.motor.0.lock().expect("plant").jam_at[joint] = Some((at_rad, creep_rad_s));
        self
    }

    /// The plant behind the drive, for a test that changes the mechanics (releases a jam, moves a stop) while it runs.
    pub fn plant(&self) -> std::sync::Arc<std::sync::Mutex<crate::sim::SimMotor<N>>> {
        self.motor.0.clone()
    }

    /// Makes the plant integrate on a virtual clock whose time `tick` reads from the bus (see `set_clock` on the plant).
    pub fn on_bus_clock(&mut self, now: Instant) {
        self.motor.0.lock().expect("plant poisoned").set_clock(now);
    }

    /// Sets the plant's virtual time, for a test that steps the drive itself instead of pacing it on the wall clock.
    pub fn set_time(&mut self, now: Instant) {
        self.manual_time = true;
        self.motor.0.lock().expect("plant poisoned").set_clock(now);
    }

    /// One tick, meant to run every millisecond: takes the host frames waiting on `bus`, applies each joint's tracking torque to the
    /// plant and sends every joint's feedback. An e-stop frame cuts the plant's torque for good.
    pub fn tick<B: FrameBus>(&mut self, bus: &mut B) -> Result<(), IoError> {
        if let Ok(mut p) = self.motor.0.lock() {
            if p.clock.is_some() && !self.manual_time {
                p.set_clock(bus.now());
            }
        }
        let (frames, commands) = self.side.on_tick(bus.now());
        for f in &frames {
            bus.send(f)?;
        }
        let now = bus.now();
        let elapsed = self
            .last_tick
            .replace(now)
            .map_or(Duration::ZERO, |t| now.saturating_duration_since(t));
        let mut heard = [false; N];
        for msg in commands {
            if let DriveMsg::Command(j, c) = msg {
                self.target[j] = c;
            }
        }
        while let Some(frame) = bus.recv(Duration::ZERO)? {
            if let Some((j, ms)) = self.side.watchdog(&frame).filter(|w| w.0 < N) {
                self.watchdog[j] = Duration::from_millis(u64::from(ms));
                heard[j] = true;
            }
            if let Some(reply) = self.side.respond(&frame) {
                bus.send(&reply)?;
            }
            match self.side.decode_host(&frame) {
                Some(DriveMsg::Command(j, c)) if j < N => {
                    self.target[j] = c;
                    heard[j] = true;
                    // Like a real drive, a command after a shutdown runs the motor again.
                    if let Ok(mut plant) = self.motor.0.lock() {
                        plant.estopped = false;
                    }
                }
                Some(DriveMsg::Estop(_)) => self.motor.emergency_stop()?,
                _ => {}
            }
        }
        for (j, heard) in heard.into_iter().enumerate() {
            self.quiet[j] = if heard {
                Duration::ZERO
            } else {
                self.quiet[j] + elapsed
            };
            // A drive whose protection time has run out cuts its output until the host commands it again.
            if !self.watchdog[j].is_zero() && self.quiet[j] >= self.watchdog[j] {
                self.target[j] = JointCommand::torque(0.0);
            }
        }
        // Placed after this tick's frames, so a homing that finishes in this tick moves the plant before the feedback a SYNC in the same tick asks for.
        for (j, rad) in self.side.placements().into_iter().filter(|p| p.0 < N) {
            self.motor.0.lock().expect("plant poisoned").place(j, rad);
        }
        let s = self.sensor.read()?;
        let mut torque = [0.0; N];
        for (j, c) in self.target.iter().enumerate() {
            torque[j] = tracking_torque(c, s.values[j], s.velocities[j]);
        }
        self.motor.write(&torque)?;
        let s = self.sensor.read()?;
        let due = self.side.feedback_due();
        let pinned = |j: usize| self.motor.0.lock().is_ok_and(|p| p.pinned(j));
        for (j, &applied) in torque.iter().enumerate() {
            let torque_nm = if pinned(j) && applied != 0.0 {
                applied.signum() * applied.abs().max(self.jam_nm[j])
            } else {
                applied
            };
            let fb = JointFeedback {
                position_rad: s.values[j],
                velocity_rad_s: s.velocities[j],
                torque_nm,
            };
            if due {
                if let Some(aux) = self.side.encode_aux(j, &fb) {
                    bus.send(&aux)?;
                }
                bus.send(&self.side.encode_feedback(j, &fb))?;
            }
        }
        Ok(())
    }
}
