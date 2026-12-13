//! Homes one joint over its bus inside a fixed-rate loop: reads the drive's feedback (including its measured torque, for the overcurrent abort), runs the homing state machine and sends the commands it asks for, on any clock.

use std::time::Duration;

use crate::can::{ControlMode, JointCommand};
use crate::clock::Clock;
use crate::homing::{Abort, Homer, Reading, Spec, Step};
use crate::traits::{MotorOutput, SensorInput};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Homed {
    /// `zero_rad` is the raw position that becomes the joint's zero.
    Done {
        zero_rad: f64,
    },
    Aborted(Abort),
    /// The sensor or motor failed; the joint was e-stopped.
    Io(&'static str),
}

/// The mode a command is sent in, and the value `write` takes for it.
fn split(c: &JointCommand) -> (ControlMode, f64) {
    match c.mode {
        ControlMode::Torque => (ControlMode::Torque, c.torque_nm),
        ControlMode::Velocity => (ControlMode::Velocity, c.velocity_rad_s),
        ControlMode::Position => (ControlMode::Position, c.position_rad),
    }
}

/// Runs `spec` on joint 0 at `hz` until it is done or aborted, then commands zero torque. `motor` must be able to change mode
/// (see `SetModes`). A drive that reports no torque gives NaN, which cannot trip the overcurrent abort.
pub fn home<K, S, M>(clock: &K, sensor: &mut S, motor: &mut M, spec: Spec, hz: f64) -> Homed
where
    K: Clock,
    S: SensorInput<1>,
    M: MotorOutput<1> + SetModes,
{
    let mut homer = Homer::new(spec);
    let period = Duration::from_secs_f64(1.0 / hz);
    let start = clock.now();
    let mut next = start;
    let mut mode = ControlMode::Torque;
    loop {
        clock.sleep_until(next, Duration::ZERO);
        next += period;
        let s = match sensor.read() {
            Ok(s) => s,
            Err(e) => {
                let _ = motor.emergency_stop();
                return Homed::Io(e.kind);
            }
        };
        let reading = Reading {
            position_rad: s.values[0],
            velocity_rad_s: s.velocities[0],
            torque_nm: s.torques[0],
            index_found: false,
        };
        let command = match homer.step(clock.now().saturating_duration_since(start), &reading) {
            Step::Command(c) => c,
            Step::Done { zero_rad } => {
                let _ = motor.write(&[0.0]);
                return Homed::Done { zero_rad };
            }
            Step::Abort(a) => {
                let _ = motor.write(&[0.0]);
                return Homed::Aborted(a);
            }
        };
        let (wanted, value) = split(&command);
        if wanted != mode {
            motor.set_modes([wanted]);
            mode = wanted;
        }
        if let Err(e) = motor.write(&[value]) {
            return Homed::Io(e.kind);
        }
    }
}

/// A motor whose command mode can change while running.
pub trait SetModes {
    fn set_modes(&mut self, modes: [ControlMode; 1]);
}

impl<B: crate::can::CommandBus, C: crate::can::JointCodec> SetModes
    for crate::can::CanMotor<B, C, 1>
{
    fn set_modes(&mut self, modes: [ControlMode; 1]) {
        self.modes = modes;
    }
}
