//! The `Controller` trait plus a PD law and a per-joint mode wrapper: a statically dispatched seam, so a learned policy can replace PD without changing the loop or adding per-cycle overhead.

use crate::can::ControlMode;
use crate::safety::{Channel, SafetyConfig};
use crate::traits::Sample;

pub trait Controller<const N: usize> {
    /// Compute a command from the latest measurement and the target.
    fn step(
        &mut self,
        measured: &[f64; N],
        velocity: &[f64; N],
        target: &[f64; N],
        dt: f64,
    ) -> [f64; N];
    fn reset(&mut self) {}
}

/// Per-joint PD controller: u = kp * (target - x) - kd * v.
#[derive(Debug, Clone, Copy)]
pub struct PdController<const N: usize> {
    pub kp: [f64; N],
    pub kd: [f64; N],
}

impl<const N: usize> PdController<N> {
    pub fn uniform(kp: f64, kd: f64) -> Self {
        Self {
            kp: [kp; N],
            kd: [kd; N],
        }
    }
}

impl<const N: usize> Controller<N> for PdController<N> {
    fn step(
        &mut self,
        measured: &[f64; N],
        velocity: &[f64; N],
        target: &[f64; N],
        _dt: f64,
    ) -> [f64; N] {
        let mut out = [0.0; N];
        for i in 0..N {
            out[i] = self.kp[i] * (target[i] - measured[i]) - self.kd[i] * velocity[i];
        }
        out
    }
}

/// Runs each joint in its own control mode: torque joints take the inner controller's torque, speed and position joints pass the
/// setpoint (rad/s or rad) through for the drive to track, so one loop drives a mix of modes.
/// Default clamp of a velocity channel (rad/s) and of a position channel (rad, a little over one turn).
pub const MAX_SPEED_RAD_S: f64 = 20.0;
pub const MAX_POSITION_RAD: f64 = 6.3;

#[derive(Debug, Clone, Copy)]
pub struct ModeController<const N: usize, C> {
    inner: C,
    modes: [ControlMode; N],
}

impl<const N: usize, C> ModeController<N, C> {
    pub fn new(inner: C, modes: [ControlMode; N]) -> Self {
        Self { inner, modes }
    }

    pub fn modes(&self) -> &[ControlMode; N] {
        &self.modes
    }

    /// Default safety limits per channel in its mode's unit: the torque clamp of `safety`, a speed limit of 20 rad/s with 400 rad/s^2 of
    /// acceleration, or a position range of 6.3 rad with a speed limit of 10 rad/s, per cycle at `hz`. Pass them to `Watchdog::set_channels`.
    pub fn channels(&self, safety: &SafetyConfig, hz: f64) -> [Channel; N] {
        self.modes.map(|mode| match mode {
            ControlMode::Torque => Channel {
                max: safety.max_command,
                max_delta_per_cycle: safety.max_delta_per_cycle,
            },
            ControlMode::Velocity => Channel {
                max: MAX_SPEED_RAD_S,
                max_delta_per_cycle: 400.0 / hz,
            },
            ControlMode::Position => Channel {
                max: MAX_POSITION_RAD,
                max_delta_per_cycle: 10.0 / hz,
            },
        })
    }

    /// Where each channel starts: the measured speed or position of speed and position joints, zero torque otherwise. Pass it to
    /// `Watchdog::seed` so the slew limit does not ramp the first setpoint from zero.
    pub fn start(&self, sample: &Sample<N>) -> [f64; N] {
        let mut out = [0.0; N];
        for (i, mode) in self.modes.iter().enumerate() {
            out[i] = match mode {
                ControlMode::Torque => 0.0,
                ControlMode::Velocity => sample.velocities[i],
                ControlMode::Position => sample.values[i],
            };
        }
        out
    }
}

impl<const N: usize, C: Controller<N>> Controller<N> for ModeController<N, C> {
    fn step(
        &mut self,
        measured: &[f64; N],
        velocity: &[f64; N],
        target: &[f64; N],
        dt: f64,
    ) -> [f64; N] {
        let mut out = self.inner.step(measured, velocity, target, dt);
        for (o, (mode, t)) in out.iter_mut().zip(self.modes.iter().zip(target)) {
            if *mode != ControlMode::Torque {
                *o = *t;
            }
        }
        out
    }

    fn reset(&mut self) {
        self.inner.reset();
    }
}
