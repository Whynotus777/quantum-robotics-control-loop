//! The coordinated safe stop: once any joint trips, every joint's command becomes a ramp to zero velocity at that joint's own deceleration limit, then a hold, whatever its vendor or control mode.

use crate::can::ControlMode;

/// A joint is still when it moves slower than this (rad/s).
pub const STILL_RAD_S: f64 = 0.02;

/// Tracking stiffness of a torque-mode stop: the velocity error is closed in 10 ms, within the torque cap.
const TORQUE_TRACKING_HZ: f64 = 100.0;

/// Per joint: how hard it may decelerate, the mode its command is in and, for torque mode, its inertia.
#[derive(Debug, Clone, Copy)]
pub struct Limits<const N: usize> {
    pub decel_rad_s2: [f64; N],
    pub modes: [ControlMode; N],
    /// Inertia (kg m^2) a torque-mode joint turns a deceleration into a torque cap with: J times the limit.
    pub inertia_kg_m2: [f64; N],
    /// The control period (s) the ramp is stepped at.
    pub period_s: f64,
}

impl<const N: usize> Limits<N> {
    /// Rejects a limit, inertia or period that is not finite and above zero.
    pub fn check(&self) -> Result<(), String> {
        let all = self
            .decel_rad_s2
            .iter()
            .chain(&self.inertia_kg_m2)
            .chain([&self.period_s]);
        if all.into_iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(
                "decel limits, inertias and the period must be finite and above zero".into(),
            );
        }
        Ok(())
    }
}

/// The reference every joint follows to rest: a velocity falling at the joint's limit, and the position that velocity integrates to.
#[derive(Debug, Clone, Copy)]
pub struct Ramp<const N: usize> {
    velocity: [f64; N],
    position: [f64; N],
}

impl<const N: usize> Ramp<N> {
    /// Starts from the velocity each joint is being commanded (velocity mode) or measured at (the others), and its measured position.
    pub fn start(
        limits: &Limits<N>,
        last_command: &[f64; N],
        measured_velocity: &[f64; N],
        measured_position: &[f64; N],
    ) -> Self {
        Self {
            velocity: std::array::from_fn(|j| match limits.modes[j] {
                ControlMode::Velocity => last_command[j],
                _ => measured_velocity[j],
            }),
            position: *measured_position,
        }
    }

    /// One period of the ramp: the command for every joint in its own mode, and whether all are at rest (reference at zero and measured speed below [STILL_RAD_S]); the joints in 'faulted' (bit i is joint i) report nothing to judge by and their own drive stops them, so they do not count.
    pub fn step(
        &mut self,
        limits: &Limits<N>,
        measured_velocity: &[f64; N],
        faulted: u64,
    ) -> ([f64; N], bool) {
        let mut out = [0.0; N];
        let mut at_rest = true;
        for j in 0..N {
            let drop = limits.decel_rad_s2[j] * limits.period_s;
            let v = &mut self.velocity[j];
            *v = if v.abs() <= drop {
                0.0
            } else {
                *v - v.signum() * drop
            };
            self.position[j] += *v * limits.period_s;
            at_rest &=
                *v == 0.0 && ((faulted >> j) & 1 == 1 || measured_velocity[j].abs() < STILL_RAD_S);
            out[j] = match limits.modes[j] {
                ControlMode::Velocity => *v,
                ControlMode::Position => self.position[j],
                ControlMode::Torque => {
                    let cap = limits.inertia_kg_m2[j] * limits.decel_rad_s2[j];
                    (limits.inertia_kg_m2[j] * TORQUE_TRACKING_HZ * (*v - measured_velocity[j]))
                        .clamp(-cap, cap)
                }
            };
        }
        (out, at_rest)
    }
}
