//! The coordinated safe stop: once any joint trips, every joint's command becomes a ramp to zero velocity at that joint's own deceleration limit, then a hold, whatever its vendor or control mode.

use crate::can::ControlMode;

/// A joint is still when it moves slower than this (rad/s).
pub const STILL_RAD_S: f64 = 0.02;

/// Share of its decel limit a position-mode joint's reference ramps at (see step).
const POSITION_SHARE: f64 = 0.85;
/// Torque-mode stop: periods over which the target deceleration rises from zero to the limit, so the torque never steps.
const TORQUE_BUILD: f64 = 28.0;
/// Torque-mode stop: the share of the limit the torque aims for, leaving room for feedback quantization and drive lag.
const TORQUE_SHARE: f64 = 0.99;
const TORQUE_GAIN: f64 = 0.52;
/// Torque-mode stop: a fresh measurement that arrived this many periods later than the steps since the last one account for crossed a host stall, and no deceleration is read across it.
const STALL_PERIODS: f64 = 3.0;
/// A traced ramp prints this many steps from the stop.
const TRACE_STEPS: usize = 40;

/// 'torque' with its part along the motion ('along': the motion's sign) cut to 'holding', the along-motion torque the last estimate showed only holds the speed (friction), never more.
/// Used where the ramp cannot see the joint (after a host stall): the torque the drive held across the gap may have been speeding the joint up, and only the holding torque is known not to.
fn within_holding(torque: f64, along: f64, holding: f64) -> f64 {
    if torque * along > holding {
        along * holding
    } else {
        torque
    }
}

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
    /// Torque-mode joints: the torque commanded last period, the velocity of the last fresh measurement, and the periods since it.
    torque: [f64; N],
    previous_velocity: [f64; N],
    since: [f64; N],
    tick: usize,
    /// Per torque joint, the most the ramp may command either way: its braking limit, or the torque it was already commanding if that is larger.
    ceiling: [f64; N],
    /// Per torque joint, the along-motion torque the last estimate showed holds the speed against friction (zero until one is made).
    holding: [f64; N],
    traced: bool,
}

impl<const N: usize> Ramp<N> {
    /// Starts from the velocity each joint is being commanded (velocity mode) or measured at (the others), and from the position it is being commanded (position mode) or measured at (the others), so no reference jumps when the stop engages.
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
            position: std::array::from_fn(|j| match limits.modes[j] {
                ControlMode::Position => last_command[j],
                _ => measured_position[j],
            }),
            torque: *last_command,
            previous_velocity: *measured_velocity,
            since: [0.0; N],
            tick: 0,
            ceiling: std::array::from_fn(|j| {
                (limits.inertia_kg_m2[j] * limits.decel_rad_s2[j]).max(last_command[j].abs())
            }),
            holding: [0.0; N],
            traced: false,
        }
    }

    /// Prints one line per torque joint for the first steps from the stop (stderr), for a drill that has to show which branch a step took.
    pub fn traced(mut self, on: bool) -> Self {
        self.traced = on;
        self
    }

    /// One period of the ramp ('interval': when 'fresh', the control periods between the arrival of this measurement and of the last one, from the sensor's own clock, zero when unknown, so a stalled or stale reading is told by time and not by counting steps; 'fresh': the measured velocities are new since the last period, which a drive that reports slower than the loop only is on some periods): the command for every joint in its own mode, and whether all are at rest (reference at zero and measured speed below [STILL_RAD_S]); the joints in 'faulted' (bit i is joint i) report nothing to judge by and their own drive stops them, so they do not count.
    pub fn step(
        &mut self,
        limits: &Limits<N>,
        measured_velocity: &[f64; N],
        fresh: bool,
        interval: f64,
        faulted: u64,
    ) -> ([f64; N], bool) {
        let mut out = [0.0; N];
        let mut at_rest = true;
        for j in 0..N {
            // A position drive's own loop lags its reference, and catches up with a deceleration above the reference's own;
            // its reference therefore ramps at this share of the limit, measured on the sim drive at 0.87 of the limit.
            let share = if limits.modes[j] == ControlMode::Position {
                POSITION_SHARE
            } else {
                1.0
            };
            let drop = limits.decel_rad_s2[j] * share * limits.period_s;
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
                    // Damping alone can exceed the limit, so the torque follows the measured deceleration, read over the periods since the last fresh measurement.
                    let cap = limits.inertia_kg_m2[j] * limits.decel_rad_s2[j];
                    let along = if measured_velocity[j] < 0.0 {
                        -1.0
                    } else {
                        1.0
                    };
                    // A stale reading says nothing new: the torque holds, instead of braking blind and then over-reading the next step as one period's deceleration.
                    self.since[j] += 1.0;
                    if !fresh {
                        out[j] = self.torque[j];
                        self.note(j, fresh, 0.0, interval, false, measured_velocity[j], limits);
                        continue;
                    }
                    let periods = std::mem::take(&mut self.since[j]);
                    // A speed change across a host stall says nothing about the deceleration the torque makes: the drive held the old torque for the whole gap.
                    // So the estimate restarts from this reading; a joint that came to rest in the gap has nothing left to brake.
                    let stalled = interval > periods + STALL_PERIODS;
                    if stalled {
                        self.previous_velocity[j] = measured_velocity[j];
                        if measured_velocity[j].abs() < STILL_RAD_S {
                            self.torque[j] = 0.0;
                        }
                        out[j] = within_holding(self.torque[j], along, self.holding[j])
                            .clamp(-self.ceiling[j], self.ceiling[j]);
                        self.torque[j] = out[j];
                        self.note(
                            j,
                            fresh,
                            periods,
                            interval,
                            true,
                            measured_velocity[j],
                            limits,
                        );
                        continue;
                    }
                    let decel = (self.previous_velocity[j] - measured_velocity[j]) * along
                        / (periods * limits.period_s);
                    // The torque that holds the speed is the last torque less the acceleration it produced times J; braking J times the
                    // limit below that decelerates at the limit. The command moves a share of the way there each period, so feedback
                    // and drive lag do not overshoot it.
                    let inertia = limits.inertia_kg_m2[j];
                    // Never aim to shed more speed than the joint has left by the next reading, so it settles instead of crossing zero between readings.
                    let goal = (limits.decel_rad_s2[j]
                        * TORQUE_SHARE
                        * (self.tick as f64 / TORQUE_BUILD).min(1.0))
                    .min(measured_velocity[j].abs() / (periods * limits.period_s));
                    // The torque applied over the interval less what it accelerated: what holds the speed.
                    self.holding[j] = (self.torque[j] * along + inertia * decel).max(0.0);
                    let target = self.torque[j] + along * inertia * (decel - goal);
                    let torque = self.torque[j] + TORQUE_GAIN * (target - self.torque[j]);
                    // Braking (against the motion, or either way once the joint is still) never exceeds J times the limit, and nothing exceeds the ceiling.
                    let bound = if torque * measured_velocity[j] <= 0.0 {
                        cap
                    } else {
                        self.ceiling[j]
                    };
                    let torque = torque.clamp(-bound, bound);
                    self.torque[j] = torque;
                    self.previous_velocity[j] = measured_velocity[j];
                    self.note(
                        j,
                        fresh,
                        periods,
                        interval,
                        false,
                        measured_velocity[j],
                        limits,
                    );
                    torque
                }
            };
        }
        self.tick += 1;
        (out, at_rest)
    }

    /// One trace line for torque joint 'j' (see [Self::traced]).
    #[allow(clippy::too_many_arguments)]
    fn note(
        &self,
        j: usize,
        fresh: bool,
        periods: f64,
        interval: f64,
        stalled: bool,
        v: f64,
        limits: &Limits<N>,
    ) {
        if self.traced && self.tick < TRACE_STEPS {
            eprintln!(
                "RAMP joint={j} step={} fresh={fresh} periods={periods} interval={interval:.1} stalled={stalled} v={v:.4} torque={:.4} ({:.2} rad/s^2)",
                self.tick,
                self.torque[j],
                self.torque[j].abs() / limits.inertia_kg_m2[j]
            );
        }
    }
}
