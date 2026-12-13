//! A vendor-general multi-joint trajectory follower: time-parameterized waypoints become rest-to-rest quintic segments that all joints share, so every joint arrives together, are checked against each joint's position, velocity, acceleration and jerk limits before any motion, and are then followed in each joint's own control mode (position, velocity or torque) while the tracking error is logged and a breach trips the coordinated safe stop.

use std::sync::Arc;
use std::time::Instant;

use crate::can::ControlMode;
use crate::events_tap::Shared;
use crate::traits::Sample;

/// Peak of a rest-to-rest quintic over its distance d and duration T: velocity 15/8 d/T, acceleration 10/sqrt(3) d/T^2, jerk 60 d/T^3.
const VELOCITY_PEAK: f64 = 15.0 / 8.0;
const ACCELERATION_PEAK: f64 = 5.773_502_691_896_258;
const JERK_PEAK: f64 = 60.0;

/// Where every joint must be at `t_s` seconds after the start; each waypoint is reached at rest.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Waypoint<const N: usize> {
    pub t_s: f64,
    pub position: [f64; N],
}

/// One joint's limits: a position range (rad) and the largest speed, acceleration and jerk its plan may ask for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointLimits {
    pub min_rad: f64,
    pub max_rad: f64,
    pub velocity_rad_s: f64,
    pub accel_rad_s2: f64,
    pub jerk_rad_s3: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    Position,
    Velocity,
    Acceleration,
    Jerk,
}

/// Why a plan was refused; nothing has moved when this is returned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PlanError {
    /// No waypoints.
    Empty,
    /// A time or position is not finite, or a waypoint is not later than the one before (the first must be after 0).
    NotIncreasing { waypoint: usize },
    /// The joint starts outside its own position range.
    Start { joint: usize },
    /// `quantity` of `joint` peaks at `peak` on the way to waypoint `waypoint` (its position there, for Position), past `limit`.
    Exceeds {
        joint: usize,
        waypoint: usize,
        quantity: Quantity,
        peak: f64,
        limit: f64,
    },
}

#[derive(Debug, Clone, Copy)]
struct Segment<const N: usize> {
    t0: f64,
    t1: f64,
    from: [f64; N],
    delta: [f64; N],
}

/// A feasible plan: sampling it never allocates.
#[derive(Debug, Clone)]
pub struct Plan<const N: usize> {
    segments: Vec<Segment<N>>,
}

/// The reference at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reference<const N: usize> {
    pub position: [f64; N],
    pub velocity: [f64; N],
    pub accel: [f64; N],
}

impl<const N: usize> Plan<N> {
    /// Checks every segment's exact peaks (closed form, no sampling) against `limits` and builds the plan from `start`, where the joints rest at time 0.
    pub fn new(
        limits: &[JointLimits; N],
        start: [f64; N],
        waypoints: &[Waypoint<N>],
    ) -> Result<Self, PlanError> {
        if waypoints.is_empty() {
            return Err(PlanError::Empty);
        }
        if let Some(joint) =
            (0..N).find(|&j| !(limits[j].min_rad..=limits[j].max_rad).contains(&start[j]))
        {
            return Err(PlanError::Start { joint });
        }
        let mut segments = Vec::with_capacity(waypoints.len());
        let (mut t0, mut from) = (0.0, start);
        for (i, w) in waypoints.iter().enumerate() {
            let t = w.t_s - t0;
            if !(t > 0.0 && t.is_finite()) || w.position.iter().any(|p| !p.is_finite()) {
                return Err(PlanError::NotIncreasing { waypoint: i });
            }
            for j in 0..N {
                let l = &limits[j];
                let d = (w.position[j] - from[j]).abs();
                let checks = [
                    (Quantity::Velocity, VELOCITY_PEAK * d / t, l.velocity_rad_s),
                    (
                        Quantity::Acceleration,
                        ACCELERATION_PEAK * d / (t * t),
                        l.accel_rad_s2,
                    ),
                    (Quantity::Jerk, JERK_PEAK * d / (t * t * t), l.jerk_rad_s3),
                ];
                if !(l.min_rad..=l.max_rad).contains(&w.position[j]) {
                    return Err(PlanError::Exceeds {
                        joint: j,
                        waypoint: i,
                        quantity: Quantity::Position,
                        peak: w.position[j],
                        limit: if w.position[j] < l.min_rad {
                            l.min_rad
                        } else {
                            l.max_rad
                        },
                    });
                }
                if let Some(&(quantity, peak, limit)) = checks.iter().find(|c| c.1 > c.2) {
                    return Err(PlanError::Exceeds {
                        joint: j,
                        waypoint: i,
                        quantity,
                        peak,
                        limit,
                    });
                }
            }
            segments.push(Segment {
                t0,
                t1: w.t_s,
                from,
                delta: std::array::from_fn(|j| w.position[j] - from[j]),
            });
            (t0, from) = (w.t_s, w.position);
        }
        Ok(Self { segments })
    }

    pub fn duration_s(&self) -> f64 {
        self.segments.last().map_or(0.0, |s| s.t1)
    }

    /// The reference at `t` seconds; `cursor` remembers the segment so each call is O(1) and allocation-free.
    pub fn sample(&self, t: f64, cursor: &mut usize) -> Reference<N> {
        while *cursor + 1 < self.segments.len() && t >= self.segments[*cursor].t1 {
            *cursor += 1;
        }
        let s = &self.segments[*cursor];
        if t >= s.t1 {
            return Reference {
                position: std::array::from_fn(|j| s.from[j] + s.delta[j]),
                velocity: [0.0; N],
                accel: [0.0; N],
            };
        }
        let d = s.t1 - s.t0;
        let u = ((t - s.t0) / d).clamp(0.0, 1.0);
        let pos = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        let vel = u * u * (30.0 + u * (-60.0 + 30.0 * u)) / d;
        let acc = u * (60.0 + u * (-180.0 + 120.0 * u)) / (d * d);
        Reference {
            position: std::array::from_fn(|j| s.from[j] + s.delta[j] * pos),
            velocity: std::array::from_fn(|j| s.delta[j] * vel),
            accel: std::array::from_fn(|j| s.delta[j] * acc),
        }
    }
}

/// How one joint is driven and when it is declared off its plan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    /// Correction per rad of tracking error: rad/s per rad in a velocity joint, N m per rad in a torque joint (unused in position mode, where the drive closes the loop).
    pub kp: f64,
    /// N m s per rad of velocity error (torque joints).
    pub kd: f64,
    /// Feed-forward inertia (kg m^2) of a torque joint.
    pub inertia_kg_m2: f64,
    /// Tracking error (rad) past which the coordinated safe stop is tripped.
    pub breach_rad: f64,
}

/// Follows a [Plan] on `N` joints of any mix of vendors: it only reads a [Sample] and returns the command vector each joint's mode expects, so the same call drives ODrive, RMD and CiA 402 drives.
pub struct Follower<const N: usize> {
    plan: Plan<N>,
    modes: [ControlMode; N],
    tuning: [Tuning; N],
    shared: Arc<Shared<N>>,
    log_every: u64,
    cursor: usize,
    started: Option<Instant>,
    tick: u64,
    breached: u64,
}

impl<const N: usize> Follower<N> {
    /// `log_every`: one tracking record per joint every that many steps.
    pub fn new(
        plan: Plan<N>,
        modes: [ControlMode; N],
        tuning: [Tuning; N],
        shared: Arc<Shared<N>>,
        log_every: u64,
    ) -> Self {
        Self {
            plan,
            modes,
            tuning,
            shared,
            log_every: log_every.max(1),
            cursor: 0,
            started: None,
            tick: 0,
            breached: 0,
        }
    }

    /// True once the last waypoint's time has passed.
    pub fn finished(&self, s: &Sample<N>) -> bool {
        self.started.is_some_and(|t0| {
            s.captured_at.saturating_duration_since(t0).as_secs_f64() >= self.plan.duration_s()
        })
    }

    /// The command for the next cycle. The first sample sets time zero; each joint's error against the reference is logged, and a joint past its breach limit trips the safe stop (once).
    pub fn step(&mut self, s: &Sample<N>) -> [f64; N] {
        let t0 = *self.started.get_or_insert(s.captured_at);
        let t = s.captured_at.saturating_duration_since(t0).as_secs_f64();
        let r = self.plan.sample(t, &mut self.cursor);
        let log = matches!(self.tick % self.log_every, 0);
        // Once any trigger has stopped the loop the reference runs on without the joints, which is no new breach.
        let stopped = self.shared.tripped().is_some();
        self.tick += 1;
        let mut out = [0.0; N];
        for (j, o) in out.iter_mut().enumerate() {
            let (k, error) = (self.tuning[j], r.position[j] - s.values[j]);
            *o = match self.modes[j] {
                ControlMode::Position => r.position[j],
                ControlMode::Velocity => r.velocity[j] + k.kp * error,
                ControlMode::Torque => {
                    k.inertia_kg_m2 * r.accel[j]
                        + k.kp * error
                        + k.kd * (r.velocity[j] - s.velocities[j])
                }
            };
            let breach = !stopped && error.abs() > k.breach_rad && self.breached & (1 << j) == 0;
            if breach {
                self.breached |= 1 << j;
            }
            if log || breach {
                self.shared.tracking(j, s, error, breach);
            }
        }
        out
    }
}
