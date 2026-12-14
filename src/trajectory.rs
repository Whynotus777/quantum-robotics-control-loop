//! A vendor-general multi-joint trajectory follower: time-parameterized waypoints become quintic segments shared by all joints (stopping at each waypoint, or passing through it at a blended velocity with zero acceleration), so every joint arrives together; each segment's exact position, velocity, acceleration and jerk peaks are checked against the joint's limits before any motion, and the plan is then followed in each joint's own control mode while the tracking error is logged and a breach trips the coordinated safe stop. A move to joint targets is planned as one synchronised trapezoidal or jerk-limited S-curve velocity profile ([Plan::trapezoid]).

use std::sync::Arc;
use std::time::Instant;

use crate::can::ControlMode;
use crate::events_tap::Shared;
use crate::traits::Sample;

/// Where every joint must be at `t_s` seconds after the start.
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
    /// A trapezoid move whose targets equal the start on every joint.
    NoMotion,
    /// A time or position is not finite, or a waypoint is not later than the one before (the first must be after 0).
    NotIncreasing { waypoint: usize },
    /// The joint starts outside its own position range.
    Start { joint: usize },
    /// `quantity` of `joint` peaks at `peak` on the way to waypoint `waypoint` (the extreme position, for Position), past `limit`.
    Exceeds {
        joint: usize,
        waypoint: usize,
        quantity: Quantity,
        peak: f64,
        limit: f64,
    },
}

/// One segment: for each joint the position polynomial c[0] + c[1] u + ... + c[5] u^5 in u = (t - t0) / (t1 - t0).
#[derive(Debug, Clone, Copy)]
struct Segment<const N: usize> {
    t0: f64,
    t1: f64,
    c: [[f64; 6]; N],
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

fn horner(c: &[f64], x: f64) -> f64 {
    c.iter().rev().fold(0.0, |acc, k| acc * x + k)
}

fn derivative(c: &[f64]) -> Vec<f64> {
    c.iter()
        .enumerate()
        .skip(1)
        .map(|(k, v)| k as f64 * v)
        .collect()
}

/// Every root of `c` in [0, 1]: between the roots of its derivative the polynomial is monotone, so each interval holds at most one, found by bisection.
fn roots(c: &[f64]) -> Vec<f64> {
    match c.len() {
        0 | 1 => Vec::new(),
        2 => Some(-c[0] / c[1])
            .filter(|x| (0.0..=1.0).contains(x))
            .into_iter()
            .collect(),
        _ => {
            let mut points = vec![0.0];
            points.extend(roots(&derivative(c)));
            points.push(1.0);
            let mut found = Vec::new();
            for w in points.windows(2) {
                let (mut lo, mut hi) = (w[0], w[1]);
                let (flo, fhi) = (horner(c, lo), horner(c, hi));
                if flo == 0.0 {
                    found.push(lo);
                } else if flo * fhi < 0.0 {
                    for _ in 0..64 {
                        let mid = 0.5 * (lo + hi);
                        if horner(c, mid) * flo > 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    found.push(0.5 * (lo + hi));
                }
            }
            found
        }
    }
}

/// The smallest and largest value of `c` on [0, 1]: at the ends or where the derivative vanishes.
fn extremes(c: &[f64]) -> (f64, f64) {
    let mut at = vec![0.0, 1.0];
    at.extend(roots(&derivative(c)));
    at.iter()
        .map(|&x| horner(c, x))
        .fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)))
}

/// The quintic through (p0, v0, 0 acceleration) and (p1, v1, 0 acceleration) over u in [0, 1]; the velocities are per unit of u.
fn hermite(p0: f64, v0: f64, p1: f64, v1: f64) -> [f64; 6] {
    let d = p1 - p0;
    [
        p0,
        v0,
        0.0,
        10.0 * d - 6.0 * v0 - 4.0 * v1,
        -15.0 * d + 8.0 * v0 + 7.0 * v1,
        6.0 * d - 3.0 * v0 - 3.0 * v1,
    ]
}

impl<const N: usize> Plan<N> {
    /// A plan that comes to rest at every waypoint.
    pub fn new(
        limits: &[JointLimits; N],
        start: [f64; N],
        waypoints: &[Waypoint<N>],
    ) -> Result<Self, PlanError> {
        Self::build(limits, start, waypoints, false)
    }

    /// A plan that passes through each interior waypoint without stopping: a joint's velocity there is the mean slope of its two neighbouring legs (zero where it turns round), its acceleration zero, so position, velocity and acceleration are continuous; it starts and ends at rest. Nothing is slowed to fit: a blend that breaks a limit is refused like any other plan.
    pub fn through(
        limits: &[JointLimits; N],
        start: [f64; N],
        waypoints: &[Waypoint<N>],
    ) -> Result<Self, PlanError> {
        Self::build(limits, start, waypoints, true)
    }

    /// Checks every segment's exact peaks (the roots of its derivative polynomials, no sampling) against `limits` before building the plan from `start`, where the joints rest at time 0.
    fn build(
        limits: &[JointLimits; N],
        start: [f64; N],
        waypoints: &[Waypoint<N>],
        through: bool,
    ) -> Result<Self, PlanError> {
        if waypoints.is_empty() {
            return Err(PlanError::Empty);
        }
        if let Some(joint) =
            (0..N).find(|&j| !(limits[j].min_rad..=limits[j].max_rad).contains(&start[j]))
        {
            return Err(PlanError::Start { joint });
        }
        let mut times = vec![0.0];
        let mut points = vec![start];
        for (i, w) in waypoints.iter().enumerate() {
            let t = w.t_s - times[i];
            if !(t > 0.0 && t.is_finite()) || w.position.iter().any(|p| !p.is_finite()) {
                return Err(PlanError::NotIncreasing { waypoint: i });
            }
            times.push(w.t_s);
            points.push(w.position);
        }
        // Velocity (rad/s) of every joint at every point; the first and last are at rest.
        let velocity = |k: usize, j: usize| -> f64 {
            if !through || k == 0 || k + 1 == points.len() {
                return 0.0;
            }
            let (before, after) = (
                points[k][j] - points[k - 1][j],
                points[k + 1][j] - points[k][j],
            );
            if before * after > 0.0 {
                (points[k + 1][j] - points[k - 1][j]) / (times[k + 1] - times[k - 1])
            } else {
                0.0
            }
        };
        let mut segments = Vec::with_capacity(waypoints.len());
        for k in 0..waypoints.len() {
            let d = times[k + 1] - times[k];
            let mut c = [[0.0; 6]; N];
            for (j, cj) in c.iter_mut().enumerate() {
                *cj = hermite(
                    points[k][j],
                    velocity(k, j) * d,
                    points[k + 1][j],
                    velocity(k + 1, j) * d,
                );
                let l = &limits[j];
                let p1 = derivative(cj);
                let p2 = derivative(&p1);
                let p3 = derivative(&p2);
                let peak = |poly: &[f64], scale: f64| {
                    let (lo, hi) = extremes(poly);
                    lo.abs().max(hi.abs()) / scale
                };
                let (lo, hi) = extremes(cj);
                let exceeds = |quantity, peak, limit| PlanError::Exceeds {
                    joint: j,
                    waypoint: k,
                    quantity,
                    peak,
                    limit,
                };
                if lo < l.min_rad {
                    return Err(exceeds(Quantity::Position, lo, l.min_rad));
                }
                if hi > l.max_rad {
                    return Err(exceeds(Quantity::Position, hi, l.max_rad));
                }
                for (quantity, got, limit) in [
                    (Quantity::Velocity, peak(&p1, d), l.velocity_rad_s),
                    (Quantity::Acceleration, peak(&p2, d * d), l.accel_rad_s2),
                    (Quantity::Jerk, peak(&p3, d * d * d), l.jerk_rad_s3),
                ] {
                    if got > limit {
                        return Err(exceeds(quantity, got, limit));
                    }
                }
            }
            segments.push(Segment {
                t0: times[k],
                t1: times[k + 1],
                c,
            });
        }
        Ok(Self { segments })
    }

    /// One move from 'start' to 'target' as a velocity profile every joint shares in time, so they leave and arrive together at the shortest duration the tightest joint's limits allow: a trapezoid (constant acceleration ramps) when no jerk limit is set, or an S-curve (acceleration itself ramped, so a drive that rejects steps in acceleration is not asked for one) when any moving joint sets 'jerk_rad_s3' above zero. A jerk limit of zero or infinity means unset. Refused before anything moves when a start or target is outside a joint's position range, a moving joint has no positive finite speed or acceleration limit, or no joint moves.
    pub fn trapezoid(
        limits: &[JointLimits; N],
        start: [f64; N],
        target: [f64; N],
    ) -> Result<Self, PlanError> {
        let exceeds = |joint, quantity, peak, limit| PlanError::Exceeds {
            joint,
            waypoint: 0,
            quantity,
            peak,
            limit,
        };
        let dist: [f64; N] = std::array::from_fn(|j| target[j] - start[j]);
        for (j, l) in limits.iter().enumerate() {
            if !start[j].is_finite() || !(l.min_rad..=l.max_rad).contains(&start[j]) {
                return Err(PlanError::Start { joint: j });
            }
            if !target[j].is_finite() || !(l.min_rad..=l.max_rad).contains(&target[j]) {
                return Err(exceeds(
                    j,
                    Quantity::Position,
                    target[j],
                    if target[j] < l.min_rad {
                        l.min_rad
                    } else {
                        l.max_rad
                    },
                ));
            }
        }
        let moving: Vec<usize> = (0..N).filter(|&j| dist[j] != 0.0).collect();
        if moving.is_empty() {
            return Err(PlanError::NoMotion);
        }
        // Every joint follows the same unit-distance shape scaled by its distance d, so its peaks are d times the shape's: the shape's speed, acceleration and jerk are capped by the tightest limit per unit of distance.
        let (mut vmax, mut amax, mut jmax) = (f64::INFINITY, f64::INFINITY, f64::INFINITY);
        for &j in &moving {
            let (l, d) = (&limits[j], dist[j].abs());
            for (quantity, limit) in [
                (Quantity::Velocity, l.velocity_rad_s),
                (Quantity::Acceleration, l.accel_rad_s2),
            ] {
                if !(limit > 0.0 && limit.is_finite()) {
                    return Err(exceeds(j, quantity, f64::INFINITY, limit));
                }
            }
            vmax = vmax.min(l.velocity_rad_s / d);
            amax = amax.min(l.accel_rad_s2 / d);
            if l.jerk_rad_s3 > 0.0 && l.jerk_rad_s3.is_finite() {
                jmax = jmax.min(l.jerk_rad_s3 / d);
            }
        }
        // The shortest ramp to speed v: jerk up and down (tj each, no flat part) when v is reached before the acceleration cap, else with a flat part ta. Two ramps cover v (2 tj + ta) of the unit distance.
        let ramp = |v: f64| {
            if v * jmax <= amax * amax {
                ((v / jmax).sqrt(), 0.0)
            } else {
                (amax / jmax, v / amax - amax / jmax)
            }
        };
        let covered = |v: f64| v * (2.0 * ramp(v).0 + ramp(v).1);
        // Cruise at the speed cap if the distance allows it, else the highest speed whose two ramps use the whole distance (no cruise).
        let (v, cruise) = if covered(vmax) <= 1.0 {
            (vmax, (1.0 - covered(vmax)) / vmax)
        } else {
            let triangle = (jmax / 4.0).cbrt();
            let v = if triangle * jmax <= amax * amax {
                triangle
            } else {
                0.5 * amax * ((amax / jmax).powi(2) + 4.0 / amax).sqrt() - 0.5 * amax * amax / jmax
            };
            (v, 0.0)
        };
        let (tj, ta) = ramp(v);
        let peak_accel = v / (tj + ta);
        let jerk = if tj > 1e-12 { peak_accel / tj } else { 0.0 };
        for &j in &moving {
            let d = dist[j].abs();
            for (quantity, peak, limit) in [
                (Quantity::Velocity, v * d, limits[j].velocity_rad_s),
                (
                    Quantity::Acceleration,
                    peak_accel * d,
                    limits[j].accel_rad_s2,
                ),
                (Quantity::Jerk, jerk * d, limits[j].jerk_rad_s3),
            ] {
                // Rounding only: the shape was derived from the limits. A jerk limit that is not set (zero or infinite) is not checked.
                let set = quantity != Quantity::Jerk || (limit > 0.0 && limit.is_finite());
                if set && peak > limit * (1.0 + 1e-9) {
                    return Err(exceeds(j, quantity, peak, limit));
                }
            }
        }
        // Seven phases (jerk up, hold, jerk down, cruise, jerk down, hold, jerk up) as (length, acceleration at its start, jerk); each is a cubic in the segment's own time, scaled by every joint's distance.
        let phases = [
            (tj, 0.0, jerk),
            (ta, peak_accel, 0.0),
            (tj, peak_accel, -jerk),
            (cruise, 0.0, 0.0),
            (tj, 0.0, -jerk),
            (ta, -peak_accel, 0.0),
            (tj, -peak_accel, jerk),
        ];
        let mut segments = Vec::with_capacity(phases.len());
        let (mut t, mut p, mut speed) = (0.0, 0.0, 0.0);
        for (len, a0, jk) in phases {
            if len <= 1e-12 {
                continue;
            }
            let c = std::array::from_fn(|j| {
                [
                    start[j] + dist[j] * p,
                    dist[j] * speed * len,
                    dist[j] * a0 * len * len / 2.0,
                    dist[j] * jk * len * len * len / 6.0,
                    0.0,
                    0.0,
                ]
            });
            segments.push(Segment {
                t0: t,
                t1: t + len,
                c,
            });
            t += len;
            p += speed * len + a0 * len * len / 2.0 + jk * len * len * len / 6.0;
            speed += a0 * len + jk * len * len / 2.0;
        }
        Ok(Self { segments })
    }

    pub fn duration_s(&self) -> f64 {
        self.segments.last().map_or(0.0, |s| s.t1)
    }

    /// The reference at `t` seconds (held at the end after the last waypoint); `cursor` remembers the segment so each call is O(1) and allocation-free.
    pub fn sample(&self, t: f64, cursor: &mut usize) -> Reference<N> {
        while *cursor + 1 < self.segments.len() && t >= self.segments[*cursor].t1 {
            *cursor += 1;
        }
        let s = &self.segments[*cursor];
        let d = s.t1 - s.t0;
        let u = ((t - s.t0) / d).clamp(0.0, 1.0);
        let at = |j: usize| {
            let c = &s.c[j];
            // Horner on the polynomial and its first two derivatives, written out so nothing is allocated.
            let p = c[0] + u * (c[1] + u * (c[2] + u * (c[3] + u * (c[4] + u * c[5]))));
            let v = c[1] + u * (2.0 * c[2] + u * (3.0 * c[3] + u * (4.0 * c[4] + u * 5.0 * c[5])));
            let a = 2.0 * c[2] + u * (6.0 * c[3] + u * (12.0 * c[4] + u * 20.0 * c[5]));
            (p, v / d, a / (d * d))
        };
        // After the last waypoint the reference is at rest: a plan that ends mid-ramp (a trapezoid) must not keep asking for its last acceleration.
        let done = t >= s.t1 && *cursor + 1 == self.segments.len();
        Reference {
            position: std::array::from_fn(|j| at(j).0),
            velocity: std::array::from_fn(|j| if done { 0.0 } else { at(j).1 }),
            accel: std::array::from_fn(|j| if done { 0.0 } else { at(j).2 }),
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
