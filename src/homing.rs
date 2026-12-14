//! Sets a joint's zero by homing: take the current position, drive to the drive's index, or press on a hard stop with a low capped torque, all under a speed cap, a timeout and an overcurrent abort.

use std::time::Duration;

use crate::can::{ControlMode, JointCommand};

/// A joint turning slower than this is stalled (rad/s).
const STALL_SPEED: f64 = 0.02;
/// A joint stalled against a stop must show at least this share of the torque cap.
const STALL_TORQUE_SHARE: f64 = 0.8;
/// A measured torque above this multiple of the torque cap aborts the homing.
const OVERCURRENT_FACTOR: f64 = 1.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// The joint stays where it is and that position becomes zero.
    Current,
    /// The joint turns at the speed cap until the drive reports its encoder index.
    Index,
    /// The joint presses on a hard stop with the torque cap; the position where it stalls becomes zero.
    HardStop,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spec {
    pub method: Method,
    /// +1 or -1: the way the joint turns to find the index or the stop.
    pub direction: f64,
    /// The joint never commands more speed than this (rad/s), and a hard-stop approach cuts its torque above it.
    pub speed_rad_s: f64,
    /// The most torque a hard-stop approach commands (N m).
    pub torque_nm: f64,
    pub timeout: Duration,
    /// A hard-stop approach backs off this far from the stop (rad) and takes that position as home; 0 takes the stop itself.
    pub backoff_rad: f64,
    /// A hard-stop approach that has turned this far (rad) without finding a stop aborts.
    pub travel_rad: f64,
    /// How long a joint must stay stalled (and at the torque cap, where the drive reports it) before the stop counts.
    pub dwell: Duration,
}

/// What the drive reports each cycle of a homing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Reading {
    pub position_rad: f64,
    pub velocity_rad_s: f64,
    pub torque_nm: f64,
    /// The drive has seen its encoder index.
    pub index_found: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Abort {
    Timeout,
    Overcurrent,
    /// The joint turned its whole travel limit without meeting a stop.
    Travel,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Step {
    /// Send this command and call again next cycle.
    Command(JointCommand),
    /// Homed: `zero_rad` is the raw position that becomes the joint's zero. Stop commanding the joint.
    Done { zero_rad: f64 },
    /// Stop commanding the joint (zero torque) and report why.
    Abort(Abort),
}

pub struct Homer {
    spec: Spec,
    moved: bool,
    stalled_since: Option<Duration>,
    start: Option<f64>,
    /// Where the joint stalled, once it has: it is then backing off.
    stop_at: Option<f64>,
}

impl Homer {
    pub fn new(spec: Spec) -> Self {
        Self {
            spec,
            moved: false,
            stalled_since: None,
            start: None,
            stop_at: None,
        }
    }

    /// The next step given the `elapsed` time since homing began and what the drive reports.
    pub fn step(&mut self, elapsed: Duration, r: &Reading) -> Step {
        let s = &self.spec;
        if s.method == Method::Current {
            return Step::Done {
                zero_rad: r.position_rad,
            };
        }
        if r.torque_nm.abs() > OVERCURRENT_FACTOR * s.torque_nm {
            return Step::Abort(Abort::Overcurrent);
        }
        match s.method {
            Method::Current => unreachable!("returned above"),
            Method::Index if r.index_found => {
                return Step::Done {
                    zero_rad: r.position_rad,
                }
            }
            Method::HardStop => {
                let start = *self.start.get_or_insert(r.position_rad);
                let speed = r.velocity_rad_s.abs();
                // A drive that reports its current must show it at the limit; one that does not (NaN) is judged on speed alone.
                let at_limit =
                    r.torque_nm.is_nan() || r.torque_nm.abs() >= STALL_TORQUE_SHARE * s.torque_nm;
                if let Some(stop) = self.stop_at {
                    if (r.position_rad - stop).abs() >= s.backoff_rad {
                        return Step::Done {
                            zero_rad: r.position_rad,
                        };
                    }
                } else if (r.position_rad - start).abs() > s.travel_rad {
                    return Step::Abort(Abort::Travel);
                } else if speed > 2.0 * STALL_SPEED {
                    self.moved = true;
                    self.stalled_since = None;
                } else if self.moved && speed < STALL_SPEED && at_limit {
                    let since = *self.stalled_since.get_or_insert(elapsed);
                    if elapsed - since >= s.dwell {
                        if s.backoff_rad <= 0.0 {
                            return Step::Done {
                                zero_rad: r.position_rad,
                            };
                        }
                        self.stop_at = Some(r.position_rad);
                    }
                } else {
                    self.stalled_since = None;
                }
            }
            Method::Index => {}
        }
        if elapsed >= s.timeout {
            return Step::Abort(Abort::Timeout);
        }
        Step::Command(match s.method {
            Method::HardStop if r.velocity_rad_s.abs() > s.speed_rad_s => JointCommand::torque(0.0),
            Method::HardStop if self.stop_at.is_some() => {
                JointCommand::torque(-s.direction * s.torque_nm)
            }
            Method::HardStop => JointCommand::torque(s.direction * s.torque_nm),
            _ => JointCommand::setpoint(ControlMode::Velocity, s.direction * s.speed_rad_s),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.001;

    /// A joint (inertia 0.02, damping 0.05) with an optional hard stop and index mark, and a drive that tracks a speed with a P law, its current limit set to the 0.5 N m homing torque cap (a velocity-mode homing relies on that limit).
    struct Plant {
        position: f64,
        velocity: f64,
        stop: Option<f64>,
        index_at: Option<f64>,
        index_found: bool,
        torque: f64,
    }

    impl Plant {
        fn at(position: f64) -> Self {
            Self {
                position,
                velocity: 0.0,
                stop: None,
                index_at: None,
                index_found: false,
                torque: 0.0,
            }
        }

        fn reading(&self) -> Reading {
            Reading {
                position_rad: self.position,
                velocity_rad_s: self.velocity,
                torque_nm: self.torque,
                index_found: self.index_found,
            }
        }

        fn apply(&mut self, c: &JointCommand) {
            self.torque = match c.mode {
                ControlMode::Velocity => {
                    (20.0 * (c.velocity_rad_s - self.velocity)).clamp(-0.5, 0.5)
                }
                _ => c.torque_nm,
            };
            let before = self.position;
            self.velocity += (self.torque - 0.05 * self.velocity) / 0.02 * DT;
            self.position += self.velocity * DT;
            if let Some(wall) = self.stop.filter(|w| self.position >= *w) {
                self.position = wall;
                self.velocity = 0.0;
            }
            if self
                .index_at
                .is_some_and(|i| (before - i) * (self.position - i) <= 0.0)
            {
                self.index_found = true;
            }
        }
    }

    /// Runs `spec` on `plant` until it finishes, with the peak speed seen and the time taken.
    fn home(spec: Spec, plant: &mut Plant) -> (Step, f64, f64) {
        let mut homer = Homer::new(spec);
        let (mut peak, mut t) = (0.0f64, 0.0);
        loop {
            let step = homer.step(Duration::from_secs_f64(t), &plant.reading());
            match step {
                Step::Command(c) => plant.apply(&c),
                done => return (done, peak, t),
            }
            peak = peak.max(plant.velocity.abs());
            t += DT;
        }
    }

    fn spec(method: Method) -> Spec {
        Spec {
            method,
            direction: 1.0,
            speed_rad_s: 0.5,
            torque_nm: 0.5,
            timeout: Duration::from_secs(10),
            backoff_rad: 0.0,
            travel_rad: f64::INFINITY,
            dwell: Duration::from_millis(250),
        }
    }

    #[test]
    fn current_position_becomes_zero_without_moving() {
        let mut plant = Plant::at(0.7);
        let (step, peak, t) = home(spec(Method::Current), &mut plant);
        assert_eq!(step, Step::Done { zero_rad: 0.7 });
        assert_eq!((peak, t), (0.0, 0.0));
    }

    #[test]
    fn the_index_method_turns_at_the_speed_cap_until_the_drive_sees_the_index() {
        let mut plant = Plant {
            index_at: Some(1.2),
            ..Plant::at(0.0)
        };
        let (step, peak, _) = home(spec(Method::Index), &mut plant);
        let Step::Done { zero_rad } = step else {
            panic!("{step:?}")
        };
        assert!((zero_rad - 1.2).abs() < 0.01, "{zero_rad}");
        assert!(peak <= 0.5 * 1.05, "peak speed {peak}");
    }

    #[test]
    fn the_hard_stop_method_finds_the_stop_under_its_torque_and_speed_caps() {
        let mut plant = Plant {
            stop: Some(0.8),
            ..Plant::at(0.0)
        };
        let (step, peak, t) = home(spec(Method::HardStop), &mut plant);
        let Step::Done { zero_rad } = step else {
            panic!("{step:?}")
        };
        assert!((zero_rad - 0.8).abs() < 1e-9, "{zero_rad}");
        assert!(peak <= 0.5 * 1.1, "peak speed {peak}");
        assert!(t > 0.8 / 0.5 && t < 10.0, "{t}");
        assert!(plant.torque.abs() <= 0.5, "the torque never passed its cap");
    }

    #[test]
    fn the_other_direction_homes_against_a_stop_the_other_way() {
        let mut plant = Plant::at(0.0);
        plant.stop = None;
        let mut homer = Homer::new(Spec {
            direction: -1.0,
            ..spec(Method::HardStop)
        });
        let Step::Command(c) = homer.step(Duration::ZERO, &plant.reading()) else {
            panic!()
        };
        assert_eq!(c.torque_nm, -0.5);
        plant.apply(&c);
    }

    #[test]
    fn a_homing_that_finds_nothing_times_out() {
        for method in [Method::Index, Method::HardStop] {
            let mut plant = Plant::at(0.0);
            let (step, _, t) = home(
                Spec {
                    timeout: Duration::from_secs(2),
                    ..spec(method)
                },
                &mut plant,
            );
            assert_eq!(step, Step::Abort(Abort::Timeout), "{method:?}");
            assert!((1.999..2.01).contains(&t), "{t}");
        }
    }

    #[test]
    fn a_torque_over_one_and_a_half_times_the_cap_aborts_for_overcurrent() {
        for method in [Method::Index, Method::HardStop] {
            let mut homer = Homer::new(spec(method));
            let ok = Reading {
                torque_nm: 0.75,
                ..Reading::default()
            };
            let over = Reading {
                torque_nm: -0.76,
                ..Reading::default()
            };
            assert!(matches!(homer.step(Duration::ZERO, &ok), Step::Command(_)));
            assert_eq!(
                homer.step(Duration::ZERO, &over),
                Step::Abort(Abort::Overcurrent)
            );
        }
    }
}
