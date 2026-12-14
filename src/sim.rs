//! Simulated damped-mass joints with a sensor and injectable faults and disturbances, so the loop and safety logic are tested end-to-end without hardware.

use std::time::Instant;

use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// Simulated motor driver + plant. Each joint is a damped mass:
/// `J * a = u + d - b * v`, integrated with the wall-clock time since the last write.
#[derive(Debug, Clone)]
pub struct SimMotor<const N: usize> {
    position: [f64; N],
    velocity: [f64; N],
    last_command: [f64; N],
    last_update: Instant,
    /// Virtual time set from outside; the wall clock when None.
    pub(crate) clock: Option<Instant>,
    /// A virtual clock the plant reads instead of `clock`, shared with the loop's clock.
    followed: Option<std::sync::Arc<std::sync::Mutex<Instant>>>,
    inertia: f64,
    damping: f64,
    sequence: u64,
    pub writes: u64,
    pub estopped: bool,
    /// Inject a write failure (for tests).
    pub fail_writes: bool,
    /// External torque per joint (e.g. gravity or a push), applied even after an e-stop.
    pub disturbance: [f64; N],
    /// Mechanical hard stops per joint, (lower, upper) rad: the position cannot leave this range.
    pub stops: [(f64, f64); N],
    /// Mid-travel jam per joint: (position where it seizes, rad; creep speed it keeps, rad/s). None for a free joint.
    pub jam_at: [Option<(f64, f64)>; N],
    /// A hard stop above which a joint cannot turn: it stops dead against it and can only leave backwards.
    wall: [Option<f64>; N],
    /// From this angle on (rad) a joint has Coulomb friction of this much torque (N m): it holds still under less, and loses that much when turning.
    friction: [Option<(f64, f64)>; N],
    jammed: [bool; N],
}

impl<const N: usize> SimMotor<N> {
    pub fn new(inertia: f64, damping: f64) -> Self {
        Self {
            position: [0.0; N],
            velocity: [0.0; N],
            last_command: [0.0; N],
            last_update: Instant::now(),
            clock: None,
            followed: None,
            inertia,
            damping,
            sequence: 0,
            writes: 0,
            estopped: false,
            fail_writes: false,
            disturbance: [0.0; N],
            stops: [(f64::NEG_INFINITY, f64::INFINITY); N],
            jam_at: [None; N],
            wall: [None; N],
            friction: [None; N],
            jammed: [false; N],
        }
    }

    /// Makes the plant integrate on `now` (virtual time) from here on; call before the first step.
    pub fn set_clock(&mut self, now: Instant) {
        if self.clock.is_none() {
            self.last_update = now;
        }
        self.clock = Some(now);
    }

    /// Makes the plant integrate on the shared time of a virtual clock (see `clock::VirtualClock`).
    pub fn follow_clock(&mut self, clock: std::sync::Arc<std::sync::Mutex<Instant>>) {
        self.last_update = *clock.lock().expect("clock poisoned");
        self.followed = Some(clock);
    }

    fn now(&self) -> Instant {
        match &self.followed {
            Some(c) => *c.lock().expect("clock poisoned"),
            None => self.clock.unwrap_or_else(Instant::now),
        }
    }

    fn integrate(&mut self, now: Instant) {
        let dt = now
            .saturating_duration_since(self.last_update)
            .as_secs_f64();
        self.last_update = now;
        // Sub-step to keep the simple Euler integration stable.
        let steps = ((dt / 0.0005).ceil() as usize).max(1);
        let h = dt / steps as f64;
        for _ in 0..steps {
            for i in 0..N {
                let mut u = if self.estopped {
                    0.0
                } else {
                    self.last_command[i]
                };
                if let Some((_, f)) = self.friction[i].filter(|(from, _)| self.position[i] >= *from)
                {
                    let net = u + self.disturbance[i];
                    if self.velocity[i].abs() < 1e-3 && net.abs() <= f {
                        self.velocity[i] = 0.0;
                        continue;
                    }
                    let turning = if self.velocity[i].abs() < 1e-3 {
                        net
                    } else {
                        self.velocity[i]
                    };
                    u -= f * turning.signum();
                }
                let a = (u + self.disturbance[i] - self.damping * self.velocity[i]) / self.inertia;
                self.velocity[i] += a * h;
                self.position[i] += self.velocity[i] * h;
                if let Some(w) = self.wall[i].filter(|w| self.position[i] >= *w) {
                    self.position[i] = w;
                    self.velocity[i] = self.velocity[i].min(0.0);
                }
                if let Some((at, creep)) = self.jam_at[i] {
                    self.jammed[i] |= self.position[i].abs() >= at.abs();
                    if self.jammed[i] {
                        self.velocity[i] = self.velocity[i].clamp(-creep, creep);
                    }
                }
                let (lower, upper) = self.stops[i];
                if self.position[i] < lower {
                    self.position[i] = lower;
                    self.velocity[i] = self.velocity[i].max(0.0);
                } else if self.position[i] > upper {
                    self.position[i] = upper;
                    self.velocity[i] = self.velocity[i].min(0.0);
                }
            }
        }
    }

    /// Whether joint `joint` rests against one of its stops.
    pub fn pinned(&self, joint: usize) -> bool {
        let (lower, upper) = self.stops[joint];
        self.position[joint] <= lower || self.position[joint] >= upper
    }

    pub fn inertia(&self) -> f64 {
        self.inertia
    }

    pub fn damping(&self) -> f64 {
        self.damping
    }

    /// The true speeds now: the plant is integrated up to the present first, since it only moves when something reads or writes it.
    pub fn velocity(&mut self) -> [f64; N] {
        self.integrate(self.now());
        self.velocity
    }

    /// Coulomb friction of 'nm' for joint 'joint' from 'from_rad' on.
    pub fn set_friction(&mut self, joint: usize, from_rad: f64, nm: f64) {
        self.friction[joint] = Some((from_rad, nm));
    }

    /// A hard stop at 'rad' for joint 'joint'.
    pub fn set_wall(&mut self, joint: usize, rad: f64) {
        self.wall[joint] = Some(rad);
    }

    /// Puts joint 'joint' at 'rad' at rest, as an axis that has swept to its index pulse.
    pub fn place(&mut self, joint: usize, rad: f64) {
        self.integrate(self.now());
        self.position[joint] = rad;
        self.velocity[joint] = 0.0;
    }

    pub fn position(&self) -> [f64; N] {
        self.position
    }
}

impl<const N: usize> MotorOutput<N> for SimMotor<N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        if self.fail_writes {
            return Err(IoError {
                kind: "simulated write failure",
            });
        }
        self.integrate(self.now());
        self.last_command = *command;
        self.writes += 1;
        Ok(())
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.estopped = true;
        self.last_command = [0.0; N];
        Ok(())
    }
}

/// Simulated sensor (encoder + velocity) reading a shared plant.
/// `SimSensor::read` advances the plant to "now" and returns its state.
#[derive(Debug)]
pub struct SimSensor<const N: usize> {
    plant: std::sync::Arc<std::sync::Mutex<SimMotor<N>>>,
    /// If set, the sensor stops producing new samples after this instant (stale-data test).
    pub freeze_after: Option<Instant>,
    pub fail_reads: bool,
    /// Encoder resolution in rad; positions are rounded to a multiple of it when set.
    pub resolution: Option<f64>,
    frozen: Option<Sample<N>>,
}

impl<const N: usize> SimSensor<N> {
    pub fn new(plant: std::sync::Arc<std::sync::Mutex<SimMotor<N>>>) -> Self {
        Self {
            plant,
            freeze_after: None,
            fail_reads: false,
            resolution: None,
            frozen: None,
        }
    }
}

impl<const N: usize> SensorInput<N> for SimSensor<N> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        if self.fail_reads {
            return Err(IoError {
                kind: "simulated read failure",
            });
        }
        let now = self
            .plant
            .lock()
            .map_or_else(|_| Instant::now(), |p| p.now());
        if let (Some(t), Some(s)) = (self.freeze_after, self.frozen) {
            if now >= t {
                return Ok(s); // same sequence + old timestamp => stale
            }
        }
        let mut p = self.plant.lock().map_err(|_| IoError {
            kind: "plant poisoned",
        })?;
        p.integrate(now);
        p.sequence += 1;
        let s = Sample {
            values: p
                .position
                .map(|x| self.resolution.map_or(x, |r| (x / r).round() * r)),
            velocities: p.velocity,
            captured_at: now,
            sequence: p.sequence,
            torques: [f64::NAN; N],
        };
        self.frozen = Some(s);
        Ok(s)
    }
}

/// Convenience: share a plant between a simulated motor and sensor.
pub fn shared_plant<const N: usize>(
    inertia: f64,
    damping: f64,
) -> std::sync::Arc<std::sync::Mutex<SimMotor<N>>> {
    std::sync::Arc::new(std::sync::Mutex::new(SimMotor::new(inertia, damping)))
}

/// Proxy so the loop can own a `MotorOutput` while the sensor reads the same plant.
#[derive(Debug, Clone)]
pub struct SharedMotor<const N: usize>(pub std::sync::Arc<std::sync::Mutex<SimMotor<N>>>);

impl<const N: usize> MotorOutput<N> for SharedMotor<N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        self.0
            .lock()
            .map_err(|_| IoError {
                kind: "plant poisoned",
            })?
            .write(command)
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.0
            .lock()
            .map_err(|_| IoError {
                kind: "plant poisoned",
            })?
            .emergency_stop()
    }
}
