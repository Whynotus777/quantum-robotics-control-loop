//! `SensorInput` and `MotorOutput` over any [`FrameBus`] and [`JointCodec`], with bounded feedback waits and an idempotent e-stop, so a real CAN drive sits behind the same allocation-free loop as the simulator.

use std::time::{Duration, Instant};

use super::{FrameBus, JointCodec, JointCommand, Rx, MAX_JOINTS};
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// Frames absorbed per read per joint, so a flooding bus cannot stretch a cycle.
const FRAMES_PER_JOINT: usize = 4;

/// Joint feedback from CAN. A read returns a new sample once every joint has reported; otherwise it
/// waits at most `timeout` and returns the previous sample unchanged (same sequence, old timestamp),
/// which the loop's watchdog turns into a `StaleSensor` e-stop.
pub struct CanSensor<B, C, const N: usize> {
    bus: B,
    codec: C,
    timeout: Duration,
    position: [f64; N],
    velocity: [f64; N],
    fresh: u64,
    sequence: u64,
    last: Option<Sample<N>>,
    health_timeout: Option<Duration>,
    last_health: [Instant; N],
}

impl<B: FrameBus, C: JointCodec, const N: usize> CanSensor<B, C, N> {
    const ALL: u64 = if N == MAX_JOINTS {
        u64::MAX
    } else {
        (1 << N) - 1
    };

    pub fn new(bus: B, codec: C, timeout: Duration) -> Self {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        Self {
            bus,
            codec,
            timeout,
            position: [0.0; N],
            velocity: [0.0; N],
            fresh: 0,
            sequence: 0,
            last: None,
            health_timeout: None,
            last_health: [Instant::now(); N],
        }
    }

    /// Also require a healthy heartbeat ([`Rx::Health`]) from every joint at least this often, counted from
    /// construction; a drive that falls silent makes reads fail like a drive fault, so the loop e-stops.
    pub fn with_health_timeout(mut self, timeout: Duration) -> Self {
        self.health_timeout = Some(timeout);
        self
    }
}

impl<B: FrameBus, C: JointCodec, const N: usize> SensorInput<N> for CanSensor<B, C, N> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let deadline = Instant::now() + self.timeout;
        for _ in 0..FRAMES_PER_JOINT * N {
            let wait = if self.fresh == Self::ALL {
                Duration::ZERO
            } else {
                deadline.saturating_duration_since(Instant::now())
            };
            let Some(frame) = self.bus.recv(wait)? else {
                break;
            };
            match self.codec.decode(&frame) {
                Some(Rx::Fault(joint)) if joint < N => {
                    return Err(IoError {
                        kind: "drive fault",
                    })
                }
                Some(Rx::Feedback(joint, fb)) if joint < N => {
                    self.position[joint] = fb.position_rad;
                    self.velocity[joint] = fb.velocity_rad_s;
                    self.fresh |= 1 << joint;
                }
                Some(Rx::Health(joint)) if joint < N => self.last_health[joint] = Instant::now(),
                _ => {}
            }
        }
        if let Some(limit) = self.health_timeout {
            let now = Instant::now();
            if self
                .last_health
                .iter()
                .any(|&t| now.saturating_duration_since(t) > limit)
            {
                return Err(IoError {
                    kind: "heartbeat lost",
                });
            }
        }
        if self.fresh == Self::ALL {
            self.fresh = 0;
            self.sequence += 1;
            let sample = Sample {
                values: self.position,
                velocities: self.velocity,
                captured_at: Instant::now(),
                sequence: self.sequence,
            };
            self.last = Some(sample);
        }
        self.last.ok_or(IoError {
            kind: "no CAN feedback yet",
        })
    }
}

/// Torque commands to CAN, one frame per joint. After `emergency_stop` succeeds, `write` refuses
/// until `rearm`.
pub struct CanMotor<B, C, const N: usize> {
    bus: B,
    codec: C,
    estopped: bool,
}

impl<B: FrameBus, C: JointCodec, const N: usize> CanMotor<B, C, N> {
    pub fn new(bus: B, codec: C) -> Self {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        Self {
            bus,
            codec,
            estopped: false,
        }
    }

    /// Allow commands again; call after `Watchdog::reset` and the drives' own e-stop reset.
    pub fn rearm(&mut self) {
        self.estopped = false;
    }
}

impl<B: FrameBus, C: JointCodec, const N: usize> MotorOutput<N> for CanMotor<B, C, N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        if self.estopped {
            return Err(IoError { kind: "e-stopped" });
        }
        for (joint, &torque_nm) in command.iter().enumerate() {
            self.bus.send(
                &self
                    .codec
                    .encode_command(joint, &JointCommand::torque(torque_nm)),
            )?;
        }
        Ok(())
    }

    /// Sends one e-stop frame per joint until all are sent; later calls are no-ops. A partial failure
    /// is retried by the next call, which is safe because drives latch e-stops.
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        if self.estopped {
            return Ok(());
        }
        let mut result = Ok(());
        for joint in 0..N {
            if let Err(e) = self.bus.send(&self.codec.encode_estop(joint)) {
                result = Err(e);
            }
        }
        self.estopped = result.is_ok();
        result
    }
}
