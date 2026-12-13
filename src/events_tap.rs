//! Sensor and motor wrappers that feed the event log from the loop's own reads and writes, detecting comm loss, quick stop, jam, hard stop and drive state changes with fixed-size state and no allocation.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::time::Instant;

use crate::can::cia402::{STATE_MASK_HIGH, SW_QUICK_STOP};
use crate::can::Observation;
use crate::events::{Event, EventSink, Record};
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// Observations one read can carry into the log.
pub const SEEN: usize = 64;

/// Thresholds of the jam and hard-stop detectors and the telemetry rate.
#[derive(Debug, Clone, Copy)]
pub struct Watch {
    /// Emit one telemetry record per joint every this many cycles.
    pub telemetry_every: u64,
    /// Cycles without new feedback before comm loss is logged.
    pub stale_cycles: u32,
    /// A joint slower than this (rad/s) counts as not moving.
    pub still_rad_s: f64,
    /// Measured torque (N m) at or above which a still joint counts as pushing.
    pub push_nm: f64,
    /// Consecutive still-and-pushing cycles before jam or hard stop is logged.
    pub still_cycles: u32,
    /// Travel (rad) under which the joint counts as pinned in place: hard stop; more travel then a stop: jam.
    pub pinned_rad: f64,
}

impl Default for Watch {
    fn default() -> Self {
        Self {
            telemetry_every: 100,
            stale_cycles: 5,
            still_rad_s: 0.05,
            push_nm: 0.5,
            still_cycles: 50,
            pinned_rad: 0.002,
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Joint {
    state: Option<u16>,
    position: f64,
    velocity: f64,
    torque: f64,
    still: u32,
    anchor: f64,
    flagged: bool,
}

impl Joint {
    const BLANK: Self = Self {
        state: None,
        position: 0.0,
        velocity: 0.0,
        torque: f64::NAN,
        still: 0,
        anchor: 0.0,
        flagged: false,
    };
}

/// State shared by the sensor and motor wrappers.
pub struct Shared<const N: usize> {
    pub sink: EventSink,
    pub watch: Watch,
    start: Instant,
    cycle: AtomicU64,
    command: [AtomicU64; N],
}

impl<const N: usize> Shared<N> {
    pub fn new(sink: EventSink, watch: Watch) -> Arc<Self> {
        Arc::new(Self {
            sink,
            watch,
            start: Instant::now(),
            cycle: AtomicU64::new(0),
            command: std::array::from_fn(|_| AtomicU64::new(0)),
        })
    }

    fn record(&self, joint: usize, event: Event, j: &Joint) -> Record {
        Record {
            cycle: self.cycle.load(Relaxed),
            t_ns: self.start.elapsed().as_nanos() as u64,
            joint: joint as u8,
            event,
            position_rad: j.position,
            velocity_rad_s: j.velocity,
            torque_nm: j.torque,
            state: j.state.unwrap_or(0),
        }
    }

    /// Logs emergency frames and state changes (quick stop included) from the observations a read collected.
    pub(crate) fn observe(
        &self,
        observations: &[Observation],
        states: &mut [Option<u16>; N],
        joints: &[Joint; N],
    ) {
        for o in observations {
            match *o {
                Observation::Emergency { joint, code } if joint < N => {
                    self.sink
                        .emit(self.record(joint, Event::Emergency { code }, &joints[joint]));
                }
                Observation::State { joint, state } if joint < N => {
                    if let Some(from) = states[joint] {
                        if from != state {
                            let mut j = joints[joint];
                            j.state = Some(state);
                            self.sink.emit(self.record(
                                joint,
                                Event::StateChange { from, to: state },
                                &j,
                            ));
                            if state & STATE_MASK_HIGH == SW_QUICK_STOP
                                && from & STATE_MASK_HIGH != SW_QUICK_STOP
                            {
                                self.sink.emit(self.record(joint, Event::QuickStop, &j));
                            }
                        }
                    }
                    states[joint] = Some(state);
                }
                _ => {}
            }
        }
    }
}

/// Wraps a sensor and logs what each read shows. Observations are supplied by 'take', which a CAN sensor fills during its read.
pub struct ObservedSensor<S, F, const N: usize> {
    inner: S,
    shared: Arc<Shared<N>>,
    take: F,
    seen: [Observation; SEEN],
    joints: [Joint; N],
    states: [Option<u16>; N],
    sequence: Option<u64>,
    stale: u32,
    lost: bool,
}

impl<S, F, const N: usize> ObservedSensor<S, F, N>
where
    F: FnMut(&mut S, &mut [Observation; SEEN]) -> usize,
{
    pub fn new(inner: S, shared: Arc<Shared<N>>, take: F) -> Self {
        Self {
            inner,
            shared,
            take,
            seen: [Observation::Emergency { joint: 0, code: 0 }; SEEN],
            joints: [Joint::BLANK; N],
            states: [None; N],
            sequence: None,
            stale: 0,
            lost: false,
        }
    }

    pub fn inner(&self) -> &S {
        &self.inner
    }

    pub fn inner_mut(&mut self) -> &mut S {
        &mut self.inner
    }

    /// Logs one comm loss per joint per episode.
    fn comm(&mut self, lost: bool) {
        if lost == self.lost {
            return;
        }
        self.lost = lost;
        if lost {
            for i in 0..N {
                let r = self.shared.record(i, Event::CommLoss, &self.joints[i]);
                self.shared.sink.emit(r);
            }
        }
    }
}

impl<S, F, const N: usize> SensorInput<N> for ObservedSensor<S, F, N>
where
    S: SensorInput<N>,
    F: FnMut(&mut S, &mut [Observation; SEEN]) -> usize,
{
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let cycle = self.shared.cycle.fetch_add(1, Relaxed);
        let result = self.inner.read();
        let n = (self.take)(&mut self.inner, &mut self.seen);
        let seen = self.seen;
        self.shared
            .observe(&seen[..n], &mut self.states, &self.joints);
        let Ok(s) = result else {
            self.comm(true);
            return result;
        };
        let fresh = self.sequence != Some(s.sequence);
        self.sequence = Some(s.sequence);
        self.stale = if fresh { 0 } else { self.stale + 1 };
        if self.stale == self.shared.watch.stale_cycles {
            self.comm(true);
        } else if fresh {
            self.comm(false);
        }
        let w = self.shared.watch;
        for i in 0..N {
            let command = f64::from_bits(self.shared.command[i].load(Relaxed));
            let j = &mut self.joints[i];
            j.position = s.values[i];
            j.velocity = s.velocities[i];
            if !s.torques[i].is_nan() {
                j.torque = s.torques[i];
            }
            j.state = self.states[i];
            let pushing = j.torque.abs() >= w.push_nm || command.abs() >= w.push_nm;
            if j.velocity.abs() < w.still_rad_s && pushing && fresh {
                if j.still == 0 {
                    j.anchor = j.position;
                }
                j.still += 1;
                if j.still == w.still_cycles && !j.flagged {
                    j.flagged = true;
                    let event = if (j.position - j.anchor).abs() <= w.pinned_rad {
                        Event::HardStop
                    } else {
                        Event::Jam
                    };
                    let r = self.shared.record(i, event, j);
                    self.shared.sink.emit(r);
                }
            } else if j.velocity.abs() >= w.still_rad_s {
                j.still = 0;
                j.flagged = false;
            }
            if matches!(cycle % w.telemetry_every.max(1), 0) {
                let r = self.shared.record(i, Event::Telemetry, j);
                self.shared.sink.emit(r);
            }
        }
        result
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

/// Wraps a motor and remembers each command for the jam and hard-stop detectors.
pub struct ObservedMotor<M, const N: usize> {
    inner: M,
    shared: Arc<Shared<N>>,
}

impl<M, const N: usize> ObservedMotor<M, N> {
    pub fn new(inner: M, shared: Arc<Shared<N>>) -> Self {
        Self { inner, shared }
    }
}

impl<M: MotorOutput<N>, const N: usize> MotorOutput<N> for ObservedMotor<M, N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        for (c, v) in self.shared.command.iter().zip(command) {
            c.store(v.to_bits(), Relaxed);
        }
        self.inner.write(command)
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.inner.emergency_stop()
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}
