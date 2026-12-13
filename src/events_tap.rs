//! Sensor and motor wrappers that feed the event log from the loop's own reads and writes, detecting comm loss, quick stop, jam, hard stop and drive state changes with fixed-size state and no allocation, and that carry the coordinated safe stop those events trip.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::time::Instant;

use crate::can::cia402::{tripped, STATE_MASK_HIGH, SW_QUICK_STOP};
use crate::can::{CanSensor, FrameBus, JointCodec, Observation};
use crate::events::{Event, EventSink, Record, Trigger};
use crate::supervisor::{Limits, Ramp};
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
    /// Measured torque (N m) or command at or above which a still joint counts as pushing.
    pub push_nm: f64,
    /// Consecutive still-and-pushing cycles before jam or hard stop is logged.
    pub still_cycles: u32,
    /// A still, pushing joint within this distance (rad) of a known stop limit, pushing toward it, is at a hard stop; anywhere else it is jammed.
    pub stop_margin_rad: f64,
}

impl Default for Watch {
    fn default() -> Self {
        Self {
            telemetry_every: 100,
            stale_cycles: 5,
            still_rad_s: 0.05,
            push_nm: 0.5,
            still_cycles: 50,
            stop_margin_rad: 0.01,
        }
    }
}

/// What one read of a sensor yields for the log: how many observations it left in the buffer, and which joints it has isolated as faulted.
#[derive(Debug, Clone, Copy, Default)]
pub struct Tapped {
    pub observed: usize,
    pub faults: u64,
}

/// The tap of a [CanSensor]: its observations from the last read and its fault mask.
pub fn tap<B: FrameBus, C: JointCodec, const N: usize>(
    sensor: &mut CanSensor<B, C, N>,
    out: &mut [Observation; SEEN],
) -> Tapped {
    Tapped {
        observed: sensor.take_observed(out),
        faults: sensor.fault_mask(),
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Joint {
    state: Option<u16>,
    position: f64,
    velocity: f64,
    torque: f64,
    still: u32,
    flagged: bool,
}

impl Joint {
    const BLANK: Self = Self {
        state: None,
        position: 0.0,
        velocity: 0.0,
        torque: f64::NAN,
        still: 0,
        flagged: false,
    };
}

/// State shared by the sensor and motor wrappers: the log sink, the detector thresholds, the last measurement and command of every joint, and the first trigger that tripped the safe stop.
pub struct Shared<const N: usize> {
    pub sink: EventSink,
    pub watch: Watch,
    /// Known mechanical limits per joint, (lower, upper) rad; infinite where unknown.
    stops: [(f64, f64); N],
    start: Instant,
    cycle: AtomicU64,
    command: [AtomicU64; N],
    velocity: [AtomicU64; N],
    position: [AtomicU64; N],
    /// The joints the sensor has isolated as faulted (bit i is joint i).
    faulted: AtomicU64,
    /// 0 until a trigger fires, then (joint + 1) << 8 | index into [Trigger::ALL]; the first one stays.
    trip: AtomicU64,
}

impl<const N: usize> Shared<N> {
    pub fn new(sink: EventSink, watch: Watch) -> Arc<Self> {
        Self::with_stops(sink, watch, [(f64::NEG_INFINITY, f64::INFINITY); N])
    }

    /// [Self::new] with the joints' known mechanical limits, which tell a hard stop from a jam.
    pub fn with_stops(sink: EventSink, watch: Watch, stops: [(f64, f64); N]) -> Arc<Self> {
        Arc::new(Self {
            sink,
            watch,
            stops,
            start: Instant::now(),
            cycle: AtomicU64::new(0),
            command: std::array::from_fn(|_| AtomicU64::new(0)),
            velocity: std::array::from_fn(|_| AtomicU64::new(0)),
            position: std::array::from_fn(|_| AtomicU64::new(0)),
            faulted: AtomicU64::new(0),
            trip: AtomicU64::new(0),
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

    /// Logs 'event' and, if it is a safe-stop trigger, trips the supervisor (the first trigger wins).
    fn emit(&self, joint: usize, event: Event, j: &Joint) {
        self.sink.emit(self.record(joint, event, j));
        if let Some(t) = event.trigger() {
            let index = Trigger::ALL.iter().position(|&a| a == t).unwrap_or(0) as u64;
            let _ =
                self.trip
                    .compare_exchange(0, ((joint as u64 + 1) << 8) | index, Relaxed, Relaxed);
        }
    }

    /// The joint and trigger that tripped the safe stop, once one has.
    pub fn tripped(&self) -> Option<(usize, Trigger)> {
        match self.trip.load(Relaxed) {
            0 => None,
            code => Some((
                (code >> 8) as usize - 1,
                Trigger::ALL[(code & 0xFF) as usize],
            )),
        }
    }

    fn load(values: &[AtomicU64; N]) -> [f64; N] {
        std::array::from_fn(|i| f64::from_bits(values[i].load(Relaxed)))
    }

    /// Logs emergency frames, state changes and quick stops from one read's observations; returns the joints whose trip they explain.
    fn observe(
        &self,
        observations: &[Observation],
        states: &mut [Option<u16>; N],
        joints: &[Joint; N],
    ) -> u64 {
        let mut explained = 0;
        for o in observations {
            match *o {
                Observation::Emergency { joint, code } if joint < N => {
                    explained |= 1 << joint;
                    self.emit(joint, Event::Emergency { code }, &joints[joint]);
                }
                Observation::State { joint, state } if joint < N => {
                    if tripped(state) {
                        explained |= 1 << joint;
                    }
                    if let Some(from) = states[joint].filter(|&from| from != state) {
                        let mut j = joints[joint];
                        j.state = Some(state);
                        self.emit(joint, Event::StateChange { from, to: state }, &j);
                        if state & STATE_MASK_HIGH == SW_QUICK_STOP
                            && from & STATE_MASK_HIGH != SW_QUICK_STOP
                        {
                            self.emit(joint, Event::QuickStop, &j);
                        }
                    }
                    states[joint] = Some(state);
                }
                _ => {}
            }
        }
        explained
    }
}

/// Wraps a sensor and logs what each read shows. 'take' reports the read's observations and fault mask (see [tap]).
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
    faults: u64,
}

impl<S, F, const N: usize> ObservedSensor<S, F, N>
where
    F: FnMut(&mut S, &mut [Observation; SEEN]) -> Tapped,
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
            faults: 0,
        }
    }

    pub fn inner(&self) -> &S {
        &self.inner
    }

    pub fn inner_mut(&mut self) -> &mut S {
        &mut self.inner
    }

    /// Logs comm loss for every joint once per episode of whole-sample silence.
    fn comm(&mut self, lost: bool) {
        if lost && !self.lost {
            for i in 0..N {
                self.shared.emit(i, Event::CommLoss, &self.joints[i]);
            }
        }
        self.lost = lost;
    }

    /// Whether joint 'i' at 'position' pushing 'direction' is at a known stop limit.
    fn at_stop(&self, i: usize, direction: f64) -> bool {
        let (lower, upper) = self.shared.stops[i];
        let margin = self.shared.watch.stop_margin_rad;
        let p = self.joints[i].position;
        (direction > 0.0 && upper - p <= margin) || (direction < 0.0 && p - lower <= margin)
    }
}

impl<S, F, const N: usize> SensorInput<N> for ObservedSensor<S, F, N>
where
    S: SensorInput<N>,
    F: FnMut(&mut S, &mut [Observation; SEEN]) -> Tapped,
{
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let cycle = self.shared.cycle.fetch_add(1, Relaxed);
        let result = self.inner.read();
        let tapped = (self.take)(&mut self.inner, &mut self.seen);
        let seen = self.seen;
        let explained =
            self.shared
                .observe(&seen[..tapped.observed], &mut self.states, &self.joints);
        // A joint the sensor isolated with no emergency or trip state to show for it fell silent.
        let silent = tapped.faults & !self.faults & !explained;
        self.faults |= tapped.faults;
        self.shared.faulted.store(self.faults, Relaxed);
        for i in (0..N).filter(|&i| (silent >> i) & 1 == 1) {
            self.shared.emit(i, Event::CommLoss, &self.joints[i]);
        }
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
            self.shared.velocity[i].store(j.velocity.to_bits(), Relaxed);
            self.shared.position[i].store(j.position.to_bits(), Relaxed);
            let pushing = j.torque.abs() >= w.push_nm || command.abs() >= w.push_nm;
            if j.velocity.abs() < w.still_rad_s && pushing && fresh {
                j.still += 1;
                if j.still == w.still_cycles && !j.flagged {
                    j.flagged = true;
                    // The way it pushes: the command's sign, else the measured torque's.
                    let direction = if command.abs() >= w.push_nm {
                        command
                    } else {
                        j.torque
                    };
                    let snapshot = *j;
                    let event = if self.at_stop(i, direction) {
                        Event::HardStop
                    } else {
                        Event::Jam
                    };
                    self.shared.emit(i, event, &snapshot);
                }
            } else if j.velocity.abs() >= w.still_rad_s {
                j.still = 0;
                j.flagged = false;
            }
            if matches!(cycle % w.telemetry_every.max(1), 0) {
                self.shared.emit(i, Event::Telemetry, &self.joints[i]);
            }
        }
        result
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

/// Wraps a motor: remembers each command for the jam and hard-stop detectors and, once the safe stop is armed with [Self::with_safe_stop] and a trigger has fired, replaces every command with the ramp to rest.
pub struct ObservedMotor<M, const N: usize> {
    inner: M,
    shared: Arc<Shared<N>>,
    safe_stop: Option<Limits<N>>,
    ramp: Option<Ramp<N>>,
    engaged: bool,
    stopped: bool,
    last: [f64; N],
}

impl<M, const N: usize> ObservedMotor<M, N> {
    pub fn new(inner: M, shared: Arc<Shared<N>>) -> Self {
        Self {
            inner,
            shared,
            safe_stop: None,
            ramp: None,
            engaged: false,
            stopped: false,
            last: [0.0; N],
        }
    }

    /// Arms the coordinated safe stop with the per-joint deceleration limits.
    pub fn with_safe_stop(mut self, limits: Limits<N>) -> Result<Self, String> {
        limits.check()?;
        self.safe_stop = Some(limits);
        Ok(self)
    }
}

impl<M: MotorOutput<N>, const N: usize> MotorOutput<N> for ObservedMotor<M, N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        let mut out = *command;
        match (&self.safe_stop, self.shared.tripped()) {
            (Some(limits), Some((joint, trigger))) => {
                let velocity = Shared::load(&self.shared.velocity);
                let position = Shared::load(&self.shared.position);
                let ramp = self
                    .ramp
                    .get_or_insert_with(|| Ramp::start(limits, &self.last, &velocity, &position));
                let (ramped, at_rest) =
                    ramp.step(limits, &velocity, self.shared.faulted.load(Relaxed));
                out = ramped;
                let at = Joint {
                    velocity: velocity[joint],
                    position: position[joint],
                    ..Joint::BLANK
                };
                if !self.engaged {
                    self.engaged = true;
                    let event = Event::Supervisor {
                        trigger,
                        stopped: false,
                    };
                    self.shared.emit(joint, event, &at);
                }
                if at_rest && !self.stopped {
                    self.stopped = true;
                    let event = Event::Supervisor {
                        trigger,
                        stopped: true,
                    };
                    self.shared.emit(joint, event, &at);
                }
            }
            _ => self.last = *command,
        }
        for (c, v) in self.shared.command.iter().zip(&out) {
            c.store(v.to_bits(), Relaxed);
        }
        self.inner.write(&out)
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.inner.emergency_stop()
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}
