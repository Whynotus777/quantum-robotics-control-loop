//! `SensorInput` and `MotorOutput` over any [`FrameBus`] and [`JointCodec`], with bounded feedback waits and an idempotent e-stop, so a real CAN drive sits behind the same allocation-free loop as the simulator.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::time::{Duration, Instant};

use super::bus_load::{frame_bits, BusBudget};
use super::schedule::Schedule;
use super::{
    Arrival, ControlMode, Frame, FrameBus, JointCodec, JointCommand, Observation, Rx, MAX_JOINTS,
};
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// Frames absorbed per read per joint, so a flooding bus cannot stretch a cycle.
const FRAMES_PER_JOINT: usize = 4;

/// How far behind the clock silence is judged while frames wait unread: a host that resumes with a backlog is not blamed on
/// the drives for what it has not read yet, but one more than this far behind is no longer given the benefit.
const MAX_BACKLOG: Duration = Duration::from_millis(100);
/// The most frames one read takes beyond its budget to get through what queued before it began: a socket's buffer holds a few hundred.
const MAX_DRAIN: usize = 1024;
/// The feedback gap from which a sensor starts to log: well past a 1 kHz drive's period and short of the 5 ms stale limit.
const GAP_LOGGED: Duration = Duration::from_millis(2);

/// What a drive fault does to the other axes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FaultPolicy<const N: usize> {
    /// Any fault fails the read, so the loop e-stops every axis: the safe default.
    #[default]
    AllAxes,
    /// A fault stops only the axes sharing its group id (`groups[joint]`); the rest keep running.
    AxisGroups([u8; N]),
}

/// The axes isolated as faulted (bit i is joint i), shared by the sensor that detects faults and the motor that stops them.
#[derive(Debug, Clone, Default)]
pub struct JointFaults(Arc<AtomicU64>);

impl JointFaults {
    pub fn mask(&self) -> u64 {
        self.0.load(Relaxed)
    }

    /// Lets the isolated axes run again; call after the drives' own errors are cleared.
    pub fn clear(&self) {
        self.0.store(0, Relaxed);
    }
}

/// Bits `frame` occupies on bus `bus`, in nominal-rate bit times: under its budget if one was given, else the worst case of a classic frame.
fn bits_on(budgets: &[BusBudget], bus: usize, frame: &Frame) -> u64 {
    budgets
        .get(bus)
        .map_or_else(|| u64::from(frame_bits(frame)), |b| b.wire_bits(frame))
}

/// Counters for the exit-time bring-up summary, shared between the sensor and the printer: joints heard from, lost-heartbeat detections and drive-fault frames.
#[derive(Clone, Default)]
pub struct BringupTally {
    seen: Arc<AtomicU64>,
    heartbeat_lost: Arc<AtomicU64>,
    drive_faults: Arc<AtomicU64>,
}

impl BringupTally {
    /// Joints that sent feedback or a heartbeat at least once.
    pub fn nodes_seen(&self) -> u32 {
        self.seen.load(Relaxed).count_ones()
    }
    /// Lost-heartbeat detections, counted once per joint each time it goes from reporting to silent.
    pub fn heartbeats_lost(&self) -> u64 {
        self.heartbeat_lost.load(Relaxed)
    }
    /// Drive-fault frames (an ODrive axis error, a CiA 402 fault) received from the drives.
    pub fn axis_errors(&self) -> u64 {
        self.drive_faults.load(Relaxed)
    }
}

/// Joint feedback from CAN. A read returns a new sample once every joint has reported; otherwise it
/// waits at most `timeout` and returns the previous sample unchanged (same sequence, old timestamp),
/// which the loop's watchdog turns into a `StaleSensor` e-stop.
pub struct CanSensor<B, C, const N: usize> {
    buses: Vec<B>,
    codec: C,
    timeout: Duration,
    position: [f64; N],
    velocity: [f64; N],
    /// Measured torque per joint, NaN until a frame reports it and for drives that never do.
    torque: [f64; N],
    fresh: u64,
    sequence: u64,
    last: Option<Sample<N>>,
    health_timeout: Option<Duration>,
    last_health: [Instant; N],
    feedback_timeout: Option<Duration>,
    last_feedback: [Instant; N],
    /// Per bus, the newest arrival read so far, or the clock once the bus has nothing more waiting: silence is judged up to here.
    horizon: Vec<Instant>,
    /// The bus each joint's frames came from, once one has.
    bus_seen: [Option<u8>; N],
    last_read: Instant,
    /// When the sensor started listening: a fault reported by a frame older than this described a time before it was watching.
    since: Instant,
    /// When silence clocks were last restarted after a loop stall (see `read`).
    last_grace: Option<Instant>,
    policy: FaultPolicy<N>,
    faults: JointFaults,
    /// Each bus's budget, if given: frames are then counted as the bus carries them (CAN FD at its two rates).
    budgets: Vec<BusBudget>,
    /// The joints a new sample waits for; the others report slower and their latest feedback is carried.
    required: u64,
    /// When any frame last arrived, whoever sent it.
    last_frame: Option<Instant>,
    /// Joints that have sent feedback at least once: a joint carried at its latest feedback must have sent one.
    ever: u64,
    /// Bits of the frames read so far, in nominal-rate bit times.
    bits: u64,
    /// Event-log observations from the frames of the last read, when observing.
    observed: [Option<Observation>; OBSERVED],
    observed_len: usize,
    observing: bool,
    /// Bring-up tally shared with whoever prints the exit summary.
    tally: BringupTally,
    /// Joints counted as having lost their heartbeat and not heard from since.
    hb_lost: u64,
    /// Frames read beyond a read's budget because they queued before it began (see `read`).
    leftover: u64,
    /// Gaps between a joint's consecutive feedback frames longer than [`GAP_LOGGED`], by their arrival stamps: how many, and the latest (its length and when the frame that ended it arrived).
    gaps: (u32, Option<(Duration, Instant)>),
    /// When the read that last returned a drive fault began: fault reports stamped before it are repeats of that one.
    reported: Instant,
}

/// Observations kept per read; later ones are dropped.
pub const OBSERVED: usize = 64;

impl<B: FrameBus, C: JointCodec, const N: usize> CanSensor<B, C, N> {
    const ALL: u64 = if N == MAX_JOINTS {
        u64::MAX
    } else {
        (1 << N) - 1
    };

    pub fn new(bus: B, codec: C, timeout: Duration) -> Self {
        Self::sharded(vec![bus], codec, timeout)
    }

    /// Feedback from several buses at once: a read waits on all of `buses` and takes the first frame from any.
    pub fn sharded(buses: Vec<B>, codec: C, timeout: Duration) -> Self {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        assert!(!buses.is_empty(), "a sensor needs a bus");
        let now = buses[0].now();
        Self {
            since: now,
            horizon: vec![now; buses.len()],
            bus_seen: [None; N],
            buses,
            codec,
            timeout,
            position: [0.0; N],
            velocity: [0.0; N],
            torque: [f64::NAN; N],
            fresh: 0,
            sequence: 0,
            last: None,
            health_timeout: None,
            last_health: [now; N],
            feedback_timeout: None,
            last_feedback: [now; N],
            last_read: now,
            last_grace: None,
            policy: FaultPolicy::AllAxes,
            faults: JointFaults::default(),
            budgets: Vec::new(),
            required: Self::ALL,
            ever: 0,
            last_frame: None,
            bits: 0,
            observed: [None; OBSERVED],
            observed_len: 0,
            observing: false,
            tally: BringupTally::default(),
            hb_lost: 0,
            leftover: 0,
            reported: now,
            gaps: (0, None),
        }
    }

    /// Joints commanded less often than every cycle (see [`Schedule`]) answer less often too: a new sample waits only for the every-cycle joints, so slow joints neither stall the read nor leave the loop on stale samples. Their silence is still judged by the health and feedback timeouts.
    pub fn with_schedule(mut self, schedule: &Schedule<N>) -> Self {
        self.required = schedule.every_cycle();
        self
    }

    /// When the newest feedback frame arrived (the bus receive time), which `Sample::captured_at` is not: that is when this read built the sample, and a host stall or a late wake puts the two apart. None before any feedback.
    pub fn frame_at(&self) -> Option<Instant> {
        (0..N)
            .filter(|&j| self.ever & (1 << j) != 0)
            .map(|j| self.last_feedback[j])
            .max()
    }

    /// How many frames reads have taken beyond their budget to get through what queued before them: zero while the loop keeps up.
    pub fn leftover_frames(&self) -> u64 {
        self.leftover
    }

    /// The feedback gaps over [`GAP_LOGGED`] so far and the latest one with the arrival stamp of the frame that ended it: evidence of whether feedback was missing from the bus or only read late.
    pub fn feedback_gaps(&self) -> (u32, Option<(Duration, Instant)>) {
        self.gaps
    }

    /// When any frame last arrived (feedback, heartbeat or anything else): a drive side that has gone quiet entirely, not just one joint's feedback.
    pub fn any_frame_at(&self) -> Option<Instant> {
        self.last_frame
    }

    /// The joints a new sample waits for: the required live ones (all live ones if none is required), plus any live joint that has not reported yet.
    fn needed(&self) -> u64 {
        let live = self.live();
        let required = live & self.required;
        (if required == 0 { live } else { required }) | (live & !self.ever)
    }

    /// A new sample waits only for the joints in 'mask' (bit j for joint j); the others carry their latest feedback, judged by the health and feedback timeouts, so a drive that streams at its own slower rate does not pace the loop.
    pub fn with_required(mut self, mask: u64) -> Self {
        self.required = mask;
        self
    }

    /// Counts the bits of every frame read as bus `i` carries them under `budgets[i]` (exact stuffed length, the data phase of a CAN FD frame at the data rate), not as worst-case classic frames.
    pub fn with_budgets(mut self, budgets: Vec<BusBudget>) -> Self {
        self.budgets = budgets;
        self
    }

    /// Also require a healthy heartbeat ([`Rx::Health`]) from every joint at least this often, counted from
    /// construction; a drive that falls silent makes reads fail like a drive fault, so the loop e-stops.
    pub fn with_health_timeout(mut self, timeout: Duration) -> Self {
        self.health_timeout = Some(timeout);
        self
    }

    /// Also require encoder feedback from every joint at least this often, counted from construction: a joint
    /// silent for longer is a fault of that joint (`feedback lost`), contained as the fault policy says. Without it
    /// silence only shows as a stale sample once the watchdog's sensor timeout runs out, and always stops every axis.
    pub fn with_feedback_timeout(mut self, timeout: Duration) -> Self {
        self.feedback_timeout = Some(timeout);
        self
    }

    /// Contain faults as `policy` says, recording the isolated axes in `faults` (give the same handle to the motor).
    pub fn with_fault_policy(mut self, policy: FaultPolicy<N>, faults: JointFaults) -> Self {
        self.policy = policy;
        self.faults = faults;
        self
    }

    /// Startup phase: reads until every live joint has reported feedback once, for at most `timeout`, then restarts the
    /// silence clocks and keeps that sample as the last one, so the loop's first reads return it as a stale sample until newer
    /// feedback arrives instead of failing with no feedback yet. Fails with
    /// `"no feedback at startup"` if the timeout passes, and with the drive's own error if a read fails for another reason.
    pub fn wait_for_feedback(&mut self, timeout: Duration) -> Result<(), IoError> {
        let deadline = self.now() + timeout;
        while self.last.is_none() {
            match self.read() {
                Ok(_) => break,
                Err(e) if e.kind != "no CAN feedback yet" => return Err(e),
                Err(_) if self.now() >= deadline => {
                    return Err(IoError {
                        kind: "no feedback at startup",
                    })
                }
                Err(_) => {}
            }
        }
        let now = self.now();
        self.since = now;
        self.horizon.fill(now);
        self.last_health = [now; N];
        self.last_feedback = [now; N];
        self.last_read = now;
        self.last_grace = None;
        self.fresh = 0;
        Ok(())
    }

    /// The joints with no encoder feedback for at least 'within' (bit i is joint i), each judged by its own feedback clock.
    pub fn silent_mask(&self, within: Duration) -> u64 {
        let now = self.now();
        (0..N)
            .filter(|&j| {
                self.judged_until(j, now)
                    .saturating_duration_since(self.last_feedback[j])
                    > within
            })
            .fold(0, |mask, j| mask | (1 << j))
    }

    /// The joints isolated as faulted so far (bit i is joint i).
    pub fn fault_mask(&self) -> u64 {
        self.faults.mask()
    }

    /// Keep each read's event-log observations (see take_observed).
    /// A handle on this sensor's bring-up tally, readable after the sensor is dropped.
    pub fn bringup_tally(&self) -> BringupTally {
        self.tally.clone()
    }

    pub fn observe(mut self) -> Self {
        self.observing = true;
        self
    }

    /// Copies the observations of the last read into 'out' and returns how many; clears them.
    pub fn take_observed(&mut self, out: &mut [Observation]) -> usize {
        let n = self.observed_len.min(out.len());
        for (o, slot) in out.iter_mut().zip(&self.observed[..n]) {
            *o = slot.expect("filled");
        }
        self.observed_len = 0;
        n
    }

    /// Under `AxisGroups` isolates the group of `joint`; otherwise fails the read with `kind`.
    fn contain(&self, joint: usize, kind: &'static str) -> Result<(), IoError> {
        let FaultPolicy::AxisGroups(groups) = self.policy else {
            return Err(IoError { kind });
        };
        let group = (0..N)
            .filter(|&j| groups[j] == groups[joint])
            .fold(0, |mask, j| mask | (1u64 << j));
        self.faults.0.fetch_or(group, Relaxed);
        Ok(())
    }

    fn now(&self) -> Instant {
        self.buses[0].now()
    }

    /// The instant up to which `joint`'s silence is judged: what its bus has delivered so far (never more than
    /// [`MAX_BACKLOG`] behind `now`), or `now` for a joint not yet heard from.
    fn judged_until(&self, joint: usize, now: Instant) -> Instant {
        self.bus_seen[joint].map_or(now, |bus| {
            let floor = now.checked_sub(MAX_BACKLOG).unwrap_or(now);
            self.horizon[usize::from(bus)].max(floor)
        })
    }

    /// The joints still expected to report.
    fn live(&self) -> u64 {
        Self::ALL & !self.faults.mask()
    }
}

impl<B: FrameBus, C: JointCodec, const N: usize> SensorInput<N> for CanSensor<B, C, N> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let started = self.now();
        let deadline = started + self.timeout;
        // Silence only counts while the host is listening: after a stall of the loop itself longer than the detection
        // window (the drives' frames since then are not yet drained, or never came because the whole host stood still)
        // the silence clocks start over, and the overrun policy owns the stall. The restart is granted once per two
        // windows, so a loop that keeps stalling cannot hide a dead drive: it adds at most one window to detecting one.
        let limit = self
            .health_timeout
            .into_iter()
            .chain(self.feedback_timeout)
            .min();
        if limit.is_some_and(|l| {
            started.saturating_duration_since(self.last_read) > l
                && self
                    .last_grace
                    .is_none_or(|g| started.saturating_duration_since(g) > 2 * l)
        }) {
            self.last_health = [started; N];
            self.last_feedback = [started; N];
            self.last_grace = Some(started);
        }
        self.last_read = started;
        let mut drained = false;
        self.observed_len = 0;
        // A read takes its budget of frames, then keeps going while the frames it gets were queued before it began: after
        // a stall or an idle stretch of the loop the sample is built from the newest of them, not from the oldest four.
        let (budget, mut taken, mut newest) = (FRAMES_PER_JOINT * N, 0usize, started);
        while taken < budget || (newest < started && taken < budget + MAX_DRAIN) {
            let needed = self.needed();
            let wait = if taken >= budget || self.fresh & needed == needed {
                Duration::ZERO
            } else {
                deadline.saturating_duration_since(self.now())
            };
            let Some(Arrival { frame, at, bus }) = B::recv_many_stamped(&mut self.buses, wait)?
            else {
                drained = true;
                break;
            };
            taken += 1;
            newest = at;
            self.leftover += u64::from(taken > budget);
            self.horizon[bus] = self.horizon[bus].max(at);
            self.last_frame = self.last_frame.max(Some(at));
            self.bits += bits_on(&self.budgets, bus, &frame);
            if self.observing && self.observed_len < OBSERVED {
                if let Some(o) = self.codec.observe(&frame) {
                    self.observed[self.observed_len] = Some(o);
                    self.observed_len += 1;
                }
            }
            match self.codec.decode(&frame) {
                Some(Rx::Fault(joint)) if joint < N && at >= self.since.max(self.reported) => {
                    self.tally.drive_faults.fetch_add(1, Relaxed);
                    // A fault report ends the read on the spot, however deep the drain: safety before the newest feedback,
                    // which the next read takes. A drive in error repeats the report in every heartbeat, so the ones already
                    // queued behind this one are not reported again (see `reported`).
                    if let Err(e) = self.contain(joint, "drive fault") {
                        self.reported = started;
                        return Err(e);
                    }
                }
                Some(Rx::Feedback(joint, fb)) if joint < N => {
                    self.position[joint] = fb.position_rad;
                    self.velocity[joint] = fb.velocity_rad_s;
                    if !fb.torque_nm.is_nan() {
                        self.torque[joint] = fb.torque_nm;
                    }
                    self.fresh |= 1 << joint;
                    self.ever |= 1 << joint;
                    self.tally.seen.fetch_or(1 << joint, Relaxed);
                    let gap = at.saturating_duration_since(self.last_feedback[joint]);
                    if self.ever & (1 << joint) != 0 && gap > GAP_LOGGED {
                        self.gaps = (self.gaps.0 + 1, Some((gap, at)));
                    }
                    self.last_feedback[joint] = self.last_feedback[joint].max(at);
                    self.bus_seen[joint] = Some(bus as u8);
                }
                Some(Rx::Torque(joint, nm)) if joint < N => self.torque[joint] = nm,
                Some(Rx::Health(joint)) if joint < N => {
                    self.last_health[joint] = self.last_health[joint].max(at);
                    self.tally.seen.fetch_or(1 << joint, Relaxed);
                    self.hb_lost &= !(1 << joint);
                    self.bus_seen[joint] = Some(bus as u8);
                }
                _ => {}
            }
        }
        let now = self.now();
        if drained {
            self.horizon.fill(now);
        }
        if let Some(limit) = self.health_timeout {
            for joint in 0..N {
                if self
                    .judged_until(joint, now)
                    .saturating_duration_since(self.last_health[joint])
                    > limit
                {
                    if self.hb_lost & (1 << joint) == 0 {
                        self.hb_lost |= 1 << joint;
                        self.tally.heartbeat_lost.fetch_add(1, Relaxed);
                    }
                    self.contain(joint, "heartbeat lost")?;
                }
            }
        }
        if let Some(limit) = self.feedback_timeout {
            for joint in 0..N {
                if self
                    .judged_until(joint, now)
                    .saturating_duration_since(self.last_feedback[joint])
                    > limit
                {
                    self.contain(joint, "feedback lost")?;
                }
            }
        }
        let live = self.live();
        if live == 0 {
            return Err(IoError {
                kind: "all axes faulted",
            });
        }
        let needed = self.needed();
        if self.fresh & needed == needed {
            self.fresh = 0;
            self.sequence += 1;
            let sample = Sample {
                values: self.position,
                velocities: self.velocity,
                captured_at: self.now(),
                sequence: self.sequence,
                torques: self.torque,
            };
            self.last = Some(sample);
        }
        self.last.ok_or(IoError {
            kind: "no CAN feedback yet",
        })
    }

    fn bus_bits(&self) -> u64 {
        self.bits
    }
}

/// Torque commands to CAN, one frame per joint. After `emergency_stop` succeeds, `write` refuses
/// until `rearm`.
pub struct CanMotor<B, C, const N: usize> {
    buses: Vec<B>,
    /// The bus of every joint.
    bus_of: [u8; N],
    codec: C,
    /// What each joint's value in `write` is: a torque, a speed or a position.
    pub(crate) modes: [ControlMode; N],
    estopped: bool,
    faults: JointFaults,
    /// Isolated joints that already got their e-stop frame.
    stopped: u64,
    /// Each bus's budget, if given (see [`CanSensor::with_budgets`]).
    budgets: Vec<BusBudget>,
    schedule: Schedule<N>,
    /// Calls of `write` so far: the cycle the schedule is read at.
    cycle: u64,
    /// When each bus last carried the host heartbeat, by the bus clock.
    last_beat: Vec<Option<Instant>>,
    /// Bits of the frames sent so far, in nominal-rate bit times.
    bits: u64,
}

impl<B: super::CommandBus, C: JointCodec, const N: usize> CanMotor<B, C, N> {
    pub fn new(bus: B, codec: C) -> Self {
        Self::sharded(vec![bus], [0; N], codec)
    }

    /// Commands and e-stops on several buses: joint `j` is sent on `buses[bus_of[j]]`.
    pub fn sharded(buses: Vec<B>, bus_of: [u8; N], codec: C) -> Self {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        assert!(
            bus_of.iter().all(|&b| usize::from(b) < buses.len()),
            "every joint needs a bus"
        );
        let buses_len = buses.len();
        Self {
            buses,
            bus_of,
            codec,
            modes: [ControlMode::Torque; N],
            estopped: false,
            faults: JointFaults::default(),
            stopped: 0,
            budgets: Vec::new(),
            schedule: Schedule::EVERY_CYCLE,
            cycle: 0,
            last_beat: vec![None; buses_len],
            bits: 0,
        }
    }

    /// Commands each joint only in its scheduled cycles (see [`Schedule`]): the drive holds the last setpoint in between. A joint's e-stop frame is always sent at once.
    pub fn with_schedule(mut self, schedule: Schedule<N>) -> Self {
        self.schedule = schedule;
        self
    }

    /// Counts the bits of every frame sent as its bus carries it (see [`CanSensor::with_budgets`]).
    pub fn with_budgets(mut self, budgets: Vec<BusBudget>) -> Self {
        self.budgets = budgets;
        self
    }

    /// Sends `frame` for `joint` on its bus and counts its bits.
    fn send(&mut self, joint: usize, frame: &Frame) -> Result<(), IoError> {
        let bus = usize::from(self.bus_of[joint]);
        self.bits += bits_on(&self.budgets, bus, frame);
        self.buses[bus].send(frame)
    }

    /// Runs each joint in its own mode: the value `write` gets for joint `j` is a torque (N m), a speed (rad/s) or a position (rad) as `modes[j]` says, sent to a drive that tracks it itself.
    pub fn with_modes(mut self, modes: [ControlMode; N]) -> Self {
        self.modes = modes;
        self
    }

    /// Stop the joints the sensor isolates in `faults` (one e-stop frame each, then no torque) while the rest keep their commands.
    pub fn with_faults(mut self, faults: JointFaults) -> Self {
        self.faults = faults;
        self
    }

    /// Allow commands again; call after `Watchdog::reset` and the drives' own e-stop reset.
    pub fn rearm(&mut self) {
        self.estopped = false;
        self.stopped = 0;
    }
}

impl<B: super::CommandBus, C: JointCodec, const N: usize> MotorOutput<N> for CanMotor<B, C, N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        if self.estopped {
            return Err(IoError { kind: "e-stopped" });
        }
        let faulted = self.faults.mask();
        // An isolated joint released by an operator reset may be e-stopped again if it faults again.
        self.stopped &= faulted;
        let faulted = self.faults.mask();
        // A send that fails on one bus does not starve the others: every frame is tried and the first error is returned.
        let mut first_error = None;
        for (joint, &value) in command.iter().enumerate() {
            let bit = 1 << joint;
            if faulted & bit != 0 {
                if self.stopped & bit == 0 {
                    match self.send(joint, &self.codec.encode_estop(joint)) {
                        Ok(()) => self.stopped |= bit,
                        Err(e) => first_error = first_error.or(Some(e)),
                    }
                }
                continue;
            }
            if self.schedule.due(self.cycle, joint) {
                let command = JointCommand::setpoint(self.modes[joint], value);
                let frame = self.codec.encode_command(joint, &command);
                first_error = first_error.or(self.send(joint, &frame).err());
            }
        }
        for bus in 0..self.buses.len() {
            let first = (0..N).find(|&j| usize::from(self.bus_of[j]) == bus);
            let Some(j) = first else { continue };
            let now = self.buses[bus].now();
            let beat = match self.codec.heartbeat_period(j) {
                Some(period) => {
                    let due = self.last_beat[bus]
                        .is_none_or(|t| now.saturating_duration_since(t) >= period);
                    if due {
                        self.last_beat[bus] = Some(now);
                    }
                    due.then(|| self.codec.heartbeat_frame(j, 0)).flatten()
                }
                None => self.codec.heartbeat_frame(j, self.cycle),
            };
            let keepalive = [self.codec.sync_frame(j), beat];
            for f in keepalive.iter().flatten() {
                first_error = first_error.or(self.send(j, f).err());
            }
        }
        self.cycle += 1;
        first_error.map_or(Ok(()), Err)
    }

    /// Sends one e-stop frame per joint until all are sent; later calls are no-ops. A partial failure
    /// is retried by the next call, which is safe because drives latch e-stops.
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        if self.estopped {
            return Ok(());
        }
        let mut result = Ok(());
        for joint in 0..N {
            if let Err(e) = self.send(joint, &self.codec.encode_estop(joint)) {
                result = Err(e);
            }
        }
        self.estopped = result.is_ok();
        result
    }

    fn bus_bits(&self) -> u64 {
        self.bits
    }
}
