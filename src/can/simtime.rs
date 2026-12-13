//! Deterministic simulated time for the CAN stack: a virtual clock, a bus model that charges every frame its bit time (exact on classic CAN, the stuffed worst case on CAN FD) and arbitrates by id, and ODrive axes stepped by events, so a seed fixes every latency, skew and load figure while the loop, sensor, motor and codec run unchanged.
//!
//! Everything advances only inside the loop's own calls: waiting for a release or for a frame ([`SimBus::recv_many`])
//! runs the world's events up to that moment in time order, and the loop's work takes no virtual time except that
//! waiting. Events at one instant run in a fixed order (frame arrivals, drive timers, injected faults, bus starts), so
//! frames queued together arbitrate by id as on a real bus. Frames are never lost or reordered beyond that, and the
//! host's own frames go to the drives only. The plant is integrated in fixed 250 us steps.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::{Duration, Instant};

use super::bus_load::BusBudget;
use super::odrive::{
    decode_host, encode_estimates, encode_heartbeat, encode_iq, encode_version, HostMsg,
};
use super::sim_odrive::{uniform, Axis, Reaction, SimOdriveConfig, Tick};
use super::{Arrival, Frame, FrameBus};
use crate::clock::Clock;
use crate::traits::IoError;

const TAU: f64 = std::f64::consts::TAU;
const PLANT_STEP: Duration = Duration::from_micros(250);
/// Frames a listener keeps before dropping the oldest, so an undrained endpoint cannot grow without bound.
const LISTENER_CAPACITY: usize = 4096;

/// A fault the world applies to one axis at a chosen virtual time.
#[derive(Debug, Clone, Copy)]
pub enum Injection {
    /// Set these bits in the axis error, which its next heartbeat reports.
    AxisError(u32),
    MuteEstimates,
    MuteHeartbeats,
}

struct Queued {
    frame: Frame,
    seq: u64,
    from_host: bool,
    queued_at: Instant,
}

#[derive(Default)]
struct Bus {
    pending: Vec<Queued>,
    inflight: Option<(Instant, Queued)>,
    /// When the bus next picks a pending frame (set whenever it is idle with something to send).
    start: Option<Instant>,
    frames: u64,
    bits: u64,
}

struct Listener {
    bus: usize,
    frames: VecDeque<(u64, Frame, Instant)>,
}

struct Drive {
    axis: Axis,
    bus: usize,
    estimates: Tick,
    heartbeats: Tick,
    /// Get_Iq stream, started by the host's write of the rate parameter.
    iq: Option<Tick>,
    /// (estimates, heartbeats) silenced.
    muted: (bool, bool),
    position: f64,
    velocity: f64,
    /// Time the plant state is valid for.
    at: Instant,
    estop_at: Option<Instant>,
}

impl Drive {
    /// Integrates the plant under the axis's current torque up to `to`.
    fn advance(&mut self, to: Instant, (inertia, damping): (f64, f64)) {
        while self.at < to {
            let dt = to.saturating_duration_since(self.at).min(PLANT_STEP);
            let s = dt.as_secs_f64();
            self.position += self.velocity * s;
            self.velocity += (self.axis.torque_nm - damping * self.velocity) / inertia * s;
            self.at += dt;
        }
    }
}

struct World {
    now: Instant,
    budget: BusBudget,
    cfg: SimOdriveConfig,
    /// (inertia, damping) of every axis.
    plant: (f64, f64),
    rng: u64,
    seq: u64,
    delivered: u64,
    buses: Vec<Bus>,
    listeners: Vec<Listener>,
    drives: Vec<Drive>,
    injections: Vec<(Instant, usize, Injection)>,
    /// Only the oldest host frame of a bus takes part in arbitration, as in a transmit queue that sends in order.
    host_fifo: bool,
    /// Every frame takes the worst-case stuffed time the queuing analysis assumes, not its exact bit pattern.
    worst_case_frames: bool,
    /// Longest a host frame took from being queued to crossing its bus.
    worst_host_wait: Duration,
}

impl World {
    fn enqueue(&mut self, bus: usize, frame: Frame, from_host: bool) {
        self.seq += 1;
        let b = &mut self.buses[bus];
        b.pending.push(Queued {
            frame,
            seq: self.seq,
            from_host,
            queued_at: self.now,
        });
        if b.inflight.is_none() && b.start.is_none() {
            b.start = Some(self.now);
        }
    }

    fn next_event(&self) -> Option<Instant> {
        let buses = self.buses.iter().flat_map(|b| {
            b.inflight
                .as_ref()
                .map(|(end, _)| *end)
                .into_iter()
                .chain(b.start)
        });
        let drives = self
            .drives
            .iter()
            .flat_map(|d| {
                [
                    Some(d.estimates.at),
                    Some(d.heartbeats.at),
                    d.iq.as_ref().map(|t| t.at),
                ]
            })
            .flatten();
        buses
            .chain(drives)
            .chain(self.injections.iter().map(|i| i.0))
            .min()
    }

    /// Runs everything due at `t`, in the fixed order of the module docs.
    fn fire(&mut self, t: Instant) {
        self.now = t;
        for bus in 0..self.buses.len() {
            if self.buses[bus]
                .inflight
                .as_ref()
                .is_some_and(|(end, _)| *end == t)
            {
                self.arrive(bus);
            }
        }
        for drive in 0..self.drives.len() {
            self.tick(drive);
        }
        while let Some(i) = self.injections.iter().position(|i| i.0 <= t) {
            let (_, axis, what) = self.injections.swap_remove(i);
            self.inject(axis, what);
        }
        for bus in 0..self.buses.len() {
            if self.buses[bus].start == Some(t) {
                self.start(bus);
            }
        }
    }

    /// The frame on `bus` has fully crossed it: drives act on the host's, the host hears the drives'.
    fn arrive(&mut self, bus: usize) {
        let b = &mut self.buses[bus];
        let Some((_, sent)) = b.inflight.take() else {
            return;
        };
        b.start = (!b.pending.is_empty()).then_some(self.now);
        if sent.from_host {
            self.worst_host_wait = self.worst_host_wait.max(self.now - sent.queued_at);
            self.host_frame(bus, &sent.frame);
            return;
        }
        self.delivered += 1;
        for l in self.listeners.iter_mut().filter(|l| l.bus == bus) {
            if l.frames.len() == LISTENER_CAPACITY {
                l.frames.pop_front();
            }
            l.frames.push_back((self.delivered, sent.frame, self.now));
        }
    }

    fn host_frame(&mut self, bus: usize, frame: &Frame) {
        let (now, plant) = (self.now, self.plant);
        let Some((node, msg)) = decode_host(frame) else {
            return;
        };
        if let Some(d) = self
            .drives
            .iter_mut()
            .find(|d| d.axis.node == node && d.bus == bus)
        {
            d.advance(now, plant);
            if msg == HostMsg::GetVersion {
                let (hw, fw, unreleased) = self.cfg.version;
                self.enqueue(bus, encode_version(node, hw, fw, unreleased), false);
            } else if let HostMsg::WriteParam { endpoint, value } = msg {
                if self.cfg.iq_endpoint == Some(endpoint) {
                    d.iq = (value > 0)
                        .then(|| Tick::new(Duration::from_millis(u64::from(value)), now));
                }
            } else if d.axis.on_host(msg) == Reaction::Estop {
                d.estop_at.get_or_insert(now);
            }
        }
    }

    /// Emits the periodic frames of drive `i` that are due, then schedules the next ones.
    fn tick(&mut self, i: usize) {
        let (now, cfg, plant) = (self.now, self.cfg, self.plant);
        let d = &mut self.drives[i];
        let (bus, node) = (d.bus, d.axis.node);
        let mut out = [None; 3];
        if d.estimates.at == now {
            if !d.muted.0 && uniform(&mut self.rng) >= cfg.drop_probability {
                d.advance(now, plant);
                out[0] = Some(encode_estimates(
                    node,
                    (d.position / TAU) as f32,
                    (d.velocity / TAU) as f32,
                ));
            }
            d.estimates.advance(cfg.delay(&mut self.rng));
        }
        if d.heartbeats.at == now {
            if !d.muted.1 && uniform(&mut self.rng) >= cfg.drop_probability {
                out[1] = Some(encode_heartbeat(node, d.axis.error, d.axis.state));
            }
            d.heartbeats.advance(cfg.delay(&mut self.rng));
        }
        if let Some(iq) = d.iq.as_mut().filter(|t| t.at == now) {
            // One ampere per N m: the simulated drive's torque constant.
            let amps = d.axis.torque_nm as f32;
            out[2] = Some(encode_iq(node, amps, amps));
            iq.advance(cfg.delay(&mut self.rng));
        }
        for frame in out.into_iter().flatten() {
            self.enqueue(bus, frame, false);
        }
    }

    fn inject(&mut self, axis: usize, what: Injection) {
        let (now, plant) = (self.now, self.plant);
        let d = &mut self.drives[axis];
        match what {
            Injection::AxisError(bits) => {
                d.advance(now, plant);
                d.axis.error |= bits;
                d.axis.idle_if_faulted();
            }
            Injection::MuteEstimates => d.muted.0 = true,
            Injection::MuteHeartbeats => d.muted.1 = true,
        }
    }

    /// The bus wins arbitration for the lowest id among what is pending and occupies itself for that frame's exact bits.
    fn start(&mut self, bus: usize) {
        let now = self.now;
        let b = &mut self.buses[bus];
        b.start = None;
        let oldest_host = b
            .pending
            .iter()
            .filter(|q| q.from_host)
            .map(|q| q.seq)
            .min();
        let eligible = |q: &Queued| !self.host_fifo || !q.from_host || Some(q.seq) == oldest_host;
        let Some(winner) = (0..b.pending.len())
            .filter(|&i| eligible(&b.pending[i]))
            .min_by_key(|&i| (b.pending[i].frame.arbitration_key(), b.pending[i].seq))
        else {
            return;
        };
        let sent = b.pending.swap_remove(winner);
        let bits = self.budget.wire_bits(&sent.frame);
        b.frames += 1;
        b.bits += bits;
        let time = if self.worst_case_frames {
            Duration::from_secs_f64(
                self.budget
                    .equivalent_bits_for(sent.frame.len, sent.frame.extended)
                    / f64::from(self.budget.bitrate_bps),
            )
        } else {
            self.budget.wire_time(&sent.frame)
        };
        b.inflight = Some((now + time, sent));
    }

    fn take(&mut self, buses: &[SimBus]) -> Option<Arrival> {
        let (bus, listener) = buses
            .iter()
            .enumerate()
            .filter_map(|(i, b)| Some((i, b.listener?)))
            .min_by_key(|&(_, l)| self.listeners[l].frames.front().map_or(u64::MAX, |f| f.0))?;
        let (_, frame, at) = self.listeners[listener].frames.pop_front()?;
        Some(Arrival { frame, at, bus })
    }

    fn run_until(&mut self, t: Instant) {
        while let Some(next) = self.next_event().filter(|&e| e <= t) {
            self.fire(next);
        }
        self.now = self.now.max(t);
    }
}

/// The simulated world: cheap to clone, every clone sharing one clock, one set of buses and one set of drives.
#[derive(Clone)]
pub struct SimWorld(Rc<RefCell<World>>);

impl SimWorld {
    /// `nodes[i]` is axis `i`'s node id and `bus_of[i]` its bus; `cfg` gives the drives' periods, jitter, drop probability and
    /// seed. Each axis starts at a seeded phase of its periods, as independent drives do.
    pub fn new(
        buses: usize,
        budget: BusBudget,
        bus_of: &[u8],
        nodes: &[u8],
        cfg: SimOdriveConfig,
        plant: (f64, f64),
    ) -> Self {
        let now = Instant::now();
        let mut rng = cfg.seed | 1;
        let phase = |rng: &mut u64| if cfg.aligned { 0.0 } else { uniform(rng) };
        let drives = nodes
            .iter()
            .zip(bus_of)
            .map(|(&node, &bus)| Drive {
                axis: Axis::new(node),
                bus: usize::from(bus),
                estimates: Tick::new(
                    cfg.estimate_period,
                    now + cfg.estimate_period.mul_f64(phase(&mut rng)),
                ),
                heartbeats: Tick::new(
                    cfg.heartbeat_period,
                    now + cfg.heartbeat_period.mul_f64(phase(&mut rng)),
                ),
                iq: None,
                muted: (false, false),
                position: 0.0,
                velocity: 0.0,
                at: now,
                estop_at: None,
            })
            .collect();
        Self(Rc::new(RefCell::new(World {
            now,
            budget,
            cfg,
            plant,
            rng,
            seq: 0,
            delivered: 0,
            buses: (0..buses).map(|_| Bus::default()).collect(),
            listeners: Vec::new(),
            drives,
            injections: Vec::new(),
            host_fifo: false,
            worst_case_frames: false,
            worst_host_wait: Duration::ZERO,
        })))
    }

    /// Host frames leave in the order they were queued (one at a time per bus) instead of competing by id.
    pub fn with_host_fifo(self) -> Self {
        self.0.borrow_mut().host_fifo = true;
        self
    }

    /// Charges every frame its worst-case stuffed time instead of its exact bit pattern, so a run is comparable with the analysis.
    pub fn with_worst_case_frames(self) -> Self {
        self.0.borrow_mut().worst_case_frames = true;
        self
    }

    /// The longest any host frame took from being queued to crossing its bus.
    pub fn worst_host_wait(&self) -> Duration {
        self.0.borrow().worst_host_wait
    }

    /// A host-side endpoint on `bus`: it sends to the drives and, if `listen`, hears what they send from now on.
    pub fn endpoint(&self, bus: usize, listen: bool) -> SimBus {
        let mut w = self.0.borrow_mut();
        let listener = listen.then(|| {
            w.listeners.push(Listener {
                bus,
                frames: VecDeque::with_capacity(LISTENER_CAPACITY),
            });
            w.listeners.len() - 1
        });
        SimBus {
            world: self.clone(),
            bus,
            listener,
        }
    }

    /// Applies `what` to `axis` at virtual time `at` (not earlier than now).
    pub fn schedule(&self, at: Instant, axis: usize, what: Injection) {
        let mut w = self.0.borrow_mut();
        assert!(at >= w.now, "a fault cannot be scheduled in the past");
        w.injections.push((at, axis, what));
    }

    pub fn run_until(&self, t: Instant) {
        self.0.borrow_mut().run_until(t);
    }

    /// When each axis received an Estop frame.
    pub fn estop_times(&self) -> Vec<Option<Instant>> {
        self.0.borrow().drives.iter().map(|d| d.estop_at).collect()
    }

    /// Frames and exact bits each bus has carried so far.
    pub fn traffic(&self) -> Vec<(u64, u64)> {
        self.0
            .borrow()
            .buses
            .iter()
            .map(|b| (b.frames, b.bits))
            .collect()
    }
}

impl Clock for SimWorld {
    fn now(&self) -> Instant {
        self.0.borrow().now
    }

    fn sleep_until(&self, deadline: Instant, _spin_tail: Duration) {
        self.run_until(deadline);
    }
}

/// A host's view of one simulated bus, for [`CanSensor`](super::CanSensor) and [`CanMotor`](super::CanMotor).
pub struct SimBus {
    world: SimWorld,
    bus: usize,
    listener: Option<usize>,
}

impl FrameBus for SimBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError> {
        self.world.0.borrow_mut().enqueue(self.bus, *frame, true);
        Ok(())
    }

    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        Ok(Self::recv_many_stamped(std::slice::from_mut(self), timeout)?.map(|a| (a.frame, a.at)))
    }

    /// Waits in virtual time: runs the world until a frame reaches one of `buses` or `timeout` has passed; the frame's arrival is when the bus finished carrying it.
    fn recv_many_stamped(
        buses: &mut [Self],
        timeout: Duration,
    ) -> Result<Option<Arrival>, IoError> {
        let Some(first) = buses.first() else {
            return Ok(None);
        };
        let mut w = first.world.0.borrow_mut();
        let deadline = w.now + timeout;
        loop {
            if let Some(arrival) = w.take(buses) {
                return Ok(Some(arrival));
            }
            match w.next_event().filter(|&e| e <= deadline) {
                Some(next) => w.fire(next),
                None => {
                    w.now = w.now.max(deadline);
                    return Ok(None);
                }
            }
        }
    }

    fn now(&self) -> Instant {
        self.world.now()
    }
}
