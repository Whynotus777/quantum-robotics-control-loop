//! Simulated ODrive CANSimple axes on any frame bus, or spread over several (one thread around the existing plant that answers host frames and emits encoder estimates and heartbeats per axis at ODrive rates), so the real codec and loop are exercised end to end with jitter, dropped frames and per-axis faults and no hardware.
//!
//! Each axis follows the documented state machine: it powers up in idle and velocity control, applies torque
//! commands only in closed loop with the torque control mode, goes idle on any axis error, latches an e-stop until
//! Clear_Errors, and reports errors in its next heartbeat. With 'tracking' set, a position or velocity input in the matching
//! control mode is followed by the drive's own loop (a second-order position and a first-order velocity response of a
//! configured bandwidth, with torque and speed limits) and the encoder estimates report the result; without it those inputs
//! are ignored and the host loop commands torque. Axes are independent: an error or an
//! Estop on one leaves the others running. All axes share one thread and one send time per period, so their frames
//! leave in bursts and the bus's arbitration is not modelled (see `bus_load`).

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use super::odrive::{
    decode_host, encode_error, encode_estimates, encode_heartbeat, encode_version, AxisState,
    HostMsg, ESTOP_REQUESTED,
};
use super::{Frame, FrameBus};
use crate::rt::{self, RtConfig};
use crate::sim::{SharedMotor, SimMotor, SimSensor};
use crate::traits::{MotorOutput, SensorInput};

const TAU: f64 = std::f64::consts::TAU;
const CONTROL_TORQUE: u32 = 1;
const CONTROL_VELOCITY: u32 = 2;
const CONTROL_POSITION: u32 = 3;
/// Longest the node sleeps, so injected faults take effect promptly.
const POLL: Duration = Duration::from_millis(1);

/// The simulated drive's own position and velocity loops.
#[derive(Debug, Clone, Copy)]
pub struct Tracking {
    /// Closed-loop bandwidth: position is critically damped at this frequency, velocity is first order at it.
    pub bandwidth_hz: f64,
    /// The drive never commands more torque than this (N m).
    pub torque_limit_nm: f64,
    /// The drive adds no torque in the direction of motion beyond this speed (rad/s).
    pub velocity_limit_rad_s: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct SimOdriveConfig {
    /// Get_Encoder_Estimates period (ODrive default 10 ms).
    pub estimate_period: Duration,
    /// Heartbeat period (ODrive default 100 ms).
    pub heartbeat_period: Duration,
    /// Each periodic frame is sent up to this long after its nominal time.
    pub jitter: Duration,
    /// Probability that a periodic frame is additionally late, by up to `late_delay`.
    pub late_probability: f64,
    pub late_delay: Duration,
    /// Probability that a periodic frame is lost on the bus.
    pub drop_probability: f64,
    pub seed: u64,
    /// The flat-endpoint id the simulated drive treats as `iq_msg_rate_ms` (none: Get_Iq is never sent).
    pub iq_endpoint: Option<u16>,
    /// The flat-endpoint ids the simulated drive treats as 'enable_watchdog' and 'watchdog_timeout' (none: writes to them are ignored). An enabled watchdog that is not fed by a Set_Input message or Set_Axis_State within the timeout drops the axis out of closed loop with WATCHDOG_TIMER_EXPIRED, as the drive does.
    pub watchdog_endpoints: Option<(u16, u16)>,
    /// What the simulated drive reports to Get_Version: hardware version, firmware version and unreleased flag.
    pub version: ([u8; 3], [u8; 3], u8),
    /// Every drive starts all its periodic frames at the same instant instead of at a seeded phase: the critical instant of the queuing analysis.
    pub aligned: bool,
    /// Real-time scheduling for the drive thread, which stands in for hardware that never waits for the host's scheduler.
    pub rt: Option<RtConfig>,
    /// An index search that finds the index this long after it was requested (none: it never finishes unless the test calls 'finish_index_search').
    pub index_search: Option<Duration>,
    /// The plant angle (rad) of the encoder's index pulse: a finished search leaves the axis there (none: the axis stays where it is).
    pub index_at_rad: Option<f64>,
    /// A hard stop for every axis at this plant angle (rad), above which no axis can turn.
    pub hard_stop_at_rad: Option<f64>,
    /// Coulomb friction (from this plant angle in rad, of this many N m) on every axis.
    pub friction: Option<(f64, f64)>,
    /// The drive's own current limit, as torque (N m): it never applies more, whatever the host commands.
    pub current_limit_nm: Option<f64>,
    /// The drive's position and velocity loops (none: those inputs are ignored).
    pub tracking: Option<Tracking>,
    /// False: the drive never answers Get_Version (an old firmware or a fault), as the firmware gate must handle.
    pub answers_version: bool,
}

impl Default for SimOdriveConfig {
    fn default() -> Self {
        Self {
            estimate_period: Duration::from_millis(10),
            heartbeat_period: Duration::from_millis(100),
            jitter: Duration::ZERO,
            late_probability: 0.0,
            late_delay: Duration::ZERO,
            drop_probability: 0.0,
            seed: 1,
            iq_endpoint: None,
            watchdog_endpoints: None,
            version: ([4, 4, 58], [0, 6, 12], 0),
            aligned: false,
            rt: None,
            index_search: None,
            index_at_rad: None,
            hard_stop_at_rad: None,
            friction: None,
            current_limit_nm: None,
            tracking: None,
            answers_version: true,
        }
    }
}

impl SimOdriveConfig {
    /// The same node running `factor` times faster, to compress a long run into less wall time.
    pub fn compressed(mut self, factor: f64) -> Self {
        self.estimate_period = self.estimate_period.div_f64(factor);
        self.heartbeat_period = self.heartbeat_period.div_f64(factor);
        self.jitter = self.jitter.div_f64(factor);
        self.late_delay = self.late_delay.div_f64(factor);
        self
    }

    /// A drive with firmware timing noise: 1 ms of jitter on every periodic frame (the cyclic rates are set in whole
    /// milliseconds) and 0.5 % of frames a further 0 to 3 ms late. ODrive publishes no timing spec for its cyclic CAN
    /// messages, so both figures are assumptions, not measurements; they are set once here and not tuned to any result.
    pub fn with_firmware_jitter(mut self) -> Self {
        self.jitter = Duration::from_millis(1);
        self.late_probability = 0.005;
        self.late_delay = Duration::from_millis(3);
        self
    }

    /// How long after its nominal time the next periodic frame goes out; draws one random number, or three for a late frame.
    pub(crate) fn delay(&self, rng: &mut u64) -> Duration {
        let mut delay = self.jitter.mul_f64(uniform(rng));
        if self.late_probability > 0.0 && uniform(rng) < self.late_probability {
            delay += self.late_delay.mul_f64(uniform(rng));
        }
        delay
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SimOdriveStats {
    pub estimates_sent: u64,
    pub heartbeats_sent: u64,
    pub frames_dropped: u64,
    pub torque_commands_applied: u64,
}

struct Shared {
    stop: AtomicBool,
    /// Bit i set: axis i sends no heartbeats.
    mute_heartbeats: AtomicU64,
    /// Bit i set: axis i sends no encoder estimates.
    mute_estimates: AtomicU64,
    injected_error: Vec<AtomicU32>,
    /// Bit i set: axis i's index search has found the index.
    finish_search: AtomicU64,
    /// Bit i set: axis i's encoder index is gone (a cut wire, a missing pulse), so its search never ends.
    index_lost: AtomicU64,
    /// Bit i set: axis i has completed an index search.
    index_found: AtomicU64,
    estop_at: Mutex<Vec<Option<Instant>>>,
    estimates: AtomicU64,
    heartbeats: AtomicU64,
    dropped: AtomicU64,
    applied: AtomicU64,
    /// Position and velocity inputs the drives' own loops took up.
    followed: AtomicU64,
    /// Watchdog expiries so far (an enabled watchdog that timed out on an axis in closed loop).
    watchdog_trips: AtomicU64,
    /// Bit i set once axis i has sent an estimate (first word) and a heartbeat (second).
    reported: [AtomicU64; 2],
    /// Per axis, the longest gap between consecutive frames it sent.
    send_gaps: Mutex<Vec<SendGap>>,
}

fn set_bit(mask: &AtomicU64, axis: usize, on: bool) {
    let bit = 1u64 << axis;
    if on {
        mask.fetch_or(bit, Relaxed);
    } else {
        mask.fetch_and(!bit, Relaxed);
    }
}

/// Handle to running simulated axes; dropping it stops the thread.
pub struct SimOdrive {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl SimOdrive {
    /// Starts one axis per joint of `plant` (node ids `nodes`) on `bus`.
    pub fn spawn<B, const N: usize>(
        bus: B,
        nodes: [u8; N],
        plant: Arc<Mutex<SimMotor<N>>>,
        cfg: SimOdriveConfig,
    ) -> Self
    where
        B: FrameBus + Send + 'static,
    {
        Self::spawn_sharded(vec![bus], [0; N], nodes, plant, cfg)
    }

    /// Starts the axes on several buses, joint `j` on `buses[bus_of[j]]`. One thread serves all of them, so the buses are not
    /// independent timelines: a host-side scheduling stall hits every drive at once, as a stalled host does, instead of one bus at a time.
    pub fn spawn_sharded<B, const N: usize>(
        buses: Vec<B>,
        bus_of: [u8; N],
        nodes: [u8; N],
        plant: Arc<Mutex<SimMotor<N>>>,
        cfg: SimOdriveConfig,
    ) -> Self
    where
        B: FrameBus + Send + 'static,
    {
        if let (Some((from, nm)), Ok(mut p)) = (cfg.friction, plant.lock()) {
            (0..N).for_each(|i| p.set_friction(i, from, nm));
        }
        if let (Some(wall), Ok(mut p)) = (cfg.hard_stop_at_rad, plant.lock()) {
            (0..N).for_each(|i| p.set_wall(i, wall));
        }
        let shared = Arc::new(Shared {
            stop: AtomicBool::new(false),
            mute_heartbeats: AtomicU64::new(0),
            mute_estimates: AtomicU64::new(0),
            injected_error: (0..N).map(|_| AtomicU32::new(0)).collect(),
            finish_search: AtomicU64::new(0),
            index_lost: AtomicU64::new(0),
            index_found: AtomicU64::new(0),
            estop_at: Mutex::new(vec![None; N]),
            estimates: AtomicU64::new(0),
            heartbeats: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            applied: AtomicU64::new(0),
            followed: AtomicU64::new(0),
            watchdog_trips: AtomicU64::new(0),
            reported: [AtomicU64::new(0), AtomicU64::new(0)],
            send_gaps: Mutex::new((0..N).map(|_| SendGap::default()).collect()),
        });
        let thread = thread::spawn({
            let shared = shared.clone();
            move || Node::new(buses, bus_of, nodes, plant, cfg, shared).run()
        });
        Self {
            shared,
            thread: Some(thread),
        }
    }

    /// Per axis, the longest gap in microseconds between consecutive frames it sent (estimates and heartbeats), not counting stretches where either was muted.
    pub fn max_send_gap_us(&self) -> Vec<u64> {
        self.shared
            .send_gaps
            .lock()
            .expect("send_gaps")
            .iter()
            .map(SendGap::max_us)
            .collect()
    }

    /// Whether every axis has sent at least one encoder estimate and one heartbeat, so a host that starts judging now sees all of them.
    pub fn all_reported(&self) -> bool {
        let all = u64::MAX >> (64 - self.shared.injected_error.len());
        self.shared.reported.iter().all(|r| r.load(Relaxed) == all)
    }

    /// Raises `bits` in axis `axis`'s error word: it idles at once and its next heartbeat reports the error.
    /// Axis 'axis' loses its encoder index: from now on its searches never find it.
    pub fn lose_index(&self, axis: usize) {
        self.shared.index_lost.fetch_or(1 << axis, Relaxed);
    }

    /// Whether axis 'axis' has completed an index search.
    pub fn index_found(&self, axis: usize) -> bool {
        self.shared.index_found.load(Relaxed) & (1 << axis) != 0
    }

    /// Axis 'axis' finds its encoder index: a searching axis returns to idle, as the drive does. Never calling this is a search that never ends.
    pub fn finish_index_search(&self, axis: usize) {
        self.shared.finish_search.fetch_or(1 << axis, Relaxed);
    }

    pub fn inject_axis_error(&self, axis: usize, bits: u32) {
        self.shared.injected_error[axis].fetch_or(bits, Relaxed);
    }

    /// Stops (or resumes) the encoder estimates of `axis` while its heartbeats keep flowing, like a dead encoder feed.
    pub fn mute_estimates(&self, axis: usize, mute: bool) {
        set_bit(&self.shared.mute_estimates, axis, mute);
    }

    /// Stops (or resumes) the heartbeats of `axis` while its encoder estimates keep flowing, like a drive whose heartbeat producer died.
    pub fn mute_heartbeats(&self, axis: usize, mute: bool) {
        set_bit(&self.shared.mute_heartbeats, axis, mute);
    }

    /// When the latest Estop frame reached the earliest axis.
    pub fn estop_received_at(&self) -> Option<Instant> {
        self.estop_times().into_iter().flatten().min()
    }

    /// When the latest Estop frame reached each axis.
    pub fn estop_times(&self) -> Vec<Option<Instant>> {
        self.shared.estop_at.lock().expect("estop_at").clone()
    }

    /// How many times a watchdog expired so far.
    /// Position and velocity inputs taken up so far, by any axis (one per host frame): how far into a streamed move the drives are.
    pub fn targets_followed(&self) -> u64 {
        self.shared.followed.load(Relaxed)
    }

    pub fn watchdog_trips(&self) -> u64 {
        self.shared.watchdog_trips.load(Relaxed)
    }

    pub fn stats(&self) -> SimOdriveStats {
        SimOdriveStats {
            estimates_sent: self.shared.estimates.load(Relaxed),
            heartbeats_sent: self.shared.heartbeats.load(Relaxed),
            frames_dropped: self.shared.dropped.load(Relaxed),
            torque_commands_applied: self.shared.applied.load(Relaxed),
        }
    }
}

impl Drop for SimOdrive {
    fn drop(&mut self) {
        self.shared.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Uniform in [0, 1) from xorshift64*, so a seed reproduces the same bus behavior.
pub(crate) fn uniform(state: &mut u64) -> f64 {
    *state ^= *state >> 12;
    *state ^= *state << 25;
    *state ^= *state >> 27;
    (state.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
}

/// A periodic emission: nominal grid time plus a random per-frame delay.
pub(crate) struct Tick {
    pub(crate) at: Instant,
    period: Duration,
    grid: Instant,
}

impl Tick {
    pub(crate) fn new(period: Duration, now: Instant) -> Self {
        Self {
            period,
            grid: now,
            at: now,
        }
    }

    pub(crate) fn advance(&mut self, delay: Duration) {
        self.grid += self.period;
        self.at = self.grid + delay;
    }
}

/// What a host frame changed in an axis, for the owner to act on.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Reaction {
    Nothing,
    /// A torque command was applied.
    Torque,
    /// A position or velocity target was set.
    Target,
    /// The axis dropped out of closed loop.
    Idled,
    Estop,
}

/// What the drive's own loop is following.
#[derive(Clone, Copy)]
enum Target {
    Position { rad: f64, velocity_rad_s: f64 },
    Velocity { rad_s: f64 },
}

/// One drive's CANSimple state machine, shared by the threaded node and the simulated-time world.
pub(crate) struct Axis {
    pub(crate) node: u8,
    pub(crate) state: AxisState,
    pub(crate) error: u32,
    control_mode: u32,
    pub(crate) torque_nm: f64,
    target: Option<Target>,
}

impl Axis {
    pub(crate) const fn new(node: u8) -> Self {
        Self {
            node,
            state: AxisState::Idle,
            error: 0,
            control_mode: CONTROL_VELOCITY,
            torque_nm: 0.0,
            target: None,
        }
    }

    /// The torque the drive's loop commands for its target on a joint at 'position_rad' moving at 'velocity_rad_s' (inertia kg m^2, damping N m s/rad): the response of 'trk', cancelling the plant's damping, within its limits.
    fn tracking_torque(
        &self,
        trk: &Tracking,
        position_rad: f64,
        velocity_rad_s: f64,
        inertia: f64,
        damping: f64,
    ) -> Option<f64> {
        let w = TAU * trk.bandwidth_hz;
        let accel = match self.target? {
            Target::Position {
                rad,
                velocity_rad_s: ff,
            } => w * w * (rad - position_rad) + 2.0 * w * (ff - velocity_rad_s),
            Target::Velocity { rad_s } => w * (rad_s - velocity_rad_s),
        };
        let nm = (inertia * accel + damping * velocity_rad_s)
            .clamp(-trk.torque_limit_nm, trk.torque_limit_nm);
        let past = velocity_rad_s.abs() >= trk.velocity_limit_rad_s && nm * velocity_rad_s > 0.0;
        Some(if past { 0.0 } else { nm })
    }

    /// An axis with an error drops out of closed loop and stops driving torque.
    pub(crate) fn idle_if_faulted(&mut self) -> bool {
        let faulted = self.error != 0;
        if faulted {
            self.state = AxisState::Idle;
            self.torque_nm = 0.0;
            self.target = None;
        }
        faulted
    }

    pub(crate) fn on_host(&mut self, msg: HostMsg) -> Reaction {
        match msg {
            HostMsg::Torque(nm)
                if self.state == AxisState::ClosedLoopControl
                    && self.control_mode == CONTROL_TORQUE =>
            {
                self.torque_nm = nm;
                Reaction::Torque
            }
            HostMsg::Position {
                turns,
                velocity_ff_turns_per_s,
                ..
            } if self.state == AxisState::ClosedLoopControl
                && self.control_mode == CONTROL_POSITION =>
            {
                self.target = Some(Target::Position {
                    rad: turns * TAU,
                    velocity_rad_s: velocity_ff_turns_per_s * TAU,
                });
                Reaction::Target
            }
            HostMsg::Velocity { turns_per_s, .. }
                if self.state == AxisState::ClosedLoopControl
                    && self.control_mode == CONTROL_VELOCITY =>
            {
                self.target = Some(Target::Velocity {
                    rad_s: turns_per_s * TAU,
                });
                Reaction::Target
            }
            HostMsg::SetControllerMode { control_mode, .. } => {
                self.control_mode = control_mode;
                self.target = None;
                Reaction::Nothing
            }
            HostMsg::SetAxisState(state) => {
                self.state = match state {
                    s if self.error != 0 || s == AxisState::Idle as u32 => AxisState::Idle,
                    s if s == AxisState::ClosedLoopControl as u32 => AxisState::ClosedLoopControl,
                    s if s == AxisState::EncoderIndexSearch as u32 => AxisState::EncoderIndexSearch,
                    _ => AxisState::Idle,
                };
                self.torque_nm = 0.0;
                self.target = None;
                if self.state == AxisState::Idle {
                    self.torque_nm = 0.0;
                    return Reaction::Idled;
                }
                Reaction::Nothing
            }
            HostMsg::Estop => {
                self.error |= ESTOP_REQUESTED;
                self.idle_if_faulted();
                Reaction::Estop
            }
            HostMsg::ClearErrors => {
                self.error = 0;
                Reaction::Nothing
            }
            _ => Reaction::Nothing,
        }
    }
}

/// The flat-endpoint ids of 'enable_watchdog' and 'watchdog_timeout' on the simulated drive. SIM ONLY: invented for the simulation, they are not any real ODrive build's ids.
pub const SIM_WATCHDOG_ENDPOINTS: (u16, u16) = (60001, 60002);

/// The flat-endpoint id the simulated drive treats as 'iq_msg_rate_ms' when a test sets it in the config, and its torque per amp (N m/A). SIM ONLY.
pub const SIM_IQ_ENDPOINT: u16 = 60003;
pub const SIM_NM_PER_AMP: f64 = 0.1;

/// The 'flat_endpoints.json' of the simulated drive, in the format ODrive publishes for each build (its default version, the two watchdog parameters and the Get_Iq rate). SIM ONLY: the ids are [SIM_WATCHDOG_ENDPOINTS]; a real drive needs the file of its own build.
pub fn sim_flat_endpoints_json() -> String {
    let (enable, timeout) = SIM_WATCHDOG_ENDPOINTS;
    let (hw, fw, _) = SimOdriveConfig::default().version;
    let dotted = |v: [u8; 3]| format!("{}.{}.{}", v[0], v[1], v[2]);
    serde_json::json!({
        "_comment": "SIM ONLY: generated for the simulated ODrive, not a real build's endpoint ids",
        "fw_version": dotted(fw),
        "hw_version": dotted(hw),
        "endpoints": {
            "axis0.config.enable_watchdog": {"id": enable, "type": "bool"},
            "axis0.config.watchdog_timeout": {"id": timeout, "type": "float"},
            "axis0.config.can.iq_msg_rate_ms": {"id": SIM_IQ_ENDPOINT, "type": "uint32"},
        },
    })
    .to_string()
}

/// ODrive.Error.WATCHDOG_TIMER_EXPIRED.
const WATCHDOG_EXPIRED: u32 = 0x0100_0000;

/// One axis's watchdog: whether it is enabled, its timeout and when it was last fed.
#[derive(Clone, Copy, Default)]
struct Dog {
    enabled: bool,
    timeout: Duration,
    fed: Option<Instant>,
}

struct Node<B, const N: usize> {
    dogs: [Dog; N],
    /// When each axis entered its index search.
    searching_since: [Option<Instant>; N],
    /// The Get_Iq stream, once the host has set its rate.
    iq: Option<Tick>,
    buses: Vec<B>,
    bus_of: [u8; N],
    axes: [Axis; N],
    motor: SharedMotor<N>,
    sensor: SimSensor<N>,
    cfg: SimOdriveConfig,
    shared: Arc<Shared>,
    rng: u64,
}

impl<B: FrameBus, const N: usize> Node<B, N> {
    fn new(
        buses: Vec<B>,
        bus_of: [u8; N],
        nodes: [u8; N],
        plant: Arc<Mutex<SimMotor<N>>>,
        cfg: SimOdriveConfig,
        shared: Arc<Shared>,
    ) -> Self {
        Self {
            buses,
            bus_of,
            axes: nodes.map(Axis::new),
            dogs: [Dog::default(); N],
            searching_since: [None; N],
            iq: None,
            motor: SharedMotor(plant.clone()),
            sensor: SimSensor::new(plant),
            rng: cfg.seed | 1,
            cfg,
            shared,
        }
    }

    fn rand(&mut self) -> f64 {
        uniform(&mut self.rng)
    }

    fn run(mut self) {
        if let Some(rt) = self.cfg.rt {
            rt::enter(&rt);
        }
        let start = Instant::now();
        let mut estimates = Tick::new(self.cfg.estimate_period, start);
        let mut heartbeats = Tick::new(self.cfg.heartbeat_period, start);
        while !self.shared.stop.load(Relaxed) {
            self.apply_injected_errors();
            self.apply_finished_searches();
            self.expire_watchdogs();
            let now = Instant::now();
            let wait = estimates
                .at
                .min(heartbeats.at)
                .saturating_duration_since(now)
                .min(POLL);
            let mut next = B::recv_many(&mut self.buses, wait);
            self.track();
            // Handle everything queued before reporting state, so a heartbeat never lags a command already received.
            while let Ok(Some(frame)) = next {
                self.handle(&frame);
                next = B::recv_many(&mut self.buses, Duration::ZERO);
            }
            let now = Instant::now();
            if now >= estimates.at {
                self.emit_estimates();
                estimates.advance(self.cfg.delay(&mut self.rng));
            }
            if now >= heartbeats.at {
                self.emit_heartbeats();
                heartbeats.advance(self.cfg.delay(&mut self.rng));
            }
            let iq_due = self.iq.as_mut().is_some_and(|t| {
                let due = now >= t.at;
                if due {
                    t.advance(Duration::ZERO);
                }
                due
            });
            if iq_due {
                self.emit_iq();
            }
        }
    }

    /// An enabled, unfed watchdog drops its axis out of closed loop with an error.
    fn expire_watchdogs(&mut self) {
        let now = Instant::now();
        let mut any = false;
        for (axis, dog) in self.axes.iter_mut().zip(&self.dogs) {
            let late = dog.fed.is_some_and(|f| now.duration_since(f) > dog.timeout);
            if dog.enabled && late && axis.state == AxisState::ClosedLoopControl {
                self.shared.watchdog_trips.fetch_add(1, Relaxed);
                axis.error |= WATCHDOG_EXPIRED;
                any |= axis.idle_if_faulted();
            }
        }
        if any {
            self.drive();
        }
    }

    /// A searching axis returns to idle once the test finishes it or the configured search time has passed.
    fn apply_finished_searches(&mut self) {
        let now = Instant::now();
        for (i, axis) in self.axes.iter_mut().enumerate() {
            if axis.state != AxisState::EncoderIndexSearch {
                self.searching_since[i] = None;
                continue;
            }
            let since = *self.searching_since[i].get_or_insert(now);
            let timed = self
                .cfg
                .index_search
                .is_some_and(|d| now.duration_since(since) >= d);
            let told = self.shared.finish_search.fetch_and(!(1 << i), Relaxed) & (1 << i) != 0;
            let lost = self.shared.index_lost.load(Relaxed) & (1 << i) != 0;
            if (timed || told) && !lost {
                axis.state = AxisState::Idle;
                if let (Some(at), Ok(mut plant)) = (self.cfg.index_at_rad, self.motor.0.lock()) {
                    plant.place(i, at);
                }
                self.shared.index_found.fetch_or(1 << i, Relaxed);
            }
        }
    }

    fn apply_injected_errors(&mut self) {
        let mut any = false;
        for (axis, injected) in self.axes.iter_mut().zip(&self.shared.injected_error) {
            let bits = injected.swap(0, Relaxed);
            axis.error |= bits;
            any |= bits != 0;
        }
        if any {
            self.idle_faulted_axes();
        }
    }

    /// A faulted axis drops out of closed loop and stops driving torque.
    fn idle_faulted_axes(&mut self) {
        for axis in &mut self.axes {
            axis.idle_if_faulted();
        }
        self.drive();
    }

    /// Runs each axis's own position or velocity loop against the plant and applies the torques, as a drive does between host frames.
    fn track(&mut self) {
        let Some(trk) = self.cfg.tracking else {
            return;
        };
        if self
            .axes
            .iter()
            .all(|a| a.target.is_none() || a.state != AxisState::ClosedLoopControl)
        {
            return;
        }
        let Ok(s) = self.sensor.read() else {
            return;
        };
        let (inertia, damping) = self
            .motor
            .0
            .lock()
            .map_or((1.0, 0.0), |p| (p.inertia(), p.damping()));
        for (i, axis) in self.axes.iter_mut().enumerate() {
            if axis.state == AxisState::ClosedLoopControl {
                if let Some(nm) =
                    axis.tracking_torque(&trk, s.values[i], s.velocities[i], inertia, damping)
                {
                    axis.torque_nm = nm;
                }
            }
        }
        self.drive();
    }

    fn drive(&mut self) {
        let torques = std::array::from_fn(|i| self.applied_nm(i));
        let _ = self.motor.write(&torques);
    }

    fn handle(&mut self, frame: &Frame) {
        let Some((node, msg)) = decode_host(frame) else {
            return;
        };
        let Some(i) = self.axes.iter().position(|a| a.node == node) else {
            return;
        };
        let dead = |mask: &AtomicU64| (mask.load(Relaxed) >> i) & 1 == 1;
        if dead(&self.shared.mute_heartbeats) && dead(&self.shared.mute_estimates) {
            return; // a drive that went quiet entirely answers nothing either
        }
        if msg == HostMsg::GetError {
            let error = self.axes[i].error;
            let _ = self.buses[usize::from(self.bus_of[i])].send(&encode_error(node, error, error));
            return;
        }
        if msg == HostMsg::GetVersion {
            if !self.cfg.answers_version {
                return;
            }
            let (hw, fw, unreleased) = self.cfg.version;
            let _ = self.buses[usize::from(self.bus_of[i])]
                .send(&encode_version(node, hw, fw, unreleased));
            return;
        }
        if let (HostMsg::WriteParam { endpoint, value }, Some((enable, timeout))) =
            (msg, self.cfg.watchdog_endpoints)
        {
            let dog = &mut self.dogs[i];
            if endpoint == enable {
                dog.enabled = value != 0;
            } else if endpoint == timeout {
                dog.timeout = Duration::from_secs_f64(f64::from(f32::from_bits(value)));
            }
        }
        if let (HostMsg::WriteParam { endpoint, value }, Some(iq)) = (msg, self.cfg.iq_endpoint) {
            if endpoint == iq {
                self.iq = (value > 0)
                    .then(|| Tick::new(Duration::from_millis(u64::from(value)), Instant::now()));
            }
        }
        if matches!(
            msg,
            HostMsg::Torque(_)
                | HostMsg::Velocity { .. }
                | HostMsg::Position { .. }
                | HostMsg::SetAxisState(_)
        ) {
            self.dogs[i].fed = Some(Instant::now());
        }
        match self.axes[i].on_host(msg) {
            Reaction::Nothing => {}
            Reaction::Torque => {
                self.shared.applied.fetch_add(1, Relaxed);
                self.drive();
            }
            Reaction::Target => {
                self.shared.followed.fetch_add(1, Relaxed);
                self.track();
            }
            Reaction::Idled => self.drive(),
            Reaction::Estop => {
                self.shared.estop_at.lock().expect("estop_at")[i] = Some(Instant::now());
                self.drive();
            }
        }
    }

    fn lost(&mut self) -> bool {
        let lost = self.rand() < self.cfg.drop_probability;
        if lost {
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        lost
    }

    fn emit_estimates(&mut self) {
        let Ok(sample) = self.sensor.read() else {
            return;
        };
        let muted = self.shared.mute_estimates.load(Relaxed);
        for i in (0..N).filter(|i| (muted >> i) & 1 == 0) {
            if !self.lost() {
                let frame = encode_estimates(
                    self.axes[i].node,
                    (sample.values[i] / TAU) as f32,
                    (sample.velocities[i] / TAU) as f32,
                );
                let _ = self.buses[usize::from(self.bus_of[i])].send(&frame);
                self.note_send(i);
                self.shared.estimates.fetch_add(1, Relaxed);
                self.shared.reported[0].fetch_or(1 << i, Relaxed);
            }
        }
    }

    fn note_send(&self, axis: usize) {
        let (estimates, heartbeats) = (
            self.shared.mute_estimates.load(Relaxed),
            self.shared.mute_heartbeats.load(Relaxed),
        );
        let mut gaps = self.shared.send_gaps.lock().expect("send_gaps");
        if (estimates >> axis) & 1 == 1 || (heartbeats >> axis) & 1 == 1 {
            gaps[axis].restart();
        } else {
            gaps[axis].sent(Instant::now());
        }
    }

    /// The torque an axis really applies: what it was told, within the drive's own current limit.
    fn applied_nm(&self, i: usize) -> f64 {
        let nm = self.axes[i].torque_nm;
        self.cfg.current_limit_nm.map_or(nm, |l| nm.clamp(-l, l))
    }

    fn emit_iq(&mut self) {
        for i in 0..N {
            let amps = (self.applied_nm(i) / SIM_NM_PER_AMP) as f32;
            let frame = super::odrive::encode_iq(self.axes[i].node, amps, amps);
            let _ = self.buses[usize::from(self.bus_of[i])].send(&frame);
        }
    }

    fn emit_heartbeats(&mut self) {
        let muted = self.shared.mute_heartbeats.load(Relaxed);
        for i in (0..N).filter(|i| (muted >> i) & 1 == 0) {
            if !self.lost() {
                let axis = &self.axes[i];
                let _ = self.buses[usize::from(self.bus_of[i])]
                    .send(&encode_heartbeat(axis.node, axis.error, axis.state));
                self.note_send(i);
                self.shared.heartbeats.fetch_add(1, Relaxed);
                self.shared.reported[1].fetch_or(1 << i, Relaxed);
            }
        }
    }
}

/// The longest gap between consecutive sends of one simulated drive, in microseconds: a gap far above the drive's frame period means the simulator thread itself was late, which tells a simulator stall apart from the kernel delivering a frame late.
#[derive(Debug, Default)]
pub struct SendGap {
    last: Option<Instant>,
    max: Duration,
}

impl SendGap {
    /// Records a send at 'now'.
    pub fn sent(&mut self, now: Instant) {
        if let Some(last) = self.last {
            self.max = self.max.max(now.saturating_duration_since(last));
        }
        self.last = Some(now);
    }

    /// Starts the gap again from the next send, so a deliberate mute is not counted as a stall.
    pub fn restart(&mut self) {
        self.last = None;
    }

    pub fn max_us(&self) -> u64 {
        self.max.as_micros() as u64
    }
}

#[cfg(test)]
mod send_gap_tests {
    use super::*;

    #[test]
    fn the_longest_gap_between_sends_is_kept_in_microseconds_and_a_restart_skips_a_mute() {
        let t0 = Instant::now();
        let at = |us: u64| t0 + Duration::from_micros(us);
        let mut g = SendGap::default();
        assert_eq!(g.max_us(), 0);
        g.sent(at(0));
        g.sent(at(5_000));
        g.sent(at(12_000));
        g.sent(at(17_000));
        assert_eq!(g.max_us(), 7_000);
        g.restart();
        g.sent(at(100_000));
        g.sent(at(106_000));
        assert_eq!(g.max_us(), 7_000);
    }
}
