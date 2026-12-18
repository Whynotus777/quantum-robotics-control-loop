//! One-command commissioning of a new bus: scan, firmware check, configure with read-back, operator confirm, a low-torque jog of each joint, a host-silence test that the drive quick-stops and a coordinated safe-stop drill, written as a schema-versioned JSON report whose verdict maps to exit status 0 (pass), 1 (fail) or 2 (refused).

use std::cell::Cell;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::can::bringup::{first_motion_timed, Plan};
use crate::can::cia402::{
    config_writes, configure, read_object, tripped, Cia402, DEFAULT_GUARD_MS, STATE_MASK_HIGH,
    SW_ENABLED,
};
use crate::can::estop_check::verify_power_cut;
use crate::can::layout::{Joint, Layout, Vendor};
use crate::can::myactuator::RMD_X8_NM_PER_A;
use crate::can::odrive_endpoints::{firmware_gate, lookup, resolve_flat, watchdog_from_flat};
use crate::can::odrive_index::home_by_index;
use crate::can::scan::{scan, Finding, Report as Scan};
use crate::can::{
    CanMotor, CanSensor, CommandBus, ControlMode, Frame, FrameBus, JointCodec, ODrive, Observation,
    Rmd,
};
use crate::clock::Clock;
use crate::events::spawn_logger;
use crate::events_tap::{tap_silent, ObservedMotor, ObservedSensor, Shared, Watch};
use crate::safety::SafetyState;
use crate::supervisor::{Limits, STILL_RAD_S};
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// The drill trips the stop once every joint turns at least this fast, so the stop is proven on moving joints.
const MOVING_RAD_S: f64 = 0.3;
/// How long the drill tolerates silence from a drive before it logs comm loss: three of the slowest feedback period (10 ms, an ODrive's default) that the 1 kHz loop meets.
const FEEDBACK_STALE_S: f64 = 0.03;

/// The communication-interruption protection time (ms) set on RMD drives (protocol V4.3 section 2.31, command 0xB3): the drive cuts its output when no CAN frame reaches it for this long.
const RMD_PROTECT_MS: u32 = 200;
/// The host-silence time every vendor's drive is configured to react after (ms).
const PROTECT_MS: u32 = RMD_PROTECT_MS;

/// Reads per cycle of a one-joint sensor on a bus that carries up to 4 drives.
const BURST: usize = 8;
/// How long a jog waits for the drive to reach a state in which it acts on commands (the silence stage waits 3 s for the same state).
const READY_WITHIN_S: f64 = 3.0;

/// How many times a jog stopped by the host's own missed deadlines is tried, and the pause before each retry so it does not land in the same burst of host load.
const JOG_ATTEMPTS: u32 = 3;
const JOG_RETRY_PAUSE: Duration = Duration::from_secs(1);

/// A jog that moves the joint less than this proved nothing (the plan asks for 0.05 rad; the real-time vcan run moves 0.017).
const MIN_JOG_RAD: f64 = 0.01;

/// Said in a jog's stop message when [crate::hostload::runner_stalled] holds, and what lets a jog stopped by missed deadlines be run again where SCHED_FIFO is granted.
const RUNNER_STALL: &str = "runner-side stall (control stage under 50 us, a wake over 1 ms)";

/// Said in a stale-sensor stop's message when the joint's feedback came back after the stop, which is what lets that stop be run again.
const SENSOR_STALL: &str = "stall ended: feedback resumed after the stop";
/// How long after a stale-sensor stop the jog listens for the joint's feedback before calling the silence a fault.
const RESUME_WITHIN: Duration = Duration::from_millis(100);

/// For a jog stopped by missed deadlines: names the slowest cycle's wait and whether it ended with a frame arriving or with a timed-out wait waking late, so a long wait the host metrics do not explain can be told apart from a late wake.
fn wait_note(worst_wait_us: u64, wait_late_max_us: f64) -> String {
    let ended = if worst_wait_us as f64 > wait_late_max_us + 1000.0 {
        "that wait ended with a frame arriving, not a timed-out wait waking late"
    } else {
        "a timed-out wait woke late"
    };
    format!("slowest cycle waited {worst_wait_us} us in ppoll, timed-out waits woke at most {wait_late_max_us:.0} us late: {ended}")
}

/// Whether a failed jog attempt is run again: a stop by missed deadlines always where SCHED_FIFO is not granted, and where it is only when the attempt showed a runner stall; a stale-sensor stop only when the feedback came back after it ([SENSOR_STALL]); a controller-side miss (compute ran long, no late wake), a silent drive and every other stop is a fault and is not retried.
fn retry_jog(result: &Result<String, String>, fifo: bool) -> bool {
    matches!(result, Err(e) if (e.contains("DeadlineMisses") && (!fifo || e.contains(RUNNER_STALL)))
        || (e.contains("StaleSensor") && e.contains(SENSOR_STALL)))
}

pub const SCHEMA: &str = "control.commission/1";

/// Where commissioning runs: a real interface, or a simulated bus on virtual time.
pub trait Site {
    type Rx: FrameBus;
    type Tx: CommandBus;
    type Clk: Clock;
    /// A bus that hears every frame and may send read and configuration requests.
    fn rx(&self) -> Result<Self::Rx, String>;
    /// A sensor bus and the commander bus that sends motor frames.
    fn pair(&self) -> Result<(Self::Rx, Self::Tx), String>;
    /// [Site::pair] whose sensor takes only frames matching one of 'filters' ((id, mask) pairs, as a codec's `feedback_filters`), so a loop reading one joint is not fed every other node's frames; a site without kernel filtering takes all. The stages that keep [Site::rx] or [Site::pair] need frames no feedback filter names: the scan (every node's heartbeat, to find nodes the layout lacks), the firmware, configure and RMD-echo stages (each joint's SDO or echo replies), and the e-stop stage (any frame a drive sends in reaction).
    fn pair_for(&self, _filters: &[(u32, u32)]) -> Result<(Self::Rx, Self::Tx), String> {
        self.pair()
    }
    fn clock(&self) -> Self::Clk;
}

/// A real SocketCAN interface (vcan included); its frames are heard by every socket, so the sensor and the commander share one socket and never hear their own commands.
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub struct SocketSite(pub String);

#[cfg(all(feature = "socketcan", target_os = "linux"))]
impl Site for SocketSite {
    type Rx = crate::can::socket::SocketBus<crate::can::socket::Interface>;
    type Tx = crate::can::socket::Commander;
    type Clk = crate::clock::SystemClock;
    fn rx(&self) -> Result<Self::Rx, String> {
        let any = [crate::can::socket::RxFilter { id: 0, mask: 0 }];
        Self::Rx::open(&self.0, &any).map_err(|e| format!("open {}: {e}", self.0))
    }
    fn pair(&self) -> Result<(Self::Rx, Self::Tx), String> {
        let any = [crate::can::socket::RxFilter { id: 0, mask: 0 }];
        Self::Rx::open_pair(&self.0, &any).map_err(|e| format!("open {}: {e}", self.0))
    }
    fn pair_for(&self, filters: &[(u32, u32)]) -> Result<(Self::Rx, Self::Tx), String> {
        let only: Vec<_> = filters
            .iter()
            .map(|&(id, mask)| crate::can::socket::RxFilter { id, mask })
            .collect();
        Self::Rx::open_pair(&self.0, &only).map_err(|e| format!("open {}: {e}", self.0))
    }
    /// Waits to each release with `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`, which cannot oversleep by the time spent between computing the wait and starting it (the relative sleep can). A SCHED_FIFO thread`s timer slack is already ignored by the kernel, so there is none to set.
    fn clock(&self) -> Self::Clk {
        crate::clock::SystemClock { absolute: true }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Pass,
    Fail,
    /// Not run, with the reason in the detail (dry run, nothing to configure, an earlier refusal).
    Skipped,
    /// The drive offers nothing this crate can use to prove the property, so commissioning cannot pass.
    Unsupported,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Fail => "fail",
            Self::Skipped => "skipped",
            Self::Unsupported => "unsupported",
        }
    }
}

#[derive(Debug, Clone)]
pub struct JointResult {
    pub joint: usize,
    pub id: u8,
    pub status: Status,
    pub detail: String,
    /// Longest wait (us) of the slowest cycle over this joint's jog attempts; None for a joint that was not jogged or whose jog never started its loop.
    pub worst_wait_us: Option<u64>,
}

#[derive(Debug, Clone)]
pub struct Stage {
    pub name: &'static str,
    pub status: Status,
    pub detail: String,
    pub joints: Vec<JointResult>,
    /// The longest joint [JointResult::worst_wait_us] of this stage; None when no joint recorded one.
    pub worst_wait_us: Option<u64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Verdict {
    Pass,
    Fail,
    Refused,
}

impl Verdict {
    fn name(self) -> &'static str {
        match self {
            Self::Pass => "pass",
            Self::Fail => "fail",
            Self::Refused => "refused",
        }
    }
}

/// How commissioning is run; the defaults are the conservative ones.
#[derive(Debug, Clone)]
pub struct Options {
    /// No motion and no writes: scan and firmware checks only.
    pub dry_run: bool,
    /// Skip the typed confirmation (for CI only; the report says so).
    pub yes: bool,
    pub scan_seconds: f64,
    /// Host torque cap of the jog and the drill (N m).
    pub torque_cap_nm: f64,
    /// A joint that strays further than this from where it started is stopped (rad).
    pub window_rad: f64,
    /// The deceleration no joint may exceed in the jog or the drill (rad/s^2).
    pub decel_rad_s2: f64,
    /// Joint inertia (kg m^2) the torque-mode safe stop scales its steps by.
    pub inertia_kg_m2: f64,
    /// Loop rate of the jog and the drill.
    pub hz: f64,
    /// The text of the 'flat_endpoints.json' of the ODrive firmware build on the bus; without it no ODrive parameter is written and host silence cannot be proved.
    pub endpoints: Option<String>,
    /// Lift the bring-up cap on the torque cap (never accepts one that is not positive and finite).
    pub allow_limits: bool,
    /// After the drill, ask the operator to press the hardware e-stop and require every ODrive to lose power (ODrive only).
    pub verify_estop: bool,
    /// How long after the operator confirms the e-stop press may take to cut power.
    pub estop_window: Duration,
    /// How long a drive must stay silent to count as unpowered.
    pub estop_silence: Duration,
    /// A test hook: the safe-stop drill sleeps this long once, right after the stop is ordered, to prove the verdict survives a host stall (zero in use).
    pub stall_after_stop: Duration,
    /// Print the safe-stop ramp's first steps (stderr), to show which branch each took.
    pub trace_ramp: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            dry_run: false,
            yes: false,
            scan_seconds: 1.0,
            torque_cap_nm: 0.2,
            window_rad: 0.5,
            decel_rad_s2: 5.0,
            inertia_kg_m2: 0.02,
            hz: 1000.0,
            endpoints: None,
            allow_limits: false,
            verify_estop: false,
            estop_window: Duration::from_secs(15),
            estop_silence: Duration::from_millis(500),
            stall_after_stop: Duration::ZERO,
            trace_ramp: false,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Report {
    pub interface: String,
    pub vendor: String,
    pub dry_run: bool,
    /// How motion was authorised: "none" (dry run or before it), "typed" or "assumed_yes".
    pub confirmed: &'static str,
    pub stages: Vec<Stage>,
    pub refused: bool,
}

impl Report {
    pub fn verdict(&self) -> Verdict {
        let bad = |s: &Stage| matches!(s.status, Status::Fail | Status::Unsupported);
        if self.refused {
            Verdict::Refused
        } else if self.stages.iter().any(bad) {
            Verdict::Fail
        } else {
            Verdict::Pass
        }
    }

    /// The one closing line of a commissioning run: the verdict and the exit status the shell sees, in the same shape the layout check prints.
    pub fn status_line(&self) -> String {
        format!(
            "status            : {} (exit {})",
            self.verdict().name(),
            self.exit_code()
        )
    }

    pub fn exit_code(&self) -> u8 {
        match self.verdict() {
            Verdict::Pass => 0,
            Verdict::Fail => 1,
            Verdict::Refused => 2,
        }
    }

    pub fn to_json(&self) -> String {
        let stages: Vec<String> = self.stages.iter().map(stage_json).collect();
        format!(
            r#"{{"schema":"{SCHEMA}","verdict":"{}","exit_code":{},"interface":{},"vendor":{},"dry_run":{},"confirmed":"{}","stages":[{}]}}"#,
            self.verdict().name(),
            self.exit_code(),
            quote(&self.interface),
            quote(&self.vendor),
            self.dry_run,
            self.confirmed,
            stages.join(",")
        )
    }
}

fn quote(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out + "\""
}

fn stage_json(s: &Stage) -> String {
    let joints: Vec<String> = s
        .joints
        .iter()
        .map(|j| {
            format!(
                r#"{{"joint":{},"id":{},"status":"{}","detail":{}{}}}"#,
                j.joint,
                j.id,
                j.status.name(),
                quote(&j.detail),
                wait_json(j.worst_wait_us)
            )
        })
        .collect();
    format!(
        r#"{{"stage":"{}","status":"{}","detail":{},"joints":[{}]{}}}"#,
        s.name,
        s.status.name(),
        quote(&s.detail),
        joints.join(","),
        wait_json(s.worst_wait_us)
    )
}

/// The optional 'worst_wait_us' member, left out when nothing was recorded so a stage that never jogged keeps its old shape.
fn wait_json(worst_wait_us: Option<u64>) -> String {
    worst_wait_us.map_or(String::new(), |w| format!(r#","worst_wait_us":{w}"#))
}

/// The 'worst_wait_us' of the named stage in a commission report (control.commission/1), or None when the report is older and has no such field or the stage recorded none.
pub fn stage_worst_wait_us(report: &serde_json::Value, stage: &str) -> Option<u64> {
    report["stages"]
        .as_array()?
        .iter()
        .find(|s| s["stage"] == stage)?["worst_wait_us"]
        .as_u64()
}

fn stage(name: &'static str, status: Status, detail: impl Into<String>) -> Stage {
    Stage {
        name,
        status,
        detail: detail.into(),
        joints: Vec::new(),
        worst_wait_us: None,
    }
}

/// A stage whose status is the worst of its joints'.
fn per_joint(name: &'static str, joints: Vec<JointResult>) -> Stage {
    let status = [
        Status::Fail,
        Status::Unsupported,
        Status::Skipped,
        Status::Pass,
    ]
    .into_iter()
    .find(|s| joints.iter().any(|j| j.status == *s))
    .unwrap_or(Status::Skipped);
    let bad = joints.iter().filter(|j| j.status != Status::Pass).count();
    Stage {
        name,
        status,
        detail: format!("{} of {} joints pass", joints.len() - bad, joints.len()),
        worst_wait_us: joints.iter().filter_map(|j| j.worst_wait_us).max(),
        joints,
    }
}

fn result(j: usize, joint: &Joint, outcome: Result<String, String>) -> JointResult {
    let (status, detail) = match outcome {
        Ok(d) => (Status::Pass, d),
        Err(d) => (Status::Fail, d),
    };
    JointResult {
        joint: j,
        id: joint.id,
        status,
        detail,
        worst_wait_us: None,
    }
}

/// One ODrive's encoder-index search over the bus, gated like a run would be; the axis is left idle on any failure.
fn index_search<S: Site>(site: &S, j: &Joint) -> Result<String, String> {
    let codec = ODrive::<1>::new([j.id])?;
    let mut bus = site.rx()?;
    home_by_index(codec, 1, &mut bus, j.setup.index_timeout())
        .map(|_| "encoder index found".into())
        .map_err(|(_, why)| why.to_string())
}

/// What a codec-generic stage does once the vendor's codec for its joints is built; 'pre' are the frames that clear a latched e-stop before arming.
trait Visit<const N: usize> {
    fn visit<C: JointCodec + Clone>(&self, codec: C, pre: Vec<Frame>) -> Result<String, String>;
}

fn dispatch<V: Visit<N>, const N: usize>(joints: &[&Joint], v: &V) -> Result<String, String> {
    let ids: [u8; N] = std::array::from_fn(|i| joints[i].id);
    match joints[0].vendor {
        Vendor::Odrive => {
            let codec = ODrive::<N>::new(ids)?;
            let pre = (0..N).map(|j| codec.clear_errors(j)).collect();
            v.visit(codec, pre)
        }
        Vendor::Rmd => v.visit(Rmd::<N>::new(ids, RMD_X8_NM_PER_A, 0)?, Vec::new()),
        Vendor::Cia402 => {
            // A drive left in quick stop or fault by an earlier stage leaves it only through disable voltage.
            let codec = cia_codec::<N>(joints, 1000.0)?;
            let pre = (0..N).map(|j| codec.encode_estop(j)).collect();
            v.visit(codec, pre)
        }
        _ => Err("commissioning supports odrive, rmd and cia402 joints".into()),
    }
}

fn cia_codec<const N: usize>(joints: &[&Joint], hz: f64) -> Result<Cia402<N>, String> {
    let units = joints
        .iter()
        .map(|j| j.cia_units())
        .collect::<Result<Vec<_>, _>>()?;
    Cia402::new(
        std::array::from_fn(|i| joints[i].id),
        std::array::from_fn(|i| units[i]),
        joints[0].cia_guard()?,
        hz,
    )
}

fn io(e: IoError) -> String {
    e.kind.to_string()
}

/// The frames a CANopen host must keep producing for its drives to report and stay enabled: SYNC and the host heartbeat (none for the other vendors).
fn keep_alive<C: JointCodec, B: CommandBus>(codec: &C, bus: &mut B, cycle: u64) {
    for f in codec
        .sync_frame(0)
        .into_iter()
        .chain(codec.heartbeat_frame(0, cycle))
    {
        let _ = bus.send(&f);
    }
}

/// Sends the e-stop-clearing and arming frames of every joint, then keeps SYNC and the heartbeat going for 300 ms so the drives report.
fn arm<C: JointCodec, B: CommandBus, K: Clock, const N: usize>(
    codec: &C,
    bus: &mut B,
    clock: &K,
    hz: f64,
    pre: &[Frame],
) -> Result<(), String> {
    for f in pre {
        bus.send(f).map_err(io)?;
    }
    for j in 0..N {
        for f in codec.arm(j, ControlMode::Torque) {
            bus.send(&f).map_err(io)?;
        }
    }
    let mut next = clock.now();
    for cycle in 0..(0.3 * hz) as u64 {
        keep_alive(codec, bus, cycle);
        for f in (0..N).filter_map(|j| codec.settle_frame(j)) {
            let _ = bus.send(&f);
        }
        next += Duration::from_secs_f64(1.0 / hz);
        clock.sleep_until(next, Duration::ZERO);
    }
    Ok(())
}

/// Keeps SYNC and the heartbeat going on every read of a sensor, so a CANopen drive reports and stays enabled through the phases of the jog in which the motor writes nothing.
struct Beat<S, B, C> {
    inner: S,
    bus: B,
    codec: C,
    cycle: u64,
}

impl<S: SensorInput<1>, B: CommandBus, C: JointCodec> SensorInput<1> for Beat<S, B, C> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        keep_alive(&self.codec, &mut self.bus, self.cycle);
        self.cycle += 1;
        self.inner.read()
    }
}

/// How long a stage may only read before it feeds the drive's command watchdog: half of the shortest timeout in use, a CiA 402 drive's default 100 ms RPDO deadline (an ODrive's is 200 ms).
const KEEPALIVE_AFTER: Duration = Duration::from_millis(DEFAULT_GUARD_MS as u64 / 2);

/// When the host last wrote a command, shared by the wrappers of one stage so the sensor side knows how long the motor side has been quiet. The time is nanoseconds since one monotonic origin both sides share, in an atomic, so neither side locks.
#[derive(Clone)]
struct LastWrite {
    origin: std::time::Instant,
    last_ns: Arc<std::sync::atomic::AtomicU64>,
}

impl LastWrite {
    fn new(now: std::time::Instant) -> Self {
        Self {
            origin: now,
            last_ns: Arc::new(std::sync::atomic::AtomicU64::new(0)),
        }
    }

    fn since_origin(&self, now: std::time::Instant) -> u64 {
        now.saturating_duration_since(self.origin).as_nanos() as u64
    }

    fn set(&self, now: std::time::Instant) {
        self.last_ns
            .store(self.since_origin(now), std::sync::atomic::Ordering::Relaxed);
    }

    fn quiet_for(&self, now: std::time::Instant) -> Duration {
        Duration::from_nanos(
            self.since_origin(now)
                .saturating_sub(self.last_ns.load(std::sync::atomic::Ordering::Relaxed)),
        )
    }
}

/// A motor that notes the time of every write.
/// Records the largest torque written once 'engaged' is set, so the drill can tell what the controller commanded during the stop from what the drive then did.
struct Peak<M> {
    inner: M,
    engaged: Arc<std::sync::atomic::AtomicBool>,
    peak_nm: Arc<AtomicU64>,
}

impl<M: MotorOutput<N>, const N: usize> MotorOutput<N> for Peak<M> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        if self.engaged.load(Relaxed) {
            let worst = command.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let seen = f64::from_bits(self.peak_nm.load(Relaxed));
            self.peak_nm.store(worst.max(seen).to_bits(), Relaxed);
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

/// What the jog's sensor last saw, kept for the stop report: when its read ran, when joint feedback last arrived and when any frame did.
#[derive(Default, Clone, Copy)]
struct Seen {
    read_at: Option<std::time::Instant>,
    feedback_at: Option<std::time::Instant>,
    any_frame_at: Option<std::time::Instant>,
    /// The longest a joint's feedback frame sat between its kernel arrival stamp (the drive sim's send, on vcan) and the read that returned it: the loop's own lag.
    backlog_max: Duration,
    /// Frames the reads took beyond their budget to get through a queue (see [CanSensor::leftover_frames]).
    leftover: u64,
    /// Feedback gaps over 2 ms, by arrival stamp, and the latest (see [CanSensor::feedback_gaps]).
    gaps: (u32, Option<(Duration, std::time::Instant)>),
}

impl Seen {
    /// Names what went quiet at the last read: the joint's feedback, and whether every frame on the bus stopped with it (the drive side idle) or only the feedback did.
    fn brief(&self, period: Option<Duration>) -> String {
        let ago = |t: Option<std::time::Instant>| match (self.read_at, t) {
            (Some(r), Some(t)) => format!(
                "{:.1} ms",
                r.saturating_duration_since(t).as_secs_f64() * 1e3
            ),
            _ => "never".to_string(),
        };
        let gaps = match self.gaps {
            (0, _) | (_, None) => "no feedback gap over 2 ms between arrival stamps".to_string(),
            (n, Some((gap, ended))) => format!(
                "{n} feedback gap(s) over 2 ms between arrival stamps, the latest {:.1} ms long, ended by a frame that arrived {} before the last read (CLOCK_MONOTONIC {} ns; a SIM_LATE line near it in the demo log means the sim sent late)",
                gap.as_secs_f64() * 1e3,
                ago(Some(ended)),
                crate::clock::mono_ns(ended)
            ),
        };
        format!(
            "stale sensor: {gaps}; the jog joint's last feedback was {} before the last read, the last frame of any kind {} before it (a drive side idle that long would show the same), a feedback frame sat at most {:.1} ms in the socket before it was read ({} frames read past the budget to drain queues), measured feedback period {period:?}",
            ago(self.feedback_at),
            ago(self.any_frame_at),
            self.backlog_max.as_secs_f64() * 1e3,
            self.leftover
        )
    }

    /// Whether the loop side stalled: a feedback frame waited in the socket (stamped on arrival, read late) for 1 ms or more and for as long as the feedback had been quiet at the last read, so the wait can explain the silence, or the jog's timing shows a runner stall. Otherwise the loop read promptly and the frames were not there: the drive sim or the bus stalled.
    fn loop_side(&self, timing: &crate::stats::StatsSummary) -> bool {
        let quiet = match (self.read_at, self.feedback_at) {
            (Some(read), Some(heard)) => read.saturating_duration_since(heard),
            _ => Duration::ZERO,
        };
        // A runner stall counts only if its worst wake was as long as the quiet it must explain.
        let wake = Duration::from_secs_f64(timing.wake_max_all_us * 1e-6);
        // A socket wait explains the stop only if feedback was quiet (1 ms or more) at the last read; a fresh frame there means the gap had already ended.
        let socket_wait = quiet >= Duration::from_millis(1)
            && self.backlog_max >= quiet.max(Duration::from_millis(1));
        socket_wait || (crate::hostload::runner_stalled(timing) && wake >= quiet)
    }
}

/// The side a stale-sensor stop's evidence names, and whether it was a stall that ended: feedback resumed after the stop (a drive that stays silent is a fault and is not tagged). Only a tagged stop is retried.
fn stale_verdict(loop_side: bool, resumed: bool) -> String {
    let side = if loop_side {
        "loop/runner side stalled: a frame was stamped on arrival and read late"
    } else {
        "drive sim/bus side stalled: the loop read promptly and the frames were not there"
    };
    if resumed {
        format!("{side}; {SENSOR_STALL}")
    } else {
        format!("{side}; feedback did not resume within {RESUME_WITHIN:?} of the stop: a fault, not a stall")
    }
}

/// What the passive listen after a stale-sensor stop saw: when feedback came back (None if not within the window), how long it listened, how many reads it made and how many returned a sample, and the last read's outcome.
struct ResumeProbe {
    resumed_after: Option<Duration>,
    waited: Duration,
    reads: u32,
    samples: u32,
    last: String,
}

impl ResumeProbe {
    fn brief(&self) -> String {
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        let outcome = match self.resumed_after {
            Some(after) => format!("resumed_after_ms {:.1}", ms(after)),
            None => "not resumed".to_string(),
        };
        format!(
            "resume probe: {outcome}, waited_ms {:.1}, {} read(s), {} with a sample, last read: {}",
            ms(self.waited),
            self.reads,
            self.samples,
            self.last
        )
    }
}

/// Listens on 'sensor' for up to 'within' for the joint's feedback, timing the first sample; the same outcome as wait_for_feedback, with the measurements kept for the report.
fn resume_probe<S: SensorInput<1>>(sensor: &mut S, within: Duration) -> ResumeProbe {
    let start = Instant::now();
    let (mut reads, samples) = (0, 0);
    loop {
        reads += 1;
        let last = match sensor.read() {
            Ok(_) => {
                let now = Instant::now();
                return ResumeProbe {
                    resumed_after: Some(now.duration_since(start)),
                    waited: now.duration_since(start),
                    reads,
                    samples: samples + 1,
                    last: "feedback".into(),
                };
            }
            Err(e) if e.kind == "no CAN feedback yet" => "no CAN feedback yet".to_string(),
            Err(e) => {
                let now = Instant::now();
                return ResumeProbe {
                    resumed_after: None,
                    waited: now.duration_since(start),
                    reads,
                    samples,
                    last: format!("read error: {}", e.kind),
                };
            }
        };
        if start.elapsed() >= within {
            return ResumeProbe {
                resumed_after: None,
                waited: start.elapsed(),
                reads,
                samples,
                last,
            };
        }
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// Wraps the jog's bus sensor to record [Seen] after every read, for the report of a stale-sensor stop.
struct Spy<B, C> {
    inner: CanSensor<B, C, 1>,
    seen: Arc<std::sync::Mutex<Seen>>,
}

impl<B: FrameBus, C: JointCodec> SensorInput<1> for Spy<B, C> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let r = self.inner.read();
        let (now, feedback_at) = (std::time::Instant::now(), self.inner.frame_at());
        let mut seen = self.seen.lock().expect("seen");
        let fresh = feedback_at.filter(|_| feedback_at != seen.feedback_at);
        *seen = Seen {
            read_at: Some(now),
            feedback_at,
            any_frame_at: self.inner.any_frame_at(),
            leftover: self.inner.leftover_frames(),
            gaps: self.inner.feedback_gaps(),
            backlog_max: seen
                .backlog_max
                .max(fresh.map_or(Duration::ZERO, |t| now.saturating_duration_since(t))),
        };
        r
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

struct Noting<M, K> {
    inner: M,
    last: LastWrite,
    clock: K,
}

impl<M: MotorOutput<N>, K: Clock, const N: usize> MotorOutput<N> for Noting<M, K> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        self.last.set(self.clock.now());
        self.inner.write(command)
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.inner.emergency_stop()
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

/// The one keepalive of every stage that reads without writing: once [KEEPALIVE_AFTER] has passed since the last write, a read also sends the codec's settle frame of every joint (a zero torque for an ODrive, whose watchdog every command feeds; nothing for vendors that need none), so a drive with its watchdog on is not left to time out between phases.
struct Feeding<S, B, C, K, const N: usize> {
    inner: S,
    bus: B,
    codec: C,
    last: LastWrite,
    clock: K,
}

impl<S: SensorInput<N>, B: CommandBus, C: JointCodec, K: Clock, const N: usize> SensorInput<N>
    for Feeding<S, B, C, K, N>
{
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let now = self.clock.now();
        if self.last.quiet_for(now) >= KEEPALIVE_AFTER {
            for f in (0..N).filter_map(|j| self.codec.settle_frame(j)) {
                let _ = self.bus.send(&f);
            }
            self.last.set(now);
        }
        self.inner.read()
    }
}

/// A one-joint sensor that stops the jog (as a sensor error, which e-stops it) when the joint decelerates faster than its limit, judged over five fresh samples.
struct DecelGuard<S> {
    inner: S,
    limit: f64,
    history: Vec<(f64, std::time::Instant)>,
    worst: Arc<AtomicU64>,
}

impl<S: SensorInput<1>> SensorInput<1> for DecelGuard<S> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let s = self.inner.read()?;
        let fresh = self.history.last().is_none_or(|h| h.1 != s.captured_at);
        if fresh {
            // Only the last six fresh samples are read, so the ring never grows and never allocates in the cycle.
            if self.history.len() == 6 {
                self.history.remove(0);
            }
            self.history.push((s.velocities[0], s.captured_at));
        }
        let n = self.history.len();
        if n == 6 {
            let (v0, t0) = self.history[0];
            let dt = s.captured_at.duration_since(t0).as_secs_f64();
            let decel = (v0 - s.velocities[0]).abs() / dt.max(1e-6);
            if decel > f64::from_bits(self.worst.load(Relaxed)) {
                self.worst.store(decel.to_bits(), Relaxed);
            }
            if decel > self.limit {
                return Err(IoError {
                    kind: "decel limit exceeded",
                });
            }
        }
        Ok(s)
    }
}

thread_local! {
    /// The longest worst-cycle wait (us) over the attempts of the jog running on this thread.
    static JOG_WAIT_US: Cell<Option<u64>> = const { Cell::new(None) };
}

/// Keeps the longest worst-cycle wait this thread's jog has seen.
fn note_jog_wait(wait_us: u64) {
    JOG_WAIT_US.with(|w| w.set(Some(w.get().map_or(wait_us, |m| m.max(wait_us)))));
}

struct Jog<'a, S: Site> {
    site: &'a S,
    opts: &'a Options,
}

impl<S: Site> Visit<1> for Jog<'_, S> {
    /// A jog the host's own scheduling stopped (a missed deadline, not a drive fault) is run again after a pause, up to [JOG_ATTEMPTS] times, so one burst of host load does not fail a healthy drive, and the report says which attempt passed. Where SCHED_FIFO is not granted every missed-deadline stop is retried; where it is, only one whose timing shows a runner stall ([retry_jog]), so a controller-side miss still fails the jog.
    fn visit<C: JointCodec + Clone>(&self, codec: C, pre: Vec<Frame>) -> Result<String, String> {
        let clock = self.site.clock();
        JOG_WAIT_US.with(|w| w.set(None));
        let mut result = self.attempt(codec.clone(), &pre);
        // Every failed attempt is printed, retried or not, so a CI log explains a stop the retry then hid.
        let report = |n: usize, r: &Result<String, String>| {
            if let Err(e) = r {
                eprintln!("JOG_ATTEMPT_FAILED attempt {n}: {e}");
            }
        };
        report(1, &result);
        let fifo = crate::rt::enter_once().fifo.is_ok();
        for n in 2..=JOG_ATTEMPTS {
            if !retry_jog(&result, fifo) {
                break;
            }
            clock.sleep_until(clock.now() + JOG_RETRY_PAUSE, Duration::ZERO);
            result = self.attempt(codec.clone(), &pre).map(|d| {
                format!("{d} (attempt {n} of {JOG_ATTEMPTS}: the host missed a deadline before)")
            });
            report(n as usize, &result);
        }
        result
    }
}

impl<S: Site> Jog<'_, S> {
    fn attempt<C: JointCodec + Clone>(&self, codec: C, pre: &[Frame]) -> Result<String, String> {
        let o = self.opts;
        let clock = self.site.clock();
        let (rx, mut tx) = self.site.pair_for(&codec.feedback_filters())?;
        arm::<_, _, _, 1>(&codec, &mut tx, &clock, o.hz, pre)?;
        let mut sensor =
            CanSensor::<_, _, 1>::new(rx, codec.clone(), Duration::from_secs_f64(0.25 / o.hz));
        sensor
            .wait_for_feedback(Duration::from_secs(2))
            .map_err(|e| format!("no feedback: {}", e.kind))?;
        let last = LastWrite::new(clock.now());
        // Several reads per cycle (other drives' frames share each read's wait), cut at the read budget so frames still arriving cost stale data, not an overrun; the stale limit then follows the drive's measured feedback period (read_budget::stale_limit).
        let seen = Arc::new(std::sync::Mutex::new(Seen::default()));
        let sensor = crate::read_budget::Budgeted {
            inner: Spy {
                inner: sensor,
                seen: seen.clone(),
            },
            clock: self.site.clock(),
            budget: Duration::from_secs_f64(crate::read_budget::READ_SHARE / o.hz),
            per_read: Duration::from_secs_f64(0.25 / o.hz),
            reads: BURST,
        };
        let mut motor = Noting {
            inner: CanMotor::<_, _, 1>::new(tx, codec.clone()).with_modes([ControlMode::Torque]),
            last: last.clone(),
            clock: self.site.clock(),
        };
        let plan = Plan {
            torque_cap_nm: o.torque_cap_nm,
            delta_rad: 0.05,
            excursion_rad: o.window_rad,
            hold: Duration::from_millis(300),
            hz: o.hz,
        };
        let worst = Arc::new(AtomicU64::new(0));
        let beat = Beat {
            inner: Feeding {
                inner: sensor,
                bus: self.site.pair()?.1,
                codec: codec.clone(),
                last,
                clock: self.site.clock(),
            },
            bus: self.site.pair()?.1,
            codec: codec.clone(),
            cycle: 0,
        };
        let mut guard = DecelGuard {
            inner: beat,
            limit: o.decel_rad_s2,
            history: Vec::with_capacity(6),
            worst: worst.clone(),
        };
        // A CiA 402 drive holds torque until it is enabled, and a loaded host can take longer than the arming settle to get it there: wait, holding zero, rather than jog a drive that cannot move.
        let mut next = clock.now();
        let (mut ready_for, mut why) = (0, String::new());
        let mut feedback = crate::read_budget::FeedbackPeriod::default();
        for _ in 0..(READY_WITHIN_S * o.hz) as usize {
            let state = codec.readiness(0);
            ready_for = if state.is_ok() { ready_for + 1 } else { 0 };
            if ready_for as f64 >= 0.1 * o.hz {
                break;
            }
            next += Duration::from_secs_f64(1.0 / o.hz);
            clock.sleep_until(next, Duration::ZERO);
            motor.write(&[0.0]).map_err(io)?;
            let read = match guard.read() {
                Ok(s) => {
                    feedback.observe(s.captured_at);
                    "feedback"
                }
                Err(e) => e.kind,
            };
            why = format!("{}; last read: {read}", state.err().unwrap_or_default());
        }
        if ready_for == 0 {
            return Err(format!(
                "the drive was not ready to act on commands within {READY_WITHIN_S} s ({why})"
            ));
        }
        crate::phase::reset();
        let before = crate::hostload::HostLoad::now();
        let out = first_motion_timed(
            &clock,
            guard,
            &mut motor,
            &plan,
            // The drive's own reporting rate sets how long silence may last, measured from the frames of the readiness wait above.
            crate::read_budget::stale_limit(Duration::from_secs_f64(1.0 / o.hz), feedback.period()),
        )
        .map_err(|r| format!("refused before moving: {r:?}"))?;
        let mut host = String::new();
        if let (Some(before), Some(after)) = (before, crate::hostload::HostLoad::now()) {
            let rt = crate::rt::enter_once();
            let pinned = rt.config.cpu.filter(|_| rt.affinity.is_ok());
            host = format!("; {}", after.stall_brief(&before, &out.timing));
            eprintln!(
                "{}",
                after.jog_line(
                    &before,
                    &out.timing,
                    &crate::phase::summary(),
                    pinned,
                    out.estop_reason.is_none(),
                    out.estop_reason
                )
            );
        }
        note_jog_wait(crate::phase::summary().worst_wait_us());
        let decel = f64::from_bits(worst.load(Relaxed));
        let moved = format!(
            "moved {:.3} rad at most inside a {} rad window, decel {decel:.2} against {} rad/s^2",
            out.peak_excursion_rad, o.window_rad, o.decel_rad_s2
        );
        if out.estop_reason == Some(crate::safety::EstopReason::DeadlineMisses)
            && crate::hostload::runner_stalled(&out.timing)
        {
            host += &format!("; {RUNNER_STALL}");
        }
        if out.estop_reason == Some(crate::safety::EstopReason::DeadlineMisses) {
            let phases = crate::phase::summary();
            host += &format!(
                "; {}",
                wait_note(phases.worst_wait_us(), phases.wait_late_max_us())
            );
        }
        if out.estop_reason == Some(crate::safety::EstopReason::StaleSensor) {
            let seen = *seen.lock().expect("seen");
            // The drive is already stopped, so listening for its feedback again is passive: it tells a stall that ended from a drive that went silent.
            let probe = self
                .site
                .pair_for(&codec.feedback_filters())
                .map(|(rx, _)| {
                    resume_probe(
                        &mut CanSensor::<_, _, 1>::new(
                            rx,
                            codec.clone(),
                            Duration::from_secs_f64(0.25 / o.hz),
                        ),
                        RESUME_WITHIN,
                    )
                })
                .unwrap_or(ResumeProbe {
                    resumed_after: None,
                    waited: Duration::ZERO,
                    reads: 0,
                    samples: 0,
                    last: "could not open the bus".into(),
                });
            host += &format!(
                "; {}; {}; {}",
                seen.brief(feedback.period()),
                stale_verdict(seen.loop_side(&out.timing), probe.resumed_after.is_some()),
                probe.brief()
            );
        }
        match (out.safety, out.estop_reason) {
            (SafetyState::Running, _) if out.peak_excursion_rad < MIN_JOG_RAD => Err(format!(
                "the joint did not move ({moved}), so nothing was proven"
            )),
            (SafetyState::Running, _) => Ok(moved),
            (_, reason) => Err(format!(
                "stopped ({reason:?}) after {moved}; {}{host}",
                out.timing.timing_brief()
            )),
        }
    }
}

struct Drill<'a, S: Site> {
    site: &'a S,
    opts: &'a Options,
}

impl<S: Site, const N: usize> Visit<N> for Drill<'_, S> {
    fn visit<C: JointCodec + Clone>(&self, codec: C, pre: Vec<Frame>) -> Result<String, String> {
        let o = self.opts;
        let period = 1.0 / o.hz;
        let clock = self.site.clock();
        let (rx, mut tx) = self.site.pair_for(&codec.feedback_filters())?;
        arm::<_, _, _, N>(&codec, &mut tx, &clock, o.hz, &pre)?;
        let mut sensor =
            CanSensor::<_, _, N>::new(rx, codec.clone(), Duration::from_secs_f64(0.25 / o.hz));
        sensor
            .wait_for_feedback(Duration::from_secs(2))
            .map_err(|e| format!("no feedback: {}", e.kind))?;
        let (sink, logger) = spawn_logger(std::io::sink(), 4096);
        let watch = Watch {
            stale_cycles: (FEEDBACK_STALE_S * o.hz) as u32,
            ..Watch::default()
        };
        let shared = Shared::<N>::new(sink, watch);
        let within = Duration::from_secs_f64(FEEDBACK_STALE_S);
        let frame_clock = std::sync::Arc::new(std::sync::Mutex::new(None::<Instant>));
        let frame_tap = frame_clock.clone();
        let mut sensor = ObservedSensor::new(
            sensor.observe(),
            shared.clone(),
            move |s: &mut CanSensor<_, _, N>, out: &mut [Observation; 64]| {
                *frame_tap.lock().expect("frame clock") = s.frame_at();
                tap_silent(s, out, within)
            },
        );
        let limits = Limits {
            decel_rad_s2: [o.decel_rad_s2; N],
            modes: [ControlMode::Torque; N],
            inertia_kg_m2: [o.inertia_kg_m2; N],
            period_s: period,
        };
        let engaged = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let peak_nm = Arc::new(AtomicU64::new(0));
        let mut motor = ObservedMotor::new(
            Peak {
                inner: CanMotor::<_, _, N>::new(tx, codec).with_modes([ControlMode::Torque; N]),
                engaged: engaged.clone(),
                peak_nm: peak_nm.clone(),
            },
            shared.clone(),
        )
        .with_ramp_trace(o.trace_ramp)
        .with_safe_stop(limits)?;

        let budget = (6.0 * o.hz) as usize;
        let mut start: Option<[f64; N]> = None;
        let mut speeds: Vec<[f64; N]> = Vec::new();
        let mut stamps: Vec<Instant> = Vec::new();
        let mut reads: Vec<Instant> = Vec::new();
        let mut engage = None;
        let mut next = clock.now();
        let mut failure = None;
        for _ in 0..budget {
            next += Duration::from_secs_f64(period);
            clock.sleep_until(next, Duration::ZERO);
            // A failed read (a drive still in quick stop or fault) must not skip the write: the write is what clears it.
            let mut rd = sensor.read();
            for _ in 1..BURST {
                match (&rd, sensor.read()) {
                    (Ok(a), Ok(b)) if a.sequence == b.sequence => break,
                    (_, Ok(b)) => rd = Ok(b),
                    _ => break,
                }
            }
            if let Ok(s) = rd {
                let origin = *start.get_or_insert(s.values);
                if let Some(j) = (0..N).find(|&j| (s.values[j] - origin[j]).abs() > o.window_rad) {
                    failure = Some(format!(
                        "joint {j} left the {} rad soft window after {} cycles ({}), at {:.3} rad/s",
                        o.window_rad,
                        speeds.len(),
                        if engage.is_some() { "after the stop was ordered" } else { "before any stop" },
                        s.velocities[j]
                    ));
                    break;
                }
                speeds.push(s.velocities);
                // The frames' arrival times judge the stop; the read times are logged beside them.
                stamps.push(
                    frame_clock
                        .lock()
                        .expect("frame clock")
                        .unwrap_or(s.captured_at),
                );
                reads.push(s.captured_at);
                if engage.is_none() && s.velocities.iter().all(|v| v.abs() >= MOVING_RAD_S) {
                    shared.operator_stop(0);
                    engaged.store(true, Relaxed);
                    engage = Some(speeds.len());
                    clock.sleep_until(clock.now() + o.stall_after_stop, Duration::ZERO);
                }
            }
            let torque = if engage.is_none() {
                o.torque_cap_nm / 4.0
            } else {
                0.0
            };
            motor.write(&[torque; N]).map_err(io)?;
            if let Some(e) = engage.filter(|&e| speeds.len() > e + 20) {
                if speeds[speeds.len() - 20..]
                    .iter()
                    .flatten()
                    .all(|v| v.abs() < STILL_RAD_S)
                {
                    let _ = e;
                    break;
                }
            }
        }
        let _ = motor.emergency_stop();
        drop((sensor, motor, shared));
        let _ = logger.join();
        if let Some(f) = failure {
            return Err(f);
        }
        let engage = engage.ok_or("the drill never reached the stop")?;
        // Both clocks go in the verdict: the frames' arrival times (what the judge uses) and the host's read times, so a stop judged differently by the two shows a host stall and not braking.
        let by_read = peak_decel(&speeds, &reads, engage, o.hz);
        let note = |r: Result<String, String>| match r {
            Ok(d) => Ok(format!("{d}; by host read times {by_read:.2}")),
            Err(d) => Err(format!("{d}; by host read times {by_read:.2}")),
        };
        // What the controller itself commanded: the largest torque it wrote after the stop was ordered, as a deceleration of the joint's inertia.
        let commanded = f64::from_bits(peak_nm.load(Relaxed)) / o.inertia_kg_m2;
        let verdict = note(judge_stop(&speeds, &stamps, engage, o));
        let verdict = verdict.map(|d| format!("{d}; commanded {commanded:.2} rad/s^2"));
        if commanded > o.decel_rad_s2 * 1.001 {
            return Err(format!(
                "the controller commanded {commanded:.2} rad/s^2 during the stop, over the {} rad/s^2 limit; {}",
                o.decel_rad_s2,
                verdict.unwrap_or_else(|e| e)
            ));
        }
        verdict
    }
}

/// The fastest deceleration (rad/s^2) after 'engage': per joint, the median of the slopes between the readings of a sliding window of six distinct readings (a repeated value is the same frame read again, so only its first stamp counts), timed by 'stamps'.
/// A median of pairwise slopes instead of one pair of endpoints because a stamp is a measurement: one frame that arrived 5 ms late (a runner stalling the receive thread) moves four of the ten pairs and not the median, where it moved the only pair there was and read a 5.9 rad/s^2 stop as 7.4.
/// A stop that really brakes too hard slopes every pair, so it still reads high.
fn peak_decel<const N: usize>(
    speeds: &[[f64; N]],
    stamps: &[Instant],
    engage: usize,
    hz: f64,
) -> f64 {
    const WINDOW: usize = 6;
    // The pairs of a window at least two readings apart: 4 + 3 + 2 + 1.
    const PAIRS: usize = 10;
    let origin = stamps[engage];
    (0..N)
        .map(|j| {
            let mut points: Vec<(f64, f64)> = Vec::new();
            for k in engage..speeds.len() {
                if points.last().is_none_or(|p| p.1 != speeds[k][j]) {
                    let t = stamps[k].saturating_duration_since(origin).as_secs_f64();
                    points.push((t, speeds[k][j]));
                }
            }
            points
                .windows(WINDOW)
                .map(|w| {
                    let mut slopes = [0.0_f64; PAIRS];
                    let mut n = 0;
                    for (a, p) in w.iter().enumerate() {
                        for (b, q) in w.iter().enumerate().skip(a + 2) {
                            let gap = (b - a) as f64;
                            slopes[n] = (p.1 - q.1).abs() / (q.0 - p.0).max(0.2 * gap / hz);
                            n += 1;
                        }
                    }
                    slopes[..n].sort_by(f64::total_cmp);
                    slopes[n / 2]
                })
                .fold(0.0, f64::max)
        })
        .fold(0.0, f64::max)
}

/// The drill passes when the joints were moving at the stop, came to rest in time and never decelerated faster than their limit (judged by [peak_decel]'s median slope over six distinct readings, so neither a drive that reports slower than the loop nor one late frame stamp reads as braking in one lump; tolerance as in the vcan check).
fn judge_stop<const N: usize>(
    speeds: &[[f64; N]],
    stamps: &[Instant],
    engage: usize,
    o: &Options,
) -> Result<String, String> {
    let peak = speeds[..engage]
        .iter()
        .flatten()
        .fold(0.0_f64, |m, v| m.max(v.abs()));
    if peak < 0.05 {
        return Err(format!(
            "the joints were not moving at the stop (peak {peak:.3} rad/s), so nothing was proven"
        ));
    }
    let rest = (engage..speeds.len())
        .find(|&k| speeds[k..].iter().flatten().all(|v| v.abs() < STILL_RAD_S))
        .ok_or("the joints did not come to rest")?;
    // Time is the samples' own capture times, not the nominal period: a loop tick that ran late stretches the gap between two readings, and dividing by the nominal gap would read that as braking harder.
    let secs = |a: usize, b: usize| stamps[b].saturating_duration_since(stamps[a]).as_secs_f64();
    let took = secs(engage, rest);
    let allowed = peak / o.decel_rad_s2 + 0.5;
    let worst = peak_decel(speeds, stamps, engage, o.hz);
    let detail = format!(
        "from {peak:.2} rad/s to rest in {took:.2} s (allowed {allowed:.2} s), decel {worst:.2} against {} rad/s^2",
        o.decel_rad_s2
    );
    if took > allowed || worst > o.decel_rad_s2 * 1.25 {
        Err(detail)
    } else {
        Ok(detail)
    }
}

fn preconditions(joints: &[&Joint]) -> Result<(), String> {
    let first = joints.first().ok_or("the layout has no joints on bus 0")?;
    if joints.len() > 4 {
        return Err("commissioning handles up to 4 joints on a bus".into());
    }
    if !matches!(first.vendor, Vendor::Odrive | Vendor::Rmd | Vendor::Cia402) {
        return Err("commissioning supports odrive, rmd and cia402 joints".into());
    }
    if joints.iter().any(|j| j.vendor != first.vendor) {
        return Err("commissioning takes one vendor per bus".into());
    }
    if joints.iter().any(|j| j.mode != ControlMode::Torque) {
        return Err("the jog and the drill run in torque mode: give the layout mode=torque for commissioning".into());
    }
    Ok(())
}

fn firmware(joints: &[&Joint], scanned: &Scan) -> Stage {
    let results = joints.iter().enumerate().map(|(i, j)| {
        let node = scanned.nodes.iter().find(|n| n.id == j.id);
        let outcome = match (j.vendor, node) {
            (_, None) => Err("did not answer".to_string()),
            (Vendor::Odrive, Some(n)) => n
                .version
                .ok_or(
                    "no Get_Version reply: the firmware cannot be checked, so nothing will move"
                        .to_string(),
                )
                .and_then(|v| firmware_gate(v).map(|()| v))
                .and_then(|v| lookup(v).map_err(|e| format!("{e}")))
                .map(|e| {
                    format!(
                        "firmware {}.{}.{}, endpoints known",
                        e.version.fw[0], e.version.fw[1], e.version.fw[2]
                    )
                }),
            (Vendor::Cia402, Some(n)) if n.identity.profile() == Some(402) => {
                Ok(format!("CiA 402 identity {:?}", n.identity))
            }
            (Vendor::Cia402, Some(_)) => Err("not a CiA 402 device".into()),
            (_, Some(_)) => {
                Ok("answered the status read (this drive reports no firmware version)".into())
            }
        };
        result(i, j, outcome)
    });
    per_joint("firmware", results.collect())
}

/// Writes the host-death protection and mode of every CiA 402 joint and reads each written object back.
fn configure_stage<S: Site>(site: &S, joints: &[&Joint]) -> Result<Stage, String> {
    let mut bus = site.rx()?;
    let mut results = Vec::new();
    for (i, j) in joints.iter().enumerate() {
        let (units, guard) = (j.cia_units()?, j.cia_guard()?);
        let timeout = Duration::from_millis(100);
        let outcome = configure(&mut bus, j.id, ControlMode::Torque, &units, guard, timeout)
            .map_err(|e| format!("configure: {e}"))
            .and_then(|refused| {
                let writes = config_writes(ControlMode::Torque, &units, guard);
                let mut checked = 0;
                for (n, w) in writes.iter().enumerate() {
                    let superseded = writes[n + 1..]
                        .iter()
                        .any(|x| (x.index, x.sub) == (w.index, w.sub));
                    if superseded || refused.contains(&(w.index, w.sub)) {
                        continue;
                    }
                    let mask = u32::MAX >> (32 - 8 * u32::from(w.bytes));
                    let got = read_object(&mut bus, j.id, w.index, w.sub, timeout)
                        .map_err(|e| format!("read back {:#06x}:{}: {e}", w.index, w.sub))?;
                    if got & mask != w.value & mask {
                        return Err(format!(
                            "{:#06x}:{} wrote {:#x}, read back {got:#x}",
                            w.index, w.sub, w.value
                        ));
                    }
                    checked += 1;
                }
                Ok(format!(
                    "{checked} objects written and read back, {} optional refused",
                    refused.len()
                ))
            });
        results.push(result(i, j, outcome));
    }
    Ok(per_joint("configure", results))
}

/// Silences the host for longer than the drive's consumer time and reads its statusword: a drive that quick-stops (or faults) by itself is protected against the host dying.
fn silence<S: Site>(site: &S, opts: &Options, j: &Joint) -> Result<String, String> {
    let (units, guard) = (j.cia_units()?, j.cia_guard()?);
    let codec = Cia402::<1>::new([j.id], [units], guard, opts.hz)?;
    let clock = site.clock();
    let (rx, mut tx) = site.pair_for(&codec.feedback_filters())?;
    arm::<_, _, _, 1>(&codec, &mut tx, &clock, opts.hz, &[])?;
    let mut sensor =
        CanSensor::<_, _, 1>::new(rx, codec.clone(), Duration::from_secs_f64(0.25 / opts.hz));
    let probe = codec.clone();
    let mut motor = CanMotor::<_, _, 1>::new(tx, codec).with_modes([ControlMode::Torque]);
    let mut next = clock.now();
    // The drive walks up its power states by itself; wait up to 3 s for Operation enabled, then hold it there for 100 ms.
    let mut enabled_for = 0;
    for _ in 0..(3.0 * opts.hz) as usize {
        next += Duration::from_secs_f64(1.0 / opts.hz);
        clock.sleep_until(next, Duration::ZERO);
        motor.write(&[0.0]).map_err(io)?;
        // Every drive on the bus answers each SYNC, so one read per cycle falls behind: read a burst.
        for _ in 0..BURST {
            let _ = sensor.read();
        }
        let up = probe.statusword(0) & STATE_MASK_HIGH == SW_ENABLED;
        enabled_for = if up { enabled_for + 1 } else { 0 };
        if enabled_for as f64 >= 0.1 * opts.hz {
            break;
        }
    }
    // Only this node's SDO replies (0x580 + id): the query reads one object.
    let (mut query, _) = site.pair_for(&[(0x580 + u32::from(j.id), 0x7FF)])?;
    let timeout = Duration::from_millis(200);
    let before = read_object(&mut query, j.id, 0x6041, 0, timeout)
        .map_err(|e| format!("statusword: {e}"))?;
    if before as u16 & STATE_MASK_HIGH != SW_ENABLED {
        return Err(format!(
            "the drive was not in Operation enabled before the test (statusword {before:#06x})"
        ));
    }
    let silent_for = Duration::from_millis(u64::from(guard.consumer_ms) * 3 + 100);
    clock.sleep_until(clock.now() + silent_for, Duration::ZERO);
    let after = read_object(&mut query, j.id, 0x6041, 0, timeout)
        .map_err(|e| format!("statusword: {e}"))?;
    if tripped(after as u16) {
        Ok(format!(
            "quick stop by itself after {} ms of host silence (statusword {after:#06x})",
            silent_for.as_millis()
        ))
    } else {
        Err(format!(
            "still not quick-stopped after {} ms of host silence (statusword {after:#06x})",
            silent_for.as_millis()
        ))
    }
}

/// Sets each RMD drive's protection time and checks the drive echoes the command, as the protocol says it replies with the same frame.
fn configure_rmd<S: Site>(site: &S, joints: &[&Joint]) -> Result<Stage, String> {
    let (mut rx, mut tx) = site.pair()?;
    let clock = site.clock();
    let mut results = Vec::new();
    for (i, j) in joints.iter().enumerate() {
        let (sent, reply) =
            Rmd::<1>::new([j.id], RMD_X8_NM_PER_A, 0)?.encode_watchdog(0, RMD_PROTECT_MS);
        tx.send(&sent).map_err(io)?;
        let deadline = clock.now() + Duration::from_millis(100);
        let outcome = loop {
            let Some(left) = deadline
                .checked_duration_since(clock.now())
                .filter(|d| !d.is_zero())
            else {
                break Err("no echo of the protection-time command".to_string());
            };
            match rx.recv(left).map_err(io)? {
                Some(f) if f.id == reply.id && f.len == 8 && f.data == reply.data => {
                    break Ok(format!(
                        "protection time {RMD_PROTECT_MS} ms set and echoed by the drive"
                    ));
                }
                _ => {}
            }
        };
        results.push(result(i, j, outcome));
    }
    Ok(per_joint("configure", results))
}

/// Enables the watchdog of each ODrive axis 0 (timeout [PROTECT_MS]) with the endpoint ids of the given build's file; the drive resets it with every command, so nothing feeds it separately. Whether it took effect is proved by the host-silence stage.
fn configure_odrive<S: Site>(
    site: &S,
    joints: &[&Joint],
    scanned: &Scan,
    json: &str,
) -> Result<Stage, String> {
    let (_rx, mut tx) = site.pair()?;
    let mut results = Vec::new();
    for (i, j) in joints.iter().enumerate() {
        let outcome = scanned
            .nodes
            .iter()
            .find(|n| n.id == j.id)
            .and_then(|n| n.version)
            .ok_or_else(|| "no Get_Version reply".to_string())
            .and_then(|v| watchdog_from_flat(resolve_flat(json, v)?, v))
            .and_then(|w| {
                let codec = ODrive::<1>::new([j.id])?;
                let timeout = (f64::from(PROTECT_MS) / 1e3) as f32;
                for f in [
                    codec.write_param(0, w.timeout, timeout.to_bits()),
                    codec.write_param(0, w.enable, 1),
                ] {
                    tx.send(&f).map_err(io)?;
                }
                Ok(format!("watchdog enabled with a {PROTECT_MS} ms timeout"))
            });
        results.push(result(i, j, outcome));
    }
    Ok(per_joint("configure", results))
}

/// Whether the endpoints file (or '--endpoints bundled') fits the firmware and hardware every ODrive reports and has the watchdog parameters this crate writes.
fn endpoints_lint(joints: &[&Joint], scanned: &Scan, json: &str) -> Stage {
    let results = joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let outcome = scanned
                .nodes
                .iter()
                .find(|n| n.id == j.id)
                .and_then(|n| n.version)
                .ok_or_else(|| "no Get_Version reply".to_string())
                .and_then(|v| watchdog_from_flat(resolve_flat(json, v)?, v))
                .map(|_| {
                    "the endpoints file matches the drive's firmware and hardware".to_string()
                });
            result(i, j, outcome)
        })
        .collect();
    per_joint("endpoints", results)
}

/// Reads in a row that find nothing new before an ODrive's 'latest' decides the backlog is empty: a read that stops at a fault report or a frame without a measurement (a heartbeat) leaves the sequence unchanged without the backlog being drained. Each empty read costs a bus timeout, which the other callers' virtual time cannot spare, so they use 1.
const ODRIVE_IDLE_READS: usize = 4;

/// The newest sample waiting on 'sensor' (a drive that streams feedback leaves a backlog behind a silence). Once a sample is in hand it stops at 'budget', since a drive reporting every 2 ms delivers a new sample before the idle reads can add up and the freshest one is the one wanted.
fn latest(
    sensor: &mut impl SensorInput<1>,
    idle_reads: usize,
    clock: &impl Clock,
    budget: Duration,
) -> Option<Sample<1>> {
    let (mut last, mut idle): (Option<Sample<1>>, usize) = (None, 0);
    let end = clock.now() + budget;
    for _ in 0..4000 {
        if last.is_some() && clock.now() >= end {
            break;
        }
        match sensor.read() {
            Ok(s) if last.is_some_and(|l| l.sequence == s.sequence) => {
                idle += 1;
                if idle == idle_reads {
                    break;
                }
            }
            Ok(s) => (last, idle) = (Some(s), 0),
            // A drive fault report (the heartbeat after a watchdog expiry) errors the read.
            Err(_) => idle += 1,
        }
        if idle == idle_reads {
            break;
        }
    }
    last
}

/// Spins an RMD joint at low torque, goes silent for three protection times, then reads its speed with a zero-torque command: a drive that cut its output has slowed to under half its speed, one that kept the torque has not.
fn silence_rmd<S: Site>(site: &S, opts: &Options, j: &Joint) -> Result<String, String> {
    silence_torque(
        site,
        opts,
        Rmd::<1>::new([j.id], RMD_X8_NM_PER_A, 0)?,
        None,
        1,
    )
}

/// The same proof for an ODrive whose watchdog [configure_odrive] set: its axis is armed first and drops out of closed loop when the host goes silent.
fn silence_odrive<S: Site>(site: &S, opts: &Options, j: &Joint) -> Result<String, String> {
    let codec = ODrive::<1>::new([j.id])?;
    let pre = vec![codec.clear_errors(0)];
    silence_torque(site, opts, codec, Some(pre), ODRIVE_IDLE_READS)
}

fn silence_torque<S: Site, C: JointCodec + Copy>(
    site: &S,
    opts: &Options,
    codec: C,
    arm_with: Option<Vec<Frame>>,
    idle_reads: usize,
) -> Result<String, String> {
    let clock = site.clock();
    let (rx, mut tx) = site.pair_for(&codec.feedback_filters())?;
    if let Some(pre) = arm_with {
        arm::<_, _, _, 1>(&codec, &mut tx, &clock, opts.hz, &pre)?;
    }
    let period = Duration::from_secs_f64(1.0 / opts.hz);
    let mut sensor = CanSensor::<_, _, 1>::new(rx, codec, period / 4);
    let mut motor = CanMotor::<_, _, 1>::new(tx, codec).with_modes([ControlMode::Torque]);
    let (mut next, mut origin, mut before) = (clock.now(), None, 0.0_f64);
    let spin_end = clock.now() + Duration::from_millis(300);
    while clock.now() < spin_end {
        next += period;
        clock.sleep_until(next, Duration::ZERO);
        motor.write(&[opts.torque_cap_nm / 2.0]).map_err(io)?;
        if let Some(s) = latest(&mut sensor, idle_reads, &clock, period) {
            let start = *origin.get_or_insert(s.values[0]);
            before = s.velocities[0];
            if (s.values[0] - start).abs() > opts.window_rad {
                motor.write(&[0.0]).map_err(io)?;
                return Err("the joint left the soft window".into());
            }
        }
    }
    if before.abs() < MOVING_RAD_S {
        return Err(format!(
            "the joint did not spin up ({before:.2} rad/s), so nothing was proven"
        ));
    }
    let silent = Duration::from_millis(u64::from(PROTECT_MS) * 3 + 100);
    clock.sleep_until(clock.now() + silent, Duration::ZERO);
    let _ = latest(&mut sensor, idle_reads, &clock, period * 5);
    motor.write(&[0.0]).map_err(io)?;
    clock.sleep_until(clock.now() + Duration::from_millis(10), Duration::ZERO);
    let after =
        latest(&mut sensor, idle_reads, &clock, period * 5).map_or(f64::NAN, |s| s.velocities[0]);
    // Leave the joint at rest, so the drill that follows starts from standstill.
    let mut speed = after;
    for _ in 0..(5.0 * opts.hz) as usize {
        if speed.abs() < STILL_RAD_S {
            break;
        }
        next = clock.now() + period;
        clock.sleep_until(next, Duration::ZERO);
        motor.write(&[0.0]).map_err(io)?;
        speed = latest(&mut sensor, idle_reads, &clock, period).map_or(speed, |s| s.velocities[0]);
    }
    if speed.abs() >= STILL_RAD_S {
        return Err(format!(
            "the joint did not come to rest after the test ({speed:.2} rad/s)"
        ));
    }
    if after.abs() < 0.5 * before.abs() {
        Ok(format!("output cut by itself: {before:.2} rad/s before {} ms of host silence, {after:.2} rad/s after", silent.as_millis()))
    } else {
        Err(format!("still turning after {} ms of host silence ({before:.2} rad/s before, {after:.2} after)", silent.as_millis()))
    }
}

fn describe(findings: &[Finding]) -> String {
    findings
        .iter()
        .map(|f| format!("{f:?}"))
        .collect::<Vec<_>>()
        .join("; ")
}

/// Runs every stage in order and stops at the first refusal; 'confirm' is asked once, before any motion, with a summary of what will move.
pub fn run<S: Site>(
    site: &S,
    layout: &Layout,
    opts: &Options,
    interface: &str,
    confirm: &mut dyn FnMut(&str) -> bool,
) -> Report {
    let joints: Vec<&Joint> = layout.joints.iter().filter(|j| j.bus == 0).collect();
    let mut report = Report {
        interface: interface.into(),
        vendor: joints
            .first()
            .map_or("none".into(), |j| format!("{:?}", j.vendor).to_lowercase()),
        dry_run: opts.dry_run,
        confirmed: "none",
        stages: Vec::new(),
        refused: false,
    };
    let refuse = |report: &mut Report, name, detail: String| {
        report.stages.push(stage(name, Status::Fail, detail));
        report.refused = true;
    };
    if let Err(e) = preconditions(&joints) {
        refuse(&mut report, "layout", e);
        return report;
    }
    if !opts.dry_run {
        if let Some(why) = crate::safety::bringup_clamp_check(opts.torque_cap_nm, opts.allow_limits)
        {
            refuse(&mut report, "limits", why);
            return report;
        }
    }
    let scanned = site.rx().and_then(|mut bus| {
        let budget = *layout.buses.first().ok_or("the layout has no bus 0")?;
        let expected: Vec<Joint> = joints.iter().map(|j| **j).collect();
        scan(
            &mut bus,
            &expected,
            budget,
            Duration::from_secs_f64(opts.scan_seconds),
        )
        .map_err(io)
    });
    let scanned = match scanned {
        Ok(s) if s.findings.is_empty() => s,
        Ok(s) => {
            refuse(&mut report, "scan", describe(&s.findings));
            return report;
        }
        Err(e) => {
            refuse(&mut report, "scan", e);
            return report;
        }
    };
    report.stages.push(stage(
        "scan",
        Status::Pass,
        format!(
            "{} nodes, bus load {:.1} %, no unknown nodes, collisions or drive errors",
            scanned.nodes.len(),
            scanned.load * 100.0
        ),
    ));
    let fw = firmware(&joints, &scanned);
    let fw_ok = fw.status == Status::Pass;
    report.stages.push(fw);
    let skip = |name, why: &str| stage(name, Status::Skipped, why);
    // A dry run also lints the endpoints file against the firmware and hardware each drive reports, so a wrong file is found before anything is written.
    if let (true, Some(json), Vendor::Odrive) = (opts.dry_run, &opts.endpoints, joints[0].vendor) {
        report.stages.push(endpoints_lint(&joints, &scanned, json));
    }
    if !fw_ok || opts.dry_run {
        let why = if opts.dry_run {
            "dry run"
        } else {
            "firmware check failed"
        };
        for name in ["configure", "confirm", "jog", "host_silence", "safe_stop"] {
            report.stages.push(skip(name, why));
        }
        return report;
    }

    let cia = joints[0].vendor == Vendor::Cia402;
    let rmd = joints[0].vendor == Vendor::Rmd;
    report.stages.push(if cia {
        configure_stage(site, &joints).unwrap_or_else(|e| stage("configure", Status::Fail, e))
    } else if rmd {
        configure_rmd(site, &joints).unwrap_or_else(|e| stage("configure", Status::Fail, e))
    } else if let Some(json) = &opts.endpoints {
        configure_odrive(site, &joints, &scanned, json)
            .unwrap_or_else(|e| stage("configure", Status::Fail, e))
    } else {
        skip(
            "configure",
            "this crate writes no parameters to this vendor's drives",
        )
    });
    if report
        .stages
        .last()
        .is_some_and(|s| s.status == Status::Fail)
    {
        for name in ["confirm", "jog", "host_silence", "safe_stop"] {
            report.stages.push(skip(name, "configure failed"));
        }
        return report;
    }

    let summary = format!(
        "{} {} joint(s) will move: a jog of at most 0.05 rad inside a {} rad window at up to {} N m, then a safe-stop drill. The e-stop must be in reach.",
        joints.len(),
        report.vendor,
        opts.window_rad,
        opts.torque_cap_nm
    );
    if opts.yes {
        report.confirmed = "assumed_yes";
        report
            .stages
            .push(stage("confirm", Status::Pass, "assumed by --yes (CI only)"));
    } else if confirm(&summary) {
        report.confirmed = "typed";
        report
            .stages
            .push(stage("confirm", Status::Pass, "typed y"));
    } else {
        refuse(
            &mut report,
            "confirm",
            "the operator did not confirm".into(),
        );
        for name in ["jog", "host_silence", "safe_stop"] {
            report.stages.push(skip(name, "not confirmed"));
        }
        return report;
    }

    // Index homing turns the motor, so it runs only after the operator confirmed; a failure leaves the axis idle and ends the run.
    let searches: Vec<JointResult> = joints
        .iter()
        .enumerate()
        .filter(|(_, j)| j.homes_by_index())
        .map(|(i, j)| result(i, j, index_search(site, j)))
        .collect();
    if !searches.is_empty() {
        let stage = per_joint("index", searches);
        let failed = stage.status == Status::Fail;
        report.stages.push(stage);
        if failed {
            for name in ["jog", "host_silence", "safe_stop"] {
                report.stages.push(skip(name, "index search failed"));
            }
            return report;
        }
    }

    let jog = Jog { site, opts };
    let jogs = joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let mut r = result(i, j, dispatch::<_, 1>(&[*j], &jog));
            r.worst_wait_us = JOG_WAIT_US.with(Cell::get);
            r
        })
        .collect();
    report.stages.push(per_joint("jog", jogs));

    let silences = joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            if cia {
                result(i, j, silence(site, opts, j))
            } else if rmd {
                result(i, j, silence_rmd(site, opts, j))
            } else if opts.endpoints.is_some() {
                result(i, j, silence_odrive(site, opts, j))
            } else {
                JointResult {
                    joint: i,
                    id: j.id,
                    status: Status::Unsupported,
                    worst_wait_us: None,
                    detail:
                        "no host-silence reaction this crate can configure or observe on this drive (give the build's flat_endpoints.json to set the ODrive watchdog)"
                            .into(),
                }
            }
        })
        .collect();
    report.stages.push(per_joint("host_silence", silences));

    let drill = Drill { site, opts };
    let outcome = match joints.len() {
        1 => dispatch::<_, 1>(&joints, &drill),
        2 => dispatch::<_, 2>(&joints, &drill),
        3 => dispatch::<_, 3>(&joints, &drill),
        _ => dispatch::<_, 4>(&joints, &drill),
    };
    let (status, detail) = match outcome {
        Ok(d) => (Status::Pass, d),
        Err(d) => (Status::Fail, d),
    };
    report.stages.push(stage("safe_stop", status, detail));
    if opts.verify_estop && joints[0].vendor == Vendor::Odrive {
        report
            .stages
            .push(estop_stage(site, &joints, opts, confirm));
    }
    report
}

/// The hardware e-stop check: the operator confirms, presses the e-stop, and every drive must show its power cut; no confirmation, no bus or a drive that stays on fails the stage.
fn estop_stage<S: Site>(
    site: &S,
    joints: &[&Joint],
    opts: &Options,
    confirm: &mut dyn FnMut(&str) -> bool,
) -> Stage {
    let prompt = format!(
        "Hardware e-stop check: after you type y, press the e-stop within {} s. Every drive must then lose power (silent for {} ms, or a DC-bus undervoltage error). Power the drives back up afterwards.",
        opts.estop_window.as_secs_f64(),
        opts.estop_silence.as_millis()
    );
    if !confirm(&prompt) {
        return stage(
            "estop",
            Status::Fail,
            "the operator did not confirm the e-stop check",
        );
    }
    let nodes: Vec<u8> = joints.iter().map(|j| j.id).collect();
    let outcome = site.rx().and_then(|mut bus| {
        verify_power_cut(
            &mut bus,
            &site.clock(),
            &nodes,
            opts.estop_window,
            opts.estop_silence,
        )
    });
    match outcome {
        Ok(d) => stage("estop", Status::Pass, d),
        Err(d) => stage("estop", Status::Fail, d),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sensor side reads the time the motor side wrote, measured from the one origin they share, with no lock between them.
    #[test]
    fn the_keepalive_clock_measures_the_quiet_time_since_the_last_write_from_a_shared_origin() {
        let t0 = std::time::Instant::now();
        let writer = LastWrite::new(t0);
        let reader = writer.clone();
        let at = |ms: u64| t0 + Duration::from_millis(ms);
        assert_eq!(reader.quiet_for(at(30)), Duration::from_millis(30));
        writer.set(at(30));
        assert_eq!(reader.quiet_for(at(30)), Duration::ZERO);
        assert_eq!(reader.quiet_for(at(80)), Duration::from_millis(50));
        writer.set(at(80));
        assert_eq!(reader.quiet_for(at(90)), Duration::from_millis(10));
        // A clock reading older than the origin reads as no time passed rather than panicking.
        assert_eq!(
            reader.quiet_for(t0 - Duration::from_millis(1)),
            Duration::ZERO
        );
    }
}

#[cfg(test)]
mod retry_tests {
    use super::*;

    #[test]
    fn a_stale_sensor_stop_is_retried_only_when_the_feedback_came_back() {
        let stop = |verdict: String| {
            Err::<String, String>(format!(
                "stopped (Some(StaleSensor)) after moved 0.022 rad; {verdict}"
            ))
        };
        for loop_side in [true, false] {
            let stall = stop(stale_verdict(loop_side, true));
            assert!(
                retry_jog(&stall, true) && retry_jog(&stall, false),
                "loop_side {loop_side}"
            );
            let fault = stop(stale_verdict(loop_side, false));
            assert!(
                !retry_jog(&fault, true) && !retry_jog(&fault, false),
                "a silent drive, loop_side {loop_side}"
            );
        }
        assert!(stale_verdict(true, true).contains("loop/runner side"));
        assert!(stale_verdict(false, true).contains("drive sim/bus side"));
    }

    #[test]
    fn the_loop_side_is_named_by_a_frame_that_waited_in_the_socket_or_a_runner_stall() {
        let seen = |ms| Seen {
            backlog_max: Duration::from_millis(ms),
            ..Seen::default()
        };
        let idle = crate::stats::StatsSummary::default();
        let stalled = crate::stats::StatsSummary {
            wake_max_all_us: 6600.0,
            ..idle
        };
        assert!(
            !seen(0).loop_side(&idle),
            "read promptly, nothing late: the sim side"
        );
        assert!(
            !seen(2).loop_side(&idle),
            "a frame waited 2 ms to be read, but no read was recorded as quiet"
        );
        assert!(seen(0).loop_side(&stalled), "the runner stalled");
    }

    #[test]
    fn a_socket_wait_blames_the_loop_only_when_feedback_was_quiet_at_the_last_read() {
        let now = std::time::Instant::now();
        let seen = |quiet_us: u64, wait_us: u64| Seen {
            read_at: Some(now),
            feedback_at: now.checked_sub(Duration::from_micros(quiet_us)),
            backlog_max: Duration::from_micros(wait_us),
            ..Seen::default()
        };
        let idle = crate::stats::StatsSummary {
            wake_max_all_us: 22.0,
            ..Default::default()
        };
        // Job 155273169760 run 3: a 1.4 ms socket wait, feedback 0.0 ms old at the last read, worst wake 22 us.
        assert!(!seen(0, 1400).loop_side(&idle));
        assert!(stale_verdict(seen(0, 1400).loop_side(&idle), false).contains("drive sim/bus side"));
        // A true loop-side stall: the wait is at least 1 ms and feedback was stale at the last read.
        assert!(seen(3000, 3200).loop_side(&idle));
        assert!(
            stale_verdict(seen(3000, 3200).loop_side(&idle), false).contains("loop/runner side")
        );
    }

    struct Scripted(std::vec::IntoIter<Result<(), &'static str>>);

    impl SensorInput<1> for Scripted {
        fn read(&mut self) -> Result<Sample<1>, IoError> {
            match self.0.next() {
                Some(Ok(())) => Ok(Sample {
                    values: [0.0],
                    velocities: [0.0],
                    captured_at: Instant::now(),
                    sequence: 1,
                    torques: [0.0],
                }),
                Some(Err(kind)) => Err(IoError { kind }),
                None => Err(IoError {
                    kind: "no CAN feedback yet",
                }),
            }
        }
    }

    #[test]
    fn the_resume_probe_reports_when_feedback_came_back_or_that_it_never_did() {
        let scripted = |reads: Vec<Result<(), &'static str>>| Scripted(reads.into_iter());
        let back = resume_probe(
            &mut scripted(vec![
                Err("no CAN feedback yet"),
                Err("no CAN feedback yet"),
                Ok(()),
            ]),
            Duration::from_millis(100),
        );
        assert!(back.resumed_after.is_some());
        assert_eq!((back.reads, back.samples), (3, 1));
        let text = back.brief();
        assert!(
            text.starts_with("resume probe: resumed_after_ms "),
            "{text}"
        );
        assert!(
            text.contains("3 read(s), 1 with a sample, last read: feedback"),
            "{text}"
        );

        let silent = resume_probe(&mut scripted(vec![]), Duration::from_millis(5));
        assert!(silent.resumed_after.is_none());
        assert!(silent.waited >= Duration::from_millis(5));
        assert_eq!(silent.samples, 0);
        let text = silent.brief();
        assert!(
            text.starts_with("resume probe: not resumed, waited_ms "),
            "{text}"
        );
        assert!(text.ends_with("last read: no CAN feedback yet"), "{text}");
        // The probe text never carries the retry tag, so the retry decision stays with stale_verdict.
        assert!(!text.contains(SENSOR_STALL));

        let broken = resume_probe(
            &mut scripted(vec![Err("bus down")]),
            Duration::from_millis(100),
        );
        assert!(broken.resumed_after.is_none());
        assert!(
            broken.brief().ends_with("last read: read error: bus down"),
            "{}",
            broken.brief()
        );
    }

    #[test]
    fn a_silent_bus_is_the_sim_side_however_long_the_longest_socket_wait_was_earlier() {
        let now = std::time::Instant::now();
        let seen = |quiet_ms: u64, wait_ms: u64| Seen {
            read_at: Some(now),
            feedback_at: now.checked_sub(Duration::from_millis(quiet_ms)),
            backlog_max: Duration::from_millis(wait_ms),
            ..Seen::default()
        };
        let idle = crate::stats::StatsSummary::default();
        assert!(
            !seen(7, 1).loop_side(&idle),
            "no feedback for 7 ms and no frame waited that long: the bus was silent"
        );
        let wake_1_2_ms = crate::stats::StatsSummary {
            wake_max_all_us: 1200.0,
            ..idle
        };
        assert!(
            !seen(7, 1).loop_side(&wake_1_2_ms),
            "a 1.2 ms wake cannot explain 7 ms of quiet"
        );
        assert!(
            seen(1, 1).loop_side(&wake_1_2_ms),
            "a 1.2 ms wake explains 1 ms of quiet"
        );
        assert!(
            seen(7, 8).loop_side(&idle),
            "a frame waited 8 ms in the socket, long enough to explain 7 ms of quiet"
        );
        assert!(
            !seen(0, 2).loop_side(&idle),
            "fresh feedback at the last read: an earlier 2 ms wait does not explain the stop"
        );
    }

    #[test]
    fn a_controller_side_deadline_miss_is_not_retried_and_a_runner_stall_is() {
        let miss = |why: &str| {
            Err::<String, String>(format!(
                "stopped (Some(DeadlineMisses)) after moved 0.022 rad{why}"
            ))
        };
        let runner = miss(&format!("; {RUNNER_STALL}"));
        let controller = miss("; host: 0 wake(s) of 1 ms or more");
        assert!(retry_jog(&runner, true));
        assert!(
            !retry_jog(&controller, true),
            "SCHED_FIFO granted: the controller's miss is a fault"
        );
        assert!(
            retry_jog(&controller, false),
            "no SCHED_FIFO: any missed deadline is the host's"
        );
        let stale = Err::<String, String>(format!("stopped (Some(StaleSensor)); {RUNNER_STALL}"));
        assert!(!retry_jog(&stale, true) && !retry_jog(&stale, false));
        assert!(!retry_jog(&Ok("moved".into()), false));
    }
}

#[cfg(test)]
mod judge_tests {
    use super::*;

    /// A stop from 'v0' at 'decel' rad/s^2 sampled at 1 kHz, the sample at index 'late' taken 'by' s later than its slot (and every one after it).
    fn stop(decel: f64, late: Option<(usize, f64)>) -> (Vec<[f64; 1]>, Vec<Instant>, usize) {
        let t0 = Instant::now();
        let (mut speeds, mut stamps) = (Vec::new(), Vec::new());
        for k in 0..400 {
            let shift = late.map_or(0.0, |(at, by)| if k >= at { by } else { 0.0 });
            let t = k as f64 * 1e-3 + shift;
            speeds.push([(0.3 + (k % 2) as f64 * 1e-4 - decel * (t - 0.1).max(0.0)).max(0.0)]);
            stamps.push(t0 + Duration::from_secs_f64(t));
        }
        (speeds, stamps, 100)
    }

    #[test]
    fn a_late_tick_in_a_stop_at_the_limit_is_not_read_as_braking_harder() {
        let o = Options::default();
        let (v, t, e) = stop(o.decel_rad_s2, Some((130, 1.4e-3)));
        let nominal: Vec<Instant> = (0..v.len())
            .map(|k| t[0] + Duration::from_secs_f64(k as f64 * 1e-3))
            .collect();
        assert!(
            judge_stop(&v, &nominal, e, &o).is_err(),
            "on nominal time the late tick reads as over 1.25x the limit"
        );
        assert!(
            judge_stop(&v, &t, e, &o).is_ok(),
            "on capture times it is the 5 rad/s^2 stop it was"
        );
    }

    #[test]
    fn a_read_that_ran_late_in_a_stop_at_the_limit_is_judged_on_the_frames_arrival() {
        let o = Options::default();
        let (v, arrival, e) = stop(o.decel_rad_s2, None);
        // One read ran 1.8 ms after its frame arrived (a late wake): the median slope shrugs it off on read times too, and arrival times show the 5 rad/s^2 stop.
        let mut read = arrival.clone();
        read[130] += Duration::from_secs_f64(1.8e-3);
        assert!(judge_stop(&v, &read, e, &o).is_ok());
        assert!(judge_stop(&v, &arrival, e, &o).is_ok());
    }

    /// A 250 Hz drive's stop from 0.3 rad/s at 'decel', with every frame in 'late' (index, seconds) stamped that much after it arrived.
    fn at_250_hz(decel: f64, late: &[(usize, f64)]) -> (Vec<[f64; 1]>, Vec<Instant>, usize) {
        let t0 = Instant::now();
        let (mut speeds, mut stamps) = (Vec::new(), Vec::new());
        for k in 0..120 {
            let t = k as f64 * 4e-3;
            let by = late.iter().find(|l| l.0 == k).map_or(0.0, |l| l.1);
            speeds.push([(0.3 - decel * (t - 0.04).max(0.0)).max(0.0)]);
            stamps.push(t0 + Duration::from_secs_f64(t + by));
        }
        (speeds, stamps, 10)
    }

    #[test]
    fn one_frame_stamped_late_does_not_read_a_stop_at_the_limit_as_braking_harder() {
        let o = Options::default();
        // 5.9 rad/s^2 is the stop the sim drive makes (1.18x the limit, inside the 1.25x tolerance); the frame at index 12 is stamped 3 ms late.
        let (v, t, e) = at_250_hz(5.9, &[(12, 3e-3)]);
        let secs = |a: usize, b: usize| t[b].duration_since(t[a]).as_secs_f64();
        let one_pair = (v[12][0] - v[17][0]) / secs(12, 17);
        assert!(
            one_pair > 1.25 * o.decel_rad_s2,
            "the jitter must be big enough to fool a single pair of endpoints: {one_pair:.2}"
        );
        // The method absorbs one outlying stamp per window of six readings, not a run of them.
        assert!(
            judge_stop(&v, &t, e, &o).is_ok(),
            "{:?}",
            judge_stop(&v, &t, e, &o)
        );
    }

    #[test]
    fn a_stop_that_really_brakes_too_hard_fails_with_or_without_jitter() {
        let o = Options::default();
        for decel in [7.0, 8.0, 12.0] {
            for late in [vec![], vec![(12, 3e-3)], vec![(12, -3e-3)]] {
                let (v, t, e) = at_250_hz(decel, &late);
                assert!(
                    judge_stop(&v, &t, e, &o).is_err(),
                    "{decel} rad/s^2 with {late:?}"
                );
            }
        }
    }

    #[test]
    fn a_stop_that_really_brakes_too_hard_still_fails() {
        let o = Options::default();
        let (v, t, e) = stop(8.0, None);
        assert!(judge_stop(&v, &t, e, &o).is_err());
    }
}

#[cfg(test)]
mod wait_note_tests {
    use super::wait_note;

    #[test]
    fn a_long_wait_that_ended_with_a_frame_is_told_apart_from_a_late_timed_out_wait() {
        let frame = wait_note(6997, 370.0);
        assert!(frame.contains("waited 6997 us in ppoll"), "{frame}");
        assert!(frame.contains("ended with a frame arriving"), "{frame}");
        let late = wait_note(6800, 6400.0);
        assert!(late.contains("a timed-out wait woke late"), "{late}");
        let short = wait_note(556, 96.0);
        assert!(short.contains("a timed-out wait woke late"), "{short}");
    }
}

#[cfg(test)]
mod worst_wait_json_tests {
    use super::{note_jog_wait, stage_worst_wait_us, JOG_WAIT_US};
    use std::cell::Cell;

    #[test]
    fn a_new_report_gives_the_jog_stages_worst_wait_and_a_legacy_report_without_the_field_gives_none(
    ) {
        let new: serde_json::Value = serde_json::from_str(r#"{"schema":"control.commission/1","stages":[{"stage":"scan","status":"pass"},{"stage":"jog","status":"pass","worst_wait_us":6997,"joints":[{"joint":0,"worst_wait_us":6997}]}]}"#).unwrap();
        assert_eq!(stage_worst_wait_us(&new, "jog"), Some(6997));
        assert_eq!(stage_worst_wait_us(&new, "scan"), None);
        let legacy: serde_json::Value = serde_json::from_str(r#"{"schema":"control.commission/1","stages":[{"stage":"jog","status":"fail","detail":"stopped (DeadlineMisses)","joints":[{"joint":0,"id":1,"status":"fail","detail":"stopped"}]}]}"#).unwrap();
        assert_eq!(stage_worst_wait_us(&legacy, "jog"), None);
        assert_eq!(stage_worst_wait_us(&legacy, "missing"), None);
    }

    #[test]
    fn the_jog_keeps_the_longest_worst_wait_of_its_attempts() {
        JOG_WAIT_US.with(|w| w.set(None));
        note_jog_wait(6997);
        note_jog_wait(558);
        assert_eq!(JOG_WAIT_US.with(Cell::get), Some(6997));
    }
}
