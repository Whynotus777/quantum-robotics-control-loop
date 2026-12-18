//! Bus-agnostic CAN joint I/O: frame bus and codec traits plus a `SensorInput`/`MotorOutput` pair over them, so any bus (SocketCAN, in-memory) and any vendor layout plug in without touching the allocation-free loop.
//!
//! Layers: [`FrameBus`] moves classic 8-byte frames, a [`JointCodec`] maps joints to frames
//! ([`generic::GenericV1`] is the vendor-neutral layout), and [`CanSensor`] / [`CanMotor`] implement the
//! loop's traits on top. A vendor codec (CubeMars AK, MyActuator RMD-X, ODrive, ...) is one more module implementing [`JointCodec`].

pub mod ak_servo;
pub mod bringup;
pub mod bus_diag;
pub mod bus_load;
pub mod cia402;
pub mod cubemars;
pub mod day_one_diff;
pub mod day_one_receipt;
pub mod day_one_trend;
pub mod detection;
pub mod driver;
pub mod estop_check;
pub mod fleet;
pub mod generic;
pub mod home_bus;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod home_stage;
pub mod layout;
pub mod mem;
pub mod mixed;
pub mod myactuator;
pub mod odrive;
pub mod odrive_address;
pub mod odrive_diag;
pub mod odrive_endpoints;
pub mod odrive_index;
pub mod queuing;
pub mod scan;
pub mod scenarios;
pub mod schedule;
pub mod shard;
pub mod sim_cia402;
pub mod sim_drive;
pub mod sim_odrive;
pub mod simrun;
pub mod simtime;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socket;
pub mod stepped;

use std::time::{Duration, Instant};

use crate::traits::IoError;

pub use ak_servo::AkServo;
pub use cubemars::Ak;
pub use driver::{BringupTally, CanMotor, CanSensor};
pub use generic::{DriveMsg, GenericV1};
pub use mixed::Mixed;
pub use myactuator::Rmd;
pub use odrive::ODrive;

/// Most joints one bus carries: the joint index is a 6-bit field in the frame id.
pub const MAX_JOINTS: usize = 64;

/// Longest sleep between polls of several buses by the default `recv_many_stamped`.
const POLL_SLICE: Duration = Duration::from_micros(50);

/// A CAN data frame with an 11-bit or, if `extended`, 29-bit id and up to 8 data bytes; `Copy` so sending never allocates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Frame {
    pub id: u32,
    pub len: u8,
    pub data: [u8; 8],
    /// 29-bit extended identifier format (the AK servo protocol uses it).
    pub extended: bool,
}

impl Frame {
    /// Arbitration rank: the identifier as it appears on the wire, so a standard frame beats an extended one with the same leading 11 bits (its IDE bit is dominant).
    pub fn arbitration_key(&self) -> u64 {
        if self.extended {
            (u64::from(self.id >> 18) << 21) | (1 << 20) | (1 << 19) | u64::from(self.id & 0x3FFFF)
        } else {
            u64::from(self.id & 0x7FF) << 21
        }
    }
}

/// A frame with the instant it reached the host (when the bus delivered it, not when it was read) and which of the buses of a
/// multi-bus read it came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arrival {
    pub frame: Frame,
    pub at: Instant,
    pub bus: usize,
}

/// A CAN interface. Both calls are bounded in time and allocation-free.
/// A bus a host may send commands on. A SocketCAN [`socket::SocketBus`] opened on its own is not one: on a real interface its sends
/// are looped back to the sensor socket, and an AK command can decode as feedback. Host commands go through [`socket::Commander`],
/// cloned from the sensor socket by [`socket::SocketBus::open_pair`]. Simulated buses and socketpair ends have no loopback and are command buses.
pub trait CommandBus: FrameBus {}

impl CommandBus for mem::MemBus {}
impl CommandBus for simtime::SimBus {}

#[cfg(all(feature = "socketcan", target_os = "linux"))]
impl CommandBus for socket::SocketBus<socket::Shared> {}

#[cfg(all(feature = "socketcan", target_os = "linux"))]
impl CommandBus for socket::SocketBus<socket::Pair> {}

pub trait FrameBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError>;

    /// Next frame and the instant it arrived, waiting at most `timeout` (zero = poll); `Ok(None)` on timeout. A bus that
    /// cannot tell when a frame arrived stamps it with the time it is read.
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError>;

    /// Next frame, waiting at most `timeout` (zero = poll); `Ok(None)` on timeout.
    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, IoError> {
        Ok(self.recv_stamped(timeout)?.map(|(frame, _)| frame))
    }

    /// The time this bus's frames are stamped with: the system clock, or the virtual clock of a simulated bus.
    fn now(&self) -> Instant {
        Instant::now()
    }

    /// Next frame from any of `buses` with its arrival time and bus (the first bus with one waiting), within `timeout`. The
    /// default polls every bus in turn with short sleeps; implementations that can wait on all of them at once should override it.
    fn recv_many_stamped(buses: &mut [Self], timeout: Duration) -> Result<Option<Arrival>, IoError>
    where
        Self: Sized,
    {
        poll_many(buses, timeout)
    }

    /// [`Self::recv_many_stamped`] without the arrival.
    fn recv_many(buses: &mut [Self], timeout: Duration) -> Result<Option<Frame>, IoError>
    where
        Self: Sized,
    {
        Ok(Self::recv_many_stamped(buses, timeout)?.map(|a| a.frame))
    }
}

/// The portable `recv_many_stamped`: poll each bus without waiting, then sleep a slice and repeat until `timeout`.
pub fn poll_many<B: FrameBus>(
    buses: &mut [B],
    timeout: Duration,
) -> Result<Option<Arrival>, IoError> {
    if let [only] = buses {
        return Ok(only
            .recv_stamped(timeout)?
            .map(|(frame, at)| Arrival { frame, at, bus: 0 }));
    }
    let deadline = Instant::now() + timeout;
    loop {
        for (bus, endpoint) in buses.iter_mut().enumerate() {
            if let Some((frame, at)) = endpoint.recv_stamped(Duration::ZERO)? {
                return Ok(Some(Arrival { frame, at, bus }));
            }
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Ok(None);
        }
        std::thread::sleep(left.min(POLL_SLICE));
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ControlMode {
    /// The drive applies `torque_nm` only and ignores the position and velocity targets.
    #[default]
    Torque,
    /// The drive tracks `velocity_rad_s` with its own gains and adds `torque_nm` as feed-forward.
    Velocity,
    /// The drive tracks `position_rad` with its own gains, with `velocity_rad_s` and `torque_nm` as feed-forward.
    Position,
}

/// Host-to-drive setpoint for one joint (SI units).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct JointCommand {
    pub position_rad: f64,
    pub velocity_rad_s: f64,
    pub torque_nm: f64,
    pub mode: ControlMode,
}

impl JointCommand {
    /// The command that sends `value` as the setpoint of `mode`: N m, rad/s or rad.
    pub fn setpoint(mode: ControlMode, value: f64) -> Self {
        match mode {
            ControlMode::Torque => Self::torque(value),
            ControlMode::Velocity => Self {
                velocity_rad_s: value,
                mode,
                ..Self::default()
            },
            ControlMode::Position => Self {
                position_rad: value,
                mode,
                ..Self::default()
            },
        }
    }

    pub fn torque(torque_nm: f64) -> Self {
        Self {
            torque_nm,
            ..Self::default()
        }
    }
}

/// Drive-to-host measurement for one joint (SI units).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct JointFeedback {
    pub position_rad: f64,
    pub velocity_rad_s: f64,
    pub torque_nm: f64,
}

/// One decoded drive-to-host frame that matters to the loop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Rx {
    Feedback(usize, JointFeedback),
    /// A heartbeat from a healthy drive: proof that its fault channel is alive (see `CanSensor::with_health_timeout`).
    Health(usize),
    /// A drive reported its measured torque (N m), apart from its position feedback.
    Torque(usize, f64),
    /// The drive reports a fault (error flags, or not in its closed-loop state); the host treats it as a sensor error.
    Fault(usize),
}

/// Maps joints to wire frames. Implement it for a vendor layout; the loop and drivers stay unchanged.
pub trait JointCodec {
    fn encode_command(&self, joint: usize, cmd: &JointCommand) -> Frame;
    /// Frame telling the drive to cut torque and latch; the drive must treat repeats as no-ops.
    fn encode_estop(&self, joint: usize) -> Frame;
    /// Feedback or fault for a drive-to-host frame of this layout; `None` for anything else.
    fn decode(&self, frame: &Frame) -> Option<Rx>;
    /// `(id, mask)` receive filters covering every frame `decode` understands, so unrelated bus traffic never reaches the loop.
    fn feedback_filters(&self) -> Vec<(u32, u32)>;
    /// Frames that bring joint `joint` into `mode` before commands count (enter control mode, closed loop); none by default.
    fn arm(&self, _joint: usize, _mode: ControlMode) -> Vec<Frame> {
        Vec::new()
    }
    /// A frame the motor driver sends once per cycle on the bus of joint 'joint' after the commands (CANopen SYNC); none by default.
    fn sync_frame(&self, _joint: usize) -> Option<Frame> {
        None
    }
    /// How often the motor driver must send the host heartbeat on the bus of joint 'joint', by the bus clock whatever the loop rate; none for a codec that gates it by cycle in [heartbeat_frame](JointCodec::heartbeat_frame). When given, the frame is 'heartbeat_frame(joint, 0)'.
    fn heartbeat_period(&self, _joint: usize) -> Option<std::time::Duration> {
        None
    }
    /// A keep-alive the motor driver sends on the bus of joint 'joint' at the start of cycle 'cycle' (a CANopen host heartbeat); none by default.
    fn heartbeat_frame(&self, _joint: usize, _cycle: u64) -> Option<Frame> {
        None
    }

    /// Whether the drive will act on a command now, or what it reports instead; a CiA 402 drive walks its power states first and holds torque until it is enabled, so ready by default.
    fn readiness(&self, _joint: usize) -> Result<(), String> {
        Ok(())
    }

    /// A frame that keeps a drive's own command watchdog fed while the host only waits (commissioning's settle time after arming); none by default.
    fn settle_frame(&self, _joint: usize) -> Option<Frame> {
        None
    }

    /// The drive-to-host frame 'frame' as an event-log observation (emergency frame, drive state); none by default.
    fn observe(&self, _frame: &Frame) -> Option<Observation> {
        None
    }
}

/// What a drive-to-host frame tells the event log, beyond what the loop needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Observation {
    /// A CANopen emergency frame from 'joint' with its error code.
    Emergency { joint: usize, code: u16 },
    /// The drive state of 'joint' carried by this frame (the CiA 402 statusword).
    State { joint: usize, state: u16 },
}

/// The drive's half of a vendor layout, for simulated drives and tests: read the host's frames, write the drive's replies.
pub trait DriveSide {
    /// What a host frame asks for; `None` for anything else.
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg>;
    /// The frame this vendor's drive sends back with its measurement.
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame;
    /// The reply to a host frame that asks a question (a CANopen SDO); none by default.
    fn respond(&self, _f: &Frame) -> Option<Frame> {
        None
    }
    /// Positions (rad) the drive set its joints to since the last ask, for a simulated drive whose homing moves the mechanism with it; none by default.
    fn placements(&self) -> Vec<(usize, f64)> {
        Vec::new()
    }
    /// A second frame sent just before the feedback frame, for a vendor that spreads one measurement over two.
    fn encode_aux(&self, _joint: usize, _fb: &JointFeedback) -> Option<Frame> {
        None
    }
    /// Whether this tick sends feedback at all: a drive paced by SYNC answers only after one; asked once per tick.
    fn feedback_due(&self) -> bool {
        true
    }
    /// A host frame that sets the drive's communication-interruption protection time: the joint and the time in ms (0 disables); none by default.
    fn watchdog(&self, _f: &Frame) -> Option<(usize, u32)> {
        None
    }
    /// Time-driven behaviour at bus time 'now', asked once per tick: frames to send (heartbeats) and commands the drive gives itself (a safety stop after the host went silent).
    fn on_tick(&self, _now: Instant) -> (Vec<Frame>, Vec<DriveMsg>) {
        (Vec::new(), Vec::new())
    }
}
