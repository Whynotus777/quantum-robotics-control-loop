//! Bus-agnostic CAN joint I/O: frame bus and codec traits plus a `SensorInput`/`MotorOutput` pair over them, so any bus (SocketCAN, in-memory) and any vendor layout plug in without touching the allocation-free loop.
//!
//! Layers: [`FrameBus`] moves classic 8-byte frames, a [`JointCodec`] maps joints to frames
//! ([`generic::GenericV1`] is the vendor-neutral layout), and [`CanSensor`] / [`CanMotor`] implement the
//! loop's traits on top. A vendor codec (CubeMars, ODrive, ...) is one more module implementing [`JointCodec`].

pub mod bus_load;
pub mod detection;
pub mod driver;
pub mod fleet;
pub mod generic;
pub mod mem;
pub mod odrive;
pub mod scenarios;
pub mod sim_odrive;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod socket;

use std::time::Duration;

use crate::traits::IoError;

pub use driver::{CanMotor, CanSensor};
pub use generic::GenericV1;
pub use odrive::ODrive;

/// Most joints one bus carries: the joint index is a 6-bit field in the frame id.
pub const MAX_JOINTS: usize = 64;

/// A classic CAN frame (11-bit id, up to 8 data bytes); `Copy` so sending never allocates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Frame {
    pub id: u32,
    pub len: u8,
    pub data: [u8; 8],
}

/// A CAN interface. Both calls are bounded in time and allocation-free.
pub trait FrameBus {
    fn send(&mut self, frame: &Frame) -> Result<(), IoError>;
    /// Next frame, waiting at most `timeout` (zero = poll); `Ok(None)` on timeout.
    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, IoError>;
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
}
