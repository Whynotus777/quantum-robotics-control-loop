//! A simulated CiA 402 servo for the stepped bus and vcan: an object dictionary reached by SDO, NMT, the 402 power state machine driven by the controlword, a mode of operation chosen by SDO, and TPDOs that go out only when a SYNC arrives, so the CiA 402 codec is exercised end to end with no hardware.

use std::sync::{Arc, Mutex};

use super::cia402::*;
use super::{ControlMode, DriveMsg, DriveSide, Frame, JointCommand, JointFeedback};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    SwitchOnDisabled,
    ReadyToSwitchOn,
    SwitchedOn,
    OperationEnabled,
    QuickStopActive,
    Fault,
}

impl State {
    /// The statusword of the state: remote bit 9, voltage enabled bit 4 off until switched on, quick-stop bit 5 as the profile defines.
    fn statusword(self) -> u16 {
        0x0200
            | match self {
                Self::SwitchOnDisabled => 0x0060,
                Self::ReadyToSwitchOn => 0x0021,
                Self::SwitchedOn => 0x0023,
                Self::OperationEnabled => 0x0027,
                Self::QuickStopActive => 0x0007,
                Self::Fault => 0x0028,
            }
    }
}

struct Axis {
    state: State,
    operational: bool,
    /// A fault cause that persists until cleared; a fault reset does not leave Fault while it holds.
    cause: bool,
    controlword: u16,
    dictionary: Vec<((u16, u8), u32)>,
}

impl Axis {
    fn object(&self, key: (u16, u8)) -> Option<u32> {
        self.dictionary
            .iter()
            .find(|(k, _)| *k == key)
            .map(|(_, v)| *v)
    }

    fn mode(&self) -> Option<ControlMode> {
        [
            ControlMode::Position,
            ControlMode::Velocity,
            ControlMode::Torque,
        ]
        .into_iter()
        .find(|&m| self.object((MODE_OF_OPERATION, 0)) == Some(u32::from(mode_code(m))))
    }

    /// One transition of the CiA 402 power state machine for `cw`.
    fn apply(&mut self, cw: u16) {
        let rising_reset = cw & CW_FAULT_RESET != 0 && self.controlword & CW_FAULT_RESET == 0;
        self.controlword = cw;
        self.state = match self.state {
            State::Fault if rising_reset && !self.cause => State::SwitchOnDisabled,
            State::Fault => State::Fault,
            _ if self.cause => State::Fault,
            State::SwitchOnDisabled if cw & 0x87 == CW_SHUTDOWN => State::ReadyToSwitchOn,
            State::ReadyToSwitchOn if cw & 0x8F == CW_SWITCH_ON => State::SwitchedOn,
            State::ReadyToSwitchOn if cw & 0x82 == 0 => State::SwitchOnDisabled,
            State::SwitchedOn if cw & 0x8F == CW_ENABLE => State::OperationEnabled,
            State::SwitchedOn if cw & 0x86 == CW_SHUTDOWN => State::ReadyToSwitchOn,
            State::SwitchedOn if cw & 0x82 == 0 => State::SwitchOnDisabled,
            State::OperationEnabled if cw & 0x82 == 0 => State::SwitchOnDisabled,
            State::OperationEnabled if cw & 0x06 == 0x02 => State::QuickStopActive,
            State::OperationEnabled if cw & 0x8F == CW_SWITCH_ON => State::SwitchedOn,
            State::OperationEnabled if cw & 0x87 == CW_SHUTDOWN => State::ReadyToSwitchOn,
            State::QuickStopActive if cw & 0x82 == 0 => State::SwitchOnDisabled,
            s => s,
        };
    }
}

struct Inner<const N: usize> {
    axes: [Axis; N],
    synced: bool,
    identity: [u32; 4],
}

/// `N` simulated CiA 402 nodes 'ids'; clones share the drive, so a test keeps one to inject faults and inspect state while the bus owns another.
#[derive(Clone)]
pub struct SimCia402<const N: usize> {
    ids: [u8; N],
    rated_nm: f64,
    inner: Arc<Mutex<Inner<N>>>,
}

/// The device type of a CiA 402 drive: profile 402, servo drive.
pub const DEVICE_TYPE_402: u32 = 0x0002_0192;

impl<const N: usize> SimCia402<N> {
    pub fn new(ids: [u8; N], rated_nm: f64) -> Self {
        let axis = || Axis {
            state: State::SwitchOnDisabled,
            operational: false,
            cause: false,
            controlword: 0,
            dictionary: vec![((DEVICE_TYPE, 0), DEVICE_TYPE_402)],
        };
        Self {
            ids,
            rated_nm,
            inner: Arc::new(Mutex::new(Inner {
                axes: std::array::from_fn(|_| axis()),
                synced: false,
                identity: [0x0000_0A11, 0x402, 0x0001_0002, 7],
            })),
        }
    }

    /// Sets the identity object 0x1018 (vendor id, product code, revision, serial).
    pub fn with_identity(self, identity: [u32; 4]) -> Self {
        self.inner.lock().expect("sim").identity = identity;
        self
    }

    /// Makes the identity object report a profile other than CiA 402.
    pub fn with_device_type(self, device_type: u32) -> Self {
        for a in &mut self.inner.lock().expect("sim").axes {
            a.dictionary[0].1 = device_type;
        }
        self
    }

    pub fn state(&self, joint: usize) -> State {
        self.inner.lock().expect("sim").axes[joint].state
    }

    pub fn operational(&self, joint: usize) -> bool {
        self.inner.lock().expect("sim").axes[joint].operational
    }

    /// The value of object 'index:sub' of joint 'joint', if an SDO wrote it.
    pub fn object(&self, joint: usize, index: u16, sub: u8) -> Option<u32> {
        self.inner.lock().expect("sim").axes[joint].object((index, sub))
    }

    /// An internal fault: the drive enters Fault and stays there until the cause is cleared and a fault reset arrives.
    pub fn inject_fault(&self, joint: usize) {
        let mut g = self.inner.lock().expect("sim");
        g.axes[joint].cause = true;
        g.axes[joint].state = State::Fault;
    }

    pub fn clear_fault_cause(&self, joint: usize) {
        self.inner.lock().expect("sim").axes[joint].cause = false;
    }

    fn sdo(&self, axis: usize, node: u8, f: &Frame) -> Frame {
        let mut g = self.inner.lock().expect("sim");
        let identity = g.identity;
        let a = &mut g.axes[axis];
        let (index, sub) = (u16::from_le_bytes([f.data[1], f.data[2]]), f.data[3]);
        let mut reply = [0u8; 8];
        reply[1..4].copy_from_slice(&f.data[1..4]);
        let abort = |reply: &mut [u8; 8], code: u32| {
            reply[0] = 0x80;
            reply[4..].copy_from_slice(&code.to_le_bytes());
        };
        match f.data[0] & 0xE0 {
            0x20 => {
                let bytes = match f.data[0] {
                    0x2F => 1,
                    0x2B => 2,
                    _ => 4,
                };
                let word = u32::from_le_bytes([f.data[4], f.data[5], f.data[6], f.data[7]]);
                let value = if bytes == 4 {
                    word
                } else {
                    word & ((1u32 << (8 * bytes)) - 1)
                };
                if index == IDENTITY || index == DEVICE_TYPE {
                    abort(&mut reply, 0x0601_0002); // read only
                } else {
                    a.dictionary.retain(|(k, _)| *k != (index, sub));
                    a.dictionary.push(((index, sub), value));
                    reply[0] = 0x60;
                }
            }
            0x40 => {
                let value = match (index, sub) {
                    (IDENTITY, 0) => Some(4),
                    (IDENTITY, s @ 1..=4) => Some(identity[usize::from(s) - 1]),
                    k => a.object(k),
                };
                match value {
                    Some(v) => {
                        reply[0] = 0x43;
                        reply[4..].copy_from_slice(&v.to_le_bytes());
                    }
                    None => abort(&mut reply, 0x0602_0000), // object does not exist
                }
            }
            _ => abort(&mut reply, 0x0504_0001), // command specifier not valid
        }
        Frame {
            id: SDO_TX + u32::from(node),
            len: 8,
            data: reply,
            extended: false,
        }
    }
}

impl<const N: usize> DriveSide for SimCia402<N> {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        let mut g = self.inner.lock().expect("sim");
        if f.id == NMT && f.len == 2 && f.data[0] == 0x01 {
            for (a, &id) in g.axes.iter_mut().zip(&self.ids) {
                a.operational |= f.data[1] == 0 || f.data[1] == id;
            }
        } else if f.id == SYNC {
            g.synced = true;
        } else if f.id & 0x780 == RPDO1 && f.len == 8 {
            let j = self.ids.iter().position(|&i| u32::from(i) == f.id & 0x7F)?;
            let a = &mut g.axes[j];
            if !a.operational {
                return None;
            }
            let d = &f.data;
            a.apply(u16::from_le_bytes([d[0], d[1]]));
            let nm = |lo: usize| {
                f64::from(i16::from_le_bytes([d[lo], d[lo + 1]])) / PER_MILLE * self.rated_nm
            };
            let word = f64::from(i32::from_le_bytes([d[2], d[3], d[4], d[5]])) / COUNTS;
            let mode = a.mode().filter(|_| a.state == State::OperationEnabled);
            let cmd = match mode {
                Some(ControlMode::Position) => JointCommand {
                    torque_nm: nm(6),
                    ..JointCommand::setpoint(ControlMode::Position, word)
                },
                Some(ControlMode::Velocity) => JointCommand {
                    torque_nm: nm(6),
                    ..JointCommand::setpoint(ControlMode::Velocity, word)
                },
                Some(ControlMode::Torque) => JointCommand::torque(nm(2)),
                None => JointCommand::torque(0.0),
            };
            return Some(DriveMsg::Command(j, cmd));
        }
        None
    }

    fn respond(&self, f: &Frame) -> Option<Frame> {
        if f.id & 0x780 != SDO_RX || f.len != 8 {
            return None;
        }
        let node = (f.id & 0x7F) as u8;
        let axis = self.ids.iter().position(|&i| i == node)?;
        Some(self.sdo(axis, node, f))
    }

    fn feedback_due(&self) -> bool {
        std::mem::take(&mut self.inner.lock().expect("sim").synced)
    }

    fn encode_aux(&self, joint: usize, fb: &JointFeedback) -> Option<Frame> {
        let v = ((fb.velocity_rad_s * COUNTS).round() as i32).to_le_bytes();
        Some(Frame {
            id: TPDO2 + u32::from(self.ids[joint]),
            len: 4,
            data: [v[0], v[1], v[2], v[3], 0, 0, 0, 0],
            extended: false,
        })
    }

    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        let sw = self.inner.lock().expect("sim").axes[joint]
            .state
            .statusword()
            .to_le_bytes();
        let p = ((fb.position_rad * COUNTS).round() as i32).to_le_bytes();
        let t = ((fb.torque_nm / self.rated_nm * PER_MILLE).round() as i16).to_le_bytes();
        Frame {
            id: TPDO1 + u32::from(self.ids[joint]),
            len: 8,
            data: [sw[0], sw[1], p[0], p[1], p[2], p[3], t[0], t[1]],
            extended: false,
        }
    }
}
