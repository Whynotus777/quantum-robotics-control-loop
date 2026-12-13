//! CANopen CiA 402 (drive and motion control profile) codec for industrial servos: a fixed PDO mapping, NMT start, the 402 power state machine walked from each statusword, and cyclic-synchronous position, velocity and torque (CSP, CSV, CST) paced by a SYNC frame the motor driver sends every cycle.
//!
//! Sources: CiA 301 (predefined connection set: NMT 0x000, SYNC 0x080, TPDO1 0x180, RPDO1 0x200, TPDO2 0x280, SDO 0x580 and 0x600, heartbeat 0x700; expedited SDO transfers) and CiA 402 (controlword 0x6040, statusword 0x6041, modes of operation 0x6060 = 8 CSP, 9 CSV, 10 CST, and the power state machine).
//!
//! ```text
//! RPDO1  0x200+n  CSP  controlword u16 | target position 0x607A i32 | torque offset 0x60B2 i16
//!                 CSV  controlword u16 | target velocity 0x60FF i32 | torque offset 0x60B2 i16
//!                 CST  controlword u16 | target torque 0x6071 i16 | 4 bytes unused (dummy mapping)
//! TPDO1  0x180+n  statusword u16 | position actual 0x6064 i32 | torque actual 0x6077 i16      (every SYNC)
//! TPDO2  0x280+n  velocity actual 0x606C i32                                                 (every SYNC)
//! ```
//!
//! Units are fixed and the drive's factor group must be set to match: position 0.1 mrad, velocity 0.1 mrad/s, torque in 0.1 % of
//! the rated torque given at construction. RPDOs are asynchronous (type 255), so a controlword, an e-stop included, applies on receipt and not at the next SYNC.
//!
//! Safety: the host never resets a fault by itself (a fault resets only through [Cia402::fault_reset]); until the statusword shows Operation enabled the targets sent are
//! hold values (the actual position, zero speed and torque); the e-stop is controlword 0 (disable voltage) with zero targets, which is idempotent. The drive's own reaction to lost
//! RPDOs or heartbeats is device configuration this codec does not set: the host's watchdog is the sensor timeout on the TPDOs.

use std::sync::atomic::{AtomicI32, AtomicU16, Ordering::Relaxed};
use std::sync::Arc;
use std::time::Duration;

use super::{
    ControlMode, Frame, FrameBus, JointCodec, JointCommand, JointFeedback, Rx, MAX_JOINTS,
};

pub const NMT: u32 = 0x000;
pub const SYNC: u32 = 0x080;
const EMCY: u32 = 0x080;
pub const TPDO1: u32 = 0x180;
pub const RPDO1: u32 = 0x200;
pub const TPDO2: u32 = 0x280;
pub const SDO_TX: u32 = 0x580;
pub const SDO_RX: u32 = 0x600;
pub const HEARTBEAT: u32 = 0x700;
const NMT_START: u8 = 0x01;
const MAX_NODE: u8 = 127;

/// Position and velocity counts per rad and rad/s (0.1 mrad), and torque counts per rated torque (per mille).
pub const COUNTS: f64 = 1e4;
pub const PER_MILLE: f64 = 1e3;

pub const DEVICE_TYPE: u16 = 0x1000;
pub const IDENTITY: u16 = 0x1018;
pub const MODE_OF_OPERATION: u16 = 0x6060;
/// Statusword bits that name the power state, and the states' values under them.
pub const STATE_MASK_LOW: u16 = 0x4F;
pub const STATE_MASK_HIGH: u16 = 0x6F;
pub const SW_SWITCH_ON_DISABLED: u16 = 0x40;
pub const SW_READY: u16 = 0x21;
pub const SW_SWITCHED_ON: u16 = 0x23;
pub const SW_ENABLED: u16 = 0x27;
pub const SW_QUICK_STOP: u16 = 0x07;
pub const SW_FAULT: u16 = 0x08;
pub const SW_FAULT_REACTION: u16 = 0x0F;
pub const CW_DISABLE_VOLTAGE: u16 = 0x00;
pub const CW_SHUTDOWN: u16 = 0x06;
pub const CW_SWITCH_ON: u16 = 0x07;
pub const CW_ENABLE: u16 = 0x0F;
pub const CW_FAULT_RESET: u16 = 0x80;

pub const fn mode_code(mode: ControlMode) -> u8 {
    match mode {
        ControlMode::Position => 8,
        ControlMode::Velocity => 9,
        ControlMode::Torque => 10,
    }
}

pub fn can_frame(id: u32, len: u8, data: [u8; 8]) -> Frame {
    Frame {
        id,
        len,
        data,
        extended: false,
    }
}

/// The controlword that moves a drive in 'statusword' one step toward Operation enabled; faults are never reset here.
pub fn next_controlword(statusword: u16) -> u16 {
    match (statusword & STATE_MASK_LOW, statusword & STATE_MASK_HIGH) {
        (SW_SWITCH_ON_DISABLED, _) => CW_SHUTDOWN,
        (_, SW_READY) => CW_SWITCH_ON,
        (_, SW_SWITCHED_ON | SW_ENABLED) => CW_ENABLE,
        _ => CW_DISABLE_VOLTAGE,
    }
}

/// Whether 'statusword' is a fault or quick-stop state.
pub fn tripped(statusword: u16) -> bool {
    matches!(statusword & STATE_MASK_LOW, SW_FAULT | SW_FAULT_REACTION)
        || statusword & STATE_MASK_HIGH == SW_QUICK_STOP
}

struct Shared<const N: usize> {
    status: [AtomicU16; N],
    position: [AtomicI32; N],
    velocity: [AtomicI32; N],
}

/// Joint 'j' is the CiA 402 node 'ids[j]'; clones share the statusword, position and velocity that the sensor half decodes and the motor half reads.
#[derive(Clone)]
pub struct Cia402<const N: usize> {
    ids: [u8; N],
    rated_nm: f64,
    shared: Arc<Shared<N>>,
}

impl<const N: usize> Cia402<N> {
    /// Rejects node ids outside 1 to 127, duplicates and a rated torque that is not above zero.
    pub fn new(ids: [u8; N], rated_nm: f64) -> Result<Self, &'static str> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        if ids.iter().any(|&i| i == 0 || i > MAX_NODE) {
            return Err("ids must be 1 to 127");
        }
        if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
            return Err("duplicate id");
        }
        if rated_nm.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return Err("rated torque must be above zero");
        }
        Ok(Self {
            ids,
            rated_nm,
            shared: Arc::new(Shared {
                status: std::array::from_fn(|_| AtomicU16::new(0)),
                position: std::array::from_fn(|_| AtomicI32::new(0)),
                velocity: std::array::from_fn(|_| AtomicI32::new(0)),
            }),
        })
    }

    /// The last statusword received from joint 'joint' (0 before the first).
    pub fn statusword(&self, joint: usize) -> u16 {
        self.shared.status[joint].load(Relaxed)
    }

    /// The controlword frame that clears a latched fault; send it only once the cause is gone.
    pub fn fault_reset(&self, joint: usize) -> Frame {
        self.rpdo(joint, CW_FAULT_RESET, [0; 6])
    }

    fn rpdo(&self, joint: usize, controlword: u16, rest: [u8; 6]) -> Frame {
        let [a, b] = controlword.to_le_bytes();
        can_frame(
            RPDO1 + u32::from(self.ids[joint]),
            8,
            [a, b, rest[0], rest[1], rest[2], rest[3], rest[4], rest[5]],
        )
    }

    fn per_mille(&self, nm: f64) -> [u8; 2] {
        ((nm / self.rated_nm * PER_MILLE).round() as i16).to_le_bytes() // saturates, NaN is 0
    }
}

impl<const N: usize> JointCodec for Cia402<N> {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        let sw = self.statusword(joint);
        // Until the drive is enabled, hold: the actual position, no speed, no torque.
        let live = sw & STATE_MASK_HIGH == SW_ENABLED;
        let (position, velocity, torque) = if live {
            (c.position_rad, c.velocity_rad_s, c.torque_nm)
        } else {
            (
                f64::from(self.shared.position[joint].load(Relaxed)) / COUNTS,
                0.0,
                0.0,
            )
        };
        let count = |v: f64| ((v * COUNTS).round() as i32).to_le_bytes();
        let (t, tail) = match c.mode {
            ControlMode::Position => (count(position), self.per_mille(torque)),
            ControlMode::Velocity => (count(velocity), self.per_mille(torque)),
            ControlMode::Torque => {
                let t = self.per_mille(torque);
                ([t[0], t[1], 0, 0], [0, 0])
            }
        };
        self.rpdo(
            joint,
            next_controlword(sw),
            [t[0], t[1], t[2], t[3], tail[0], tail[1]],
        )
    }

    fn encode_estop(&self, joint: usize) -> Frame {
        self.rpdo(joint, CW_DISABLE_VOLTAGE, [0; 6])
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        if f.extended {
            return None;
        }
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id & 0x7F)?;
        match (f.id & 0x780, f.len) {
            (TPDO1, 8) => {
                let d = &f.data;
                let sw = u16::from_le_bytes([d[0], d[1]]);
                let pos = i32::from_le_bytes([d[2], d[3], d[4], d[5]]);
                let torque = i16::from_le_bytes([d[6], d[7]]);
                self.shared.status[joint].store(sw, Relaxed);
                self.shared.position[joint].store(pos, Relaxed);
                if tripped(sw) {
                    return Some(Rx::Fault(joint));
                }
                Some(Rx::Feedback(
                    joint,
                    JointFeedback {
                        position_rad: f64::from(pos) / COUNTS,
                        velocity_rad_s: f64::from(self.shared.velocity[joint].load(Relaxed))
                            / COUNTS,
                        torque_nm: f64::from(torque) / PER_MILLE * self.rated_nm,
                    },
                ))
            }
            (TPDO2, 4..) => {
                let v = i32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]);
                self.shared.velocity[joint].store(v, Relaxed);
                None
            }
            (EMCY, 8) => Some(Rx::Fault(joint)),
            // Heartbeat: the NMT state byte; operational (5) and pre-operational (127) mean the node is alive.
            (HEARTBEAT, 1) if matches!(f.data[0], 0x05 | 0x7F) => Some(Rx::Health(joint)),
            _ => None,
        }
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        [EMCY, TPDO1, TPDO2, HEARTBEAT]
            .map(|id| (id, 0x780))
            .to_vec()
    }

    /// NMT start of the node: sent after [configure], idempotent on a node that is already operational.
    fn arm(&self, joint: usize, _mode: ControlMode) -> Vec<Frame> {
        vec![can_frame(
            NMT,
            2,
            [NMT_START, self.ids[joint], 0, 0, 0, 0, 0, 0],
        )]
    }

    fn sync_frame(&self, _joint: usize) -> Option<Frame> {
        Some(can_frame(SYNC, 0, [0; 8]))
    }
}

/// One expedited SDO download request (1, 2 or 4 bytes) to 'node'.
pub fn sdo_download(node: u8, index: u16, sub: u8, value: u32, bytes: u8) -> Frame {
    let [i0, i1] = index.to_le_bytes();
    let v = value.to_le_bytes();
    let command = match bytes {
        1 => 0x2F,
        2 => 0x2B,
        _ => 0x23,
    };
    can_frame(
        SDO_RX + u32::from(node),
        8,
        [command, i0, i1, sub, v[0], v[1], v[2], v[3]],
    )
}

/// An SDO upload (read) request for object 'index:sub' of 'node': it changes nothing on the drive.
pub fn sdo_upload_request(node: u8, index: u16, sub: u8) -> Frame {
    let [i0, i1] = index.to_le_bytes();
    can_frame(SDO_RX + u32::from(node), 8, [0x40, i0, i1, sub, 0, 0, 0, 0])
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SdoReply {
    /// A download was accepted.
    Ack,
    /// An expedited upload: the value, zero-extended.
    Value(u32),
    /// The server refused, with its abort code (CiA 301 table of SDO abort codes).
    Abort(u32),
}

/// A server's SDO reply as (node, index, sub, reply); 'None' for anything else, segmented transfers included.
pub fn decode_sdo_reply(f: &Frame) -> Option<(u8, u16, u8, SdoReply)> {
    if f.extended || f.len != 8 || f.id & 0x780 != SDO_TX || f.id & 0x7F == 0 {
        return None;
    }
    let d = &f.data;
    let word = u32::from_le_bytes([d[4], d[5], d[6], d[7]]);
    let reply = match d[0] {
        0x60 => SdoReply::Ack,
        0x80 => SdoReply::Abort(word),
        // Upload response, expedited (bit 1); with the size flag (bit 0) bits 2 and 3 count the unused bytes.
        c if c & 0xE2 == 0x42 => match (c & 1 == 1).then(|| 4 - u32::from((c >> 2) & 3)) {
            Some(size) if size < 4 => SdoReply::Value(word & ((1u32 << (8 * size)) - 1)),
            _ => SdoReply::Value(word),
        },
        _ => return None,
    };
    Some((
        (f.id & 0x7F) as u8,
        u16::from_le_bytes([d[1], d[2]]),
        d[3],
        reply,
    ))
}

/// Why bring-up of a node failed.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigError {
    NoReply { index: u16, sub: u8 },
    Aborted { index: u16, sub: u8, code: u32 },
    Bus,
}

impl std::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoReply { index, sub } => write!(f, "no SDO reply for {index:#06x}:{sub}"),
            Self::Aborted { index, sub, code } => {
                write!(f, "SDO abort {code:#010x} on {index:#06x}:{sub}")
            }
            Self::Bus => write!(f, "bus error"),
        }
    }
}

/// Mapping entry of an object: index and bit length (sub-index 0).
const fn entry(index: u32, bits: u32) -> u32 {
    (index << 16) | bits
}

/// The SDO writes (index, sub, value, bytes) that set the mode of operation and the fixed PDO mapping of 'mode': RPDO1 asynchronous, both TPDOs on every SYNC.
pub fn config_writes(mode: ControlMode) -> Vec<(u16, u8, u32, u8)> {
    let target: &[u32] = match mode {
        ControlMode::Position => &[entry(0x6040, 16), entry(0x607A, 32), entry(0x60B2, 16)],
        ControlMode::Velocity => &[entry(0x6040, 16), entry(0x60FF, 32), entry(0x60B2, 16)],
        // 0x0007 is the CiA 301 dummy mapping of 32 bits.
        ControlMode::Torque => &[entry(0x6040, 16), entry(0x6071, 16), entry(0x0007, 32)],
    };
    let tpdo1 = [entry(0x6041, 16), entry(0x6064, 32), entry(0x6077, 16)];
    let tpdo2 = [entry(0x606C, 32)];
    let mut w = vec![(MODE_OF_OPERATION, 0, u32::from(mode_code(mode)), 1)];
    for (comm, map, entries, kind) in [
        (0x1400, 0x1600, target, 255),
        (0x1800, 0x1A00, &tpdo1[..], 1),
        (0x1801, 0x1A01, &tpdo2[..], 1),
    ] {
        w.push((map, 0, 0, 1));
        w.extend(
            entries
                .iter()
                .enumerate()
                .map(|(i, &e)| (map, i as u8 + 1, e, 4)),
        );
        w.push((map, 0, entries.len() as u32, 1));
        w.push((comm, 2, kind, 1));
    }
    w
}

/// Sends 'request' and waits up to 'timeout' on the bus's clock for 'node's reply to it, ignoring other traffic.
fn exchange<B: FrameBus>(
    bus: &mut B,
    node: u8,
    request: &Frame,
    timeout: Duration,
) -> Result<Option<(u16, u8, SdoReply)>, ConfigError> {
    bus.send(request).map_err(|_| ConfigError::Bus)?;
    let end = bus.now() + timeout;
    while let Some(left) = end
        .checked_duration_since(bus.now())
        .filter(|d| !d.is_zero())
    {
        let Some(f) = bus.recv(left).map_err(|_| ConfigError::Bus)? else {
            break;
        };
        if let Some((_, i, s, r)) = decode_sdo_reply(&f).filter(|r| r.0 == node) {
            return Ok(Some((i, s, r)));
        }
    }
    Ok(None)
}

/// Sets 'node's mode of operation and PDO mapping for 'mode' by confirmed SDO writes, one at a time, before NMT start.
pub fn configure<B: FrameBus>(
    bus: &mut B,
    node: u8,
    mode: ControlMode,
    timeout: Duration,
) -> Result<(), ConfigError> {
    for (index, sub, value, bytes) in config_writes(mode) {
        match exchange(
            bus,
            node,
            &sdo_download(node, index, sub, value, bytes),
            timeout,
        )? {
            Some((i, s, SdoReply::Ack)) if (i, s) == (index, sub) => {}
            Some((i, s, SdoReply::Abort(code))) if (i, s) == (index, sub) => {
                return Err(ConfigError::Aborted { index, sub, code })
            }
            _ => return Err(ConfigError::NoReply { index, sub }),
        }
    }
    Ok(())
}

/// Reads one object of 'node' by SDO upload.
pub fn read_object<B: FrameBus>(
    bus: &mut B,
    node: u8,
    index: u16,
    sub: u8,
    timeout: Duration,
) -> Result<u32, ConfigError> {
    match exchange(bus, node, &sdo_upload_request(node, index, sub), timeout)? {
        Some((i, s, SdoReply::Value(v))) if (i, s) == (index, sub) => Ok(v),
        Some((i, s, SdoReply::Abort(code))) if (i, s) == (index, sub) => {
            Err(ConfigError::Aborted { index, sub, code })
        }
        _ => Err(ConfigError::NoReply { index, sub }),
    }
}
