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
use std::time::{Duration, Instant};

use super::{
    ControlMode, Frame, FrameBus, JointCodec, JointCommand, JointFeedback, Observation, Rx,
    MAX_JOINTS,
};

pub const NMT: u32 = 0x000;
pub const SYNC: u32 = 0x080;
pub const EMCY: u32 = 0x080;
pub const TPDO1: u32 = 0x180;
pub const RPDO1: u32 = 0x200;
pub const TPDO2: u32 = 0x280;
pub const SDO_TX: u32 = 0x580;
pub const SDO_RX: u32 = 0x600;
pub const HEARTBEAT: u32 = 0x700;
const NMT_START: u8 = 0x01;
/// The host's own node id for its heartbeat: drive ids are 1 to 126.
pub const HOST_NODE: u32 = 127;
const MAX_NODE: u8 = 126;

/// Position and velocity counts per rad and rad/s (0.1 mrad), and torque counts per rated torque (per mille).
pub const COUNTS: f64 = 1e4;
pub const PER_MILLE: f64 = 1e3;

pub const DEVICE_TYPE: u16 = 0x1000;
pub const IDENTITY: u16 = 0x1018;
pub const MODE_OF_OPERATION: u16 = 0x6060;
pub const CONSUMER_HEARTBEAT: u16 = 0x1016;
pub const ABORT_CONNECTION_OPTION: u16 = 0x6007;
pub const QUICK_STOP_OPTION: u16 = 0x605A;
pub const RATED_TORQUE: u16 = 0x6076;
/// Abort connection option code 3: quick stop. Quick stop option code 6: slow down on the quick-stop ramp and stay in Quick stop active.
pub const ABORT_QUICK_STOP: u32 = 3;
pub const QUICK_STOP_STAY: u32 = 6;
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

/// Scaling between SI and the drive's user units for one joint; the drive's factor group must be set to match.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Units {
    /// Rated torque (object 0x6076, N m): the torque PDO fields are per mille of it.
    pub rated_nm: f64,
    /// Position user units per rad, and velocity user units per rad/s.
    pub pos_per_rad: f64,
    pub vel_per_rad_s: f64,
}

impl Units {
    /// The default factor group: 0.1 mrad and 0.1 mrad/s.
    pub const fn new(rated_nm: f64) -> Self {
        Self {
            rated_nm,
            pos_per_rad: COUNTS,
            vel_per_rad_s: COUNTS,
        }
    }

    /// Rejects a scale or rated torque that is not finite and above zero.
    pub fn check(&self) -> Result<(), String> {
        for (what, v) in [
            ("rated torque", self.rated_nm),
            ("position scale", self.pos_per_rad),
            ("velocity scale", self.vel_per_rad_s),
        ] {
            if !v.is_finite() || v <= 0.0 {
                return Err(format!("the {what} must be finite and above zero, got {v}"));
            }
        }
        Ok(())
    }

    /// Rejects limits whose PDO value would overflow its field (32-bit position and velocity, 16-bit per mille torque), which would saturate silently on the wire.
    pub fn check_limits(
        &self,
        position_rad: f64,
        speed_rad_s: f64,
        torque_nm: f64,
    ) -> Result<(), String> {
        let fits = |what: &str, counts: f64, max: f64| {
            if counts.abs() > max {
                Err(format!(
                    "{what} limit needs {:.0} counts, past the PDO field's {max:.0}",
                    counts.abs()
                ))
            } else {
                Ok(())
            }
        };
        fits(
            "position",
            position_rad * self.pos_per_rad,
            f64::from(i32::MAX),
        )?;
        fits(
            "speed",
            speed_rad_s * self.vel_per_rad_s,
            f64::from(i32::MAX),
        )?;
        fits(
            "torque",
            torque_nm / self.rated_nm * PER_MILLE,
            f64::from(i16::MAX),
        )
    }
}

/// The consumer heartbeat time a layout gets when it gives none (ms).
pub const DEFAULT_GUARD_MS: u16 = 100;

/// The host-death protection: the drive's consumer heartbeat time and RPDO deadline, in ms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Guard {
    pub consumer_ms: u16,
}

/// Joint 'j' is the CiA 402 node 'ids[j]'; clones share the statusword, position and velocity that the sensor half decodes and the motor half reads.
#[derive(Clone)]
pub struct Cia402<const N: usize> {
    ids: [u8; N],
    units: [Units; N],
    /// The host sends its heartbeat every this many cycles: a third of the consumer time.
    heartbeat_every: u64,
    /// The same interval in time (a third of the consumer time), which the motor driver keeps whatever the loop rate.
    heartbeat_period: Duration,
    shared: Arc<Shared<N>>,
}

impl<const N: usize> Cia402<N> {
    /// Rejects node ids outside 1 to 126, duplicates, bad units and a consumer time under two loop periods; the host heartbeat then goes out three times per consumer time.
    pub fn new(
        ids: [u8; N],
        units: [Units; N],
        guard: Guard,
        loop_hz: f64,
    ) -> Result<Self, String> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        if ids.iter().any(|&i| i == 0 || i > MAX_NODE) {
            return Err("ids must be 1 to 126".into());
        }
        if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
            return Err("duplicate id".into());
        }
        units.iter().try_for_each(Units::check)?;
        let cycles = f64::from(guard.consumer_ms) * loop_hz / 1e3;
        if !cycles.is_finite() || cycles < 2.0 {
            return Err(format!(
                "a consumer heartbeat time of {} ms is under two cycles at {loop_hz} Hz",
                guard.consumer_ms
            ));
        }
        Ok(Self {
            ids,
            units,
            heartbeat_every: ((cycles / 3.0) as u64).max(1),
            heartbeat_period: Duration::from_micros(u64::from(guard.consumer_ms) * 1000 / 3),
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

    fn per_mille(&self, joint: usize, nm: f64) -> [u8; 2] {
        ((nm / self.units[joint].rated_nm * PER_MILLE).round() as i16).to_le_bytes()
        // saturates, NaN is 0
    }
}

impl<const N: usize> JointCodec for Cia402<N> {
    /// A zero-torque command (a hold until the drive is enabled): every RPDO feeds the drive's RPDO deadline.
    fn settle_frame(&self, joint: usize) -> Option<Frame> {
        Some(self.encode_command(joint, &JointCommand::torque(0.0)))
    }

    fn readiness(&self, joint: usize) -> Result<(), String> {
        let sw = self.statusword(joint);
        if sw & STATE_MASK_HIGH == SW_ENABLED {
            Ok(())
        } else {
            Err(format!("statusword {sw:#06x}, not Operation enabled"))
        }
    }

    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        let sw = self.statusword(joint);
        // Until the drive is enabled, hold: the actual position, no speed, no torque.
        let live = sw & STATE_MASK_HIGH == SW_ENABLED;
        let (position, velocity, torque) = if live {
            (c.position_rad, c.velocity_rad_s, c.torque_nm)
        } else {
            (
                f64::from(self.shared.position[joint].load(Relaxed))
                    / self.units[joint].pos_per_rad,
                0.0,
                0.0,
            )
        };
        let u = self.units[joint];
        let count = |v: f64, per: f64| ((v * per).round() as i32).to_le_bytes();
        let (t, tail) = match c.mode {
            ControlMode::Position => (
                count(position, u.pos_per_rad),
                self.per_mille(joint, torque),
            ),
            ControlMode::Velocity => (
                count(velocity, u.vel_per_rad_s),
                self.per_mille(joint, torque),
            ),
            ControlMode::Torque => {
                let t = self.per_mille(joint, torque);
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
                        position_rad: f64::from(pos) / self.units[joint].pos_per_rad,
                        velocity_rad_s: f64::from(self.shared.velocity[joint].load(Relaxed))
                            / self.units[joint].vel_per_rad_s,
                        torque_nm: f64::from(torque) / PER_MILLE * self.units[joint].rated_nm,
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

    fn observe(&self, f: &Frame) -> Option<Observation> {
        if f.extended {
            return None;
        }
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id & 0x7F)?;
        match (f.id & 0x780, f.len) {
            (EMCY, 2..) => Some(Observation::Emergency {
                joint,
                code: u16::from_le_bytes([f.data[0], f.data[1]]),
            }),
            (TPDO1, 8) => Some(Observation::State {
                joint,
                state: u16::from_le_bytes([f.data[0], f.data[1]]),
            }),
            _ => None,
        }
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        // Each node's own EMCY, PDOs and heartbeat (an exact id each), so a sensor for one joint is not fed the other nodes' frames.
        self.ids
            .iter()
            .flat_map(|&node| {
                [EMCY, TPDO1, TPDO2, HEARTBEAT].map(|id| (id + u32::from(node), 0x7FF))
            })
            .collect()
    }

    /// NMT start of the node, then a SYNC so every TPDO reports once before the first cycle: sent after [configure], idempotent on a node that is already operational.
    fn arm(&self, joint: usize, _mode: ControlMode) -> Vec<Frame> {
        let start = can_frame(NMT, 2, [NMT_START, self.ids[joint], 0, 0, 0, 0, 0, 0]);
        vec![start, can_frame(SYNC, 0, [0; 8])]
    }

    fn sync_frame(&self, _joint: usize) -> Option<Frame> {
        Some(can_frame(SYNC, 0, [0; 8]))
    }

    fn heartbeat_period(&self, _joint: usize) -> Option<Duration> {
        Some(self.heartbeat_period)
    }

    /// The host heartbeat (NMT state operational) that the drives' consumer heartbeat time watches.
    fn heartbeat_frame(&self, _joint: usize, cycle: u64) -> Option<Frame> {
        matches!(cycle % self.heartbeat_every, 0)
            .then(|| can_frame(HEARTBEAT + HOST_NODE, 1, [0x05, 0, 0, 0, 0, 0, 0, 0]))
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

/// One SDO write of the bring-up; an 'optional' one may be refused by the drive without failing it (the refusal is reported).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Write {
    pub index: u16,
    pub sub: u8,
    pub value: u32,
    pub bytes: u8,
    pub optional: bool,
}

const fn write(index: u16, sub: u8, value: u32, bytes: u8) -> Write {
    Write {
        index,
        sub,
        value,
        bytes,
        optional: false,
    }
}

/// The SDO writes that make the drive stop itself if the host dies, set the rated torque, choose the mode of operation and set the fixed PDO mapping of 'mode' (RPDO1 asynchronous, both TPDOs on every SYNC).
///
/// Host-death protection (CiA 301 v4.2.0 section 7.5.2.19, object 1016h: the consumer heartbeat time, node id in bits 16 to 23 and time in ms in bits 0 to 15, monitoring from the first heartbeat on; and
/// section 7.5.2.35, the RPDO event timer as deadline monitoring): a missed host heartbeat or RPDO makes the drive apply its abort connection option code (CiA 402 object 6007h; 3 = quick stop,
/// as documented at https://www.servotronix.com/html/stepIM_Help/HTML/Documents/6007habortconnectionoptioncode.htm), and quick stop option code 6 (object 605Ah) keeps it in Quick stop active.
/// The consumer time and the RPDO deadline are both the guard's. The deadline, the quick stop option and the rated torque are optional because drives differ in which they let a host write.
pub fn config_writes(mode: ControlMode, units: &Units, guard: Guard) -> Vec<Write> {
    let target: &[u32] = match mode {
        ControlMode::Position => &[entry(0x6040, 16), entry(0x607A, 32), entry(0x60B2, 16)],
        ControlMode::Velocity => &[entry(0x6040, 16), entry(0x60FF, 32), entry(0x60B2, 16)],
        // 0x0007 is the CiA 301 dummy mapping of 32 bits.
        ControlMode::Torque => &[entry(0x6040, 16), entry(0x6071, 16), entry(0x0007, 32)],
    };
    let tpdo1 = [entry(0x6041, 16), entry(0x6064, 32), entry(0x6077, 16)];
    let tpdo2 = [entry(0x606C, 32)];
    let optional = |w: Write| Write {
        optional: true,
        ..w
    };
    let mut w = vec![
        write(
            CONSUMER_HEARTBEAT,
            1,
            (HOST_NODE << 16) | u32::from(guard.consumer_ms),
            4,
        ),
        write(ABORT_CONNECTION_OPTION, 0, ABORT_QUICK_STOP, 2),
        optional(write(QUICK_STOP_OPTION, 0, QUICK_STOP_STAY, 2)),
        optional(write(
            RATED_TORQUE,
            0,
            (units.rated_nm * 1e3).round() as u32,
            4,
        )),
        write(MODE_OF_OPERATION, 0, u32::from(mode_code(mode)), 1),
    ];
    for (comm, map, entries, kind) in [
        (0x1400, 0x1600, target, 255),
        (0x1800, 0x1A00, &tpdo1[..], 1),
        (0x1801, 0x1A01, &tpdo2[..], 1),
    ] {
        w.push(write(map, 0, 0, 1));
        w.extend(
            entries
                .iter()
                .enumerate()
                .map(|(i, &e)| write(map, i as u8 + 1, e, 4)),
        );
        w.push(write(map, 0, entries.len() as u32, 1));
        w.push(write(comm, 2, kind, 1));
    }
    w.push(optional(write(0x1400, 5, u32::from(guard.consumer_ms), 2)));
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

/// Applies [config_writes] to 'node' by confirmed SDO writes, one at a time, before NMT start. Returns the optional objects the drive refused.
pub fn configure<B: FrameBus>(
    bus: &mut B,
    node: u8,
    mode: ControlMode,
    units: &Units,
    guard: Guard,
    timeout: Duration,
) -> Result<Vec<(u16, u8)>, ConfigError> {
    let mut refused = Vec::new();
    for w in config_writes(mode, units, guard) {
        let (index, sub) = (w.index, w.sub);
        match exchange(
            bus,
            node,
            &sdo_download(node, index, sub, w.value, w.bytes),
            timeout,
        )? {
            Some((i, s, SdoReply::Ack)) if (i, s) == (index, sub) => {}
            Some((i, s, SdoReply::Abort(_))) if (i, s) == (index, sub) && w.optional => {
                refused.push((index, sub));
            }
            Some((i, s, SdoReply::Abort(code))) if (i, s) == (index, sub) => {
                return Err(ConfigError::Aborted { index, sub, code })
            }
            _ => return Err(ConfigError::NoReply { index, sub }),
        }
    }
    Ok(refused)
}

pub const CONTROLWORD: u16 = 0x6040;
pub const STATUSWORD: u16 = 0x6041;
pub const POSITION_ACTUAL: u16 = 0x6064;
pub const TARGET_POSITION: u16 = 0x607A;

/// Writes the target position (0x607A) to the position the drive reports (0x6064) and returns it: a CSP drive enabled before the host's first RPDO lands then holds where it is instead of driving to a stale target (0 at power-up).
pub fn seed_target<B: FrameBus>(
    bus: &mut B,
    node: u8,
    timeout: Duration,
) -> Result<i32, ConfigError> {
    let at = read_object(bus, node, POSITION_ACTUAL, 0, timeout)?;
    let (index, sub) = (TARGET_POSITION, 0);
    match exchange(bus, node, &sdo_download(node, index, sub, at, 4), timeout)? {
        Some((i, s, SdoReply::Ack)) if (i, s) == (index, sub) => Ok(at as i32),
        Some((i, s, SdoReply::Abort(code))) if (i, s) == (index, sub) => {
            Err(ConfigError::Aborted { index, sub, code })
        }
        _ => Err(ConfigError::NoReply { index, sub }),
    }
}
pub const HOMING_METHOD: u16 = 0x6098;
/// Mode of operation 6: homing.
pub const MODE_HOMING: u8 = 6;
pub const CW_HOMING_START: u16 = 1 << 4;
pub const SW_TARGET_REACHED: u16 = 1 << 10;
pub const SW_HOMING_ATTAINED: u16 = 1 << 12;
pub const SW_HOMING_ERROR: u16 = 1 << 13;

fn put<B: FrameBus>(
    bus: &mut B,
    node: u8,
    index: u16,
    value: u32,
    bytes: u8,
) -> Result<(), String> {
    let t = Duration::from_millis(300);
    match exchange(bus, node, &sdo_download(node, index, 0, value, bytes), t) {
        Ok(Some((i, 0, SdoReply::Ack))) if i == index => Ok(()),
        Ok(Some((_, _, SdoReply::Abort(code)))) => Err(format!(
            "the drive refused object {index:#06x} (abort {code:#010x})"
        )),
        Ok(_) => Err(format!("no reply writing object {index:#06x}")),
        Err(e) => Err(e.to_string()),
    }
}

/// Homes 'node' by its own homing mode: mode of operation 6, the configured method in 0x6098, the power state machine up to Operation enabled, then the start bit of the controlword; waits for homing attained and target reached in the statusword, fails on its error bit or at 'timeout', and returns the position the drive reports afterwards (rad). The drive is left switched off.
pub fn home_by_sdo<B: FrameBus>(
    bus: &mut B,
    node: u8,
    method: i8,
    units: &Units,
    timeout: Duration,
) -> Result<f64, String> {
    put(bus, node, MODE_OF_OPERATION, u32::from(MODE_HOMING), 1)?;
    put(bus, node, HOMING_METHOD, u32::from(method as u8), 1)?;
    for cw in [CW_SHUTDOWN, CW_SWITCH_ON, CW_ENABLE] {
        put(bus, node, CONTROLWORD, u32::from(cw), 2)?;
    }
    put(
        bus,
        node,
        CONTROLWORD,
        u32::from(CW_ENABLE | CW_HOMING_START),
        2,
    )?;
    let end = Instant::now() + timeout;
    let poll = Duration::from_millis(200);
    let outcome = loop {
        let sw = read_object(bus, node, STATUSWORD, 0, poll).map_err(|e| e.to_string())? as u16;
        if sw & SW_HOMING_ERROR != 0 {
            break Err(format!(
                "the drive reported a homing error (statusword {sw:#06x})"
            ));
        }
        if sw & (SW_HOMING_ATTAINED | SW_TARGET_REACHED) == SW_HOMING_ATTAINED | SW_TARGET_REACHED {
            break Ok(());
        }
        if Instant::now() >= end {
            break Err(format!(
                "homing method {method} was not attained within {} ms",
                timeout.as_millis()
            ));
        }
        std::thread::sleep(Duration::from_millis(5));
    };
    let raw = read_object(bus, node, POSITION_ACTUAL, 0, poll);
    put(bus, node, CONTROLWORD, 0, 2)?;
    outcome?;
    Ok(f64::from(raw.map_err(|e| e.to_string())? as i32) / units.pos_per_rad)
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

/// Every CAN id the node 'node' uses, with what it is.
pub fn cob_ids(node: u8) -> [(&'static str, u32); 7] {
    let n = u32::from(node);
    [
        ("emergency", EMCY + n),
        ("TPDO1", TPDO1 + n),
        ("RPDO1", RPDO1 + n),
        ("TPDO2", TPDO2 + n),
        ("SDO reply", SDO_TX + n),
        ("SDO request", SDO_RX + n),
        ("heartbeat", HEARTBEAT + n),
    ]
}

/// The ids every CiA 402 bus uses whatever the nodes: NMT, SYNC and the host heartbeat.
pub const GLOBAL_IDS: [(&str, u32); 3] = [
    ("NMT", NMT),
    ("SYNC", SYNC),
    ("host heartbeat", HEARTBEAT + HOST_NODE),
];
