//! A simulated CiA 402 servo for the stepped bus and vcan: an object dictionary reached by SDO, NMT, the 402 power state machine driven by the controlword, a mode of operation chosen by SDO, TPDOs that go out only when a SYNC arrives, a heartbeat producer, and the drive's own reaction to a silent host (consumer heartbeat time, RPDO deadline, abort connection option), so the CiA 402 codec is exercised end to end with no hardware.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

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
    /// The statusword of the state: remote bit 9, and the quick-stop bit 5 as the profile defines it.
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

    /// What the drive gives the plant in this state: a quick stop brakes to zero speed, every other state outside Operation enabled drives no torque.
    fn hold(self) -> JointCommand {
        match self {
            Self::QuickStopActive => JointCommand::setpoint(ControlMode::Velocity, 0.0),
            _ => JointCommand::torque(0.0),
        }
    }
}

struct Axis {
    state: State,
    operational: bool,
    emcy_sent: bool,
    /// A fault cause that persists until cleared; a fault reset does not leave Fault while it holds.
    cause: bool,
    controlword: u16,
    dictionary: Vec<((u16, u8), u32)>,
    /// A host heartbeat or RPDO arrived since the last tick, and when the last one did.
    hb_seen: bool,
    rpdo_seen: bool,
    hb_last: Option<Instant>,
    rpdo_last: Option<Instant>,
    /// The abort reaction has run and no host sign of life has come since.
    aborted: bool,
    /// How many times the drive reacted to a silent host by leaving its running state.
    aborts: u32,
    /// How many RPDOs (host commands) the drive has accepted.
    rpdos: u32,
    /// How many times the power state changed; a host that follows stale statuswords makes it climb far past the dozen of a clean bring-up.
    transitions: u32,
    /// Homing mode: attained or refused since the start bit rose, and the position object (0x6064) the drive reports.
    home_attained: bool,
    home_error: bool,
    home_fault: bool,
    position_obj: i32,
    /// The target position object (0x607A, user units): 0 at power-up, set by SDO or by a CSP RPDO; an enabled CSP drive drives to it until the next RPDO lands.
    target: i32,
    /// The state the plant was last commanded for: a state change by SDO (homing's switch-off, an enable) commands the plant too, not only an RPDO.
    plant_state: State,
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

    /// One transition of the CiA 402 power state machine for 'cw'.
    fn apply(&mut self, cw: u16) {
        let before = self.state;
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
            State::SwitchedOn if cw & 0x87 == CW_SHUTDOWN => State::ReadyToSwitchOn,
            State::SwitchedOn if cw & 0x82 == 0 => State::SwitchOnDisabled,
            State::OperationEnabled if cw & 0x82 == 0 => State::SwitchOnDisabled,
            State::OperationEnabled if cw & 0x06 == 0x02 => State::QuickStopActive,
            State::OperationEnabled if cw & 0x8F == CW_SWITCH_ON => State::SwitchedOn,
            State::OperationEnabled if cw & 0x87 == CW_SHUTDOWN => State::ReadyToSwitchOn,
            State::QuickStopActive if cw & 0x82 == 0 => State::SwitchOnDisabled,
            s => s,
        };
        self.transitions += u32::from(self.state != before);
    }

    /// The host went silent: the abort connection option code (0x6007) decides, 3 = quick stop, 2 = disable voltage, 1 = fault, 0 = nothing.
    fn abort(&mut self) {
        if !matches!(self.state, State::OperationEnabled | State::SwitchedOn) {
            return;
        }
        match self.object((ABORT_CONNECTION_OPTION, 0)) {
            Some(3) => self.state = State::QuickStopActive,
            Some(2) => self.state = State::SwitchOnDisabled,
            Some(1) => self.state = State::Fault,
            _ => {}
        }
    }
}

struct Inner<const N: usize> {
    axes: [Axis; N],
    synced: bool,
    identity: [u32; 4],
    /// Heartbeat producer period (ms; 0 = none) and when the next one is due.
    heartbeat_ms: u64,
    next_heartbeat: Option<Instant>,
    /// The position (rad) a homing run ends at.
    home_at: Option<f64>,
}

/// 'N' simulated CiA 402 nodes 'ids'; clones share the drive, so a test keeps one to inject faults and inspect state while the bus owns another.
#[derive(Clone)]
pub struct SimCia402<const N: usize> {
    ids: [u8; N],
    units: [Units; N],
    inner: Arc<Mutex<Inner<N>>>,
    /// Where homing put each joint since the plant was last told ([DriveSide::placements]).
    placed: Arc<Mutex<Vec<(usize, f64)>>>,
}

/// The device type of a CiA 402 drive: profile 402, servo drive.
pub const DEVICE_TYPE_402: u32 = 0x0002_0192;

impl<const N: usize> SimCia402<N> {
    pub fn new(ids: [u8; N], units: [Units; N]) -> Self {
        let axis = || Axis {
            state: State::SwitchOnDisabled,
            operational: false,
            emcy_sent: false,
            cause: false,
            controlword: 0,
            dictionary: vec![((DEVICE_TYPE, 0), DEVICE_TYPE_402)],
            hb_seen: false,
            rpdo_seen: false,
            hb_last: None,
            rpdo_last: None,
            aborted: false,
            aborts: 0,
            rpdos: 0,
            transitions: 0,
            home_attained: false,
            home_error: false,
            home_fault: false,
            position_obj: 0,
            target: 0,
            plant_state: State::SwitchOnDisabled,
        };
        Self {
            ids,
            units,
            placed: Arc::default(),
            inner: Arc::new(Mutex::new(Inner {
                axes: std::array::from_fn(|_| axis()),
                synced: false,
                identity: [0x0000_0A11, 0x402, 0x0001_0002, 7],
                heartbeat_ms: 0,
                next_heartbeat: None,
                home_at: None,
            })),
        }
    }

    /// Makes every node produce a heartbeat every 'ms' (object 0x1017).
    /// Homing runs end with the position object at 'rad'.
    pub fn with_home_at(self, rad: f64) -> Self {
        self.inner.lock().expect("sim").home_at = Some(rad);
        self
    }

    /// A drive whose homing fails (no home switch, a method it does not support): its statusword raises the homing error bit.
    pub fn fail_homing(&self, joint: usize, fail: bool) {
        self.inner.lock().expect("sim").axes[joint].home_fault = fail;
    }

    pub fn with_heartbeat(self, ms: u64) -> Self {
        self.inner.lock().expect("sim").heartbeat_ms = ms;
        self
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

    /// How many times joint 'joint' left its running state because the host fell silent.
    pub fn aborts(&self, joint: usize) -> u32 {
        self.inner.lock().expect("sim").axes[joint].aborts
    }

    /// Each axis as the drive itself sees it (power state, NMT started, last controlword, RPDOs accepted, reactions to a silent host), for a failing test to print.
    pub fn report(&self) -> String {
        let g = self.inner.lock().expect("sim");
        let line = |(j, a): (usize, &Axis)| {
            format!(
                "joint {j} id {}: {:?}, nmt started {}, controlword {:#06x}, {} RPDOs accepted, {} state changes, {} silent-host reactions",
                self.ids[j], a.state, a.operational, a.controlword, a.rpdos, a.transitions, a.aborts
            )
        };
        g.axes
            .iter()
            .enumerate()
            .map(line)
            .collect::<Vec<_>>()
            .join("\n  ")
    }

    /// How many times joint 'joint' changed power state.
    pub fn state_changes(&self, joint: usize) -> u32 {
        self.inner.lock().expect("sim").axes[joint].transitions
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
        let home_at = g.home_at;
        let pos_per_rad = self.units[axis].pos_per_rad;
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
                    // Writing a watch's time restarts it (CiA 301): it runs again from the first heartbeat or RPDO after the write, not from one seen before (a commissioning drill's).
                    match (index, sub) {
                        (CONSUMER_HEARTBEAT, 1) => (a.hb_last, a.hb_seen) = (None, false),
                        (0x1400, 5) => (a.rpdo_last, a.rpdo_seen) = (None, false),
                        (TARGET_POSITION, 0) => a.target = value as i32,
                        _ => {}
                    }
                    if index == CONTROLWORD {
                        let cw = value as u16;
                        a.apply(cw);
                        a.home_attained = false;
                        a.home_error = false;
                        let homing =
                            a.object((MODE_OF_OPERATION, 0)) == Some(u32::from(MODE_HOMING));
                        if cw & CW_HOMING_START != 0 && homing && a.state == State::OperationEnabled
                        {
                            let method = a.object((HOMING_METHOD, 0)).map(|m| m as u8 as i8);
                            match (home_at, method) {
                                (Some(at), Some(1..=35)) if !a.home_fault => {
                                    a.position_obj = (at * pos_per_rad) as i32;
                                    a.home_attained = true;
                                    self.placed.lock().expect("sim").push((axis, at));
                                }
                                _ => a.home_error = true,
                            }
                        }
                    }
                }
            }
            0x40 => {
                let value = match (index, sub) {
                    (IDENTITY, 0) => Some(4),
                    (IDENTITY, s @ 1..=4) => Some(identity[usize::from(s) - 1]),
                    (0x6041, 0) => Some(u32::from(
                        a.state.statusword()
                            | if a.home_attained {
                                SW_HOMING_ATTAINED | SW_TARGET_REACHED
                            } else {
                                0
                            }
                            | if a.home_error { SW_HOMING_ERROR } else { 0 },
                    )),
                    (0x6064, 0) => Some(a.position_obj as u32),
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
        } else if f.id == HEARTBEAT + HOST_NODE && f.len == 1 {
            g.axes.iter_mut().for_each(|a| a.hb_seen = true);
        } else if f.id & 0x780 == RPDO1 && f.len == 8 {
            let j = self.ids.iter().position(|&i| u32::from(i) == f.id & 0x7F)?;
            let a = &mut g.axes[j];
            if !a.operational {
                return None;
            }
            a.rpdo_seen = true;
            a.rpdos += 1;
            let d = &f.data;
            a.apply(u16::from_le_bytes([d[0], d[1]]));
            let u = self.units[j];
            let nm = |lo: usize| {
                f64::from(i16::from_le_bytes([d[lo], d[lo + 1]])) / PER_MILLE * u.rated_nm
            };
            let raw = f64::from(i32::from_le_bytes([d[2], d[3], d[4], d[5]]));
            let mode = a.mode().filter(|_| a.state == State::OperationEnabled);
            let cmd = match mode {
                Some(ControlMode::Position) => JointCommand {
                    torque_nm: nm(6),
                    ..JointCommand::setpoint(ControlMode::Position, raw / u.pos_per_rad)
                },
                Some(ControlMode::Velocity) => JointCommand {
                    torque_nm: nm(6),
                    ..JointCommand::setpoint(ControlMode::Velocity, raw / u.vel_per_rad_s)
                },
                Some(ControlMode::Torque) => JointCommand::torque(nm(2)),
                None => a.state.hold(),
            };
            if matches!(mode, Some(ControlMode::Position)) {
                a.target = raw as i32;
            }
            a.plant_state = a.state;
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

    fn placements(&self) -> Vec<(usize, f64)> {
        std::mem::take(&mut *self.placed.lock().expect("sim"))
    }

    fn feedback_due(&self) -> bool {
        std::mem::take(&mut self.inner.lock().expect("sim").synced)
    }

    fn on_tick(&self, now: Instant) -> (Vec<Frame>, Vec<DriveMsg>) {
        let mut g = self.inner.lock().expect("sim");
        let mut frames = Vec::new();
        let mut commands = Vec::new();
        for (j, a) in g.axes.iter_mut().enumerate() {
            if a.state != a.plant_state {
                a.plant_state = a.state;
                let csp = a.state == State::OperationEnabled
                    && matches!(a.mode(), Some(ControlMode::Position));
                let at = f64::from(a.target) / self.units[j].pos_per_rad;
                commands.push(DriveMsg::Command(
                    j,
                    if csp {
                        JointCommand::setpoint(ControlMode::Position, at)
                    } else {
                        a.state.hold()
                    },
                ));
            }
            if std::mem::take(&mut a.hb_seen) {
                (a.hb_last, a.aborted) = (Some(now), false);
            }
            if std::mem::take(&mut a.rpdo_seen) {
                (a.rpdo_last, a.aborted) = (Some(now), false);
            }
            // Consumer heartbeat time (0x1016:1, node id in bits 16 to 23, ms in bits 0 to 15) and the RPDO event timer (0x1400:5, ms); each watches from the first message.
            let silent = |last: Option<Instant>, ms: u64| {
                ms > 0
                    && last.is_some_and(|t| {
                        now.saturating_duration_since(t) > Duration::from_millis(ms)
                    })
            };
            let consumer = a
                .object((CONSUMER_HEARTBEAT, 1))
                .filter(|v| (v >> 16) & 0xFF == HOST_NODE);
            let heartbeat_lost = silent(a.hb_last, consumer.map_or(0, |v| u64::from(v & 0xFFFF)));
            let rpdo_lost = silent(a.rpdo_last, a.object((0x1400, 5)).map_or(0, u64::from));
            if (heartbeat_lost || rpdo_lost) && !a.aborted {
                a.aborted = true;
                eprintln!(
                    "SIMABORT drive {j} heartbeat_lost={heartbeat_lost} rpdo_lost={rpdo_lost}"
                );
                let before = a.state;
                a.abort();
                a.aborts += u32::from(a.state != before);
                commands.push(DriveMsg::Command(j, a.state.hold()));
                a.plant_state = a.state;
            }
        }
        // An emergency frame (CiA 301: 0x080+n, error code 0x1000 generic error) once per entry into Fault.
        for (a, &id) in g.axes.iter_mut().zip(&self.ids) {
            if a.state == State::Fault && !a.emcy_sent {
                a.emcy_sent = true;
                frames.push(Frame {
                    id: 0x080 + u32::from(id),
                    len: 8,
                    data: [0x00, 0x10, 0, 0, 0, 0, 0, 0],
                    extended: false,
                });
            } else if a.state != State::Fault {
                a.emcy_sent = false;
            }
        }
        let period = g.heartbeat_ms;
        if period > 0 && g.next_heartbeat.is_none_or(|t| now >= t) {
            g.next_heartbeat = Some(now + Duration::from_millis(period));
            for (a, &id) in g.axes.iter().zip(&self.ids) {
                let nmt = if a.operational { 0x05 } else { 0x7F };
                frames.push(Frame {
                    id: HEARTBEAT + u32::from(id),
                    len: 1,
                    data: [nmt, 0, 0, 0, 0, 0, 0, 0],
                    extended: false,
                });
            }
        }
        (frames, commands)
    }

    fn encode_aux(&self, joint: usize, fb: &JointFeedback) -> Option<Frame> {
        let v =
            ((fb.velocity_rad_s * self.units[joint].vel_per_rad_s).round() as i32).to_le_bytes();
        Some(Frame {
            id: TPDO2 + u32::from(self.ids[joint]),
            len: 4,
            data: [v[0], v[1], v[2], v[3], 0, 0, 0, 0],
            extended: false,
        })
    }

    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        let u = self.units[joint];
        let sw = self.inner.lock().expect("sim").axes[joint]
            .state
            .statusword()
            .to_le_bytes();
        let p = ((fb.position_rad * u.pos_per_rad).round() as i32).to_le_bytes();
        let t = ((fb.torque_nm / u.rated_nm * PER_MILLE).round() as i16).to_le_bytes();
        Frame {
            id: TPDO1 + u32::from(self.ids[joint]),
            len: 8,
            data: [sw[0], sw[1], p[0], p[1], p[2], p[3], t[0], t[1]],
            extended: false,
        }
    }
}
