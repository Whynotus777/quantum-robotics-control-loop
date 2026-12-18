//! ODrive CANSimple codec (ODrive Pro, S1 and Micro, firmware 0.6.x) mapping joints to node ids, so the loop drives real ODrive axes in torque, velocity or position mode and treats any axis error as a sensor fault.
//!
//! Frame ids are `node_id << 5 | cmd_id` (11 bit), payloads little-endian, from the public CANSimple protocol
//! page (docs.odriverobotics.com, "CAN Protocol"). ODrive works in turns, so radians are converted at this boundary.
//!
//! ```text
//! cmd  name                   dir   payload
//! 0x01 Heartbeat             rx    Axis_Error u32 | Axis_State u8 | Procedure_Result u8 | Trajectory_Done u8
//! 0x02 Estop                 tx    empty; the axis disarms with ESTOP_REQUESTED
//! 0x07 Set_Axis_State        tx    Axis_Requested_State u32
//! 0x09 Get_Encoder_Estimates rx    Pos_Estimate f32 [turn] | Vel_Estimate f32 [turn/s]
//! 0x0b Set_Controller_Mode   tx    Control_Mode u32 | Input_Mode u32
//! 0x0c Set_Input_Pos         tx    Input_Pos f32 [turn] | Vel_FF i16 [mturn/s] | Torque_FF i16 [mN*m]
//! 0x0d Set_Input_Vel         tx    Input_Vel f32 [turn/s] | Input_Torque_FF f32 [N*m]
//! 0x0e Set_Input_Torque      tx    Input_Torque f32 [N*m]
//! ```
//!
//! A heartbeat is a fault when `Axis_Error` is non-zero or the axis is not in `CLOSED_LOOP_CONTROL`: either way the
//! commands no longer move the motor, so the loop must stop. A non-finite encoder estimate is a fault too.

use std::f64::consts::TAU;
use std::time::Duration;

use super::bus_load::{AxisTraffic, Stream};
use super::detection::Detection;
use super::generic::DriveMsg;
use super::{
    ControlMode, DriveSide, Frame, JointCodec, JointCommand, JointFeedback, Rx, MAX_JOINTS,
};

const CMD_GET_VERSION: u32 = 0x00;
const CMD_HEARTBEAT: u32 = 0x01;
const CMD_ESTOP: u32 = 0x02;
const CMD_RX_SDO: u32 = 0x04;
const CMD_SET_AXIS_STATE: u32 = 0x07;
const CMD_CLEAR_ERRORS: u32 = 0x18;
const CMD_GET_ERROR: u32 = 0x03;
const CMD_ADDRESS: u32 = 0x06;
const CMD_ENCODER_ESTIMATES: u32 = 0x09;
/// Get_Iq: Iq_Setpoint f32 | Iq_Measured f32, in A. ODrive sends it periodically once its cyclic rate is set (Set_Axis_State is not needed).
const CMD_GET_IQ: u32 = 0x14;
const CMD_GET_TEMPERATURE: u32 = 0x15;
const CMD_REBOOT: u32 = 0x16;
const CMD_GET_BUS_VOLTAGE_CURRENT: u32 = 0x17;
const CMD_SET_CONTROLLER_MODE: u32 = 0x0b;
const CMD_SET_INPUT_POS: u32 = 0x0c;
const CMD_SET_INPUT_VEL: u32 = 0x0d;
const CMD_SET_INPUT_TORQUE: u32 = 0x0e;

/// Node id 0x3f is the unaddressed/broadcast id; a node on it sends no cyclic messages.
pub const UNADDRESSED: u8 = 0x3f;

/// `ODrive.Error` bits the codec and simulator name.
pub const ESTOP_REQUESTED: u32 = 0x0200_0000;
pub const WATCHDOG_TIMER_EXPIRED: u32 = 0x0100_0000;

/// `ODrive.Axis.AxisState` values this crate requests or expects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AxisState {
    Idle = 1,
    /// ENCODER_INDEX_SEARCH: the drive turns the motor until it finds its encoder index, then returns to idle.
    EncoderIndexSearch = 6,
    ClosedLoopControl = 8,
}

/// `ODrive.Controller.InputMode.PASSTHROUGH`: setpoints are applied as sent, with no ramp or filter.
const INPUT_MODE_PASSTHROUGH: u32 = 1;

fn id(node: u8, cmd: u32) -> u32 {
    (u32::from(node) << 5) | cmd
}

/// The same value as signed thousandths, saturating, for the 0.001-scaled feed-forward fields.
fn milli(v: f64) -> [u8; 2] {
    ((v * 1e3).round() as i16).to_le_bytes()
}

fn frame(id: u32, data: &[u8]) -> Frame {
    let mut f = Frame {
        id,
        len: data.len() as u8,
        data: [0; 8],
        extended: false,
    };
    f.data[..data.len()].copy_from_slice(data);
    f
}

fn f32_at(d: &[u8; 8], at: usize) -> f32 {
    f32::from_le_bytes([d[at], d[at + 1], d[at + 2], d[at + 3]])
}

/// Joint `j` is the ODrive with node id `nodes[j]`.
#[derive(Debug, Clone, Copy)]
pub struct ODrive<const N: usize> {
    nodes: [u8; N],
    /// Torque per amp of measured Iq at the joint (N m/A); 1 until set, so torque readings are amps until then.
    nm_per_amp: [f64; N],
    /// The flat-endpoint id of `axis.config.can.iq_msg_rate_ms` and the period to set it to, once known: `arm` then writes it so the drive streams Get_Iq.
    iq_stream: Option<(u16, u32)>,
    /// Joints that must complete an index search before a position move or the closed-loop request, and which have.
    index_gate: Option<(u64, super::odrive_index::HomedMask)>,
}

impl<const N: usize> ODrive<N> {
    /// Rejects the unaddressed id `0x3f`, ids above it, and duplicates.
    pub fn new(nodes: [u8; N]) -> Result<Self, &'static str> {
        Self::build(nodes, [1.0; N])
    }

    /// Fails closed for the joints in 'joints' (bit i is joint i) until 'homed' marks them: no closed-loop request, and a position command becomes an idle request.
    pub fn requiring_index(mut self, joints: u64, homed: super::odrive_index::HomedMask) -> Self {
        self.index_gate = Some((joints, homed));
        self
    }

    fn unhomed(&self, joint: usize) -> bool {
        self.index_gate
            .as_ref()
            .is_some_and(|(need, homed)| need & (1 << joint) != 0 && !homed.is_homed(joint))
    }

    /// Makes `arm` also write `iq_msg_rate_ms` (flat-endpoint id `endpoint` of the drive's firmware) to `rate_ms`, so every axis streams its measured current (Get_Iq) and `Sample::torques` is filled.
    pub fn with_iq_stream(mut self, endpoint: u16, rate_ms: u32) -> Self {
        self.iq_stream = Some((endpoint, rate_ms));
        self
    }

    /// `new` with each joint's torque constant, so Get_Iq readings become N m.
    pub fn with_torque_constants(
        nodes: [u8; N],
        nm_per_amp: [f64; N],
    ) -> Result<Self, &'static str> {
        Self::build(nodes, nm_per_amp)
    }

    fn build(nodes: [u8; N], nm_per_amp: [f64; N]) -> Result<Self, &'static str> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        for (i, &n) in nodes.iter().enumerate() {
            if n >= UNADDRESSED {
                return Err("node ids must be below 0x3f");
            }
            if nodes[..i].contains(&n) {
                return Err("duplicate node id");
            }
        }
        Ok(Self {
            nodes,
            nm_per_amp,
            iq_stream: None,
            index_gate: None,
        })
    }

    /// An RxSdo write of the 32-bit value 'value' (a float's bits for a float parameter) to flat endpoint 'endpoint'.
    pub fn write_param(&self, joint: usize, endpoint: u16, value: u32) -> Frame {
        let mut data = [0; 8];
        data[0] = 1;
        data[1..3].copy_from_slice(&endpoint.to_le_bytes());
        data[4..].copy_from_slice(&value.to_le_bytes());
        frame(id(self.nodes[joint], CMD_RX_SDO), &data)
    }

    /// Set_Axis_State, e.g. `ClosedLoopControl` to arm and `Idle` to disarm.
    pub fn set_axis_state(&self, joint: usize, state: AxisState) -> Frame {
        frame(
            id(self.nodes[joint], CMD_SET_AXIS_STATE),
            &(state as u32).to_le_bytes(),
        )
    }

    /// The node id of every joint.
    pub fn nodes(&self) -> [u8; N] {
        self.nodes
    }

    /// What each axis puts on the bus at `loop_hz` with drives sending estimates and heartbeats at the `detection` periods; frame lengths come from the encoders, so they cannot drift from the codec.
    pub fn traffic(&self, loop_hz: f64, detection: &Detection) -> AxisTraffic {
        let stream = |len: u8, period: Duration| Stream {
            len,
            hz: period.as_secs_f64().recip(),
            extended: false,
        };
        AxisTraffic {
            command: Stream {
                len: self.encode_command(0, &JointCommand::torque(0.0)).len,
                hz: loop_hz,
                extended: false,
            },
            background: vec![
                stream(encode_estimates(0, 0.0, 0.0).len, detection.estimate_period),
                stream(
                    encode_heartbeat(0, 0, AxisState::Idle).len,
                    detection.heartbeat_period,
                ),
            ],
        }
    }

    /// Clear_Errors, the host's way to recover an axis after a fault (the loop never sends it by itself).
    pub fn clear_errors(&self, joint: usize) -> Frame {
        frame(id(self.nodes[joint], CMD_CLEAR_ERRORS), &[0])
    }

    /// The two frames that arm an axis for `mode`: Set_Controller_Mode, then Set_Axis_State closed loop.
    pub fn arm_frames(&self, joint: usize, mode: ControlMode) -> [Frame; 2] {
        [
            self.set_controller_mode(joint, mode),
            self.set_axis_state(joint, AxisState::ClosedLoopControl),
        ]
    }

    /// Set_Controller_Mode matching the `ControlMode` the loop will command, with pass-through input.
    pub fn set_controller_mode(&self, joint: usize, mode: ControlMode) -> Frame {
        let control_mode: u32 = match mode {
            ControlMode::Torque => 1,
            ControlMode::Velocity => 2,
            ControlMode::Position => 3,
        };
        let mut data = [0; 8];
        data[..4].copy_from_slice(&control_mode.to_le_bytes());
        data[4..].copy_from_slice(&INPUT_MODE_PASSTHROUGH.to_le_bytes());
        frame(id(self.nodes[joint], CMD_SET_CONTROLLER_MODE), &data)
    }
}

impl<const N: usize> JointCodec for ODrive<N> {
    /// A zero torque: every Set_Input message feeds the drive's watchdog.
    fn settle_frame(&self, joint: usize) -> Option<Frame> {
        Some(self.encode_command(joint, &JointCommand::torque(0.0)))
    }

    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        if c.mode == ControlMode::Position && self.unhomed(joint) {
            return self.set_axis_state(joint, AxisState::Idle);
        }
        let node = self.nodes[joint];
        let (pos, vel) = (c.position_rad / TAU, c.velocity_rad_s / TAU);
        let mut d = [0; 8];
        match c.mode {
            ControlMode::Torque => {
                d[..4].copy_from_slice(&(c.torque_nm as f32).to_le_bytes());
                frame(id(node, CMD_SET_INPUT_TORQUE), &d[..4])
            }
            ControlMode::Velocity => {
                d[..4].copy_from_slice(&(vel as f32).to_le_bytes());
                d[4..].copy_from_slice(&(c.torque_nm as f32).to_le_bytes());
                frame(id(node, CMD_SET_INPUT_VEL), &d)
            }
            ControlMode::Position => {
                d[..4].copy_from_slice(&(pos as f32).to_le_bytes());
                d[4..6].copy_from_slice(&milli(vel));
                d[6..].copy_from_slice(&milli(c.torque_nm));
                frame(id(node, CMD_SET_INPUT_POS), &d)
            }
        }
    }

    fn encode_estop(&self, joint: usize) -> Frame {
        frame(id(self.nodes[joint], CMD_ESTOP), &[])
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        if f.id > 0x7FF {
            return None; // extended, remote or error frame
        }
        let joint = self.nodes.iter().position(|&n| u32::from(n) == f.id >> 5)?;
        match (f.id & 0x1F, f.len) {
            (CMD_HEARTBEAT, 5..) => {
                let error = u32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]);
                Some(
                    if error != 0 || f.data[4] != AxisState::ClosedLoopControl as u8 {
                        Rx::Fault(joint)
                    } else {
                        Rx::Health(joint)
                    },
                )
            }
            (CMD_GET_IQ, 8) => Some(Rx::Torque(
                joint,
                f64::from(f32_at(&f.data, 4)) * self.nm_per_amp[joint],
            )),
            (CMD_ENCODER_ESTIMATES, 8) => {
                let (pos, vel) = (f64::from(f32_at(&f.data, 0)), f64::from(f32_at(&f.data, 4)));
                Some(if pos.is_finite() && vel.is_finite() {
                    Rx::Feedback(
                        joint,
                        JointFeedback {
                            position_rad: pos * TAU,
                            velocity_rad_s: vel * TAU,
                            torque_nm: f64::NAN,
                        },
                    )
                } else {
                    Rx::Fault(joint)
                })
            }
            _ => None,
        }
    }

    fn arm(&self, joint: usize, mode: ControlMode) -> Vec<Frame> {
        if self.unhomed(joint) {
            return Vec::new();
        }
        let mut frames = self.arm_frames(joint, mode).to_vec();
        if let Some((endpoint, rate_ms)) = self.iq_stream {
            let mut data = [0; 8];
            data[0] = 1;
            data[1..3].copy_from_slice(&endpoint.to_le_bytes());
            data[4..].copy_from_slice(&rate_ms.to_le_bytes());
            frames.insert(0, frame(id(self.nodes[joint], CMD_RX_SDO), &data));
        }
        frames
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        self.nodes
            .iter()
            .flat_map(|&n| {
                [
                    (id(n, CMD_HEARTBEAT), 0x7FF),
                    (id(n, CMD_ENCODER_ESTIMATES), 0x7FF),
                    (id(n, CMD_GET_IQ), 0x7FF),
                ]
            })
            .collect()
    }
}

impl<const N: usize> DriveSide for ODrive<N> {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        let (node, msg) = decode_host(f)?;
        let joint = self.nodes.iter().position(|&n| n == node)?;
        let command = |mode, c| Some(DriveMsg::Command(joint, JointCommand { mode, ..c }));
        match msg {
            HostMsg::Torque(nm) => command(ControlMode::Torque, JointCommand::torque(nm)),
            HostMsg::Velocity {
                turns_per_s,
                torque_ff_nm,
            } => command(
                ControlMode::Velocity,
                JointCommand {
                    velocity_rad_s: turns_per_s * TAU,
                    torque_nm: torque_ff_nm,
                    ..JointCommand::default()
                },
            ),
            HostMsg::Position {
                turns,
                velocity_ff_turns_per_s,
                torque_ff_nm,
            } => command(
                ControlMode::Position,
                JointCommand {
                    position_rad: turns * TAU,
                    velocity_rad_s: velocity_ff_turns_per_s * TAU,
                    torque_nm: torque_ff_nm,
                    ..JointCommand::default()
                },
            ),
            HostMsg::Estop => Some(DriveMsg::Estop(joint)),
            _ => None,
        }
    }

    /// The encoder estimates frame; ODrive reports no torque in it.
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        encode_estimates(
            self.nodes[joint],
            (fb.position_rad / TAU) as f32,
            (fb.velocity_rad_s / TAU) as f32,
        )
    }
}

/// A host-to-drive message, for simulated drives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HostMsg {
    /// Set_Input_Torque, N*m.
    Torque(f64),
    /// Set_Input_Vel, turn/s and N*m feed-forward.
    Velocity {
        turns_per_s: f64,
        torque_ff_nm: f64,
    },
    /// Set_Input_Pos, turn, turn/s and N*m feed-forward.
    Position {
        turns: f64,
        velocity_ff_turns_per_s: f64,
        torque_ff_nm: f64,
    },
    Estop,
    SetAxisState(u32),
    SetControllerMode {
        control_mode: u32,
        input_mode: u32,
    },
    ClearErrors,
    /// Get_Error request: the drive answers with its active errors and disarm reason.
    GetError,
    /// Get_Version request: the drive answers with its version.
    GetVersion,
    /// RxSdo write of a 32-bit parameter: the endpoint id comes from the firmware's flat_endpoints.json.
    WriteParam {
        endpoint: u16,
        value: u32,
    },
}

/// Drive side: `(node id, message)` for a host frame this crate encodes; `None` for anything else.
pub fn decode_host(f: &Frame) -> Option<(u8, HostMsg)> {
    let f = &Frame {
        id: f.id & !RTR,
        ..*f
    };
    if f.id > 0x7FF {
        return None;
    }
    let node = (f.id >> 5) as u8;
    let u32_at = |at: usize| {
        u32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
    };
    let milli_at = |at: usize| f64::from(i16::from_le_bytes([f.data[at], f.data[at + 1]])) / 1e3;
    let msg = match (f.id & 0x1F, f.len) {
        (CMD_GET_VERSION, 0) => HostMsg::GetVersion,
        (CMD_ESTOP, 0) => HostMsg::Estop,
        (CMD_SET_AXIS_STATE, 4..) => HostMsg::SetAxisState(u32_at(0)),
        (CMD_SET_CONTROLLER_MODE, 8) => HostMsg::SetControllerMode {
            control_mode: u32_at(0),
            input_mode: u32_at(4),
        },
        (CMD_SET_INPUT_TORQUE, 4..) => HostMsg::Torque(f64::from(f32_at(&f.data, 0))),
        (CMD_SET_INPUT_VEL, 8) => HostMsg::Velocity {
            turns_per_s: f64::from(f32_at(&f.data, 0)),
            torque_ff_nm: f64::from(f32_at(&f.data, 4)),
        },
        (CMD_SET_INPUT_POS, 8) => HostMsg::Position {
            turns: f64::from(f32_at(&f.data, 0)),
            velocity_ff_turns_per_s: milli_at(4),
            torque_ff_nm: milli_at(6),
        },
        (CMD_CLEAR_ERRORS, _) => HostMsg::ClearErrors,
        (CMD_GET_ERROR, 0) => HostMsg::GetError,
        (CMD_RX_SDO, 8) if f.data[0] == 1 => HostMsg::WriteParam {
            endpoint: u16::from_le_bytes([f.data[1], f.data[2]]),
            value: u32_at(4),
        },
        _ => return None,
    };
    Some((node, msg))
}

/// A Get_Version reply: the node id and the hardware and firmware version it reports (protocol version and the unreleased flag included).
pub fn decode_version(f: &Frame) -> Option<(u8, super::odrive_endpoints::Version)> {
    if f.id > 0x7FF || f.id & 0x1F != CMD_GET_VERSION || f.len != 8 {
        return None;
    }
    let d = &f.data;
    Some((
        (f.id >> 5) as u8,
        super::odrive_endpoints::Version {
            hw: [d[1], d[2], d[3]],
            fw: [d[4], d[5], d[6]],
            unreleased: d[7],
        },
    ))
}

/// Drive side: a node's Get_Version reply for the version `hw` / `fw` (release build).
pub fn encode_version(node: u8, hw: [u8; 3], fw: [u8; 3], unreleased: u8) -> Frame {
    frame(
        id(node, CMD_GET_VERSION),
        &[2, hw[0], hw[1], hw[2], fw[0], fw[1], fw[2], unreleased],
    )
}

/// Drive side: a node's Heartbeat frame.
pub fn encode_heartbeat(node: u8, axis_error: u32, state: AxisState) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&axis_error.to_le_bytes());
    data[4] = state as u8;
    frame(id(node, CMD_HEARTBEAT), &data)
}

/// Drive side: a node's Get_Iq frame (A).
pub fn encode_iq(node: u8, setpoint_a: f32, measured_a: f32) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&setpoint_a.to_le_bytes());
    data[4..].copy_from_slice(&measured_a.to_le_bytes());
    frame(id(node, CMD_GET_IQ), &data)
}

/// Drive side: a node's Get_Encoder_Estimates frame (turns, turns/s).
pub fn encode_estimates(node: u8, position_turns: f32, velocity_turns_per_s: f32) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&position_turns.to_le_bytes());
    data[4..].copy_from_slice(&velocity_turns_per_s.to_le_bytes());
    frame(id(node, CMD_ENCODER_ESTIMATES), &data)
}

/// SocketCAN's CAN_RTR_FLAG in a standard frame's id: the frame is a remote request. The ODrive CAN docs (https://docs.odriverobotics.com/v/latest/manual/can-protocol.html) say a message is requested with the RTR bit set, and that RTR=0 with an empty payload also works but "is susceptible to collisions with the ODrive's response". A SocketCAN read drops the flag, so a drive sim over vcan cannot tell the two framings apart.
pub const RTR: u32 = 0x4000_0000;

/// Host side: the Get_Error request for a node, as a remote frame ('rtr') or an empty data frame (like Get_Version).
pub fn encode_get_error_request(node: u8, rtr: bool) -> Frame {
    frame(id(node, CMD_GET_ERROR) | if rtr { RTR } else { 0 }, &[])
}

/// Host side: asks every ODrive on the bus for its node id and serial number: an Address remote frame to the broadcast node 0x3f (https://docs.odriverobotics.com/v/latest/manual/can-protocol.html, "Discovery & Addressing"). Addressed drives answer at once, unaddressed ones after a random delay of about 250 ms each, so listen for a few seconds.
pub fn encode_address_enumerate() -> Frame {
    frame(id(UNADDRESSED, CMD_ADDRESS) | RTR, &[])
}

/// Host side: gives the drive with this serial number the node id 'node'. A zero serial is the protocol's wildcard that matches every drive, so it is refused, as is a node id that is not a real one.
pub fn encode_address_assign(node: u8, serial: u64) -> Result<Frame, &'static str> {
    if serial == 0 || serial >= 1 << 48 {
        return Err("a serial number is 1 to 2^48 - 1; zero would address every drive");
    }
    if node >= UNADDRESSED {
        return Err("node ids must be below 0x3f");
    }
    let mut data = [0; 8];
    data[0] = node;
    data[1..7].copy_from_slice(&serial.to_le_bytes()[..6]);
    Ok(frame(id(UNADDRESSED, CMD_ADDRESS), &data))
}

/// (node id, serial number) of a drive's Address reply; an unaddressed drive reports node 0x3f.
pub fn decode_address(f: &Frame) -> Option<(u8, u64)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_ADDRESS && f.len >= 7).then(|| {
        let mut serial = [0; 8];
        serial[..6].copy_from_slice(&f.data[1..7]);
        (f.data[0], u64::from_le_bytes(serial))
    })
}

/// Drive side: a node's Get_Error reply, Active_Errors then Disarm_Reason (firmware 0.6.x: both are 'ODrive.Error' bit words).
pub fn encode_error(node: u8, active: u32, disarm_reason: u32) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&active.to_le_bytes());
    data[4..].copy_from_slice(&disarm_reason.to_le_bytes());
    frame(id(node, CMD_GET_ERROR), &data)
}

/// (node, active errors, disarm reason) of a Get_Error reply.
pub fn decode_error(f: &Frame) -> Option<(u8, u32, u32)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_GET_ERROR && f.len == 8).then(|| {
        let word = |at: usize| {
            u32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
        };
        ((f.id >> 5) as u8, word(0), word(4))
    })
}

/// The names of the set bits of a heartbeat's Axis_Error word (the 'ODrive.Error' bits of firmware 0.6.x), and the bits no name is known for.
pub fn axis_error_names(error: u32) -> (Vec<&'static str>, u32) {
    const BITS: [(u32, &str); 23] = [
        (0x1, "INITIALIZING"),
        (0x2, "SYSTEM_LEVEL"),
        (0x4, "TIMING_ERROR"),
        (0x8, "MISSING_ESTIMATE"),
        (0x10, "BAD_CONFIG"),
        (0x20, "DRV_FAULT"),
        (0x40, "MISSING_INPUT"),
        (0x100, "DC_BUS_OVER_VOLTAGE"),
        (0x200, "DC_BUS_UNDER_VOLTAGE"),
        (0x400, "DC_BUS_OVER_CURRENT"),
        (0x800, "DC_BUS_OVER_REGEN_CURRENT"),
        (0x1000, "CURRENT_LIMIT_VIOLATION"),
        (0x2000, "MOTOR_OVER_TEMP"),
        (0x4000, "INVERTER_OVER_TEMP"),
        (0x8000, "VELOCITY_LIMIT_VIOLATION"),
        (0x1_0000, "POSITION_LIMIT_VIOLATION"),
        (0x2_0000, "REQUESTED_CURRENT_TOO_HIGH"),
        (WATCHDOG_TIMER_EXPIRED, "WATCHDOG_TIMER_EXPIRED"),
        (ESTOP_REQUESTED, "ESTOP_REQUESTED"),
        (0x400_0000, "SPINOUT_DETECTED"),
        (0x800_0000, "BRAKE_RESISTOR_DISARMED"),
        (0x1000_0000, "THERMISTOR_DISCONNECTED"),
        (0x4000_0000, "CALIBRATION_ERROR"),
    ];
    let names: Vec<_> = BITS
        .iter()
        .filter(|(b, _)| error & b != 0)
        .map(|(_, n)| *n)
        .collect();
    let known: u32 = BITS
        .iter()
        .filter(|(b, _)| error & b != 0)
        .map(|(b, _)| b)
        .sum();
    (names, error & !known)
}

/// Host side: Get_Temperature request (0x15) for a node, as a remote frame ('rtr') or empty data frame.
pub fn encode_get_temperature_request(node: u8, rtr: bool) -> Frame {
    frame(
        id(node, CMD_GET_TEMPERATURE) | if rtr { RTR } else { 0 },
        &[],
    )
}

/// Drive side: a node's Get_Temperature reply (FET °C, motor °C).
pub fn encode_temperature(node: u8, fet_c: f32, motor_c: f32) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&fet_c.to_le_bytes());
    data[4..].copy_from_slice(&motor_c.to_le_bytes());
    frame(id(node, CMD_GET_TEMPERATURE), &data)
}

/// (node, FET °C, motor °C) of a Get_Temperature reply.
pub fn decode_temperature(f: &Frame) -> Option<(u8, f32, f32)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_GET_TEMPERATURE && f.len == 8).then(|| {
        let f32_at = |at: usize| {
            f32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
        };
        ((f.id >> 5) as u8, f32_at(0), f32_at(4))
    })
}

/// Host side: Get_Bus_Voltage_Current request (0x17) for a node, as a remote frame ('rtr') or empty data frame.
pub fn encode_get_bus_voltage_current_request(node: u8, rtr: bool) -> Frame {
    frame(
        id(node, CMD_GET_BUS_VOLTAGE_CURRENT) | if rtr { RTR } else { 0 },
        &[],
    )
}

/// Drive side: a node's Get_Bus_Voltage_Current reply (V, A).
pub fn encode_bus_voltage_current(node: u8, voltage_v: f32, current_a: f32) -> Frame {
    let mut data = [0; 8];
    data[..4].copy_from_slice(&voltage_v.to_le_bytes());
    data[4..].copy_from_slice(&current_a.to_le_bytes());
    frame(id(node, CMD_GET_BUS_VOLTAGE_CURRENT), &data)
}

/// (node, bus voltage V, bus current A) of a Get_Bus_Voltage_Current reply.
pub fn decode_bus_voltage_current(f: &Frame) -> Option<(u8, f32, f32)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_GET_BUS_VOLTAGE_CURRENT && f.len == 8).then(|| {
        let f32_at = |at: usize| {
            f32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
        };
        ((f.id >> 5) as u8, f32_at(0), f32_at(4))
    })
}

/// Safe subset of ODrive CANSimple Reboot (0x16) actions; erase and DFU are intentionally omitted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RebootAction {
    Reboot = 0,
    SaveConfiguration = 1,
}

/// Host side: Reboot (0x16) with action byte; refuses the broadcast/unaddressed node id 0x3f.
pub fn encode_reboot(node: u8, action: RebootAction) -> Result<Frame, &'static str> {
    if node >= UNADDRESSED {
        return Err("node ids must be below 0x3f");
    }
    Ok(frame(id(node, CMD_REBOOT), &[action as u8]))
}

/// Host side: Clear_Errors (0x18) for a node; refuses the broadcast/unaddressed node id 0x3f.
pub fn encode_clear_errors(node: u8) -> Result<Frame, &'static str> {
    if node >= UNADDRESSED {
        return Err("node ids must be below 0x3f");
    }
    Ok(frame(id(node, CMD_CLEAR_ERRORS), &[]))
}

/// (node, setpoint A, measured A) of a Get_Iq frame.
pub fn decode_iq(f: &Frame) -> Option<(u8, f32, f32)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_GET_IQ && f.len == 8).then(|| {
        let f32_at = |at: usize| {
            f32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
        };
        ((f.id >> 5) as u8, f32_at(0), f32_at(4))
    })
}

/// (node, position turns, velocity turns/s) of a Get_Encoder_Estimates frame.
pub fn decode_estimates(f: &Frame) -> Option<(u8, f32, f32)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_ENCODER_ESTIMATES && f.len == 8).then(|| {
        let f32_at = |at: usize| {
            f32::from_le_bytes([f.data[at], f.data[at + 1], f.data[at + 2], f.data[at + 3]])
        };
        ((f.id >> 5) as u8, f32_at(0), f32_at(4))
    })
}

/// (node, error word, axis state) of a heartbeat frame.
pub fn decode_heartbeat(f: &Frame) -> Option<(u8, u32, u8)> {
    (f.id <= 0x7FF && f.id & 0x1F == CMD_HEARTBEAT && f.len >= 5).then(|| {
        let error = u32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]);
        ((f.id >> 5) as u8, error, f.data[4])
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rig() -> ODrive<3> {
        ODrive::new([0, 1, 2]).unwrap()
    }

    fn rx(id: u32, data: &[u8]) -> Frame {
        frame(id, data)
    }

    #[test]
    fn health_power_thermal_and_reboot_frames_round_trip() {
        let req_t = encode_get_temperature_request(3, true);
        assert_eq!(
            (req_t.id & 0x7FF, req_t.id & RTR != 0, req_t.len),
            ((3 << 5) | 0x15, true, 0)
        );
        assert_eq!(
            decode_temperature(&encode_temperature(3, 42.5, 51.0)),
            Some((3, 42.5, 51.0))
        );

        let req_v = encode_get_bus_voltage_current_request(4, false);
        assert_eq!(
            (req_v.id & 0x7FF, req_v.id & RTR != 0, req_v.len),
            ((4 << 5) | 0x17, false, 0)
        );
        assert_eq!(
            decode_bus_voltage_current(&encode_bus_voltage_current(4, 48.2, 1.75)),
            Some((4, 48.2, 1.75))
        );

        let save = encode_reboot(2, RebootAction::SaveConfiguration).unwrap();
        assert_eq!((save.id, save.len, save.data[0]), ((2 << 5) | 0x16, 1, 1));
        assert!(encode_reboot(UNADDRESSED, RebootAction::Reboot).is_err());

        let clr = encode_clear_errors(2).unwrap();
        assert_eq!((clr.id, clr.len), ((2 << 5) | 0x18, 0));
        assert!(encode_clear_errors(UNADDRESSED).is_err());

        assert_eq!(decode_iq(&encode_iq(1, 2.5, 2.4)), Some((1, 2.5, 2.4)));
        assert_eq!(
            decode_estimates(&encode_estimates(1, -0.25, 1.5)),
            Some((1, -0.25, 1.5))
        );
    }

    #[test]
    fn address_frames_enumerate_assign_and_decode_as_the_docs_describe() {
        let ask = encode_address_enumerate();
        assert_eq!(
            (ask.id & 0x7FF, ask.id & RTR != 0, ask.len),
            (0x7E6, true, 0)
        );
        let serial = 0x0000_1122_3344_5566_u64;
        let set = encode_address_assign(5, serial).unwrap();
        assert_eq!((set.id, set.len), (0x7E6, 8));
        assert_eq!(&set.data[..7], &[5, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11]);
        assert_eq!(decode_address(&rx(0x7E6, &set.data)), Some((5, serial)));
        assert_eq!(
            decode_address(&rx(0x0A1, &[5, 0, 0, 0, 0, 0, 0, 0])),
            None,
            "not an Address id"
        );
        assert_eq!(decode_address(&rx(0x0C6, &[5, 1, 2])), None, "too short");
        assert!(
            encode_address_assign(5, 0).is_err(),
            "a zero serial is the wildcard"
        );
        assert!(encode_address_assign(UNADDRESSED, 7).is_err());
        assert!(encode_address_assign(5, 1 << 48).is_err());
    }

    // Golden frames. "docs" = bytes shown on the ODrive CAN pages; "table" = built from the documented
    // field table (IEEE 754: 1.0 = 3f800000, 2.5 = 40200000, -0.5 = bf000000).

    #[test]
    fn set_axis_state_closed_loop_matches_the_docs_example() {
        // docs: arbitration_id=(node_id << 5 | 0x07), data=struct.pack('<I', 8)
        assert_eq!(
            rig().set_axis_state(0, AxisState::ClosedLoopControl),
            rx(0x007, &[8, 0, 0, 0])
        );
        assert_eq!(
            rig().set_axis_state(1, AxisState::ClosedLoopControl),
            rx(0x027, &[8, 0, 0, 0])
        );
        assert_eq!(
            rig().set_axis_state(2, AxisState::Idle),
            rx(0x047, &[1, 0, 0, 0])
        );
    }

    #[test]
    fn set_input_vel_matches_the_docs_example() {
        // docs: arbitration_id=(node_id << 5 | 0x0d), data=struct.pack('<ff', 1.0, 0.0) for 1 turn/s
        let cmd = JointCommand {
            velocity_rad_s: TAU,
            mode: ControlMode::Velocity,
            ..Default::default()
        };
        assert_eq!(
            rig().encode_command(0, &cmd),
            rx(0x00D, &[0, 0, 0x80, 0x3F, 0, 0, 0, 0])
        );
    }

    #[test]
    fn set_input_torque_follows_the_table() {
        assert_eq!(
            rig().encode_command(2, &JointCommand::torque(2.5)),
            rx(0x04E, &[0, 0, 0x20, 0x40])
        );
    }

    #[test]
    fn set_input_pos_follows_the_table() {
        // 1 turn, 0.5 turn/s feed-forward (500 mturn/s = 0x01F4), 0.25 N*m feed-forward (250 mN*m = 0x00FA)
        let cmd = JointCommand {
            position_rad: TAU,
            velocity_rad_s: TAU / 2.0,
            torque_nm: 0.25,
            mode: ControlMode::Position,
        };
        assert_eq!(
            rig().encode_command(0, &cmd),
            rx(0x00C, &[0, 0, 0x80, 0x3F, 0xF4, 0x01, 0xFA, 0x00])
        );
    }

    #[test]
    fn estop_is_an_empty_frame_per_node() {
        assert_eq!(rig().encode_estop(1), rx(0x022, &[]));
        assert_eq!(rig().encode_estop(2), rx(0x042, &[]));
    }

    #[test]
    fn set_controller_mode_selects_torque_control_with_passthrough() {
        assert_eq!(
            rig().set_controller_mode(0, ControlMode::Torque),
            rx(0x00B, &[1, 0, 0, 0, 1, 0, 0, 0])
        );
        assert_eq!(
            rig().set_controller_mode(1, ControlMode::Position),
            rx(0x02B, &[3, 0, 0, 0, 1, 0, 0, 0])
        );
    }

    #[test]
    fn encoder_estimates_decode_to_radians() {
        // table: Pos_Estimate 1.0 turn, Vel_Estimate -0.5 turn/s
        let Some(Rx::Feedback(j, fb)) =
            rig().decode(&rx(0x029, &[0, 0, 0x80, 0x3F, 0, 0, 0, 0xBF]))
        else {
            panic!()
        };
        assert_eq!(j, 1);
        assert!(
            (fb.position_rad - TAU).abs() < 1e-9 && (fb.velocity_rad_s + TAU / 2.0).abs() < 1e-9
        );
    }

    #[test]
    fn heartbeats_from_the_docs_candump() {
        // docs: "001 [8] 00 00 00 00 01 00 00 00" is node 0 in IDLE; "021 [8] 00 00 00 00 08 00 00 00" is node 1 in CLOSED_LOOP_CONTROL
        let odrive = ODrive::new([0, 1]).unwrap();
        assert_eq!(
            odrive.decode(&rx(0x001, &[0, 0, 0, 0, 1, 0, 0, 0])),
            Some(Rx::Fault(0)),
            "idle axis cannot hold torque"
        );
        assert_eq!(
            odrive.decode(&rx(0x021, &[0, 0, 0, 0, 8, 0, 0, 0])),
            Some(Rx::Health(1)),
            "healthy closed-loop heartbeat"
        );
    }

    #[test]
    fn a_get_error_reply_round_trips_and_the_request_decodes_on_the_drive_side() {
        let reply = encode_error(2, ESTOP_REQUESTED, 0x2000);
        assert_eq!(decode_error(&reply), Some((2, ESTOP_REQUESTED, 0x2000)));
        assert_eq!(
            decode_host(&encode_get_error_request(2, false)),
            Some((2, HostMsg::GetError))
        );
        assert_eq!(
            decode_error(&encode_get_error_request(2, false)),
            None,
            "a request is not a reply"
        );
    }

    #[test]
    fn error_words_decode_to_names_and_leave_unnamed_bits_separate() {
        assert_eq!(axis_error_names(0), (vec![], 0));
        assert_eq!(
            axis_error_names(ESTOP_REQUESTED | WATCHDOG_TIMER_EXPIRED | 0x2000),
            (
                vec![
                    "MOTOR_OVER_TEMP",
                    "WATCHDOG_TIMER_EXPIRED",
                    "ESTOP_REQUESTED"
                ],
                0
            )
        );
        assert_eq!(axis_error_names(0x4 | 0x80), (vec!["TIMING_ERROR"], 0x80));
        assert_eq!(
            axis_error_names(0x2_0000).0,
            vec!["REQUESTED_CURRENT_TOO_HIGH"]
        );
        let remote = encode_get_error_request(2, true);
        assert_eq!(remote.id & RTR, RTR);
        assert_eq!(
            decode_host(&remote),
            Some((2, HostMsg::GetError)),
            "the drive side reads either framing"
        );
    }

    #[test]
    fn an_axis_error_in_a_closed_loop_heartbeat_is_a_fault() {
        // ODrive.Error.ESTOP_REQUESTED = 0x2000000, WATCHDOG_TIMER_EXPIRED = 0x1000000 (little-endian on the wire)
        assert_eq!(
            rig().decode(&rx(0x021, &[0, 0, 0, 0x02, 8, 0, 0, 0])),
            Some(Rx::Fault(1))
        );
        assert_eq!(
            rig().decode(&rx(0x041, &[0, 0, 0, 0x01, 8, 0, 0, 0])),
            Some(Rx::Fault(2))
        );
    }

    #[test]
    fn non_finite_estimates_are_faults() {
        let nan = f32::NAN.to_le_bytes();
        assert_eq!(
            rig().decode(&rx(0x009, &[nan[0], nan[1], nan[2], nan[3], 0, 0, 0, 0])),
            Some(Rx::Fault(0))
        );
    }

    #[test]
    fn other_nodes_other_messages_and_odd_frames_are_ignored() {
        let node3 = 3 << 5;
        assert_eq!(
            rig().decode(&rx(node3 | 0x09, &[0; 8])),
            None,
            "node not in this robot"
        );
        assert_eq!(
            rig().decode(&rx(0x014, &[0; 8])),
            Some(Rx::Torque(0, 0.0)),
            "Get_Iq reports the measured current"
        );
        assert_eq!(rig().decode(&rx(0x009, &[0; 7])), None, "short estimate");
        assert_eq!(rig().decode(&rx(0x001, &[0; 4])), None, "short heartbeat");
        assert_eq!(
            rig().decode(&rx(0x8000_0009, &[0; 8])),
            None,
            "extended-id flag"
        );
    }

    #[test]
    fn node_ids_are_validated() {
        assert!(ODrive::new([0, 0]).is_err());
        assert!(ODrive::new([0, UNADDRESSED]).is_err());
        assert!(ODrive::new([0, 62]).is_ok());
    }

    #[test]
    fn filters_cover_exactly_heartbeat_estimates_and_iq_of_each_node() {
        let filters = rig().feedback_filters();
        assert_eq!(filters.len(), 9);
        assert!(
            filters.contains(&(0x041, 0x7FF))
                && filters.contains(&(0x049, 0x7FF))
                && filters.contains(&(0x054, 0x7FF))
        );
    }

    #[test]
    fn clear_errors_and_arm_frames_follow_the_docs() {
        assert_eq!(rig().clear_errors(1), rx(0x038, &[0]));
        let [mode, state] = rig().arm_frames(2, ControlMode::Torque);
        assert_eq!(
            (mode, state),
            (
                rx(0x04B, &[1, 0, 0, 0, 1, 0, 0, 0]),
                rx(0x047, &[8, 0, 0, 0])
            )
        );
    }

    #[test]
    fn the_drive_side_decodes_what_the_host_side_encodes() {
        let host = rig();
        let cmd = |mode| JointCommand {
            position_rad: TAU,
            velocity_rad_s: TAU / 2.0,
            torque_nm: 0.25,
            mode,
        };
        assert_eq!(
            decode_host(&host.encode_command(1, &cmd(ControlMode::Torque))),
            Some((1, HostMsg::Torque(0.25)))
        );
        assert_eq!(
            decode_host(&host.encode_command(1, &cmd(ControlMode::Velocity))),
            Some((
                1,
                HostMsg::Velocity {
                    turns_per_s: 0.5,
                    torque_ff_nm: 0.25
                }
            ))
        );
        assert_eq!(
            decode_host(&host.encode_command(2, &cmd(ControlMode::Position))),
            Some((
                2,
                HostMsg::Position {
                    turns: 1.0,
                    velocity_ff_turns_per_s: 0.5,
                    torque_ff_nm: 0.25
                }
            ))
        );
        assert_eq!(
            decode_host(&host.encode_estop(2)),
            Some((2, HostMsg::Estop))
        );
        assert_eq!(
            decode_host(&host.set_axis_state(0, AxisState::ClosedLoopControl)),
            Some((0, HostMsg::SetAxisState(8)))
        );
        assert_eq!(
            decode_host(&host.set_controller_mode(0, ControlMode::Torque)),
            Some((
                0,
                HostMsg::SetControllerMode {
                    control_mode: 1,
                    input_mode: 1
                }
            ))
        );
        assert_eq!(
            decode_host(&host.clear_errors(0)),
            Some((0, HostMsg::ClearErrors))
        );
        assert_eq!(decode_host(&encode_heartbeat(0, 0, AxisState::Idle)), None);
    }

    #[test]
    fn drive_side_frames_decode_on_the_host_side() {
        let host = rig();
        assert_eq!(
            host.decode(&encode_heartbeat(1, ESTOP_REQUESTED, AxisState::Idle)),
            Some(Rx::Fault(1))
        );
        assert_eq!(
            host.decode(&encode_heartbeat(1, 0, AxisState::ClosedLoopControl)),
            Some(Rx::Health(1))
        );
        let Some(Rx::Feedback(2, fb)) = host.decode(&encode_estimates(2, 0.5, -1.0)) else {
            panic!()
        };
        assert!(
            (fb.position_rad - TAU / 2.0).abs() < 1e-6 && (fb.velocity_rad_s + TAU).abs() < 1e-6
        );
    }
}
