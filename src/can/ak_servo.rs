//! CubeMars AK-series servo-mode codec (extended 29-bit ids, manual sections 5.1 and 5.2), so the loop drives an AK actuator with its duty, current, speed and position commands and reads the status frame it uploads, and treats a nonzero error code as a sensor fault.
//!
//! Source: the CubeMars AK series manual, section 5.1 (modes and the extended id: bits [28:8] control mode, bits [7:0] source node id) and
//! section 5.2.1 (the uploaded status frame). Extended id = (mode << 8) | node. Payloads are big-endian.
//!
//! ```text
//! mode 0 duty      int32, duty * 100000        mode 3 speed     int32, electrical rpm
//! mode 1 current   int32, A * 1000             mode 4 position  int32, degrees * 10000
//! status (uploaded periodically, 1 to 500 Hz): position int16 (0.1 degree) | speed int16 (10 electrical rpm) | current int16 (0.01 A) | temperature int8 | error uint8
//! ```
//!
//! Assumptions the manual leaves open: it does not give the id of the uploaded status frame; the codec takes the id VESC-style servo firmware
//! uses for it, (0x29 << 8) | node, from third-party documentation. Speed is electrical rpm and current is amps, converted with the
//! configured pole pairs, gear ratio and torque constant, which the manual does not state. There is no servo-mode frame that disables the
//! drive, so the e-stop is a zero-current command, which leaves the drive powered. Duty is not a loop mode and is offered as `duty`.

use std::f64::consts::PI;

use super::generic::DriveMsg;
use std::time::Duration;

use super::bus_load::{AxisTraffic, Stream};
use super::cubemars::Model;
use super::detection::Detection;
use super::{
    ControlMode, DriveSide, Frame, JointCodec, JointCommand, JointFeedback, Rx, MAX_JOINTS,
};

const DUTY: u32 = 0;
const CURRENT: u32 = 1;
const RPM: u32 = 3;
const POSITION: u32 = 4;
/// Control mode field of the uploaded status frame (not stated in the manual; VESC-style value).
pub const STATUS: u32 = 0x29;

const DEG_PER_RAD: f64 = 180.0 / PI;

/// Highest rate the drive uploads its status frame at (manual section 5.2.1: 1 to 500 Hz).
pub const STATUS_HZ: f64 = 500.0;

impl Detection {
    /// The AK servo drive uploads one status frame, carrying the error code and the measurements, at `STATUS_HZ`; modelled as both of an ODrive's
    /// streams so the queuing and bound checks apply unchanged, with FAST_1KHZ tolerances.
    pub const AK_SERVO: Self = Self {
        estimate_period: Duration::from_millis(2),
        heartbeat_period: Duration::from_millis(2),
        ..Self::FAST_1KHZ
    };
}

/// Conversion between the servo protocol's electrical units and the joint's SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ServoScale {
    pub pole_pairs: f64,
    pub gear_ratio: f64,
    pub nm_per_amp: f64,
}

impl ServoScale {
    /// 21 pole pairs and 10:1 gearing, so a joint speed of 0.5 rad/s is about 1000 electrical rpm and clears the status frame's 10 rpm resolution. The torque constant stays at 1 N*m/A: set it before trusting torque.
    pub const AK70_10: Self = Self {
        pole_pairs: 21.0,
        gear_ratio: 10.0,
        nm_per_amp: 1.0,
    };
}

impl ServoScale {
    /// The scale of `model` with `pole_pairs` pole pairs: the reduction ratio comes from the model's name; the torque constant stays at 1 N*m/A until set.
    pub fn of(model: Model, pole_pairs: f64) -> Self {
        Self {
            pole_pairs,
            gear_ratio: model.gear_ratio(),
            nm_per_amp: 1.0,
        }
    }
}

impl Default for ServoScale {
    /// Unscaled: one pole pair, no gearing, 1 N*m per A. Set the real values before trusting velocity or torque.
    fn default() -> Self {
        Self {
            pole_pairs: 1.0,
            gear_ratio: 1.0,
            nm_per_amp: 1.0,
        }
    }
}

/// Joint `j` is the AK drive with node id `ids[j]`, in servo mode.
#[derive(Debug, Clone, Copy)]
pub struct AkServo<const N: usize> {
    ids: [u8; N],
    scales: [ServoScale; N],
}

fn be32(v: i32) -> [u8; 8] {
    let b = v.to_be_bytes();
    [b[0], b[1], b[2], b[3], 0, 0, 0, 0]
}

fn int(v: f64) -> i32 {
    v.round() as i32 // saturates, NaN is 0
}

impl<const N: usize> AkServo<N> {
    /// Rejects duplicate node ids.
    pub fn new(ids: [u8; N], scale: ServoScale) -> Result<Self, &'static str> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
            return Err("duplicate node id");
        }
        Ok(Self {
            ids,
            scales: [scale; N],
        })
    }

    /// Each joint's own scale instead of one scale for all.
    pub fn with_scales(mut self, scales: [ServoScale; N]) -> Self {
        self.scales = scales;
        self
    }

    /// One extended command frame per joint at the loop rate, and the extended status frame the drive uploads at `status_hz` (at most
    /// 500 Hz), the drive's only periodic frame.
    pub fn traffic(&self, loop_hz: f64, status_hz: f64) -> AxisTraffic {
        let stream = |len: u8, hz: f64| Stream {
            len,
            hz,
            extended: true,
        };
        AxisTraffic {
            command: stream(
                self.encode_command(0, &JointCommand::torque(0.0)).len,
                loop_hz,
            ),
            background: vec![stream(8, status_hz)],
        }
    }

    fn frame(&self, joint: usize, mode: u32, data: [u8; 8], len: u8) -> Frame {
        Frame {
            id: (mode << 8) | u32::from(self.ids[joint]),
            len,
            data,
            extended: true,
        }
    }

    /// Duty cycle command, duty in -1 to 1.
    pub fn duty(&self, joint: usize, duty: f64) -> Frame {
        self.frame(joint, DUTY, be32(int(duty * 100_000.0)), 4)
    }

    /// Current command, amps.
    pub fn current(&self, joint: usize, amps: f64) -> Frame {
        self.frame(joint, CURRENT, be32(int(amps * 1000.0)), 4)
    }

    /// Speed command, electrical rpm.
    pub fn rpm(&self, joint: usize, erpm: f64) -> Frame {
        self.frame(joint, RPM, be32(int(erpm)), 4)
    }

    /// Position command, degrees.
    pub fn position(&self, joint: usize, degrees: f64) -> Frame {
        self.frame(joint, POSITION, be32(int(degrees * 10_000.0)), 4)
    }

    /// Electrical rpm of the motor for a joint speed.
    fn erpm(&self, joint: usize, rad_s: f64) -> f64 {
        rad_s * 60.0 / (2.0 * PI) * self.scales[joint].pole_pairs * self.scales[joint].gear_ratio
    }

    fn rad_s(&self, joint: usize, erpm: f64) -> f64 {
        erpm * 2.0 * PI / 60.0 / (self.scales[joint].pole_pairs * self.scales[joint].gear_ratio)
    }
}

impl<const N: usize> JointCodec for AkServo<N> {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        match c.mode {
            ControlMode::Torque => self.current(joint, c.torque_nm / self.scales[joint].nm_per_amp),
            ControlMode::Velocity => self.rpm(joint, self.erpm(joint, c.velocity_rad_s)),
            ControlMode::Position => self.position(joint, c.position_rad * DEG_PER_RAD),
        }
    }

    /// A zero-current command: the drive stops producing torque.
    fn encode_estop(&self, joint: usize) -> Frame {
        self.current(joint, 0.0)
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        if !f.extended || f.len != 8 || f.id >> 8 != STATUS {
            return None;
        }
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id & 0xFF)?;
        let d = &f.data;
        if d[7] != 0 {
            return Some(Rx::Fault(joint));
        }
        let i16_at = |at: usize| f64::from(i16::from_be_bytes([d[at], d[at + 1]]));
        Some(Rx::Feedback(
            joint,
            JointFeedback {
                position_rad: i16_at(0) * 0.1 / DEG_PER_RAD,
                velocity_rad_s: self.rad_s(joint, i16_at(2) * 10.0),
                torque_nm: i16_at(4) * 0.01 * self.scales[joint].nm_per_amp,
            },
        ))
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        self.ids
            .iter()
            .map(|&i| ((STATUS << 8) | u32::from(i) | 0x8000_0000, 0x9FFF_FFFF))
            .collect()
    }
}

impl<const N: usize> DriveSide for AkServo<N> {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        if !f.extended || f.len < 4 {
            return None;
        }
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id & 0xFF)?;
        let v = f64::from(i32::from_be_bytes([
            f.data[0], f.data[1], f.data[2], f.data[3],
        ]));
        let command = |mode, c| Some(DriveMsg::Command(joint, JointCommand { mode, ..c }));
        match f.id >> 8 {
            CURRENT => command(
                ControlMode::Torque,
                JointCommand::torque(v / 1000.0 * self.scales[joint].nm_per_amp),
            ),
            RPM => command(
                ControlMode::Velocity,
                JointCommand {
                    velocity_rad_s: self.rad_s(joint, v),
                    ..JointCommand::default()
                },
            ),
            POSITION => command(
                ControlMode::Position,
                JointCommand {
                    position_rad: v / 10_000.0 / DEG_PER_RAD,
                    ..JointCommand::default()
                },
            ),
            _ => None,
        }
    }

    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        let put = |v: f64| (int(v) as i16).to_be_bytes();
        let p = put(fb.position_rad * DEG_PER_RAD * 10.0);
        let s = put(self.erpm(joint, fb.velocity_rad_s) / 10.0);
        let c = put(fb.torque_nm / self.scales[joint].nm_per_amp * 100.0);
        self.frame(
            joint,
            STATUS,
            [p[0], p[1], s[0], s[1], c[0], c[1], 25, 0],
            8,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rig() -> AkServo<2> {
        AkServo::new([1, 2], ServoScale::default()).unwrap()
    }

    fn bytes(f: &Frame) -> (u32, bool, u8, [u8; 4]) {
        (
            f.id,
            f.extended,
            f.len,
            [f.data[0], f.data[1], f.data[2], f.data[3]],
        )
    }

    #[test]
    fn a_models_scale_takes_its_gear_ratio_from_the_name_and_its_pole_pairs_from_the_spec() {
        use super::super::cubemars::Model;
        let ak60 = ServoScale::of(Model::Ak60_6, 14.0);
        assert_eq!((ak60.pole_pairs, ak60.gear_ratio), (14.0, 6.0));
        assert_eq!(Model::Ak70_10.pole_pairs(), Some(21.0));
        assert_eq!(Model::Ak60_6.pole_pairs(), None);
        let pairs = Model::Ak70_10.pole_pairs().unwrap();
        assert_eq!(
            ServoScale::of(Model::Ak70_10, pairs).gear_ratio,
            ServoScale::AK70_10.gear_ratio
        );
        assert_eq!(
            ServoScale::of(Model::Ak70_10, pairs).pole_pairs,
            ServoScale::AK70_10.pole_pairs
        );
        // Joint 1 is geared 6:1 and joint 0 10:1: one joint speed is a different motor speed on each.
        let servo = AkServo::new([1, 2], ServoScale::AK70_10)
            .unwrap()
            .with_scales([ServoScale::AK70_10, ServoScale::of(Model::Ak60_6, 21.0)]);
        let erpm = |joint| {
            let d = servo
                .encode_command(
                    joint,
                    &JointCommand {
                        mode: ControlMode::Velocity,
                        velocity_rad_s: 1.0,
                        ..JointCommand::default()
                    },
                )
                .data;
            i32::from_be_bytes([d[0], d[1], d[2], d[3]])
        };
        assert!(
            erpm(0) > erpm(1)
                && (f64::from(erpm(0)) / f64::from(erpm(1)) - 10.0 / 6.0).abs() < 0.01
        );
    }

    #[test]
    fn commands_carry_the_manuals_payloads_on_extended_ids() {
        let ak = rig();
        // Manual section 5.1: payloads as in the examples (0.20 duty, 5 A, -5 A, 1000 ERPM, 180 degrees), id = mode << 8 | node.
        assert_eq!(
            bytes(&ak.duty(0, 0.2)),
            (0x001, true, 4, [0x00, 0x00, 0x4E, 0x20])
        );
        assert_eq!(
            bytes(&ak.duty(0, -0.2)),
            (0x001, true, 4, [0xFF, 0xFF, 0xB1, 0xE0])
        );
        assert_eq!(
            bytes(&ak.current(0, 5.0)),
            (0x101, true, 4, [0x00, 0x00, 0x13, 0x88])
        );
        assert_eq!(
            bytes(&ak.current(1, -5.0)),
            (0x102, true, 4, [0xFF, 0xFF, 0xEC, 0x78])
        );
        assert_eq!(
            bytes(&ak.rpm(0, 1000.0)),
            (0x301, true, 4, [0x00, 0x00, 0x03, 0xE8])
        );
        assert_eq!(
            bytes(&ak.rpm(0, -1000.0)),
            (0x301, true, 4, [0xFF, 0xFF, 0xFC, 0x18])
        );
        assert_eq!(
            bytes(&ak.position(0, 180.0)),
            (0x401, true, 4, [0x00, 0x1B, 0x77, 0x40])
        );
        assert_eq!(
            bytes(&ak.position(0, 90.0)),
            (0x401, true, 4, [0x00, 0x0D, 0xBB, 0xA0])
        );
    }

    #[test]
    fn loop_modes_map_to_current_speed_and_position_commands() {
        let ak = rig();
        let id = |c: JointCommand| ak.encode_command(1, &c).id;
        assert_eq!(id(JointCommand::torque(1.0)), 0x102);
        assert_eq!(
            id(JointCommand {
                mode: ControlMode::Velocity,
                ..JointCommand::default()
            }),
            0x302
        );
        assert_eq!(
            id(JointCommand {
                mode: ControlMode::Position,
                ..JointCommand::default()
            }),
            0x402
        );
        assert_eq!(ak.encode_estop(0), ak.current(0, 0.0));
    }

    #[test]
    fn the_status_frame_decodes_with_the_manuals_scaling() {
        let ak = rig();
        // Section 5.2.1: position 0.1 degree, speed 10 ERPM, current 0.01 A per count.
        let status = |id: u32, data: [u8; 8], extended: bool| Frame {
            id,
            len: 8,
            data,
            extended,
        };
        let f = status(0x2901, [0x01, 0xC2, 0x00, 0x32, 0x01, 0xF4, 25, 0], true); // 45.0 deg, 500 ERPM, 5.00 A
        let Some(Rx::Feedback(0, fb)) = ak.decode(&f) else {
            panic!("no feedback")
        };
        assert!((fb.position_rad - 45.0 / DEG_PER_RAD).abs() < 1e-12);
        assert!((fb.velocity_rad_s - 500.0 * 2.0 * PI / 60.0).abs() < 1e-9);
        assert!((fb.torque_nm - 5.0).abs() < 1e-12);
        let neg = status(0x2902, [0xFE, 0x3E, 0xFF, 0xCE, 0xFE, 0x0C, 25, 0], true); // -45.0 deg, -500 ERPM, -5 A
        let Some(Rx::Feedback(1, fb)) = ak.decode(&neg) else {
            panic!("no feedback")
        };
        assert!((fb.position_rad + 45.0 / DEG_PER_RAD).abs() < 1e-12);
        assert!((fb.torque_nm + 5.0).abs() < 1e-12);
        assert_eq!(
            ak.decode(&status(0x2901, [0, 0, 0, 0, 0, 0, 25, 3], true)),
            Some(Rx::Fault(0))
        );
        assert_eq!(ak.decode(&status(0x2901, [0; 8], false)), None); // standard frame
        assert_eq!(ak.decode(&status(0x2903, [0; 8], true)), None); // other node
        assert_eq!(ak.decode(&status(0x0101, [0; 8], true)), None); // a command, not status
    }

    #[test]
    fn a_simulated_drive_round_trips_status_and_commands() {
        let ak = rig();
        let fb = JointFeedback {
            position_rad: 0.3,
            velocity_rad_s: 2.0,
            torque_nm: 1.5,
        };
        let Some(Rx::Feedback(1, got)) = ak.decode(&ak.encode_feedback(1, &fb)) else {
            panic!("no feedback")
        };
        assert!((got.position_rad - fb.position_rad).abs() < 0.002);
        assert!((got.velocity_rad_s - fb.velocity_rad_s).abs() < 1.05);
        assert!((got.torque_nm - fb.torque_nm).abs() < 0.006);
        let c = JointCommand {
            position_rad: 0.3,
            mode: ControlMode::Position,
            ..JointCommand::default()
        };
        let Some(DriveMsg::Command(1, got)) = ak.decode_host(&ak.encode_command(1, &c)) else {
            panic!("not a command")
        };
        assert!((got.position_rad - 0.3).abs() < 1e-4);
        // The e-stop is a zero-current command, which the drive side reads as a zero-torque command.
        assert!(
            matches!(ak.decode_host(&ak.encode_estop(1)), Some(DriveMsg::Command(1, c)) if c.torque_nm == 0.0)
        );
    }

    #[test]
    fn node_ids_are_validated_and_filters_ask_for_extended_status_frames() {
        assert!(AkServo::new([1, 1], ServoScale::default()).is_err());
        assert_eq!(
            rig().feedback_filters(),
            vec![(0x8000_2901, 0x9FFF_FFFF), (0x8000_2902, 0x9FFF_FFFF)]
        );
    }
}
