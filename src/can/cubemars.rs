//! CubeMars AK-series (AK70-10 and kin) MIT-mode codec, so the loop drives an AK actuator in torque, velocity or position mode through the drive's own impedance law and treats a nonzero error flag as a sensor fault.
//!
//! Source: the CubeMars AK series manual, section 5.3 "MIT Mode Communication Protocol" (classic CAN, 1 Mbit/s, standard
//! frames of 8 bytes). The drive applies `torque = kp * (p_des - p) + kd * (v_des - v) + t_ff`, so the modes map as: torque
//! sends `kp = kd = 0`; velocity sends `kd = velocity_kd, kp = 0`; position sends the position gains.
//!
//! ```text
//! command  id = driver id   data = p(16) | v(12) | kp(12) | kd(12) | t(12), big-endian bit packing
//! reply    id = driver id   data = driver id | p(16) | v(12) | torque(12) | temperature (+40 C) | error flag
//! special  FF FF FF FF FF FF FF  FC enter control mode | FD exit | FE set the current position as zero
//! ```
//!
//! Assumptions the manual leaves open: the reply's 12-bit "current" is scaled over the torque range, and any nonzero error flag
//! is a fault (the manual names no flag values for MIT mode). Servo mode needs extended ids, which [`Frame`] does not carry.
//! The drive answers on the id the host commands it on, so a sensor socket on the same host also hears the host's own commands (SocketCAN loops
//! them back); a command is misread as feedback only if its position high byte equals the driver id, which is why [`Ak`] checks `data[0]`, and why ids near 64 (position 0 rad) deserve a bench check.
//! The saturated command `p, v, kp, kd = max` with torque low byte FC..FE is byte-identical to a special frame; keep gains below their maxima.

use super::bus_load::{AxisTraffic, Stream};
use super::generic::DriveMsg;
use super::{
    ControlMode, DriveSide, Frame, JointCodec, JointCommand, JointFeedback, Rx, MAX_JOINTS,
};

pub const KP_MAX: f64 = 500.0;
pub const KD_MAX: f64 = 5.0;

const SPECIAL: [u8; 7] = [0xFF; 7];
const ENTER: u8 = 0xFC;
const EXIT: u8 = 0xFD;
const ZERO: u8 = 0xFE;
/// Temperature byte of a simulated drive: 25 C with the manual's +40 offset.
const SIM_TEMPERATURE: u8 = 65;

/// Symmetric per-model ranges the 16/12-bit fields are scaled over.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Range {
    pub position_rad: f64,
    pub speed_rad_s: f64,
    pub torque_nm: f64,
}

impl Range {
    /// The AK70-10 column of the manual's parameter table.
    pub const AK70_10: Self = Model::Ak70_10.range();
}

/// The AK models of the CubeMars driver manual's MIT-mode parameter table (v1.0.17, section 5.3), each with its own ranges.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Model {
    Ak10_9,
    Ak60_6,
    Ak70_10,
    Ak80_6,
    Ak80_9,
    Ak80_64,
    Ak80_8,
    Ak45_36,
    Ak45_10,
    Ak40_10,
}

impl Model {
    pub const ALL: [Self; 10] = [
        Self::Ak10_9,
        Self::Ak60_6,
        Self::Ak70_10,
        Self::Ak80_6,
        Self::Ak80_9,
        Self::Ak80_64,
        Self::Ak80_8,
        Self::Ak45_36,
        Self::Ak45_10,
        Self::Ak40_10,
    ];

    /// The model for a name such as `AK70-10` (any case).
    pub fn parse(name: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|m| m.name().eq_ignore_ascii_case(name))
    }

    pub const fn name(self) -> &'static str {
        match self {
            Self::Ak10_9 => "AK10-9",
            Self::Ak60_6 => "AK60-6",
            Self::Ak70_10 => "AK70-10",
            Self::Ak80_6 => "AK80-6",
            Self::Ak80_9 => "AK80-9",
            Self::Ak80_64 => "AK80-64",
            Self::Ak80_8 => "AK80-8",
            Self::Ak45_36 => "AK45-36",
            Self::Ak45_10 => "AK45-10",
            Self::Ak40_10 => "AK40-10",
        }
    }

    /// The manual's table column: position is +-12.5 rad for every model; speed and torque are per model. The manual's own sample code carries different constants for one model (+-30 rad/s, +-18 N m); the table is used.
    pub const fn range(self) -> Range {
        let (speed_rad_s, torque_nm) = match self {
            Self::Ak10_9 => (50.0, 65.0),
            Self::Ak60_6 => (45.0, 15.0),
            Self::Ak70_10 => (50.0, 25.0),
            Self::Ak80_6 => (76.0, 12.0),
            Self::Ak80_9 => (50.0, 18.0),
            Self::Ak80_64 => (8.0, 144.0),
            Self::Ak80_8 => (37.5, 32.0),
            Self::Ak45_36 => (6.0, 34.0),
            Self::Ak45_10 => (20.0, 8.0),
            Self::Ak40_10 => (45.5, 5.0),
        };
        Range {
            position_rad: 12.5,
            speed_rad_s,
            torque_nm,
        }
    }

    /// Pole pairs from the vendor's published specifications, where this build has seen them (21 on the AK10-9, AK70-10 and AK80-9); other models need them given.
    pub const fn pole_pairs(self) -> Option<f64> {
        match self {
            Self::Ak10_9 | Self::Ak70_10 | Self::Ak80_9 => Some(21.0),
            _ => None,
        }
    }

    /// The reduction ratio in the model's name (AK70-10 is 10:1).
    pub const fn gear_ratio(self) -> f64 {
        match self {
            Self::Ak10_9 | Self::Ak80_9 => 9.0,
            Self::Ak60_6 | Self::Ak80_6 => 6.0,
            Self::Ak70_10 | Self::Ak45_10 | Self::Ak40_10 => 10.0,
            Self::Ak80_64 => 64.0,
            Self::Ak80_8 => 8.0,
            Self::Ak45_36 => 36.0,
        }
    }
}

/// Impedance gains used by the velocity and position modes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gains {
    pub position_kp: f64,
    pub position_kd: f64,
    pub velocity_kd: f64,
}

impl Default for Gains {
    fn default() -> Self {
        Self {
            position_kp: 10.0,
            position_kd: 0.5,
            velocity_kd: 0.5,
        }
    }
}

/// The manual's `float_to_uint`: clamp, then scale by `2^bits / span` and truncate (the top code saturates).
fn to_uint(x: f64, min: f64, max: f64, bits: u32) -> u32 {
    let scaled = (x.clamp(min, max) - min) * f64::from(1u32 << bits) / (max - min);
    (scaled as u32).min((1 << bits) - 1) // NaN becomes 0
}

/// The manual's `uint_to_float`: scale by `span / (2^bits - 1)`.
fn to_float(x: u32, min: f64, max: f64, bits: u32) -> f64 {
    f64::from(x) * (max - min) / f64::from((1u32 << bits) - 1) + min
}

/// Joint `j` is the AK drive with driver id `ids[j]`.
#[derive(Debug, Clone, Copy)]
pub struct Ak<const N: usize> {
    ids: [u8; N],
    ranges: [Range; N],
    gains: Gains,
}

impl<const N: usize> Ak<N> {
    /// Rejects duplicate driver ids.
    pub fn new(ids: [u8; N], range: Range, gains: Gains) -> Result<Self, &'static str> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
            return Err("duplicate driver id");
        }
        Ok(Self {
            ids,
            ranges: [range; N],
            gains,
        })
    }

    /// Each joint's own model range instead of one range for all.
    pub fn with_ranges(mut self, ranges: [Range; N]) -> Self {
        self.ranges = ranges;
        self
    }

    fn special(&self, joint: usize, code: u8) -> Frame {
        let mut data = [0xFF; 8];
        data[7] = code;
        Frame {
            id: u32::from(self.ids[joint]),
            len: 8,
            data,
            extended: false,
        }
    }

    /// Set the current position as the zero position.
    pub fn zero(&self, joint: usize) -> Frame {
        self.special(joint, ZERO)
    }

    /// What each axis puts on the bus at `loop_hz`: one command and one reply per cycle.
    pub fn traffic(&self, loop_hz: f64) -> AxisTraffic {
        let stream = Stream {
            len: 8,
            hz: loop_hz,
            extended: false,
        };
        AxisTraffic {
            command: stream,
            background: vec![stream],
        }
    }

    fn pack(&self, joint: usize, p: f64, v: f64, kp: f64, kd: f64, t: f64) -> [u8; 8] {
        let r = &self.ranges[joint];
        let p = to_uint(p, -r.position_rad, r.position_rad, 16);
        let v = to_uint(v, -r.speed_rad_s, r.speed_rad_s, 12);
        let kp = to_uint(kp, 0.0, KP_MAX, 12);
        let kd = to_uint(kd, 0.0, KD_MAX, 12);
        let t = to_uint(t, -r.torque_nm, r.torque_nm, 12);
        [
            (p >> 8) as u8,
            p as u8,
            (v >> 4) as u8,
            (((v & 0xF) << 4) | (kp >> 8)) as u8,
            kp as u8,
            (kd >> 4) as u8,
            (((kd & 0xF) << 4) | (t >> 8)) as u8,
            t as u8,
        ]
    }
}

impl<const N: usize> JointCodec for Ak<N> {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        let g = &self.gains;
        let data = match c.mode {
            ControlMode::Torque => self.pack(joint, 0.0, 0.0, 0.0, 0.0, c.torque_nm),
            ControlMode::Velocity => self.pack(
                joint,
                0.0,
                c.velocity_rad_s,
                0.0,
                g.velocity_kd,
                c.torque_nm,
            ),
            ControlMode::Position => self.pack(
                joint,
                c.position_rad,
                c.velocity_rad_s,
                g.position_kp,
                g.position_kd,
                c.torque_nm,
            ),
        };
        Frame {
            id: u32::from(self.ids[joint]),
            len: 8,
            data,
            extended: false,
        }
    }

    /// Exit Motor Control Mode: the drive stops applying torque until it is entered again.
    fn encode_estop(&self, joint: usize) -> Frame {
        self.special(joint, EXIT)
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        let d = &f.data;
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id)?;
        if f.extended || f.len != 8 || d[0] != self.ids[joint] {
            return None;
        }
        if d[7] != 0 {
            return Some(Rx::Fault(joint));
        }
        let r = &self.ranges[joint];
        let (p, v, t) = (
            (u32::from(d[1]) << 8) | u32::from(d[2]),
            (u32::from(d[3]) << 4) | (u32::from(d[4]) >> 4),
            (u32::from(d[4] & 0xF) << 8) | u32::from(d[5]),
        );
        Some(Rx::Feedback(
            joint,
            JointFeedback {
                position_rad: to_float(p, -r.position_rad, r.position_rad, 16),
                velocity_rad_s: to_float(v, -r.speed_rad_s, r.speed_rad_s, 12),
                torque_nm: to_float(t, -r.torque_nm, r.torque_nm, 12),
            },
        ))
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        self.ids.iter().map(|&i| (u32::from(i), 0x7FF)).collect()
    }

    /// Enter Motor Control Mode, which the manual requires before any command.
    fn arm(&self, joint: usize, _mode: ControlMode) -> Vec<Frame> {
        vec![self.special(joint, ENTER)]
    }
}

impl<const N: usize> DriveSide for Ak<N> {
    /// A command is read back as a mode: position gains mean position, only kd means velocity, neither means torque.
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        let joint = self.ids.iter().position(|&i| u32::from(i) == f.id)?;
        let d = &f.data;
        if f.len != 8 {
            return None;
        }
        if d[..7] == SPECIAL {
            return (d[7] == EXIT).then_some(DriveMsg::Estop(joint));
        }
        let r = &self.ranges[joint];
        let (p, v) = (
            (u32::from(d[0]) << 8) | u32::from(d[1]),
            (u32::from(d[2]) << 4) | (u32::from(d[3]) >> 4),
        );
        let (kp, kd) = (
            (u32::from(d[3] & 0xF) << 8) | u32::from(d[4]),
            (u32::from(d[5]) << 4) | (u32::from(d[6]) >> 4),
        );
        let t = (u32::from(d[6] & 0xF) << 8) | u32::from(d[7]);
        Some(DriveMsg::Command(
            joint,
            JointCommand {
                position_rad: to_float(p, -r.position_rad, r.position_rad, 16),
                velocity_rad_s: to_float(v, -r.speed_rad_s, r.speed_rad_s, 12),
                torque_nm: to_float(t, -r.torque_nm, r.torque_nm, 12),
                mode: match (kp, kd) {
                    (1.., _) => ControlMode::Position,
                    (0, 1..) => ControlMode::Velocity,
                    _ => ControlMode::Torque,
                },
            },
        ))
    }

    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        let r = &self.ranges[joint];
        let p = to_uint(fb.position_rad, -r.position_rad, r.position_rad, 16);
        let v = to_uint(fb.velocity_rad_s, -r.speed_rad_s, r.speed_rad_s, 12);
        let t = to_uint(fb.torque_nm, -r.torque_nm, r.torque_nm, 12);
        let id = self.ids[joint];
        Frame {
            id: u32::from(id),
            len: 8,
            data: [
                id,
                (p >> 8) as u8,
                p as u8,
                (v >> 4) as u8,
                (((v & 0xF) << 4) | (t >> 8)) as u8,
                t as u8,
                SIM_TEMPERATURE,
                0,
            ],
            extended: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn rig() -> Ak<2> {
        Ak::new([1, 2], Range::AK70_10, Gains::default()).unwrap()
    }

    fn feedback(joint: usize, f: &Frame) -> JointFeedback {
        match rig().decode(f) {
            Some(Rx::Feedback(j, fb)) if j == joint => fb,
            other => panic!("not feedback of joint {joint}: {other:?}"),
        }
    }

    #[test]
    fn special_frames_match_the_manual_section_5_3() {
        let (enter, exit, zero) = (
            rig().arm(1, ControlMode::Torque)[0],
            rig().encode_estop(1),
            rig().zero(1),
        );
        let tail = |f: &Frame| (f.id, f.len, f.data[..7] == [0xFF; 7], f.data[7]);
        assert_eq!(tail(&enter), (2, 8, true, 0xFC));
        assert_eq!(tail(&exit), (2, 8, true, 0xFD));
        assert_eq!(tail(&zero), (2, 8, true, 0xFE));
    }

    #[test]
    fn a_zero_command_packs_to_the_midpoints_of_the_manuals_pack_cmd() {
        // pack_cmd(0, 0, 0, 0, 0) on the AK70-10 ranges: p = 0x8000, v = 0x800, kp = kd = 0, t = 0x800.
        let f = rig().encode_command(0, &JointCommand::torque(0.0));
        assert_eq!((f.id, f.len), (1, 8));
        assert_eq!(f.data, [0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00]);
    }

    #[test]
    fn a_saturated_command_packs_to_the_top_codes() {
        let c = JointCommand {
            position_rad: 99.0,
            velocity_rad_s: 99.0,
            torque_nm: 99.0,
            mode: ControlMode::Position,
        };
        let ak = Ak::new(
            [1],
            Range::AK70_10,
            Gains {
                position_kp: 600.0,
                position_kd: 9.0,
                velocity_kd: 0.0,
            },
        )
        .unwrap();
        assert_eq!(ak.encode_command(0, &c).data, [0xFF; 8]);
    }

    #[test]
    fn modes_map_to_gains() {
        let ak = rig();
        let at = |mode| match ak.decode_host(&ak.encode_command(
            1,
            &JointCommand {
                velocity_rad_s: 1.0,
                mode,
                ..JointCommand::torque(2.0)
            },
        )) {
            Some(DriveMsg::Command(1, c)) => c,
            other => panic!("{other:?}"),
        };
        assert_eq!(at(ControlMode::Torque).mode, ControlMode::Torque);
        assert_eq!(at(ControlMode::Velocity).mode, ControlMode::Velocity);
        assert_eq!(at(ControlMode::Position).mode, ControlMode::Position);
    }

    #[test]
    fn a_reply_unpacks_like_the_manuals_unpack_reply() {
        // id 1, p_int 0x8000, v_int 0x800, i_int 0x800, temperature byte 65, no error.
        let f = Frame {
            id: 1,
            len: 8,
            data: [1, 0x80, 0x00, 0x80, 0x08, 0x00, 65, 0],
            extended: false,
        };
        let fb = feedback(0, &f);
        assert!((fb.position_rad - 12.5 / 65535.0).abs() < 1e-12); // 0x8000 * 25 / 65535 - 12.5
        assert!((fb.velocity_rad_s - 50.0 / 4095.0).abs() < 1e-12);
        assert!((fb.torque_nm - 25.0 / 4095.0).abs() < 1e-12);
        let top = Frame {
            data: [1, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 65, 0],
            ..f
        };
        assert_eq!(
            feedback(0, &top),
            JointFeedback {
                position_rad: 12.5,
                velocity_rad_s: 50.0,
                torque_nm: 25.0
            }
        );
    }

    #[test]
    fn an_error_flag_is_a_fault_and_other_frames_are_ignored() {
        let ak = rig();
        let ok = Frame {
            id: 2,
            len: 8,
            data: [2, 0x80, 0, 0x80, 0x08, 0, 65, 0],
            extended: false,
        };
        assert!(matches!(ak.decode(&ok), Some(Rx::Feedback(1, _))));
        assert_eq!(
            ak.decode(&Frame {
                data: [2, 0x80, 0, 0x80, 0x08, 0, 65, 1],
                ..ok
            }),
            Some(Rx::Fault(1))
        );
        assert_eq!(ak.decode(&Frame { id: 3, ..ok }), None); // not our driver
        assert_eq!(
            ak.decode(&Frame {
                data: [1, 0x80, 0, 0x80, 0x08, 0, 65, 0],
                ..ok
            }),
            None
        ); // id and data[0] disagree
        assert_eq!(ak.decode(&Frame { len: 7, ..ok }), None);
        assert_eq!(ak.feedback_filters(), vec![(1, 0x7FF), (2, 0x7FF)]);
    }

    #[test]
    fn every_model_has_the_ranges_of_the_manuals_table() {
        // Speed (rad/s) and torque (N m) of each column of the table in section 5.3; position is 12.5 rad for all.
        let table = [
            ("AK10-9", 50.0, 65.0),
            ("AK60-6", 45.0, 15.0),
            ("AK70-10", 50.0, 25.0),
            ("AK80-6", 76.0, 12.0),
            ("AK80-9", 50.0, 18.0),
            ("AK80-64", 8.0, 144.0),
            ("AK80-8", 37.5, 32.0),
            ("AK45-36", 6.0, 34.0),
            ("AK45-10", 20.0, 8.0),
            ("AK40-10", 45.5, 5.0),
        ];
        assert_eq!(Model::ALL.len(), table.len());
        for (name, speed_rad_s, torque_nm) in table {
            let model = Model::parse(name).expect(name);
            assert_eq!(model.name(), name);
            assert_eq!(Model::parse(&name.to_lowercase()), Some(model));
            assert_eq!(
                model.range(),
                Range {
                    position_rad: 12.5,
                    speed_rad_s,
                    torque_nm
                }
            );
        }
        assert_eq!(Model::parse("AK99-9"), None);
        assert_eq!(Range::AK70_10, Model::Ak70_10.range());
    }

    #[test]
    fn each_joint_is_scaled_by_its_own_models_range() {
        // Joint 0 an AK80-64 (+-8 rad/s, +-144 N m), joint 1 an AK40-10 (+-45.5 rad/s, +-5 N m): the same command saturates differently.
        let ak = Ak::new([1, 2], Range::AK70_10, Gains::default())
            .unwrap()
            .with_ranges([Model::Ak80_64.range(), Model::Ak40_10.range()]);
        let c = JointCommand {
            velocity_rad_s: 40.0,
            torque_nm: 100.0,
            mode: ControlMode::Torque,
            ..JointCommand::default()
        };
        let seen = |joint, c: &JointCommand| match ak.decode_host(&ak.encode_command(joint, c)) {
            Some(DriveMsg::Command(j, got)) if j == joint => got,
            other => panic!("not a command of joint {joint}: {other:?}"),
        };
        let (big, small) = (seen(0, &c), seen(1, &c));
        assert!(
            (big.torque_nm - 100.0).abs() < 144.0 / 2048.0 * 2.0,
            "{}",
            big.torque_nm
        );
        assert!(
            (small.torque_nm - 5.0).abs() < 5.0 / 2048.0 * 2.0,
            "{}",
            small.torque_nm
        );
        let c = JointCommand {
            mode: ControlMode::Velocity,
            ..c
        };
        let (big, small) = (seen(0, &c), seen(1, &c));
        assert!(
            (big.velocity_rad_s - 8.0).abs() < 8.0 / 2048.0 * 2.0,
            "{}",
            big.velocity_rad_s
        );
        assert!(
            (small.velocity_rad_s - 40.0).abs() < 45.5 / 2048.0 * 2.0,
            "{}",
            small.velocity_rad_s
        );
    }

    #[test]
    fn driver_ids_are_validated() {
        assert!(Ak::new([1, 1], Range::AK70_10, Gains::default()).is_err());
    }

    proptest! {
        #[test]
        fn command_round_trips_within_two_quantisation_steps(p in -12.5..12.5f64, v in -50.0..50.0f64, t in -25.0..25.0f64, joint in 0usize..2) {
            let ak = rig();
            let cmd = JointCommand { position_rad: p, velocity_rad_s: v, torque_nm: t, mode: ControlMode::Position };
            let Some(DriveMsg::Command(j, got)) = ak.decode_host(&ak.encode_command(joint, &cmd)) else { panic!("not a command") };
            prop_assert_eq!(j, joint);
            prop_assert!((got.position_rad - p).abs() <= 2.0 * 25.0 / 65535.0);
            prop_assert!((got.velocity_rad_s - v).abs() <= 2.0 * 100.0 / 4095.0);
            prop_assert!((got.torque_nm - t).abs() <= 2.0 * 50.0 / 4095.0);
        }

        #[test]
        fn feedback_round_trips_within_two_quantisation_steps(p in -12.5..12.5f64, v in -50.0..50.0f64, t in -25.0..25.0f64, joint in 0usize..2) {
            let ak = rig();
            let got = feedback(joint, &ak.encode_feedback(joint, &JointFeedback { position_rad: p, velocity_rad_s: v, torque_nm: t }));
            prop_assert!((got.position_rad - p).abs() <= 2.0 * 25.0 / 65535.0);
            prop_assert!((got.velocity_rad_s - v).abs() <= 2.0 * 100.0 / 4095.0);
            prop_assert!((got.torque_nm - t).abs() <= 2.0 * 50.0 / 4095.0);
        }
    }
}
