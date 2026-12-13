//! MyActuator RMD-X (RMD-X8 V3) CAN codec, so the loop drives an RMD-X actuator with its torque (0xA1), speed (0xA2) and position (0xA4) commands, reads the status every command is answered with, and cuts torque with the shutdown command (0x80).
//!
//! Source: the MyActuator "RMD-X Motor Motion Protocol" V3.91, section 1.1 (CAN, 1 Mbit/s, standard 8-byte frames) and
//! sections 2.15 and 2.17 to 2.21. Host to drive id is `0x140 + id`, the reply `0x240 + id` (id 1 to 32).
//!
//! ```text
//! 0xA1 torque    data = A1 00 00 00 iq(i16, 0.01 A)
//! 0xA2 speed     data = A2 00 00 00 speed(i32, 0.01 dps)
//! 0xA4 position  data = A4 00 max_speed(u16, 1 dps) angle(i32, 0.01 deg)
//! 0x80 shutdown  data = 80 00 00 00 00 00 00 00      (the drive echoes it)
//! reply (to A1, A2, A4, 9C)  data = cmd | temperature(i8, C) | iq(i16, 0.01 A) | speed(i16, dps) | angle(i16, deg)
//! ```
//!
//! Limits of the protocol: the reply angle has 1 degree resolution, the torque command is a current (torque is scaled by the
//! configured N*m per A, which is a datasheet value and not in the protocol), the speed and torque commands carry no
//! feed-forward, the position command's speed limit is fixed at construction, and replies carry no fault flags, so
//! health comes from the sensor's feedback timeout alone.

use std::f64::consts::PI;

use super::bus_load::{AxisTraffic, Stream};
use super::generic::DriveMsg;
use super::{
    ControlMode, DriveSide, Frame, JointCodec, JointCommand, JointFeedback, Rx, MAX_JOINTS,
};

const COMMAND_BASE: u32 = 0x140;
const REPLY_BASE: u32 = 0x240;
const CMD_STATUS_2: u8 = 0x9C;
const CMD_SHUTDOWN: u8 = 0x80;
/// Communication interruption protection time setting (protocol V4.3 section 2.31): data[4..8] is the time in ms, little-endian; 0 disables it; the drive replies with the same frame.
const CMD_WATCHDOG: u8 = 0xB3;
const CMD_TORQUE: u8 = 0xA1;
const CMD_SPEED: u8 = 0xA2;
const CMD_POSITION: u8 = 0xA4;
const CMD_POSITION_SINGLE_TURN: u8 = 0xA6;
const CMD_POSITION_INCREMENTAL: u8 = 0xA8;
const MAX_ID: u8 = 32;
const SIM_TEMPERATURE: u8 = 25;

/// RMD-X8 torque constant at the output shaft, N*m per A (product datasheet, not the protocol document).
pub const RMD_X8_NM_PER_A: f64 = 2.6;

const DEG_PER_RAD: f64 = 180.0 / PI;

/// Joint `j` is the RMD-X actuator with id `ids[j]`.
#[derive(Debug, Clone, Copy)]
pub struct Rmd<const N: usize> {
    ids: [u8; N],
    nm_per_amp: f64,
    position_speed_limit_dps: u16,
}

fn frame(id: u32, cmd: u8, low: [u8; 2], high: [u8; 4]) -> Frame {
    Frame {
        id,
        len: 8,
        data: [cmd, 0, low[0], low[1], high[0], high[1], high[2], high[3]],
        extended: false,
    }
}

impl<const N: usize> Rmd<N> {
    /// Rejects ids outside 1 to 32 and duplicates; `position_speed_limit_dps` is the 0xA4 speed limit (0 = unlimited tracking).
    pub fn new(
        ids: [u8; N],
        nm_per_amp: f64,
        position_speed_limit_dps: u16,
    ) -> Result<Self, &'static str> {
        const { assert!(N > 0 && N <= MAX_JOINTS) };
        if ids.iter().any(|&i| i == 0 || i > MAX_ID) {
            return Err("ids must be 1 to 32");
        }
        if ids.iter().enumerate().any(|(i, id)| ids[..i].contains(id)) {
            return Err("duplicate id");
        }
        Ok(Self {
            ids,
            nm_per_amp,
            position_speed_limit_dps,
        })
    }

    fn command_id(&self, joint: usize) -> u32 {
        COMMAND_BASE + u32::from(self.ids[joint])
    }

    fn reply_id(&self, joint: usize) -> u32 {
        REPLY_BASE + u32::from(self.ids[joint])
    }

    /// What each axis puts on the bus at `loop_hz`: one command and one status reply per cycle.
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

    /// The frame that makes joint 'joint' cut its output when no CAN frame has reached it for 'ms' ms (0 disables), and the reply to expect: the same data under the reply id.
    pub fn encode_watchdog(&self, joint: usize, ms: u32) -> (Frame, Frame) {
        let data = ms.to_le_bytes();
        let sent = frame(self.command_id(joint), CMD_WATCHDOG, [0, 0], data);
        let reply = Frame {
            id: self.reply_id(joint),
            ..sent
        };
        (sent, reply)
    }

    fn centi_amps(&self, torque_nm: f64) -> [u8; 2] {
        ((torque_nm / self.nm_per_amp * 100.0).round() as i16).to_le_bytes() // saturates, NaN is 0
    }
}

impl<const N: usize> JointCodec for Rmd<N> {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        let id = self.command_id(joint);
        match c.mode {
            ControlMode::Torque => {
                let iq = self.centi_amps(c.torque_nm);
                frame(id, CMD_TORQUE, [0, 0], [iq[0], iq[1], 0, 0])
            }
            ControlMode::Velocity => {
                let dps = ((c.velocity_rad_s * DEG_PER_RAD * 100.0).round() as i32).to_le_bytes();
                frame(id, CMD_SPEED, [0, 0], dps)
            }
            ControlMode::Position => {
                let limit = self.position_speed_limit_dps.to_le_bytes();
                let angle = ((c.position_rad * DEG_PER_RAD * 100.0).round() as i32).to_le_bytes();
                frame(id, CMD_POSITION, limit, angle)
            }
        }
    }

    fn encode_estop(&self, joint: usize) -> Frame {
        frame(self.command_id(joint), CMD_SHUTDOWN, [0, 0], [0; 4])
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        let joint = (0..N).find(|&j| self.reply_id(j) == f.id)?;
        let d = &f.data;
        let status = matches!(
            d[0],
            CMD_STATUS_2
                | CMD_TORQUE
                | CMD_SPEED
                | CMD_POSITION
                | CMD_POSITION_SINGLE_TURN
                | CMD_POSITION_INCREMENTAL
        );
        (f.len == 8 && status).then(|| {
            let i16_at = |at: usize| f64::from(i16::from_le_bytes([d[at], d[at + 1]]));
            Rx::Feedback(
                joint,
                JointFeedback {
                    position_rad: i16_at(6) / DEG_PER_RAD,
                    velocity_rad_s: i16_at(4) / DEG_PER_RAD,
                    torque_nm: i16_at(2) * 0.01 * self.nm_per_amp,
                },
            )
        })
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        (0..N).map(|j| (self.reply_id(j), 0x7FF)).collect()
    }
}

impl<const N: usize> DriveSide for Rmd<N> {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        let joint = (0..N).find(|&j| self.command_id(j) == f.id)?;
        let d = &f.data;
        if f.len != 8 {
            return None;
        }
        let iq = f64::from(i16::from_le_bytes([d[4], d[5]]));
        let value = f64::from(i32::from_le_bytes([d[4], d[5], d[6], d[7]])) / 100.0 / DEG_PER_RAD;
        let command = |mode, c| Some(DriveMsg::Command(joint, JointCommand { mode, ..c }));
        match d[0] {
            CMD_SHUTDOWN => Some(DriveMsg::Estop(joint)),
            CMD_TORQUE => command(
                ControlMode::Torque,
                JointCommand::torque(iq * 0.01 * self.nm_per_amp),
            ),
            CMD_SPEED => command(
                ControlMode::Velocity,
                JointCommand {
                    velocity_rad_s: value,
                    ..JointCommand::default()
                },
            ),
            CMD_POSITION => command(
                ControlMode::Position,
                JointCommand {
                    position_rad: value,
                    ..JointCommand::default()
                },
            ),
            _ => None,
        }
    }

    fn watchdog(&self, f: &Frame) -> Option<(usize, u32)> {
        let joint = (0..N).find(|&j| self.command_id(j) == f.id)?;
        (f.len == 8 && f.data[0] == CMD_WATCHDOG).then(|| {
            (
                joint,
                u32::from_le_bytes([f.data[4], f.data[5], f.data[6], f.data[7]]),
            )
        })
    }

    /// The read-status-1 reply (0x9A) a bus scan asks for: temperature, no error flags.
    fn respond(&self, f: &Frame) -> Option<Frame> {
        let joint = (0..N).find(|&j| self.command_id(j) == f.id)?;
        if f.len == 8 && f.data[0] == CMD_WATCHDOG {
            return Some(Frame {
                id: self.reply_id(joint),
                ..*f
            });
        }
        (f.len == 8 && f.data[0] == 0x9A).then(|| Frame {
            id: self.reply_id(joint),
            len: 8,
            data: [0x9A, SIM_TEMPERATURE, 0, 0, 0, 0, 0, 0],
            extended: false,
        })
    }

    /// The torque-command reply: temperature, current, speed and angle.
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        let iq = self.centi_amps(fb.torque_nm);
        let dps = ((fb.velocity_rad_s * DEG_PER_RAD).round() as i16).to_le_bytes();
        let deg = ((fb.position_rad * DEG_PER_RAD).round() as i16).to_le_bytes();
        Frame {
            id: self.reply_id(joint),
            len: 8,
            data: [
                CMD_TORQUE,
                SIM_TEMPERATURE,
                iq[0],
                iq[1],
                dps[0],
                dps[1],
                deg[0],
                deg[1],
            ],
            extended: false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn rig() -> Rmd<2> {
        Rmd::new([1, 2], 1.0, 500).unwrap() // 1 N*m per A makes amps and N*m the same number
    }

    fn data(f: &Frame) -> (u32, [u8; 8]) {
        (f.id, f.data)
    }

    #[test]
    fn torque_command_matches_section_2_19_examples() {
        let c = |nm| rig().encode_command(0, &JointCommand::torque(nm));
        // Example 1: 0x141 A1 00 00 00 64 00 00 00 is 1 A; example 2: 9C FF is -1 A.
        assert_eq!(data(&c(1.0)), (0x141, [0xA1, 0, 0, 0, 0x64, 0x00, 0, 0]));
        assert_eq!(data(&c(-1.0)), (0x141, [0xA1, 0, 0, 0, 0x9C, 0xFF, 0, 0]));
    }

    #[test]
    fn speed_command_matches_section_2_20_examples() {
        let c = |dps: f64| {
            rig().encode_command(
                0,
                &JointCommand {
                    velocity_rad_s: dps / DEG_PER_RAD,
                    mode: ControlMode::Velocity,
                    ..JointCommand::default()
                },
            )
        };
        // Example 1: 0x141 A2 00 00 00 10 27 00 00 is 10000 * 0.01 = 100 dps; example 2: F0 D8 FF FF is -100 dps.
        assert_eq!(data(&c(100.0)), (0x141, [0xA2, 0, 0, 0, 0x10, 0x27, 0, 0]));
        assert_eq!(
            data(&c(-100.0)),
            (0x141, [0xA2, 0, 0, 0, 0xF0, 0xD8, 0xFF, 0xFF])
        );
    }

    #[test]
    fn position_command_matches_section_2_21_example() {
        // Example 1: 0x141 A4 00 F4 01 A0 8C 00 00 is 500 dps limit and 36000 * 0.01 = 360 degrees.
        let f = rig().encode_command(
            0,
            &JointCommand {
                position_rad: 2.0 * PI,
                mode: ControlMode::Position,
                ..JointCommand::default()
            },
        );
        assert_eq!(
            data(&f),
            (0x141, [0xA4, 0x00, 0xF4, 0x01, 0xA0, 0x8C, 0x00, 0x00])
        );
    }

    #[test]
    fn shutdown_is_the_estop_of_section_2_17() {
        assert_eq!(
            data(&rig().encode_estop(1)),
            (0x142, [0x80, 0, 0, 0, 0, 0, 0, 0])
        );
    }

    #[test]
    fn status_replies_decode_like_section_2_19_examples() {
        let at = |data| Frame {
            id: 0x241,
            len: 8,
            data,
            extended: false,
        };
        // 0x241 A1 32 64 00 F4 01 2D 00: 50 C, 1 A, 500 dps, 45 degrees; the second example is -1 A, -500 dps, -45 degrees.
        let Some(Rx::Feedback(0, fb)) =
            rig().decode(&at([0xA1, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00]))
        else {
            panic!("no feedback")
        };
        assert_eq!(
            fb,
            JointFeedback {
                position_rad: 45.0 / DEG_PER_RAD,
                velocity_rad_s: 500.0 / DEG_PER_RAD,
                torque_nm: 1.0
            }
        );
        let Some(Rx::Feedback(0, fb)) =
            rig().decode(&at([0xA1, 0x32, 0x9C, 0xFF, 0x0C, 0xFE, 0xD3, 0xFF]))
        else {
            panic!("no feedback")
        };
        assert_eq!(
            fb,
            JointFeedback {
                position_rad: -45.0 / DEG_PER_RAD,
                velocity_rad_s: -500.0 / DEG_PER_RAD,
                torque_nm: -1.0
            }
        );
        // Section 2.15 (read status 2) replies in the same layout.
        assert!(matches!(
            rig().decode(&at([0x9C, 0x32, 0x64, 0x00, 0xF4, 0x01, 0x2D, 0x00])),
            Some(Rx::Feedback(0, _))
        ));
    }

    #[test]
    fn echoes_other_drives_and_odd_frames_are_ignored() {
        let rmd = rig();
        let ok = Frame {
            id: 0x242,
            len: 8,
            data: [0xA1, 0x32, 0x64, 0, 0xF4, 1, 0x2D, 0],
            extended: false,
        };
        assert!(matches!(rmd.decode(&ok), Some(Rx::Feedback(1, _))));
        assert_eq!(
            rmd.decode(&Frame {
                data: [0x80, 0, 0, 0, 0, 0, 0, 0],
                ..ok
            }),
            None
        ); // shutdown echo
        assert_eq!(rmd.decode(&Frame { id: 0x243, ..ok }), None);
        assert_eq!(rmd.decode(&Frame { id: 0x142, ..ok }), None); // a command id, not a reply
        assert_eq!(rmd.decode(&Frame { len: 7, ..ok }), None);
        assert_eq!(rmd.feedback_filters(), vec![(0x241, 0x7FF), (0x242, 0x7FF)]);
    }

    #[test]
    fn ids_are_validated() {
        assert!(Rmd::new([0], 1.0, 0).is_err());
        assert!(Rmd::new([33], 1.0, 0).is_err());
        assert!(Rmd::new([1, 1], 1.0, 0).is_err());
    }

    proptest! {
        #[test]
        fn commands_round_trip_within_their_resolution(nm in -300.0..300.0f64, rad_s in -50.0..50.0f64, rad in -100.0..100.0f64, joint in 0usize..2) {
            let rmd = Rmd::new([1, 2], RMD_X8_NM_PER_A, 0).unwrap();
            let back = |c: JointCommand| match rmd.decode_host(&rmd.encode_command(joint, &c)) {
                Some(DriveMsg::Command(j, got)) if j == joint => got,
                other => panic!("{other:?}"),
            };
            let torque = back(JointCommand::torque(nm));
            prop_assert!((torque.torque_nm - nm).abs() <= 0.005 * RMD_X8_NM_PER_A + 1e-9);
            let speed = back(JointCommand { velocity_rad_s: rad_s, mode: ControlMode::Velocity, ..JointCommand::default() });
            prop_assert!((speed.velocity_rad_s - rad_s).abs() <= 0.005 / DEG_PER_RAD + 1e-9);
            let pos = back(JointCommand { position_rad: rad, mode: ControlMode::Position, ..JointCommand::default() });
            prop_assert!((pos.position_rad - rad).abs() <= 0.005 / DEG_PER_RAD + 1e-9);
        }

        #[test]
        fn feedback_round_trips_within_one_degree(rad in -500.0..500.0f64, rad_s in -500.0..500.0f64, nm in -300.0..300.0f64, joint in 0usize..2) {
            let rmd = Rmd::new([1, 2], RMD_X8_NM_PER_A, 0).unwrap();
            let Some(Rx::Feedback(j, got)) = rmd.decode(&rmd.encode_feedback(joint, &JointFeedback { position_rad: rad, velocity_rad_s: rad_s, torque_nm: nm })) else { panic!("no feedback") };
            prop_assert_eq!(j, joint);
            prop_assert!((got.position_rad - rad).abs() <= 0.5 / DEG_PER_RAD + 1e-9);
            prop_assert!((got.velocity_rad_s - rad_s).abs() <= 0.5 / DEG_PER_RAD + 1e-9);
            prop_assert!((got.torque_nm - nm).abs() <= 0.005 * RMD_X8_NM_PER_A + 1e-9);
        }
    }
}
