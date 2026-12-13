//! Vendor-neutral joint frame layout `can.joint_frame/1` with all fixed-point SI scaling in one place, so every drive speaks the same documented, versioned wire format.
//!
//! One classic CAN frame per joint per direction. Multi-byte fields are little-endian `i16` counts.
//!
//! ```text
//! id (11 bit) = layout major (3) | kind (2) | joint (6)
//!   kind 0 command   host -> drive  data = pos | vel | torque | mode   | 0
//!   kind 1 feedback  drive -> host  data = pos | vel | torque | status | 0
//!   kind 2 e-stop    host -> drive  no data; the drive cuts torque and latches until its own reset
//! bytes:   0..2  2..4  4..6      6        7 (reserved, written as 0, ignored on read)
//! mode:    0 torque only, 1 track position (velocity and torque feed-forward), 2 track velocity (torque feed-forward)
//! status:  bit 0 = drive fault
//! ```
//!
//! Readers reject any frame whose layout major is not 1. A breaking change bumps [`LAYOUT_MAJOR`].

use super::{ControlMode, DriveSide, Frame, JointCodec, JointCommand, JointFeedback, Rx};

pub const LAYOUT_MAJOR: u32 = 1;

/// Wire scaling: one count of each field in SI units. Saturates at the `i16` range.
pub const POSITION_RAD_PER_COUNT: f64 = 1e-3; // +-32.767 rad
pub const VELOCITY_RAD_S_PER_COUNT: f64 = 1e-2; // +-327.67 rad/s
pub const TORQUE_NM_PER_COUNT: f64 = 1e-3; // +-32.767 N*m

const KIND_COMMAND: u32 = 0;
const KIND_FEEDBACK: u32 = 1;
const KIND_ESTOP: u32 = 2;
const MODE_TORQUE: u8 = 0;
const MODE_POSITION: u8 = 1;
const MODE_VELOCITY: u8 = 2;
const STATUS_FAULT: u8 = 1;

fn id(kind: u32, joint: usize) -> u32 {
    (LAYOUT_MAJOR << 8) | (kind << 6) | joint as u32
}

/// `(kind, joint)` of a standard-id frame in layout 1.
fn parse_id(id: u32) -> Option<(u32, usize)> {
    (id >> 8 == LAYOUT_MAJOR).then_some(((id >> 6) & 3, (id & 63) as usize))
}

fn counts(value: f64, per_count: f64) -> [u8; 2] {
    ((value / per_count).round() as i16).to_le_bytes() // `as` saturates and maps NaN to 0
}

fn value(data: &[u8; 8], at: usize, per_count: f64) -> f64 {
    i16::from_le_bytes([data[at], data[at + 1]]) as f64 * per_count
}

fn payload(p: f64, v: f64, t: f64, flags: u8) -> [u8; 8] {
    let (p, v, t) = (
        counts(p, POSITION_RAD_PER_COUNT),
        counts(v, VELOCITY_RAD_S_PER_COUNT),
        counts(t, TORQUE_NM_PER_COUNT),
    );
    [p[0], p[1], v[0], v[1], t[0], t[1], flags, 0]
}

/// What a drive (or a simulated one) receives from the host.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveMsg {
    Command(usize, JointCommand),
    Estop(usize),
}

#[derive(Debug, Clone, Copy, Default)]
pub struct GenericV1;

impl JointCodec for GenericV1 {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        let mode = match c.mode {
            ControlMode::Torque => MODE_TORQUE,
            ControlMode::Position => MODE_POSITION,
            ControlMode::Velocity => MODE_VELOCITY,
        };
        Frame {
            id: id(KIND_COMMAND, joint),
            len: 8,
            data: payload(c.position_rad, c.velocity_rad_s, c.torque_nm, mode),
            extended: false,
        }
    }

    fn encode_estop(&self, joint: usize) -> Frame {
        Frame {
            id: id(KIND_ESTOP, joint),
            len: 0,
            data: [0; 8],
            extended: false,
        }
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        let (KIND_FEEDBACK, joint) = parse_id(f.id)? else {
            return None;
        };
        if f.len != 8 {
            return None;
        }
        Some(if f.data[6] & STATUS_FAULT != 0 {
            Rx::Fault(joint)
        } else {
            Rx::Feedback(
                joint,
                JointFeedback {
                    position_rad: value(&f.data, 0, POSITION_RAD_PER_COUNT),
                    velocity_rad_s: value(&f.data, 2, VELOCITY_RAD_S_PER_COUNT),
                    torque_nm: value(&f.data, 4, TORQUE_NM_PER_COUNT),
                },
            )
        })
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        vec![(id(KIND_FEEDBACK, 0), 0x7C0)]
    }
}

impl DriveSide for GenericV1 {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        Self::decode_host(self, f)
    }

    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        Self::encode_feedback(self, joint, fb)
    }
}

impl GenericV1 {
    /// Drive side, for simulators and tests: the frame a drive sends back.
    pub fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        Frame {
            id: id(KIND_FEEDBACK, joint),
            len: 8,
            data: payload(fb.position_rad, fb.velocity_rad_s, fb.torque_nm, 0),
            extended: false,
        }
    }

    /// Drive side: a feedback frame that reports an internal fault.
    pub fn encode_fault(&self, joint: usize) -> Frame {
        Frame {
            id: id(KIND_FEEDBACK, joint),
            len: 8,
            data: payload(0.0, 0.0, 0.0, STATUS_FAULT),
            extended: false,
        }
    }

    /// Drive side: what a host frame asks for; `None` for anything else.
    pub fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        match parse_id(f.id)? {
            (KIND_COMMAND, joint) if f.len == 8 => Some(DriveMsg::Command(
                joint,
                JointCommand {
                    position_rad: value(&f.data, 0, POSITION_RAD_PER_COUNT),
                    velocity_rad_s: value(&f.data, 2, VELOCITY_RAD_S_PER_COUNT),
                    torque_nm: value(&f.data, 4, TORQUE_NM_PER_COUNT),
                    mode: match f.data[6] {
                        MODE_POSITION => ControlMode::Position,
                        MODE_VELOCITY => ControlMode::Velocity,
                        _ => ControlMode::Torque,
                    },
                },
            )),
            (KIND_ESTOP, joint) => Some(DriveMsg::Estop(joint)),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn modes() -> impl Strategy<Value = ControlMode> {
        prop_oneof![
            Just(ControlMode::Torque),
            Just(ControlMode::Position),
            Just(ControlMode::Velocity)
        ]
    }

    proptest! {
        #[test]
        fn command_round_trips_within_half_a_count(p in -30.0..30.0f64, v in -300.0..300.0f64, t in -30.0..30.0f64, joint in 0usize..64, mode in modes()) {
            let cmd = JointCommand { position_rad: p, velocity_rad_s: v, torque_nm: t, mode };
            let Some(DriveMsg::Command(j, got)) = GenericV1.decode_host(&GenericV1.encode_command(joint, &cmd)) else { panic!("not a command") };
            prop_assert_eq!((j, got.mode), (joint, mode));
            prop_assert!((got.position_rad - p).abs() <= POSITION_RAD_PER_COUNT / 2.0 + 1e-12);
            prop_assert!((got.velocity_rad_s - v).abs() <= VELOCITY_RAD_S_PER_COUNT / 2.0 + 1e-12);
            prop_assert!((got.torque_nm - t).abs() <= TORQUE_NM_PER_COUNT / 2.0 + 1e-12);
        }

        #[test]
        fn feedback_round_trips_within_half_a_count(p in -30.0..30.0f64, v in -300.0..300.0f64, t in -30.0..30.0f64, joint in 0usize..64) {
            let fb = JointFeedback { position_rad: p, velocity_rad_s: v, torque_nm: t };
            let Some(Rx::Feedback(j, got)) = GenericV1.decode(&GenericV1.encode_feedback(joint, &fb)) else { panic!("not feedback") };
            prop_assert_eq!(j, joint);
            prop_assert!((got.position_rad - p).abs() <= POSITION_RAD_PER_COUNT / 2.0 + 1e-12);
            prop_assert!((got.velocity_rad_s - v).abs() <= VELOCITY_RAD_S_PER_COUNT / 2.0 + 1e-12);
            prop_assert!((got.torque_nm - t).abs() <= TORQUE_NM_PER_COUNT / 2.0 + 1e-12);
        }
    }

    #[test]
    fn layout_is_documented_bytes() {
        let f = GenericV1.encode_command(
            5,
            &JointCommand {
                position_rad: 1.0,
                velocity_rad_s: -0.5,
                torque_nm: 2.0,
                mode: ControlMode::Position,
            },
        );
        assert_eq!(f.id, 0x105);
        assert_eq!(f.data, [0xE8, 0x03, 0xCE, 0xFF, 0xD0, 0x07, 1, 0]);
        assert_eq!(
            GenericV1.encode_estop(5),
            Frame {
                id: 0x185,
                len: 0,
                data: [0; 8],
                extended: false
            }
        );
        assert_eq!(
            GenericV1.encode_feedback(5, &JointFeedback::default()).id,
            0x145
        );
        assert_eq!(GenericV1.encode_fault(5).data[6], 1);
    }

    #[test]
    fn a_fault_status_decodes_as_a_fault() {
        assert_eq!(
            GenericV1.decode(&GenericV1.encode_fault(2)),
            Some(Rx::Fault(2))
        );
    }

    #[test]
    fn values_beyond_the_range_saturate() {
        let f = GenericV1.encode_command(0, &JointCommand::torque(1e6));
        let Some(DriveMsg::Command(_, c)) = GenericV1.decode_host(&f) else {
            panic!()
        };
        assert_eq!(c.torque_nm, 32.767);
    }

    #[test]
    fn unknown_major_wrong_kind_and_short_frames_are_rejected() {
        let fb = GenericV1.encode_feedback(1, &JointFeedback::default());
        assert!(GenericV1
            .decode(&Frame {
                id: fb.id + 0x100,
                ..fb
            })
            .is_none());
        assert!(GenericV1
            .decode(&Frame {
                id: fb.id | (1 << 31),
                ..fb
            })
            .is_none());
        assert!(GenericV1.decode(&Frame { len: 7, ..fb }).is_none());
        assert!(GenericV1
            .decode(&GenericV1.encode_command(1, &JointCommand::default()))
            .is_none());
        assert!(GenericV1.decode_host(&fb).is_none());
    }

    #[test]
    fn the_feedback_filter_matches_feedback_ids_only() {
        let [(id, mask)] = GenericV1.feedback_filters()[..] else {
            panic!()
        };
        let matches = |f: Frame| f.id & mask == id & mask;
        assert!(
            matches(GenericV1.encode_fault(63))
                && matches(GenericV1.encode_feedback(0, &JointFeedback::default()))
        );
        assert!(
            !matches(GenericV1.encode_command(0, &JointCommand::default()))
                && !matches(GenericV1.encode_estop(0))
        );
    }
}
