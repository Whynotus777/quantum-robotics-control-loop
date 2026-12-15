//! Joins two vendor codecs into one, so a rig can put ODrive, CubeMars and MyActuator drives on different buses under a single sensor and motor with no change to the loop.
//!
//! Joints `0..split` belong to the first codec and the rest to the second (its joints renumbered from 0); nest it for three
//! vendors. Construction fails when the two codecs' receive filters overlap, since `decode` has no bus argument and a frame
//! id both vendors claimed would be ambiguous.

use super::{ControlMode, Frame, JointCodec, JointCommand, Observation, Rx};

#[derive(Debug, Clone, Copy)]
pub struct Mixed<A, B> {
    first: A,
    split: usize,
    second: B,
}

impl<A: JointCodec, B: JointCodec> Mixed<A, B> {
    pub fn new(first: A, split: usize, second: B) -> Result<Self, &'static str> {
        let (fa, fb) = (first.feedback_filters(), second.feedback_filters());
        let overlap = fa
            .iter()
            .any(|&(ia, ma)| fb.iter().any(|&(ib, mb)| (ia ^ ib) & ma & mb == 0));
        if overlap {
            return Err("the codecs' feedback filters overlap");
        }
        Ok(Self {
            first,
            split,
            second,
        })
    }
}

impl<A: JointCodec, B: JointCodec> JointCodec for Mixed<A, B> {
    fn encode_command(&self, joint: usize, c: &JointCommand) -> Frame {
        match joint.checked_sub(self.split) {
            None => self.first.encode_command(joint, c),
            Some(j) => self.second.encode_command(j, c),
        }
    }

    fn encode_estop(&self, joint: usize) -> Frame {
        match joint.checked_sub(self.split) {
            None => self.first.encode_estop(joint),
            Some(j) => self.second.encode_estop(j),
        }
    }

    fn decode(&self, f: &Frame) -> Option<Rx> {
        if let Some(rx) = self.first.decode(f) {
            return Some(rx);
        }
        Some(match self.second.decode(f)? {
            Rx::Feedback(j, fb) => Rx::Feedback(j + self.split, fb),
            Rx::Health(j) => Rx::Health(j + self.split),
            Rx::Fault(j) => Rx::Fault(j + self.split),
            Rx::Torque(j, nm) => Rx::Torque(j + self.split, nm),
        })
    }

    fn feedback_filters(&self) -> Vec<(u32, u32)> {
        let mut filters = self.first.feedback_filters();
        filters.extend(self.second.feedback_filters());
        filters
    }

    fn arm(&self, joint: usize, mode: ControlMode) -> Vec<Frame> {
        match joint.checked_sub(self.split) {
            None => self.first.arm(joint, mode),
            Some(j) => self.second.arm(j, mode),
        }
    }

    fn sync_frame(&self, joint: usize) -> Option<Frame> {
        match joint.checked_sub(self.split) {
            None => self.first.sync_frame(joint),
            Some(j) => self.second.sync_frame(j),
        }
    }

    fn readiness(&self, joint: usize) -> Result<(), String> {
        match joint.checked_sub(self.split) {
            None => self.first.readiness(joint),
            Some(j) => self.second.readiness(j),
        }
    }

    fn settle_frame(&self, joint: usize) -> Option<Frame> {
        match joint.checked_sub(self.split) {
            None => self.first.settle_frame(joint),
            Some(j) => self.second.settle_frame(j),
        }
    }

    fn heartbeat_period(&self, joint: usize) -> Option<std::time::Duration> {
        match joint.checked_sub(self.split) {
            None => self.first.heartbeat_period(joint),
            Some(j) => self.second.heartbeat_period(j),
        }
    }

    fn heartbeat_frame(&self, joint: usize, cycle: u64) -> Option<Frame> {
        match joint.checked_sub(self.split) {
            None => self.first.heartbeat_frame(joint, cycle),
            Some(j) => self.second.heartbeat_frame(j, cycle),
        }
    }

    fn observe(&self, f: &Frame) -> Option<Observation> {
        if let Some(o) = self.first.observe(f) {
            return Some(o);
        }
        Some(match self.second.observe(f)? {
            Observation::Emergency { joint, code } => Observation::Emergency {
                joint: joint + self.split,
                code,
            },
            Observation::State { joint, state } => Observation::State {
                joint: joint + self.split,
                state,
            },
        })
    }
}
