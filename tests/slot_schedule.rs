//! Slot scheduling at run time: a joint at a divisor of the loop rate is commanded only in its slot, slow joints do not stall the sample, and a scheduled loop still tracks its targets.

mod common;

use std::time::Duration;

use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::schedule::Schedule;
use quantum_control_core::can::{CanMotor, CanSensor, FrameBus, GenericV1, JointFeedback};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const N: usize = 4;
/// Joint 0 every cycle, joints 1 to 3 every fourth cycle in slots 1, 2 and 3.
const SCHEDULE: Schedule<N> = Schedule {
    period: [1, 4, 4, 4],
    slot: [0, 1, 2, 3],
};

fn commanded(drive: &mut MemBus) -> Vec<usize> {
    std::iter::from_fn(|| drive.recv(Duration::ZERO).unwrap())
        .filter_map(|f| match GenericV1.decode_host(&f) {
            Some(quantum_control_core::can::DriveMsg::Command(joint, _)) => Some(joint),
            _ => None,
        })
        .collect()
}

#[test]
fn each_cycle_sends_only_the_commands_due_in_it() {
    let hub = MemHub::new();
    let mut motor = CanMotor::<_, _, N>::new(hub.endpoint(), GenericV1).with_schedule(SCHEDULE);
    let mut drive = hub.endpoint();
    let per_cycle: Vec<Vec<usize>> = (0..8)
        .map(|_| {
            motor.write(&[0.0; N]).unwrap();
            commanded(&mut drive)
        })
        .collect();
    assert_eq!(
        per_cycle[..4],
        [vec![0], vec![0, 1], vec![0, 2], vec![0, 3]]
    );
    assert_eq!(
        per_cycle[..4],
        per_cycle[4..],
        "the schedule repeats every period"
    );
}

#[test]
fn a_slot_schedule_sends_a_quarter_of_the_slow_joints_commands() {
    let hub = MemHub::new();
    let mut motor = CanMotor::<_, _, N>::new(hub.endpoint(), GenericV1).with_schedule(SCHEDULE);
    let mut drive = hub.endpoint();
    let total: usize = (0..400)
        .map(|_| {
            motor.write(&[0.0; N]).unwrap();
            commanded(&mut drive).len()
        })
        .sum();
    assert_eq!(total, 400 + 3 * 100);
}

#[test]
fn a_new_sample_waits_only_for_the_every_cycle_joints() {
    let feedback = |joint| {
        GenericV1.encode_feedback(
            joint,
            &JointFeedback {
                position_rad: 0.1,
                velocity_rad_s: 0.0,
                torque_nm: 0.0,
            },
        )
    };
    let sequences = |scheduled: bool| {
        let hub = MemHub::new();
        let sensor = CanSensor::<_, _, N>::new(hub.endpoint(), GenericV1, Duration::from_millis(2));
        let mut sensor = if scheduled {
            sensor.with_schedule(&SCHEDULE)
        } else {
            sensor
        };
        let mut drive = hub.endpoint();
        (0..8)
            .map(|cycle| {
                drive.send(&feedback(0)).unwrap();
                if cycle % 4 == 0 {
                    (1..N).for_each(|j| drive.send(&feedback(j)).unwrap());
                }
                sensor.read().unwrap().sequence
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(
        sequences(true),
        [1, 2, 3, 4, 5, 6, 7, 8],
        "a fresh sample every cycle"
    );
    assert_eq!(
        sequences(false),
        [1, 1, 1, 1, 2, 2, 2, 2],
        "without the schedule the sample waits for the slowest joint"
    );
}

#[test]
fn a_loop_with_slow_position_and_speed_joints_still_tracks() {
    // Position joint at a quarter and speed joint at half the 500 Hz loop rate, the PD torque joint every cycle.
    let schedule = Schedule::<3> {
        period: [4, 2, 1],
        slot: [1, 0, 0],
    };
    let hub = MemHub::new();
    let t = common::track_scheduled(
        hub.endpoint(),
        hub.endpoint(),
        hub.endpoint(),
        GenericV1,
        schedule,
    );
    common::assert_tracked(&t, 0.05, 0.07);
}
