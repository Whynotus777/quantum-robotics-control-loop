//! The Address CLI's library half against drives that answer like the firmware does: enumerate finds each serial, assign moves one and refuses a wildcard serial or a taken node id.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use quantum_control_core::can::odrive::{encode_address_enumerate, RTR};
use quantum_control_core::can::odrive_address::{assign, enumerate, plan_assign};
use quantum_control_core::can::{Frame, FrameBus};
use quantum_control_core::traits::IoError;

/// Drives as (node id, serial); an Address request makes each reply, an assignment matching a serial changes its node id.
struct Drives {
    now: Instant,
    drives: Vec<(u8, u64)>,
    out: VecDeque<Frame>,
}

impl FrameBus for Drives {
    fn send(&mut self, f: &Frame) -> Result<(), IoError> {
        if f.id == encode_address_enumerate().id && f.id & RTR != 0 {
            for &(node, serial) in &self.drives {
                let mut data = [0; 8];
                data[0] = node;
                data[1..7].copy_from_slice(&serial.to_le_bytes()[..6]);
                self.out.push_back(Frame {
                    id: (u32::from(node) << 5) | 6,
                    len: 8,
                    data,
                    extended: false,
                });
            }
        } else if f.id & RTR == 0 && f.id & 0x1F == 6 && f.len == 8 {
            let mut s = [0; 8];
            s[..6].copy_from_slice(&f.data[1..7]);
            let serial = u64::from_le_bytes(s);
            for d in self.drives.iter_mut().filter(|d| d.1 == serial) {
                d.0 = f.data[0];
            }
        }
        Ok(())
    }
    fn recv_stamped(&mut self, timeout: Duration) -> Result<Option<(Frame, Instant)>, IoError> {
        let hit = self.out.pop_front().map(|f| (f, self.now));
        if hit.is_none() {
            self.now += timeout;
        }
        Ok(hit)
    }
    fn now(&self) -> Instant {
        self.now
    }
}

fn bus(drives: &[(u8, u64)]) -> Drives {
    Drives {
        now: Instant::now(),
        drives: drives.to_vec(),
        out: VecDeque::new(),
    }
}

const W: Duration = Duration::from_millis(100);

#[test]
fn enumerate_lists_each_drive_once_with_its_serial() {
    let mut b = bus(&[(0x3f, 0x1234_5678_9abc), (0x3f, 0x42), (3, 0x77)]);
    assert_eq!(
        enumerate(&mut b, W).unwrap(),
        [(0x3f, 0x1234_5678_9abc), (0x3f, 0x42), (3, 0x77)]
    );
}

#[test]
fn assign_moves_the_named_drive_and_leaves_the_others() {
    let mut b = bus(&[(0x3f, 0x42), (0x3f, 0x43)]);
    assert_eq!(assign(&mut b, 0x42, 5, W).unwrap(), Ok(()));
    assert_eq!(b.drives, [(5, 0x42), (0x3f, 0x43)]);
}

#[test]
fn assign_refuses_a_wildcard_serial_a_reserved_node_and_a_node_id_another_drive_has() {
    let mut b = bus(&[(0x3f, 0x42), (7, 0x99)]);
    assert!(assign(&mut b, 0, 5, W).unwrap().is_err());
    assert!(assign(&mut b, 0x42, 0x3f, W).unwrap().is_err());
    assert!(assign(&mut b, 0x42, 7, W)
        .unwrap()
        .unwrap_err()
        .contains("already belongs"));
    assert_eq!(b.drives, [(0x3f, 0x42), (7, 0x99)]);
}

#[test]
fn assign_reports_a_drive_that_never_answers_at_the_new_node() {
    let mut b = bus(&[(0x3f, 0x42)]);
    assert!(assign(&mut b, 0x41, 5, W)
        .unwrap()
        .unwrap_err()
        .contains("did not answer"));
}

#[test]
fn the_dry_run_frame_is_the_assignment_and_a_bad_request_has_none() {
    let f = plan_assign(0x0102_0304_0506, 9).unwrap();
    assert_eq!(
        (f.id, f.data[0], f.data[1..7].to_vec()),
        (0x7E6, 9, vec![6, 5, 4, 3, 2, 1])
    );
    assert!(plan_assign(0, 9).is_err());
}
