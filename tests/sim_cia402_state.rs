//! SimCia402 on its own, ticked with chosen instants: a state change by SDO commands the plant (an enable in CSP drives to 0x607A, a switch-off releases it), and writing a watch time restarts that watch.

use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::{sdo_download, Units, HEARTBEAT, HOST_NODE};
use quantum_control_core::can::sim_cia402::{SimCia402, State};
use quantum_control_core::can::{ControlMode, DriveMsg, DriveSide, Frame};

fn sdo(sim: &SimCia402<1>, index: u16, sub: u8, value: u32) {
    assert_eq!(
        sim.respond(&sdo_download(1, index, sub, value, 4))
            .unwrap()
            .data[0],
        0x60
    );
}

fn enable(sim: &SimCia402<1>) {
    for cw in [0x06, 0x07, 0x0F] {
        sdo(sim, 0x6040, 0, cw);
    }
    assert_eq!(sim.state(0), State::OperationEnabled);
}

fn position_commands(msgs: &[DriveMsg]) -> Vec<f64> {
    msgs.iter()
        .filter_map(|m| match m {
            DriveMsg::Command(0, c) if c.mode == ControlMode::Position => Some(c.position_rad),
            _ => None,
        })
        .collect()
}

#[test]
fn a_csp_drive_enabled_before_the_first_rpdo_drives_to_its_target_object_so_the_host_must_seed_it()
{
    let units = Units::new(5.0);
    let sim = SimCia402::new([1], [units]);
    let now = Instant::now();
    sdo(&sim, 0x6060, 0, 8);
    enable(&sim);
    // Unseeded: the enable commands the power-up target, 0 rad, and no RPDO arrives for several cycles to correct it.
    assert_eq!(position_commands(&sim.on_tick(now).1), vec![0.0]);
    for k in 1..5 {
        assert!(position_commands(&sim.on_tick(now + Duration::from_millis(k)).1).is_empty());
    }
    // Switched off by SDO (as homing leaves it): the plant is released, not left on the old target.
    sdo(&sim, 0x6040, 0, 0x06);
    let released = sim.on_tick(now + Duration::from_millis(5)).1;
    assert!(
        matches!(released.as_slice(), [DriveMsg::Command(0, c)] if c.mode == ControlMode::Torque)
    );
    // Seeded with the actual position (what the move does before enabling): the enable holds there.
    let at = (0.25 * units.pos_per_rad) as u32;
    sdo(&sim, 0x607A, 0, at);
    enable(&sim);
    let held = position_commands(&sim.on_tick(now + Duration::from_millis(6)).1);
    assert_eq!(held.len(), 1);
    assert!((held[0] - 0.25).abs() < 1e-3, "{held:?}");
}

#[test]
fn writing_the_consumer_heartbeat_time_restarts_the_watch_from_the_next_heartbeat() {
    let sim = SimCia402::new([1], [Units::new(5.0)]);
    let t0 = Instant::now();
    let ms = |m: u64| t0 + Duration::from_millis(m);
    let consumer = (HOST_NODE << 16) | 100;
    sdo(&sim, 0x6007, 0, 3);
    sdo(&sim, 0x1016, 1, consumer);
    enable(&sim);
    let heartbeat = Frame {
        id: HEARTBEAT + HOST_NODE,
        len: 1,
        data: [0x05, 0, 0, 0, 0, 0, 0, 0],
        extended: false,
    };
    sim.decode_host(&heartbeat);
    sim.on_tick(ms(0));
    // A stale heartbeat (a commissioning drill's) and then the watch time written again: no reaction, however old the heartbeat.
    sdo(&sim, 0x1016, 1, consumer);
    sim.on_tick(ms(500));
    assert_eq!(sim.state(0), State::OperationEnabled);
    // From the next heartbeat the watch runs again and catches real silence.
    sim.decode_host(&heartbeat);
    sim.on_tick(ms(600));
    sim.on_tick(ms(750));
    assert_eq!(sim.state(0), State::QuickStopActive);
}

#[test]
fn a_homing_that_finishes_in_the_same_tick_as_a_sync_is_in_that_ticks_feedback() {
    use quantum_control_core::can::cia402::{CW_HOMING_START, HOMING_METHOD, MODE_HOMING, SYNC};
    use quantum_control_core::can::mem::MemHub;
    use quantum_control_core::can::sim_drive::SimDrive;
    use quantum_control_core::can::FrameBus;
    let sim = SimCia402::new([1], [Units::new(5.0)]).with_home_at(0.25);
    let hub = MemHub::new();
    let (mut host, mut side) = (hub.endpoint(), hub.endpoint());
    let mut drive = SimDrive::<1>::new(Box::new(sim));
    let homing_start = 0x0F | CW_HOMING_START;
    let writes = [
        (0x6060, u32::from(MODE_HOMING)),
        (HOMING_METHOD, 17),
        (0x6040, 0x06),
        (0x6040, 0x07),
        (0x6040, 0x0F),
        (0x6040, u32::from(homing_start)),
        (0x6040, 0x06),
    ];
    for (index, value) in writes {
        host.send(&sdo_download(1, index, 0, value, 4)).unwrap();
    }
    // The host's fast SDO exchanges and its first SYNC all land inside one drive tick.
    host.send(&Frame {
        id: SYNC,
        len: 0,
        data: [0; 8],
        extended: false,
    })
    .unwrap();
    drive.tick(&mut side).unwrap();
    let at = drive.plant().lock().unwrap().position()[0];
    assert!(
        (at - 0.25).abs() < 1e-6,
        "the plant is at {at} rad after homing to 0.25 rad"
    );
}
