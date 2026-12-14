//! Checks the bring-up counters behind the exit summary count what happened (a node heard, a lost heartbeat, an axis-error frame), so the printed line cannot silently read zero.

use std::time::Duration;

use quantum_control_core::can::mem::MemHub;
use quantum_control_core::can::odrive::{encode_heartbeat, AxisState, ODrive};
use quantum_control_core::can::{CanSensor, FrameBus};
use quantum_control_core::traits::SensorInput;

const NODE: u8 = 5;

#[test]
fn the_tally_counts_a_node_seen_a_lost_heartbeat_once_and_an_axis_error_frame() {
    let hub = MemHub::new();
    let (mut drive, host) = (hub.endpoint(), hub.endpoint());
    let mut sensor =
        CanSensor::<_, _, 1>::new(host, ODrive::new([NODE]).unwrap(), Duration::from_millis(5))
            .with_health_timeout(Duration::from_millis(30));
    let tally = sensor.bringup_tally();
    assert_eq!(
        (
            tally.nodes_seen(),
            tally.heartbeats_lost(),
            tally.axis_errors()
        ),
        (0, 0, 0)
    );

    drive
        .send(&encode_heartbeat(NODE, 0, AxisState::ClosedLoopControl))
        .unwrap();
    let _ = sensor.read();
    assert_eq!(
        tally.nodes_seen(),
        1,
        "a healthy heartbeat marks the node as seen"
    );

    // Keep reading while the drive stays silent: a paused reader is not blamed, a reading one is.
    let end = std::time::Instant::now() + Duration::from_secs(2);
    while tally.heartbeats_lost() == 0 && std::time::Instant::now() < end {
        let _ = sensor.read();
    }
    assert!(sensor.read().is_err(), "a silent heartbeat fails the read");
    assert_eq!(
        tally.heartbeats_lost(),
        1,
        "one loss counts once, however many reads see it"
    );

    drive
        .send(&encode_heartbeat(NODE, 0x200, AxisState::ClosedLoopControl))
        .unwrap();
    assert!(sensor.read().is_err(), "an axis error fails the read");
    assert_eq!(tally.axis_errors(), 1);
}
