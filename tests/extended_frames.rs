//! Checks that the simulated bus carries extended (29-bit id) frames and charges them their longer wire time, and that SocketCAN sends and receives them unchanged.

use std::time::Duration;

use quantum_control_core::can::bus_load::{exact_bits, BusBudget};
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::can::{Frame, FrameBus};

fn world() -> SimWorld {
    SimWorld::new(
        1,
        BusBudget::new(1_000_000, 0.7),
        &[0],
        &[1],
        SimOdriveConfig::default(),
        (0.02, 0.05),
    )
}

#[test]
fn the_simulated_bus_charges_extended_frames_their_longer_time() {
    let data = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0];
    let std = Frame {
        id: 0x123,
        len: 8,
        data,
        extended: false,
    };
    let ext = Frame {
        id: 0x0123_4567,
        len: 8,
        data,
        extended: true,
    };
    let bits = |frame: Frame| {
        let world = world();
        let mut host = world.endpoint(0, false);
        host.send(&frame).unwrap();
        world.run_until(world_end(&world));
        world.traffic()[0].1
    };
    let (a, b) = (bits(std), bits(ext));
    println!(
        "simulated bus bits: standard {a}, extended {b}, delta {}",
        b - a
    );
    assert_eq!(b - a, u64::from(exact_bits(&ext) - exact_bits(&std)));
    assert!(b > a);
}

fn world_end(world: &SimWorld) -> std::time::Instant {
    use quantum_control_core::clock::Clock;
    world.now() + Duration::from_millis(10)
}

#[cfg(all(feature = "socketcan", target_os = "linux"))]
#[test]
#[ignore = "needs a vcan interface: run scripts/run_vcan.sh"]
fn extended_frames_cross_a_real_socket_with_their_flag_and_29_bit_id() {
    use quantum_control_core::can::socket::{RxFilter, SocketBus};
    let ifname = std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into());
    // Receive extended frames only (CAN_EFF_FLAG in id and mask).
    let mut rx = SocketBus::open(
        &ifname,
        &[RxFilter {
            id: 0x8000_0000,
            mask: 0x8000_0000,
        }],
    )
    .unwrap();
    let mut tx = SocketBus::open(&ifname, &[]).unwrap();
    let ext = Frame {
        id: 0x0123_4567,
        len: 8,
        data: [1, 2, 3, 4, 5, 6, 7, 8],
        extended: true,
    };
    let std = Frame {
        id: 0x123,
        len: 8,
        data: [9; 8],
        extended: false,
    };
    tx.send(&std).unwrap();
    tx.send(&ext).unwrap();
    let got = rx
        .recv(Duration::from_millis(200))
        .unwrap()
        .expect("extended frame");
    assert_eq!(got, ext);
    assert!(rx.recv(Duration::from_millis(20)).unwrap().is_none());
}
