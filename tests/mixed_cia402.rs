//! Proves Mixed refuses a CiA 402 codec whose receive filters overlap an ODrive codec, in either order, and records which pairs it accepts.

use quantum_control_core::can::cia402::{Cia402, Guard, Units};
use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::{Ak, Mixed, ODrive, Rmd};

fn cia(ids: [u8; 2]) -> Cia402<2> {
    Cia402::new(
        ids,
        [Units::new(5.0); 2],
        Guard { consumer_ms: 100 },
        1000.0,
    )
    .unwrap()
}

#[test]
fn mixed_refuses_cia402_filters_that_overlap_odrive_and_accepts_disjoint_pairs() {
    let overlap = Some("the codecs' feedback filters overlap");
    // CiA 402 filters are function-code ranges over every node id; an ODrive node 12 heartbeat is 0x181, inside TPDO1.
    assert_eq!(
        Mixed::new(cia([1, 2]), 2, ODrive::new([12, 13]).unwrap()).err(),
        overlap
    );
    assert_eq!(
        Mixed::new(ODrive::new([12, 13]).unwrap(), 2, cia([1, 2])).err(),
        overlap
    );
    // Low ODrive nodes (heartbeat 0x021) share no id with a CiA 402 receive range.
    assert!(Mixed::new(cia([1, 2]), 2, ODrive::new([1, 2]).unwrap()).is_ok());
    // RMD replies (0x240+id) sit outside every CiA 402 receive range, so Mixed accepts the pair: the ids CiA 402 transmits
    // (RPDO, SDO request) are what collide with RMD, and the layout's collision check, not Mixed, refuses that combination.
    assert!(Mixed::new(
        cia([1, 2]),
        2,
        Rmd::new([1, 2], RMD_X8_NM_PER_A, 0).unwrap()
    )
    .is_ok());
    assert!(Mixed::new(
        cia([1, 2]),
        2,
        Ak::new([1, 2], Range::AK70_10, Gains::default()).unwrap()
    )
    .is_ok());
}
