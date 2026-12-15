//! `mono_ns` names an Instant on the host's CLOCK_MONOTONIC: later instants map to larger values, a past instant to the same distance behind now.
#![cfg(target_os = "linux")]

use std::time::{Duration, Instant};

use quantum_control_core::clock::mono_ns;

#[test]
fn an_instant_maps_to_the_shared_clock_at_its_own_distance_from_now() {
    let before = Instant::now();
    std::thread::sleep(Duration::from_millis(20));
    let (then, now) = (mono_ns(before), mono_ns(Instant::now()));
    let behind = now - then;
    assert!(
        now > 0 && (20_000_000..200_000_000).contains(&behind),
        "{behind} ns behind"
    );
}
