//! The per-cycle phase timer: send, receive and wait time are charged to the cycle that spent them, the rest of the cycle is compute, each phase keeps a max and a four-bucket histogram, and the slowest cycle's split names the phase that stalled it.

use std::time::Duration;

use quantum_control_core::phase::{end_cycle, reset, start_cycle, summary, timed, Phase};

fn busy(d: Duration) {
    std::thread::sleep(d);
}

#[test]
fn a_stalled_phase_is_named_with_its_time_and_the_rest_of_the_cycle_is_compute() {
    reset();
    for _ in 0..5 {
        start_cycle();
        timed(Phase::Send, || ());
        end_cycle(Duration::from_micros(300));
    }
    start_cycle();
    timed(Phase::Wait, || busy(Duration::from_millis(6)));
    timed(Phase::Send, || ());
    end_cycle(Duration::from_millis(7));
    let s = summary();
    assert_eq!(s.worst_cycle_phase(), "wait");
    assert!(s.worst_cycle_ns() == 7_000_000);
    let v: serde_json::Value = serde_json::from_str(&s.json()).unwrap();
    assert!(v["wait"]["max_us"].as_u64().unwrap() >= 6000);
    assert_eq!(v["wait"]["hist"].as_array().unwrap().len(), 4);
    // Five quiet cycles and the stalled one: the wait histogram has the stall in its last bucket and nothing else there.
    assert_eq!(v["wait"]["hist"][3], 1);
    assert_eq!(v["wait"]["hist"][0], 5);
    // The 7 ms cycle spent 6 ms waiting: about 1 ms is compute.
    let compute = v["worst_cycle_us"]["compute"].as_u64().unwrap();
    assert!((500..1100).contains(&compute), "{compute}");
    assert_eq!(v["worst_cycle_us"]["total"], 7000);
}

#[test]
fn reset_and_start_cycle_drop_what_came_before() {
    reset();
    timed(Phase::Recv, || busy(Duration::from_millis(3)));
    start_cycle();
    end_cycle(Duration::from_micros(100));
    let v: serde_json::Value = serde_json::from_str(&summary().json()).unwrap();
    assert_eq!(
        v["recv"]["max_us"], 0,
        "a read before the cycle is not the cycle's"
    );
    reset();
    assert_eq!(summary().worst_cycle_ns(), 0);
}
