//! The per-cycle phase timer: send, receive and wait time are charged to the cycle that spent them, the rest of the cycle is compute, each phase keeps a max and a four-bucket histogram, and the slowest cycle's split names the phase that stalled it.

use std::time::Duration;

use quantum_control_core::phase::{end_cycle, reset, start_cycle, summary, timed, Phase};

const MS: Duration = Duration::from_millis(1);

fn busy(d: Duration) {
    std::thread::sleep(d);
}

#[test]
fn a_stalled_phase_is_named_with_its_time_and_the_rest_of_the_cycle_is_compute() {
    reset();
    for _ in 0..5 {
        start_cycle();
        timed(Phase::Send, || ());
        end_cycle(Duration::from_micros(300), MS);
    }
    // The cycle's length is what the stall measured plus 1 ms, so a runner that oversleeps the 6 ms still leaves 1 ms of compute.
    start_cycle();
    let began = std::time::Instant::now();
    timed(Phase::Wait, || busy(Duration::from_millis(6)));
    timed(Phase::Send, || ());
    let exec = began.elapsed() + MS;
    end_cycle(exec, MS);
    let s = summary();
    assert_eq!(s.worst_cycle_phase(), "wait");
    assert_eq!(s.worst_cycle_ns(), exec.as_nanos() as u64);
    let v: serde_json::Value = serde_json::from_str(&s.json()).unwrap();
    assert!(v["wait"]["max_us"].as_u64().unwrap() >= 6000);
    assert_eq!(v["wait"]["hist"].as_array().unwrap().len(), 4);
    // Five quiet cycles and the stalled one: the wait histogram has the stall in its last bucket and nothing else there.
    assert_eq!(v["wait"]["hist"][3], 1);
    assert_eq!(v["wait"]["hist"][0], 5);
    // The 7 ms cycle spent 6 ms waiting: about 1 ms is compute.
    let compute = v["worst_cycle_us"]["compute"].as_u64().unwrap();
    assert!((500..1100).contains(&compute), "{compute}");
    assert_eq!(
        v["worst_cycle_us"]["total"].as_u64(),
        Some(exec.as_nanos() as u64 / 1000)
    );
    // Five cycles at 30% and one at 700%: only the stalled one is over any share of the period.
    assert_eq!(
        (
            v["cycles"].as_u64(),
            v["over_70_pct"].as_u64(),
            v["over_90_pct"].as_u64(),
            v["over_100_pct"].as_u64()
        ),
        (Some(6), Some(1), Some(1), Some(1))
    );
}

#[test]
fn reset_and_start_cycle_drop_what_came_before() {
    reset();
    timed(Phase::Recv, || busy(Duration::from_millis(3)));
    start_cycle();
    end_cycle(Duration::from_micros(100), MS);
    let v: serde_json::Value = serde_json::from_str(&summary().json()).unwrap();
    assert_eq!(
        v["recv"]["max_us"], 0,
        "a read before the cycle is not the cycle's"
    );
    reset();
    assert_eq!(summary().worst_cycle_ns(), 0);
}

#[test]
fn utilisation_counts_cycles_above_each_share_of_the_period() {
    reset();
    for us in [500, 700, 701, 900, 901, 1000, 1001, 2000] {
        start_cycle();
        end_cycle(Duration::from_micros(us), MS);
    }
    let v: serde_json::Value = serde_json::from_str(&summary().json()).unwrap();
    assert_eq!(
        [
            v["cycles"].as_u64(),
            v["over_70_pct"].as_u64(),
            v["over_90_pct"].as_u64(),
            v["over_100_pct"].as_u64()
        ],
        [Some(8), Some(6), Some(4), Some(2)]
    );
}

#[test]
fn a_wait_that_wakes_past_its_timeout_is_counted_and_reaches_the_wake_metric() {
    use quantum_control_core::phase::wait_timed_out;
    use quantum_control_core::stats::LoopStats;
    reset();
    // Normal timeouts wake a little late (60 us, then 1 ms exactly: neither is over the 1 ms line), then a 250 us wait that took 6.8 ms: the runner stalled inside the poll.
    wait_timed_out(Duration::from_micros(250), Duration::from_micros(310));
    wait_timed_out(Duration::from_micros(250), Duration::from_micros(1250));
    assert_eq!(summary().wait_overruns(), 0);
    assert_eq!(summary().wait_late_max_us(), 1000.0);
    wait_timed_out(Duration::from_micros(250), Duration::from_micros(6800));
    let s = summary();
    assert_eq!(s.wait_overruns(), 1);
    assert_eq!(s.wait_late_max_us(), 6550.0);
    let v: serde_json::Value = serde_json::from_str(&s.json()).unwrap();
    assert_eq!(v["wait_overruns"], 1);
    assert_eq!(v["wait_late_max_us"], 6550);
    // The loop's own release lateness saw nothing (an empty run), yet the wake metric carries the stall.
    assert_eq!(LoopStats::default().summary(0).wake_max_all_us, 6550.0);
    reset();
    assert_eq!(LoopStats::default().summary(0).wake_max_all_us, 0.0);
}
