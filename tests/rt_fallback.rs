//! Real-time setup asked for at loop start is tried once, and when the OS refuses it (no privilege) the loop still runs and reports normally; the release-lateness histogram and per-stage costs reach the loop report.
use std::time::Duration;

use quantum_control_core::rt;
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::stats::lateness_bucket;
use quantum_control_core::{run_loop, LoopConfig, StopFlag};

fn run(cycles_s: f64) -> quantum_control_core::LoopReport {
    let plant = shared_plant::<1>(0.02, 0.05);
    let cfg = LoopConfig {
        hz: 500.0,
        duration: Duration::from_secs_f64(cycles_s),
        ..Default::default()
    };
    run_loop(
        &cfg,
        &mut SimSensor::new(plant.clone()),
        &mut SharedMotor(plant),
        &mut quantum_control_core::PdController::<1>::uniform(1.0, 0.1),
        &mut quantum_control_core::Watchdog::new(Default::default()),
        &mut |_| [0.0],
        &StopFlag::new(),
    )
    .0
}

#[test]
fn real_time_setup_is_tried_once_and_a_refusal_does_not_stop_the_loop() {
    let first = rt::enter_once();
    let second = rt::enter_once();
    assert_eq!(first, second, "the second call repeats the first outcome");
    let report = run(0.2);
    assert!(report.summary.cycles > 50, "{}", report.summary);
}

#[test]
fn every_loop_thread_gets_its_own_setup_and_only_one_claims_the_cpu() {
    // All four stay alive until every one has asked, so none can inherit a pin a finished thread released.
    let alive = std::sync::Arc::new(std::sync::Barrier::new(4));
    let outcomes: Vec<_> = (0..4)
        .map(|_| {
            let alive = alive.clone();
            std::thread::spawn(move || {
                let both = (rt::enter_once(), rt::enter_once());
                alive.wait();
                both
            })
        })
        .collect::<Vec<_>>()
        .into_iter()
        .map(|h| h.join().expect("a loop thread must not panic on a refusal"))
        .collect();
    assert!(
        outcomes.iter().all(|(a, b)| a == b),
        "a thread repeats its own outcome"
    );
    let pinned = outcomes
        .iter()
        .filter(|(a, _)| a.config.cpu.is_some())
        .count();
    assert!(pinned <= 1, "{pinned} threads asked for the same CPU");
}

#[test]
fn the_lateness_histogram_counts_every_cycle_and_the_stage_costs_are_recorded() {
    let report = run(0.4);
    let s = &report.summary;
    // The histogram counts from cycle 0; only the percentiles skip the 50 warmup cycles.
    assert_eq!(s.lateness.iter().sum::<u64>(), s.cycles, "{s}");
    assert!(s.wake_max_all_us >= s.jitter_max_us);
    assert!(s.stage_max_us.iter().all(|&m| m >= 0.0));
    assert!(s.stage_mean_us.iter().sum::<f64>() > 0.0, "{s}");
    let line = report.to_jsonl("test", &quantum_control_core::report::HostInfo::detect());
    let v: serde_json::Value = serde_json::from_str(&line).unwrap();
    assert_eq!(v["lateness_hist"].as_array().map(Vec::len), Some(5));
    assert_eq!(v["lateness_edges_ns"].as_array().map(Vec::len), Some(4));
    assert!(
        v["deadline_misses"].is_u64(),
        "the miss counter is on the report"
    );
    assert_eq!(v["stage_mean_us"].as_array().map(Vec::len), Some(3));
}

#[test]
fn lateness_buckets_split_at_their_edges() {
    let got: Vec<usize> = [0, 10_000, 10_001, 50_000, 200_000, 1_000_000, 1_000_001]
        .iter()
        .map(|&ns| lateness_bucket(ns))
        .collect();
    assert_eq!(got, [0, 0, 1, 1, 2, 3, 4]);
}

#[test]
fn the_host_load_line_carries_per_cpu_steal_softirq_and_net_rx_as_json() {
    use quantum_control_core::hostload::HostLoad;
    let (Some(before), Some(after)) = (HostLoad::now(), HostLoad::now()) else {
        return; // no /proc on this host
    };
    let summary = run(0.2).summary;
    let line = after.jog_line(
        &before,
        &summary,
        &quantum_control_core::phase::summary(),
        Some(3),
        true,
        None,
    );
    let v: serde_json::Value = serde_json::from_str(&line).unwrap();
    let cpus = v["steal_ticks"].as_array().unwrap().len();
    assert!(cpus >= 1);
    assert_eq!(v["softirq_ticks"].as_array().unwrap().len(), cpus);
    assert_eq!(v["net_rx"].as_array().unwrap().len(), cpus);
    assert_eq!(v["pinned_cpu"], 3);
    assert!(v["stop"].is_null(), "{line}");
    assert_eq!(
        v["phases"]["edges_us"].as_array().unwrap().len(),
        3,
        "{line}"
    );
    assert!(v["involuntary_switches"].is_u64(), "{line}");
    assert!(
        v["thread_run_delay_us"].is_u64() || v["thread_run_delay_us"].is_null(),
        "{line}"
    );
}
