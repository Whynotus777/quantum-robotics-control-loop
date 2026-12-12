//! Long-run soak of the real loop that histograms wake-up jitter and lists the worst cycles, showing whether timing holds over minutes and when outliers occur.
//!
//! ```text
//! cargo run --release --example jitter_soak -- --seconds 60 [--hz 500] [--spin-us 100] [--jsonl PATH]
//! ```
//!
//! Runs 3 simulated joints under PD control. Exits non-zero if the loop e-stopped.

use std::time::Duration;

use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

fn arg<T: std::str::FromStr>(args: &[String], name: &str, default: T) -> T {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let hz: f64 = arg(&args, "--hz", 500.0);
    let seconds: f64 = arg(&args, "--seconds", 10.0);
    let spin_us: u64 = arg(&args, "--spin-us", 100);
    let jsonl: Option<String> = args
        .iter()
        .position(|a| a == "--jsonl")
        .and_then(|i| args.get(i + 1))
        .cloned();

    let plant = shared_plant::<3>(0.02, 0.05);
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant);
    let mut pd = PdController::<3>::uniform(4.0, 0.4);
    let mut wd = Watchdog::<3>::new(SafetyConfig::default());
    let mut setpoint = |t: Duration| {
        let phase = t.as_secs_f64();
        [0.5 * phase.sin(), -0.3 * (0.7 * phase).sin(), 0.2]
    };
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_secs_f64(seconds),
        spin_tail: Duration::from_micros(spin_us),
        ..Default::default()
    };

    println!("jitter soak: {hz} Hz for {seconds} s, spin tail {spin_us} us");
    let (report, ..) = run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut pd,
        &mut wd,
        &mut setpoint,
        &StopFlag::new(),
    );
    println!("{}", report.summary);
    report
        .publish("soak", jsonl.as_deref(), cfg.period())
        .expect("write --jsonl");
    println!(
        "achieved rate     : {:.3} Hz   deadline misses: {}   safety: {:?}",
        report.achieved_hz, report.deadline_misses, report.final_safety
    );

    let period_us = cfg.period().as_secs_f64() * 1e6;
    let edges_us = [1.0, 10.0, 100.0, 1000.0, period_us];
    let mut counts = [0u64; 6];
    for &j in &report.stats.jitter_ns {
        let us = j as f64 / 1000.0;
        counts[edges_us.iter().position(|&e| us <= e).unwrap_or(5)] += 1;
    }
    println!(
        "\nwake-up jitter histogram ({} cycles):",
        report.stats.cycles
    );
    let labels = [
        "<= 1 us",
        "<= 10 us",
        "<= 100 us",
        "<= 1 ms",
        "<= 1 period",
        "> 1 period",
    ];
    for (label, n) in labels.iter().zip(counts) {
        let pct = 100.0 * n as f64 / report.stats.cycles.max(1) as f64;
        println!("  {label:<12} {n:>9}  {pct:7.3} %");
    }

    let mut worst: Vec<(usize, u64)> = report.stats.jitter_ns.iter().copied().enumerate().collect();
    worst.sort_by_key(|&(_, j)| std::cmp::Reverse(j));
    println!("\nworst 5 cycles (time into run, jitter):");
    for (k, j) in worst.into_iter().take(5) {
        println!(
            "  t = {:8.3} s   {:9.1} us",
            k as f64 / hz,
            j as f64 / 1000.0
        );
    }

    if report.estop_reason.is_some() {
        std::process::exit(1);
    }
}
