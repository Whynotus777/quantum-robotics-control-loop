//! Runs the real loop on a simulated joint and measures rise time, overshoot and settling from the recorded trace, giving a quantitative check of controller gains.
//!
//! ```text
//! cargo run --release --example step_response
//! cargo run --release --example step_response -- --hz 1000 --seconds 2 --target 0.5 --jsonl /tmp/step.jsonl
//! ```
//!
//! Everything printed is measured from the run; nothing is hard-coded.

use std::time::{Duration, Instant};

use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::traits::{IoError, Sample, SensorInput};
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

/// Sensor wrapper that records every sample the loop reads.
struct Recorder<S> {
    inner: S,
    trace: Vec<(Instant, f64)>,
}

impl<S: SensorInput<1>> SensorInput<1> for Recorder<S> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let s = self.inner.read()?;
        self.trace.push((s.captured_at, s.values[0]));
        Ok(s)
    }
}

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
    let seconds: f64 = arg(&args, "--seconds", 2.0);
    let target: f64 = arg(&args, "--target", 1.0);
    let jsonl: Option<String> = args
        .iter()
        .position(|a| a == "--jsonl")
        .and_then(|i| args.get(i + 1))
        .cloned();
    let step_at = 0.2; // seconds after the loop starts

    let plant = shared_plant::<1>(0.02, 0.05);
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = Recorder {
        inner: SimSensor::new(plant),
        trace: Vec::with_capacity((hz * seconds) as usize + 8),
    };
    let mut controller = PdController::<1>::uniform(4.0, 0.4);
    let mut watchdog = Watchdog::<1>::new(SafetyConfig::default());
    let mut setpoint = |t: Duration| {
        if t.as_secs_f64() < step_at {
            [0.0]
        } else {
            [target]
        }
    };
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_secs_f64(seconds),
        ..Default::default()
    };

    println!("Step response: 1 joint, PD kp=4.0 kd=0.4, plant J=0.02 b=0.05");
    println!("loop {hz} Hz for {seconds} s; target steps 0 -> {target} at t = {step_at} s\n");

    let t0 = Instant::now();
    let (report, _cmd, _pos) = run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut controller,
        &mut watchdog,
        &mut setpoint,
        &StopFlag::new(),
    );

    // Trace as (seconds since loop start, position).
    let trace: Vec<(f64, f64)> = sensor
        .trace
        .iter()
        .map(|(t, x)| (t.saturating_duration_since(t0).as_secs_f64(), *x))
        .collect();

    // Table: position at fixed times.
    println!("  t [s]   position   target");
    let mut next = 0.0;
    for &(t, x) in &trace {
        if t >= next {
            let tgt = if t < step_at { 0.0 } else { target };
            println!("  {t:5.2}   {x:8.4}   {tgt:6.3}");
            next += 0.1;
        }
    }

    plot(&trace, target, step_at);

    // Metrics, measured from the trace (after the step).
    let after: Vec<(f64, f64)> = trace
        .iter()
        .copied()
        .filter(|&(t, _)| t >= step_at)
        .collect();
    let tail = &after[after.len() - (after.len() / 10).max(1)..];
    let final_value = tail.iter().map(|p| p.1).sum::<f64>() / tail.len() as f64;
    let first_cross = |frac: f64| {
        after
            .iter()
            .find(|p| p.1 >= frac * target)
            .map(|p| p.0 - step_at)
    };
    let peak = after.iter().map(|p| p.1).fold(f64::MIN, f64::max);
    let band = 0.02 * target.abs();
    let settle = after
        .iter()
        .rev()
        .find(|p| (p.1 - target).abs() > band)
        .map(|p| p.0 - step_at)
        .unwrap_or(0.0);

    println!(
        "\nResponse metrics (from {} recorded samples):",
        trace.len()
    );
    match (first_cross(0.1), first_cross(0.9)) {
        (Some(a), Some(b)) => println!("  rise time 10-90%   : {:.0} ms", (b - a) * 1000.0),
        _ => println!("  rise time 10-90%   : not reached"),
    }
    println!(
        "  peak overshoot     : {:.2} %",
        ((peak - target) / target * 100.0).max(0.0)
    );
    println!("  settling time (2%) : {:.0} ms", settle * 1000.0);
    println!(
        "  final value        : {final_value:.4}  (steady-state error {:.4})",
        target - final_value
    );

    println!("\nLoop timing and safety (this machine, normal scheduler):");
    println!("{}", report.summary);
    report
        .publish("step_response", jsonl.as_deref(), cfg.period())
        .expect("write --jsonl");
    println!(
        "achieved rate     : {:.2} Hz   deadline misses: {}   clamped cycles: {}",
        report.achieved_hz, report.deadline_misses, report.clamps
    );
    println!("safety state      : {:?}", report.final_safety);
}

/// Tiny ASCII plot of position vs time, with the target marked by `-`.
fn plot(trace: &[(f64, f64)], target: f64, step_at: f64) {
    const W: usize = 64;
    const H: usize = 12;
    let t_end = trace.last().map(|p| p.0).unwrap_or(1.0).max(1e-9);
    let top = trace.iter().map(|p| p.1).fold(target, f64::max).max(1e-9);
    let mut grid = vec![vec![' '; W]; H];
    let row = |v: f64| ((1.0 - (v / top).clamp(0.0, 1.0)) * (H - 1) as f64).round() as usize;
    for (c, cell) in grid[row(target)].iter_mut().enumerate() {
        if c as f64 / W as f64 * t_end >= step_at {
            *cell = '-';
        }
    }
    for &(t, x) in trace {
        let c = ((t / t_end) * (W - 1) as f64).round() as usize;
        grid[row(x)][c.min(W - 1)] = '*';
    }
    println!("\nposition (top = {top:.2}), time 0..{t_end:.1} s, '-' = target:");
    for line in grid {
        println!("  |{}", line.into_iter().collect::<String>());
    }
    println!("  +{}", "-".repeat(W));
}
