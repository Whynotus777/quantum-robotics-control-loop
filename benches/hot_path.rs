//! Cheap micro-benchmarks of the per-cycle work (no external bench framework).
//!
//! ```text
//! cargo bench
//! ```
//!
//! Each case runs a warm-up, then 11 timed batches; the median ns/iteration is
//! reported with the min and max batch. These time the *computation* of one
//! cycle's stages, not the loop's wake-up timing (see `examples/step_response.rs`
//! for that). Numbers depend on the machine and are only a rough guide.

use std::hint::black_box;
use std::time::{Duration, Instant};

use quantum_control_core::controller::{Controller, PdController};
use quantum_control_core::safety::{SafetyConfig, Watchdog};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::stats::LoopStats;
use quantum_control_core::traits::{MotorOutput, SensorInput};

fn bench(name: &str, iters: u64, mut f: impl FnMut()) {
    for _ in 0..iters / 10 {
        f();
    }
    let mut per_iter: Vec<f64> = (0..11)
        .map(|_| {
            let t = Instant::now();
            for _ in 0..iters {
                f();
            }
            t.elapsed().as_nanos() as f64 / iters as f64
        })
        .collect();
    per_iter.sort_by(|a, b| a.total_cmp(b));
    println!(
        "{name:<42} median {:8.1} ns/iter   (min {:.1}, max {:.1})",
        per_iter[5], per_iter[0], per_iter[10]
    );
}

fn main() {
    // `cargo test --all-targets` also runs bench binaries (without `--bench`);
    // only do the timing work under `cargo bench`.
    if !std::env::args().any(|a| a == "--bench") {
        println!("hot_path: skipped (run `cargo bench` to benchmark)");
        return;
    }
    println!("hot-path micro-benchmarks (3 joints unless noted)\n");

    let mut pd = PdController::<3>::uniform(4.0, 0.4);
    let (x, v, t) = ([0.1, 0.2, 0.3], [0.0, 0.1, -0.1], [1.0, -0.5, 0.25]);
    bench("PdController::step", 5_000_000, || {
        black_box(pd.step(black_box(&x), black_box(&v), black_box(&t), 0.002));
    });

    let mut wd = Watchdog::<3>::new(SafetyConfig::default());
    let mut flip = 0.0f64;
    bench("Watchdog::filter (alternating clamp)", 5_000_000, || {
        flip = -flip + 3.0;
        let mut c = [flip, -flip, flip * 0.5];
        black_box(wd.filter(black_box(&mut c)));
    });

    let mut wd = Watchdog::<3>::new(SafetyConfig::default());
    bench("Watchdog::check_sensor + record_cycle", 20_000_000, || {
        black_box(wd.check_sensor(black_box(Duration::from_micros(500))));
        wd.record_cycle(black_box(false));
    });

    let mut stats = LoopStats::with_capacity(2_600_000);
    bench("LoopStats::record (pre-sized Vecs)", 200_000, || {
        stats.record(
            black_box(Duration::from_nanos(300)),
            black_box(Duration::from_nanos(900)),
            Duration::from_micros(2000),
        );
    });

    let plant = shared_plant::<3>(0.02, 0.05);
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant);
    let mut pd = PdController::<3>::uniform(4.0, 0.4);
    let mut wd = Watchdog::<3>::new(SafetyConfig::default());
    bench(
        "one full cycle: read+PD+filter+write (sim)",
        1_000_000,
        || {
            let s = sensor.read().unwrap();
            let mut c = pd.step(&s.values, &s.velocities, &[1.0, -0.5, 0.25], 0.002);
            wd.filter(&mut c);
            motor.write(black_box(&c)).unwrap();
        },
    );
}
