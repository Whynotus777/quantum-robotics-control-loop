//! Pre-flight for the vcan stress job: runs an idle 1 kHz loop for 3 s, prints one runner_probe JSON line, and exits 1 with a "degraded runner" message when the host delays too many wakes to give the 20x demo gate a fair run.
//!
//! The measure is the share of cycles that woke more than 10 us late (lateness buckets 1.. of the loop report), the same histogram the jog_host lines carry. Measured on hosted runners: 0.006% (13 of ~109k cycles over 60 jogs; 24 of ~437k over 240 jogs), 0.012% and 0.44% (480 of ~109k) on runners whose 20x gate passed, against 3.5% (3746 of ~106k) on the runner whose gate failed 7 of 20. The cutoff of 1% sits 2.3x above the worst good runner and 3.5x below the bad one.

use std::time::Duration;

use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::{rt, run_loop, LoopConfig, PdController, StopFlag, Watchdog};

const CUTOFF: f64 = 0.01;

fn main() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let cfg = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_secs(3),
        ..Default::default()
    };
    let (report, ..) = run_loop(
        &cfg,
        &mut SimSensor::new(plant.clone()),
        &mut SharedMotor(plant),
        &mut PdController::<1>::uniform(1.0, 0.1),
        &mut Watchdog::new(Default::default()),
        &mut |_| [0.0],
        &StopFlag::new(),
    );
    let s = &report.summary;
    let late: u64 = s.lateness[1..].iter().sum();
    let share = late as f64 / s.cycles as f64;
    let rt_granted = rt::enter_once().fifo.is_ok();
    println!(
        r#"{{"event":"runner_probe","cycles":{},"late_cycles":{late},"late_share":{share:.5},"cutoff":{CUTOFF},"wake_max_us":{:.0},"rt_granted":{rt_granted}}}"#,
        s.cycles, s.wake_max_all_us
    );
    if !rt_granted {
        eprintln!("::error::runner pre-flight: SCHED_FIFO was not granted");
        std::process::exit(1);
    }
    if share > CUTOFF {
        eprintln!("::error::degraded runner: {late} of {} idle 1 kHz cycles woke over 10 us late ({:.2}% against a {:.0}% cutoff), worst wake {:.0} us; re-run the job to get another runner", s.cycles, share * 100.0, CUTOFF * 100.0, s.wake_max_all_us);
        std::process::exit(1);
    }
}
