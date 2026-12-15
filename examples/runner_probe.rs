//! Pre-flight for the vcan stress job: runs an idle 1 kHz loop for 3 s, prints one runner_probe JSON line, and exits 1 with a "degraded runner" message when the host delays too many wakes, or any one wake too long, to give the 20x demo gate a fair run.
//!
//! The measure is the share of cycles that woke more than 10 us late (lateness buckets 1.. of the loop report), the same histogram the jog_host lines carry. Measured on hosted runners: 0.006% (13 of ~109k cycles over 60 jogs; 24 of ~437k over 240 jogs), 0.012% and 0.44% (480 of ~109k) on runners whose 20x gate passed, against 3.5% (3746 of ~106k) on the runner whose gate failed 7 of 20. The cutoff of 1% sits 2.3x above the worst good runner and 3.5x below the bad one.

use std::time::Duration;

use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::traits::{IoError, Sample, SensorInput};
use quantum_control_core::{rt, run_loop, LoopConfig, PdController, StopFlag, Watchdog};

const CUTOFF: f64 = 0.01;
/// How long each cycle's idle wait lasts: the jog's own per-read wait (0.25 / hz).
const WAIT: Duration = Duration::from_micros(250);

/// A sensor that waits in ppoll like the CAN read does, so a wake past that timeout shows in the same wake metric the jog reports.
struct PolledSensor<S>(S);

impl<S: SensorInput<1>> SensorInput<1> for PolledSensor<S> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: WAIT.subsec_nanos() as libc::c_long,
        };
        let started = std::time::Instant::now();
        // SAFETY: no descriptors are polled (nfds is zero), 'ts' is valid for the call and no signal mask changes.
        unsafe { libc::ppoll(std::ptr::null_mut(), 0, &ts, std::ptr::null()) };
        quantum_control_core::phase::wait_timed_out(WAIT, started.elapsed());
        self.0.read()
    }
}
/// The worst single wake (us) a runner may show. Measured on 13 demo jobs (Dec 14-15, 2026): the two whose jogs then stopped on DeadlineMisses or StaleSensor probed 2610 and 1980 us, all eleven clean ones 0-226 us; the share cutoff accepted all thirteen. 1 ms sits 4.4x above the worst clean runner and 2x below the better bad one.
const WAKE_CUTOFF_US: f64 = 1000.0;

fn main() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let cfg = LoopConfig {
        hz: 1000.0,
        duration: Duration::from_secs(3),
        ..Default::default()
    };
    let (report, ..) = run_loop(
        &cfg,
        &mut PolledSensor(SimSensor::new(plant.clone())),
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
        r#"{{"event":"runner_probe","cycles":{},"late_cycles":{late},"late_share":{share:.5},"cutoff":{CUTOFF},"wake_cutoff_us":{WAKE_CUTOFF_US},"wake_max_us":{:.0},"rt_granted":{rt_granted}}}"#,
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
    if s.wake_max_all_us > WAKE_CUTOFF_US {
        eprintln!("::error::degraded runner: an idle 1 kHz wake ran {:.0} us late against a {WAKE_CUTOFF_US:.0} us cutoff ({late} of {} cycles over 10 us late); re-run the job to get another runner", s.wake_max_all_us, s.cycles);
        std::process::exit(1);
    }
}
