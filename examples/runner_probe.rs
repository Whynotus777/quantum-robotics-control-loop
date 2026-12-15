//! Pre-flight for the vcan stress job: runs the idle 1 kHz probe ([quantum_control_core::hostload::idle_wake_probe], the one the readiness check also uses) for 3 s, prints one runner_probe JSON line, and exits 1 with a "degraded runner" message when the host delays too many wakes, or any one wake too long, to give the 20x demo gate a fair run.
//!
//! The thresholds and what they were measured on are in [quantum_control_core::readiness] (LATE_SHARE_CUTOFF, WAKE_CUTOFF_US).

use std::time::Duration;

use quantum_control_core::readiness::{LATE_SHARE_CUTOFF as CUTOFF, WAKE_CUTOFF_US};
use quantum_control_core::{hostload::idle_wake_probe, rt};

fn main() {
    let s = idle_wake_probe(Duration::from_secs(3));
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
