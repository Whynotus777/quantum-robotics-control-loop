//! Ignored test that the readiness timing item judges the real probe: an idle host passes, and the same probe with a competing SCHED_FIFO hog on its CPU (6 ms bursts, 100 ms apart) fails with a worst wake over the 1 ms cutoff. Needs SCHED_FIFO; run by scripts/run_vcan.sh.
#![cfg(target_os = "linux")]

use std::time::{Duration, Instant};

use quantum_control_core::readiness::{timing_row, Verdict};
use quantum_control_core::rt;

/// A priority-99 SCHED_FIFO thread pinned to 'cpu' that spins for 6 ms every 100 ms until 'until'.
fn hog(cpu: usize, until: Instant) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || {
        // SAFETY: the cpu set and sched_param are valid for the calls; both affect only this thread.
        unsafe {
            let mut set: libc::cpu_set_t = std::mem::zeroed();
            libc::CPU_SET(cpu, &mut set);
            libc::sched_setaffinity(0, size_of::<libc::cpu_set_t>(), &set);
            let param = libc::sched_param { sched_priority: 99 };
            assert_eq!(
                libc::sched_setscheduler(0, libc::SCHED_FIFO, &param),
                0,
                "the hog needs SCHED_FIFO"
            );
        }
        std::thread::sleep(Duration::from_millis(150));
        while Instant::now() < until {
            let burst = Instant::now();
            while burst.elapsed() < Duration::from_millis(6) {
                std::hint::spin_loop();
            }
            std::thread::sleep(Duration::from_millis(94));
        }
    })
}

#[test]
#[ignore = "needs SCHED_FIFO and a pinnable CPU; run by scripts/run_vcan.sh"]
fn the_timing_item_passes_an_idle_host_and_fails_one_stalled_by_a_competing_fifo_thread() {
    let granted = rt::enter_once();
    let (Some(cpu), true) = (
        granted.config.cpu,
        granted.fifo.is_ok() && granted.affinity.is_ok(),
    ) else {
        println!(
            "SKIP: SCHED_FIFO or pinning not granted, so a hog cannot be placed on the probe's CPU"
        );
        return;
    };
    // A shared runner can have a noisy second (12 of 1000 late wakes once, against a 1% cutoff): a quiet one within three tries proves the item passes an idle host; the thresholds stay.
    let healthy = (1..=3)
        .map(|try_| {
            let row = timing_row();
            println!("healthy, try {try_}: {:?} {}", row.verdict, row.detail);
            row
        })
        .find(|row| row.verdict == Verdict::Pass);
    assert!(healthy.is_some(), "no idle probe of three passed");
    let hogging = hog(cpu, Instant::now() + Duration::from_millis(1300));
    let stalled = timing_row();
    hogging.join().expect("hog");
    println!(
        "stalled by a SCHED_FIFO hog on cpu {cpu}: {:?} {}",
        stalled.verdict, stalled.detail
    );
    assert_eq!(stalled.verdict, Verdict::Fail, "{}", stalled.detail);
}
