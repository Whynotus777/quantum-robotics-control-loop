//! Opt-in real-time setup for the loop thread (SCHED_FIFO, mlockall, CPU pinning, stack pre-fault) and an absolute-deadline sleep, each reported individually and degrading to a logged warning without privileges, so one binary runs unchanged on a laptop and on a tuned RT host.
//!
//! [`enter`] changes the calling thread (and memory locking, the whole process) for good: call it on the thread
//! that runs the loop, after any helper threads have been spawned so they keep default scheduling.

use std::fmt;
use std::time::{Duration, Instant};

/// Stack touched before the loop starts, so the hot path never takes a page fault on it.
const STACK_PREFAULT_BYTES: usize = 256 * 1024;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtConfig {
    /// SCHED_FIFO priority, 1 to 99 (the demo default is 80).
    pub priority: i32,
    /// Pin the thread to this CPU.
    pub cpu: Option<usize>,
    /// The pinned CPU is reserved for this thread (isolated, or all other work confined elsewhere), so pin even when
    /// SCHED_FIFO is denied.
    pub isolated: bool,
}

/// What each step of [`enter`] achieved; `Err` holds the OS error, e.g. "Operation not permitted".
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RtOutcome {
    pub config: RtConfig,
    pub fifo: Result<(), String>,
    pub memory_lock: Result<(), String>,
    pub affinity: Result<(), String>,
}

impl RtOutcome {
    /// True only if every requested privilege was granted.
    pub fn fully_granted(&self) -> bool {
        self.fifo.is_ok() && self.memory_lock.is_ok() && self.affinity.is_ok()
    }
}

impl fmt::Display for RtOutcome {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let verdict = |r: &Result<(), String>| match r {
            Ok(()) => "granted".to_string(),
            Err(e) => format!("DENIED ({e})"),
        };
        write!(
            f,
            "SCHED_FIFO {} {}; mlockall {}; ",
            self.config.priority,
            verdict(&self.fifo),
            verdict(&self.memory_lock)
        )?;
        match self.config.cpu {
            Some(cpu) => write!(f, "pin to cpu {cpu} {}", verdict(&self.affinity)),
            None => write!(f, "no cpu pinning requested"),
        }
    }
}

/// Applies `cfg` to the calling thread, pre-faults its stack, logs one structured warning (standard §5) per denied
/// step and returns what was granted. Never fails: the loop runs either way, only with weaker timing guarantees.
///
/// Pinning is skipped when SCHED_FIFO is denied unless the CPU is [`isolated`](RtConfig::isolated): on a CPU that is not isolated, a pinned normal-priority thread
/// cannot migrate away from other work, and measured worse than an unpinned one (see RT.md).
pub fn enter(cfg: &RtConfig) -> RtOutcome {
    let fifo = sys::set_fifo(cfg.priority);
    let affinity = match (cfg.cpu, &fifo) {
        (Some(_), Err(_)) if !cfg.isolated => {
            Err("skipped: pinning without SCHED_FIFO measured worse".to_string())
        }
        (Some(cpu), _) => sys::pin_to_cpu(cpu),
        (None, _) => Ok(()),
    };
    let outcome = RtOutcome {
        config: *cfg,
        fifo,
        memory_lock: sys::lock_memory(),
        affinity,
    };
    prefault_stack();
    for (step, result) in [
        ("sched_fifo", &outcome.fifo),
        ("mlockall", &outcome.memory_lock),
        ("cpu_affinity", &outcome.affinity),
    ] {
        if let Err(error) = result {
            eprintln!(
                r#"{{"ts":{:.3},"level":"warn","component":"control_loop","event":"rt_degraded","step":"{step}","error":{}}}"#,
                crate::report::epoch_s(),
                crate::report::json_str(error)
            );
        }
    }
    outcome
}

#[inline(never)]
fn prefault_stack() {
    let mut stack = [0u8; STACK_PREFAULT_BYTES];
    std::hint::black_box(&mut stack);
}

/// SCHED_FIFO priority of a simulated drive: below the control loop's 80, so a late simulated frame is the sim's own scheduling and the sim never preempts the loop.
pub const SIM_PRIORITY: i32 = 70;

/// Puts the calling thread (and the threads it then spawns) at [SIM_PRIORITY] unless QRCL_SIM_FIFO=0: the in-process simulated drives of the vcan tests are runnable but unscheduled for up to ~10 ms on a busy runner as normal threads, and never late at this priority (A/B run 49555793529: 5 of 90 plain iterations failed, 0 of 90 fifo). A denied priority is ignored.
pub fn enter_sim_thread() {
    if std::env::var("QRCL_SIM_FIFO").as_deref() != Ok("0") {
        let _ = sys::set_fifo(SIM_PRIORITY);
    }
}

/// CPU time the calling thread has consumed (`CLOCK_THREAD_CPUTIME_ID`): time spent blocked or preempted does not
/// count, so differences of it measure compute and stay valid on a loaded host. Zero where unsupported.
#[inline]
pub fn thread_cpu_time() -> Duration {
    sys::thread_cpu_time()
}

/// The highest-numbered CPU this process may run on, a good default for a dedicated loop CPU. On the CI runner, jogs pinned to CPU 0 (worst wake 791 us) were no worse than the stalls of 6 to 7 ms seen earlier, so the earlier 17/20 was runner noise rather than the pin; the last CPU stays the default (worst wake 182 and 429 us).
pub fn default_cpu() -> Option<usize> {
    sys::allowed_cpus().into_iter().max()
}

/// Pins the calling thread to 'cpu'; threads it spawns afterwards inherit the pin (used to keep simulated drives off the loop's CPU).
pub fn pin_current_thread(cpu: usize) -> Result<(), String> {
    sys::pin_to_cpu(cpu)
}

/// The second-highest allowed CPU, a default for the simulated drives so they never share the loop's.
pub fn default_drive_cpu() -> Option<usize> {
    let mut cpus = sys::allowed_cpus();
    cpus.sort_unstable();
    cpus.iter().rev().nth(1).copied()
}

/// Sleeps to `deadline` with `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`, which cannot oversleep by the time
/// spent between computing the wait and starting it, then spins for the last `spin_tail`.
#[inline]
pub fn sleep_until_abs(deadline: Instant, spin_tail: Duration) {
    if let Some(wake) = deadline.checked_sub(spin_tail) {
        let ahead = wake.saturating_duration_since(Instant::now());
        if !ahead.is_zero() {
            sys::sleep_abs(ahead);
        }
    }
    while Instant::now() < deadline {
        std::hint::spin_loop();
    }
}

#[cfg(target_os = "linux")]
mod sys {
    use std::io::Error;
    use std::time::Duration;

    fn check(rc: i32) -> Result<(), String> {
        if rc == 0 {
            Ok(())
        } else {
            Err(Error::last_os_error().to_string())
        }
    }

    pub fn set_fifo(priority: i32) -> Result<(), String> {
        let param = libc::sched_param {
            sched_priority: priority,
        };
        check(unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) })
    }

    /// Locks what is mapped now, and every later mapping too when RLIMIT_MEMLOCK is unlimited: under a finite limit a locked
    /// future would make the next thread spawn or allocation fail, so then only the present pages are locked and that is reported.
    pub fn lock_memory() -> Result<(), String> {
        let mut limit: libc::rlimit = unsafe { std::mem::zeroed() };
        check(unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut limit) })?;
        let unlimited = limit.rlim_cur == libc::RLIM_INFINITY;
        let future = if unlimited { libc::MCL_FUTURE } else { 0 };
        check(unsafe { libc::mlockall(libc::MCL_CURRENT | future) })?;
        if unlimited {
            Ok(())
        } else {
            Err(format!(
                "locked current pages only: RLIMIT_MEMLOCK is {} kB",
                limit.rlim_cur / 1024
            ))
        }
    }

    pub fn pin_to_cpu(cpu: usize) -> Result<(), String> {
        if cpu >= libc::CPU_SETSIZE as usize {
            return Err(format!("cpu {cpu} out of range"));
        }
        let mut set: libc::cpu_set_t = unsafe { std::mem::zeroed() };
        unsafe { libc::CPU_SET(cpu, &mut set) };
        check(unsafe { libc::sched_setaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &set) })
    }

    pub fn allowed_cpus() -> Vec<usize> {
        let mut set: libc::cpu_set_t = unsafe { std::mem::zeroed() };
        if unsafe { libc::sched_getaffinity(0, std::mem::size_of::<libc::cpu_set_t>(), &mut set) }
            != 0
        {
            return Vec::new();
        }
        (0..libc::CPU_SETSIZE as usize)
            .filter(|&cpu| unsafe { libc::CPU_ISSET(cpu, &set) })
            .collect()
    }

    pub fn thread_cpu_time() -> Duration {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) };
        Duration::new(ts.tv_sec as u64, ts.tv_nsec as u32)
    }

    /// Sleeps `ahead` from now on the monotonic clock, which is the clock behind `std::time::Instant`.
    pub fn sleep_abs(ahead: Duration) {
        let mut now = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) };
        let nanos = now.tv_nsec as u64 + u64::from(ahead.subsec_nanos());
        let target = libc::timespec {
            tv_sec: now.tv_sec
                + ahead.as_secs() as libc::time_t
                + (nanos / 1_000_000_000) as libc::time_t,
            tv_nsec: (nanos % 1_000_000_000) as libc::c_long,
        };
        // clock_nanosleep returns the error number itself; retry only when a signal interrupted it.
        while unsafe {
            libc::clock_nanosleep(
                libc::CLOCK_MONOTONIC,
                libc::TIMER_ABSTIME,
                &target,
                std::ptr::null_mut(),
            )
        } == libc::EINTR
        {}
    }
}

#[cfg(not(target_os = "linux"))]
mod sys {
    use std::time::Duration;

    const UNSUPPORTED: &str = "only supported on Linux";

    pub fn set_fifo(_: i32) -> Result<(), String> {
        Err(UNSUPPORTED.into())
    }

    pub fn lock_memory() -> Result<(), String> {
        Err(UNSUPPORTED.into())
    }

    pub fn pin_to_cpu(_: usize) -> Result<(), String> {
        Err(UNSUPPORTED.into())
    }

    pub fn allowed_cpus() -> Vec<usize> {
        Vec::new()
    }

    pub fn sleep_abs(ahead: Duration) {
        std::thread::sleep(ahead);
    }

    pub fn thread_cpu_time() -> Duration {
        Duration::ZERO
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;
    use std::thread;

    #[test]
    fn denied_steps_are_reported_and_never_fatal() {
        // Priority 0 is invalid for SCHED_FIFO, so this fails the same way with or without privileges.
        let outcome = thread::spawn(|| {
            enter(&RtConfig {
                priority: 0,
                cpu: None,
                isolated: false,
            })
        })
        .join()
        .unwrap();
        assert!(outcome.fifo.is_err());
        assert!(!outcome.fully_granted());
        assert!(outcome.to_string().contains("DENIED"), "{outcome}");
    }

    #[test]
    fn pinning_is_skipped_when_fifo_is_denied() {
        let cpu = default_cpu().expect("an allowed cpu");
        let (outcome, before, after) = thread::spawn(move || {
            let before = sys::allowed_cpus();
            (
                enter(&RtConfig {
                    priority: 0,
                    cpu: Some(cpu),
                    isolated: false,
                }),
                before,
                sys::allowed_cpus(),
            )
        })
        .join()
        .unwrap();
        assert!(outcome.affinity.is_err());
        assert_eq!(before, after, "the thread kept its cpu mask");
    }

    #[test]
    fn an_isolated_cpu_is_pinned_even_when_fifo_is_denied() {
        let cpu = default_cpu().expect("an allowed cpu");
        let (outcome, after) = thread::spawn(move || {
            let outcome = enter(&RtConfig {
                priority: 0,
                cpu: Some(cpu),
                isolated: true,
            });
            (outcome, sys::allowed_cpus())
        })
        .join()
        .unwrap();
        assert!(outcome.fifo.is_err() && outcome.affinity.is_ok());
        assert_eq!(after, [cpu]);
    }

    #[test]
    fn pinning_restricts_the_thread_to_one_cpu() {
        let cpu = default_cpu().expect("an allowed cpu");
        let allowed = thread::spawn(move || {
            sys::pin_to_cpu(cpu).unwrap();
            sys::allowed_cpus()
        })
        .join()
        .unwrap();
        assert_eq!(allowed, [cpu]);
        assert!(sys::pin_to_cpu(1 << 20).is_err(), "out-of-range cpu");
    }

    #[test]
    fn the_absolute_sleep_wakes_at_the_deadline_and_not_before() {
        for ahead in [Duration::from_millis(3), Duration::from_micros(700)] {
            let deadline = Instant::now() + ahead;
            sleep_until_abs(deadline, Duration::from_micros(100));
            let late = Instant::now().saturating_duration_since(deadline);
            assert!(
                Instant::now() >= deadline && late < Duration::from_millis(20),
                "{late:?}"
            );
        }
    }

    #[test]
    fn thread_cpu_time_counts_work_but_not_sleep() {
        let (t0, w0) = (thread_cpu_time(), Instant::now());
        thread::sleep(Duration::from_millis(50));
        let slept = thread_cpu_time() - t0;
        assert!(
            slept < Duration::from_millis(10),
            "sleeping used {slept:?} of cpu"
        );
        while w0.elapsed() < Duration::from_millis(80) {
            std::hint::spin_loop();
        }
        let worked = thread_cpu_time() - t0;
        assert!(
            worked > Duration::from_millis(5),
            "spinning used only {worked:?} of cpu"
        );
    }

    #[test]
    fn a_deadline_in_the_past_returns_at_once() {
        let start = Instant::now();
        sleep_until_abs(start - Duration::from_millis(5), Duration::from_micros(100));
        assert!(start.elapsed() < Duration::from_millis(5));
    }
}

/// Tries real-time setup once on each thread that runs a wall-clock loop: SCHED_FIFO, mlockall and, for the first such thread in the process, pinning to the default CPU while no other live thread holds it (loops sharing one CPU at FIFO priority would starve each other; the pin is released when its thread ends). A refusal is logged once per process by [enter] and the loop carries on with normal scheduling; the first thread's outcome is also logged once as an rt_status line saying whether real-time was granted. Later calls on a thread return its first outcome without touching the OS again.
pub fn enter_once() -> RtOutcome {
    use std::cell::{Cell, OnceCell};
    use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
    use std::sync::OnceLock;

    /// The process's one CPU pin, held by the thread that took it until that thread ends, so a later thread (the next test, the next stage) can take it again.
    static CPU_CLAIMED: AtomicBool = AtomicBool::new(false);
    struct Claim;
    impl Drop for Claim {
        fn drop(&mut self) {
            CPU_CLAIMED.store(false, SeqCst);
        }
    }
    thread_local! {
        static THIS_THREAD: OnceCell<RtOutcome> = const { OnceCell::new() };
        static HELD: Cell<Option<Claim>> = const { Cell::new(None) };
    }
    static PROCESS: OnceLock<RtOutcome> = OnceLock::new();

    THIS_THREAD.with(|cell| {
        cell.get_or_init(|| {
            // A refused SCHED_FIFO is refused for every thread of the process: do not ask or log again.
            if let Some(first) = PROCESS.get().filter(|f| f.fifo.is_err()) {
                // Its CPU claim belongs to the first thread alone.
                let mut outcome = first.clone();
                outcome.config.cpu = None;
                return outcome;
            }
            let cpu = if CPU_CLAIMED.swap(true, SeqCst) {
                None
            } else {
                HELD.set(Some(Claim));
                // QRCL_RT_CPU overrides the pin for experiments: a CPU number, or none to leave the thread unpinned.
                match std::env::var("QRCL_RT_CPU").as_deref() {
                    Ok("none") => None,
                    Ok(n) => n.parse().ok().or_else(default_cpu),
                    Err(_) => default_cpu(),
                }
            };
            let outcome = enter(&RtConfig {
                priority: 80,
                cpu,
                isolated: false,
            });
            PROCESS.get_or_init(|| {
                eprintln!(
                    r#"{{"ts":{:.3},"level":"info","component":"control_loop","event":"rt_status","rt_granted":{},"sched_fifo":{},"mlockall":{},"cpu_affinity":{},"pinned_cpu":{}}}"#,
                    crate::report::epoch_s(),
                    outcome.fully_granted(),
                    outcome.fifo.is_ok(),
                    outcome.memory_lock.is_ok(),
                    outcome.affinity.is_ok(),
                    outcome
                        .config
                        .cpu
                        .filter(|_| outcome.affinity.is_ok())
                        .map_or("null".to_string(), |c| c.to_string())
                );
                outcome.clone()
            });
            outcome
        })
        .clone()
    })
}
