//! The loop's source of time and waiting behind one trait, so production reads the system clock and a deterministic simulation substitutes virtual time without any other difference in the loop's code path.

use std::sync::{Arc, Mutex};

use std::time::{Duration, Instant};

/// Where the fixed-rate loop gets "now" and how it waits for its next release.
pub trait Clock {
    fn now(&self) -> Instant;
    /// Returns once `deadline` has been reached, spinning the last `spin_tail` if it really waits.
    fn sleep_until(&self, deadline: Instant, spin_tail: Duration);
    /// True only for the system clock, whose loop thread runs in wall-clock time and should ask the OS for real-time scheduling.
    fn wall_clock(&self) -> bool {
        false
    }
}

/// 'at' as nanoseconds on CLOCK_MONOTONIC, the clock every process on a host shares: how a line in one process's log names an instant in another's (0 where there is no such clock).
pub fn mono_ns(at: Instant) -> u64 {
    #[cfg(target_os = "linux")]
    {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ts` is a valid timespec for the call.
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        let now = ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64;
        now.saturating_sub(Instant::now().saturating_duration_since(at).as_nanos() as u64)
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = at;
        0
    }
}

/// The monotonic system clock; `absolute` waits with `clock_nanosleep(TIMER_ABSTIME)` instead of a relative sleep.
#[derive(Debug, Clone, Copy, Default)]
pub struct SystemClock {
    pub absolute: bool,
}

impl Clock for SystemClock {
    #[inline]
    fn now(&self) -> Instant {
        Instant::now()
    }

    #[inline]
    fn sleep_until(&self, deadline: Instant, spin_tail: Duration) {
        if self.absolute {
            crate::rt::sleep_until_abs(deadline, spin_tail);
        } else {
            crate::loop_rt::sleep_until(deadline, spin_tail);
        }
    }

    fn wall_clock(&self) -> bool {
        true
    }
}

/// A clock that moves only when the loop waits for its next release (it jumps straight to the deadline) or when something calls `advance`, so a loop runs in virtual time with no dependence on host load. Clone it to share one time with the plant and with a controller that simulates slow ticks.
#[derive(Clone)]
pub struct VirtualClock(Arc<Mutex<Instant>>);

impl VirtualClock {
    pub fn new() -> Self {
        Self(Arc::new(Mutex::new(Instant::now())))
    }

    /// The shared time, for a plant that integrates on it.
    pub fn shared(&self) -> Arc<Mutex<Instant>> {
        self.0.clone()
    }

    /// Moves time forward by `by`, as a slow controller or a stall does.
    pub fn advance(&self, by: Duration) {
        {
            let mut t = self.0.lock().expect("clock poisoned");
            *t += by;
        }
    }
}

impl Default for VirtualClock {
    fn default() -> Self {
        Self::new()
    }
}

impl Clock for VirtualClock {
    fn now(&self) -> Instant {
        *self.0.lock().expect("clock poisoned")
    }

    fn sleep_until(&self, deadline: Instant, _spin_tail: Duration) {
        if *self.0.lock().expect("clock poisoned") < deadline {
            *self.0.lock().expect("clock poisoned") = deadline;
        }
    }
}
