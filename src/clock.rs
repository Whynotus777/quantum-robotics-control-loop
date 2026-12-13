//! The loop's source of time and waiting behind one trait, so production reads the system clock and a deterministic simulation substitutes virtual time without any other difference in the loop's code path.

use std::time::{Duration, Instant};

/// Where the fixed-rate loop gets "now" and how it waits for its next release.
pub trait Clock {
    fn now(&self) -> Instant;
    /// Returns once `deadline` has been reached, spinning the last `spin_tail` if it really waits.
    fn sleep_until(&self, deadline: Instant, spin_tail: Duration);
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
}
