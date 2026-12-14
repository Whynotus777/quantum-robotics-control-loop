//! A per-cycle sensor read budget, and the stale-feedback limit that goes with it, derived from how often the drive reports: the reads of one cycle stop at a fixed point inside the period, so a drive whose replies keep trickling in costs the cycle stale data (which the stale-feedback limit turns into a safe stop) instead of overrunning the deadline.

use std::time::{Duration, Instant};

use crate::clock::Clock;
use crate::traits::{IoError, Sample, SensorInput};

/// How late a wake may be and still leave the cycle its send, compute and the rest of the period.
pub const WAKE_MARGIN: Duration = Duration::from_micros(200);

/// The share of the period the reads may use. Measured on 180 CI jogs at 1 kHz (de1db2b): the worst send was 123 us and the worst compute 84 us per cycle, and 99.97% of wakes were under 200 us late. 1000 - 123 - 84 - 200 = 593 us, so 0.59 of the period: a cycle that wakes up to 200 us late still sends its command before the next release.
pub const READ_SHARE: f64 = 0.59;

/// Consecutive loop cycles without fresh feedback that stop a drive reporting every cycle: the overrun watchdog stops after more than 5 consecutive misses (max_consecutive_overruns), so 5 stale cycles (5 ms at 1 kHz) stop it no later than a stall of the same length does.
pub const STALE_CYCLES: u32 = 5;
/// The slowest feedback period the jog is built for (an ODrive's default, 10 ms); a slower or unmeasured drive is treated as this one, which is today's fixed limit.
pub const SLOWEST_FEEDBACK: Duration = Duration::from_millis(10);
/// Missed feedback periods that stop a drive: three, so one lost or late frame never stops a working drive.
pub const STALE_PERIODS: u32 = 3;

/// How long feedback may be silent before the loop stops: the longer of STALE_CYCLES loop periods (the fast-drive stop, never slower than the overrun watchdog) and STALE_PERIODS feedback periods (a slow drive is not stopped while it reports normally). 'feedback' is the drive's measured period, None when it could not be measured; either way it counts as at most SLOWEST_FEEDBACK, so the limit never exceeds 30 ms.
pub fn stale_limit(loop_period: Duration, feedback: Option<Duration>) -> Duration {
    let feedback = feedback.unwrap_or(SLOWEST_FEEDBACK).min(SLOWEST_FEEDBACK);
    (loop_period * STALE_CYCLES).max(feedback * STALE_PERIODS)
}

/// Measures a drive's feedback period from the times its fresh frames arrived: the median gap, so one late frame does not move it.
#[derive(Default)]
pub struct FeedbackPeriod {
    last: Option<Instant>,
    gaps: [Duration; Self::KEEP],
    seen: usize,
}

impl FeedbackPeriod {
    const KEEP: usize = 16;
    /// Gaps needed before the median is trusted.
    const MIN: usize = 8;

    /// One read's frame time ('captured_at'); a repeat of the previous one is not a new frame.
    pub fn observe(&mut self, captured_at: Instant) {
        if let Some(last) = self.last.filter(|l| *l != captured_at) {
            if self.seen < Self::KEEP {
                self.gaps[self.seen] = captured_at.saturating_duration_since(last);
                self.seen += 1;
            }
        }
        self.last = Some(captured_at);
    }

    /// The median gap, once enough frames were seen.
    pub fn period(&self) -> Option<Duration> {
        let mut gaps = self.gaps;
        let gaps = &mut gaps[..self.seen];
        gaps.sort_unstable();
        (self.seen >= Self::MIN).then(|| gaps[self.seen / 2])
    }
}

/// Reads 'inner' up to 'reads' times per cycle, until a read brings nothing new, and starts no read that could end past 'budget' after the first began ('per_read' is the longest one read may wait).
pub struct Budgeted<S, K> {
    pub inner: S,
    pub clock: K,
    pub budget: Duration,
    pub per_read: Duration,
    pub reads: usize,
}

impl<S: SensorInput<N>, K: Clock, const N: usize> SensorInput<N> for Budgeted<S, K> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let start = self.clock.now();
        let mut last = self.inner.read();
        for _ in 1..self.reads {
            if self.clock.now().saturating_duration_since(start) + self.per_read > self.budget {
                break;
            }
            match (&last, self.inner.read()) {
                (Ok(a), Ok(b)) if a.sequence == b.sequence => break,
                (_, Ok(b)) => last = Ok(b),
                _ => break,
            }
        }
        last
    }
}
