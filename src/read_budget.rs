//! A per-cycle sensor read budget: the reads of one cycle stop at a fixed point inside the period, so a drive whose replies keep trickling in costs the cycle stale data (which the stale-feedback limit turns into a safe stop) instead of overrunning the deadline.

use std::time::Duration;

use crate::clock::Clock;
use crate::traits::{IoError, Sample, SensorInput};

/// The share of the period the reads may use. Measured on 180 CI jogs at 1 kHz (de1db2b): the worst send was 123 us and the worst compute 84 us per cycle, and 99.97% of wakes were under 200 us late. 1000 - 123 - 84 - 200 = 593 us, so 0.59 of the period: a cycle that wakes up to 200 us late still sends its command before the next release.
pub const READ_SHARE: f64 = 0.59;

/// Consecutive cycles without fresh feedback that stop the loop, for a drive that reports every cycle: the overrun watchdog stops after more than 5 consecutive misses (max_consecutive_overruns), so 5 stale cycles stop it no later than a stall of the same length does today.
pub const STALE_CYCLES: u32 = 5;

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
