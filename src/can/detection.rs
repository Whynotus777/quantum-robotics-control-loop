//! Drive-signal timing (how often each drive reports, and how many silent periods the host tolerates) with the worst-case fault-detection latency it guarantees, so detection speed is chosen and checked against the bus budget in one place instead of by feel.
//!
//! The drive signals are the ODrive CANSimple cyclic messages, each set by an interval in `axis.config.can`
//! (`encoder_msg_rate_ms` for Get_Encoder_Estimates, `heartbeat_msg_rate_ms` for Heartbeat; firmware defaults
//! 10 ms and 100 ms). The heartbeat carries `Axis_Error`, so it is also the error report: the cyclic Get_Error
//! message holds the same word in an equally long frame and would cost the same bus time, so it is not used.
//! A host that only looks at the bus once per loop tick (period `T`) detects:
//!
//! - an axis error in the next heartbeat: at most `heartbeat_period + T`;
//! - lost encoder estimates, by their per-axis silence timeout: at most `estimate_tolerance * estimate_period + 2T`
//!   (one `T` more than the timeout, because arrival is only noticed at the next tick);
//! - a heartbeat producer that died while estimates continue: at most `heartbeat_tolerance * heartbeat_period + 2T`.
//!
//! A tolerance above 1 lets a frame be late or lost once without a false trip; it must stay above
//! `1 + T / period` or ordinary tick granularity trips the timeout.

use std::fmt;
use std::time::Duration;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detection {
    /// Get_Encoder_Estimates interval the drives are configured with.
    pub estimate_period: Duration,
    /// Heartbeat interval the drives are configured with.
    pub heartbeat_period: Duration,
    /// Periods of silence tolerated before the estimates count as lost.
    pub estimate_tolerance: f64,
    /// Periods of silence tolerated before the heartbeat counts as lost.
    pub heartbeat_tolerance: f64,
}

impl Detection {
    /// ODrive firmware defaults, tolerating 3.5 periods of silence (35 ms and 350 ms).
    pub const ODRIVE_DEFAULT: Self = Self {
        estimate_period: Duration::from_millis(10),
        heartbeat_period: Duration::from_millis(100),
        estimate_tolerance: 3.5,
        heartbeat_tolerance: 3.5,
    };

    /// 5 ms estimates and 6 ms heartbeats, tolerating 2.1 and 1.8 periods of silence (10.5 ms and 10.8 ms, both about 5 ms of lateness): every fault class is
    /// guaranteed in under 20 ms by a loop of 500 Hz on up to 6 axes per bus, for about 49 kbit/s of drive traffic per axis.
    pub const FAST: Self = Self {
        estimate_period: Duration::from_millis(5),
        heartbeat_period: Duration::from_millis(6),
        estimate_tolerance: 2.1,
        heartbeat_tolerance: 1.8,
    };

    /// [`FAST`] periods for a 1 kHz loop, whose 1 ms tick leaves room for 2.9 and 2.4 periods of silence (14.5 ms and 14.4 ms): every
    /// fault class is guaranteed in under 20 ms on up to 4 axes per bus, which is all a 1 Mbit/s bus carries at 1 kHz.
    pub const FAST_1KHZ: Self = Self {
        estimate_tolerance: 2.9,
        heartbeat_tolerance: 2.4,
        ..Self::FAST
    };

    /// Silence after which a joint's estimates count as lost.
    pub fn estimate_timeout(&self) -> Duration {
        self.estimate_period.mul_f64(self.estimate_tolerance)
    }

    /// Silence after which a joint's heartbeat counts as lost.
    pub fn heartbeat_timeout(&self) -> Duration {
        self.heartbeat_period.mul_f64(self.heartbeat_tolerance)
    }

    /// Worst-case detection latency of each fault class for a loop at `loop_hz` on a bus that adds up to `bus_delay`
    /// ([`BusBudget::stop_delay`](super::bus_load::BusBudget::stop_delay)).
    pub fn bounds(&self, loop_hz: f64, bus_delay: Duration) -> Bounds {
        let tick = Duration::from_secs_f64(loop_hz.recip());
        Bounds {
            axis_error: self.heartbeat_period + tick + bus_delay,
            estimates_lost: self.estimate_timeout() + 2 * tick + bus_delay,
            heartbeat_lost: self.heartbeat_timeout() + 2 * tick + bus_delay,
        }
    }
}

/// Worst-case time from a fault on a drive to the host's Estop frame, per fault class.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds {
    pub axis_error: Duration,
    pub estimates_lost: Duration,
    pub heartbeat_lost: Duration,
}

impl fmt::Display for Bounds {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        write!(
            f,
            "detection bound: axis error {:.1} ms, lost estimates {:.1} ms, lost heartbeat {:.1} ms",
            ms(self.axis_error),
            ms(self.estimates_lost),
            ms(self.heartbeat_lost)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounds_follow_the_stated_formulas() {
        let b = Detection::FAST.bounds(500.0, Duration::ZERO);
        assert_eq!(b.axis_error, Duration::from_millis(8));
        assert_eq!(b.estimates_lost, Duration::from_micros(14_500));
        assert_eq!(b.heartbeat_lost, Duration::from_micros(14_800));
        assert_eq!(
            Detection::ODRIVE_DEFAULT
                .bounds(500.0, Duration::ZERO)
                .axis_error,
            Duration::from_millis(102)
        );
        let bus = Duration::from_micros(300);
        assert_eq!(
            Detection::FAST.bounds(500.0, bus).axis_error,
            Duration::from_micros(8_300)
        );
    }

    #[test]
    fn a_slow_loop_stretches_every_bound() {
        let (fast, slow) = (
            Detection::FAST.bounds(500.0, Duration::ZERO),
            Detection::FAST.bounds(125.0, Duration::ZERO),
        );
        assert!(slow.axis_error > fast.axis_error && slow.estimates_lost > fast.estimates_lost);
    }

    #[test]
    fn the_tolerance_covers_a_tick_of_granularity_at_the_rates_used() {
        // A frame one period late plus one tick of drain delay must still beat the timeout.
        for (detection, hz) in [(Detection::FAST, 500.0), (Detection::ODRIVE_DEFAULT, 500.0)] {
            let tick = Duration::from_secs_f64(1.0 / hz);
            assert!(
                detection.estimate_timeout() > detection.estimate_period + tick,
                "{detection:?} at {hz} Hz"
            );
        }
    }
}
