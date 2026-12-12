//! Step-response measurement (sample recorder and rise, overshoot and settling metrics), so the direct-sim example and the simulated-ODrive comparison score responses with identical code.

use std::fmt;
use std::time::Instant;

use crate::traits::{IoError, Sample, SensorInput};

/// Sensor wrapper that records every sample the loop reads.
pub struct Recorder<S> {
    inner: S,
    pub trace: Vec<(Instant, f64)>,
}

impl<S> Recorder<S> {
    pub fn new(inner: S, capacity: usize) -> Self {
        Self {
            inner,
            trace: Vec::with_capacity(capacity),
        }
    }

    /// The trace as (seconds since `t0`, position).
    pub fn seconds_since(&self, t0: Instant) -> Vec<(f64, f64)> {
        self.trace
            .iter()
            .map(|(t, x)| (t.saturating_duration_since(t0).as_secs_f64(), *x))
            .collect()
    }
}

impl<S: SensorInput<1>> SensorInput<1> for Recorder<S> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let s = self.inner.read()?;
        self.trace.push((s.captured_at, s.values[0]));
        Ok(s)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepMetrics {
    pub samples: usize,
    /// 10 % to 90 % rise time; `None` if the response never got there.
    pub rise_time_s: Option<f64>,
    pub overshoot_pct: f64,
    /// Time after the step of the last sample outside the 2 % band.
    pub settling_time_s: f64,
    pub final_value: f64,
    pub steady_state_error: f64,
}

/// Metrics of `trace` (seconds, position) for a step of size `target` applied at `step_at` seconds.
///
/// # Panics
/// If the trace has no sample at or after `step_at`.
pub fn step_metrics(trace: &[(f64, f64)], target: f64, step_at: f64) -> StepMetrics {
    let after: Vec<(f64, f64)> = trace
        .iter()
        .copied()
        .filter(|&(t, _)| t >= step_at)
        .collect();
    assert!(!after.is_empty(), "no samples after the step");
    let tail = &after[after.len() - (after.len() / 10).max(1)..];
    let final_value = tail.iter().map(|p| p.1).sum::<f64>() / tail.len() as f64;
    let first_cross = |frac: f64| {
        after
            .iter()
            .find(|p| p.1 >= frac * target)
            .map(|p| p.0 - step_at)
    };
    let peak = after.iter().map(|p| p.1).fold(f64::MIN, f64::max);
    let band = 0.02 * target.abs();
    StepMetrics {
        samples: trace.len(),
        rise_time_s: first_cross(0.1).zip(first_cross(0.9)).map(|(a, b)| b - a),
        overshoot_pct: ((peak - target) / target * 100.0).max(0.0),
        settling_time_s: after
            .iter()
            .rev()
            .find(|p| (p.1 - target).abs() > band)
            .map_or(0.0, |p| p.0 - step_at),
        final_value,
        steady_state_error: target - final_value,
    }
}

impl fmt::Display for StepMetrics {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.rise_time_s {
            Some(t) => writeln!(f, "  rise time 10-90%   : {:.0} ms", t * 1000.0)?,
            None => writeln!(f, "  rise time 10-90%   : not reached")?,
        }
        writeln!(f, "  peak overshoot     : {:.2} %", self.overshoot_pct)?;
        writeln!(
            f,
            "  settling time (2%) : {:.0} ms",
            self.settling_time_s * 1000.0
        )?;
        write!(
            f,
            "  final value        : {:.4}  (steady-state error {:.4})",
            self.final_value, self.steady_state_error
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn metrics_of_a_known_trace() {
        // Step of 1.0 at t = 1: 0.05, 0.5, 0.95, 1.1 (peak), 1.0, 1.0, 1.0, 1.0 at 0.1 s spacing.
        let ys = [0.0, 0.05, 0.5, 0.95, 1.1, 1.0, 1.0, 1.0, 1.0];
        let trace: Vec<(f64, f64)> = std::iter::once((0.0, 0.0))
            .chain(
                ys.iter()
                    .enumerate()
                    .map(|(i, &y)| (1.0 + 0.1 * i as f64, y)),
            )
            .collect();
        let m = step_metrics(&trace, 1.0, 1.0);
        assert!(
            (m.rise_time_s.unwrap() - 0.1).abs() < 1e-9,
            "10 % first reached at +0.2, 90 % at +0.3"
        );
        assert!((m.overshoot_pct - 10.0).abs() < 1e-9);
        assert!((m.settling_time_s - 0.4).abs() < 1e-9);
        assert_eq!((m.final_value, m.steady_state_error), (1.0, 0.0));
    }

    #[test]
    fn a_response_that_never_rises_has_no_rise_time() {
        let trace = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.05)];
        assert_eq!(step_metrics(&trace, 1.0, 1.0).rise_time_s, None);
    }
}
