//! Non-fatal warning thresholds over loop timing, defined as code and evaluated off the hot path, so degraded jitter or deadline misses are flagged long before the e-stop trips.

use std::time::Duration;

use crate::stats::StatsSummary;

/// Limits above which a finished run raises an [`Alert`]. A value equal to its limit is fine.
#[derive(Debug, Clone, Copy)]
pub struct AlertRules {
    pub jitter_p99_us_max: f64,
    pub exec_p99_us_max: f64,
    /// Deadline misses divided by cycles.
    pub deadline_miss_rate_max: f64,
}

impl AlertRules {
    /// Jitter p99 within 10 % of the period, execution p99 within 50 %, and at most 0.1 % misses.
    pub fn for_period(period: Duration) -> Self {
        let period_us = period.as_secs_f64() * 1e6;
        Self {
            jitter_p99_us_max: 0.1 * period_us,
            exec_p99_us_max: 0.5 * period_us,
            deadline_miss_rate_max: 0.001,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Alert {
    pub rule: &'static str,
    pub value: f64,
    pub limit: f64,
}

impl Alert {
    /// One structured warning line for stderr (standard §5).
    pub fn to_jsonl(&self) -> String {
        format!(
            r#"{{"ts":{:.3},"level":"warn","component":"control_loop","event":"alert","rule":"{}","value":{:.6},"limit":{:.6}}}"#,
            crate::report::epoch_s(),
            self.rule,
            self.value,
            self.limit
        )
    }
}

/// Every rule that `summary` breaks, in a fixed order.
pub fn evaluate(summary: &StatsSummary, rules: &AlertRules) -> Vec<Alert> {
    let miss_rate = summary.overruns as f64 / summary.cycles.max(1) as f64;
    [
        (
            "jitter_p99_us",
            summary.jitter_p99_us,
            rules.jitter_p99_us_max,
        ),
        ("exec_p99_us", summary.exec_p99_us, rules.exec_p99_us_max),
        ("overrun_hold", summary.held_cycles as f64, 0.0),
        (
            "deadline_miss_rate",
            miss_rate,
            rules.deadline_miss_rate_max,
        ),
    ]
    .into_iter()
    .filter(|&(_, value, limit)| value > limit)
    .map(|(rule, value, limit)| Alert { rule, value, limit })
    .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rules() -> AlertRules {
        AlertRules {
            jitter_p99_us_max: 100.0,
            exec_p99_us_max: 500.0,
            deadline_miss_rate_max: 0.01,
        }
    }

    fn quiet() -> StatsSummary {
        StatsSummary {
            cycles: 1000,
            jitter_p99_us: 100.0,
            exec_p99_us: 500.0,
            overruns: 10,
            ..Default::default()
        }
    }

    fn rules_fired(s: &StatsSummary) -> Vec<&'static str> {
        evaluate(s, &rules()).iter().map(|a| a.rule).collect()
    }

    #[test]
    fn values_at_their_limits_raise_nothing() {
        assert!(rules_fired(&quiet()).is_empty());
    }

    #[test]
    fn jitter_p99_fires() {
        let s = StatsSummary {
            jitter_p99_us: 100.1,
            ..quiet()
        };
        assert_eq!(rules_fired(&s), ["jitter_p99_us"]);
    }

    #[test]
    fn exec_p99_fires() {
        let s = StatsSummary {
            exec_p99_us: 500.1,
            ..quiet()
        };
        assert_eq!(rules_fired(&s), ["exec_p99_us"]);
    }

    #[test]
    fn any_held_cycle_raises_the_overrun_hold_alert() {
        let s = StatsSummary {
            held_cycles: 3,
            ..quiet()
        };
        let alerts = evaluate(&s, &rules());
        assert_eq!(
            alerts
                .iter()
                .map(|a| (a.rule, a.value, a.limit))
                .collect::<Vec<_>>(),
            [("overrun_hold", 3.0, 0.0)]
        );
    }

    #[test]
    fn deadline_miss_rate_fires() {
        let s = StatsSummary {
            overruns: 11,
            ..quiet()
        };
        assert_eq!(rules_fired(&s), ["deadline_miss_rate"]);
    }

    #[test]
    fn period_rules_scale_with_the_period() {
        let r = AlertRules::for_period(Duration::from_millis(2));
        assert_eq!((r.jitter_p99_us_max, r.exec_p99_us_max), (200.0, 1000.0));
    }

    #[test]
    fn alert_line_is_valid_json() {
        let a = evaluate(
            &StatsSummary {
                cycles: 10,
                overruns: 5,
                ..Default::default()
            },
            &rules(),
        )[0];
        let v: serde_json::Value = serde_json::from_str(&a.to_jsonl()).unwrap();
        assert_eq!(
            (v["level"].as_str(), v["rule"].as_str()),
            (Some("warn"), Some("deadline_miss_rate"))
        );
    }
}
