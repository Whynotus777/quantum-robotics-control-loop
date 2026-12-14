//! Watchdog that clamps and slew-limits every command and latches an e-stop on stale data, I/O faults, NaN/inf or repeated deadline misses, so no unsafe value reaches an actuator.

use std::time::Duration;

#[derive(Debug, Clone, Copy)]
pub struct SafetyConfig {
    /// Absolute command limit per channel (e.g. max torque).
    pub max_command: f64,
    /// Max change in command per cycle (slew-rate limit).
    pub max_delta_per_cycle: f64,
    /// Sensor data older than this triggers an e-stop.
    pub sensor_timeout: Duration,
    /// M: more than this many consecutive deadline overruns latch an e-stop.
    pub max_consecutive_overruns: u64,
    /// N: from this many consecutive overruns on, the loop outputs the last safe command instead of a fresh one
    /// until a cycle is on time again, and the run raises an `overrun_hold` alert. `u64::MAX` disables holding.
    pub hold_after_overruns: u64,
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self {
            max_command: 5.0,
            max_delta_per_cycle: 1.0,
            sensor_timeout: Duration::from_millis(10),
            max_consecutive_overruns: 5,
            hold_after_overruns: 2,
        }
    }
}

/// Clamp and slew limit of one command channel, in the unit of that joint's control mode (N m, rad/s or rad).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Channel {
    pub max: f64,
    pub max_delta_per_cycle: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyState {
    Running,
    Estopped,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstopReason {
    StaleSensor,
    SensorError,
    MotorError,
    DeadlineMisses,
    NonFiniteCommand,
    External,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyAction {
    /// Command passed (possibly clamped).
    Ok,
    /// Command was clamped to limits.
    Clamped,
    /// E-stop engaged; output must be the safe command.
    Estop(EstopReason),
}

#[derive(Debug, Clone)]
pub struct Watchdog<const N: usize> {
    cfg: SafetyConfig,
    channels: [Channel; N],
    state: SafetyState,
    reason: Option<EstopReason>,
    last_command: [f64; N],
    consecutive_overruns: u64,
    pub deadline_misses: u64,
    pub clamps: u64,
    /// Cycles whose output was held at the last safe command.
    pub held_cycles: u64,
    /// Longest run of consecutive overruns seen.
    pub longest_overrun_streak: u64,
}

impl<const N: usize> Watchdog<N> {
    pub fn new(cfg: SafetyConfig) -> Self {
        Self {
            cfg,
            channels: [Channel {
                max: cfg.max_command,
                max_delta_per_cycle: cfg.max_delta_per_cycle,
            }; N],
            state: SafetyState::Running,
            reason: None,
            last_command: [0.0; N],
            consecutive_overruns: 0,
            deadline_misses: 0,
            clamps: 0,
            held_cycles: 0,
            longest_overrun_streak: 0,
        }
    }

    /// Limits per channel instead of the config's one torque limit, for joints whose command is a speed or a position.
    pub fn set_channels(&mut self, channels: [Channel; N]) {
        self.channels = channels;
    }

    /// Starts the slew limit from `command` (the measured positions of position-mode joints), so the first setpoint does not ramp from zero.
    pub fn seed(&mut self, command: [f64; N]) {
        self.last_command = command;
    }

    pub fn state(&self) -> SafetyState {
        self.state
    }
    pub fn reason(&self) -> Option<EstopReason> {
        self.reason
    }

    /// Latch an e-stop. Once latched it stays latched until `reset`.
    pub fn trip(&mut self, reason: EstopReason) {
        if self.state == SafetyState::Running {
            self.state = SafetyState::Estopped;
            self.reason = Some(reason);
        }
    }

    pub fn reset(&mut self) {
        self.state = SafetyState::Running;
        self.reason = None;
        self.last_command = [0.0; N];
        self.consecutive_overruns = 0;
    }

    /// Check sensor freshness.
    pub fn check_sensor(&mut self, age: Duration) -> SafetyAction {
        if self.state == SafetyState::Estopped {
            return SafetyAction::Estop(self.reason.unwrap_or(EstopReason::External));
        }
        if age > self.cfg.sensor_timeout {
            self.trip(EstopReason::StaleSensor);
            return SafetyAction::Estop(EstopReason::StaleSensor);
        }
        SafetyAction::Ok
    }

    /// Record whether this cycle finished before its deadline.
    pub fn record_cycle(&mut self, missed_deadline: bool) {
        if missed_deadline {
            self.deadline_misses += 1;
            self.consecutive_overruns += 1;
            self.longest_overrun_streak =
                self.longest_overrun_streak.max(self.consecutive_overruns);
            if self.consecutive_overruns > self.cfg.max_consecutive_overruns {
                self.trip(EstopReason::DeadlineMisses);
            }
        } else {
            self.consecutive_overruns = 0;
        }
    }

    /// While the overrun streak has reached `hold_after_overruns`, replaces `command` with the last safe command (the
    /// last one that went through [`Watchdog::filter`]) and returns true; late cycles act on stale timing, so their fresh
    /// output is not trusted. The next on-time cycle ends the hold.
    pub fn hold(&mut self, command: &mut [f64; N]) -> bool {
        let holding = self.state == SafetyState::Running
            && self.consecutive_overruns > 0
            && self.consecutive_overruns >= self.cfg.hold_after_overruns;
        if holding {
            *command = self.last_command;
            self.held_cycles += 1;
        }
        holding
    }

    /// Clamp command magnitude and slew rate; reject non-finite values.
    pub fn filter(&mut self, command: &mut [f64; N]) -> SafetyAction {
        if self.state == SafetyState::Estopped {
            *command = [0.0; N];
            return SafetyAction::Estop(self.reason.unwrap_or(EstopReason::External));
        }
        if command.iter().any(|v| !v.is_finite()) {
            self.trip(EstopReason::NonFiniteCommand);
            *command = [0.0; N];
            return SafetyAction::Estop(EstopReason::NonFiniteCommand);
        }
        let mut clamped = false;
        for ((out, &prev), ch) in command
            .iter_mut()
            .zip(self.last_command.iter())
            .zip(&self.channels)
        {
            let (lim, d) = (ch.max, ch.max_delta_per_cycle);
            let mut v = *out;
            if v > lim {
                v = lim;
                clamped = true;
            } else if v < -lim {
                v = -lim;
                clamped = true;
            }
            if v - prev > d {
                v = prev + d;
                clamped = true;
            } else if prev - v > d {
                v = prev - d;
                clamped = true;
            }
            *out = v;
        }
        self.last_command = *command;
        if clamped {
            self.clamps += 1;
            SafetyAction::Clamped
        } else {
            SafetyAction::Ok
        }
    }
}

/// Highest command clamp allowed on a first bring-up run, in the unit of the joint's mode (N m, rad/s or rad); the default clamp.
pub const BRINGUP_MAX_COMMAND: f64 = 5.0;

/// Why a command clamp is unsafe for first bring-up, or None when it is finite, positive and at most the cap.
pub fn bringup_limit_refusal(max_command: f64, cap: f64) -> Option<String> {
    if !max_command.is_finite() || max_command <= 0.0 {
        Some(format!(
            "command clamp {max_command} is not a positive finite limit"
        ))
    } else if max_command > cap {
        Some(format!(
            "command clamp {max_command} exceeds the bring-up cap {cap}; lower --max-torque or pass --bringup-allow-limits to override"
        ))
    } else {
        None
    }
}

/// The one bring-up clamp check every motion entry point shares: Some(reason) to refuse, None to go ahead. With the override the cap is lifted, but a clamp that is not positive and finite is still refused.
pub fn bringup_clamp_check(max_command: f64, allow_limits: bool) -> Option<String> {
    let valid = max_command.is_finite() && max_command > 0.0;
    let cap = if allow_limits && valid {
        f64::INFINITY
    } else {
        BRINGUP_MAX_COMMAND
    };
    bringup_limit_refusal(max_command, cap)
}

#[cfg(test)]
mod bringup_limit_tests {
    use super::*;

    #[test]
    fn bringup_refuses_clamps_above_the_cap_or_not_positive_and_finite() {
        assert!(bringup_limit_refusal(5.0, BRINGUP_MAX_COMMAND).is_none());
        assert!(bringup_limit_refusal(0.5, BRINGUP_MAX_COMMAND).is_none());
        assert!(bringup_limit_refusal(5.01, BRINGUP_MAX_COMMAND).is_some());
        assert!(bringup_limit_refusal(0.0, BRINGUP_MAX_COMMAND).is_some());
        assert!(bringup_limit_refusal(-1.0, BRINGUP_MAX_COMMAND).is_some());
        assert!(bringup_limit_refusal(f64::NAN, BRINGUP_MAX_COMMAND).is_some());
        assert!(bringup_limit_refusal(f64::INFINITY, BRINGUP_MAX_COMMAND).is_some());
    }

    #[test]
    fn the_override_lifts_the_cap_but_never_accepts_an_invalid_clamp() {
        assert!(bringup_clamp_check(20.0, false).is_some());
        assert!(bringup_clamp_check(20.0, true).is_none());
        assert!(bringup_clamp_check(f64::NAN, true).is_some());
        assert!(bringup_clamp_check(0.0, true).is_some());
        assert!(bringup_clamp_check(-1.0, true).is_some());
    }
}
