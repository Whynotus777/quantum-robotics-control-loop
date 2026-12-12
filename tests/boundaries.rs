//! Pins the exact comparison boundaries (`>` vs `>=`) of the safety and stats logic, so an off-by-one regression fails loudly.

use std::time::Duration;

use quantum_control_core::safety::{
    EstopReason, SafetyAction, SafetyConfig, SafetyState, Watchdog,
};
use quantum_control_core::stats::LoopStats;

#[test]
fn sensor_age_equal_to_timeout_is_still_fresh() {
    let cfg = SafetyConfig {
        sensor_timeout: Duration::from_millis(10),
        ..Default::default()
    };
    let mut wd = Watchdog::<1>::new(cfg);
    assert_eq!(wd.check_sensor(Duration::from_millis(10)), SafetyAction::Ok);
    assert_eq!(
        wd.check_sensor(Duration::from_millis(10) + Duration::from_nanos(1)),
        SafetyAction::Estop(EstopReason::StaleSensor)
    );
}

#[test]
fn exactly_max_consecutive_misses_is_tolerated_one_more_trips() {
    let cfg = SafetyConfig {
        max_consecutive_overruns: 5,
        ..Default::default()
    };
    let mut wd = Watchdog::<1>::new(cfg);
    for _ in 0..5 {
        wd.record_cycle(true);
    }
    assert_eq!(wd.state(), SafetyState::Running);
    wd.record_cycle(true);
    assert_eq!(wd.state(), SafetyState::Estopped);
}

#[test]
fn stats_boundaries_overrun_is_strictly_greater_late_start_is_greater_or_equal() {
    let period = Duration::from_micros(1000);
    let mut s = LoopStats::default();
    // jitter + exec == period: finished exactly at the next release, not an overrun.
    s.record(
        Duration::from_micros(400),
        Duration::from_micros(600),
        period,
    );
    assert_eq!(s.overruns, 0);
    // One nanosecond more is an overrun.
    s.record(
        Duration::from_micros(400),
        Duration::from_micros(600) + Duration::from_nanos(1),
        period,
    );
    assert_eq!(s.overruns, 1);
    // jitter == period means a full period late: counts as a late start.
    assert_eq!(s.late_starts, 0);
    s.record(period, Duration::ZERO, period);
    assert_eq!(s.late_starts, 1);
    s.record(period - Duration::from_nanos(1), Duration::ZERO, period);
    assert_eq!(s.late_starts, 1);
}

#[test]
fn magnitude_limit_is_inclusive_and_symmetric() {
    let cfg = SafetyConfig {
        max_command: 2.0,
        max_delta_per_cycle: 100.0,
        ..Default::default()
    };
    let mut wd = Watchdog::<2>::new(cfg);
    let mut c = [2.0, -2.0];
    assert_eq!(
        wd.filter(&mut c),
        SafetyAction::Ok,
        "exactly at the limit is not clamped"
    );
    let mut c = [2.0 + 1e-9, -2.0 - 1e-9];
    assert_eq!(wd.filter(&mut c), SafetyAction::Clamped);
    assert_eq!(c, [2.0, -2.0]);
}
