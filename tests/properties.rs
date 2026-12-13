//! Property tests of the watchdog, PD law and stats over random inputs, covering input combinations hand-written cases miss.

use std::time::Duration;

use proptest::prelude::*;
use quantum_control_core::controller::{Controller, PdController};
use quantum_control_core::safety::{
    EstopReason, SafetyAction, SafetyConfig, SafetyState, Watchdog,
};
use quantum_control_core::sim::{shared_plant, SimSensor};
use quantum_control_core::stats::LoopStats;
use quantum_control_core::traits::SensorInput;

fn finite() -> impl Strategy<Value = f64> {
    -1.0e6f64..1.0e6f64
}

fn safety_cfg() -> impl Strategy<Value = SafetyConfig> {
    (0.1f64..50.0, 0.01f64..10.0, 1u64..100, 0u64..10).prop_map(
        |(max_command, max_delta, timeout_ms, overruns)| SafetyConfig {
            max_command,
            max_delta_per_cycle: max_delta,
            sensor_timeout: Duration::from_millis(timeout_ms),
            max_consecutive_overruns: overruns,
            hold_after_overruns: u64::MAX,
        },
    )
}

proptest! {
    /// Whatever finite commands arrive, the output is within the magnitude limit,
    /// within the slew limit of the previous output, and the watchdog stays Running.
    #[test]
    fn filter_output_is_always_within_magnitude_and_slew_limits(
        cfg in safety_cfg(),
        cmds in prop::collection::vec([finite(), finite(), finite()], 1..60),
    ) {
        let mut wd = Watchdog::<3>::new(cfg);
        let mut prev = [0.0f64; 3];
        for mut c in cmds {
            wd.filter(&mut c);
            for i in 0..3 {
                prop_assert!(c[i].abs() <= cfg.max_command + 1e-9);
                prop_assert!((c[i] - prev[i]).abs() <= cfg.max_delta_per_cycle + 1e-9);
            }
            prop_assert_eq!(wd.state(), SafetyState::Running);
            prev = c;
        }
    }

    /// Commands already inside both limits pass through unchanged and are not counted as clamps.
    #[test]
    fn filter_passes_in_range_commands_unchanged(
        a in -0.9f64..0.9, b in -0.9f64..0.9,
    ) {
        let cfg = SafetyConfig { max_command: 1.0, max_delta_per_cycle: 2.0, ..Default::default() };
        let mut wd = Watchdog::<2>::new(cfg);
        let mut c = [a, b];
        prop_assert_eq!(wd.filter(&mut c), SafetyAction::Ok);
        prop_assert_eq!(c, [a, b]);
        prop_assert_eq!(wd.clamps, 0);
    }

    /// Any NaN/inf anywhere in the command trips a latched e-stop and zeroes the whole command.
    #[test]
    fn non_finite_command_trips_and_zeroes_everything(
        good in [finite(), finite(), finite()],
        idx in 0usize..3,
        bad in prop::sample::select(vec![f64::NAN, f64::INFINITY, f64::NEG_INFINITY]),
        later in prop::collection::vec([finite(), finite(), finite()], 0..10),
    ) {
        let mut wd = Watchdog::<3>::new(SafetyConfig::default());
        let mut c = good;
        c[idx] = bad;
        prop_assert_eq!(wd.filter(&mut c), SafetyAction::Estop(EstopReason::NonFiniteCommand));
        prop_assert_eq!(c, [0.0; 3]);
        prop_assert_eq!(wd.state(), SafetyState::Estopped);
        // Latched: every later command is forced to zero.
        for mut l in later {
            prop_assert!(matches!(wd.filter(&mut l), SafetyAction::Estop(_)));
            prop_assert_eq!(l, [0.0; 3]);
        }
        prop_assert_eq!(wd.reason(), Some(EstopReason::NonFiniteCommand));
    }

    /// The sensor check trips exactly when the age is strictly greater than the timeout.
    #[test]
    fn stale_sensor_trips_iff_age_exceeds_timeout(timeout_us in 1u64..200_000, age_us in 0u64..400_000) {
        let cfg = SafetyConfig { sensor_timeout: Duration::from_micros(timeout_us), ..Default::default() };
        let mut wd = Watchdog::<1>::new(cfg);
        let action = wd.check_sensor(Duration::from_micros(age_us));
        if age_us > timeout_us {
            prop_assert_eq!(action, SafetyAction::Estop(EstopReason::StaleSensor));
            prop_assert_eq!(wd.state(), SafetyState::Estopped);
        } else {
            prop_assert_eq!(action, SafetyAction::Ok);
            prop_assert_eq!(wd.state(), SafetyState::Running);
        }
    }

    /// Deadline-miss e-stop matches a simple reference model: trip as soon as a run of
    /// consecutive misses is longer than `max_consecutive_overruns`.
    #[test]
    fn deadline_miss_trip_matches_reference_model(
        max in 0u64..8,
        misses in prop::collection::vec(any::<bool>(), 0..80),
    ) {
        let cfg = SafetyConfig { max_consecutive_overruns: max, ..Default::default() };
        let mut wd = Watchdog::<1>::new(cfg);
        let mut run = 0u64;
        let mut model_tripped = false;
        let mut total = 0u64;
        for m in misses {
            wd.record_cycle(m);
            if m {
                run += 1;
                total += 1;
                if run > max { model_tripped = true; }
            } else {
                run = 0;
            }
            prop_assert_eq!(wd.state() == SafetyState::Estopped, model_tripped);
        }
        prop_assert_eq!(wd.deadline_misses, total);
        if model_tripped {
            prop_assert_eq!(wd.reason(), Some(EstopReason::DeadlineMisses));
        }
    }

    /// The first e-stop reason sticks: later trips do not overwrite it.
    #[test]
    fn first_estop_reason_wins(first in 0usize..6, second in 0usize..6) {
        let reasons = [
            EstopReason::StaleSensor, EstopReason::SensorError, EstopReason::MotorError,
            EstopReason::DeadlineMisses, EstopReason::NonFiniteCommand, EstopReason::External,
        ];
        let mut wd = Watchdog::<1>::new(SafetyConfig::default());
        wd.trip(reasons[first]);
        wd.trip(reasons[second]);
        prop_assert_eq!(wd.reason(), Some(reasons[first]));
    }

    /// After reset the watchdog is Running again and slew limiting restarts from zero.
    #[test]
    fn reset_restores_running_and_restarts_slew_from_zero(cfg in safety_cfg(), big in 1.0e3f64..1.0e6) {
        let mut wd = Watchdog::<1>::new(cfg);
        let mut c = [big];
        wd.filter(&mut c);
        wd.trip(EstopReason::External);
        wd.reset();
        prop_assert_eq!(wd.state(), SafetyState::Running);
        prop_assert_eq!(wd.reason(), None);
        let mut c = [big];
        wd.filter(&mut c);
        prop_assert!(c[0] <= cfg.max_delta_per_cycle + 1e-9);
        prop_assert!(c[0] > 0.0);
    }

    /// PD law: u = kp*(target - x) - kd*v, per joint.
    #[test]
    fn pd_matches_its_formula(
        kp in 0.0f64..100.0, kd in 0.0f64..100.0,
        x in [finite(), finite()], v in [finite(), finite()], t in [finite(), finite()],
    ) {
        let mut pd = PdController::<2>::uniform(kp, kd);
        let u = pd.step(&x, &v, &t, 0.002);
        for i in 0..2 {
            let expect = kp * (t[i] - x[i]) - kd * v[i];
            prop_assert!((u[i] - expect).abs() <= 1e-9 * (1.0 + expect.abs()));
        }
    }

    /// At the target with zero velocity the PD output is exactly zero.
    #[test]
    fn pd_is_zero_at_equilibrium(kp in 0.0f64..100.0, kd in 0.0f64..100.0, x in finite()) {
        let mut pd = PdController::<1>::uniform(kp, kd);
        prop_assert_eq!(pd.step(&[x], &[0.0], &[x], 0.002), [0.0]);
    }

    /// With positive gains, the proportional term pushes toward the target.
    #[test]
    fn pd_pushes_toward_the_target(kp in 0.1f64..100.0, x in -1.0e3f64..1.0e3, dx in 1.0e-3f64..1.0e3) {
        let mut pd = PdController::<1>::uniform(kp, 0.0);
        prop_assert!(pd.step(&[x], &[0.0], &[x + dx], 0.002)[0] > 0.0);
        prop_assert!(pd.step(&[x], &[0.0], &[x - dx], 0.002)[0] < 0.0);
    }

    /// Stats summary: ordering of percentiles, exact cycle/overrun/late-start counts.
    #[test]
    fn stats_summary_invariants(
        samples in prop::collection::vec((0u64..5_000_000, 0u64..5_000_000), 1..300),
        period_us in 100u64..5_000,
    ) {
        let period = Duration::from_micros(period_us);
        let mut s = LoopStats::default();
        let mut overruns = 0u64;
        let mut late = 0u64;
        for &(j, e) in &samples {
            let (j, e) = (Duration::from_nanos(j), Duration::from_nanos(e));
            if j + e > period { overruns += 1; }
            if j >= period { late += 1; }
            s.record(j, e, period);
        }
        let sum = s.summary(0);
        prop_assert_eq!(sum.cycles, samples.len() as u64);
        prop_assert_eq!(sum.overruns, overruns);
        prop_assert_eq!(sum.late_starts, late);
        prop_assert!(sum.jitter_min_us <= sum.jitter_p50_us);
        prop_assert!(sum.jitter_p50_us <= sum.jitter_p99_us);
        prop_assert!(sum.jitter_p99_us <= sum.jitter_p999_us);
        prop_assert!(sum.jitter_p999_us <= sum.jitter_max_us);
        prop_assert!(sum.exec_p50_us <= sum.exec_p99_us);
        prop_assert!(sum.exec_p99_us <= sum.exec_max_us);
        let true_max = samples.iter().map(|s| s.0).max().unwrap() as f64 / 1000.0;
        prop_assert!((sum.jitter_max_us - true_max).abs() < 1e-9);
    }

    /// The simulated sensor hands out consecutive sequence numbers (what the loop's
    /// stale-data detection relies on), and a fresh plant sits at rest at the origin.
    #[test]
    fn sim_sensor_sequence_increments_by_one(reads in 1usize..50) {
        let plant = shared_plant::<2>(0.02, 0.05);
        let mut sensor = SimSensor::new(plant);
        let mut last = 0u64;
        for _ in 0..reads {
            let s = sensor.read().unwrap();
            prop_assert_eq!(s.sequence, last + 1);
            prop_assert!(s.values.iter().all(|v| v.abs() < 1e-12));
            last = s.sequence;
        }
    }
}
