//! The guarded first motion of one real joint: proves the watchdog trips on a frozen sensor and calls the e-stop once, then moves the joint a small distance under a low torque cap and a soft excursion limit, and reports what it did.

use std::time::Duration;

use crate::calibration::{CalibratedSensor, Calibration};
use crate::clock::{Clock, SystemClock};
use crate::safety::{EstopReason, SafetyState};
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};
use crate::{run_loop_with, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

/// Host PD gains of the move (natural frequency about 5 rad/s on a 0.02 kg m^2 joint, critically damped): soft, so the torque cap is never the working limit.
const KP: f64 = 0.5;
const KD: f64 = 0.2;
/// The torque ramps up over this long, so the first command is never a step.
const RAMP: Duration = Duration::from_millis(20);
/// How long queued feedback is read out after the trip check.
const SETTLE: Duration = Duration::from_millis(300);
/// How long the trip check runs: the sensor timeout of the safety config plus margin.
const TRIP_CHECK: Duration = Duration::from_millis(150);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Plan {
    /// The most torque the move may command (N m).
    pub torque_cap_nm: f64,
    /// How far the joint is asked to move (rad).
    pub delta_rad: f64,
    /// A joint that strays further than this from where it started is e-stopped (rad).
    pub excursion_rad: f64,
    /// How long the joint is held at the far position.
    pub hold: Duration,
    /// The loop rate; set the drive's feedback rate to match, since feedback faster than the loop reads backs up.
    pub hz: f64,
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            torque_cap_nm: 0.2,
            delta_rad: 0.1,
            excursion_rad: 0.5,
            hold: Duration::from_secs(1),
            hz: 200.0,
        }
    }
}

/// Why the move was not attempted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Refused {
    NoFeedback(&'static str),
    /// A frozen sensor did not e-stop the loop (the reason it stopped for, if it did).
    WatchdogDidNotTrip(Option<EstopReason>),
    /// The loop e-stopped, but not exactly once, or the motor still took commands afterwards.
    EstopNotLatched,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Outcome {
    pub start_rad: f64,
    /// The furthest the joint got from where it started.
    pub peak_excursion_rad: f64,
    pub final_rad: f64,
    pub safety: SafetyState,
    pub estop_reason: Option<EstopReason>,
    /// The loop's own timing during the move, so a stopped run says which stage was slow.
    pub timing: crate::stats::StatsSummary,
}

/// A sensor stuck on one sample: the watchdog must call it stale.
struct Frozen(Sample<1>);

impl SensorInput<1> for Frozen {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        Ok(self.0)
    }
}

/// Counts the e-stops and writes after them, so the trip check can be judged without touching the drive.
#[derive(Default)]
struct Recorder {
    estops: u32,
    writes_after_estop: u32,
}

impl MotorOutput<1> for Recorder {
    fn write(&mut self, _: &[f64; 1]) -> Result<(), IoError> {
        self.writes_after_estop += u32::from(self.estops > 0);
        Ok(())
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.estops += 1;
        Ok(())
    }
}

/// Records how far the joint gets from `start`.
struct Peak<S> {
    inner: S,
    start: f64,
    peak: f64,
}

impl<S: SensorInput<1>> SensorInput<1> for Peak<S> {
    fn read(&mut self) -> Result<Sample<1>, IoError> {
        let sample = self.inner.read()?;
        self.peak = self.peak.max((sample.values[0] - self.start).abs());
        Ok(sample)
    }
}

/// Runs the checks and then the move on `sensor` (with feedback already flowing) and `motor`, and leaves the motor e-stopped. Nothing moves unless the trip check passes.
pub fn first_motion<S: SensorInput<1>, M: MotorOutput<1>>(
    sensor: S,
    motor: &mut M,
    plan: &Plan,
) -> Result<Outcome, Refused> {
    first_motion_with(&SystemClock::default(), sensor, motor, plan)
}

/// `first_motion` on any clock, so a simulation can step virtual time instead of waiting on the wall clock.
pub fn first_motion_with<K: Clock, S: SensorInput<1>, M: MotorOutput<1>>(
    clock: &K,
    sensor: S,
    motor: &mut M,
    plan: &Plan,
) -> Result<Outcome, Refused> {
    first_motion_timed(
        clock,
        sensor,
        motor,
        plan,
        SafetyConfig::default().sensor_timeout,
    )
}

/// [first_motion_with] with the age at which feedback counts as stale: a drive that reports every 10 ms (an ODrive's default) needs more than the default 10 ms, which any jitter exceeds.
pub fn first_motion_timed<K: Clock, S: SensorInput<1>, M: MotorOutput<1>>(
    clock: &K,
    mut sensor: S,
    motor: &mut M,
    plan: &Plan,
    sensor_timeout: Duration,
) -> Result<Outcome, Refused> {
    let first = sensor.read().map_err(|e| Refused::NoFeedback(e.kind))?;
    let start = first.values[0];
    let safety = SafetyConfig {
        max_command: plan.torque_cap_nm,
        max_delta_per_cycle: plan.torque_cap_nm / (plan.hz * RAMP.as_secs_f64()),
        sensor_timeout,
        ..SafetyConfig::default()
    };
    let mut controller = PdController::<1>::uniform(KP, KD);

    let mut recorder = Recorder::default();
    let cfg = LoopConfig {
        hz: plan.hz,
        duration: TRIP_CHECK,
        run_after_estop: false,
        ..LoopConfig::default()
    };
    let (report, _, _) = run_loop_with(
        clock,
        &cfg,
        &mut Frozen(first),
        &mut recorder,
        &mut controller,
        &mut Watchdog::<1>::new(safety),
        &mut |_: Duration| [start],
        &StopFlag::new(),
    );
    if report.estop_reason != Some(EstopReason::StaleSensor) {
        return Err(Refused::WatchdogDidNotTrip(report.estop_reason));
    }
    if recorder.estops != 1 || recorder.writes_after_estop != 0 {
        return Err(Refused::EstopNotLatched);
    }

    // Feedback that queued while the loop was idle is read out first, so the move starts from where the joint is now and not from old frames.
    let settle_until = clock.now() + SETTLE;
    let mut now = first;
    while clock.now() < settle_until {
        now = sensor.read().map_err(|e| Refused::NoFeedback(e.kind))?;
        clock.sleep_until(
            clock.now() + Duration::from_secs_f64(1.0 / plan.hz),
            Duration::ZERO,
        );
    }
    let start = now.values[0];
    let mut setpoints = |t: Duration| {
        let target = if t < plan.hold + RAMP {
            start + plan.delta_rad
        } else {
            start
        };
        [target]
    };
    let window = Calibration {
        min_rad: start - plan.excursion_rad,
        max_rad: start + plan.excursion_rad,
        ..Calibration::IDENTITY
    };
    let mut watched = Peak {
        inner: CalibratedSensor::new(sensor, [window]),
        start,
        peak: 0.0,
    };
    let cfg = LoopConfig {
        duration: plan.hold + RAMP + Duration::from_millis(1500),
        ..cfg
    };
    let (report, _, _) = run_loop_with(
        clock,
        &cfg,
        &mut watched,
        motor,
        &mut controller,
        &mut Watchdog::<1>::new(safety),
        &mut setpoints,
        &StopFlag::new(),
    );
    let final_rad = watched.inner.read().map_or(start, |s| s.values[0]);
    // Leave the drive stopped whatever happened.
    let _ = motor.emergency_stop();
    Ok(Outcome {
        start_rad: start,
        peak_excursion_rad: watched.peak,
        final_rad,
        safety: report.final_safety,
        estop_reason: report.estop_reason,
        timing: report.summary,
    })
}
