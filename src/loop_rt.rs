//! Fixed-rate loop on a dedicated thread with absolute deadlines (sleep, then spin the tail), so timing error never accumulates and wake-up jitter stays low.
//!
//! Cycle `k` is released at `start + k * period`; the thread sleeps until `deadline - spin_tail`
//! and busy-waits the rest.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use crate::clock::{Clock, SystemClock};
use crate::controller::Controller;
use crate::safety::{EstopReason, SafetyState, Watchdog};
use crate::stats::{LoopStats, StatsSummary};
use crate::traits::{MotorOutput, SensorInput};

/// Cooperative stop flag shared with other threads (e.g. a signal handler or UI).
#[derive(Clone, Default)]
pub struct StopFlag(Arc<AtomicBool>);

impl StopFlag {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn stop(&self) {
        self.0.store(true, Ordering::SeqCst);
    }
    pub fn is_stopped(&self) -> bool {
        self.0.load(Ordering::SeqCst)
    }
}

/// Supplies the target (setpoint) for each cycle. In production this reads the
/// latest target from the layer above (L1 / policy) through a lock-free slot.
pub trait SetpointSource<const N: usize> {
    fn target(&mut self, t: Duration) -> [f64; N];
}

impl<const N: usize, F: FnMut(Duration) -> [f64; N]> SetpointSource<N> for F {
    fn target(&mut self, t: Duration) -> [f64; N] {
        self(t)
    }
}

#[derive(Debug, Clone)]
pub struct LoopConfig {
    pub hz: f64,
    pub duration: Duration,
    /// Busy-wait tail before each deadline (0 = pure sleep).
    pub spin_tail: Duration,
    /// Continue running after an e-stop (output held safe) until duration ends.
    pub run_after_estop: bool,
    /// Sleep to each release with `clock_nanosleep(TIMER_ABSTIME)` ([`crate::rt::sleep_until_abs`]) instead of a relative sleep.
    pub absolute_sleep: bool,
    /// Record thread CPU time per cycle (two extra clock reads per cycle) into `StatsSummary::compute_*`.
    pub cpu_time: bool,
    /// Nominal bit rate of every bus the loop's devices use added together, for the telemetry's bus load (0 = unknown, reported as 0).
    pub bus_bps: f64,
    /// Optional telemetry sender (non-real-time side); drops samples if full.
    pub telemetry: Option<tokio::sync::mpsc::Sender<crate::telemetry::TelemetrySample>>,
}

impl Default for LoopConfig {
    fn default() -> Self {
        Self {
            hz: 500.0,
            duration: Duration::from_secs(5),
            spin_tail: Duration::from_micros(100),
            run_after_estop: true,
            absolute_sleep: false,
            cpu_time: false,
            bus_bps: 0.0,
            telemetry: None,
        }
    }
}

impl LoopConfig {
    pub fn period(&self) -> Duration {
        Duration::from_secs_f64(1.0 / self.hz)
    }
}

#[derive(Debug, Clone)]
pub struct LoopReport {
    pub stats: LoopStats,
    pub summary: StatsSummary,
    pub elapsed: Duration,
    pub achieved_hz: f64,
    pub final_safety: SafetyState,
    pub estop_reason: Option<EstopReason>,
    pub estop_cycle: Option<u64>,
    pub deadline_misses: u64,
    pub clamps: u64,
}

/// Sleep until `deadline`, spinning for the last `spin_tail`.
#[inline]
pub fn sleep_until(deadline: Instant, spin_tail: Duration) {
    let now = Instant::now();
    if now >= deadline {
        return;
    }
    let sleep_until = deadline.checked_sub(spin_tail).unwrap_or(now);
    if now < sleep_until {
        thread::sleep(sleep_until - now);
    }
    while Instant::now() < deadline {
        std::hint::spin_loop();
    }
}

/// Run the fixed-rate loop on the current thread against the system clock. Returns timing + safety report.
pub fn run_loop<const N: usize, S, M, C, T>(
    cfg: &LoopConfig,
    sensor: &mut S,
    motor: &mut M,
    controller: &mut C,
    watchdog: &mut Watchdog<N>,
    setpoints: &mut T,
    stop: &StopFlag,
) -> (LoopReport, [f64; N], Option<[f64; N]>)
where
    S: SensorInput<N>,
    M: MotorOutput<N>,
    C: Controller<N>,
    T: SetpointSource<N>,
{
    let clock = SystemClock {
        absolute: cfg.absolute_sleep,
    };
    run_loop_with(
        &clock, cfg, sensor, motor, controller, watchdog, setpoints, stop,
    )
}

/// [`run_loop`] on any [`Clock`]: the same code runs against system time in production and virtual time in simulation.
#[allow(clippy::too_many_arguments)] // the loop's parts are separate on purpose: run_loop takes the same plus the clock
pub fn run_loop_with<K, const N: usize, S, M, C, T>(
    clock: &K,
    cfg: &LoopConfig,
    sensor: &mut S,
    motor: &mut M,
    controller: &mut C,
    watchdog: &mut Watchdog<N>,
    setpoints: &mut T,
    stop: &StopFlag,
) -> (LoopReport, [f64; N], Option<[f64; N]>)
where
    K: Clock,
    S: SensorInput<N>,
    M: MotorOutput<N>,
    C: Controller<N>,
    T: SetpointSource<N>,
{
    // Only a wall-clock loop asks for real-time scheduling; a virtual-time simulation must not lock memory or change its thread.
    if clock.wall_clock() {
        crate::rt::enter_once();
    }
    let period = cfg.period();
    let dt = period.as_secs_f64();
    let total_cycles = (cfg.duration.as_secs_f64() * cfg.hz).round() as u64;
    let mut stats = LoopStats::with_capacity(total_cycles as usize + 1);
    if cfg.cpu_time {
        stats = stats.with_compute(total_cycles as usize + 1);
    }
    let start = clock.now();
    let mut last_command = [0.0; N];
    let mut last_measured: Option<[f64; N]> = None;
    let mut estop_cycle = None;
    let mut estop_sent = false;
    let mut last_sequence: Option<u64> = None;
    let mut last_fresh_at = start;
    let mut last_write: Option<Instant> = None;
    let mut stale_feedback = 0u64;
    let mut last_bits = 0u64;

    let mut release = start;
    for k in 0..total_cycles {
        if stop.is_stopped() {
            break;
        }
        clock.sleep_until(release, cfg.spin_tail);
        let wake = clock.now();
        let jitter = wake.saturating_duration_since(release);
        let cpu_start = cfg.cpu_time.then(crate::rt::thread_cpu_time);
        crate::phase::start_cycle();

        // 1. Sense
        let sample = match sensor.read() {
            Ok(s) => Some(s),
            Err(_) => {
                watchdog.trip(EstopReason::SensorError);
                None
            }
        };

        let sensed = clock.now();
        let mut controlled = sensed;
        if let Some(s) = sample {
            // A repeated sequence number means no new data arrived.
            if last_sequence != Some(s.sequence) {
                last_sequence = Some(s.sequence);
                last_fresh_at = s.captured_at;
            } else {
                stale_feedback += 1;
            }
            let age = wake.saturating_duration_since(last_fresh_at);
            watchdog.check_sensor(age);
            last_measured = Some(s.values);

            // 2. Control
            let mut command = if watchdog.state() == SafetyState::Running {
                let target = setpoints.target(wake.duration_since(start));
                controller.step(&s.values, &s.velocities, &target, dt)
            } else {
                [0.0; N]
            };

            // 3. Safety filter, or the last safe command while overruns persist
            if !watchdog.hold(&mut command) {
                watchdog.filter(&mut command);
            }

            controlled = clock.now();
            // 4. Actuate
            if watchdog.state() == SafetyState::Estopped {
                if !estop_sent {
                    let _ = motor.emergency_stop();
                    estop_sent = true;
                    estop_cycle = Some(k);
                }
            } else if wake >= release + 2 * period
                && last_write.is_some_and(|at| wake.saturating_duration_since(at) < period / 2)
            {
                // A catch-up cycle after a stall: the cycle before it wrote a command a moment ago and this one is two
                // periods late, so a burst of them would queue on the bus ahead of the drives' own frames and starve them.
                stats.coalesced_writes += 1;
            } else {
                last_write = Some(wake);
                if motor.write(&command).is_err() {
                    watchdog.trip(EstopReason::MotorError);
                    let _ = motor.emergency_stop();
                    estop_sent = true;
                    estop_cycle = Some(k);
                }
            }
            last_command = command;

            if let Some(tx) = &cfg.telemetry {
                let bits = sensor.bus_bits() + motor.bus_bits();
                let bus_load = if cfg.bus_bps > 0.0 {
                    (bits - last_bits) as f64 / (cfg.bus_bps * dt)
                } else {
                    0.0
                };
                last_bits = bits;
                let _ = tx.try_send(crate::telemetry::TelemetrySample {
                    cycle: k,
                    jitter_ns: jitter.as_nanos() as u64,
                    latency_ns: clock.now().saturating_duration_since(wake).as_nanos() as u64,
                    bus_load,
                    stale_feedback,
                    position_rad: s.values[0],
                    command_nm: command[0],
                    estop: watchdog.state() == SafetyState::Estopped,
                });
            }
        } else if !estop_sent {
            let _ = motor.emergency_stop();
            estop_sent = true;
            estop_cycle = Some(k);
        }

        let actuated = clock.now();
        // 5. Timing accounting: deadline = next release.
        let done = clock.now();
        let exec = done.saturating_duration_since(wake);
        stats.record(jitter, exec, period);
        crate::phase::end_cycle(exec, period);
        stats.record_stages([
            sensed.saturating_duration_since(wake),
            controlled.saturating_duration_since(sensed),
            actuated.saturating_duration_since(controlled),
        ]);
        if let Some(start) = cpu_start {
            stats.record_compute(crate::rt::thread_cpu_time().saturating_sub(start));
        }
        // Every period that ended before this cycle finished is a miss, so one stall counts the periods it swallowed
        // once; the next cycle is released at the next period boundary after the cycle finished, not back to back with the late ones.
        let since_release = done.saturating_duration_since(release);
        let missed = if since_release > period {
            (since_release.as_nanos() / period.as_nanos()) as u64
        } else {
            0
        };
        for _ in 0..missed.max(1) {
            watchdog.record_cycle(missed > 0);
        }
        let on_grid = start
            + period
                * ((done.saturating_duration_since(start).as_nanos() / period.as_nanos()) as u32
                    + 1);
        release = if done < release + period {
            release + period
        } else {
            on_grid
        };

        if watchdog.state() == SafetyState::Estopped && !cfg.run_after_estop {
            break;
        }
    }

    // An operator stop ends the loop early: e-stop the drives, so they do not hold the last command until their own watchdog expires.
    if stop.is_stopped() && !estop_sent && stats.cycles > 0 {
        let _ = motor.emergency_stop();
        estop_sent = true;
    }
    // An e-stop latched by the last cycle's accounting (deadline misses) has not reached the motor yet.
    if watchdog.state() == SafetyState::Estopped && !estop_sent {
        let _ = motor.emergency_stop();
        estop_cycle = Some(stats.cycles.saturating_sub(1));
    }

    let elapsed = clock.now().saturating_duration_since(start);
    let achieved_hz = if elapsed.as_secs_f64() > 0.0 {
        stats.cycles as f64 / elapsed.as_secs_f64()
    } else {
        0.0
    };
    stats.held_cycles = watchdog.held_cycles;
    stats.longest_overrun_streak = watchdog.longest_overrun_streak;
    let summary = stats.summary(50);
    let report = LoopReport {
        stats,
        summary,
        elapsed,
        achieved_hz,
        final_safety: watchdog.state(),
        estop_reason: watchdog.reason(),
        estop_cycle,
        deadline_misses: watchdog.deadline_misses,
        clamps: watchdog.clamps,
    };
    (report, last_command, last_measured)
}
