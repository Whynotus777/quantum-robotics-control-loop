//! Multi-axis scenarios on one simulated CAN bus (measured against computed bus load, per-tick CPU time as axes are added, and coordinated e-stop latency under each fault-isolation policy), so a config's limits are numbers produced by the real loop, codec and drives before it meets a real bus.
//!
//! Limits: bus load is rate arithmetic plus exact bit counts of the frames sent, not an arbitration simulation, and
//! the drive threads send all axes' periodic frames in one burst. E-stop latency includes up to 1 ms for the
//! simulated drive thread to notice an injected fault, and is dominated by the drives' heartbeat period.

use std::fmt;
use std::thread;
use std::time::{Duration, Instant};

use super::bus_load::BusLoadError;
use super::driver::FaultPolicy;
use super::odrive::ESTOP_REQUESTED;
use super::scenarios::{Rig, RigConfig};
use crate::{run_loop, LoopReport, StopFlag};

/// Frames and bits the bus really carried, per simulated second.
#[derive(Debug, Clone, Copy)]
pub struct Measured {
    pub frames_per_s: f64,
    pub bits_per_s: f64,
}

pub struct FleetRun<const N: usize> {
    pub cfg: RigConfig<N>,
    /// Worst case from the budget arithmetic.
    pub computed_worst_bps: f64,
    pub computed_utilisation: f64,
    /// Frames per second the rates predict: `N * (loop_hz + estimate_hz + heartbeat_hz)`.
    pub expected_frames_per_s: f64,
    pub measured: Option<Measured>,
    pub report: LoopReport,
}

impl<const N: usize> FleetRun<N> {
    pub fn measured_utilisation(&self) -> Option<f64> {
        self.measured
            .map(|m| m.bits_per_s / f64::from(self.cfg.budget.bitrate_bps))
    }
}

/// Runs `N` axes holding a sinusoid for `sim_seconds`; refused up front when `cfg` does not fit its bus. With `cfg.meter` the
/// bus load is measured, otherwise the run is unmetered so its CPU time is the loop's alone.
pub fn run<const N: usize>(
    cfg: RigConfig<N>,
    sim_seconds: f64,
) -> Result<FleetRun<N>, BusLoadError> {
    let mut rig = Rig::<N>::build(cfg)?;
    let (loop_cfg, mut controller, mut guard) = (
        rig.loop_config(sim_seconds),
        rig.controller(),
        rig.watchdog(),
    );
    let k = rig.k;
    let before = rig.meter.as_ref().map(|m| (m.frames(), m.bits()));
    let mut setpoint = |t: Duration| {
        std::array::from_fn(|i| {
            (std::f64::consts::TAU * 0.5 * k * t.as_secs_f64() + i as f64).sin()
        })
    };
    let started = Instant::now();
    let (report, ..) = run_loop(
        &loop_cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut setpoint,
        &StopFlag::new(),
    );
    let simulated = started.elapsed().as_secs_f64() * k;
    let measured = rig
        .meter
        .as_ref()
        .zip(before)
        .map(|(m, (frames, bits))| Measured {
            frames_per_s: (m.frames() - frames) as f64 / simulated,
            bits_per_s: (m.bits() - bits) as f64 / simulated,
        });
    let node = &cfg.node;
    Ok(FleetRun {
        cfg,
        computed_worst_bps: rig.load.worst_bps,
        computed_utilisation: rig.load.utilisation,
        expected_frames_per_s: N as f64
            * (cfg.loop_hz
                + node.estimate_period.as_secs_f64().recip()
                + node.heartbeat_period.as_secs_f64().recip()),
        measured,
        report,
    })
}

impl<const N: usize> fmt::Display for FleetRun<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let b = &self.cfg.budget;
        write!(
            f,
            "{N:>2} axes @ {:>3.0} Hz on {:>4} kbit/s: computed worst case {:6.1} kbit/s ({:5.1} %)",
            self.cfg.loop_hz,
            b.bitrate_bps / 1000,
            self.computed_worst_bps / 1e3,
            self.computed_utilisation * 100.0
        )?;
        if let Some(m) = self.measured {
            write!(
                f,
                ", measured {:6.1} kbit/s ({:5.1} %), {:.0} of {:.0} expected frames/s, {:.1} bits/frame",
                m.bits_per_s / 1e3,
                100.0 * m.bits_per_s / f64::from(b.bitrate_bps),
                m.frames_per_s,
                self.expected_frames_per_s,
                m.bits_per_s / m.frames_per_s
            )?;
        }
        Ok(())
    }
}

/// How an axis fault played out across repeated trials.
pub struct Isolation {
    pub axes: usize,
    pub policy: &'static str,
    pub trials: usize,
    /// Injection to Estop frame at the drive, one entry per axis stopped in each trial, sorted.
    pub latencies: Vec<Duration>,
    /// Per trial, last minus first Estop arrival across the stopped axes, sorted.
    pub skews: Vec<Duration>,
    /// Fewest and most axes stopped in a trial.
    pub stopped: (usize, usize),
    /// Trials in which the loop itself e-stopped (all axes) rather than isolating the fault.
    pub loop_estops: usize,
}

/// Fault of axis 0 under `policy` (groups are named by `label`): repeated `trials` times on a fresh rig, injecting an axis
/// error mid-run at a different heartbeat phase each time, then counting which axes got an Estop frame and how long it took.
pub fn isolation<const N: usize>(
    policy: FaultPolicy<N>,
    label: &'static str,
    loop_hz: f64,
    trials: usize,
) -> Result<Isolation, BusLoadError> {
    let (mut latencies, mut skews, mut stopped, mut loop_estops) =
        (Vec::new(), Vec::new(), (usize::MAX, 0), 0);
    let heartbeat = RigConfig::<N>::default().node.heartbeat_period;
    for trial in 0..trials {
        let mut rig = Rig::<N>::build(RigConfig {
            policy,
            loop_hz,
            ..Default::default()
        })?;
        let (cfg, mut controller, mut guard) =
            (rig.loop_config(3.0), rig.controller(), rig.watchdog());
        let stop = StopFlag::new();
        let Rig {
            node,
            sensor,
            motor,
            ..
        } = &mut rig;
        let (report, injected_at) = thread::scope(|s| {
            let injector = s.spawn(|| {
                // The injection phase sweeps one heartbeat period, since the wait for the next heartbeat is what varies.
                thread::sleep(
                    Duration::from_millis(500)
                        + heartbeat.mul_f64((trial as f64 + 0.5) / trials as f64),
                );
                let at = Instant::now();
                node.inject_axis_error(0, ESTOP_REQUESTED);
                // Long enough for the heartbeat to report the fault and the loop to act on it.
                thread::sleep(Duration::from_millis(300));
                stop.stop();
                at
            });
            let (report, ..) = run_loop(
                &cfg,
                sensor,
                motor,
                &mut controller,
                &mut guard,
                &mut |_| [1.0; N],
                &stop,
            );
            (report, injector.join().expect("injector"))
        });
        // The loop returns as it sends the Estop frames; give the drive thread a moment to receive them.
        thread::sleep(Duration::from_millis(20));
        let mut arrivals: Vec<Instant> = node.estop_times().into_iter().flatten().collect();
        arrivals.sort();
        latencies.extend(
            arrivals
                .iter()
                .map(|&at| at.saturating_duration_since(injected_at)),
        );
        if let (Some(&first), Some(&last)) = (arrivals.first(), arrivals.last()) {
            skews.push(last - first);
        }
        stopped = (stopped.0.min(arrivals.len()), stopped.1.max(arrivals.len()));
        loop_estops += usize::from(report.estop_reason.is_some());
    }
    latencies.sort();
    skews.sort();
    Ok(Isolation {
        axes: N,
        policy: label,
        trials,
        latencies,
        skews,
        stopped,
        loop_estops,
    })
}

/// The value at quantile `q` (0 to 1) of an ascending list, nearest rank.
pub fn quantile(sorted: &[Duration], q: f64) -> Duration {
    sorted
        .get(((sorted.len() as f64 * q).ceil() as usize).saturating_sub(1))
        .copied()
        .unwrap_or_default()
}

impl fmt::Display for Isolation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        write!(
            f,
            "{:>2} axes, {:<14} {} trials: stopped {}..{} axes, loop e-stopped in {}; latency p50 {:.1} p99 {:.1} max {:.1} ms; arrival skew across axes p50 {:.2} max {:.2} ms",
            self.axes,
            self.policy,
            self.trials,
            self.stopped.0,
            self.stopped.1,
            self.loop_estops,
            ms(quantile(&self.latencies, 0.5)),
            ms(quantile(&self.latencies, 0.99)),
            ms(quantile(&self.latencies, 1.0)),
            ms(quantile(&self.skews, 0.5)),
            ms(quantile(&self.skews, 1.0))
        )
    }
}
