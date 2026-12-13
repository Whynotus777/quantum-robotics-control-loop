//! Multi-axis scenarios on one or several simulated CAN buses (measured against computed bus load, per-tick CPU time as axes are added, and coordinated e-stop latency under each fault-isolation policy), so a config's limits are numbers produced by the real loop, codec and drives before it meets a real bus.
//!
//! Wall-clock figures move with host load; [`super::simrun`] runs the same scenarios on simulated time for figures a seed fixes.
//!
//! Limits: bus load is rate arithmetic plus exact bit counts of the frames sent, not an arbitration simulation, and
//! the drive threads send all axes' periodic frames in one burst. E-stop latency includes up to 1 ms for the
//! simulated drive thread to notice an injected fault, and is dominated by the drives' heartbeat period.

use std::fmt;
use std::thread;
use std::time::{Duration, Instant};

use super::bus_load::BusLoad;
use super::detection::Bounds;
use super::driver::FaultPolicy;
use super::odrive::ESTOP_REQUESTED;
use super::scenarios::{plan, Rig, RigConfig};
use super::shard::ShardError;
use super::sim_odrive::SimOdrive;
use super::simtime::Injection;
use crate::rt;
use crate::{run_loop, LoopReport, StopFlag};

/// Frames and bits the bus really carried, per simulated second.
#[derive(Debug, Clone, Copy)]
pub struct Measured {
    pub frames_per_s: f64,
    pub bits_per_s: f64,
}

pub struct FleetRun<const N: usize> {
    pub cfg: RigConfig<N>,
    /// Worst case of the busiest bus from the budget arithmetic.
    pub computed_worst_bps: f64,
    pub computed_utilisation: f64,
    /// Axes and computed worst-case load of every bus used.
    pub per_bus: Vec<(usize, BusLoad)>,
    /// Frames per second the rates predict for the whole system: `N * (loop_hz + estimate_hz + heartbeat_hz)`.
    pub expected_frames_per_s: f64,
    /// What each bus really carried; empty unless metered.
    pub measured: Vec<Measured>,
    pub report: LoopReport,
    /// Worst-case detection latency of each fault class, including the bus's share.
    pub bounds: Bounds,
}

impl<const N: usize> FleetRun<N> {
    /// Utilisation of the busiest bus, if metered.
    pub fn measured_utilisation(&self) -> Option<f64> {
        self.measured
            .iter()
            .map(|m| m.bits_per_s / f64::from(self.cfg.budget.bitrate_bps))
            .max_by(f64::total_cmp)
    }
}

/// Repeated fault-free runs: how many of them tripped a detector (the loop e-stopped, or an axis was isolated).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthyRuns {
    pub runs: usize,
    pub tripped: usize,
}

impl HealthyRuns {
    pub fn rate(&self) -> f64 {
        self.tripped as f64 / self.runs.max(1) as f64
    }
}

impl fmt::Display for HealthyRuns {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "healthy runs: {} of {} tripped ({:.1} %)",
            self.tripped,
            self.runs,
            self.rate() * 100.0
        )
    }
}

/// [`run`] `runs` times on the wall clock, for the false-trip rate under whatever load the host carries.
pub fn healthy_runs<const N: usize>(
    cfg: RigConfig<N>,
    sim_seconds: f64,
    runs: usize,
) -> Result<HealthyRuns, ShardError> {
    let mut tripped = 0;
    for _ in 0..runs {
        let run = self::run(cfg, sim_seconds)?;
        tripped += usize::from(run.report.estop_reason.is_some());
    }
    Ok(HealthyRuns { runs, tripped })
}

/// Runs `N` axes holding a sinusoid for `sim_seconds`; refused up front when `cfg` does not fit its bus. With `cfg.meter` the
/// bus load is measured, otherwise the run is unmetered so its CPU time is the loop's alone.
pub fn run<const N: usize>(cfg: RigConfig<N>, sim_seconds: f64) -> Result<FleetRun<N>, ShardError> {
    let mut rig = Rig::<N>::build(cfg)?;
    if let Some(rt) = cfg.rt {
        rt::enter(&rt);
    }
    let (loop_cfg, mut controller, mut guard) = (
        rig.loop_config(sim_seconds),
        rig.controller(),
        rig.watchdog(),
    );
    let k = rig.k;
    let before: Vec<_> = rig.meters.iter().map(|m| (m.frames(), m.bits())).collect();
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
        .meters
        .iter()
        .zip(before)
        .map(|(m, (frames, bits))| Measured {
            frames_per_s: (m.frames() - frames) as f64 / simulated,
            bits_per_s: (m.bits() - bits) as f64 / simulated,
        })
        .collect();
    let d = &cfg.detection;
    Ok(FleetRun {
        cfg,
        computed_worst_bps: rig.load.worst_bps,
        computed_utilisation: rig.load.utilisation,
        per_bus: rig.assignment.loads.clone(),
        expected_frames_per_s: N as f64
            * (cfg.loop_hz
                + d.estimate_period.as_secs_f64().recip()
                + d.heartbeat_period.as_secs_f64().recip()),
        measured,
        report,
        bounds: rig.bounds,
    })
}

impl<const N: usize> fmt::Display for FleetRun<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let b = &self.cfg.budget;
        let buses = self.per_bus.len();
        let bus_bps = f64::from(b.bitrate_bps);
        write!(f, "{N:>2} axes @ {:>3.0} Hz on ", self.cfg.loop_hz)?;
        if buses > 1 {
            write!(f, "{buses} x ")?;
        }
        write!(
            f,
            "{:>4} kbit/s: computed worst case {:6.1} kbit/s ({:5.1} %{})",
            b.bitrate_bps / 1000,
            self.computed_worst_bps / 1e3,
            self.computed_utilisation * 100.0,
            if buses > 1 { " on the busiest bus" } else { "" }
        )?;
        let measure = |m: &Measured| {
            format!(
                "measured {:6.1} kbit/s ({:5.1} %), {:.0} frames/s, {:.1} bits/frame",
                m.bits_per_s / 1e3,
                100.0 * m.bits_per_s / bus_bps,
                m.frames_per_s,
                m.bits_per_s / m.frames_per_s
            )
        };
        if let (1, [m]) = (buses, self.measured.as_slice()) {
            write!(
                f,
                ", {} ({:.0} expected)",
                measure(m),
                self.expected_frames_per_s
            )?;
        } else {
            for (i, (axes, load)) in self.per_bus.iter().enumerate() {
                write!(
                    f,
                    "
  bus {i}: {axes:>2} axes, computed {:6.1} kbit/s ({:5.1} %)",
                    load.worst_bps / 1e3,
                    load.utilisation * 100.0
                )?;
                if let Some(m) = self.measured.get(i) {
                    write!(f, ", {}", measure(m))?;
                }
            }
        }
        write!(
            f,
            "
{}",
            self.bounds
        )?;
        if let Some(reason) = self.report.estop_reason {
            write!(
                f,
                "
E-STOPPED during the run: {reason:?}"
            )?;
        }
        Ok(())
    }
}

/// A fault injected into axis 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The drive raises an axis error, which its next heartbeat reports.
    AxisError,
    /// The drive's encoder estimates stop while its heartbeats continue.
    EstimatesLost,
    /// The drive's heartbeats stop while its estimates continue.
    HeartbeatLost,
}

impl Fault {
    /// The same fault as a scheduled injection into the simulated-time world.
    pub(crate) fn injection(self) -> Injection {
        match self {
            Self::AxisError => Injection::AxisError(ESTOP_REQUESTED),
            Self::EstimatesLost => Injection::MuteEstimates,
            Self::HeartbeatLost => Injection::MuteHeartbeats,
        }
    }

    fn inject(self, node: &SimOdrive) {
        match self {
            Self::AxisError => node.inject_axis_error(0, ESTOP_REQUESTED),
            Self::EstimatesLost => node.mute_estimates(0, true),
            Self::HeartbeatLost => node.mute_heartbeats(0, true),
        }
    }

    pub(crate) fn bound(self, b: &Bounds) -> Duration {
        match self {
            Self::AxisError => b.axis_error,
            Self::EstimatesLost => b.estimates_lost,
            Self::HeartbeatLost => b.heartbeat_lost,
        }
    }
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::AxisError => "axis error",
            Self::EstimatesLost => "lost estimates",
            Self::HeartbeatLost => "lost heartbeat",
        })
    }
}

/// How an axis fault played out across repeated trials.
pub struct Isolation {
    pub axes: usize,
    pub buses: usize,
    pub policy: &'static str,
    pub fault: Fault,
    pub trials: usize,
    /// The guaranteed worst case for this fault class (see `Detection::bounds`).
    pub bound: Duration,
    /// Injection to Estop frame at the drive, one entry per axis stopped in each trial, sorted.
    pub latencies: Vec<Duration>,
    /// Per trial, last minus first Estop arrival across the stopped axes, sorted.
    pub skews: Vec<Duration>,
    /// Per trial, the spread between the first Estop arrivals on each bus (empty with one bus), sorted.
    pub bus_skews: Vec<Duration>,
    /// Fewest and most of the expected axes (those the policy stops for this fault) stopped in a trial.
    pub stopped: (usize, usize),
    /// Trials in which the loop itself e-stopped (all axes) rather than isolating the fault.
    pub loop_estops: usize,
    /// Trials in which an axis outside the expected set also got an Estop: a false trip elsewhere (host stalls look like silent drives).
    pub unrelated: usize,
}

/// Accumulates trials of one fault into an [`Isolation`], whichever clock the trials ran on.
pub(crate) struct Tally {
    latencies: Vec<Duration>,
    skews: Vec<Duration>,
    bus_skews: Vec<Duration>,
    stopped: (usize, usize),
    loop_estops: usize,
    unrelated: usize,
    /// The axes the policy stops for a fault on axis 0.
    expected: Vec<bool>,
    buses: usize,
    trials: usize,
}

impl Tally {
    pub(crate) fn new<const N: usize>(cfg: &RigConfig<N>) -> Self {
        Self {
            latencies: Vec::new(),
            skews: Vec::new(),
            bus_skews: Vec::new(),
            stopped: (usize::MAX, 0),
            loop_estops: 0,
            unrelated: 0,
            expected: (0..N)
                .map(|j| match cfg.policy {
                    FaultPolicy::AxisGroups(g) => g[j] == g[0],
                    FaultPolicy::AllAxes => true,
                })
                .collect(),
            buses: cfg.buses,
            trials: 0,
        }
    }

    /// One trial: the fault went in at `injected_at`, `stops` is when each axis got its Estop frame, `bus_of` where each sits.
    pub(crate) fn trial(
        &mut self,
        bus_of: &[u8],
        injected_at: Instant,
        stops: &[Option<Instant>],
        loop_estopped: bool,
    ) {
        self.trials += 1;
        self.unrelated += usize::from(
            stops
                .iter()
                .zip(&self.expected)
                .any(|(t, &e)| t.is_some() && !e),
        );
        let times: Vec<Option<Instant>> = stops
            .iter()
            .zip(&self.expected)
            .map(|(t, &e)| t.filter(|_| e))
            .collect();
        let mut arrivals: Vec<Instant> = times.iter().copied().flatten().collect();
        arrivals.sort();
        let mut first_on_bus = vec![None::<Instant>; self.buses];
        for (at, &bus) in times.iter().zip(bus_of) {
            let slot = &mut first_on_bus[usize::from(bus)];
            *slot = (*slot).into_iter().chain(*at).min();
        }
        let firsts: Vec<Instant> = first_on_bus.into_iter().flatten().collect();
        if let (Some(&lo), Some(&hi), true) =
            (firsts.iter().min(), firsts.iter().max(), firsts.len() > 1)
        {
            self.bus_skews.push(hi - lo);
        }
        self.latencies.extend(
            arrivals
                .iter()
                .map(|&at| at.saturating_duration_since(injected_at)),
        );
        if let (Some(&first), Some(&last)) = (arrivals.first(), arrivals.last()) {
            self.skews.push(last - first);
        }
        self.stopped = (
            self.stopped.0.min(arrivals.len()),
            self.stopped.1.max(arrivals.len()),
        );
        self.loop_estops += usize::from(loop_estopped);
    }

    pub(crate) fn finish<const N: usize>(
        mut self,
        cfg: &RigConfig<N>,
        label: &'static str,
        fault: Fault,
        bounds: &Bounds,
    ) -> Isolation {
        self.latencies.sort();
        self.skews.sort();
        self.bus_skews.sort();
        Isolation {
            axes: N,
            buses: cfg.buses.min(N),
            policy: label,
            fault,
            trials: self.trials,
            bound: fault.bound(bounds),
            latencies: self.latencies,
            skews: self.skews,
            bus_skews: self.bus_skews,
            stopped: self.stopped,
            loop_estops: self.loop_estops,
            unrelated: self.unrelated,
        }
    }
}

/// `fault` on axis 0 of a rig built from `cfg` (its policy is named `label`): repeated `trials` times on a fresh rig, injected
/// mid-run at a different phase of the drive streams each time, then counting which axes got an Estop frame and how long it took.
pub fn isolation<const N: usize>(
    cfg: RigConfig<N>,
    fault: Fault,
    label: &'static str,
    trials: usize,
) -> Result<Isolation, ShardError> {
    if let Some(rt) = cfg.rt {
        rt::enter(&rt);
    }
    let mut tally = Tally::new(&cfg);
    let sweep = cfg
        .detection
        .heartbeat_period
        .max(cfg.detection.estimate_period);
    // Long enough for the fault to be seen and acted on, with room for a slow trial.
    let (.., bounds) = plan(&cfg)?;
    let settle = 2 * fault.bound(&bounds) + Duration::from_millis(50);
    for trial in 0..trials {
        let mut rig = Rig::<N>::build(cfg)?;
        let (loop_cfg, mut controller, mut guard) =
            (rig.loop_config(3.0), rig.controller(), rig.watchdog());
        let stop = StopFlag::new();
        let bus_of = rig.assignment.bus_of;
        let Rig {
            node,
            sensor,
            motor,
            ..
        } = &mut rig;
        let (report, injected_at) = thread::scope(|s| {
            let injector = s.spawn(|| {
                thread::sleep(
                    Duration::from_millis(500)
                        + sweep.mul_f64((trial as f64 + 0.5) / trials as f64),
                );
                let at = Instant::now();
                fault.inject(node);
                thread::sleep(settle);
                stop.stop();
                at
            });
            let (report, ..) = run_loop(
                &loop_cfg,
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
        tally.trial(
            &bus_of,
            injected_at,
            &node.estop_times(),
            report.estop_reason.is_some(),
        );
    }
    Ok(tally.finish(&cfg, label, fault, &bounds))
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
            "{:>2} axes on {} bus(es), {:<14} {:<14} {} trials: stopped {}..{} axes, loop e-stopped in {}; latency p50 {:.1} p99 {:.1} max {:.1} ms (bound {:.1} ms); arrival skew across axes p50 {:.2} max {:.2} ms",
            self.axes,
            self.buses,
            self.policy,
            self.fault.to_string(),
            self.trials,
            self.stopped.0,
            self.stopped.1,
            self.loop_estops,
            ms(quantile(&self.latencies, 0.5)),
            ms(quantile(&self.latencies, 0.99)),
            ms(quantile(&self.latencies, 1.0)),
            ms(self.bound),
            ms(quantile(&self.skews, 0.5)),
            ms(quantile(&self.skews, 1.0))
        )?;
        if self.unrelated > 0 {
            write!(f, "; other axes also stopped in {} trials", self.unrelated)?;
        }
        if !self.bus_skews.is_empty() {
            write!(
                f,
                "; between buses' first Estop p50 {:.2} max {:.2} ms",
                ms(quantile(&self.bus_skews, 0.5)),
                ms(quantile(&self.bus_skews, 1.0))
            )?;
        }
        Ok(())
    }
}
