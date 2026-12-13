//! End-to-end scenarios that run the real loop through the real ODrive codec against the simulated node (step response vs the direct-sim path, a time-compressed soak, and heartbeat-loss and axis-error e-stops with measured latency), so drive-integration regressions show up as numbers before any hardware exists.
//!
//! Time compression: the plant integrates wall-clock time, so a run is sped up by `k` by scaling everything
//! that has a time constant. The loop rate and the node periods scale by `k`, inertia by 1/k^2, damping by 1/k
//! and the derivative gain by 1/k, which makes one wall second at `k` behave like `k` simulated seconds.

use std::fmt;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use super::bus_load::{BusBudget, BusLoad, BusMeter};
use super::detection::{Bounds, Detection};
use super::driver::{CanMotor, CanSensor, FaultPolicy, JointFaults};
use super::mem::{MemBus, MemHub};
use super::odrive::{ODrive, ESTOP_REQUESTED};
use super::shard::{assign, Assignment, ShardError};
use super::sim_odrive::{SimOdrive, SimOdriveConfig, SimOdriveStats};
use super::{ControlMode, FrameBus};
use crate::rt::{self, RtConfig, RtOutcome};
use crate::safety::EstopReason;
use crate::sim::{shared_plant, SharedMotor, SimMotor, SimSensor};
use crate::step::{step_metrics, Recorder, StepMetrics};
use crate::{run_loop, LoopConfig, LoopReport, PdController, SafetyConfig, StopFlag, Watchdog};

pub(crate) const INERTIA: f64 = 0.02;
pub(crate) const DAMPING: f64 = 0.05;
pub(crate) const KP: f64 = 4.0;
pub(crate) const KD: f64 = 0.4;
/// Loop rate of every scenario at compression 1.
pub const LOOP_HZ: f64 = 500.0;
/// Share of the bus a configuration may use by default; the rest is headroom for retries, e-stop bursts and other nodes.
pub const MAX_BUS_UTILISATION: f64 = 0.7;
/// Step response timing shared by the direct and CAN runs.
const STEP_AT: f64 = 0.2;
/// Simulated-time limits: three missed estimates and three and a half missed heartbeats.
pub(crate) const SENSOR_TIMEOUT: Duration = Duration::from_millis(35);
/// Wall-clock floor for the scaled timeouts, so a compressed run is not tripped by ordinary scheduler hiccups.
const TIMEOUT_FLOOR: Duration = Duration::from_millis(250);
/// Consecutive late cycles tolerated: scenarios measure misses instead of dying on a busy host.
const LENIENT_OVERRUNS: u64 = 1_000_000;

/// How a [`Rig`] is wired: speed, bus, fault containment and whether sent frames are metered.
#[derive(Debug, Clone, Copy)]
pub struct RigConfig<const N: usize> {
    /// Time compression (see the module docs).
    pub k: f64,
    /// Loop rate at compression 1.
    pub loop_hz: f64,
    /// Drive behaviour; its estimate and heartbeat periods are replaced by those of `detection`.
    pub node: SimOdriveConfig,
    /// How often the drives report and how long silence is tolerated.
    pub detection: Detection,
    /// Each bus the config must fit; the rig is refused if the computed worst case exceeds it.
    pub budget: BusBudget,
    /// CAN buses to spread the axes over (at least 1; the assignment is automatic and refused if none fits).
    pub buses: usize,
    pub policy: FaultPolicy<N>,
    /// Count every frame sent (costs CPU per send, so leave off when timing the loop).
    pub meter: bool,
    /// Real-time scheduling for the thread that runs the loop (the drives' is `node.rt`); applied by the wall-clock fleet runs.
    pub rt: Option<RtConfig>,
}

impl RigConfig<24> {
    /// The named preset `fd-24x3`: 24 axes at 1 kHz on 3 CAN FD buses (1 Mbit/s arbitration, 5 Mbit/s data, 8 axes each), FAST_1KHZ detection.
    pub fn fd_24x3() -> Self {
        Self {
            loop_hz: 1000.0,
            detection: Detection::FAST_1KHZ,
            budget: BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            buses: 3,
            ..Self::default()
        }
    }
}

impl<const N: usize> Default for RigConfig<N> {
    fn default() -> Self {
        Self {
            k: 1.0,
            loop_hz: LOOP_HZ,
            node: SimOdriveConfig::default(),
            detection: Detection::ODRIVE_DEFAULT,
            budget: BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
            buses: 1,
            policy: FaultPolicy::AllAxes,
            meter: false,
            rt: None,
        }
    }
}

/// The loop, codec and `N` simulated drives wired together over in-memory buses (one, or several with the axes sharded over them), with every axis armed.
pub struct Rig<const N: usize> {
    pub node: SimOdrive,
    pub sensor: CanSensor<MemBus, ODrive<N>, N>,
    pub motor: CanMotor<MemBus, ODrive<N>, N>,
    pub faults: JointFaults,
    /// One frame meter per bus, empty unless metering was asked for.
    pub meters: Vec<Arc<BusMeter>>,
    pub assignment: Assignment<N>,
    /// The computed worst-case load of the busiest bus.
    pub load: BusLoad,
    /// Worst-case detection latency of each fault class on this bus, at the loop's rate.
    pub bounds: Bounds,
    pub k: f64,
    loop_hz: f64,
}

impl<const N: usize> Rig<N> {
    /// One axis per node id 1..=N on the default 1 Mbit/s budget; panics if that bus cannot carry `N` axes.
    pub fn new(k: f64, node: SimOdriveConfig) -> Self {
        Self::build(RigConfig {
            k,
            node,
            ..Default::default()
        })
        .expect("default bus budget")
    }

    /// Checks the bus budget first, then starts the drives; the error says what would fit.
    pub fn build(cfg: RigConfig<N>) -> Result<Self, ShardError> {
        let k = cfg.k;
        let (codec, assignment, bounds) = plan(&cfg)?;
        let used = assignment.buses();
        let node = SimOdriveConfig {
            estimate_period: cfg.detection.estimate_period,
            heartbeat_period: cfg.detection.heartbeat_period,
            ..cfg.node
        };
        let meters: Vec<Arc<BusMeter>> = if cfg.meter {
            (0..used).map(|_| Arc::default()).collect()
        } else {
            Vec::new()
        };
        let hub = MemHub::with_meters(meters.clone());
        let plant: Arc<Mutex<SimMotor<N>>> = shared_plant(INERTIA / (k * k), DAMPING / k);
        let ends = |hub: &MemHub| (0..used).map(|b| hub.endpoint_on(b)).collect::<Vec<_>>();
        let drives = ends(&hub);
        let mut hosts = ends(&hub);
        let period = Duration::from_secs_f64(1.0 / (cfg.loop_hz * k));
        let faults = JointFaults::default();
        // Both host endpoints exist before the drive starts talking, so none of its first frames is missed.
        let sensor = CanSensor::sharded(ends(&hub), codec, period / 4)
            .with_health_timeout(scaled(cfg.detection.heartbeat_timeout(), k))
            .with_feedback_timeout(scaled(cfg.detection.estimate_timeout(), k))
            .with_fault_policy(cfg.policy, faults.clone());
        let motor =
            CanMotor::sharded(ends(&hub), assignment.bus_of, codec).with_faults(faults.clone());
        for joint in 0..N {
            for frame in codec.arm_frames(joint, ControlMode::Torque) {
                hosts[usize::from(assignment.bus_of[joint])]
                    .send(&frame)
                    .expect("arm");
            }
        }
        let node = SimOdrive::spawn_sharded(
            drives,
            assignment.bus_of,
            codec.nodes(),
            plant,
            node.compressed(k),
        );
        // Like a real bring-up, start judging the drives only once they are all talking.
        let deadline = Instant::now() + Duration::from_secs(1);
        while !node.all_reported() && Instant::now() < deadline {
            thread::sleep(Duration::from_micros(100));
        }
        Ok(Self {
            node,
            sensor,
            motor,
            faults,
            meters,
            load: assignment.loads[0].1,
            bounds,
            assignment,
            k,
            loop_hz: cfg.loop_hz,
        })
    }

    /// A loop for `sim_seconds` of simulated time that returns at the first e-stop.
    pub fn loop_config(&self, sim_seconds: f64) -> LoopConfig {
        LoopConfig {
            hz: self.loop_hz * self.k,
            duration: Duration::from_secs_f64(sim_seconds / self.k),
            run_after_estop: false,
            cpu_time: true,
            ..Default::default()
        }
    }

    pub fn controller(&self) -> PdController<N> {
        PdController::uniform(KP, KD / self.k)
    }

    pub fn watchdog(&self) -> Watchdog<N> {
        watchdog(scaled(SENSOR_TIMEOUT, self.k))
    }
}

/// The codec for axes `1..=N`, their assignment to buses within `cfg.budget` and the detection bounds that gives, or why it does not fit.
pub(crate) fn plan<const N: usize>(
    cfg: &RigConfig<N>,
) -> Result<(ODrive<N>, Assignment<N>, Bounds), ShardError> {
    let codec = ODrive::new(std::array::from_fn(|i| i as u8 + 1)).expect("node ids");
    let assignment = assign::<N>(
        &cfg.budget,
        cfg.buses,
        &codec.traffic(cfg.loop_hz, &cfg.detection),
    )?;
    let bounds = cfg.detection.bounds(cfg.loop_hz, assignment.stop_delay);
    Ok((codec, assignment, bounds))
}

fn scaled(timeout: Duration, k: f64) -> Duration {
    timeout.div_f64(k).max(TIMEOUT_FLOOR.min(timeout))
}

pub(crate) fn watchdog<const N: usize>(sensor_timeout: Duration) -> Watchdog<N> {
    Watchdog::new(SafetyConfig {
        sensor_timeout,
        max_consecutive_overruns: LENIENT_OVERRUNS,
        ..Default::default()
    })
}

#[derive(Debug, Clone, Copy)]
pub struct StepComparison {
    pub direct: StepMetrics,
    pub over_can: StepMetrics,
    pub node: SimOdriveStats,
}

/// The same 0 to `target` step through the direct simulated plant and through codec, bus and simulated drive.
pub fn step_comparison(target: f64, sim_seconds: f64) -> StepComparison {
    let setpoint = |t: Duration| {
        [if t.as_secs_f64() < STEP_AT {
            0.0
        } else {
            target
        }]
    };
    let capacity = (LOOP_HZ * sim_seconds) as usize + 8;

    let plant = shared_plant::<1>(INERTIA, DAMPING);
    let mut sensor = Recorder::new(SimSensor::new(plant.clone()), capacity);
    let cfg = LoopConfig {
        hz: LOOP_HZ,
        duration: Duration::from_secs_f64(sim_seconds),
        run_after_estop: false,
        ..Default::default()
    };
    let t0 = Instant::now();
    run_loop(
        &cfg,
        &mut sensor,
        &mut SharedMotor(plant),
        &mut PdController::<1>::uniform(KP, KD),
        &mut watchdog(SENSOR_TIMEOUT),
        &mut { setpoint },
        &StopFlag::new(),
    );
    let direct = step_metrics(&sensor.seconds_since(t0), target, STEP_AT);

    let rig = Rig::<1>::new(1.0, SimOdriveConfig::default());
    let (cfg, mut controller, mut guard) = (
        rig.loop_config(sim_seconds),
        rig.controller(),
        rig.watchdog(),
    );
    let Rig {
        node,
        sensor,
        mut motor,
        ..
    } = rig;
    let mut recorder = Recorder::new(sensor, capacity);
    let t0 = Instant::now();
    run_loop(
        &cfg,
        &mut recorder,
        &mut motor,
        &mut controller,
        &mut guard,
        &mut { setpoint },
        &StopFlag::new(),
    );
    let over_can = step_metrics(&recorder.seconds_since(t0), target, STEP_AT);
    StepComparison {
        direct,
        over_can,
        node: node.stats(),
    }
}

impl fmt::Display for StepComparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (d, c) = (&self.direct, &self.over_can);
        let ms = |t: Option<f64>| t.map_or(f64::NAN, |t| t * 1e3);
        writeln!(f, "                       direct    via ODrive CAN")?;
        writeln!(
            f,
            "  rise time 10-90%   {:7.0} ms   {:7.0} ms",
            ms(d.rise_time_s),
            ms(c.rise_time_s)
        )?;
        writeln!(
            f,
            "  peak overshoot     {:7.2} %    {:7.2} %",
            d.overshoot_pct, c.overshoot_pct
        )?;
        writeln!(
            f,
            "  settling time (2%) {:7.0} ms   {:7.0} ms",
            d.settling_time_s * 1e3,
            c.settling_time_s * 1e3
        )?;
        write!(
            f,
            "  final value        {:7.4}      {:7.4}",
            d.final_value, c.final_value
        )
    }
}

pub struct Soak {
    pub sim_seconds: f64,
    pub wall: Duration,
    pub k: f64,
    pub report: LoopReport,
    pub node: SimOdriveStats,
    /// What real-time mode got, when it was requested.
    pub rt: Option<RtOutcome>,
}

/// A sinusoidal tracking run of `sim_seconds` simulated seconds in about `sim_seconds / k` wall seconds, over a
/// bus with 2 ms of jitter and 1 % frame loss, counting deadline misses. With `rt`, the calling thread goes
/// real-time (see [`rt::enter`], which outlives the call) and sleeps to absolute deadlines.
pub fn soak(sim_seconds: f64, k: f64, rt: Option<RtConfig>) -> Soak {
    let node = SimOdriveConfig {
        jitter: Duration::from_millis(2),
        drop_probability: 0.01,
        ..Default::default()
    };
    let mut rig = Rig::<1>::new(k, node);
    let mut cfg = rig.loop_config(sim_seconds);
    cfg.absolute_sleep = rt.is_some();
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    // After the drive thread exists, so only the loop thread is real-time.
    let rt = rt.map(|c| rt::enter(&c));
    let mut setpoint = |t: Duration| [(std::f64::consts::TAU * 0.5 * k * t.as_secs_f64()).sin()];
    let started = Instant::now();
    let (report, ..) = run_loop(
        &cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut setpoint,
        &StopFlag::new(),
    );
    Soak {
        sim_seconds,
        wall: started.elapsed(),
        k,
        report,
        node: rig.node.stats(),
        rt,
    }
}

impl fmt::Display for Soak {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let r = &self.report;
        writeln!(
            f,
            "soak: {:.0} s simulated in {:.1} s wall (x{}), {} cycles at {:.0} Hz",
            self.sim_seconds,
            self.wall.as_secs_f64(),
            self.k,
            r.summary.cycles,
            r.achieved_hz
        )?;
        writeln!(
            f,
            "  deadline misses : {} ({:.3} % of cycles)   e-stop: {:?}",
            r.deadline_misses,
            100.0 * r.deadline_misses as f64 / r.summary.cycles.max(1) as f64,
            r.estop_reason
        )?;
        if let Some(rt) = &self.rt {
            writeln!(f, "  real-time       : {rt}")?;
        }
        write!(
            f,
            "  drive           : {} estimates, {} heartbeats, {} frames dropped",
            self.node.estimates_sent, self.node.heartbeats_sent, self.node.frames_dropped
        )
    }
}

pub struct EstopRun {
    pub reason: Option<EstopReason>,
    /// From the injection to the Estop frame reaching the drive; `None` if the loop never e-stopped.
    pub latency: Option<Duration>,
    pub report: LoopReport,
}

/// Runs the loop holding 1 rad, calls `inject` on the drive after `inject_at`, and measures how long the loop
/// takes to get an Estop frame to the drive.
fn estop_after(inject_at: Duration, inject: impl Fn(&SimOdrive) + Sync) -> EstopRun {
    let mut rig = Rig::<1>::new(1.0, SimOdriveConfig::default());
    let cfg = rig.loop_config(3.0);
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    let Rig {
        node,
        sensor,
        motor,
        ..
    } = &mut rig;
    let (report, injected_at) = thread::scope(|s| {
        let injector = s.spawn(|| {
            thread::sleep(inject_at);
            let at = Instant::now();
            inject(node);
            at
        });
        let (report, ..) = run_loop(
            &cfg,
            sensor,
            motor,
            &mut controller,
            &mut guard,
            &mut |_| [1.0],
            &StopFlag::new(),
        );
        // Let an injection that lands after a quiet loop still be timestamped, then join.
        (report, injector.join().expect("injector"))
    });
    // The loop returns as it sends the Estop frame; give the drive thread a moment to receive it.
    let deadline = Instant::now() + Duration::from_millis(100);
    while node.estop_received_at().is_none()
        && report.estop_reason.is_some()
        && Instant::now() < deadline
    {
        thread::sleep(Duration::from_micros(100));
    }
    EstopRun {
        reason: report.estop_reason,
        latency: node
            .estop_received_at()
            .map(|at| at.saturating_duration_since(injected_at)),
        report,
    }
}

/// Heartbeats stop while encoder estimates keep flowing.
pub fn heartbeat_loss() -> EstopRun {
    estop_after(Duration::from_millis(530), |node| {
        node.mute_heartbeats(0, true)
    })
}

/// The drive raises an axis error (ESTOP_REQUESTED bit) and idles; its next heartbeat reports it.
pub fn axis_error() -> EstopRun {
    estop_after(Duration::from_millis(530), |node| {
        node.inject_axis_error(0, ESTOP_REQUESTED)
    })
}

impl fmt::Display for EstopRun {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match (self.reason, self.latency) {
            (Some(reason), Some(latency)) => write!(
                f,
                "e-stop {reason:?} at cycle {}; injection to Estop frame at the drive: {:.1} ms",
                self.report.estop_cycle.unwrap_or_default(),
                latency.as_secs_f64() * 1e3
            ),
            _ => write!(f, "NO E-STOP (final state {:?})", self.report.final_safety),
        }
    }
}
