//! The fleet scenarios on simulated time (fault-isolation latency and healthy-run bus load), so every figure is a function of the seed alone and a CI gate can hold them to a number instead of to a quiet host.
//!
//! The loop, sensor, motor, codec, watchdog and detectors are the ones the wall-clock scenarios run; only the clock and
//! the bus beneath them differ ([`SimWorld`]). Differences from the threaded rig: each axis has its own random phase of its
//! periods, frames really queue behind each other on the bus and arbitrate by id, the loop's work takes no time of its
//! own, and nothing on the host can stall. So these figures bound the protocol and the detectors, not a loaded host.

use std::ops::Range;
use std::time::Duration;

use super::detection::Bounds;
use super::driver::{CanMotor, CanSensor, JointFaults};
use super::fleet::{Fault, FleetRun, HealthyRuns, Isolation, Measured, Tally};
use super::odrive::ODrive;
use super::scenarios::{plan, watchdog, RigConfig, DAMPING, INERTIA, KD, KP, SENSOR_TIMEOUT};
use super::shard::{Assignment, ShardError};
use super::sim_odrive::SimOdriveConfig;
use super::simtime::{SimBus, SimWorld};
use super::ControlMode;
use crate::clock::Clock;
use crate::{run_loop_with, LoopConfig, PdController, StopFlag, Watchdog};

/// Virtual time the drives talk before the host starts judging them, as a bring-up waits for every axis to report.
const WARM_UP: Duration = Duration::from_millis(50);
/// Quiet time before the fault in an isolation trial, and after the loop for Estop frames to cross the bus.
const LEAD_IN: Duration = Duration::from_millis(100);
const DRAIN: Duration = Duration::from_millis(20);

/// The real loop pieces and `N` simulated drives wired over a [`SimWorld`], every axis armed and reporting.
pub struct SimRig<const N: usize> {
    pub world: SimWorld,
    pub sensor: CanSensor<SimBus, ODrive<N>, N>,
    pub motor: CanMotor<SimBus, ODrive<N>, N>,
    pub faults: JointFaults,
    pub assignment: Assignment<N>,
    pub bounds: Bounds,
    loop_hz: f64,
}

impl<const N: usize> SimRig<N> {
    /// Checks the bus budget like [`Rig::build`] (time compression `cfg.k` is not used), then starts the drives from `seed`.
    pub fn build(cfg: RigConfig<N>, seed: u64) -> Result<Self, ShardError> {
        Self::build_with_backlog(cfg, seed, WARM_UP)
    }

    /// [`Self::build`] with the sensor's buses listening from the start and the drives talking for `backlog` before the sensor is
    /// built, so it starts with that much unread traffic, as a host that resumes after a stall does.
    pub fn build_with_backlog(
        cfg: RigConfig<N>,
        seed: u64,
        backlog: Duration,
    ) -> Result<Self, ShardError> {
        let (codec, assignment, bounds) = plan(&cfg)?;
        let used = assignment.buses();
        let world = SimWorld::new(
            used,
            cfg.budget.bitrate_bps,
            &assignment.bus_of,
            &codec.nodes(),
            SimOdriveConfig {
                estimate_period: cfg.detection.estimate_period,
                heartbeat_period: cfg.detection.heartbeat_period,
                seed,
                ..cfg.node
            },
            (INERTIA, DAMPING),
        );
        let mut hosts: Vec<_> = (0..used).map(|b| world.endpoint(b, false)).collect();
        for joint in 0..N {
            for frame in codec.arm_frames(joint, ControlMode::Torque) {
                crate::can::FrameBus::send(
                    &mut hosts[usize::from(assignment.bus_of[joint])],
                    &frame,
                )
                .expect("arm");
            }
        }
        let listeners: Vec<_> = (0..used).map(|b| world.endpoint(b, true)).collect();
        let start = world.now();
        world.run_until(start + backlog);
        let faults = JointFaults::default();
        let period = Duration::from_secs_f64(1.0 / cfg.loop_hz);
        let sensor = CanSensor::sharded(listeners, codec, period / 4)
            .with_health_timeout(cfg.detection.heartbeat_timeout())
            .with_feedback_timeout(cfg.detection.estimate_timeout())
            .with_fault_policy(cfg.policy, faults.clone());
        let motor = CanMotor::sharded(hosts, assignment.bus_of, codec).with_faults(faults.clone());
        Ok(Self {
            world,
            sensor,
            motor,
            faults,
            assignment,
            bounds,
            loop_hz: cfg.loop_hz,
        })
    }

    /// A loop for `sim_seconds` that returns at the first e-stop.
    pub fn loop_config(&self, sim_seconds: f64) -> LoopConfig {
        LoopConfig {
            hz: self.loop_hz,
            duration: Duration::from_secs_f64(sim_seconds),
            run_after_estop: false,
            ..Default::default()
        }
    }

    pub fn controller(&self) -> PdController<N> {
        PdController::uniform(KP, KD)
    }

    pub fn watchdog(&self) -> Watchdog<N> {
        watchdog(SENSOR_TIMEOUT)
    }
}

/// [`fleet::isolation`](super::fleet::isolation) on simulated time: `fault` on axis 0, injected at `trials` evenly spread
/// phases of the drives' periods, on a fresh rig started from `seed` each time.
pub fn isolation<const N: usize>(
    cfg: RigConfig<N>,
    fault: Fault,
    label: &'static str,
    trials: usize,
    seed: u64,
) -> Result<Isolation, ShardError> {
    let mut tally = Tally::new(&cfg);
    let sweep = cfg
        .detection
        .heartbeat_period
        .max(cfg.detection.estimate_period);
    let (.., bounds) = plan(&cfg)?;
    let settle = 2 * fault.bound(&bounds) + Duration::from_millis(50);
    for trial in 0..trials {
        let mut rig = SimRig::<N>::build(cfg, seed)?;
        let injected_at =
            rig.world.now() + LEAD_IN + sweep.mul_f64((trial as f64 + 0.5) / trials as f64);
        rig.world.schedule(injected_at, 0, fault.injection());
        let loop_cfg = rig.loop_config((LEAD_IN + sweep + settle).as_secs_f64());
        let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
        let (report, ..) = run_loop_with(
            &rig.world,
            &loop_cfg,
            &mut rig.sensor,
            &mut rig.motor,
            &mut controller,
            &mut guard,
            &mut |_| [1.0; N],
            &StopFlag::new(),
        );
        rig.world.run_until(rig.world.now() + DRAIN);
        tally.trial(
            &rig.assignment.bus_of,
            injected_at,
            &rig.world.estop_times(),
            report.estop_reason.is_some(),
        );
    }
    Ok(tally.finish(&cfg, label, fault, &bounds))
}

/// [`run`] on every seed of `seeds`, counting the runs in which the loop e-stopped or any axis was isolated.
pub fn healthy_runs<const N: usize>(
    cfg: RigConfig<N>,
    sim_seconds: f64,
    seeds: Range<u64>,
) -> Result<HealthyRuns, ShardError> {
    let runs = seeds.clone().count();
    let mut tripped = 0;
    for seed in seeds {
        let fleet = run(cfg, sim_seconds, seed)?;
        tripped += usize::from(fleet.run.report.estop_reason.is_some() || fleet.isolated > 0);
    }
    Ok(HealthyRuns { runs, tripped })
}

/// A fault-free run: the fleet figures plus how many axes any Estop frame or fault isolation touched.
pub struct SimFleet<const N: usize> {
    pub run: FleetRun<N>,
    /// Axes that received an Estop frame.
    pub stopped_axes: usize,
    /// Axes the sensor isolated as faulty.
    pub isolated: u32,
}

/// [`fleet::run`](super::fleet::run) on simulated time: `N` axes holding a sinusoid for `sim_seconds`, with bus load measured
/// from the bits the model really carried.
pub fn run<const N: usize>(
    cfg: RigConfig<N>,
    sim_seconds: f64,
    seed: u64,
) -> Result<SimFleet<N>, ShardError> {
    let mut rig = SimRig::<N>::build(cfg, seed)?;
    let loop_cfg = rig.loop_config(sim_seconds);
    let before = rig.world.traffic();
    let mut setpoint = |t: Duration| {
        std::array::from_fn(|i| (std::f64::consts::TAU * 0.5 * t.as_secs_f64() + i as f64).sin())
    };
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    let (report, ..) = run_loop_with(
        &rig.world,
        &loop_cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut setpoint,
        &StopFlag::new(),
    );
    let seconds = report.elapsed.as_secs_f64();
    let measured = rig
        .world
        .traffic()
        .into_iter()
        .zip(before)
        .map(|((frames, bits), (f0, b0))| Measured {
            frames_per_s: (frames - f0) as f64 / seconds,
            bits_per_s: (bits - b0) as f64 / seconds,
        })
        .collect();
    let d = &cfg.detection;
    Ok(SimFleet {
        stopped_axes: rig.world.estop_times().iter().flatten().count(),
        isolated: rig.faults.mask().count_ones(),
        run: FleetRun {
            cfg,
            computed_worst_bps: rig.assignment.loads[0].1.worst_bps,
            computed_utilisation: rig.assignment.loads[0].1.utilisation,
            per_bus: rig.assignment.loads.clone(),
            expected_frames_per_s: N as f64
                * (cfg.loop_hz
                    + d.estimate_period.as_secs_f64().recip()
                    + d.heartbeat_period.as_secs_f64().recip()),
            measured,
            report,
            bounds: rig.bounds,
        },
    })
}
