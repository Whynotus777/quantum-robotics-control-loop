//! CI gate on simulated time: every fault class is detected and stopped in under 20 ms at 12 axes on 2 buses and at 12 and 24 axes on 4 buses at 500 Hz under both fault policies, healthy runs never trip, and the figures repeat exactly for a seed, independent of how loaded the host is.

use std::cell::Cell;
use std::time::{Duration, Instant};

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::FaultPolicy;
use quantum_control_core::can::fleet::{quantile, Fault, Isolation};
use quantum_control_core::can::odrive::ODrive;
use quantum_control_core::can::scenarios::{RigConfig, MAX_BUS_UTILISATION};
use quantum_control_core::can::shard::assign;
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simrun::{healthy_runs, isolation, run, SimRig};
use quantum_control_core::can::simtime::{Injection, SimWorld};
use quantum_control_core::clock::Clock;
use quantum_control_core::traits::SensorInput;
use quantum_control_core::{run_loop_with, StopFlag};

const LIMIT: Duration = Duration::from_millis(20);
const TRIALS: usize = 30;
const SEED: u64 = 7;
const FAULTS: [Fault; 3] = [Fault::AxisError, Fault::EstimatesLost, Fault::HeartbeatLost];

fn config<const N: usize>(buses: usize, bus_policy: bool) -> RigConfig<N> {
    config_at(buses, bus_policy, 500.0, Detection::FAST)
}

fn config_at<const N: usize>(
    buses: usize,
    bus_policy: bool,
    loop_hz: f64,
    detection: Detection,
) -> RigConfig<N> {
    let budget = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);
    let codec = ODrive::<N>::new(std::array::from_fn(|i| i as u8 + 1)).expect("node ids");
    let bus_of = assign::<N>(&budget, buses, &codec.traffic(loop_hz, &detection))
        .expect("fits")
        .bus_of;
    RigConfig {
        policy: if bus_policy {
            FaultPolicy::AxisGroups(bus_of)
        } else {
            FaultPolicy::AllAxes
        },
        buses,
        detection,
        loop_hz,
        ..Default::default()
    }
}

fn table<const N: usize>(buses: usize, bus_policy: bool, seed: u64) -> Vec<Isolation> {
    table_at(buses, bus_policy, seed, config::<N>)
}

fn table_at<const N: usize>(
    buses: usize,
    bus_policy: bool,
    seed: u64,
    config: fn(usize, bool) -> RigConfig<N>,
) -> Vec<Isolation> {
    let label = if bus_policy {
        "fault's bus"
    } else {
        "all axes"
    };
    FAULTS
        .map(|fault| {
            isolation(config(buses, bus_policy), fault, label, TRIALS, seed).expect("fits")
        })
        .into()
}

fn gate<const N: usize>(buses: usize) {
    gate_with(buses, config::<N>);
}

fn gate_with<const N: usize>(buses: usize, config: fn(usize, bool) -> RigConfig<N>) {
    for bus_policy in [false, true] {
        let on_bus_zero = N.div_ceil(buses);
        for run in table_at::<N>(buses, bus_policy, SEED, config) {
            println!("{run}");
            let worst = quantile(&run.latencies, 1.0);
            assert!(worst <= run.bound && run.bound < LIMIT, "{run}");
            assert!(
                run.latencies.len() >= TRIALS,
                "every trial stopped an axis: {run}"
            );
            assert_eq!(
                run.unrelated, 0,
                "no axis outside the policy is stopped: {run}"
            );
            if bus_policy {
                assert_eq!(run.loop_estops, 0, "{run}");
                assert!(
                    run.stopped.0 == run.stopped.1 && run.stopped.0 <= on_bus_zero,
                    "{run}"
                );
            } else {
                assert_eq!(run.loop_estops, TRIALS, "{run}");
                assert_eq!(run.stopped, (N, N), "{run}");
            }
        }
    }
}

#[test]
fn twelve_axes_on_two_buses_meet_the_bound() {
    gate::<12>(2);
}

#[test]
fn twelve_axes_on_four_buses_meet_the_bound() {
    gate::<12>(4);
}

#[test]
fn twenty_four_axes_on_four_buses_meet_the_bound() {
    gate::<24>(4);
}

#[test]
fn twenty_four_axes_on_six_buses_at_1_khz_meet_the_bound() {
    gate_with(6, |buses, bus_policy| {
        config_at::<24>(buses, bus_policy, 1000.0, Detection::FAST_1KHZ)
    });
}

#[test]
fn the_fd_24x3_preset_fits_its_buses_passes_check_queuing_and_meets_the_bound() {
    let cfg = RigConfig::<24>::fd_24x3();
    let codec = ODrive::<24>::new(std::array::from_fn(|i| i as u8 + 1)).expect("node ids");
    let traffic = codec.traffic(cfg.loop_hz, &cfg.detection);
    let assignment = assign::<24>(&cfg.budget, cfg.buses, &traffic).expect("fd-24x3 fits");
    let bounds = cfg.detection.bounds(cfg.loop_hz, assignment.stop_delay);
    assert_eq!(assignment.buses(), 3);
    for &(axes, load) in &assignment.loads {
        assert_eq!(axes, 8);
        assert!(load.utilisation <= MAX_BUS_UTILISATION, "{load:?}");
        cfg.detection
            .check_queuing(
                &cfg.budget,
                axes,
                &codec.traffic(cfg.loop_hz, &cfg.detection),
            )
            .expect("queuing stays inside the detector tolerance");
    }
    assert!(
        bounds.estimates_lost.max(bounds.heartbeat_lost) < LIMIT,
        "{bounds}"
    );
    assert!(bounds.axis_error < LIMIT, "{bounds}");
}

#[test]
fn a_config_beyond_a_buss_capacity_is_refused_and_the_buses_it_needs_are_named() {
    let codec = ODrive::<1>::new([1]).expect("node id");
    let traffic = codec.traffic(1000.0, &Detection::FAST_1KHZ);
    let classic = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);
    let fd = BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION);
    for (budget, per_bus, buses) in [(classic, 4, 6), (fd, 10, 3)] {
        let err = assign::<24>(&budget, buses - 1, &traffic).expect_err("one bus short");
        assert_eq!(
            (err.source.max_axes, err.min_buses),
            (per_bus, Some(buses)),
            "{err}"
        );
        let fits = assign::<24>(&budget, buses, &traffic).expect("fits");
        let bound = Detection::FAST_1KHZ.bounds(1000.0, fits.stop_delay);
        assert!(
            bound.estimates_lost.max(bound.heartbeat_lost) < LIMIT,
            "{bound}"
        );
    }
}

#[test]
fn healthy_runs_never_trip_and_carry_no_more_than_computed() {
    for seed in 1..=4 {
        for bus_policy in [false, true] {
            let fleet = run(config::<24>(4, bus_policy), 3.0, seed).expect("fits");
            let who = format!("seed {seed}, bus policy {bus_policy}");
            assert!(fleet.run.report.estop_reason.is_none(), "{who}");
            assert_eq!((fleet.stopped_axes, fleet.isolated), (0, 0), "{who}");
            assert_eq!(fleet.run.report.deadline_misses, 0, "{who}");
            for (m, (_, load)) in fleet.run.measured.iter().zip(&fleet.run.per_bus) {
                assert!(m.bits_per_s <= load.worst_bps, "{who}: {m:?} over {load:?}");
            }
        }
    }
}

#[test]
fn a_seed_fixes_every_figure_and_another_seed_moves_them() {
    let latencies = |seed| {
        table::<12>(2, false, seed)
            .into_iter()
            .map(|i| i.latencies)
            .collect::<Vec<_>>()
    };
    assert_eq!(latencies(3), latencies(3));
    assert_ne!(latencies(3), latencies(4));
}

#[test]
fn a_backlog_of_drive_frames_at_start_does_not_isolate_healthy_buses() {
    for backlog_ms in [50, 80] {
        let cfg = config::<24>(4, true);
        let mut rig = SimRig::<24>::build_with_backlog(cfg, 1, Duration::from_millis(backlog_ms))
            .expect("fits");
        let loop_cfg = rig.loop_config(1.0);
        let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
        let (report, ..) = run_loop_with(
            &rig.world,
            &loop_cfg,
            &mut rig.sensor,
            &mut rig.motor,
            &mut controller,
            &mut guard,
            &mut |_| [1.0; 24],
            &StopFlag::new(),
        );
        let stopped = rig.world.estop_times().iter().flatten().count();
        assert!(
            report.estop_reason.is_none(),
            "{backlog_ms} ms backlog: {:?}",
            report.estop_reason
        );
        assert_eq!(
            (rig.faults.mask(), stopped),
            (0, 0),
            "{backlog_ms} ms backlog isolated a healthy bus"
        );
    }
}

#[test]
fn a_second_stall_inside_the_grace_window_does_not_isolate_healthy_buses() {
    let mut rig = SimRig::<24>::build(config::<24>(4, true), 1).expect("fits");
    // Reads every 2 ms, then two host stalls back to back: the first (13 ms) is forgiven, the second (24 ms) is not, and
    // its backlog is deeper than one read drains, so silence must be judged by arrival and not by the clock.
    for pause_ms in [2, 2, 13, 24, 2, 2, 2] {
        let until = rig.world.now() + Duration::from_millis(pause_ms);
        rig.world.run_until(until);
        rig.sensor.read().expect("a healthy sample");
        assert_eq!(rig.faults.mask(), 0, "a stall was blamed on the drives");
    }
}

#[test]
fn a_dead_drive_behind_a_start_up_backlog_is_isolated_within_budget() {
    let cfg = config::<24>(4, true);
    let mut rig =
        SimRig::<24>::build_with_backlog(cfg, 1, Duration::from_millis(50)).expect("fits");
    let injected_at = rig.world.now();
    rig.world.schedule(injected_at, 0, Injection::MuteEstimates);
    let loop_cfg = rig.loop_config(0.2);
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    run_loop_with(
        &rig.world,
        &loop_cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut |_| [1.0; 24],
        &StopFlag::new(),
    );
    rig.world
        .run_until(rig.world.now() + Duration::from_millis(20));
    let stops = rig.world.estop_times();
    let latency = stops[0].expect("the dead drive's bus was stopped") - injected_at;
    assert!(latency < Duration::from_millis(20), "{latency:?}");
    assert_eq!(stops.iter().flatten().count(), 6, "only its own bus");
}

/// A host that freezes for `stall` at its `at`th wait while the world, drives and bus carry on.
struct Frozen<'a> {
    world: &'a SimWorld,
    waits: Cell<usize>,
    at: usize,
    stall: Duration,
}

impl Clock for Frozen<'_> {
    fn now(&self) -> Instant {
        self.world.now()
    }

    fn sleep_until(&self, deadline: Instant, spin_tail: Duration) {
        self.world.sleep_until(deadline, spin_tail);
        self.waits.set(self.waits.get() + 1);
        if self.waits.get() == self.at {
            self.world.run_until(self.world.now() + self.stall);
        }
    }
}

#[test]
fn a_host_stall_does_not_starve_the_drives_because_the_loop_resyncs_instead_of_catching_up() {
    for stall_ms in [40, 60] {
        let mut rig = SimRig::<24>::build(config::<24>(4, true), 1).expect("fits");
        let clock = Frozen {
            world: &rig.world,
            waits: Cell::new(0),
            at: 50,
            stall: Duration::from_millis(stall_ms),
        };
        let loop_cfg = rig.loop_config(0.4);
        let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
        let (report, ..) = run_loop_with(
            &clock,
            &loop_cfg,
            &mut rig.sensor,
            &mut rig.motor,
            &mut controller,
            &mut guard,
            &mut |_| [1.0; 24],
            &StopFlag::new(),
        );
        let stopped = rig.world.estop_times().iter().flatten().count();
        let who = format!("{stall_ms} ms stall: {:?}", report.estop_reason);
        assert!(report.estop_reason.is_none(), "{who}");
        assert_eq!(
            (rig.faults.mask(), stopped),
            (0, 0),
            "{who}: drives isolated"
        );
        // The loop resyncs to the next period boundary after a stall, so no late cycle runs back to back and none is coalesced.
        assert_eq!(
            report.stats.coalesced_writes, 0,
            "{who}: a late cycle ran back to back"
        );
    }
}

#[test]
fn estimates_tolerate_the_lateness_that_trips_a_single_tolerance_of_1_8() {
    // Drives with the assumed firmware noise and frames up to 4 ms late (beyond the default 3 ms): 16 healthy 2 s runs.
    let fleet = |detection| {
        let node = SimOdriveConfig {
            late_delay: Duration::from_millis(4),
            ..SimOdriveConfig::default().with_firmware_jitter()
        };
        let cfg = RigConfig::<24> {
            node,
            detection,
            ..config::<24>(4, false)
        };
        healthy_runs(cfg, 2.0, 1..17).expect("fits").tripped
    };
    let one_tolerance = Detection {
        estimate_tolerance: 1.8,
        ..Detection::FAST
    };
    assert!(
        fleet(one_tolerance) > 0,
        "the case no longer separates the two"
    );
    assert_eq!(fleet(Detection::FAST), 0);
}
