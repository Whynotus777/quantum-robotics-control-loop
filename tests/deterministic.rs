//! CI gate on simulated time: every fault class is detected and stopped in under 20 ms at 12 axes on 2 buses and at 12 and 24 axes on 4 buses at 500 Hz under both fault policies, healthy runs never trip, and the figures repeat exactly for a seed, independent of how loaded the host is.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::FaultPolicy;
use quantum_control_core::can::fleet::{quantile, Fault, Isolation};
use quantum_control_core::can::odrive::ODrive;
use quantum_control_core::can::scenarios::{RigConfig, MAX_BUS_UTILISATION};
use quantum_control_core::can::shard::assign;
use quantum_control_core::can::simrun::{isolation, run};

const LIMIT: Duration = Duration::from_millis(20);
const TRIALS: usize = 30;
const SEED: u64 = 7;
const FAULTS: [Fault; 3] = [Fault::AxisError, Fault::EstimatesLost, Fault::HeartbeatLost];

fn config<const N: usize>(buses: usize, bus_policy: bool) -> RigConfig<N> {
    let budget = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);
    let detection = Detection::FAST;
    let codec = ODrive::<N>::new(std::array::from_fn(|i| i as u8 + 1)).expect("node ids");
    let bus_of = assign::<N>(&budget, buses, &codec.traffic(500.0, &detection))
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
        ..Default::default()
    }
}

fn table<const N: usize>(buses: usize, bus_policy: bool, seed: u64) -> Vec<Isolation> {
    let label = if bus_policy {
        "fault's bus"
    } else {
        "all axes"
    };
    FAULTS
        .map(|fault| {
            isolation(config::<N>(buses, bus_policy), fault, label, TRIALS, seed).expect("fits")
        })
        .into()
}

fn gate<const N: usize>(buses: usize) {
    for bus_policy in [false, true] {
        let on_bus_zero = (N / buses + usize::from(N % buses > 0)).min(N);
        for run in table::<N>(buses, bus_policy, SEED) {
            println!("{run}");
            let worst = quantile(&run.latencies, 1.0);
            assert!(worst < LIMIT, "{run}");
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
