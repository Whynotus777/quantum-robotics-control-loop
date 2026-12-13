//! Cross-checks the queuing analysis against the simulated bus for both host transmit orders, so the response times that size a rig (classic 6-bus, CAN FD 24x3) are the ones a bus model actually produces.
//!
//! Every drive starts its periodic frames together (the analysis' critical instant) and the host releases one command per axis each
//! millisecond at an offset swept over the whole cycle; the worst wait of any command, with every frame charged the worst-case stuffing the analysis assumes, must stay below the analysis and within one frame of it (exact bit patterns, which stuff less, must not be slower).

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::queuing::TxOrder;
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::can::{FrameBus, JointCodec, JointCommand, ODrive};
use quantum_control_core::clock::Clock;

const LOOP: Duration = Duration::from_millis(1);
const CYCLES: u32 = 60;
const SWEEP_STEP: Duration = Duration::from_micros(5);

/// The longest a command waited with N axes on one bus, over every host offset in one loop period.
fn simulated<const N: usize>(budget: BusBudget, order: TxOrder, worst_case: bool) -> Duration {
    let detection = Detection::FAST_1KHZ;
    let codec = ODrive::<N>::new(std::array::from_fn(|j| j as u8 + 1)).unwrap();
    let nodes: Vec<u8> = (1..=N as u8).collect();
    let cfg = SimOdriveConfig {
        estimate_period: detection.estimate_period,
        heartbeat_period: detection.heartbeat_period,
        aligned: true,
        ..SimOdriveConfig::default()
    };
    let mut worst = Duration::ZERO;
    let mut offset = Duration::ZERO;
    while offset < LOOP {
        let mut world = SimWorld::new(1, budget, &[0; N], &nodes, cfg, (0.02, 0.05));
        if order == TxOrder::HostFifo {
            world = world.with_host_fifo();
        }
        if worst_case {
            world = world.with_worst_case_frames();
        }
        let mut host = world.endpoint(0, false);
        let start = world.now() + offset;
        for cycle in 0..CYCLES {
            world.run_until(start + LOOP * cycle);
            for joint in 0..N {
                host.send(&codec.encode_command(joint, &JointCommand::torque(0.0)))
                    .unwrap();
            }
        }
        world.run_until(start + LOOP * CYCLES + LOOP);
        worst = worst.max(world.worst_host_wait());
        offset += SWEEP_STEP;
    }
    worst
}

fn check<const N: usize>(name: &str, budget: BusBudget) {
    let traffic = ODrive::<1>::new([1])
        .unwrap()
        .traffic(1000.0, &Detection::FAST_1KHZ);
    let frame = Duration::from_secs_f64(budget.equivalent_bits(8) / f64::from(budget.bitrate_bps));
    for order in [TxOrder::ById, TxOrder::HostFifo] {
        let analysis = budget.responses_with(N, &traffic, order).unwrap().command;
        let (sim, exact) = (
            simulated::<N>(budget, order, true),
            simulated::<N>(budget, order, false),
        );
        println!("{name:>10} {order:?}: analysis {analysis:?}, sim {sim:?} (exact stuffing {exact:?}), frame {frame:?}");
        assert!(
            sim <= analysis + Duration::from_nanos(1),
            "{name} {order:?}: the sim exceeds the bound"
        );
        assert!(
            sim + frame >= analysis,
            "{name} {order:?}: the sim is more than a frame below the bound"
        );
        assert!(
            exact <= sim,
            "{name} {order:?}: exact stuffing is slower than the worst case"
        );
    }
}

#[test]
fn classic_six_buses_of_four_axes_match_the_analysis_in_both_orders() {
    check::<4>("classic x4", BusBudget::new(1_000_000, 0.7));
}

#[test]
fn fd_24x3_eight_axes_per_bus_match_the_analysis_in_both_orders() {
    check::<8>("fd 8/bus", BusBudget::fd(1_000_000, 5_000_000, 0.7));
}
