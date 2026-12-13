//! Prints how many axes one CAN bus carries at 500 Hz and 1 kHz on classic CAN (1 Mbit/s) and CAN FD (1 Mbit/s arbitration, 5 Mbit/s data), for each limit separately (70 % load, queuing, detector tolerance, 20 ms bound), so the axes-per-bus claim is one computed table instead of hand arithmetic.

use std::time::Duration;

use quantum_control_core::can::bus_load::{AxisTraffic, BusBudget};
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::odrive::{encode_estimates, encode_heartbeat, AxisState, ODrive};
use quantum_control_core::can::queuing::TxOrder;
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::{JointCodec, JointCommand};

const LIMIT: Duration = Duration::from_millis(20);
const MOST: usize = 24;

/// Whether `axes` axes of `traffic` meet each limit: (load, deadlines and queuing, detector tolerance, 20 ms bound).
fn limits(
    budget: &BusBudget,
    loop_hz: f64,
    detection: &Detection,
    traffic: &AxisTraffic,
    axes: usize,
) -> [bool; 4] {
    let load = budget.check(axes, traffic).is_ok();
    let Ok(r) = budget.responses(axes, traffic) else {
        return [load, false, false, false];
    };
    let deadlines = r.command.as_secs_f64() <= loop_hz.recip()
        && r.background
            .iter()
            .zip(&traffic.background)
            .all(|(r, s)| r.as_secs_f64() <= s.hz.recip());
    let tolerated = detection.check_queuing(budget, axes, traffic).is_ok();
    let bound = detection.bounds(loop_hz, budget.stop_delay(axes, traffic));
    let bounded = bound.estimates_lost.max(bound.heartbeat_lost) < LIMIT;
    [load, deadlines, tolerated, bounded]
}

/// Worst command response in ms at each axis count, so the deadline column can be read against the period.
fn command_responses() {
    let codec = ODrive::<1>::new([1]).expect("node id");
    let counts = [2, 3, 4, 5, 6, 8, 10, 12];
    println!();
    println!(
        "| Loop (period) | Bus | {} |",
        counts.map(|n| format!("{n} axes")).join(" | ")
    );
    println!("|---|---|{}", "---|".repeat(counts.len()));
    for (loop_hz, detection) in [(500.0, Detection::FAST), (1000.0, Detection::FAST_1KHZ)] {
        let traffic = codec.traffic(loop_hz, &detection);
        for (bus, budget) in [
            ("classic", BusBudget::new(1_000_000, MAX_BUS_UTILISATION)),
            (
                "FD 1 / 5",
                BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            ),
        ] {
            let cells = counts.map(|n| match budget.responses(n, &traffic) {
                Ok(r) => format!("{:.2}", r.command.as_secs_f64() * 1e3),
                Err(_) => "overload".into(),
            });
            println!(
                "| {loop_hz} Hz ({:.0} ms) | {bus} | {} |",
                1e3 / loop_hz,
                cells.join(" | ")
            );
        }
    }
}

fn main() {
    let codec = ODrive::<1>::new([1]).expect("node id");
    println!("| Loop | Bus | Detection | 70 % load | + queuing deadlines | + detector tolerance | + 20 ms bound | Worst command / estimates / heartbeat response at the last |");
    println!("|---|---|---|---|---|---|---|---|");
    for (loop_hz, detection, name) in [
        (500.0, Detection::FAST, "FAST"),
        (1000.0, Detection::FAST_1KHZ, "FAST_1KHZ"),
        (1000.0, Detection::FAST, "FAST"),
    ] {
        let traffic = codec.traffic(loop_hz, &detection);
        for (bus, budget) in [
            (
                "classic 1 Mbit/s",
                BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
            ),
            (
                "FD 1 / 5 Mbit/s",
                BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            ),
        ] {
            let fits: Vec<[bool; 4]> = (1..=MOST)
                .map(|n| limits(&budget, loop_hz, &detection, &traffic, n))
                .collect();
            // Cumulative: the most axes meeting every limit up to and including column `c`.
            let most = |c: usize| {
                fits.iter()
                    .take_while(|f| f[..=c].iter().all(|ok| *ok))
                    .count()
            };
            let last = most(3).max(1);
            let r = budget.responses(last, &traffic).expect("converges");
            println!(
                "| {} Hz | {bus} | {name} | {} | {} | {} | {} | {:.2} / {:.2} / {:.2} ms at {last} axes |",
                loop_hz,
                most(0),
                most(1),
                most(2),
                most(3),
                r.command.as_secs_f64() * 1e3,
                r.background[0].as_secs_f64() * 1e3,
                r.background[1].as_secs_f64() * 1e3,
            );
        }
    }
    command_responses();
    fd_exact();
    tx_orders();
    servo();
}

/// The 1 kHz ODrive traffic on a CAN FD bus as the stuffing worst case (what the limits above use) against the exact length of the codec's own frames (node ids 1 to n, a torque command and typical estimates), and how many axes each lets through the 70 % limit.
fn fd_exact() {
    let budget = BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION);
    let classic = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);
    let traffic = ODrive::<1>::new([1])
        .expect("node id")
        .traffic(1000.0, &Detection::FAST_1KHZ);
    let hz = [
        traffic.command.hz,
        traffic.background[0].hz,
        traffic.background[1].hz,
    ];
    let exact = |axes: u8| -> f64 {
        (1..=axes)
            .map(|node| {
                let codec = ODrive::<1>::new([node]).expect("node id");
                let frames = [
                    codec.encode_command(0, &JointCommand::torque(0.5)),
                    encode_estimates(node, 0.3, 1.0),
                    encode_heartbeat(node, 0, AxisState::ClosedLoopControl),
                ];
                frames
                    .iter()
                    .zip(hz)
                    .map(|(f, hz)| hz * budget.wire_bits(f) as f64)
                    .sum::<f64>()
            })
            .sum::<f64>()
            / f64::from(budget.bitrate_bps)
    };
    println!();
    println!("| 1 kHz FAST_1KHZ ODrive axes on one bus | Classic worst case | FD worst case | FD exact |");
    println!("|---|---|---|---|");
    for axes in [4u8, 6, 8, 10, 12, 14] {
        let load =
            |b: &BusBudget| b.load_of(&vec![&traffic; usize::from(axes)]).utilisation * 100.0;
        println!(
            "| {axes} | {:.1} % | {:.1} % | {:.1} % |",
            load(&classic),
            load(&budget),
            exact(axes) * 100.0
        );
    }
    let fits = |load: &dyn Fn(u8) -> f64| {
        (1..=MOST as u8)
            .take_while(|&n| load(n) <= MAX_BUS_UTILISATION)
            .count()
    };
    println!(
        "Axes within {:.0} % at 1 kHz: classic worst case {}, FD worst case {}, FD exact {}",
        MAX_BUS_UTILISATION * 100.0,
        fits(&|n| classic.load_of(&vec![&traffic; usize::from(n)]).utilisation),
        fits(&|n| budget.load_of(&vec![&traffic; usize::from(n)]).utilisation),
        fits(&exact),
    );
}

/// Worst command response with the host queue served by id and first in, first out, for the fullest classic and FD buses.
fn tx_orders() {
    let codec = ODrive::<1>::new([1]).expect("node id");
    let traffic = codec.traffic(1000.0, &Detection::FAST_1KHZ);
    println!();
    println!("| 1 kHz FAST_1KHZ config | Axes per bus | Command by id | Command, host FIFO | Drive estimates / heartbeat (FIFO does not change them) |");
    println!("|---|---|---|---|---|");
    for (name, budget, axes) in [
        (
            "classic 1 Mbit/s, 6 buses",
            BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
            4,
        ),
        (
            "FD 1 / 5 Mbit/s, 3 buses (fd-24x3)",
            BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            8,
        ),
        (
            "FD 1 / 5 Mbit/s, 6 axes per bus",
            BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            6,
        ),
    ] {
        let by_id = budget
            .responses_with(axes, &traffic, TxOrder::ById)
            .expect("converges");
        let fifo = budget
            .responses_with(axes, &traffic, TxOrder::HostFifo)
            .expect("converges");
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        println!(
            "| {name} | {axes} | {:.2} ms | {:.2} ms ({:+.2}) | {:.2} / {:.2} ms |",
            ms(by_id.command),
            ms(fifo.command),
            ms(fifo.command) - ms(by_id.command),
            ms(by_id.background[0]),
            ms(by_id.background[1]),
        );
    }
}

/// AK servo-mode preset: extended command frames at the loop rate and the extended status frame at 500 Hz.
fn servo() {
    let codec = quantum_control_core::can::AkServo::<1>::new(
        [1],
        quantum_control_core::can::ak_servo::ServoScale::default(),
    )
    .expect("node id");
    let detection = Detection::AK_SERVO;
    println!();
    println!("AK servo mode (extended frames, status upload at 500 Hz):");
    println!("| Loop | Bus | 70 % load | + queuing deadlines | + detector tolerance | + 20 ms bound | Worst command / status response at the last |");
    println!("|---|---|---|---|---|---|---|");
    for loop_hz in [500.0, 1000.0] {
        let traffic = codec.traffic(loop_hz, quantum_control_core::can::ak_servo::STATUS_HZ);
        for (bus, budget) in [
            (
                "classic 1 Mbit/s",
                BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
            ),
            (
                "FD 1 / 5 Mbit/s",
                BusBudget::fd(1_000_000, 5_000_000, MAX_BUS_UTILISATION),
            ),
        ] {
            let fits: Vec<[bool; 4]> = (1..=MOST)
                .map(|n| limits(&budget, loop_hz, &detection, &traffic, n))
                .collect();
            let most = |c: usize| {
                fits.iter()
                    .take_while(|f| f[..=c].iter().all(|ok| *ok))
                    .count()
            };
            let last = most(3).max(1);
            let r = budget.responses(last, &traffic).expect("converges");
            let status = r
                .background
                .iter()
                .map(|d| d.as_secs_f64())
                .fold(0.0, f64::max);
            println!(
                "| {loop_hz} Hz | {bus} | {} | {} | {} | {} | {:.2} / {:.2} ms at {last} axes |",
                most(0),
                most(1),
                most(2),
                most(3),
                r.command.as_secs_f64() * 1e3,
                status * 1e3,
            );
        }
    }
}
