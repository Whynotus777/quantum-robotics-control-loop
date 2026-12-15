//! Simulated 3-joint CAN drive for a vcan or loopback bus that answers one vendor's commands (`can.joint_frame/1`, CubeMars AK, MyActuator RMD-X or AK servo mode) with feedback from the sim plant, so the real CAN path runs end to end with no hardware.
//!
//! ```text
//! cargo run --release --features socketcan --example can_sim_drive -- --can vcan0 [--vendor generic|ak|rmd|ak-servo|cia402] [--seconds 10] [--fault-joint 0 --fault-after 2.0]
//! ```
//!
//! Every millisecond it tracks each joint's latest torque, speed or position command (`SimDrive`), steps the plant and sends one
//! feedback frame per joint. An e-stop frame cuts the plant's torque for good.

use std::time::{Duration, Instant};

use quantum_control_core::can::ak_servo::ServoScale;
use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Ak, AkServo, DriveSide, GenericV1, Rmd};
use quantum_control_core::rt::{self, RtConfig};

const JOINTS: usize = 3;
const TICK: Duration = Duration::from_millis(1);
/// How late a tick may start before the sim logs it: past the 2 ms feedback gap the loop logs.
const LATE_TICK: Duration = Duration::from_millis(2);
/// SCHED_FIFO priority of the sim: below the control loop's 80, so a late tick is the sim's own scheduling and the sim never preempts the loop.
const SIM_PRIORITY: i32 = 70;

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let ifname = arg(&args, "--can").expect("--can <interface>");
    let seconds: f64 =
        arg(&args, "--seconds").map_or(f64::INFINITY, |v| v.parse().expect("--seconds"));
    let vendor = arg(&args, "--vendor").unwrap_or_else(|| "generic".into());
    // Host frames only: layout major 1 in the top id bits, driver ids 1 to 3, RMD ids 0x141 to 0x143, or any extended frame for servo mode.
    let mut cia402 = None;
    let (side, filter): (Box<dyn DriveSide + Send>, RxFilter) = match vendor.as_str() {
        "generic" => (
            Box::new(GenericV1),
            RxFilter {
                id: 0x100,
                mask: 0x700,
            },
        ),
        "ak" => (
            Box::new(Ak::new([1, 2, 3], Range::AK70_10, Gains::default()).expect("AK ids")),
            RxFilter { id: 0, mask: 0x7FC },
        ),
        "rmd" => (
            Box::new(Rmd::new([1, 2, 3], RMD_X8_NM_PER_A, 0).expect("RMD ids")),
            RxFilter {
                id: 0x140,
                mask: 0x7FC,
            },
        ),
        "ak-servo" => (
            Box::new(AkServo::new([1, 2, 3], ServoScale::AK70_10).expect("AK ids")),
            RxFilter {
                id: 0x8000_0000,
                mask: 0x8000_0000,
            },
        ),
        "cia402" => {
            // Host frames of every kind (NMT, SYNC, RPDO, SDO, heartbeat): match all.
            let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]);
            cia402 = Some(sim.clone());
            (Box::new(sim), RxFilter { id: 0, mask: 0 })
        }
        other => panic!("--vendor {other}: expected generic, ak, rmd or ak-servo"),
    };
    let mut bus = SocketBus::open(&ifname, &[filter]).expect("open CAN interface");
    let mut drive = SimDrive::<JOINTS>::new(side);
    let start = Instant::now();
    let mut next = start;
    // --fault-joint J --fault-after S (cia402 only): joint J raises an internal fault S seconds in, as a drive does when it trips.
    let mut fault = arg(&args, "--fault-joint")
        .zip(arg(&args, "--fault-after"))
        .map(|(j, s)| {
            let sim = cia402.expect("--fault-joint needs --vendor cia402");
            (
                sim,
                j.parse::<usize>().expect("--fault-joint"),
                s.parse::<f64>().expect("--fault-after"),
            )
        });
    // Real-time like a drive would be, on the CPU the demo keeps for simulated drives; where it is denied the sim runs as before and the SIM_RT line says so.
    let granted = rt::enter(&RtConfig {
        priority: SIM_PRIORITY,
        cpu: rt::default_drive_cpu(),
        isolated: false,
    });
    eprintln!(
        "SIM_RT sched_fifo={} affinity={}",
        granted.fifo.is_ok(),
        granted.affinity.is_ok()
    );
    // A tick that starts more than LATE_TICK behind its slot is logged with the host's monotonic clock, so a feedback gap the loop saw can be matched to a sim that sent late (the lines are in the demo's log).
    let mut tick = 0u64;
    while start.elapsed().as_secs_f64() < seconds {
        if let Some((sim, joint, after)) = &fault {
            if start.elapsed().as_secs_f64() >= *after {
                sim.inject_fault(*joint);
                fault = None;
            }
        }
        drive.tick(&mut bus).expect("sim drive tick");
        next += TICK;
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
        tick += 1;
        let late = Instant::now().saturating_duration_since(next);
        if late > LATE_TICK {
            eprintln!(
                "SIM_LATE tick={tick} late_ms={:.1} mono_ns={}",
                late.as_secs_f64() * 1e3,
                quantum_control_core::clock::mono_ns(Instant::now())
            );
        }
    }
}
