//! Simulated 3-joint CAN drive for a vcan or loopback bus that answers one vendor's commands (`can.joint_frame/1`, CubeMars AK or MyActuator RMD-X) with feedback from the sim plant, so the real CAN path runs end to end with no hardware.
//!
//! ```text
//! cargo run --release --features socketcan --example can_sim_drive -- --can vcan0 [--vendor generic|ak|rmd] [--seconds 10]
//! ```
//!
//! Every millisecond it applies the latest torque commands, steps the plant and sends one feedback
//! frame per joint. An e-stop frame cuts the plant's torque for good.

use std::time::{Duration, Instant};

use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Ak, DriveMsg, DriveSide, FrameBus, GenericV1, JointFeedback, Rmd};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::traits::{MotorOutput, SensorInput};

const JOINTS: usize = 3;
const TICK: Duration = Duration::from_millis(1);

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
    // Host frames only: layout major 1 in the top id bits, driver ids 1 to 3, or RMD ids 0x141 to 0x143.
    let (side, filter): (Box<dyn DriveSide>, RxFilter) = match vendor.as_str() {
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
        other => panic!("--vendor {other}: expected generic, ak or rmd"),
    };
    let mut bus = SocketBus::open(&ifname, &[filter]).expect("open CAN interface");

    let plant = shared_plant::<JOINTS>(0.02, 0.05);
    let (mut motor, mut sensor) = (SharedMotor(plant.clone()), SimSensor::new(plant));
    let mut torque = [0.0; JOINTS];
    let start = Instant::now();
    let mut next = start;
    while start.elapsed().as_secs_f64() < seconds {
        while let Ok(Some(frame)) = bus.recv(Duration::ZERO) {
            match side.decode_host(&frame) {
                Some(DriveMsg::Command(j, c)) if j < JOINTS => torque[j] = c.torque_nm,
                Some(DriveMsg::Estop(_)) => motor.emergency_stop().expect("sim e-stop"),
                _ => {}
            }
        }
        motor.write(&torque).expect("sim write");
        let s = sensor.read().expect("sim read");
        for (j, &torque_nm) in torque.iter().enumerate() {
            let fb = JointFeedback {
                position_rad: s.values[j],
                velocity_rad_s: s.velocities[j],
                torque_nm,
            };
            bus.send(&side.encode_feedback(j, &fb))
                .expect("send feedback");
        }
        next += TICK;
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
    }
}
