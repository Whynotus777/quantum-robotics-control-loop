//! The guarded first motion on a real bus: lists which drives are talking (`--scan`), or checks the watchdog and e-stop path and then moves one joint a small step at low torque, but only with `--confirm-first-motion`.
//!
//! Usage: first_motion --can IFACE (--scan | --vendor generic|ak|ak-servo|rmd|odrive [--id N] [--torque-cap NM] [--delta RAD] [--hz HZ] [--confirm-first-motion])
//!
//! Set the drive's feedback rate to the loop rate (--hz, default 200): a drive that reports faster than the loop reads backs the frames up.

use std::collections::BTreeSet;
use std::time::{Duration, Instant};

use quantum_control_core::can::ak_servo::ServoScale;
use quantum_control_core::can::bringup::{first_motion, Plan};
use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{
    Ak, AkServo, CanMotor, CanSensor, FrameBus, GenericV1, JointCodec, ODrive, Rmd, Rx,
};
use quantum_control_core::safety::SafetyState;

const SCAN_IDS: usize = 8;
const SCAN_TIME: Duration = Duration::from_secs(1);

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

fn number(args: &[String], name: &str, default: f64) -> f64 {
    arg(args, name).map_or(default, |v| {
        v.parse()
            .unwrap_or_else(|_| panic!("{name} {v}: not a number"))
    })
}

/// Which of the first `SCAN_IDS` ids `codec` hears from in `SCAN_TIME` (passive: nothing is sent).
fn heard<C: JointCodec>(ifname: &str, codec: &C) -> BTreeSet<usize> {
    let mut bus = SocketBus::open(ifname, &[]).unwrap_or_else(|e| panic!("open {ifname}: {e}"));
    let end = Instant::now() + SCAN_TIME;
    let mut ids = BTreeSet::new();
    while let Some(left) = end.checked_duration_since(Instant::now()) {
        match bus.recv(left) {
            Ok(Some(f)) => {
                if let Some(Rx::Feedback(j, _) | Rx::Health(j) | Rx::Fault(j)) = codec.decode(&f) {
                    ids.insert(j + 1);
                }
            }
            Ok(None) => break,
            Err(e) => panic!("read {ifname}: {e}"),
        }
    }
    ids
}

fn scan(ifname: &str) {
    let ids: [u8; SCAN_IDS] = std::array::from_fn(|i| i as u8 + 1);
    let report = |vendor: &str, heard: BTreeSet<usize>| println!("{vendor:9} {heard:?}");
    report("generic", heard(ifname, &GenericV1));
    report(
        "ak-servo",
        heard(
            ifname,
            &AkServo::new(ids, ServoScale::AK70_10).expect("ids"),
        ),
    );
    report(
        "ak",
        heard(
            ifname,
            &Ak::new(ids, Range::AK70_10, Gains::default()).expect("ids"),
        ),
    );
    report(
        "rmd",
        heard(ifname, &Rmd::new(ids, RMD_X8_NM_PER_A, 0).expect("ids")),
    );
    report("odrive", heard(ifname, &ODrive::new(ids).expect("ids")));
    println!("(passive: AK MIT and RMD drives answer only when commanded, so an empty line does not mean absent)");
}

fn go<C: JointCodec + Copy>(ifname: &str, codec: C, arm: bool, plan: &Plan) {
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_bus, mut motor_bus) =
        SocketBus::open_pair(ifname, &filters).unwrap_or_else(|e| panic!("open {ifname}: {e}"));
    let mut sensor =
        CanSensor::<_, _, 1>::new(sensor_bus, codec, Duration::from_secs_f64(0.25 / plan.hz));
    if arm {
        for frame in codec.arm(0, quantum_control_core::can::ControlMode::Torque) {
            motor_bus.send(&frame).expect("send arm frame");
        }
        std::thread::sleep(Duration::from_millis(500));
    }
    let mut motor = CanMotor::<_, _, 1>::new(motor_bus, codec);
    if let Err(e) = sensor.wait_for_feedback(Duration::from_secs(2)) {
        eprintln!("no feedback on {ifname}: {}", e.kind);
        std::process::exit(1);
    }
    match first_motion(sensor, &mut motor, plan) {
        Ok(o) if o.safety == SafetyState::Running => println!(
            "PASS: watchdog and e-stop tripped as required; the joint moved {:.3} rad at most (started {:.3}, ended {:.3})",
            o.peak_excursion_rad, o.start_rad, o.final_rad
        ),
        Ok(o) => {
            eprintln!("FAIL: the move ended in {:?} ({:?}) after {:.3} rad", o.safety, o.estop_reason, o.peak_excursion_rad);
            std::process::exit(1);
        }
        Err(r) => {
            eprintln!("REFUSED: {r:?}");
            std::process::exit(1);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let ifname = arg(&args, "--can").expect("--can IFACE");
    if args.iter().any(|a| a == "--scan") {
        return scan(&ifname);
    }
    let vendor = arg(&args, "--vendor").expect("--vendor generic|ak|ak-servo|rmd|odrive");
    let id = number(&args, "--id", 1.0) as u8;
    let d = Plan::default();
    let plan = Plan {
        torque_cap_nm: number(&args, "--torque-cap", d.torque_cap_nm),
        delta_rad: number(&args, "--delta", d.delta_rad),
        hz: number(&args, "--hz", d.hz),
        ..d
    };
    if !args.iter().any(|a| a == "--confirm-first-motion") {
        eprintln!(
            "{vendor} id {id} on {ifname}: would move one joint {} rad at most {} N m. Re-run with --confirm-first-motion once the joint is clear and the e-stop is in reach.",
            plan.delta_rad, plan.torque_cap_nm
        );
        std::process::exit(2);
    }
    match vendor.as_str() {
        "generic" => go(&ifname, GenericV1, false, &plan),
        "ak" => go(
            &ifname,
            Ak::new([id], Range::AK70_10, Gains::default()).expect("id"),
            true,
            &plan,
        ),
        "ak-servo" => go(
            &ifname,
            AkServo::new([id], ServoScale::AK70_10).expect("id"),
            false,
            &plan,
        ),
        "rmd" => go(
            &ifname,
            Rmd::new([id], RMD_X8_NM_PER_A, 0).expect("id"),
            false,
            &plan,
        ),
        "odrive" => go(&ifname, ODrive::new([id]).expect("id"), true, &plan),
        other => panic!("--vendor {other}: expected generic, ak, ak-servo, rmd or odrive"),
    }
}
