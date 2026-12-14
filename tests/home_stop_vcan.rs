//! Ignored end-to-end test of ODrive hard-stop homing over a Linux virtual CAN interface against a simulated drive with a hard stop in its travel: a clean stop is found, backed off and reported, and a joint that turns its whole travel limit without meeting a stop fails the stage. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use quantum_control_core::can::home_stage;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, SIM_IQ_ENDPOINT, SIM_NM_PER_AMP,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::sim::shared_plant;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

const STOP_RAD: f64 = 0.6;
const BACKOFF_RAD: f64 = 0.05;

/// Homes one simulated ODrive by hard stop; the stop is in its travel when 'stop' is given.
fn home(stop: Option<f64>) -> Result<Vec<home_stage::Homed>, String> {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let _drive = SimOdrive::spawn(
        bus,
        [1],
        shared_plant::<1>(0.02, 0.05),
        SimOdriveConfig {
            hard_stop_at_rad: stop,
            iq_endpoint: Some(SIM_IQ_ENDPOINT),
            ..SimOdriveConfig::default()
        },
    );
    let layout = Layout::parse(&format!(
        "layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=stop home_dir=1 home_speed=0.3 home_torque=0.3 home_timeout=15 home_travel=1.2 home_backoff={BACKOFF_RAD}\n"
    ))
    .expect("layout");
    home_stage::run(
        &ifname(),
        &layout,
        Some(home_stage::Iq {
            endpoint: SIM_IQ_ENDPOINT,
            rate_ms: 5,
            nm_per_amp: SIM_NM_PER_AMP,
        }),
    )
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn an_odrive_presses_on_its_stop_backs_off_and_takes_that_as_home() {
    let homed = home(Some(STOP_RAD)).expect("homed");
    eprintln!("hard-stop homing: {}", homed[0].line());
    let want = STOP_RAD - BACKOFF_RAD;
    assert!((homed[0].position_rad - want).abs() < 0.03, "{homed:?}");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_joint_that_finds_no_stop_within_its_travel_limit_fails_closed() {
    let e = home(None).expect_err("no stop, so no home");
    eprintln!("hard-stop homing, no stop: {e}");
    assert!(e.contains("Travel"), "{e}");
}

fn stop_layout() -> Layout {
    Layout::parse("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 home=stop\n").expect("layout")
}

/// A drive on the bus for 'iq_for' to ask for its version.
fn drive() -> SimOdrive {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    SimOdrive::spawn(
        bus,
        [1],
        shared_plant::<1>(0.02, 0.05),
        SimOdriveConfig::default(),
    )
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn the_current_stream_is_set_up_from_the_endpoints_file_of_the_drives_firmware() {
    let _drive = drive();
    let json = sim_flat_endpoints_json();
    let iq = home_stage::iq_for(&ifname(), &stop_layout(), Some(&json), Some(SIM_NM_PER_AMP))
        .expect("resolved")
        .expect("a hard-stop joint needs it");
    assert_eq!(
        (iq.endpoint, iq.nm_per_amp),
        (SIM_IQ_ENDPOINT, SIM_NM_PER_AMP)
    );
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_hard_stop_home_without_the_endpoints_file_the_current_parameter_or_the_torque_constant_is_refused(
) {
    let _drive = drive();
    let json = sim_flat_endpoints_json();
    let layout = stop_layout();
    let refused = |spec: Option<&str>, kt: Option<f64>| {
        home_stage::iq_for(&ifname(), &layout, spec, kt).expect_err("must be refused")
    };
    assert!(refused(None, Some(0.1)).contains("--endpoints"));
    assert!(refused(Some(&json), None).contains("--nm-per-amp"));
    let no_iq = json.replace("iq_msg_rate_ms", "other");
    assert!(refused(Some(&no_iq), Some(0.1)).contains("iq_msg_rate_ms"));
}
