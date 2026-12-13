//! ODrive torque readings end to end on simulated time: arming a codec with an Iq stream writes the rate parameter and fills `Sample::torques` from Get_Iq, while a codec without it leaves them NaN.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::can::{
    CanSensor, ControlMode, FrameBus, JointCodec, JointCommand, ODrive,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::traits::SensorInput;

/// A stand-in for `axis0.config.can.iq_msg_rate_ms`'s flat-endpoint id, which differs per firmware build.
const IQ_ENDPOINT: u16 = 0x0123;

/// Arms one axis with `codec`, commands 0.4 N m, lets 200 ms pass and returns the last sample's torque.
fn torque_after_arming(codec: ODrive<1>) -> f64 {
    let world = SimWorld::new(
        1,
        BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
        &[0],
        &[1],
        SimOdriveConfig {
            iq_endpoint: Some(IQ_ENDPOINT),
            ..SimOdriveConfig::default()
        },
        (0.02, 0.05),
    );
    let mut host = world.endpoint(0, false);
    let mut sensor =
        CanSensor::<_, _, 1>::new(world.endpoint(0, true), codec, Duration::from_millis(20));
    for frame in codec.arm(0, ControlMode::Torque) {
        host.send(&frame).unwrap();
    }
    host.send(&codec.encode_command(0, &JointCommand::torque(0.4)))
        .unwrap();
    world.run_until(world.now() + Duration::from_millis(200));
    let mut torque = f64::NAN;
    for _ in 0..40 {
        torque = sensor.read().expect("sample").torques[0];
    }
    torque
}

#[test]
fn an_iq_stream_fills_the_measured_torque() {
    let codec = ODrive::new([1]).unwrap().with_iq_stream(IQ_ENDPOINT, 5);
    let torque = torque_after_arming(codec);
    assert!((torque - 0.4).abs() < 1e-3, "torque {torque}");
}

#[test]
fn without_the_stream_the_torque_is_unknown() {
    assert!(torque_after_arming(ODrive::new([1]).unwrap()).is_nan());
}
