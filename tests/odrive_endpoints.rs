//! ODrive endpoint bring-up on simulated time: the version is read from the drive with Get_Version, the Iq rate endpoint comes from the table for that firmware and hardware, an unknown or unreleased version is refused with a clear error, and the Iq stream armed with the looked-up id fills the measured torque.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::odrive_endpoints::{
    lookup, read_endpoints, Unknown, Version, TABLE,
};
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::simtime::SimWorld;
use quantum_control_core::can::{
    CanSensor, ControlMode, FrameBus, JointCodec, JointCommand, ODrive,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::traits::SensorInput;

fn world(version: ([u8; 3], [u8; 3], u8), iq_endpoint: Option<u16>) -> SimWorld {
    SimWorld::new(
        1,
        BusBudget::new(1_000_000, MAX_BUS_UTILISATION),
        &[0],
        &[1],
        SimOdriveConfig {
            version,
            iq_endpoint,
            ..SimOdriveConfig::default()
        },
        (0.02, 0.05),
    )
}

fn endpoints_of(version: ([u8; 3], [u8; 3], u8)) -> Result<u16, Unknown> {
    let world = world(version, None);
    let mut bus = world.endpoint(0, true);
    read_endpoints(&mut bus, 1, Duration::from_millis(50)).map(|e| e.iq_msg_rate_ms)
}

#[test]
fn every_table_row_is_found_by_the_version_the_drive_reports() {
    for row in TABLE {
        assert_eq!(lookup(row.version), Ok(*row));
        let v = row.version;
        assert_eq!(endpoints_of((v.hw, v.fw, 0)), Ok(row.iq_msg_rate_ms));
    }
}

#[test]
fn the_same_firmware_on_different_hardware_has_different_ids() {
    let pro = endpoints_of(([4, 4, 58], [0, 6, 12], 0)).unwrap();
    let s1 = endpoints_of(([5, 2, 0], [0, 6, 12], 0)).unwrap();
    assert_eq!((pro, s1), (300, 286));
}

#[test]
fn an_unknown_firmware_is_refused_with_the_version_named() {
    let err = endpoints_of(([4, 4, 58], [0, 6, 6], 0)).unwrap_err();
    assert_eq!(
        err,
        Unknown::NotInTable(Version {
            hw: [4, 4, 58],
            fw: [0, 6, 6],
            unreleased: 0
        })
    );
    let text = err.to_string();
    assert!(
        text.contains("0.6.6") && text.contains("not in the endpoint table"),
        "{text}"
    );
}

#[test]
fn an_unreleased_build_is_refused() {
    let err = endpoints_of(([4, 4, 58], [0, 6, 12], 1)).unwrap_err();
    assert!(err.to_string().contains("unreleased build"), "{err}");
}

#[test]
fn a_drive_that_does_not_answer_is_refused() {
    let world = world(([4, 4, 58], [0, 6, 12], 0), None);
    let mut bus = world.endpoint(0, true);
    assert_eq!(
        read_endpoints(&mut bus, 2, Duration::from_millis(50)),
        Err(Unknown::NoReply)
    );
}

/// Reads the version, looks up the Iq endpoint, arms with it, commands 0.4 N m and returns the torque read after 200 ms.
fn torque_after_bring_up(version: ([u8; 3], [u8; 3], u8)) -> Result<f64, Unknown> {
    let known = lookup(Version {
        hw: version.0,
        fw: version.1,
        unreleased: version.2,
    })?;
    let world = world(version, Some(known.iq_msg_rate_ms));
    let mut bus = world.endpoint(0, true);
    let endpoint = read_endpoints(&mut bus, 1, Duration::from_millis(50))?.iq_msg_rate_ms;
    let codec = ODrive::new([1]).unwrap().with_iq_stream(endpoint, 5);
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
    Ok(torque)
}

#[test]
fn bring_up_arms_the_iq_stream_with_the_id_of_the_drives_own_firmware() {
    for hw in [[4, 4, 58], [5, 2, 0], [7, 0, 0]] {
        let torque = torque_after_bring_up((hw, [0, 6, 11], 0)).unwrap();
        assert!((torque - 0.4).abs() < 1e-3, "{hw:?}: torque {torque}");
    }
}

#[test]
fn bring_up_refuses_an_unknown_version_before_arming() {
    assert!(matches!(
        torque_after_bring_up(([4, 4, 58], [0, 7, 0], 0)),
        Err(Unknown::NotInTable(_))
    ));
}

#[test]
fn watchdog_ids_come_from_the_file_of_the_drives_own_build_and_only_with_the_right_types() {
    use quantum_control_core::can::odrive_endpoints::{watchdog_from_flat, Version, Watchdog};
    let version = Version {
        hw: [4, 4, 58],
        fw: [0, 6, 12],
        unreleased: 0,
    };
    let file = |fw: &str, kind: &str| {
        format!(
            r#"{{"fw_version":"{fw}","hw_version":"4.4.58","endpoints":{{"axis0.config.enable_watchdog":{{"id":7,"type":"bool"}},"axis0.config.watchdog_timeout":{{"id":9,"type":"{kind}"}}}}}}"#
        )
    };
    assert_eq!(
        watchdog_from_flat(&file("0.6.12-1", "float"), version),
        Ok(Watchdog {
            enable: 7,
            timeout: 9
        })
    );
    assert!(watchdog_from_flat(&file("0.6.11", "float"), version).is_err());
    assert!(watchdog_from_flat(&file("0.6.12", "uint32"), version).is_err());
    assert!(watchdog_from_flat("{}", version).is_err());
}

#[test]
fn the_iq_rate_endpoint_comes_from_the_firmwares_file_and_is_refused_when_missing_or_for_another_build(
) {
    use quantum_control_core::can::odrive_endpoints::{
        bundled_flat, iq_rate_from_flat, lookup, Version,
    };
    let version = Version {
        hw: [4, 4, 58],
        fw: [0, 6, 12],
        unreleased: 0,
    };
    let json = bundled_flat(version).expect("a vendored file for 0.6.12 on hardware 4.4.58");
    assert_eq!(
        iq_rate_from_flat(json, version),
        lookup(version)
            .map(|e| e.iq_msg_rate_ms)
            .map_err(|e| e.to_string())
    );
    let no_iq = json.replace("axis0.config.can.iq_msg_rate_ms", "axis0.config.can.other");
    assert!(iq_rate_from_flat(&no_iq, version)
        .unwrap_err()
        .contains("iq_msg_rate_ms"));
    let other = Version {
        fw: [0, 6, 11],
        ..version
    };
    assert!(iq_rate_from_flat(json, other)
        .unwrap_err()
        .contains("firmware"));
}
