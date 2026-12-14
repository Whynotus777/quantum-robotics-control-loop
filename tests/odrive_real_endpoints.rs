//! The vendored flat_endpoints.json files of ODrive firmware 0.6.12-1 against what the codec sends: the watchdog writes and the iq stream use the ids in the file, the file agrees with the endpoint table, the index search is the Set_Axis_State message (not an endpoint), and a file of another firmware or hardware is refused.

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::odrive::{AxisState, ODrive};
use quantum_control_core::can::odrive_endpoints::{
    bundled_flat, resolve_flat, watchdog_from_flat, Version, BUNDLED_SPEC, TABLE,
};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::{ControlMode, JointCodec};
use quantum_control_core::clock::SystemClock;
use quantum_control_core::commission::{run, Options, Site};
use quantum_control_core::sim::shared_plant;

const FW: [u8; 3] = [0, 6, 12];
const HW: [[u8; 3]; 5] = [[4, 4, 58], [5, 2, 0], [6, 1, 0], [6, 2, 0], [7, 0, 0]];

fn version(hw: [u8; 3]) -> Version {
    Version {
        hw,
        fw: FW,
        unreleased: 0,
    }
}

fn id_of(json: &str, name: &str, kind: &str) -> u16 {
    let doc: serde_json::Value = serde_json::from_str(json).unwrap();
    let e = &doc["endpoints"][name];
    assert_eq!(e["type"], kind, "{name}");
    e["id"].as_u64().unwrap() as u16
}

fn endpoint_of(frame: &quantum_control_core::can::Frame) -> u16 {
    u16::from_le_bytes([frame.data[1], frame.data[2]])
}

#[test]
fn the_codecs_parameter_writes_carry_the_ids_of_the_published_file() {
    for hw in HW {
        let json = bundled_flat(version(hw)).expect("bundled");
        let w = watchdog_from_flat(json, version(hw)).expect("watchdog ids");
        let codec = ODrive::<1>::new([3]).unwrap();
        // The host-silence stop: the two Rx SDO writes of commissioning (cmd 0x04, write opcode 1, node 3).
        for (frame, name, kind) in [
            (
                codec.write_param(0, w.enable, 1),
                "axis0.config.enable_watchdog",
                "bool",
            ),
            (
                codec.write_param(0, w.timeout, 0),
                "axis0.config.watchdog_timeout",
                "float",
            ),
        ] {
            assert_eq!((frame.id, frame.data[0]), ((3 << 5) | 0x04, 1), "hw {hw:?}");
            assert_eq!(
                endpoint_of(&frame),
                id_of(json, name, kind),
                "hw {hw:?} {name}"
            );
        }
        // The iq stream the arm sequence turns on, and the table's id for the same build.
        let iq = id_of(json, "axis0.config.can.iq_msg_rate_ms", "uint32");
        let armed = codec.with_iq_stream(iq, 10).arm(0, ControlMode::Torque);
        assert_eq!(endpoint_of(&armed[0]), iq, "hw {hw:?}");
        let row = TABLE
            .iter()
            .find(|r| r.version.hw == hw && r.version.fw == FW)
            .expect("table row");
        assert_eq!(
            row.iq_msg_rate_ms, iq,
            "hw {hw:?}: the endpoint table disagrees with the published file"
        );
    }
}

#[test]
fn the_index_search_is_a_set_axis_state_message_and_the_file_has_the_matching_state_parameter() {
    let codec = ODrive::<1>::new([3]).unwrap();
    let f = codec.set_axis_state(0, AxisState::EncoderIndexSearch);
    // CANSimple Set_Axis_State (0x07) with ENCODER_INDEX_SEARCH = 6: no flat-endpoint id is involved.
    assert_eq!(
        (f.id, f.data[..4].to_vec()),
        ((3 << 5) | 0x07, vec![6, 0, 0, 0])
    );
    for hw in HW {
        let json = bundled_flat(version(hw)).unwrap();
        id_of(json, "axis0.requested_state", "uint8");
    }
}

#[test]
fn a_file_of_another_firmware_or_hardware_is_refused() {
    let pro = bundled_flat(version([4, 4, 58])).unwrap();
    let err = watchdog_from_flat(pro, version([5, 2, 0])).unwrap_err();
    assert!(
        err.contains("the endpoints file is for firmware 0.6.12-1 on hardware 4.4.58"),
        "{err}"
    );
    let old = Version {
        hw: [4, 4, 58],
        fw: [0, 6, 11],
        unreleased: 0,
    };
    assert!(watchdog_from_flat(pro, old).is_err());
    assert!(resolve_flat(BUNDLED_SPEC, old)
        .unwrap_err()
        .contains("no vendored endpoints file"));
    assert_eq!(
        resolve_flat(BUNDLED_SPEC, version([4, 4, 58])).unwrap(),
        pro
    );
}

struct Mem<'a>(&'a MemHub);

impl Site for Mem<'_> {
    type Rx = MemBus;
    type Tx = MemBus;
    type Clk = SystemClock;
    fn rx(&self) -> Result<MemBus, String> {
        Ok(self.0.endpoint())
    }
    fn pair(&self) -> Result<(MemBus, MemBus), String> {
        Ok((self.0.endpoint(), self.0.endpoint()))
    }
    fn clock(&self) -> SystemClock {
        SystemClock::default()
    }
}

/// The 'endpoints' stage status of a dry run against simulated drives that report firmware 0.6.12 on 'hw'.
fn lint(hw: [u8; 3], endpoints: &str) -> String {
    let hub = MemHub::new();
    let _drives = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            version: (hw, FW, 0),
            ..SimOdriveConfig::default()
        },
    );
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3\n",
            i + 1
        );
    }
    let layout = Layout::parse(&text).unwrap();
    let opts = Options {
        dry_run: true,
        scan_seconds: 0.5,
        endpoints: Some(endpoints.into()),
        ..Options::default()
    };
    let r = run(&Mem(&hub), &layout, &opts, "mem", &mut |_| true);
    r.stages
        .iter()
        .find(|s| s.name == "endpoints")
        .map_or("absent".into(), |s| s.status.name().into())
}

#[test]
fn the_dry_run_lint_fails_a_version_mismatch_and_passes_the_drives_own_file() {
    let s1 = bundled_flat(version([5, 2, 0])).unwrap();
    assert_eq!(lint([4, 4, 58], BUNDLED_SPEC), "pass");
    assert_eq!(lint([5, 2, 0], s1), "pass");
    assert_eq!(lint([4, 4, 58], s1), "fail", "an S1 file for a Pro");
    assert_eq!(
        lint([4, 4, 58], &s1.replace("0.6.12-1", "0.6.11")),
        "fail",
        "the firmware differs"
    );
    assert_eq!(lint([6, 2, 0], BUNDLED_SPEC), "pass");
    // Hardware with no table row is refused by the scan before the lint, and never passes it.
    assert_ne!(lint([3, 6, 56], BUNDLED_SPEC), "pass");
}
