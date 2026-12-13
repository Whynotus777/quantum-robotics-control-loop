//! Ignored end-to-end test of the bus_scan binary over a Linux virtual CAN interface: simulated ODrive nodes on the bus, one run that matches the layout and one with a missing node and a wrong vendor, JSON read back, and no command ever reaching a drive. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;

use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::sim::shared_plant;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Scans the bus with `joints` as the layout; returns the exit code and the parsed JSON.
fn scan(tag: &str, joints: &[&str]) -> (i32, serde_json::Value) {
    let dir = std::env::temp_dir();
    let layout = dir.join(format!("bus_scan_{tag}.layout"));
    let json = dir.join(format!("bus_scan_{tag}.json"));
    let mut text = String::from("layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n");
    for (i, j) in joints.iter().enumerate() {
        let (vendor, id) = j.split_once(':').unwrap();
        let tail = if vendor == "odrive" {
            "mode=torque kp=40 kd=2 torque=3"
        } else {
            "mode=velocity speed=10"
        };
        text += &format!("joint {i} {vendor} id={id} {tail} bus=0 hz=500\n");
    }
    std::fs::write(&layout, text).unwrap();
    let status = Command::new(env!("CARGO_BIN_EXE_bus_scan"))
        .args(["--can", &ifname(), "--seconds", "0.6", "--layout"])
        .arg(&layout)
        .arg("--json")
        .arg(&json)
        .status()
        .expect("run bus_scan");
    let doc = serde_json::from_str(&std::fs::read_to_string(&json).expect("json written")).unwrap();
    (status.code().unwrap(), doc)
}

fn kinds(doc: &serde_json::Value) -> Vec<String> {
    doc["findings"]
        .as_array()
        .unwrap()
        .iter()
        .map(|f| f["kind"].as_str().unwrap().into())
        .collect()
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn the_binary_scans_simulated_drives_on_vcan_and_commands_nothing() {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    let drives = SimOdrive::spawn(
        bus,
        [1, 2, 4],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig::default(),
    );

    let (code, doc) = scan("match", &["odrive:1", "odrive:2", "odrive:4"]);
    assert_eq!(
        (code, &doc["matches"]),
        (0, &serde_json::json!(true)),
        "{doc}"
    );
    let nodes = doc["nodes"].as_array().unwrap();
    assert_eq!(nodes.len(), 3);
    assert!(
        nodes
            .iter()
            .all(|n| n["firmware"] == "0.6.12" && n["error"] == 0 && n["state"] == "idle"),
        "{doc}"
    );
    assert!(doc["bus_load"].as_f64().unwrap() > 0.0);

    let (code, doc) = scan("differs", &["odrive:1", "odrive:2", "odrive:3", "rmd:4"]);
    assert_eq!(code, 1, "{doc}");
    assert_eq!(kinds(&doc), ["missing", "vendor_mismatch"], "{doc}");

    assert_eq!(
        drives.stats().torque_commands_applied,
        0,
        "the scan commanded a drive"
    );
}
