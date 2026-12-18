//! Ignored end-to-end test of the odrive_diag binary on vcan against simulated ODrives: healthy JSON report, faulted drive exit 1, dry-run sending nothing, and confirmed SaveConfiguration.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::can::odrive::{
    encode_bus_voltage_current, encode_error, encode_heartbeat, encode_temperature, encode_version,
    AxisState,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::FrameBus;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

fn cli(args: &[&str]) -> (String, i32) {
    let path = std::env::var("ODRIVE_DIAG_BIN")
        .expect("set ODRIVE_DIAG_BIN to target/release/examples/odrive_diag");
    let out = Command::new(&path)
        .args(args)
        .output()
        .unwrap_or_else(|e| panic!("run {path}: {e}"));
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap(),
    )
}

#[test]
#[ignore = "needs a vcan interface and the odrive_diag example"]
fn the_cli_snapshots_health_flags_faults_and_sends_confirmed_save_config() {
    let done = Arc::new(AtomicBool::new(false));
    let error_bits = Arc::new(AtomicU32::new(0));
    let saves = Arc::new(AtomicU32::new(0));

    let sim = {
        let (done, error_bits, saves) = (done.clone(), error_bits.clone(), saves.clone());
        let mut bus =
            SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        std::thread::spawn(move || {
            let mut next_hb = Instant::now();
            while !done.load(Ordering::SeqCst) {
                let err = error_bits.load(Ordering::SeqCst);
                if Instant::now() >= next_hb {
                    bus.send(&encode_heartbeat(1, err, AxisState::Idle))
                        .unwrap();
                    next_hb = Instant::now() + Duration::from_millis(50);
                }
                if let Some(f) = bus.recv(Duration::from_millis(5)).unwrap() {
                    let node = ((f.id & 0x7FF) >> 5) as u8;
                    let cmd = f.id & 0x1F;
                    if node == 1 {
                        match cmd {
                            0x00 if f.len == 0 => bus
                                .send(&encode_version(1, [4, 4, 58], [0, 6, 12], 0))
                                .unwrap(),
                            0x03 if f.len == 0 => bus.send(&encode_error(1, err, 0)).unwrap(),
                            0x15 if f.len == 0 => {
                                bus.send(&encode_temperature(1, 36.5, 41.0)).unwrap()
                            }
                            0x17 if f.len == 0 => {
                                bus.send(&encode_bus_voltage_current(1, 48.0, 0.5)).unwrap()
                            }
                            0x16 if f.len >= 1 && f.data[0] == 1 => {
                                saves.fetch_add(1, Ordering::SeqCst);
                            }
                            _ => {}
                        }
                    }
                }
            }
        })
    };

    let i = ifname();
    let (out, code) = cli(&[
        "--can",
        &i,
        "--nodes",
        "1",
        "--min-vbus",
        "44",
        "--max-fet-c",
        "75",
        "--report",
        "json",
    ]);
    assert_eq!(code, 0, "{out}");
    let v: serde_json::Value = serde_json::from_str(out.trim()).expect("valid json");
    assert_eq!(v["schema"], "control.odrive_diag/1");
    assert_eq!(v["healthy"], true);
    assert_eq!(v["nodes"][0]["bus_voltage_v"], 48.0);

    let (out, code) = cli(&[
        "--can",
        &i,
        "--nodes",
        "1",
        "--window-ms",
        "100",
        "--watch",
        "--interval-ms",
        "120",
        "--count",
        "3",
    ]);
    assert_eq!(code, 0, "{out}");
    let lines: Vec<&str> = out.lines().collect();
    assert_eq!(lines.len(), 3, "{out}");
    for line in lines {
        let v: serde_json::Value = serde_json::from_str(line).expect("valid ndjson");
        assert_eq!(v["schema"], "control.odrive_diag/1");
        assert_eq!(v["healthy"], true);
    }

    error_bits.store(0x200, Ordering::SeqCst);
    let (out, code) = cli(&["--can", &i, "--nodes", "1", "--window-ms", "250"]);
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("DC_BUS_UNDER_VOLTAGE"), "{out}");

    let (out, code) = cli(&["--can", &i, "--save-config", "1", "--dry-run"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("DRY RUN"), "{out}");
    assert_eq!(saves.load(Ordering::SeqCst), 0);

    let (out, code) = cli(&["--can", &i, "--save-config", "1", "--confirm"]);
    assert_eq!(code, 0, "{out}");
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(saves.load(Ordering::SeqCst), 1);

    done.store(true, Ordering::SeqCst);
    sim.join().unwrap();
}
