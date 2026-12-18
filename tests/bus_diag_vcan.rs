//! Ignored end-to-end test of the bus_diag binary on vcan against a simulated mixed-vendor bus (ODrive, CiA 402, RMD, AK): a healthy table and JSON snapshot, a faulted AK and a silent RMD exit 1, the dry run, and --watch NDJSON.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::can_frame;
use quantum_control_core::can::odrive::{
    encode_heartbeat, encode_temperature, encode_version, AxisState,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Frame, FrameBus};

const LAYOUT: &str = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3\njoint 1 cia402 id=5 mode=torque bus=0 hz=500 kp=40 kd=2 torque=3 rated=5\njoint 2 rmd id=3 mode=velocity bus=0 hz=500 speed=10\njoint 3 ak id=7 mode=position bus=0 hz=500 model=AK70-10 position=3\n";

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

fn cli(args: &[&str]) -> (String, i32) {
    let path = std::env::var("BUS_DIAG_BIN")
        .expect("set BUS_DIAG_BIN to target/release/examples/bus_diag");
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
#[ignore = "needs a vcan interface and the bus_diag example"]
fn the_cli_rates_a_mixed_bus_healthy_faulted_and_silent_joints() {
    let done = Arc::new(AtomicBool::new(false));
    let ak_error = Arc::new(AtomicU8::new(0));
    let rmd_silent = Arc::new(AtomicBool::new(false));
    let sim = {
        let (done, ak_error, rmd_silent) = (done.clone(), ak_error.clone(), rmd_silent.clone());
        let mut bus =
            SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
        std::thread::spawn(move || {
            let mut next = Instant::now();
            while !done.load(Ordering::SeqCst) {
                if Instant::now() >= next {
                    bus.send(&encode_heartbeat(1, 0, AxisState::Idle)).unwrap();
                    bus.send(&Frame {
                        id: 7,
                        len: 8,
                        data: [7, 0x80, 0, 0x80, 0, 0, 65, ak_error.load(Ordering::SeqCst)],
                        extended: false,
                    })
                    .unwrap();
                    next = Instant::now() + Duration::from_millis(20);
                }
                let Some(f) = bus.recv(Duration::from_millis(5)).unwrap() else {
                    continue;
                };
                let node = ((f.id & 0x7FF) >> 5) as u8;
                if node == 1 && f.len == 0 {
                    match f.id & 0x1F {
                        0x00 => bus
                            .send(&encode_version(1, [4, 4, 58], [0, 6, 12], 0))
                            .unwrap(),
                        0x15 => bus.send(&encode_temperature(1, 36.0, 40.0)).unwrap(),
                        _ => {}
                    }
                } else if f.id == 0x605 && f.len == 8 && f.data[0] == 0x40 {
                    let index = u16::from_le_bytes([f.data[1], f.data[2]]);
                    let value: u16 = if index == 0x6041 { 0x0237 } else { 0 };
                    let [lo, hi] = value.to_le_bytes();
                    let [i0, i1] = index.to_le_bytes();
                    bus.send(&can_frame(0x585, 8, [0x4B, i0, i1, 0, lo, hi, 0, 0]))
                        .unwrap();
                } else if f.id == 0x143 && f.data[0] == 0x9A && !rmd_silent.load(Ordering::SeqCst) {
                    bus.send(&Frame {
                        id: 0x243,
                        len: 8,
                        data: [0x9A, 31, 0, 0, 0, 0, 0, 0],
                        extended: false,
                    })
                    .unwrap();
                }
            }
        })
    };

    let path = std::env::temp_dir().join("qrcl_bus_diag_mixed.layout");
    std::fs::write(&path, LAYOUT).expect("write layout");
    let layout = path.to_str().unwrap().to_string();
    let i = ifname();
    eprintln!("BUS_DIAG_VCAN start: mixed ODrive + CiA 402 + RMD + AK on {i}");

    let (out, code) = cli(&["--layout", &layout, "--can", &i, "--window-ms", "200"]);
    assert_eq!(code, 0, "{out}");
    assert_eq!(
        out.matches("\nok ").count() + usize::from(out.starts_with("ok ")),
        4,
        "{out}"
    );

    let (out, code) = cli(&[
        "--layout",
        &layout,
        "--can",
        &i,
        "--window-ms",
        "200",
        "--report",
        "json",
    ]);
    assert_eq!(code, 0, "{out}");
    let v: serde_json::Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(v["schema"], "control.bus_diag/1");
    assert_eq!(v["healthy"], true);
    assert_eq!(v["joints"].as_array().unwrap().len(), 4);
    assert_eq!(v["joints"][1]["state"], "operation enabled");

    let (out, code) = cli(&[
        "--layout",
        &layout,
        "--can",
        &i,
        "--watch",
        "--interval-ms",
        "50",
        "--count",
        "2",
        "--window-ms",
        "150",
    ]);
    assert_eq!(code, 0, "{out}");
    assert_eq!(out.lines().count(), 2, "{out}");

    let (out, code) = cli(&["--layout", &layout, "--can", &i, "--dry-run"]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("nothing sent") && out.contains("joint 1 cia402 id=5"),
        "{out}"
    );

    let (out, code) = cli(&[
        "--layout",
        &layout,
        "--can",
        &i,
        "--window-ms",
        "200",
        "--report",
        "json",
        "--max-temp-c",
        "28",
    ]);
    assert_eq!(code, 1, "{out}");
    let v: serde_json::Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(v["joints"][2]["status"], "fault", "{out}");
    assert_eq!(v["joints"][0]["status"], "fault", "{out}");
    assert_eq!(v["summary"]["fault"], 2, "{out}");
    assert_eq!(v["summary"]["total"], 4, "{out}");

    ak_error.store(2, Ordering::SeqCst);
    rmd_silent.store(true, Ordering::SeqCst);
    let (out, code) = cli(&[
        "--layout",
        &layout,
        "--can",
        &i,
        "--window-ms",
        "200",
        "--report",
        "json",
    ]);
    assert_eq!(code, 1, "{out}");
    let v: serde_json::Value = serde_json::from_str(out.trim()).expect("json");
    assert_eq!(v["joints"][3]["status"], "fault", "{out}");
    assert_eq!(v["joints"][2]["status"], "no_response", "{out}");
    assert_eq!(v["joints"][0]["status"], "ok", "{out}");

    let _ = std::fs::remove_file(&path);
    done.store(true, Ordering::SeqCst);
    sim.join().unwrap();
    eprintln!(
        "BUS_DIAG_VCAN passed: healthy snapshot, watch, dry run, faulted AK and silent RMD exit 1"
    );
}
