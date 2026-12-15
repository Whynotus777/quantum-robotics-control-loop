//! Ignored end-to-end test of the odrive_address binary over a Linux virtual CAN interface against simulated ODrives that answer Address requests: enumerate, a dry-run assign that sends nothing, an assign, a refused assign, and a second enumerate.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{Frame, FrameBus};

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Runs the example next to this test's binary; its output as text and its exit code.
fn cli(args: &[&str]) -> (String, i32) {
    let exe = std::env::current_exe().unwrap();
    let path = exe
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .join("examples/odrive_address");
    let out = Command::new(&path).args(args).output().unwrap_or_else(|e| {
        panic!(
            "run {}: {e} (build it with --example odrive_address)",
            path.display()
        )
    });
    let text =
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
    (text, out.status.code().unwrap())
}

/// Two drives, (node id, serial): a remote request to the broadcast node (a SocketCAN read drops the remote flag, so: id 0x7E6, no data) makes each answer; an eight-byte frame to it assigns.
fn spawn_drives(
    drives: Arc<Mutex<Vec<(u8, u64)>>>,
    done: Arc<AtomicBool>,
) -> std::thread::JoinHandle<()> {
    let mut bus = SocketBus::open(
        &ifname(),
        &[RxFilter {
            id: 0x7E6,
            mask: 0x7FF,
        }],
    )
    .expect("drive side");
    std::thread::spawn(move || {
        while !done.load(Ordering::SeqCst) {
            let Some(f) = bus.recv(Duration::from_millis(5)).unwrap() else {
                continue;
            };
            let mut drives = drives.lock().unwrap();
            if f.len == 0 {
                for &(node, serial) in drives.iter() {
                    let mut data = [0; 8];
                    data[0] = node;
                    data[1..7].copy_from_slice(&serial.to_le_bytes()[..6]);
                    bus.send(&Frame {
                        id: (u32::from(node) << 5) | 6,
                        len: 8,
                        data,
                        extended: false,
                    })
                    .unwrap();
                }
            } else {
                let mut s = [0; 8];
                s[..6].copy_from_slice(&f.data[1..7]);
                let serial = u64::from_le_bytes(s);
                for d in drives.iter_mut().filter(|d| d.1 == serial) {
                    d.0 = f.data[0];
                }
            }
        }
    })
}

#[test]
#[ignore = "needs a vcan interface and the odrive_address example"]
fn the_cli_enumerates_dry_runs_assigns_refuses_and_enumerates_again() {
    let drives = Arc::new(Mutex::new(vec![(0x3f, 0x1234_5678_9abc), (0x3f, 0x42)]));
    let done = Arc::new(AtomicBool::new(false));
    let sim = spawn_drives(drives.clone(), done.clone());
    let i = ifname();

    let (out, code) = cli(&["enumerate", &i]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("node 0x3f serial 0x123456789abc") && out.contains("node 0x3f serial 0x42"),
        "{out}"
    );

    let (out, code) = cli(&["assign", &i, "0x42", "5", "--dry-run"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("DRY RUN") && out.contains("0x7e6"), "{out}");
    assert_eq!(
        drives.lock().unwrap()[1],
        (0x3f, 0x42),
        "a dry run sent a frame"
    );

    let (out, code) = cli(&["assign", &i, "0x42", "5"]);
    assert_eq!(code, 0, "{out}");
    assert_eq!(
        drives.lock().unwrap().clone(),
        [(0x3f, 0x1234_5678_9abc), (5, 0x42)]
    );

    let (out, code) = cli(&["assign", &i, "0x123456789abc", "5"]);
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("already belongs"), "{out}");
    assert_eq!(drives.lock().unwrap()[0].0, 0x3f);

    let (out, code) = cli(&["enumerate", &i]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("node 0x05 serial 0x42") && out.contains("node 0x3f serial 0x123456789abc"),
        "{out}"
    );

    done.store(true, Ordering::SeqCst);
    sim.join().unwrap();
}
