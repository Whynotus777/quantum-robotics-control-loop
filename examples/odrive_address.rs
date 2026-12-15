//! Lists the ODrives on a CAN interface by serial number or gives one a node id (`--dry-run` prints the frame and sends nothing), the step before a new drive can join a layout.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::time::Duration;

use quantum_control_core::can::odrive_address::{assign, enumerate, plan_assign};
use quantum_control_core::can::socket::{RxFilter, SocketBus};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let word = |i: usize| args.get(i).map(String::as_str);
    let number = |s: &str| match s.strip_prefix("0x") {
        Some(hex) => u64::from_str_radix(hex, 16).ok(),
        None => s.parse().ok(),
    };
    let window = Duration::from_millis(500);
    let (Some(cmd), Some(iface)) = (word(0), word(1)) else {
        eprintln!("usage: odrive_address enumerate IFACE | assign IFACE SERIAL NODE [--dry-run]");
        std::process::exit(2);
    };
    let assignment = (cmd == "assign")
        .then(|| Some((number(word(2)?)?, u8::try_from(number(word(3)?)?).ok()?)))
        .flatten();
    if cmd == "assign" && assignment.is_none() {
        eprintln!("assign needs a SERIAL and a NODE id (decimal or 0x hex)");
        std::process::exit(2);
    }
    if let (Some((serial, node)), true) = (assignment, args.iter().any(|a| a == "--dry-run")) {
        match plan_assign(serial, node) {
            Ok(f) => println!(
                "DRY RUN: would send id {:#x} data {:02x?} on {iface}",
                f.id,
                &f.data[..usize::from(f.len)]
            ),
            Err(why) => {
                eprintln!("refused: {why}");
                std::process::exit(1);
            }
        }
        return;
    }
    // An empty filter list would make the socket transmit-only: listen for the Address command (cmd 6) of any node.
    let mut bus = SocketBus::open(iface, &[RxFilter { id: 6, mask: 0x1F }])
        .unwrap_or_else(|e| panic!("open {iface}: {e}"));
    if let Some((serial, node)) = assignment {
        match assign(&mut bus, serial, node, window).expect("bus") {
            Ok(()) => println!("serial {serial:#x} answers at node {node}; save the drive's configuration to keep it"),
            Err(why) => {
                eprintln!("failed: {why}");
                std::process::exit(1);
            }
        }
    } else if cmd == "enumerate" {
        for (node, serial) in enumerate(&mut bus, window).expect("bus") {
            println!("node {node:#04x} serial {serial:#x}");
        }
    } else {
        eprintln!("unknown command {cmd}");
        std::process::exit(2);
    }
}
