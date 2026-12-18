//! Queries ODrive hardware health (firmware, decoded errors, bus voltage/current, FET/motor temperatures) from --layout or --nodes as text, control.odrive_diag/1 JSON, or --watch NDJSON streams, and sends guarded SaveConfiguration or ClearErrors frames.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive_diag::{
    clear_errors, default_interface, format_skipped, nodes_from_layout, plan, plan_clear_errors,
    plan_save_config, render, render_json, save_config, snapshot, watch, DiagConfig, DiagReport,
    Thresholds, WatchOptions,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_sigint(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

fn sleep_interruptible(mut left: Duration) {
    let step = Duration::from_millis(50);
    while !left.is_zero() && !STOP.load(Ordering::Relaxed) {
        let chunk = left.min(step);
        std::thread::sleep(chunk);
        left = left.saturating_sub(chunk);
    }
}

fn usage() -> ! {
    eprintln!("usage: odrive_diag [--can IFACE] (--layout FILE [--bus N] | --nodes 1,2,3) [--window-ms 500] [--min-vbus V] [--max-vbus V] [--max-fet-c C] [--max-motor-c C] [--report json] [--watch [--interval-ms 1000] [--count N]] [--dry-run]");
    eprintln!("       odrive_diag --can IFACE --save-config NODE [--dry-run | --confirm]");
    eprintln!("       odrive_diag --can IFACE --clear-errors NODE [--dry-run | --confirm]");
    std::process::exit(2);
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let has = |name: &str| args.iter().any(|a| a == name);

    let bus_filter: Option<usize> = match flag("--bus") {
        Some(raw) => match raw.parse::<usize>() {
            Ok(b) => Some(b),
            Err(_) => {
                eprintln!("invalid --bus index: {raw}");
                std::process::exit(2);
            }
        },
        None => None,
    };

    let layout_path = flag("--layout");
    let iface = match (flag("--can"), layout_path.is_some()) {
        (Some(i), _) => i,
        (None, true) => default_interface(bus_filter),
        (None, false) => usage(),
    };

    if let Some(raw_node) = flag("--save-config") {
        let Ok(node) = raw_node.parse::<u8>() else {
            eprintln!("invalid node id: {raw_node}");
            std::process::exit(2);
        };
        let frame = match plan_save_config(node) {
            Ok(f) => f,
            Err(why) => {
                eprintln!("refused: {why}");
                std::process::exit(1);
            }
        };
        if has("--dry-run") || !has("--confirm") {
            println!(
                "DRY RUN: would send SaveConfiguration id {:#x} data {:02x?} on {iface} (pass --confirm to send)",
                frame.id,
                &frame.data[..usize::from(frame.len)]
            );
            return;
        }
        let mut bus = SocketBus::open(&iface, &[]).unwrap_or_else(|e| panic!("open {iface}: {e}"));
        if let Err(why) = save_config(&mut bus, node).expect("bus") {
            eprintln!("refused: {why}");
            std::process::exit(1);
        }
        println!("sent SaveConfiguration to node {node} on {iface}");
        return;
    }

    if let Some(raw_node) = flag("--clear-errors") {
        let Ok(node) = raw_node.parse::<u8>() else {
            eprintln!("invalid node id: {raw_node}");
            std::process::exit(2);
        };
        let frame = match plan_clear_errors(node) {
            Ok(f) => f,
            Err(why) => {
                eprintln!("refused: {why}");
                std::process::exit(1);
            }
        };
        if has("--dry-run") || !has("--confirm") {
            println!(
                "DRY RUN: would send ClearErrors id {:#x} data {:02x?} on {iface} (pass --confirm to send)",
                frame.id,
                &frame.data[..usize::from(frame.len)]
            );
            return;
        }
        let mut bus = SocketBus::open(&iface, &[]).unwrap_or_else(|e| panic!("open {iface}: {e}"));
        if let Err(why) = clear_errors(&mut bus, node).expect("bus") {
            eprintln!("refused: {why}");
            std::process::exit(1);
        }
        println!("sent ClearErrors to node {node} on {iface}");
        return;
    }

    let layout_sel = layout_path.as_deref().map(|path| {
        let layout = Layout::load(path).unwrap_or_else(|e| {
            eprintln!("layout {path}: {e:?}");
            std::process::exit(2);
        });
        nodes_from_layout(&layout, bus_filter)
    });

    let nodes = if let Some(raw_nodes) = flag("--nodes") {
        let parsed: Result<Vec<u8>, _> = raw_nodes
            .split(',')
            .map(|s| s.trim().parse::<u8>())
            .collect();
        let Some(v) = parsed.ok().filter(|v| !v.is_empty()) else {
            eprintln!("invalid --nodes list: {raw_nodes}");
            std::process::exit(2);
        };
        v
    } else if let Some(sel) = &layout_sel {
        sel.nodes.clone()
    } else {
        eprintln!("--layout FILE or --nodes 1,2,3 (or --save-config / --clear-errors) is required");
        std::process::exit(2);
    };

    let skipped_note = layout_sel
        .as_ref()
        .and_then(|sel| format_skipped(&sel.skipped));

    let f32_flag = |name: &str| flag(name).and_then(|v| v.parse::<f32>().ok());
    let cfg = DiagConfig {
        nodes,
        window: Duration::from_millis(
            flag("--window-ms")
                .and_then(|v| v.parse().ok())
                .unwrap_or(500),
        ),
        rtr: !has("--no-rtr"),
        thresholds: Thresholds {
            min_vbus_v: f32_flag("--min-vbus"),
            max_vbus_v: f32_flag("--max-vbus"),
            max_fet_c: f32_flag("--max-fet-c"),
            max_motor_c: f32_flag("--max-motor-c"),
        },
    };
    let interval_ms: u64 = flag("--interval-ms")
        .and_then(|v| v.parse().ok())
        .unwrap_or(1000);
    let count: Option<u64> = match flag("--count") {
        Some(raw) => match raw.parse::<u64>() {
            Ok(n) if n > 0 => Some(n),
            _ => {
                eprintln!("invalid --count (must be >= 1): {raw}");
                std::process::exit(2);
            }
        },
        None => None,
    };

    if has("--dry-run") {
        print!("{}", plan(&iface, &cfg));
        if cfg.nodes.is_empty() {
            println!("no odrive joints selected; nothing would be queried");
        }
        if let Some(note) = &skipped_note {
            println!("{note}");
        }
        if has("--watch") {
            println!("watch: NDJSON control.odrive_diag/1 every {interval_ms} ms, count={count:?}");
        }
        return;
    }

    if let Some(note) = &skipped_note {
        eprintln!("note: {note}");
    }
    if cfg.nodes.is_empty() {
        eprintln!("note: no odrive joints selected; skipping CAN snapshot");
        if flag("--report").as_deref() == Some("json") {
            let empty = DiagReport {
                interface: iface,
                window_ms: cfg.window.as_millis() as u64,
                frames: 0,
                nodes: Vec::new(),
            };
            println!("{}", render_json(&empty));
        }
        return;
    }

    let mut bus = SocketBus::open(&iface, &[RxFilter { id: 0, mask: 0 }])
        .unwrap_or_else(|e| panic!("open {iface}: {e}"));
    if has("--watch") {
        // SAFETY: on_sigint only performs an atomic store to a static AtomicBool.
        unsafe {
            libc::signal(libc::SIGINT, on_sigint as *const () as libc::sighandler_t);
        }
        let stdout = io::stdout();
        let summary = watch(
            &mut bus,
            &iface,
            &cfg,
            WatchOptions {
                interval: Duration::from_millis(interval_ms),
                count,
            },
            &STOP,
            stdout.lock(),
            sleep_interruptible,
        )
        .expect("watch");
        if summary.unhealthy > 0 {
            std::process::exit(1);
        }
        return;
    }
    let report = snapshot(&mut bus, &iface, &cfg).expect("bus");
    if flag("--report").as_deref() == Some("json") {
        println!("{}", render_json(&report));
    } else {
        print!("{}", render(&report));
    }
    if !report.healthy() {
        std::process::exit(1);
    }
}
