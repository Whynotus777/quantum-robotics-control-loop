//! Prints one read-only health snapshot of every joint on a layout bus, any vendor, as a text table or control.bus_diag/1 JSON, or streams it as NDJSON with --watch; --dry-run lists the queries and sends nothing.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use quantum_control_core::can::bus_diag::{
    plan, render, render_json, snapshot, watch, BusConfig, WatchOptions,
};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive_diag::Thresholds;
use quantum_control_core::can::socket::{RxFilter, SocketBus};

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_sigint(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

fn sleep_interruptible(mut left: Duration) {
    while !left.is_zero() && !STOP.load(Ordering::Relaxed) {
        let chunk = left.min(Duration::from_millis(50));
        std::thread::sleep(chunk);
        left = left.saturating_sub(chunk);
    }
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
    let Some(path) = flag("--layout") else {
        eprintln!("usage: bus_diag --layout FILE [--bus N] [--can IFACE] [--window-ms 500] [--min-vbus V] [--max-vbus V] [--max-fet-c C] [--max-motor-c C] [--max-temp-c C] [--report json] [--watch [--interval-ms 1000] [--count N]] [--dry-run]");
        std::process::exit(2);
    };
    let bus_index: usize = flag("--bus").map_or(0, |v| {
        v.parse().unwrap_or_else(|_| {
            eprintln!("invalid --bus index: {v}");
            std::process::exit(2);
        })
    });
    let iface = flag("--can").unwrap_or_else(|| format!("can{bus_index}"));
    let layout = Layout::load(&path).unwrap_or_else(|e| {
        eprintln!("layout {path}: {e:?}");
        std::process::exit(2);
    });
    let f32_flag = |name: &str| flag(name).and_then(|v| v.parse::<f32>().ok());
    let cfg = BusConfig::from_layout(
        &layout,
        bus_index,
        Duration::from_millis(
            flag("--window-ms")
                .and_then(|v| v.parse().ok())
                .unwrap_or(500),
        ),
        Thresholds {
            min_vbus_v: f32_flag("--min-vbus"),
            max_vbus_v: f32_flag("--max-vbus"),
            max_fet_c: f32_flag("--max-fet-c"),
            max_motor_c: f32_flag("--max-motor-c"),
        },
    );
    let mut cfg = cfg;
    cfg.max_temp_c = f32_flag("--max-temp-c");
    if cfg.joints.is_empty() {
        eprintln!("layout {path} has no joints on bus {bus_index}");
        std::process::exit(2);
    }
    let interval_ms: u64 = flag("--interval-ms")
        .and_then(|v| v.parse().ok())
        .unwrap_or(1000);
    let count: Option<u64> = flag("--count").map(|v| {
        v.parse().ok().filter(|&n| n > 0).unwrap_or_else(|| {
            eprintln!("invalid --count (must be >= 1): {v}");
            std::process::exit(2);
        })
    });
    if has("--dry-run") {
        print!("{}", plan(&iface, &cfg));
        if has("--watch") {
            println!("watch: NDJSON control.bus_diag/1 every {interval_ms} ms, count={count:?}");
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
        let summary = watch(
            &mut bus,
            &iface,
            &cfg,
            WatchOptions {
                interval: Duration::from_millis(interval_ms),
                count,
            },
            &STOP,
            io::stdout().lock(),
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
