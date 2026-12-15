//! The one command that says whether the loop is safe to run against the ODrives on a CAN interface: prints PASS, FAIL or UNKNOWN per item and exits 1 unless every proved item passed. Usage: readiness --can can0 --layout robot.layout [--yes (allow the safe-stop drill to move the axes)] [--endpoints flat_endpoints.json|bundled] [--hz 1000] [--odrive-model NAME] [--estop-cuts-dc yes|no] [--encoder-index yes|no] [--get-error-framing rtr|data (default rtr)] [--report json].
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive_endpoints::BUNDLED_SPEC;
use quantum_control_core::commission::{Options, SocketSite};
use quantum_control_core::readiness::{check, plan, render, render_json, safe_to_run, Config};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let yes_no = |name: &str| flag(name).map(|v| v == "yes");
    let (Some(iface), Some(path)) = (flag("--can"), flag("--layout")) else {
        eprintln!("usage: readiness --can IFACE --layout FILE [--yes] [--endpoints FILE|bundled] [--hz HZ] [--odrive-model NAME] [--estop-cuts-dc yes|no] [--encoder-index yes|no] [--get-error-framing rtr|data] [--report json] [--dry-run]");
        std::process::exit(2);
    };
    let layout = std::fs::read_to_string(&path)
        .map_err(|e| e.to_string())
        .and_then(|t| Layout::parse(&t).map_err(|e| format!("{e:?}")));
    let Ok(layout) = layout else {
        eprintln!("layout {path}: {}", layout.err().unwrap_or_default());
        std::process::exit(2);
    };
    let endpoints = flag("--endpoints").and_then(|p| {
        if p == BUNDLED_SPEC {
            Some(p)
        } else {
            std::fs::read_to_string(p).ok()
        }
    });
    // The loop rate the layout runs at, unless --hz says otherwise.
    let hz = flag("--hz")
        .and_then(|v| v.parse().ok())
        .unwrap_or(layout.loop_hz);
    let cfg = Config {
        hz,
        allow_motion: args.iter().any(|a| a == "--yes"),
        odrive_model: flag("--odrive-model"),
        get_error_rtr: flag("--get-error-framing").is_none_or(|v| v != "data"),
        estop_cuts_dc: yes_no("--estop-cuts-dc"),
        encoder_index_wired: yes_no("--encoder-index"),
        ..Config::default()
    };
    if args.iter().any(|a| a == "--dry-run") {
        print!("{}", plan(&layout, &cfg, &iface));
        return;
    }
    let opts = Options {
        hz,
        endpoints,
        ..Options::default()
    };
    let rows = check(&SocketSite(iface.clone()), &layout, &cfg, &opts, &iface);
    if flag("--report").is_some_and(|v| v == "json") {
        println!("{}", render_json(&rows));
    } else {
        print!("{}", render(&rows));
    }
    std::process::exit(i32::from(!safe_to_run(&rows)));
}
