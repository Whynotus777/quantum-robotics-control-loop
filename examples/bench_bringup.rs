//! The bench bring-up as one command: bench check, commissioning, a jerk-limited three-axis S-curve move at 1 kHz under the coordinated safe stop, and a rest check, stopping at the first stage that fails and printing one control.bench_bringup/1 JSON report. Usage: bench_bringup --can can0[,can1,...] --layout bench.layout --target 0.8,-0.4,0.5 [--feedback 0x29,0x49,0x69[;0x701,...]] [--vmax 1.5] [--amax 3] [--jmax 20] [--yes] [--timing enforce|report] [--endpoints flat_endpoints.json|bundled] [--nm-per-amp KT] [--search-first]; one interface per bus, in bus order (one vendor per bus), and one feedback list per bus separated by ';'; without --yes commissioning asks you to type yes before any axis moves.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::io::BufRead;

use quantum_control_core::bringup::{run, Bus, Config, AXES};
use quantum_control_core::can::home_stage::iq_for_buses;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::odrive_endpoints::BUNDLED_SPEC;
use quantum_control_core::commission::Options;
use quantum_control_core::trajectory::JointLimits;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let (Some(ifaces), Some(layout), Some(target)) =
        (flag("--can"), flag("--layout"), flag("--target"))
    else {
        eprintln!("usage: bench_bringup --can IFACE[,IFACE...] --layout FILE --target R1,R2,R3 [--feedback 0x29,...[;0x701,...]] [--vmax V] [--amax A] [--jmax J] [--yes] [--timing enforce|report] [--endpoints FILE|bundled] [--nm-per-amp KT] [--search-first]");
        std::process::exit(2);
    };
    let number =
        |name: &str, default: f64| flag(name).and_then(|v| v.parse().ok()).unwrap_or(default);
    let ifaces: Vec<String> = ifaces.split(',').map(str::to_string).collect();
    let target: Vec<f64> = target
        .split(',')
        .filter_map(|t| t.trim().parse().ok())
        .collect();
    let layout = std::fs::read_to_string(&layout)
        .map_err(|e| e.to_string())
        .and_then(|t| Layout::parse(&t).map_err(|e| format!("{e:?}")));
    let (Ok(layout), Ok(target_rad)) = (layout, <[f64; AXES]>::try_from(target)) else {
        eprintln!("need a readable layout with {AXES} joints and {AXES} target positions");
        std::process::exit(2);
    };
    let yes = args.iter().any(|a| a == "--yes");
    let limit = JointLimits {
        min_rad: -std::f64::consts::PI,
        max_rad: std::f64::consts::PI,
        velocity_rad_s: number("--vmax", 1.0),
        accel_rad_s2: number("--amax", 3.0),
        jerk_rad_s3: number("--jmax", 20.0),
    };
    // The firmware's endpoint file ('bundled' picks the vendored one) gives commissioning the watchdog ids and the homing the Get_Iq id.
    let endpoints = match flag("--endpoints").map(|p| match p.as_str() {
        BUNDLED_SPEC => Ok(p),
        _ => std::fs::read_to_string(&p).map_err(|e| format!("--endpoints {p}: {e}")),
    }) {
        None => None,
        Some(Ok(text)) => Some(text),
        Some(Err(e)) => {
            eprintln!("bench_bringup: {e}");
            std::process::exit(2);
        }
    };
    let iq = match iq_for_buses(
        &ifaces,
        &layout,
        endpoints.as_deref(),
        flag("--nm-per-amp").and_then(|v| v.parse().ok()),
    ) {
        Ok(iq) => iq,
        Err(e) => {
            eprintln!("bench_bringup: {e}");
            std::process::exit(2);
        }
    };
    let cfg = Config {
        buses: ifaces
            .into_iter()
            .zip(
                flag("--feedback")
                    .unwrap_or_default()
                    .split(';')
                    .map(|group| {
                        group
                            .split(',')
                            .filter_map(|t| {
                                u32::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok()
                            })
                            .collect::<Vec<u32>>()
                    })
                    .chain(std::iter::repeat(Vec::new())),
            )
            .map(|(iface, feedback)| Bus { iface, feedback })
            .collect(),
        layout,
        enforce_timing: flag("--timing").as_deref() != Some("report"),
        commission: Options {
            yes,
            endpoints,
            ..Options::default()
        },
        iq,
        search_first: args.iter().any(|a| a == "--search-first"),
        target_rad,
        limits: [limit; AXES],
    };
    let seq = run(&cfg, &mut |prompt| {
        eprintln!("{prompt} (type yes)");
        std::io::stdin()
            .lock()
            .lines()
            .next()
            .and_then(Result::ok)
            .is_some_and(|l| l.trim() == "yes")
    });
    println!("{}", seq.to_json());
    std::process::exit(i32::from(!seq.passed()));
}
