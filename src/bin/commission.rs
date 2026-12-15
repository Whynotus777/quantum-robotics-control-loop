//! One-command bring-up of a new CAN bus: scans, checks firmware, configures, asks the operator to confirm, jogs each joint, proves the drive quick-stops on host silence and drills the coordinated safe stop, then writes a schema-versioned JSON report.
//!
//! ```text
//! commission --can can0 --layout robot.layout [--json report.json] [--dry-run] [--yes] [--seconds 1] [--hz 1000] [--endpoints flat_endpoints.json|bundled] [--max-torque NM] [--bringup-allow-limits] [--verify-estop [--estop-window S]]
//! ```
//!
//! Exit status: 0 when every stage passes, 1 when one fails, 2 when commissioning was refused (unknown node, id collision, declined confirmation, bad layout or arguments, or a torque cap above the bring-up cap of 5 N m or not positive and finite; `--bringup-allow-limits` lifts the cap only). `--dry-run` scans and checks firmware and moves nothing; `--yes` skips the typed confirmation and is for CI only (the report records it).

use std::io::{BufRead, Write};
use std::process::ExitCode;

use quantum_control_core::can::layout::Layout;
use quantum_control_core::commission::{run, Options, SocketSite};

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

fn number(args: &[String], name: &str, default: f64) -> Result<f64, String> {
    arg(args, name).map_or(Ok(default), |v| {
        v.parse().map_err(|_| format!("{name}: not a number"))
    })
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    let setup = || -> Result<_, String> {
        let need = |name: &str| arg(&args, name).ok_or_else(|| format!("{name} is required"));
        let layout = Layout::load(&need("--layout")?).map_err(|e| format!("layout: {e:?}"))?;
        let defaults = Options::default();
        let opts = Options {
            dry_run: args.iter().any(|a| a == "--dry-run"),
            yes: args.iter().any(|a| a == "--yes"),
            scan_seconds: number(&args, "--seconds", defaults.scan_seconds)?,
            hz: number(&args, "--hz", defaults.hz)?,
            torque_cap_nm: number(&args, "--max-torque", defaults.torque_cap_nm)?,
            stall_after_stop: std::time::Duration::from_secs_f64(
                number(&args, "--stall-after-stop-ms", 0.0)? / 1e3,
            ),
            trace_ramp: args.iter().any(|a| a == "--trace-ramp"),
            allow_limits: args.iter().any(|a| a == "--bringup-allow-limits"),
            verify_estop: args.iter().any(|a| a == "--verify-estop"),
            estop_window: std::time::Duration::from_secs_f64(
                number(&args, "--estop-window", defaults.estop_window.as_secs_f64())?
                    .clamp(0.0, 600.0),
            ),
            endpoints: arg(&args, "--endpoints")
                .map(|p| match p.as_str() {
                    quantum_control_core::can::odrive_endpoints::BUNDLED_SPEC => Ok(p),
                    _ => std::fs::read_to_string(&p).map_err(|e| format!("--endpoints {p}: {e}")),
                })
                .transpose()?,
            ..defaults
        };
        Ok((need("--can")?, layout, opts))
    };
    let (ifname, layout, opts) = match setup() {
        Ok(s) => s,
        Err(e) => {
            eprintln!("commission: {e}");
            return ExitCode::from(2);
        }
    };
    let mut confirm = |summary: &str| {
        print!("{summary}\nType y to continue: ");
        let _ = std::io::stdout().flush();
        let mut line = String::new();
        std::io::stdin().lock().read_line(&mut line).is_ok() && line.trim() == "y"
    };
    let report = run(
        &SocketSite(ifname.clone()),
        &layout,
        &opts,
        &ifname,
        &mut confirm,
    );
    for s in &report.stages {
        println!("{:13} {:11} {}", s.name, s.status.name(), s.detail);
    }
    println!("{}", report.status_line());
    let json = report.to_json();
    if let Some(path) = arg(&args, "--json") {
        if let Err(e) = std::fs::write(&path, &json) {
            eprintln!("commission: write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    ExitCode::from(report.exit_code())
}
