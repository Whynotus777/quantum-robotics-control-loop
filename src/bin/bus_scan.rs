//! Day-one bring-up scan: listens on a CAN interface, finds which drives answer, and compares them with a layout file, sending only read queries (ODrive Get_Version, RMD read-status 0x9A, CANopen SDO uploads) so no drive is armed or moved.
//!
//! ```text
//! bus_scan --can can0 --layout robot.layout [--bus 0] [--seconds 2] [--json scan.json]
//! ```
//!
//! Prints node id, vendor, firmware, state, error and the observed bus load, and every difference from the layout (missing, extra, wrong vendor, drive error, unsupported firmware).
//! Exit status: 0 when the bus matches the layout, 1 when it does not, 2 on bad arguments. ODrive, RMD and CANopen (CiA 402) nodes are asked; AK, AK servo and generic drives are identified passively, so they must be streaming feedback to be seen.

use std::process::ExitCode;
use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::scan::{scan, Finding};
use quantum_control_core::can::socket::{RxFilter, SocketBus};

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

fn run(args: &[String]) -> Result<bool, String> {
    let need = |name: &str| arg(args, name).ok_or_else(|| format!("{name} is required"));
    let ifname = need("--can")?;
    let layout = Layout::load(&need("--layout")?).map_err(|e| format!("layout: {e:?}"))?;
    let bus_no: usize = arg(args, "--bus")
        .map_or(Ok(0), |v| v.parse())
        .map_err(|_| "--bus: not a number")?;
    let seconds: f64 = arg(args, "--seconds")
        .map_or(Ok(2.0), |v| v.parse())
        .map_err(|_| "--seconds: not a number")?;
    let budget: BusBudget = *layout
        .buses
        .get(bus_no)
        .ok_or_else(|| format!("the layout has no bus {bus_no}"))?;
    let expected: Vec<_> = layout
        .joints
        .iter()
        .filter(|j| j.bus == bus_no)
        .copied()
        .collect();
    let mut bus = SocketBus::open(&ifname, &[RxFilter { id: 0, mask: 0 }])
        .map_err(|e| format!("open {ifname}: {e}"))?;
    let report = scan(
        &mut bus,
        &expected,
        budget,
        Duration::from_secs_f64(seconds),
    )
    .map_err(|e| format!("read {ifname}: {e}"))?;

    println!(
        "{ifname}: {} frames in {:.1} s, bus load {:.1} %",
        report.frames,
        report.seconds,
        report.load * 100.0
    );
    for n in &report.nodes {
        let fw = n.version.map_or("-".into(), |v| {
            format!("{}.{}.{}", v.fw[0], v.fw[1], v.fw[2])
        });
        let i = n.identity;
        let who = i.vendor_id.map_or(String::new(), |v| {
            format!(
                " vendor {v:#x} product {:?} revision {:?} serial {:?}",
                i.product_code, i.revision, i.serial
            )
        });
        println!(
            "  {:9} id {:3}  fw {fw:9} error {:?}  {} frames{who}",
            n.vendor, n.id, n.error, n.frames
        );
    }
    for f in &report.findings {
        match f {
            Finding::Missing { vendor, id } => println!("  MISSING  {vendor} id {id}"),
            Finding::Extra { vendor, id } => println!("  EXTRA    {vendor} id {id}"),
            Finding::VendorMismatch {
                id,
                expected,
                found,
            } => {
                println!("  MISMATCH id {id}: layout says {expected}, bus has {found}")
            }
            Finding::DriveError { id, error } => println!("  ERROR    id {id}: {error:#x}"),
            Finding::NotCia402 { id, device_type } => {
                println!(
                    "  PROFILE  id {id}: CANopen device type {device_type:#010x} is not CiA 402"
                )
            }
            Finding::FirmwareNotSupported { id, why } => println!("  FIRMWARE id {id}: {why}"),
        }
    }
    if let Some(path) = arg(args, "--json") {
        std::fs::write(&path, report.to_json()).map_err(|e| format!("write {path}: {e}"))?;
    }
    Ok(report.matches())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    match run(&args) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("bus_scan: {e}");
            ExitCode::from(2)
        }
    }
}
