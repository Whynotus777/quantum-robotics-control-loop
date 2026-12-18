//! Writes the day-one bring-up receipt summary.json (schema control.day_one/1) from the readiness report and the per-bus bus_diag snapshots, and exits 0 only when the bring-up is ok. Usage: day_one_receipt --out FILE --layout FILE --bus-up-exit N [--enumerate-exit N] [--readiness-exit N] --readiness FILE [--interface IF ...] --bus N:IFACE:PATH:EXIT ...

use quantum_control_core::can::day_one_receipt::{build, utc_timestamp, BusInput, Inputs};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut inputs = Inputs {
        timestamp: utc_timestamp(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_secs())
                .unwrap_or(0),
        ),
        layout: String::new(),
        interfaces: Vec::new(),
        bus_up_exit: 0,
        enumerate_exit: None,
        readiness_exit: None,
        readiness_path: String::new(),
        buses: Vec::new(),
    };
    let mut out = String::new();
    let mut i = 0;
    let usage = || -> ! {
        eprintln!("usage: day_one_receipt --out FILE --layout FILE --bus-up-exit N [--enumerate-exit N] [--readiness-exit N] --readiness FILE [--interface IF ...] --bus N:IFACE:PATH:EXIT ...");
        std::process::exit(64);
    };
    while i < args.len() {
        let value = args.get(i + 1).cloned().unwrap_or_else(|| usage());
        let number = |v: &str| v.parse::<i64>().unwrap_or_else(|_| usage());
        match args[i].as_str() {
            "--out" => out = value,
            "--layout" => inputs.layout = value,
            "--bus-up-exit" => inputs.bus_up_exit = number(&value),
            "--enumerate-exit" => inputs.enumerate_exit = (value != "null").then(|| number(&value)),
            "--readiness-exit" => inputs.readiness_exit = (value != "null").then(|| number(&value)),
            "--readiness" => inputs.readiness_path = value,
            "--interface" => inputs.interfaces.push(value),
            "--bus" => {
                let parts: Vec<&str> = value.rsplitn(2, ':').collect();
                let head: Vec<&str> = parts
                    .get(1)
                    .map(|h| h.splitn(3, ':').collect())
                    .unwrap_or_default();
                if head.len() != 3 {
                    usage();
                }
                inputs.buses.push(BusInput {
                    bus: head[0].parse().unwrap_or_else(|_| usage()),
                    interface: head[1].to_string(),
                    path: head[2].to_string(),
                    exit: number(parts[0]),
                });
            }
            _ => usage(),
        }
        i += 2;
    }
    if out.is_empty() || inputs.layout.is_empty() || inputs.readiness_path.is_empty() {
        usage();
    }
    let (receipt, ok) = build(&inputs);
    if let Err(e) = std::fs::write(&out, format!("{receipt}\n")) {
        eprintln!("cannot write {out}: {e}");
        std::process::exit(1);
    }
    println!("saved {out}");
    std::process::exit(i32::from(!ok));
}
