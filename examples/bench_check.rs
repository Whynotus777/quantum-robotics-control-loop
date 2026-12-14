//! Bench bring-up check: on a real CAN interface it measures how often each frame id arrives, this host's send, receive and compute cost and its timer-wake lateness on the loop's CPU, and fails naming whatever would make the 1 kHz loop unsafe to bring up. Usage: bench_check --can can0 [--feedback 0x281,0x282] [--timing enforce|report]. Nothing is transmitted on the interface.

use quantum_control_core::bench_check::run;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let flag = |name: &str| {
        args.iter()
            .position(|a| a == name)
            .and_then(|i| args.get(i + 1))
            .cloned()
    };
    let Some(iface) = flag("--can") else {
        eprintln!(
            "usage: bench_check --can IFACE [--feedback 0x281,0x282] [--timing enforce|report]"
        );
        std::process::exit(2);
    };
    let named: Vec<u32> = flag("--feedback")
        .iter()
        .flat_map(|l| l.split(','))
        .filter_map(|t| u32::from_str_radix(t.trim().trim_start_matches("0x"), 16).ok())
        .collect();
    match run(
        &iface,
        &named,
        flag("--timing").as_deref() != Some("report"),
    ) {
        Ok(report) => println!("{report}PASS"),
        Err(failed) => {
            failed.iter().for_each(|f| eprintln!("FAIL: {f}"));
            std::process::exit(1);
        }
    }
}
