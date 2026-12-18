//! Compares two day-one receipts (control.day_one/1): prints regressions and recoveries as an operator summary, or as control.day_one_diff/1 with --json; exits 0 with no regression, 1 when regressed, 2 when a receipt is missing, unreadable or not control.day_one/1. Usage: day_one_diff BASELINE_SUMMARY CURRENT_SUMMARY [--json]

use quantum_control_core::can::day_one_diff::{
    diff, load, load_readiness, render, verdict, with_verdicts,
};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let json = args.iter().any(|a| a == "--json");
    let files: Vec<&String> = args.iter().filter(|a| *a != "--json").collect();
    let [baseline, current] = files[..] else {
        eprintln!("usage: day_one_diff BASELINE_SUMMARY CURRENT_SUMMARY [--json]");
        std::process::exit(2);
    };
    let (before, after) = match (load(baseline), load(current)) {
        (Ok(b), Ok(a)) => (b, a),
        (b, a) => {
            for e in [b.err(), a.err()].into_iter().flatten() {
                eprintln!("{e}");
            }
            std::process::exit(2);
        }
    };
    let before_verdict = verdict(&before, &load_readiness(baseline, &before));
    let after_verdict = verdict(&after, &load_readiness(current, &after));
    let d = with_verdicts(diff(&before, &after), before_verdict, after_verdict);
    if json {
        println!("{d}");
    } else {
        print!("{}", render(&d));
    }
    std::process::exit(i32::from(d["regressed"] == true));
}
