//! Reads day-one receipts (control.day_one/1) from directories or files and prints their trend as an operator summary, or as control.day_one_trend/1 with --json; exits 0 when every joint was healthy, 1 when a joint was flaky or persistently failed, 2 on invalid or empty input. Usage: day_one_trend [--json] DIR_OR_SUMMARY ...

use std::path::PathBuf;

use quantum_control_core::can::day_one_trend::{load, receipts_in, render, trend};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let json = args.iter().any(|a| a == "--json");
    let mut paths: Vec<PathBuf> = Vec::new();
    let mut errors = Vec::new();
    for a in args.iter().filter(|a| *a != "--json") {
        let p = PathBuf::from(a);
        if p.is_dir() {
            match receipts_in(&p) {
                Ok(found) => paths.extend(found),
                Err(e) => errors.push(e),
            }
        } else {
            paths.push(p);
        }
    }
    let mut runs = Vec::new();
    for p in &paths {
        match load(p) {
            Ok(r) => runs.push(r),
            Err(e) => errors.push(e),
        }
    }
    if !errors.is_empty() || runs.is_empty() {
        for e in &errors {
            eprintln!("{e}");
        }
        if runs.is_empty() && errors.is_empty() {
            eprintln!("no control.day_one/1 receipts found");
        }
        eprintln!("usage: day_one_trend [--json] DIR_OR_SUMMARY ...");
        std::process::exit(2);
    }
    let t = trend(runs);
    if json {
        println!("{t}");
    } else {
        print!("{}", render(&t));
    }
    std::process::exit(i32::from(t["unhealthy"] == true));
}
