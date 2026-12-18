//! The day-one bring-up script's dry run: it prints each step in order (including the layout-driven odrive_diag snapshot plan), handles mixed-vendor layouts cleanly, refuses unknown options, and sends nothing.

use std::process::Command;

fn day_one(args: &[&str]) -> (String, i32) {
    let out = Command::new("bash")
        .arg(concat!(env!("CARGO_MANIFEST_DIR"), "/scripts/day_one.sh"))
        .args(args)
        .output()
        .expect("run scripts/day_one.sh");
    (
        String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr),
        out.status.code().unwrap(),
    )
}

#[test]
fn the_dry_run_prints_the_steps_in_order_and_sends_nothing() {
    let (out, code) = day_one(&["--if", "can0", "--assign", "0x0102030405:3"]);
    assert_eq!(code, 0, "{out}");
    let steps = [
        "== build",
        "== 1. bus up",
        "== 2. drives on the bus",
        "== 3. power, thermal and error snapshot",
        "== 4. what readiness",
        "== 5. readiness",
    ];
    let mut at = 0;
    for s in steps {
        at += out[at..]
            .find(s)
            .unwrap_or_else(|| panic!("missing or out of order: {s}\n{out}"));
    }
    for want in [
        "ip link set can0 type can bitrate 1000000",
        "odrive_address enumerate",
        "DRY RUN: would send id 0x7e6",
        "odrive_diag plan for can0 (dry run",
        "odrive_diag --can can0 --layout layouts/odrive-3-bringup.layout --report json",
        "readiness plan for can0 (dry run",
        "dry run only: nothing was sent",
    ] {
        assert!(out.contains(want), "missing {want:?}\n{out}");
    }
    assert!(
        out.contains("no --yes: nothing moves"),
        "the dry run offers motion\n{out}"
    );
}

#[test]
fn the_dry_run_handles_a_mixed_vendor_layout_cleanly() {
    let (out, code) = day_one(&["--if", "can0", "--layout", "layouts/mixed-6.layout"]);
    assert_eq!(code, 0, "{out}");
    assert!(
        out.contains("node 1: query version") && out.contains("node 2: query version"),
        "{out}"
    );
    assert!(
        out.contains("skipped 4 non-odrive joint(s)") && out.contains("ak") && out.contains("rmd"),
        "{out}"
    );
}

#[test]
fn an_unknown_option_is_refused() {
    let (out, code) = day_one(&["--bogus"]);
    assert_eq!(code, 64, "{out}");
}
