//! Runs the demo's layout check (control_loop_demo --layout FILE) on a good, an invalid and a missing file, so an operator's layout can be linted before power-on and the exit codes the runbook names stay true.

use std::process::Command;

fn lint(path: &str) -> (i32, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_control_loop_demo"))
        .args(["--layout", path])
        .output()
        .unwrap();
    let text =
        String::from_utf8_lossy(&out.stdout).to_string() + &String::from_utf8_lossy(&out.stderr);
    (out.status.code().unwrap(), text)
}

#[test]
fn the_layout_check_accepts_a_good_layout_and_refuses_a_bad_or_missing_one_with_exit_2() {
    let dir = std::env::temp_dir().join(format!("layout_lint_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let bad = dir.join("bad.layout");
    std::fs::write(
        &bad,
        "layout 2\nloop_hz 500\njoint 0 odrive id=1 mode=torque bus=0 hz=500\n",
    )
    .unwrap();

    let good = concat!(env!("CARGO_MANIFEST_DIR"), "/layouts/mixed-6.layout");
    let (code, text) = lint(good);
    assert_eq!(code, 0, "{text}");
    assert!(text.contains("ok"), "{text}");
    assert!(text.contains("status            : ok (exit 0)"), "{text}");

    let (code, text) = lint(bad.to_str().unwrap());
    assert_eq!(code, 2, "{text}");
    assert!(text.contains("refused"), "{text}");
    assert!(
        text.contains("status            : refused (exit 2)"),
        "{text}"
    );

    let (code, text) = lint(dir.join("missing.layout").to_str().unwrap());
    assert_eq!(code, 2, "{text}");
    std::fs::remove_dir_all(&dir).ok();
}

/// commission ends with the same status line, so one status shape reads the same for the lint and the real run (a torque cap over the bring-up cap is refused before any bus is opened).
#[cfg(feature = "socketcan")]
#[test]
fn commission_ends_with_a_status_line_matching_its_exit_code() {
    let layout = concat!(env!("CARGO_MANIFEST_DIR"), "/layouts/mixed-6.layout");
    let out = Command::new(env!("CARGO_BIN_EXE_commission"))
        .args([
            "--can",
            "nonexistent0",
            "--layout",
            layout,
            "--max-torque",
            "20",
        ])
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&out.stdout);
    assert_eq!(out.status.code(), Some(2), "{text}");
    assert_eq!(
        text.lines().last(),
        Some("status            : refused (exit 2)"),
        "{text}"
    );
}
