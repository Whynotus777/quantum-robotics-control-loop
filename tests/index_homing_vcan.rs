//! Ignored end-to-end test of 'control_loop_demo --index-layout' over a Linux virtual CAN interface against the simulated ODrives: a search that finishes lets the run start, and one that never finishes exits 1 with the status line before any loop runs. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::process::Command;
use std::time::Duration;

use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::sim::shared_plant;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Runs the demo with joint 0 on 'home=index' (1 s search limit) against drives whose search takes 'search'; returns the exit code, stdout and stderr.
fn demo(tag: &str, search: Option<Duration>) -> (Option<i32>, String, String) {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    let _drives = SimOdrive::spawn(
        bus,
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            index_search: search,
            ..SimOdriveConfig::default()
        },
    );
    let mut text = String::from("layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n");
    for i in 0..3 {
        let home = if i == 0 {
            " home=index home_timeout=1"
        } else {
            ""
        };
        text += &format!(
            "joint {i} odrive id={} mode=torque bus=0 hz=500 kp=20 kd=1 torque=1{home}\n",
            i + 1
        );
    }
    let layout = std::env::temp_dir().join(format!("index_homing_{tag}.layout"));
    std::fs::write(&layout, text).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_control_loop_demo"))
        .args([
            "--can",
            &ifname(),
            "--odrive",
            "1,2,3",
            "--odrive-arm",
            "--seconds",
            "1",
            "--index-layout",
        ])
        .arg(&layout)
        .output()
        .expect("run control_loop_demo");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_finished_index_search_lets_the_demo_start_its_loop_over_vcan() {
    let (_, out, err) = demo("ok", Some(Duration::from_millis(300)));
    assert!(
        out.contains("index homing      : ok"),
        "stdout: {out}\nstderr: {err}"
    );
    assert!(!err.contains("status            : fail"), "stderr: {err}");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn an_index_search_that_never_finishes_exits_1_with_the_status_line_over_vcan() {
    let (code, out, err) = demo("timeout", None);
    assert_eq!(code, Some(1), "stdout: {out}\nstderr: {err}");
    assert!(
        err.contains("status            : fail (exit 1)"),
        "stderr: {err}"
    );
    assert!(err.contains("the axis was set idle"), "stderr: {err}");
    assert!(!out.contains("index homing      : ok"), "stdout: {out}");
}
