//! Ignored end-to-end test of the commission binary over a Linux virtual CAN interface: it brings up simulated ODrive, RMD and CiA 402 drives, reads the JSON report back, and checks the exit status, every stage and the refusal of an unknown node. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::io::Write;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::sim_odrive::{
    sim_flat_endpoints_json, SimOdrive, SimOdriveConfig, SIM_WATCHDOG_ENDPOINTS,
};
use quantum_control_core::can::socket::{RxFilter, SocketBus};
use quantum_control_core::can::{DriveSide, Rmd};
use quantum_control_core::sim::shared_plant;

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Simulated drives answering on the interface until dropped.
enum Drives {
    /// Held so that dropping it stops the simulated axes.
    #[allow(dead_code)]
    Odrive(SimOdrive),
    /// The thread's stop flag and handle, and for a CiA 402 rig a handle on the simulated drives for [Drives::report].
    Stepped(
        Arc<AtomicBool>,
        Option<JoinHandle<()>>,
        Option<SimCia402<3>>,
    ),
}

impl Drives {
    /// What each simulated CiA 402 drive saw (state, accepted RPDOs, silent-host reactions); empty for other rigs.
    fn report(&self) -> String {
        match self {
            Self::Stepped(_, _, Some(sim)) => {
                format!("\n  drives as they saw it:\n  {}", sim.report())
            }
            _ => String::new(),
        }
    }
}

impl Drop for Drives {
    fn drop(&mut self) {
        if let Self::Stepped(stop, thread, _) = self {
            stop.store(true, Relaxed);
            if let Some(t) = thread.take() {
                let _ = t.join();
            }
        }
    }
}

/// Starts the simulated drives from a thread pinned to the drive CPU, so every thread they spawn inherits it and the jog keeps the highest CPU to itself.
fn start(vendor: &str, ids: [u8; 3]) -> Drives {
    let vendor = vendor.to_string();
    std::thread::spawn(move || {
        if let Some(cpu) = quantum_control_core::rt::default_drive_cpu() {
            let _ = quantum_control_core::rt::pin_current_thread(cpu);
        }
        quantum_control_core::rt::enter_sim_thread();
        start_here(&vendor, ids)
    })
    .join()
    .expect("start the simulated drives")
}

fn start_here(vendor: &str, ids: [u8; 3]) -> Drives {
    let bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("open drive side");
    if vendor == "odrive" {
        return Drives::Odrive(SimOdrive::spawn(
            bus,
            ids,
            shared_plant::<3>(0.02, 0.05),
            SimOdriveConfig {
                watchdog_endpoints: Some(SIM_WATCHDOG_ENDPOINTS),
                ..SimOdriveConfig::default()
            },
        ));
    }
    let mut sim = None;
    let side: Box<dyn DriveSide + Send> = match vendor {
        "rmd" => Box::new(Rmd::new(ids, RMD_X8_NM_PER_A, 0).unwrap()),
        _ => {
            let cia = SimCia402::new(ids, [Units::new(5.0); 3]).with_heartbeat(20);
            sim = Some(cia.clone());
            Box::new(cia)
        }
    };
    let stop = Arc::new(AtomicBool::new(false));
    let thread = std::thread::spawn({
        let stop = stop.clone();
        move || {
            let mut bus = bus;
            let mut drive = SimDrive::<3>::new(side);
            let mut next = Instant::now();
            while !stop.load(Relaxed) {
                drive.tick(&mut bus).expect("sim drive tick");
                next += Duration::from_millis(1);
                std::thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        }
    });
    Drives::Stepped(stop, Some(thread), sim)
}

/// Runs the binary against a layout of `vendor` joints with ids 1..=`joints`; returns the exit code and the parsed report, or why there is none.
fn commission(
    tag: &str,
    vendor: &str,
    joints: u8,
    extra: &[&str],
) -> Result<(i32, serde_json::Value), String> {
    let dir = std::env::temp_dir();
    let layout = dir.join(format!("commission_{tag}.layout"));
    let json = dir.join(format!("commission_{tag}.json"));
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..joints {
        let tail = match vendor {
            "cia402" => "rated=5",
            _ => "",
        };
        text += &format!(
            "joint {i} {vendor} id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 {tail}\n",
            i + 1
        );
    }
    std::fs::write(&layout, text).unwrap();
    let status = Command::new(env!("CARGO_BIN_EXE_commission"))
        .args(["--can", &ifname(), "--seconds", "0.6", "--yes", "--layout"])
        .arg(&layout)
        .arg("--json")
        .arg(&json)
        .args(extra)
        .status()
        .map_err(|e| format!("run commission: {e}"))?;
    let text =
        std::fs::read_to_string(&json).map_err(|e| format!("no report written ({status}): {e}"))?;
    if text.contains(" of 3: the host missed a deadline") {
        println!("JOG_RETRIED {tag}");
    }
    let doc = serde_json::from_str(&text).map_err(|e| format!("report is not JSON: {e}"))?;
    Ok((status.code().unwrap_or(-1), doc))
}

fn statuses(doc: &serde_json::Value) -> Vec<(String, String)> {
    doc["stages"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| {
            (
                s["stage"].as_str().unwrap().into(),
                s["status"].as_str().unwrap().into(),
            )
        })
        .collect()
}

/// Every stage that did not pass, with its detail and each failing joint's, so a log tail names what broke.
fn failing(doc: &serde_json::Value) -> String {
    let text = |v: &serde_json::Value| v.as_str().unwrap_or("?").to_string();
    let mut out = String::new();
    for s in doc["stages"].as_array().into_iter().flatten() {
        if s["status"] == "pass" {
            continue;
        }
        out += &format!(
            "  stage {} {}: {}\n",
            text(&s["stage"]),
            text(&s["status"]),
            text(&s["detail"])
        );
        for j in s["joints"].as_array().into_iter().flatten() {
            if j["status"] != "pass" {
                out += &format!(
                    "    joint {} id {} {}: {}\n",
                    j["joint"],
                    j["id"],
                    text(&j["status"]),
                    text(&j["detail"])
                );
            }
        }
    }
    out
}

/// Checks the exit code, the verdict and the stage-by-stage statuses, and says which differ.
fn judge(
    (code, doc): &(i32, serde_json::Value),
    want_code: i32,
    verdict: &str,
    want: &[(&str, &str)],
) -> Result<(), String> {
    let want: Vec<_> = want
        .iter()
        .map(|(a, b)| (a.to_string(), b.to_string()))
        .collect();
    let got = statuses(doc);
    if *code == want_code && doc["verdict"] == verdict && got == want {
        return Ok(());
    }
    Err(format!(
        "exit {code} (want {want_code}), verdict {} (want {verdict}), stages {got:?}\n{}",
        doc["verdict"],
        failing(doc)
    ))
}

/// The file each case's result is appended to; run_vcan.sh deletes it before the tests.
fn cases_file() -> std::path::PathBuf {
    std::env::temp_dir().join("commission_vcan_cases.txt")
}

/// Runs one case, prints its PASS or FAIL line (with the failing stages) at once, and records a failure for the final assertion.
fn case(name: &str, failures: &mut Vec<String>, run: impl FnOnce() -> Result<(), String>) {
    let line = match run() {
        Ok(()) => format!("CASE {name}: PASS"),
        Err(why) => {
            failures.push(format!("{name}\n{why}"));
            format!("CASE {name}: FAIL\n{why}")
        }
    };
    println!("{line}");
    // Also kept in a file, so run_vcan.sh can print the failing case last, where a log tail sees it.
    if let Ok(mut f) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(cases_file())
    {
        let _ = writeln!(f, "{line}");
    }
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn the_binary_commissions_each_simulated_vendor_on_vcan() {
    let all = |silence: &'static str| {
        [
            ("scan", "pass"),
            ("firmware", "pass"),
            ("configure", "pass"),
            ("confirm", "pass"),
            ("jog", "pass"),
            ("host_silence", silence),
            ("safe_stop", "pass"),
        ]
    };
    let mut failures = Vec::new();
    case("cia402", &mut failures, || {
        let drives = start("cia402", [1, 2, 3]);
        let run = commission("cia402", "cia402", 3, &[])?;
        judge(&run, 0, "pass", &all("pass")).map_err(|e| e + &drives.report())?;
        let doc = &run.1;
        if doc["schema"] != "control.commission/1" || doc["confirmed"] != "assumed_yes" {
            return Err(format!(
                "schema {} confirmed {}",
                doc["schema"], doc["confirmed"]
            ));
        }
        Ok(())
    });
    // The RMD drive takes the protection time (0xB3) and cuts its output when the host goes silent.
    case("rmd", &mut failures, || {
        let _drives = start("rmd", [1, 2, 3]);
        judge(&commission("rmd", "rmd", 3, &[])?, 0, "pass", &all("pass"))
    });
    // Given the build's endpoint file the watchdog is set and proved, so the rig passes; without it (the unit tests) host silence stays unsupported.
    case("odrive", &mut failures, || {
        let _drives = start("odrive", [1, 2, 3]);
        let file = std::env::temp_dir().join("odrive_sim_flat_endpoints.json");
        std::fs::write(&file, sim_flat_endpoints_json())
            .map_err(|e| format!("write the sim endpoints file: {e}"))?;
        let run = commission(
            "odrive",
            "odrive",
            3,
            &["--endpoints", file.to_str().ok_or("path is not utf-8")?],
        )?;
        judge(&run, 0, "pass", &all("pass"))
    });
    // The bus has node 3 but the layout names only 1 and 2: refused before any motion.
    case("unknown_node", &mut failures, || {
        let _drives = start("cia402", [1, 2, 3]);
        judge(
            &commission("unknown", "cia402", 2, &[])?,
            2,
            "refused",
            &[("scan", "fail")],
        )
    });
    assert!(
        failures.is_empty(),
        "{} of 4 cases failed:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

/// The safe-stop drill with the host stalled for 30 to 200 ms right after the stop is ordered: each stop is judged on the frames' arrival times and the controller's own commanded deceleration is checked against the limit. Prints one SWEEP row per stall (judged and commanded decel) before asserting, so a failing length still reports its numbers.
#[test]
#[ignore = "needs a vcan interface (scripts/run_vcan.sh)"]
fn a_host_stall_of_any_length_in_the_middle_of_a_safe_stop_neither_over_brakes_nor_fails_the_verdict(
) {
    let _drives = start("cia402", [1, 2, 3]);
    let mut bad = Vec::new();
    for stall in [30, 60, 100, 200] {
        let tag = format!("stall{stall}");
        let run = commission(
            &tag,
            "cia402",
            3,
            &["--stall-after-stop-ms", &stall.to_string(), "--trace-ramp"],
        )
        .expect("commission");
        let stage = run.1["stages"]
            .as_array()
            .and_then(|s| s.iter().find(|s| s["stage"] == "safe_stop"))
            .cloned()
            .unwrap_or_default();
        println!(
            "SWEEP stall_ms={stall} status={} {}",
            stage["status"], stage["detail"]
        );
        if stage["status"] != "pass"
            || !stage["detail"]
                .as_str()
                .unwrap_or_default()
                .contains("commanded ")
        {
            bad.push(stall);
        }
    }
    assert!(
        bad.is_empty(),
        "stalls {bad:?} ms failed the safe stop (rows above)"
    );
}
