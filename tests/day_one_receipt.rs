//! The typed day-one receipt builder: a healthy bus is ok, faulted and silent joints are named in failed_joints with the bus summary, a missing snapshot marks its bus failed, and readiness ready/not_ready keep ok while fail clears it.

use std::path::{Path, PathBuf};

use quantum_control_core::can::day_one_receipt::{build, utc_timestamp, BusInput, Inputs};
use serde_json::Value;

fn dir() -> PathBuf {
    let d = std::env::temp_dir().join(format!(
        "qrcl_day_one_receipt_{}_{:?}",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn write(path: &Path, text: &str) -> String {
    std::fs::write(path, text).unwrap();
    path.to_str().unwrap().to_string()
}

fn snapshot(joints: &[(&str, u8, &str)]) -> String {
    let count = |s: &str| joints.iter().filter(|j| j.2 == s).count();
    let list: Vec<String> = joints
        .iter()
        .map(|(v, id, s)| format!(r#"{{"vendor":"{v}","id":{id},"status":"{s}"}}"#))
        .collect();
    format!(
        r#"{{"schema":"control.bus_diag/1","summary":{{"total":{},"ok":{},"warn":{},"fault":{},"no_response":{}}},"joints":[{}]}}"#,
        joints.len(),
        count("ok"),
        count("warn"),
        count("fault"),
        count("no_response"),
        list.join(",")
    )
}

fn inputs(d: &Path, readiness: &str, buses: Vec<BusInput>) -> Inputs {
    Inputs {
        timestamp: "2026-12-18T08:00:00Z".into(),
        layout: "layouts/mixed.layout".into(),
        interfaces: vec!["vcan0".into()],
        bus_up_exit: 0,
        enumerate_exit: Some(0),
        readiness_exit: Some(1),
        readiness_path: write(
            &d.join("readiness.json"),
            &format!(r#"{{"schema":"control.readiness/1","status":"{readiness}"}}"#),
        ),
        buses,
    }
}

fn bus(d: &Path, n: u64, text: Option<&str>, exit: i64) -> BusInput {
    let path = d.join(format!("bus_diag-bus{n}.json"));
    if let Some(t) = text {
        write(&path, t);
    }
    BusInput {
        bus: n,
        interface: format!("can{n}"),
        path: path.to_str().unwrap().into(),
        exit,
    }
}

#[test]
fn a_healthy_bus_with_not_ready_readiness_gives_an_ok_receipt_naming_every_field() {
    let d = dir();
    let b = bus(
        &d,
        0,
        Some(&snapshot(&[("odrive", 1, "ok"), ("ak", 7, "warn")])),
        0,
    );
    let (r, ok) = build(&inputs(&d, "not_ready", vec![b]));
    assert!(ok, "{r}");
    for key in [
        "schema",
        "timestamp",
        "layout",
        "interfaces",
        "bus_up_exit",
        "enumerate_exit",
        "readiness_exit",
        "readiness_status",
        "readiness_path",
        "buses",
        "ok",
    ] {
        assert!(
            !r[key].is_null() || key == "enumerate_exit",
            "missing {key}"
        );
    }
    assert_eq!(r["schema"], "control.day_one/1");
    assert_eq!(r["readiness_status"], "not_ready");
    assert_eq!(r["buses"][0]["summary"]["warn"], 1);
    assert_eq!(r["failed_joints"], serde_json::json!([]));
    assert!(build(&inputs(&d, "ready", vec![])).1);
}

#[test]
fn faulted_and_silent_joints_are_named_and_summed_across_buses() {
    let d = dir();
    let b0 = bus(
        &d,
        0,
        Some(&snapshot(&[
            ("odrive", 1, "ok"),
            ("cia402", 5, "ok"),
            ("rmd", 3, "no_response"),
            ("ak", 7, "fault"),
        ])),
        1,
    );
    let b1 = bus(&d, 1, Some(&snapshot(&[("rmd", 4, "no_response")])), 1);
    let (r, ok) = build(&inputs(&d, "not_ready", vec![b0, b1]));
    assert!(!ok);
    assert_eq!(r["ok"], false);
    assert_eq!(
        r["failed_joints"],
        serde_json::json!([
            {"vendor": "rmd", "id": 3, "rating": "no_response"},
            {"vendor": "ak", "id": 7, "rating": "fault"},
            {"vendor": "rmd", "id": 4, "rating": "no_response"},
        ])
    );
    assert_eq!(
        r["bus_summary"],
        serde_json::json!({"total": 5, "ok": 2, "warn": 0, "fault": 1, "no_response": 2})
    );
    assert_eq!(r["buses"][1]["failed_joints"][0]["id"], 4);
}

#[test]
fn a_missing_or_unreadable_snapshot_marks_that_bus_failed_without_losing_the_others() {
    let d = dir();
    let good = bus(&d, 0, Some(&snapshot(&[("odrive", 1, "ok")])), 0);
    let missing = bus(&d, 1, None, 1);
    let garbage = bus(&d, 2, Some("not json"), 0);
    let (r, ok) = build(&inputs(&d, "ready", vec![good, missing, garbage]));
    assert!(!ok);
    assert_eq!(r["buses"][0]["summary"]["ok"], 1);
    assert!(r["buses"][1]["error"]
        .as_str()
        .unwrap()
        .contains("cannot read"));
    assert!(r["buses"][1]["summary"].is_null());
    assert!(r["buses"][2]["error"]
        .as_str()
        .unwrap()
        .contains("not JSON"));
    assert_eq!(r["bus_summary"]["total"], 1);
    let text = r.to_string();
    assert_eq!(serde_json::from_str::<Value>(&text).unwrap(), r);
}

#[test]
fn readiness_fail_or_a_missing_readiness_report_clears_ok_and_the_timestamp_is_utc() {
    let d = dir();
    let healthy = || bus(&d, 0, Some(&snapshot(&[("odrive", 1, "ok")])), 0);
    let (r, ok) = build(&inputs(&d, "fail", vec![healthy()]));
    assert!(!ok);
    assert_eq!(r["readiness_status"], "fail");
    let mut i = inputs(&d, "ready", vec![healthy()]);
    i.readiness_path = d.join("absent.json").to_str().unwrap().into();
    let (r, ok) = build(&i);
    assert!(!ok);
    assert_eq!(r["readiness_status"], "fail");
    let mut i = inputs(&d, "ready", vec![healthy()]);
    i.bus_up_exit = 1;
    assert!(!build(&i).1);

    assert_eq!(utc_timestamp(0), "1970-01-01T00:00:00Z");
    assert_eq!(utc_timestamp(1_797_579_948), "2026-12-18T07:45:48Z");
}
