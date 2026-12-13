//! The joint and bus layout file: the shipped presets pass the bus budget, queuing and stop-bound checks, and each way a layout can be wrong is refused with a message that names the line, joint or bus and the number that breaks.

use quantum_control_core::can::layout::{Layout, LayoutError};
use std::fmt::Write;

fn preset(name: &str) -> Layout {
    Layout::preset(name).expect("shipped").expect("valid")
}

fn joints(vendor: &str, n: usize, bus: usize, hz: u32) -> String {
    let mut out = String::new();
    for j in 0..n {
        writeln!(
            out,
            "joint {j} {vendor} id={} mode=torque bus={bus} hz={hz}",
            j + 1
        )
        .unwrap();
    }
    out
}

#[test]
fn the_shipped_presets_validate_with_the_bus_load_and_stop_bound_they_claim() {
    for name in ["mixed-6", "fd-24x3"] {
        let layout = preset(name);
        let plan = layout.validate().unwrap();
        println!("{name}\n{plan}");
        assert!(plan.buses.iter().all(|b| b.load.utilisation <= 0.7));
        assert!(plan.buses.iter().all(|b| b.stop_bound.as_millis() < 20));
    }
    assert_eq!(preset("mixed-6").joints.len(), 6);
    assert_eq!(preset("fd-24x3").joints.len(), 24);
    assert_eq!(preset("fd-24x3").validate().unwrap().buses.len(), 3);
}

#[test]
fn the_files_under_layouts_are_the_presets() {
    for name in ["mixed-6", "fd-24x3"] {
        let file = std::fs::read_to_string(format!("layouts/{name}.layout")).unwrap();
        assert_eq!(Layout::parse(&file).unwrap().joints, preset(name).joints);
    }
}

#[test]
fn twenty_four_axes_on_one_classic_bus_are_refused_with_the_load_and_what_fits() {
    let text = format!(
        "layout 1\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n{}",
        joints("odrive", 24, 0, 1000)
    );
    let err = Layout::parse(&text).unwrap_err();
    let LayoutError::Overloaded {
        bus: 0,
        fits,
        joints: 24,
        ..
    } = err
    else {
        panic!("{err}")
    };
    assert!((1..=4).contains(&fits), "{err}");
    let message = err.to_string();
    assert!(
        message.contains("bus 0 is overloaded") && message.contains("24 joints"),
        "{message}"
    );
}

#[test]
fn slow_fault_detection_fails_the_stop_bound() {
    let text = format!(
        "layout 1\nloop_hz 500\ndetection odrive\nbus 0 classic 1000000\n{}",
        joints("odrive", 2, 0, 500)
    );
    let err = Layout::parse(&text).unwrap_err();
    assert!(
        matches!(
            err,
            LayoutError::StopBound { bus: 0, .. } | LayoutError::Queuing { .. }
        ),
        "{err}"
    );
}

#[test]
fn a_bad_file_is_refused_at_its_line() {
    let ok = "layout 1\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n";
    let cases = [
        ("layout 2\n".to_string(), "version 2"),
        (format!("{ok}joint 0 odrive id=1 mode=torque bus=0 hz=250\n"), "250 Hz"),
        (format!("{ok}joint 0 odrive id=1 mode=torque bus=1 hz=500\n"), "bus 1"),
        (
            format!("{ok}joint 0 odrive id=1 mode=torque bus=0 hz=500\njoint 1 odrive id=1 mode=torque bus=0 hz=500\n"),
            "share id 1",
        ),
        (format!("{ok}joint 0 maxon id=1 mode=torque bus=0 hz=500\n"), "line 5"),
        (format!("{ok}joint 0 odrive id=1 mode=spin bus=0 hz=500\n"), "mode \"spin\""),
        (format!("{ok}joint 1 odrive id=1 mode=torque bus=0 hz=500\n"), "expected joint 0"),
        ("loop_hz 500\n".to_string(), "first line"),
    ];
    for (text, expect) in cases {
        let message = Layout::parse(&text).unwrap_err().to_string();
        assert!(message.contains(expect), "{expect:?} not in {message:?}");
    }
}
