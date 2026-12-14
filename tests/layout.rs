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
    for name in ["mixed-6", "fd-24x3", "mixed-rate"] {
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
    for name in ["mixed-6", "fd-24x3", "mixed-rate"] {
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
        ("layout 9\n".to_string(), "version 9"),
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

/// The six-joint preset as it was written in version 1.
const MIXED_6_V1: &str = "layout 1\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\nbus 1 classic 1000000\nbus 2 classic 1000000\n\
joint 0 odrive id=1 mode=torque bus=0 hz=500\njoint 1 odrive id=2 mode=torque bus=0 hz=500\n\
joint 2 ak id=1 mode=position bus=1 hz=500\njoint 3 ak id=2 mode=position bus=1 hz=500\n\
joint 4 rmd id=1 mode=velocity bus=2 hz=500\njoint 5 rmd id=2 mode=velocity bus=2 hz=500\n";

#[test]
fn a_version_1_file_migrates_to_the_same_layout_in_version_2() {
    let old = Layout::parse(MIXED_6_V1).unwrap();
    assert_eq!(old.source_version, 1);
    let text = old.to_text();
    assert!(
        text.starts_with("layout 2\n") && text.contains("slot=0"),
        "{text}"
    );
    let migrated = Layout::parse(&text).unwrap();
    assert_eq!(migrated.source_version, 2);
    assert_eq!(migrated.joints, old.joints);
    assert_eq!(migrated.to_text(), text, "writing it again changes nothing");
    assert_eq!(
        migrated.validate().unwrap().to_string(),
        old.validate().unwrap().to_string()
    );
}

#[test]
fn slow_joints_spread_over_the_cycles_and_the_analysis_sees_the_difference() {
    let layout = preset("mixed-rate");
    let slots: Vec<u32> = layout.joints[4..].iter().map(|j| j.slot).collect();
    assert_eq!(layout.joints[3].hz, 1000.0);
    assert!(
        slots.iter().all(|&s| s < 4)
            && slots[0] != slots[1]
            && slots[1] != slots[2]
            && slots[0] != slots[2],
        "{slots:?}"
    );
    let spread = layout.validate().unwrap().buses[1];
    assert_eq!((spread.cycles, spread.peak_commands), (4, 2));
    // The same joints all commanded in cycle 0 queue behind one another.
    let text = layout
        .to_text()
        .lines()
        .map(|l| match l.starts_with("joint") && l.contains("hz=250") {
            true => l.replace(
                &format!(
                    "slot={}",
                    l.split("slot=").nth(1).unwrap().split(' ').next().unwrap()
                ),
                "slot=0",
            ),
            false => l.to_string(),
        })
        .collect::<Vec<_>>()
        .join("\n");
    let piled = Layout::parse(&text).unwrap().validate().unwrap().buses[1];
    assert_eq!(piled.peak_commands, 4);
    assert!(
        piled.command_response > spread.command_response,
        "{piled:?} {spread:?}"
    );
}

#[test]
fn a_mixed_rate_layout_gives_the_loop_its_modes_gains_limits_schedule_and_drive_scales() {
    use quantum_control_core::can::cubemars::Model;
    use quantum_control_core::controller::Controller;
    let layout = preset("mixed-rate");
    let rt = layout
        .runtime::<7>(&quantum_control_core::SafetyConfig::default())
        .unwrap();
    let max: Vec<f64> = rt.channels.iter().map(|c| c.max).collect();
    assert_eq!(
        max,
        [4.0, 4.0, 3.0, 3.0, 3.0, 3.0, 5.0],
        "torque, position and speed limits"
    );
    assert_eq!(rt.schedule.period, [1, 1, 1, 1, 4, 4, 4]);
    assert_eq!(rt.ak_ranges[3], Model::Ak70_10.range());
    assert_eq!(rt.ak_ranges[4], Model::Ak60_6.range());
    // The first joint is a torque joint with kp 60 and kd 3: its PD output for a 0.1 rad error at rest is 6.
    let mut controller = rt.controller;
    let out = controller.step(&[0.0; 7], &[0.0; 7], &[0.1; 7], 0.001);
    assert!(
        (out[0] - 6.0).abs() < 1e-9 && (out[2] - 4.0).abs() < 1e-9,
        "{out:?}"
    );
    assert_eq!(out[3], 0.1, "a position joint passes its setpoint through");
    assert!(layout
        .runtime::<6>(&quantum_control_core::SafetyConfig::default())
        .is_err());
}

#[test]
fn a_servo_joint_takes_its_gear_ratio_from_its_model_and_needs_pole_pairs_where_unknown() {
    let head = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n";
    let missing = Layout::parse(&format!(
        "{head}joint 0 ak-servo id=1 mode=velocity bus=0 hz=500 model=AK60-6\n"
    ))
    .unwrap_err();
    assert!(
        missing.to_string().contains("AK60-6's pole pairs")
            && missing.to_string().contains("pole_pairs=N"),
        "{missing}"
    );
    let ok = Layout::parse(&format!("{head}joint 0 ak-servo id=1 mode=velocity bus=0 hz=500 model=AK60-6 pole_pairs=14\njoint 1 ak-servo id=2 mode=velocity bus=0 hz=500 model=AK80-9\n")).unwrap();
    let rt = ok
        .runtime::<2>(&quantum_control_core::SafetyConfig::default())
        .unwrap();
    assert_eq!(
        (rt.servo_scales[0].gear_ratio, rt.servo_scales[0].pole_pairs),
        (6.0, 14.0)
    );
    assert_eq!(
        (rt.servo_scales[1].gear_ratio, rt.servo_scales[1].pole_pairs),
        (9.0, 21.0)
    );
}

#[test]
fn a_bad_version_2_joint_is_refused_with_what_is_wrong() {
    let head = "layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\nbus 1 fd 1000000 5000000\n";
    let cases = [
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=300",
            "not a whole divisor",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=250 slot=4",
            "slot 4 is outside its 4 cycles",
        ),
        (
            "joint 0 ak id=1 mode=position bus=0 hz=100",
            "Use at least 200 Hz",
        ),
        (
            "joint 0 rmd id=1 mode=velocity bus=0 hz=500 kp=3",
            "host PD gains of a torque joint",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=1000 position=3",
            "position= does not apply to a torque joint",
        ),
        (
            "joint 0 ak id=1 mode=torque bus=0 hz=1000 model=AK40-10 torque=6",
            "AK40-10's +-5",
        ),
        (
            "joint 0 ak id=1 mode=velocity bus=0 hz=1000 model=AK80-64",
            "speed= within it",
        ),
        (
            "joint 0 ak id=1 mode=velocity bus=0 hz=1000 model=AK99-1",
            "expected one of AK10-9",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=1000 model=AK70-10",
            "only ak and ak-servo",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=1000 slott=1",
            "unknown joint field \"slott\"",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=1000 hz=500",
            "hz= is given twice",
        ),
        (
            "joint 0 odrive id=1 mode=torque bus=1 hz=1000 torque=-1",
            "must be above zero",
        ),
    ];
    for (joint, expect) in cases {
        let message = Layout::parse(&format!("{head}{joint}\n"))
            .unwrap_err()
            .to_string();
        assert!(message.contains(expect), "{expect:?} not in {message:?}");
    }
    let old = Layout::parse("layout 1\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 kp=3\n").unwrap_err();
    assert!(
        old.to_string().contains("kp= needs layout version 2")
            && old.to_string().contains("line 5"),
        "{old}"
    );
}

#[test]
fn periods_that_never_realign_within_the_limit_are_refused() {
    let text = "layout 2\nloop_hz 77\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=11\njoint 1 odrive id=2 mode=torque bus=0 hz=7\n";
    let message = Layout::parse(text).unwrap_err().to_string();
    assert!(
        message.contains("do not repeat within 64 cycles"),
        "{message}"
    );
}

#[test]
fn calibration_and_homing_fields_reach_the_runtime_and_survive_a_rewrite() {
    use quantum_control_core::homing::Method;
    let text = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n\
joint 0 odrive id=1 mode=position bus=0 hz=500 offset=1.5 dir=-1 min=-1 max=2 home=stop home_speed=0.3 home_timeout=5\n\
joint 1 ak id=1 mode=torque bus=0 hz=500 home=stop home_torque=1 home_dir=-1\n\
joint 2 rmd id=1 mode=velocity bus=0 hz=500 home=current\n";
    let layout = Layout::parse(text).unwrap();
    assert_eq!(
        Layout::parse(&layout.to_text()).unwrap().joints,
        layout.joints
    );
    let rt = layout
        .runtime::<3>(&quantum_control_core::SafetyConfig::default())
        .unwrap();
    let c = rt.calibration[0];
    assert_eq!(
        (c.offset_rad, c.sign, c.min_rad, c.max_rad),
        (1.5, -1.0, -1.0, 2.0)
    );
    assert!(rt.calibration[1].min_rad.is_infinite());
    let h = rt.homing[0].unwrap();
    assert_eq!(
        (h.method, h.speed_rad_s, h.torque_nm, h.timeout.as_secs()),
        (Method::HardStop, 0.3, 0.5, 5)
    );
    let stop = rt.homing[1].unwrap();
    assert_eq!(
        (stop.method, stop.direction, stop.torque_nm),
        (Method::HardStop, -1.0, 1.0)
    );
    assert_eq!(rt.homing[2].unwrap().method, Method::Current);
}

#[test]
fn bad_calibration_and_homing_fields_are_refused() {
    let head = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n";
    let cases = [
        (
            "odrive id=1 mode=torque bus=0 hz=500 dir=2",
            "dir= must be 1 or -1",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 min=1 max=1",
            "min= must be below max=",
        ),
        (
            "rmd id=1 mode=torque bus=0 hz=500 home=index",
            "home=index needs a drive that reports its encoder index",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 home_speed=1",
            "need home=",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 home=stop home_torque=6",
            "5 N m command clamp",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 home=stop home_speed=30",
            "at most 20 rad/s",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 home=stop home_timeout=90",
            "at most 60 s",
        ),
        (
            "odrive id=1 mode=torque bus=0 hz=500 home=spin",
            "expected current, index or stop",
        ),
    ];
    for (joint, expect) in cases {
        let message = Layout::parse(&format!("{head}joint 0 {joint}\n"))
            .unwrap_err()
            .to_string();
        assert!(message.contains(expect), "{expect:?} not in {message:?}");
    }
}

/// The first-power-on ODrive layout loads, validates, has three torque joints with caps at or under the bring-up cap, and none asks for index homing.
#[test]
fn the_odrive_bringup_layout_is_valid_and_within_the_bringup_cap() {
    use quantum_control_core::can::layout::Layout;
    use quantum_control_core::safety::BRINGUP_MAX_COMMAND;
    let l = Layout::load(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/layouts/odrive-3-bringup.layout"
    ))
    .unwrap();
    l.validate().unwrap();
    assert_eq!(l.joints.len(), 3);
    for j in &l.joints {
        assert_eq!(format!("{:?}", j.vendor), "Odrive");
        let cap = j.limits.torque_nm.expect("every joint names a torque cap");
        assert!(
            cap > 0.0 && cap <= BRINGUP_MAX_COMMAND,
            "joint {} cap {cap}",
            j.id
        );
        assert!(!format!("{:?}", j.setup.home).contains("Index"));
    }
}

#[test]
fn home_index_is_accepted_for_odrive_only_and_selects_the_gated_joints() {
    let head = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n";
    let odrive = |tail: &str| {
        Layout::parse(&format!("{head}joint 0 odrive id=1 mode=torque bus=0 hz=500 {tail}\njoint 1 odrive id=2 mode=torque bus=0 hz=500\njoint 2 odrive id=3 mode=torque bus=0 hz=500 home=index\n"))
    };
    assert_eq!(
        odrive("home=index")
            .expect("odrive may home by index")
            .index_joints(),
        0b101
    );
    assert_eq!(odrive("home=current").expect("valid").index_joints(), 0b100);
    assert!(Layout::parse(&format!(
        "{head}joint 0 rmd id=1 mode=torque bus=0 hz=500 home=index\n"
    ))
    .is_err());
}
