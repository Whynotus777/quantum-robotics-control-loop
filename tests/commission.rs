//! Commissioning on simulated buses in virtual time: a CiA 402 bus passes every stage, an RMD bus fails only the host-silence proof it cannot offer, and refusals (an unknown node, a declined confirm) stop before anything moves.

use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{DriveMsg, DriveSide, Frame, JointFeedback, Rmd};
use quantum_control_core::commission::{run, Options, Report, Site, Verdict};

struct Sim(StepWorld<3>);

impl Site for Sim {
    type Rx = StepBus<3>;
    type Tx = StepBus<3>;
    type Clk = StepWorld<3>;
    fn rx(&self) -> Result<StepBus<3>, String> {
        Ok(self.0.endpoint(true))
    }
    fn pair(&self) -> Result<(StepBus<3>, StepBus<3>), String> {
        Ok((self.0.endpoint(true), self.0.endpoint(false)))
    }
    fn clock(&self) -> StepWorld<3> {
        self.0.clone()
    }
}

fn layout(vendor: &str, tail: &str) -> Layout {
    let mut text =
        String::from("layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n");
    for i in 0..3 {
        text += &format!(
            "joint {i} {vendor} id={} mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 {tail}\n",
            i + 1
        );
    }
    Layout::parse(&text).unwrap_or_else(|e| panic!("{e:?}"))
}

fn commission(
    side: Box<dyn DriveSide + Send>,
    layout: &Layout,
    confirm: bool,
    dry_run: bool,
) -> Report {
    let site = Sim(StepWorld::<3>::with_drive(SimDrive::new(side)));
    let opts = Options {
        dry_run,
        scan_seconds: 0.3,
        ..Options::default()
    };
    run(&site, layout, &opts, "sim", &mut |_| confirm)
}

fn stage<'a>(r: &'a Report, name: &str) -> &'a quantum_control_core::commission::Stage {
    r.stages
        .iter()
        .find(|s| s.name == name)
        .unwrap_or_else(|| panic!("no stage {name}"))
}

fn cia() -> (Box<dyn DriveSide + Send>, Layout) {
    (
        Box::new(SimCia402::new([1, 2, 3], [Units::new(5.0); 3])),
        layout("cia402", "rated=5"),
    )
}

#[test]
fn a_cia402_bus_passes_every_stage_and_the_report_says_so() {
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]);
    let layout = layout("cia402", "rated=5");
    let r = commission(Box::new(sim.clone()), &layout, true, false);
    let names: Vec<_> = r.stages.iter().map(|s| (s.name, s.status)).collect();
    assert_eq!(r.verdict(), Verdict::Pass, "{names:?} {}", r.to_json());
    assert_eq!(r.exit_code(), 0);
    assert_eq!(r.confirmed, "typed");
    let json: serde_json::Value = serde_json::from_str(&r.to_json()).unwrap();
    assert_eq!(json["schema"], "control.commission/1");
    let stages: Vec<_> = json["stages"]
        .as_array()
        .unwrap()
        .iter()
        .map(|s| s["stage"].as_str().unwrap())
        .collect();
    assert_eq!(
        stages,
        [
            "scan",
            "firmware",
            "configure",
            "confirm",
            "jog",
            "host_silence",
            "safe_stop"
        ]
    );
    assert_eq!(stage(&r, "host_silence").joints.len(), 3);
}

/// The host must never fall silent except in the host-silence proof: each drive's reaction to a silent host (RPDO deadline, consumer heartbeat) fires exactly once, there.
#[test]
fn only_the_host_silence_proof_makes_a_cia402_drive_react_to_a_silent_host() {
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]);
    let layout = layout("cia402", "rated=5");
    let r = commission(Box::new(sim.clone()), &layout, true, false);
    assert_eq!(r.verdict(), Verdict::Pass, "{}", r.to_json());
    let aborts: Vec<_> = (0..3).map(|j| sim.aborts(j)).collect();
    assert_eq!(aborts, [1, 1, 1], "{}", r.to_json());
}

#[test]
fn a_dry_run_scans_and_checks_firmware_and_does_nothing_else() {
    let (side, layout) = cia();
    let r = commission(side, &layout, true, true);
    assert_eq!(r.verdict(), Verdict::Pass, "{}", r.to_json());
    assert_eq!(r.confirmed, "none");
    for name in ["configure", "confirm", "jog", "host_silence", "safe_stop"] {
        assert_eq!(
            stage(&r, name).status,
            quantum_control_core::commission::Status::Skipped,
            "{name}"
        );
    }
}

#[test]
fn a_declined_confirm_is_refused_before_any_motion() {
    let (side, layout) = cia();
    let r = commission(side, &layout, false, false);
    assert_eq!(
        (r.verdict(), r.exit_code()),
        (Verdict::Refused, 2),
        "{}",
        r.to_json()
    );
    assert_eq!(
        stage(&r, "jog").status,
        quantum_control_core::commission::Status::Skipped
    );
}

#[test]
fn an_unknown_node_on_the_bus_is_refused() {
    // The bus has nodes 1 to 3; the layout lists only 1 and 2.
    let layout = layout("cia402", "rated=5");
    let two = Layout::parse(
        &layout
            .to_text()
            .lines()
            .filter(|l| !l.starts_with("joint 2"))
            .collect::<Vec<_>>()
            .join("\n"),
    )
    .unwrap();
    let r = commission(
        Box::new(SimCia402::new([1, 2, 3], [Units::new(5.0); 3]).with_heartbeat(20)),
        &two,
        true,
        false,
    );
    assert_eq!(
        (r.verdict(), r.exit_code()),
        (Verdict::Refused, 2),
        "{}",
        r.to_json()
    );
    assert!(
        stage(&r, "scan").detail.contains("Extra"),
        "{}",
        stage(&r, "scan").detail
    );
}

#[test]
fn an_rmd_bus_sets_the_protection_time_and_proves_the_drive_cuts_its_output() {
    let layout = layout("rmd", "");
    let r = commission(
        Box::new(Rmd::new([1, 2, 3], RMD_X8_NM_PER_A, 0).unwrap()),
        &layout,
        true,
        false,
    );
    assert_eq!(
        (r.verdict(), r.exit_code()),
        (Verdict::Pass, 0),
        "{}",
        r.to_json()
    );
    assert!(stage(&r, "configure").joints[0].detail.contains("200 ms"));
    assert!(stage(&r, "host_silence").joints[0]
        .detail
        .contains("output cut by itself"));
}

/// An RMD drive that echoes the protection-time command but never acts on it.
struct Deaf(Rmd<3>);

impl DriveSide for Deaf {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        self.0.decode_host(f)
    }
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        self.0.encode_feedback(joint, fb)
    }
    fn respond(&self, f: &Frame) -> Option<Frame> {
        self.0.respond(f)
    }
}

#[test]
fn an_rmd_drive_that_ignores_the_protection_time_fails_the_host_silence_proof() {
    let layout = layout("rmd", "");
    let r = commission(
        Box::new(Deaf(Rmd::new([1, 2, 3], RMD_X8_NM_PER_A, 0).unwrap())),
        &layout,
        true,
        false,
    );
    let (silence, drill) = (stage(&r, "host_silence"), stage(&r, "safe_stop"));
    assert_eq!(
        (r.verdict(), r.exit_code()),
        (Verdict::Fail, 1),
        "{}",
        r.to_json()
    );
    assert_eq!(
        silence.status,
        quantum_control_core::commission::Status::Fail
    );
    assert!(
        silence.joints[0].detail.contains("still turning"),
        "{}",
        silence.joints[0].detail
    );
    assert_eq!(drill.status, quantum_control_core::commission::Status::Pass);
}

fn limits(torque_cap_nm: f64, allow_limits: bool, dry_run: bool) -> Report {
    let (side, layout) = cia();
    let site = Sim(StepWorld::<3>::with_drive(SimDrive::new(side)));
    let opts = Options {
        dry_run,
        torque_cap_nm,
        allow_limits,
        scan_seconds: 0.3,
        ..Options::default()
    };
    run(&site, &layout, &opts, "sim", &mut |_| true)
}

#[test]
fn a_torque_cap_above_the_bring_up_cap_or_not_positive_and_finite_is_refused_with_exit_2() {
    for bad in [20.0, 0.0, -1.0, f64::NAN, f64::INFINITY] {
        let r = limits(bad, false, false);
        assert_eq!(r.exit_code(), 2, "cap {bad}");
        assert_eq!(
            stage(&r, "limits").status,
            quantum_control_core::commission::Status::Fail
        );
        assert!(
            r.stages.iter().all(|s| s.name != "scan"),
            "nothing ran before the refusal"
        );
    }
}

#[test]
fn the_override_lifts_the_cap_but_not_an_invalid_cap_and_a_dry_run_is_unaffected() {
    assert_ne!(
        limits(20.0, true, false).exit_code(),
        2,
        "the override lifts the cap"
    );
    assert_eq!(limits(f64::NAN, true, false).exit_code(), 2);
    assert_ne!(
        limits(20.0, false, true).exit_code(),
        2,
        "a dry run moves nothing"
    );
}

#[test]
fn the_jog_stage_and_each_jogged_joint_record_their_worst_wait_and_other_stages_do_not() {
    let sim = SimCia402::new([1, 2, 3], [Units::new(5.0); 3]);
    let r = commission(
        Box::new(sim.clone()),
        &layout("cia402", "rated=5"),
        true,
        false,
    );
    let json: serde_json::Value = serde_json::from_str(&r.to_json()).unwrap();
    let jog = json["stages"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["stage"] == "jog")
        .unwrap();
    let joints: Vec<u64> = jog["joints"]
        .as_array()
        .unwrap()
        .iter()
        .map(|j| {
            j["worst_wait_us"]
                .as_u64()
                .expect("jogged joint records its worst wait")
        })
        .collect();
    assert_eq!(joints.len(), 3);
    assert_eq!(
        quantum_control_core::commission::stage_worst_wait_us(&json, "jog"),
        joints.iter().copied().max(),
        "{json}"
    );
    for s in json["stages"]
        .as_array()
        .unwrap()
        .iter()
        .filter(|s| s["stage"] != "jog")
    {
        assert!(s.get("worst_wait_us").is_none(), "{s}");
    }
}
