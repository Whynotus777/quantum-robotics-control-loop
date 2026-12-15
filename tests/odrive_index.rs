//! Index homing against the simulated ODrive: a search that finishes opens the gate, and a timeout, an axis error or a lost bus leaves the axis idle (disabled) and the gate closed.

use std::time::Duration;

use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::odrive::{decode_heartbeat, AxisState, ODrive};
use quantum_control_core::can::odrive_index::{run_index_search, Failure, HomedMask};
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::{ControlMode, FrameBus, JointCodec, JointCommand};
use quantum_control_core::sim::shared_plant;

fn drive() -> (SimOdrive, MemBus) {
    let hub = MemHub::new();
    let sim = SimOdrive::spawn(
        hub.endpoint(),
        [1, 2, 3],
        shared_plant::<3>(0.02, 0.05),
        SimOdriveConfig {
            heartbeat_period: Duration::from_millis(5),
            ..SimOdriveConfig::default()
        },
    );
    (sim, hub.endpoint())
}

/// The axis state of node 1 in the newest heartbeat within 'window'.
fn last_state(bus: &mut MemBus, window: Duration) -> Option<(u32, u8)> {
    let end = std::time::Instant::now() + window;
    let mut last = None;
    while std::time::Instant::now() < end {
        if let Ok(Some(f)) = bus.recv(Duration::from_millis(2)) {
            if let Some((1, error, state)) = decode_heartbeat(&f) {
                last = Some((error, state));
            }
        }
    }
    last
}

fn search(
    sim: &SimOdrive,
    bus: &mut MemBus,
    then: impl FnOnce(&SimOdrive) + Send,
) -> (Result<(), Failure>, HomedMask) {
    let codec = ODrive::new([1, 2, 3]).expect("nodes");
    let homed = HomedMask::new();
    let result = std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_millis(60));
            then(sim);
        });
        run_index_search(&codec, bus, 0, &homed, Duration::from_millis(400))
    });
    (result, homed)
}

#[test]
fn a_finished_search_marks_the_joint_homed() {
    let (sim, mut bus) = drive();
    let (result, homed) = search(&sim, &mut bus, |s| s.finish_index_search(0));
    assert_eq!(result, Ok(()));
    assert!(homed.is_homed(0) && !homed.is_homed(1));
    assert_eq!(
        last_state(&mut bus, Duration::from_millis(60)),
        Some((0, AxisState::Idle as u8))
    );
}

#[test]
fn a_search_that_never_finishes_times_out_and_leaves_the_axis_idle() {
    let (sim, mut bus) = drive();
    let (result, homed) = search(&sim, &mut bus, |_| {});
    assert_eq!(result, Err(Failure::Timeout));
    assert!(!homed.is_homed(0));
    assert_eq!(
        last_state(&mut bus, Duration::from_millis(60)),
        Some((0, AxisState::Idle as u8)),
        "a timed-out search must not keep turning the motor"
    );
}

#[test]
fn an_axis_error_during_the_search_fails_it_and_leaves_the_axis_idle() {
    let (sim, mut bus) = drive();
    let (result, homed) = search(&sim, &mut bus, |s| s.inject_axis_error(0, 0x40));
    assert_eq!(result, Err(Failure::AxisError(0x40)));
    assert!(!homed.is_homed(0));
    assert_eq!(
        last_state(&mut bus, Duration::from_millis(60)),
        Some((0x40, AxisState::Idle as u8))
    );
}

#[test]
fn position_moves_and_arming_are_refused_until_the_joint_is_homed() {
    let homed = HomedMask::new();
    let codec = ODrive::new([1, 2, 3])
        .expect("nodes")
        .requiring_index(0b001, homed);
    let idle = codec.set_axis_state(0, AxisState::Idle);
    let position = JointCommand::setpoint(ControlMode::Position, 1.0);
    assert!(
        codec.arm(0, ControlMode::Position).is_empty(),
        "no closed-loop request before homing"
    );
    assert_eq!(
        codec.encode_command(0, &position),
        idle,
        "an unhomed position move becomes an idle request"
    );
    assert!(
        !codec.arm(1, ControlMode::Position).is_empty(),
        "joints without home=index are not gated"
    );
    assert_ne!(
        codec.encode_command(1, &position),
        codec.set_axis_state(1, AxisState::Idle)
    );
    homed.mark(0);
    assert!(!codec.arm(0, ControlMode::Position).is_empty());
    assert_ne!(codec.encode_command(0, &position), idle);
}

#[test]
fn a_layout_selects_the_gated_joints_and_must_describe_exactly_the_run_nodes() {
    use quantum_control_core::can::layout::Layout;
    use quantum_control_core::can::odrive_index::{home_by_index, index_plan};

    let text = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 odrive id=1 mode=torque bus=0 hz=500 home=index home_timeout=3\njoint 1 odrive id=2 mode=torque bus=0 hz=500\njoint 2 odrive id=3 mode=torque bus=0 hz=500\n";
    let layout = Layout::parse(text).expect("layout");
    assert_eq!(
        index_plan(&layout, [1, 2, 3]),
        Ok((0b001, Duration::from_secs(3)))
    );
    assert!(
        index_plan(&layout, [1, 2, 4]).is_err(),
        "other nodes than the layout's are refused"
    );

    // The gated codec the run gets back moves in position only after its search finished; a failed search returns the joint and the reason.
    let position = JointCommand::setpoint(ControlMode::Position, 1.0);
    let (sim, mut bus) = drive();
    std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_millis(60));
            sim.finish_index_search(0);
        });
        let codec = home_by_index(
            ODrive::new([1, 2, 3]).expect("nodes"),
            0b001,
            &mut bus,
            Duration::from_millis(400),
        )
        .expect("search");
        assert_ne!(
            codec.encode_command(0, &position),
            codec.set_axis_state(0, AxisState::Idle)
        );
    });
    let (_quiet, mut bus) = drive();
    let failed = home_by_index(
        ODrive::new([1, 2, 3]).expect("nodes"),
        0b001,
        &mut bus,
        Duration::from_millis(150),
    );
    assert_eq!(failed.err(), Some((0, Failure::Timeout)));
}

/// A drive that keeps reporting 'error' in its heartbeat until 'clears_after' has passed since it heard the clear (never, for None).
fn latched_drive(
    mut bus: quantum_control_core::can::mem::MemBus,
    clears_after: Option<std::time::Duration>,
) -> std::thread::JoinHandle<()> {
    use quantum_control_core::can::odrive::{encode_heartbeat, AxisState, ESTOP_REQUESTED};
    use quantum_control_core::can::FrameBus;
    use std::time::{Duration, Instant};
    let clear = quantum_control_core::can::ODrive::<1>::new([1])
        .unwrap()
        .clear_errors(0);
    std::thread::spawn(move || {
        let (mut heard, end) = (None::<Instant>, Instant::now() + Duration::from_millis(800));
        while Instant::now() < end {
            if let Ok(Some(f)) = bus.recv(Duration::from_millis(10)) {
                if f.id == clear.id && heard.is_none() {
                    heard = Some(Instant::now());
                }
            }
            let cleared = heard
                .zip(clears_after)
                .is_some_and(|(t, d)| t.elapsed() >= d);
            let error = if cleared { 0 } else { ESTOP_REQUESTED };
            let _ = bus.send(&encode_heartbeat(1, error, AxisState::Idle));
        }
    })
}

#[test]
fn the_index_search_waits_until_the_drive_confirms_its_latched_estop_is_cleared() {
    use quantum_control_core::can::odrive_index::clear_errors_confirmed;
    use quantum_control_core::can::{mem::MemHub, ODrive};
    use std::time::{Duration, Instant};
    let hub = MemHub::new();
    let codec = ODrive::<1>::new([1]).unwrap();
    // Slower than the fixed 30 ms pause the stage used to take.
    let drive = latched_drive(hub.endpoint(), Some(Duration::from_millis(120)));
    let t = Instant::now();
    clear_errors_confirmed(&codec, &mut hub.endpoint(), Duration::from_millis(500))
        .expect("cleared");
    assert!(
        t.elapsed() >= Duration::from_millis(120),
        "{:?}",
        t.elapsed()
    );
    drive.join().unwrap();

    let drive = latched_drive(hub.endpoint(), None);
    let e = clear_errors_confirmed(&codec, &mut hub.endpoint(), Duration::from_millis(300))
        .expect_err("a drive that never clears");
    assert!(e.contains("0x2000000"), "{e}");
    drive.join().unwrap();
}
