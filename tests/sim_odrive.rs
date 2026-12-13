//! Tests the simulated ODrive node on its own (state machine, rates, drops, errors), then the full loop through the real codec against it, so the drive model and the loop's drive handling are both pinned.

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::odrive::{ODrive, ESTOP_REQUESTED};
use quantum_control_core::can::scenarios::step_comparison;
use quantum_control_core::can::scenarios::RigConfig;
use quantum_control_core::can::sim_odrive::{SimOdrive, SimOdriveConfig};
use quantum_control_core::can::simrun::SimRig;
use quantum_control_core::can::simtime::Injection;
use quantum_control_core::can::{ControlMode, FrameBus, JointCodec, JointCommand};
use quantum_control_core::clock::Clock;
use quantum_control_core::run_loop_with;
use quantum_control_core::safety::EstopReason;
use quantum_control_core::sim::{shared_plant, SimMotor};
use quantum_control_core::StopFlag;

const NODE: u8 = 5;

struct Bench {
    node: SimOdrive,
    host: MemBus,
    codec: ODrive<1>,
    plant: Arc<Mutex<SimMotor<1>>>,
}

fn bench(cfg: SimOdriveConfig) -> Bench {
    let hub = MemHub::new();
    let (drive_bus, host) = (hub.endpoint(), hub.endpoint());
    let plant = shared_plant::<1>(0.02, 0.05);
    let node = SimOdrive::spawn(drive_bus, [NODE], plant.clone(), cfg);
    Bench {
        node,
        host,
        codec: ODrive::new([NODE]).unwrap(),
        plant,
    }
}

impl Bench {
    fn send(&mut self, frame: &quantum_control_core::can::Frame) {
        self.host.send(frame).unwrap();
    }

    fn torque(&mut self, nm: f64) {
        let frame = self.codec.encode_command(0, &JointCommand::torque(nm));
        self.send(&frame);
    }

    /// (error word, axis state) of the newest heartbeat seen within `window`.
    fn heartbeat(&mut self, window: Duration) -> Option<(u32, u8)> {
        let end = Instant::now() + window;
        let mut last = None;
        while let Ok(Some(f)) = self
            .host
            .recv(end.saturating_duration_since(Instant::now()))
        {
            if f.id == (u32::from(NODE) << 5) | 0x01 {
                last = Some((
                    u32::from_le_bytes([f.data[0], f.data[1], f.data[2], f.data[3]]),
                    f.data[4],
                ));
            }
        }
        last
    }
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn it_powers_up_idle_and_ignores_torque_until_armed() {
    let mut b = bench(SimOdriveConfig::default());
    b.torque(2.0);
    assert_eq!(
        b.heartbeat(Duration::from_millis(250)),
        Some((0, 1)),
        "idle, no error"
    );
    assert_eq!(b.node.stats().torque_commands_applied, 0);
    for frame in b.codec.arm_frames(0, ControlMode::Torque) {
        b.send(&frame);
    }
    b.torque(2.0);
    assert_eq!(
        b.heartbeat(Duration::from_millis(250)),
        Some((0, 8)),
        "closed loop"
    );
    assert!(b.node.stats().torque_commands_applied >= 1);
    assert!(
        b.plant.lock().unwrap().position()[0] > 0.0,
        "the plant turned under torque"
    );
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn an_injected_axis_error_idles_the_axis_and_shows_in_the_next_heartbeat_until_cleared() {
    let mut b = bench(SimOdriveConfig::default());
    for frame in b.codec.arm_frames(0, ControlMode::Torque) {
        b.send(&frame);
    }
    b.node.inject_axis_error(0, 0x40);
    assert_eq!(b.heartbeat(Duration::from_millis(250)), Some((0x40, 1)));
    b.torque(2.0);
    let rearm = b.codec.arm_frames(0, ControlMode::Torque);
    b.send(&rearm[1]);
    assert_eq!(
        b.heartbeat(Duration::from_millis(250)),
        Some((0x40, 1)),
        "closed loop is refused while the error stands"
    );
    assert_eq!(b.node.stats().torque_commands_applied, 0);
    let clear = b.codec.clear_errors(0);
    b.send(&clear);
    b.send(&rearm[1]);
    assert_eq!(
        b.heartbeat(Duration::from_millis(250)),
        Some((0, 8)),
        "recovered"
    );
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn an_estop_frame_latches_the_error_and_stops_the_plant_until_errors_are_cleared() {
    let mut b = bench(SimOdriveConfig::default());
    for frame in b.codec.arm_frames(0, ControlMode::Torque) {
        b.send(&frame);
    }
    b.torque(2.0);
    thread::sleep(Duration::from_millis(50));
    let estop = b.codec.encode_estop(0);
    b.send(&estop);
    assert_eq!(
        b.heartbeat(Duration::from_millis(250)),
        Some((ESTOP_REQUESTED, 1))
    );
    assert!(b.node.estop_received_at().is_some());
    let travelled = |b: &Bench| {
        let from = b.plant.lock().unwrap().position()[0];
        thread::sleep(Duration::from_millis(100));
        b.plant.lock().unwrap().position()[0] - from
    };
    let (first, second) = (travelled(&b), travelled(&b));
    assert!(
        second < first,
        "coasting slows down; torque would speed it up ({first} then {second})"
    );
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn estimates_and_heartbeats_arrive_at_their_rates_and_drops_are_counted() {
    let cfg = SimOdriveConfig {
        drop_probability: 0.3,
        ..Default::default()
    };
    let b = bench(cfg);
    thread::sleep(Duration::from_secs(1));
    let s = b.node.stats();
    // Nominal 100 estimates and 10 heartbeats per second; 30 % of them are lost on the bus.
    assert!(
        (90..=150).contains(&(s.estimates_sent + s.heartbeats_sent + s.frames_dropped)),
        "{s:?}"
    );
    assert!(s.frames_dropped >= 15, "{s:?}");
    assert!(s.estimates_sent > 40, "{s:?}");
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn the_loop_over_the_odrive_codec_steps_like_the_direct_sim_path() {
    let c = step_comparison(1.0, 1.5);
    let (d, o) = (c.direct, c.over_can);
    let (rd, ro) = (d.rise_time_s.unwrap(), o.rise_time_s.unwrap());
    assert!((rd - ro).abs() < 0.04, "rise {rd} vs {ro}");
    assert!(
        (d.overshoot_pct - o.overshoot_pct).abs() < 3.0,
        "{d:?} vs {o:?}"
    );
    assert!(
        (d.settling_time_s - o.settling_time_s).abs() < 0.08,
        "{d:?} vs {o:?}"
    );
    assert!((d.final_value - 1.0).abs() < 0.01 && (o.final_value - 1.0).abs() < 0.01);
    assert!(c.node.torque_commands_applied > 400, "{:?}", c.node);
}

#[test]
fn a_soak_with_jitter_and_lost_frames_never_estops_on_simulated_time() {
    use quantum_control_core::can::scenarios::RigConfig;
    use quantum_control_core::can::simrun::SimRig;
    use quantum_control_core::{run_loop_with, StopFlag};

    // 40 s of simulated time on the virtual clock: the drives, the bus and the loop advance only when the loop waits, so host load cannot change the result.
    let node = SimOdriveConfig {
        jitter: Duration::from_millis(2),
        drop_probability: 0.01,
        ..Default::default()
    };
    let mut rig = SimRig::<1>::build(
        RigConfig {
            node,
            ..Default::default()
        },
        1,
    )
    .expect("rig");
    let before = rig.world.traffic()[0].0;
    let cfg = rig.loop_config(40.0);
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    let mut setpoint = |t: Duration| [(std::f64::consts::TAU * 0.5 * t.as_secs_f64()).sin()];
    let (report, ..) = run_loop_with(
        &rig.world,
        &cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut setpoint,
        &StopFlag::new(),
    );
    let frames = rig.world.traffic()[0].0 - before;
    assert_eq!(report.estop_reason, None, "{report:?}");
    assert!(report.summary.cycles >= 19_000, "{}", report.summary.cycles);
    // Every cycle commands, and the drive reports estimates and heartbeats; 1 % of its frames are lost.
    assert!(
        frames < 19_000 + 40 * (1_000 / 10 + 10) + 2_000,
        "{frames} frames: none look lost"
    );
}

/// Runs one axis holding 1 rad on simulated time, injects WHAT 530 ms in, and reports the e-stop and how long the Estop frame took to reach the drive.
fn estop_after(what: Injection) -> (Option<EstopReason>, Option<Duration>) {
    let mut rig = SimRig::<1>::build(RigConfig::default(), 1).expect("fits");
    let injected_at = rig.world.now() + Duration::from_millis(530);
    rig.world.schedule(injected_at, 0, what);
    let cfg = rig.loop_config(3.0);
    let (mut controller, mut guard) = (rig.controller(), rig.watchdog());
    let (report, ..) = run_loop_with(
        &rig.world,
        &cfg,
        &mut rig.sensor,
        &mut rig.motor,
        &mut controller,
        &mut guard,
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    rig.world
        .run_until(rig.world.now() + Duration::from_millis(20));
    let latency = rig.world.estop_times()[0].map(|at| at.saturating_duration_since(injected_at));
    (report.estop_reason, latency)
}

#[test]
fn lost_heartbeats_estop_within_the_health_timeout_even_while_estimates_flow() {
    let (reason, latency) = estop_after(Injection::MuteHeartbeats);
    assert_eq!(
        reason,
        Some(EstopReason::SensorError),
        "not StaleSensor: estimates never stopped"
    );
    let latency = latency.expect("the Estop frame reached the drive");
    // The timeout is 350 ms counted from the last heartbeat, which was 0 to 100 ms before the injection.
    assert!(
        (Duration::from_millis(240)..=Duration::from_millis(420)).contains(&latency),
        "{latency:?}"
    );
}

#[test]
fn an_axis_error_estops_within_one_heartbeat_period() {
    let (reason, latency) = estop_after(Injection::AxisError(ESTOP_REQUESTED));
    assert_eq!(reason, Some(EstopReason::SensorError));
    let latency = latency.expect("the Estop frame reached the drive");
    assert!(latency <= Duration::from_millis(160), "{latency:?}");
}
