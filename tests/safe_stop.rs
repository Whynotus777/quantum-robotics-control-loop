//! The coordinated safe stop on the stepped bus: each of the five triggers (comm loss, quick stop, jam, emergency, hard stop) brings the other joints to rest within their own deceleration limits and holds, with a supervisor event in the log, including a rig that mixes a CiA 402 and an ODrive axis.

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use quantum_control_core::can::cia402::{can_frame, configure, Cia402, Guard, Units};
use quantum_control_core::can::driver::{FaultPolicy, JointFaults};
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{
    CanMotor, CanSensor, ControlMode, DriveMsg, DriveSide, Frame, FrameBus, JointCodec,
    JointFeedback, ODrive, Observation,
};
use quantum_control_core::clock::Clock;
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{
    tap_silent, ObservedMotor, ObservedSensor, Shared, Tapped, Watch,
};
use quantum_control_core::supervisor::Limits;
use quantum_control_core::traits::{IoError, MotorOutput, Sample, SensorInput};

const MS: Duration = Duration::from_millis(1);
const UNITS: Units = Units::new(5.0);
const GUARD: Guard = Guard { consumer_ms: 50 };
/// Joint 1's limit differs from joint 0's, so the test shows each joint keeps to its own.
const DECEL: [f64; 2] = [5.0, 3.0];
const FREE: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl Write for Buffer {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0.lock().unwrap().extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// A CiA 402 drive pair whose joint 0 can be silenced: its feedback then goes out under an id nobody listens to.
struct Mute {
    inner: SimCia402<2>,
    muted: Arc<AtomicBool>,
}

impl Mute {
    fn gag(&self, joint: usize, mut f: Frame) -> Frame {
        if joint == 0 && self.muted.load(Relaxed) {
            f.id = 0x7F0;
        }
        f
    }
}

impl DriveSide for Mute {
    fn decode_host(&self, f: &Frame) -> Option<DriveMsg> {
        self.inner.decode_host(f)
    }
    fn encode_feedback(&self, joint: usize, fb: &JointFeedback) -> Frame {
        self.gag(joint, self.inner.encode_feedback(joint, fb))
    }
    fn respond(&self, f: &Frame) -> Option<Frame> {
        self.inner.respond(f)
    }
    fn encode_aux(&self, joint: usize, fb: &JointFeedback) -> Option<Frame> {
        self.inner.encode_aux(joint, fb).map(|f| self.gag(joint, f))
    }
    fn feedback_due(&self) -> bool {
        self.inner.feedback_due()
    }
    fn on_tick(&self, now: std::time::Instant) -> (Vec<Frame>, Vec<DriveMsg>) {
        self.inner.on_tick(now)
    }
}

/// What one run leaves behind: the log lines and every joint's measured velocity per cycle.
struct Outcome {
    lines: Vec<serde_json::Value>,
    velocity: Vec<[f64; 2]>,
}

impl Outcome {
    fn find(&self, event: &str, phase: Option<&str>) -> Vec<&serde_json::Value> {
        self.lines
            .iter()
            .filter(|l| l["event"] == event && phase.is_none_or(|p| l["phase"] == p))
            .collect()
    }

    /// Checks the engaged and stopped supervisor records name 'trigger' on joint 0, and returns the engage cycle.
    fn engaged_by(&self, trigger: &str) -> usize {
        let engaged = self.find("supervisor", Some("engaged"));
        let stopped = self.find("supervisor", Some("stopped"));
        assert_eq!((engaged.len(), stopped.len()), (1, 1), "supervisor records");
        for l in engaged.iter().chain(&stopped) {
            assert_eq!(
                (l["trigger"].as_str(), l["joint"].as_u64()),
                (Some(trigger), Some(0))
            );
        }
        assert!(stopped[0]["cycle"].as_u64() >= engaged[0]["cycle"].as_u64());
        engaged[0]["cycle"].as_u64().unwrap() as usize
    }

    /// Joint 'j' came to rest within its limit's ramp time plus drive lag, never decelerated faster than its limit, and held.
    fn assert_stops(&self, j: usize, engage: usize, from: f64) {
        let v: Vec<f64> = self.velocity.iter().map(|s| s[j]).collect();
        let rest = (engage..v.len())
            .find(|&k| v[k].abs() < 0.02)
            .expect("comes to rest");
        let budget = (from / DECEL[j] * 1000.0) as usize + 100;
        assert!(
            rest - engage <= budget,
            "joint {j} took {} ms, budget {budget}",
            rest - engage
        );
        let worst = (engage + 5..v.len())
            .map(|k| (v[k - 5] - v[k]).abs() / 0.005)
            .fold(0.0, f64::max);
        assert!(
            worst <= DECEL[j] * 1.02,
            "joint {j} decelerated at {worst:.2} against {}",
            DECEL[j]
        );
        assert!(v[rest..].iter().all(|x| x.abs() < 0.05), "joint {j} held");
    }
}

type Take = fn(&mut CanSensor<StepBus<2>, Cia402<2>, 2>, &mut [Observation; 64]) -> Tapped;

struct Rig {
    world: StepWorld<2>,
    sim: SimCia402<2>,
    muted: Arc<AtomicBool>,
    tx: StepBus<2>,
    sensor: ObservedSensor<CanSensor<StepBus<2>, Cia402<2>, 2>, Take, 2>,
    motor: ObservedMotor<CanMotor<StepBus<2>, Cia402<2>, 2>, 2>,
    buffer: Buffer,
    logger: std::thread::JoinHandle<quantum_control_core::events::LogSummary>,
    velocity: Vec<[f64; 2]>,
    modes: [ControlMode; 2],
}

/// Two CiA 402 velocity joints with the safe stop armed; 'tune' shapes the simulated drive (a jam, hard stops) and 'stops' are the limits the log knows.
fn rig(tune: impl FnOnce(SimDrive<2>) -> SimDrive<2>, stops: [(f64, f64); 2]) -> Rig {
    rig_modes(tune, stops, [ControlMode::Velocity; 2])
}

fn rig_modes(
    tune: impl FnOnce(SimDrive<2>) -> SimDrive<2>,
    stops: [(f64, f64); 2],
    modes: [ControlMode; 2],
) -> Rig {
    let sim = SimCia402::new([1, 2], [UNITS; 2]);
    let muted = Arc::new(AtomicBool::new(false));
    let drive = tune(SimDrive::new(Box::new(Mute {
        inner: sim.clone(),
        muted: muted.clone(),
    })));
    let world = StepWorld::<2>::with_drive(drive);
    let codec = Cia402::new([1, 2], [UNITS; 2], GUARD, 1000.0).unwrap();
    let mut setup = world.endpoint(true);
    for node in [1, 2] {
        configure(
            &mut setup,
            node,
            modes[if node == 1 { 0 } else { 1 }],
            &UNITS,
            GUARD,
            20 * MS,
        )
        .unwrap();
    }
    for (joint, mode) in modes.iter().enumerate() {
        for f in codec.arm(joint, *mode) {
            setup.send(&f).unwrap();
        }
    }
    drop(setup);
    let faults = JointFaults::default();
    let inner = CanSensor::new(world.endpoint(true), codec.clone(), MS)
        .with_fault_policy(FaultPolicy::AxisGroups([0, 1]), faults.clone())
        .with_feedback_timeout(30 * MS)
        .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::with_stops(
        sink,
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
        stops,
    );
    let take: Take = |s, out| tap_silent(s, out, 15 * MS);
    let limits = Limits {
        decel_rad_s2: DECEL,
        modes,
        inertia_kg_m2: [0.02; 2],
        period_s: 1e-3,
    };
    let motor = CanMotor::new(world.endpoint(false), codec)
        .with_modes(modes)
        .with_faults(faults);
    Rig {
        tx: world.endpoint(false),
        sensor: ObservedSensor::new(inner, shared.clone(), take),
        motor: ObservedMotor::new(motor, shared)
            .with_safe_stop(limits)
            .unwrap(),
        world,
        sim,
        muted,
        buffer,
        logger,
        velocity: Vec::new(),
        modes,
    }
}

impl Rig {
    fn run(&mut self, cycles: usize, mut at: impl FnMut(&mut Self, usize)) {
        for k in 0..cycles {
            at(self, k);
            // A position-mode joint follows a setpoint moving at 1 rad/s; the others get 1 rad/s or 1 N m.
            let position_target = 1.0 + k as f64 * 1e-3;
            let command = std::array::from_fn(|j| {
                if self.modes[j] == ControlMode::Position {
                    position_target
                } else {
                    1.0
                }
            });
            let _ = self.motor.write(&command);
            self.world
                .sleep_until(self.world.now() + MS, Duration::ZERO);
            if let Ok(s) = self.sensor.read() {
                self.velocity.push(s.velocities);
            } else if let Some(&last) = self.velocity.last() {
                self.velocity.push(last);
            }
        }
    }

    fn finish(self) -> Outcome {
        drop((self.sensor, self.motor));
        self.logger.join().unwrap();
        let text = String::from_utf8(self.buffer.0.lock().unwrap().clone()).unwrap();
        Outcome {
            lines: text
                .lines()
                .map(|l| serde_json::from_str(l).unwrap())
                .collect(),
            velocity: self.velocity,
        }
    }
}

fn run_with_fault(inject: impl Fn(&mut Rig) + Copy) -> Outcome {
    let mut r = rig(|d| d, [FREE; 2]);
    r.run(1500, |r, k| {
        if k == 400 {
            inject(r);
        }
    });
    r.finish()
}

#[test]
fn an_emergency_frame_stops_the_other_joint_within_its_decel_limit() {
    let o = run_with_fault(|r| r.sim.inject_fault(0));
    let engage = o.engaged_by("emergency");
    assert!(engage <= 404, "engaged at {engage}, fault at 400");
    o.assert_stops(1, engage, 1.0);
}

#[test]
fn a_quick_stop_stops_the_other_joint_within_its_decel_limit() {
    // Controlword 0x0002 asks drive 1 for a quick stop, as a safety PLC or another master would.
    let o = run_with_fault(|r| {
        r.tx.send(&can_frame(0x201, 8, [2, 0, 0, 0, 0, 0, 0, 0]))
            .unwrap()
    });
    let engage = o.engaged_by("quick_stop");
    assert!(engage <= 405, "engaged at {engage}, request at 400");
    o.assert_stops(1, engage, 1.0);
}

#[test]
fn comm_loss_on_one_joint_stops_the_other_within_its_decel_limit() {
    let o = run_with_fault(|r| r.muted.store(true, Relaxed));
    let engage = o.engaged_by("comm_loss");
    assert!(
        (401..=440).contains(&engage),
        "engaged at {engage}, silence from 400"
    );
    o.assert_stops(1, engage, 1.0);
}

#[test]
fn a_jam_stops_the_other_joint_within_its_decel_limit() {
    let mut r = rig(|d| d.with_mid_jam(0, 0.3, 0.0), [FREE; 2]);
    r.run(1500, |_, _| {});
    let o = r.finish();
    let engage = o.engaged_by("jam");
    assert!(engage < 700, "engaged at {engage}");
    o.assert_stops(1, engage, 1.0);
}

#[test]
fn a_hard_stop_stops_the_other_joint_within_its_decel_limit() {
    let mut r = rig(|d| d.with_hard_stops(0, -1.0, 0.3), [(-1.0, 0.3), FREE]);
    r.run(1500, |_, _| {});
    let o = r.finish();
    let engage = o.engaged_by("hard_stop");
    assert!(engage < 700, "engaged at {engage}");
    o.assert_stops(1, engage, 1.0);
}

/// A CiA 402 axis (joint 0) and an ODrive axis (joint 1), each on its own simulated bus, read and written as one two-joint rig.
struct DuoSensor {
    a: StepWorld<1>,
    b: StepWorld<1>,
    sa: CanSensor<StepBus<1>, Cia402<1>, 1>,
    sb: CanSensor<StepBus<1>, ODrive<1>, 1>,
    last_a: Option<Sample<1>>,
}

impl DuoSensor {
    fn advance(&self) {
        self.a.sleep_until(self.a.now() + MS, Duration::ZERO);
        self.b.sleep_until(self.b.now() + MS, Duration::ZERO);
    }
}

impl SensorInput<2> for DuoSensor {
    fn read(&mut self) -> Result<Sample<2>, IoError> {
        // A faulted CiA 402 axis stops reporting: its last sample stands.
        if let Ok(s) = self.sa.read() {
            self.last_a = Some(s);
        }
        let b = self.sb.read()?;
        let a = self.last_a.ok_or(IoError {
            kind: "no feedback yet",
        })?;
        Ok(Sample {
            values: [a.values[0], b.values[0]],
            velocities: [a.velocities[0], b.velocities[0]],
            captured_at: b.captured_at,
            sequence: a.sequence + b.sequence,
            torques: [a.torques[0], b.torques[0]],
        })
    }
}

struct DuoMotor {
    a: CanMotor<StepBus<1>, Cia402<1>, 1>,
    b: CanMotor<StepBus<1>, ODrive<1>, 1>,
}

impl MotorOutput<2> for DuoMotor {
    fn write(&mut self, c: &[f64; 2]) -> Result<(), IoError> {
        self.a.write(&[c[0]])?;
        self.b.write(&[c[1]])
    }
    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.a.emergency_stop()?;
        self.b.emergency_stop()
    }
}

fn tap_duo(d: &mut DuoSensor, out: &mut [Observation; 64]) -> Tapped {
    Tapped {
        observed: d.sa.take_observed(out),
        faults: d.sa.fault_mask() | (d.sb.fault_mask() << 1),
        silent: d.sa.silent_mask(15 * MS),
    }
}

#[test]
fn mixed_vendors_stop_together_when_the_cia402_axis_raises_an_emergency() {
    let sim = SimCia402::new([1], [UNITS]);
    let a = StepWorld::<1>::new(Box::new(sim.clone()));
    let b = StepWorld::<1>::new(Box::new(ODrive::<1>::new([1]).unwrap()));
    let cia = Cia402::new([1], [UNITS], GUARD, 1000.0).unwrap();
    let odrive = ODrive::<1>::new([1]).unwrap();
    let mut setup = a.endpoint(true);
    configure(&mut setup, 1, ControlMode::Velocity, &UNITS, GUARD, 20 * MS).unwrap();
    for f in cia.arm(0, ControlMode::Velocity) {
        setup.send(&f).unwrap();
    }
    let mut setup_b = b.endpoint(true);
    for f in odrive.arm(0, ControlMode::Velocity) {
        setup_b.send(&f).unwrap();
    }
    drop((setup, setup_b));
    let faults = JointFaults::default();
    let sa = CanSensor::new(a.endpoint(true), cia.clone(), MS)
        .with_fault_policy(FaultPolicy::AxisGroups([0]), faults.clone())
        .observe();
    let sb = CanSensor::new(b.endpoint(true), odrive, MS);
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<2>::new(sink, Watch::default());
    let mut sensor = ObservedSensor::new(
        DuoSensor {
            a: a.clone(),
            b: b.clone(),
            sa,
            sb,
            last_a: None,
        },
        shared.clone(),
        tap_duo,
    );
    let limits = Limits {
        decel_rad_s2: [5.0, 4.0],
        modes: [ControlMode::Velocity; 2],
        inertia_kg_m2: [0.02; 2],
        period_s: 1e-3,
    };
    let motors = DuoMotor {
        a: CanMotor::new(a.endpoint(false), cia)
            .with_modes([ControlMode::Velocity])
            .with_faults(faults),
        b: CanMotor::new(b.endpoint(false), odrive).with_modes([ControlMode::Velocity]),
    };
    let mut motor = ObservedMotor::new(motors, shared)
        .with_safe_stop(limits)
        .unwrap();
    let mut velocity = Vec::new();
    for k in 0..1500 {
        if k == 400 {
            sim.inject_fault(0);
        }
        let _ = motor.write(&[1.0, 1.0]);
        sensor.inner().advance();
        if let Ok(s) = sensor.read() {
            velocity.push(s.velocities);
        }
    }
    drop((sensor, motor));
    logger.join().unwrap();
    let text = String::from_utf8(buffer.0.lock().unwrap().clone()).unwrap();
    let lines: Vec<serde_json::Value> = text
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    let engaged = lines
        .iter()
        .find(|l| l["event"] == "supervisor" && l["phase"] == "engaged")
        .expect("engaged");
    assert_eq!(engaged["trigger"], "emergency");
    let engage = engaged["cycle"].as_u64().unwrap() as usize;
    assert!(
        velocity[engage - 1][1] > 0.5,
        "the ODrive axis was running: {}",
        velocity[engage - 1][1]
    );
    let v: Vec<f64> = velocity.iter().map(|s| s[1]).collect();
    let rest = (engage..v.len())
        .find(|&k| v[k].abs() < 0.02)
        .expect("the ODrive axis comes to rest");
    assert!(
        rest - engage <= (1.0 / 4.0 * 1000.0) as usize + 100,
        "took {} ms",
        rest - engage
    );
    let worst = (engage + 5..v.len())
        .map(|k| (v[k - 5] - v[k]).abs() / 0.005)
        .fold(0.0, f64::max);
    assert!(worst <= 4.0 * 1.02, "decelerated at {worst:.2} against 4.0");
    assert!(v[rest..].iter().all(|x| x.abs() < 0.05));
    assert!(lines
        .iter()
        .any(|l| l["event"] == "supervisor" && l["phase"] == "stopped"));
}

#[test]
fn the_ramp_lands_position_joints_on_their_stopping_point_and_caps_torque_joints() {
    use quantum_control_core::supervisor::Ramp;
    let limits = Limits {
        decel_rad_s2: [4.0, 4.0],
        modes: [ControlMode::Position, ControlMode::Torque],
        inertia_kg_m2: [0.02; 2],
        period_s: 1e-3,
    };
    // Both joints turn at 2 rad/s from 1 rad: stopping takes 0.5 s and 0.5 rad.
    let mut ramp = Ramp::start(&limits, &[0.0; 2], &[2.0, 2.0], &[1.0, 1.0]);
    let (first, _) = ramp.step(&limits, &[2.0, 2.0], true, 1.0, 0);
    // Torque mode starts from the last command and moves toward the torque that decelerates at the limit; braking never exceeds J times the limit.
    assert!(
        first[1].abs() < 0.02 * 4.0,
        "torque starts from the last command: {}",
        first[1]
    );
    let mut ramp_brake = Ramp::start(&limits, &[0.0, -1.0], &[2.0, 2.0], &[1.0, 1.0]);
    let mut peak: f64 = 0.0;
    for k in 0..600 {
        // Measured speed falls at twice the limit, so the controller asks for full braking.
        let v = (2.0 - 0.008 * k as f64).max(0.0);
        let (o, _) = ramp_brake.step(&limits, &[0.0, v], true, 1.0, 0);
        peak = peak.max(o[1].abs());
        assert!(
            o[1] >= -0.02 * 4.0 - 1e-12,
            "braking capped at J times the limit: {}",
            o[1]
        );
    }
    assert!(peak > 0.0);
    let mut out = first;
    let mut at_rest = false;
    for _ in 0..600 {
        (out, at_rest) = ramp.step(&limits, &[0.0, 0.0], true, 1.0, 0);
    }
    assert!(at_rest);
    assert!(
        (out[0] - 2.0 * 2.0 / (2.0 * 4.0 * 0.85)).abs() < 0.01,
        "position joint holds at its stopping point from the last commanded position: {}",
        out[0]
    );
}

/// Runs joint 1 in 'mode' at a steady motion, trips joint 0 with an emergency at cycle 400, and returns the outcome.
fn mode_run(mode: ControlMode) -> Outcome {
    let mut r = rig_modes(|d| d, [FREE; 2], [ControlMode::Velocity, mode]);
    r.run(6000, |r, k| {
        if k == 400 {
            r.sim.inject_fault(0);
        }
    });
    r.finish()
}

fn check_mode(mode: ControlMode) {
    let o = mode_run(mode);
    let engage = o.engaged_by("emergency");
    let from = o.velocity[engage - 1][1].abs();
    assert!(
        from > 0.3,
        "{mode:?}: joint 1 was moving before the stop: {from}"
    );
    o.assert_stops(1, engage, from);
}

#[test]
fn a_position_mode_joint_stops_within_its_decel_limit() {
    check_mode(ControlMode::Position);
}

#[test]
fn a_torque_mode_joint_stops_within_its_decel_limit() {
    check_mode(ControlMode::Torque);
}

/// A report every 'n' periods.
fn every_n(n: usize) -> Vec<bool> {
    (0..1500).map(|k| k % n == 0).collect()
}

/// Brakes a torque joint turning at 0.3 rad/s whose drive reports on the periods 'schedule' marks (the reading held between), and returns the fastest speed it reaches after the stop and the periods until it is at rest. 'blind' reads every held reading as new, as the ramp did before it knew about fresh ones.
fn brake_with_slow_feedback(schedule: &[bool], blind: bool) -> (f64, Option<usize>) {
    use quantum_control_core::supervisor::Ramp;
    let limits = Limits {
        decel_rad_s2: [5.0],
        modes: [ControlMode::Torque],
        inertia_kg_m2: [0.02],
        period_s: 1e-3,
    };
    let (inertia, damping) = (0.02, 0.05);
    let (mut v, mut torque) = (0.3_f64, 0.3 * 0.05);
    let mut reading = v;
    let mut ramp = Ramp::start(&limits, &[torque], &[v], &[0.0]);
    let mut fastest: f64 = 0.0;
    let mut still = 0;
    for (k, &fresh) in schedule.iter().enumerate() {
        if fresh {
            reading = v;
        }
        let (out, at_rest) = ramp.step(&limits, &[reading], fresh || blind, 1.0, 0);
        torque = out[0];
        v += (torque - damping * v) / inertia * 1e-3;
        fastest = fastest.max(v.abs());
        still = if v.abs() < 0.02 { still + 1 } else { 0 };
        if at_rest && still > 20 {
            return (fastest, Some(k));
        }
    }
    (fastest, None)
}

#[test]
fn a_drive_that_reports_every_ten_periods_is_braked_to_rest_never_accelerated() {
    for every in [1, 4, 10, 20, 40, 50] {
        let (fastest, rest) = brake_with_slow_feedback(&every_n(every), false);
        assert!(
            fastest <= 0.3 + 1e-9,
            "every {every}: reached {fastest} rad/s"
        );
        assert!(
            rest.is_some_and(|k| k < 600),
            "every {every}: rest at {rest:?}"
        );
    }
    let (fastest, rest) = brake_with_slow_feedback(&every_n(10), true);
    assert!(
        fastest > 0.3 + 1e-3 || rest.is_none(),
        "reading held values as new ones must show the old fault: {fastest} {rest:?}"
    );
}

#[test]
fn a_drive_whose_reports_arrive_in_lumps_with_irregular_gaps_is_still_braked_to_rest() {
    // Gaps of 1 to 45 periods from a fixed generator: bursts of reports, then long silences.
    for seed in [1_u64, 7, 99, 2024, 31337] {
        let mut state = seed;
        let mut schedule = vec![false; 1500];
        let mut k = 0;
        while k < schedule.len() {
            schedule[k] = true;
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            k += 1 + (state >> 33) as usize % 45;
        }
        let (fastest, rest) = brake_with_slow_feedback(&schedule, false);
        assert!(
            fastest <= 0.3 + 1e-9,
            "seed {seed}: reached {fastest} rad/s"
        );
        assert!(
            rest.is_some_and(|k| k < 1200),
            "seed {seed}: rest at {rest:?}"
        );
    }
}

/// Steps of braking before the stall, enough for the torque to have built up and slowed the joint.
const BRAKING_FOR: usize = 40;

/// Brakes a torque joint turning at 0.3 rad/s through a host stall of 'stall' periods after BRAKING_FOR steps: the drive keeps its last torque meanwhile, 'stale' steps follow on the old reading, then the fresh reading arrives 'stall' periods after the last one ('timed': the ramp is told so, else it is told nothing). Returns the largest torque the ramp commanded as a deceleration, the torque of the first step on the fresh reading, the speed it ends at, and whether the joint, while still turning faster than 0.05 rad/s, sped up at any step from the fresh reading on.
fn command_through_a_stall(
    stall: usize,
    stale: usize,
    timed: bool,
    v0: f64,
    held: f64,
) -> (f64, f64, f64, bool) {
    use quantum_control_core::supervisor::Ramp;
    let limits = Limits {
        decel_rad_s2: [5.0],
        modes: [ControlMode::Torque],
        inertia_kg_m2: [0.02],
        period_s: 1e-3,
    };
    let (inertia, damping) = (0.02, 0.05);
    let (mut v, mut torque) = (v0, held);
    let mut ramp = Ramp::start(&limits, &[torque], &[v], &[0.0]);
    let (mut peak, mut after): (f64, f64) = (0.0, 0.0);
    let mut along = false;
    let mut old = v;
    for k in 0..2500 {
        if k == BRAKING_FOR {
            old = v;
            for _ in 0..stall {
                let next = v + (torque - damping * v) / inertia * 1e-3;
                // A joint the held torque brings to a stop stays there; it does not reverse.
                v = if next * v <= 0.0 { 0.0 } else { next };
            }
        }
        let (reading, fresh) = if (BRAKING_FOR..BRAKING_FOR + stale).contains(&k) {
            (old, false)
        } else {
            (v, true)
        };
        let interval = if fresh && timed && k == BRAKING_FOR + stale {
            stall as f64
        } else {
            1.0
        };
        let (out, _) = ramp.step(&limits, &[reading], fresh, interval, 0);
        torque = out[0];
        peak = peak.max(torque.abs() / inertia);
        if k == BRAKING_FOR + stale {
            after = torque.abs() / inertia;
        }
        let before = v.abs();
        v += (torque - damping * v) / inertia * 1e-3;
        along |= k >= BRAKING_FOR + stale && before > 0.05 && v.abs() > before + 1e-12;
    }
    (peak, after, v.abs(), along)
}

#[test]
fn no_host_stall_makes_the_ramp_command_more_than_the_limit_and_the_joint_still_comes_to_rest() {
    for stall in (30..=500).step_by(10) {
        for stale in [0, 3] {
            for timed in [true, false] {
                let (peak, _, rest, _) = command_through_a_stall(stall, stale, timed, 0.3, 0.015);
                assert!(
                    peak <= 5.0 * 1.001,
                    "stall {stall} ms, {stale} stale, timed {timed}: commanded {peak} rad/s^2"
                );
                assert!(
                    rest < 0.02,
                    "stall {stall} ms, {stale} stale, timed {timed}: ends at {rest} rad/s"
                );
            }
        }
    }
}

#[test]
fn a_reading_that_arrives_after_a_stall_is_rejected_by_its_time_and_releases_a_joint_that_stopped()
{
    // The held torque stops the joint within 60 ms, so after a 100 ms stall there is nothing left to brake.
    for stale in [0, 3] {
        let (_, after, _, _) = command_through_a_stall(100, stale, true, 0.3, 0.015);
        assert_eq!(
            after, 0.0,
            "{stale} stale: the stalled reading must not brake"
        );
    }
}

#[test]
fn a_stop_never_speeds_the_joint_up_once_the_stalled_reading_arrives_whatever_torque_it_started_from(
) {
    for (v0, held) in [
        (0.3, 0.05),
        (0.3, -0.05),
        (-0.3, -0.05),
        (-0.3, 0.05),
        (0.3, 0.015),
        (-0.3, -0.015),
        (0.05, 0.1),
    ] {
        for stall in [1, 30, 100, 200, 500] {
            for stale in [0, 3] {
                let (_, _, _, sped_up) = command_through_a_stall(stall, stale, true, v0, held);
                assert!(
                    !sped_up,
                    "v0 {v0}, start torque {held}, stall {stall}, {stale} stale: the joint sped up"
                );
            }
        }
    }
}

#[test]
fn a_stall_before_the_ramp_has_measured_anything_does_not_let_the_start_torque_push_the_joint_on() {
    use quantum_control_core::supervisor::Ramp;
    let limits = Limits {
        decel_rad_s2: [5.0],
        modes: [ControlMode::Torque],
        inertia_kg_m2: [0.02],
        period_s: 1e-3,
    };
    let (inertia, damping) = (0.02, 0.05);
    // The jog's last command pushes along the motion (0.05 N m against 0.015 of friction), and the host stalls 100 ms at the stop.
    for (v0, start) in [(0.3_f64, 0.05_f64), (-0.3, -0.05)] {
        let (mut v, mut torque) = (v0, start);
        let mut ramp = Ramp::start(&limits, &[torque], &[v], &[0.0]);
        for _ in 0..100 {
            v += (torque - damping * v) / inertia * 1e-3;
        }
        let mut interval = 100.0;
        for k in 0..400 {
            let (out, _) = ramp.step(&limits, &[v], true, interval, 0);
            interval = 1.0;
            torque = out[0];
            let before = v.abs();
            v += (torque - damping * v) / inertia * 1e-3;
            assert!(
                before < 0.05 || v.abs() <= before + 1e-12,
                "v0 {v0}: step {k} sped the joint up from {before} to {} with {torque} N m",
                v.abs()
            );
        }
    }
}

/// A joint held at 0.3 rad/s against 0.25 N m of dry friction (12.5 rad/s^2 if the torque is cut) is braked at the limit through a host stall of 'stall' periods at the 4th step, once the ramp has measured the holding torque: the drive holds the last torque meanwhile. Returns the fastest deceleration over any one step after the stalled reading, while the joint still turns above 0.05 rad/s.
fn worst_decel_after_a_stall_against_friction(stall: usize) -> f64 {
    use quantum_control_core::supervisor::Ramp;
    let limits = Limits {
        decel_rad_s2: [5.0],
        modes: [ControlMode::Torque],
        inertia_kg_m2: [0.02],
        period_s: 1e-3,
    };
    let (inertia, friction) = (0.02, 0.25);
    let step =
        |v: f64, torque: f64| (v + (torque - friction * v.signum()) / inertia * 1e-3).max(0.0);
    let (mut v, mut torque) = (0.3_f64, friction);
    let mut ramp = Ramp::start(&limits, &[torque], &[v], &[0.0]);
    let mut speeds = Vec::new();
    for k in 0..300 {
        let mut interval = 1.0;
        if k == 3 {
            for _ in 0..stall {
                v = step(v, torque);
            }
            interval = stall as f64;
        }
        let (out, _) = ramp.step(&limits, &[v], true, interval, 0);
        torque = out[0];
        v = step(v, torque);
        if k >= 3 {
            speeds.push(v);
        }
    }
    speeds
        .windows(2)
        .filter(|w| w[1] > 0.05)
        .map(|w| (w[0] - w[1]) / 1e-3)
        .fold(0.0, f64::max)
}

#[test]
fn a_joint_held_at_speed_against_friction_keeps_its_holding_torque_through_a_host_stall() {
    for stall in [30, 60, 100] {
        let worst = worst_decel_after_a_stall_against_friction(stall);
        assert!(
            worst <= 5.0 * 1.1,
            "stall {stall} ms: braked at {worst:.2} rad/s^2 after the stall, past 1.1x the limit"
        );
    }
}
