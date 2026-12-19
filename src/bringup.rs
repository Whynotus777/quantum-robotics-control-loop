//! The bench bring-up as one call over a real or simulated ODrive bus: bench check, commissioning, homing of every joint, a jerk-limited synchronised three-axis move streamed at 1 kHz under the coordinated safe stop, and a rest check, run through the fail-closed [Sequence] so a failed stage stops everything after it and the report carries each stage's result, the tracking error and why the motion stopped.

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::bench::Sequence;
use crate::bench_check;
use crate::can::cia402::{self, Cia402, Guard, Units};
use crate::can::driver::{FaultPolicy, JointFaults};
use crate::can::home_stage;
use crate::can::layout::Layout;
use crate::can::layout::{Joint, Vendor};
use crate::can::odrive::ODrive;
use crate::can::socket::{RxFilter, SocketBus};
use crate::can::Mixed;
use crate::can::{CanMotor, CanSensor, ControlMode, Frame, FrameBus, JointCodec};
use crate::commission::{self, Options, SocketSite, Verdict};
use crate::events::spawn_logger;
use crate::events_tap::{tap, ObservedMotor, ObservedSensor, Shared, Watch};
use crate::supervisor::Limits;
use crate::traits::{MotorOutput, SensorInput};
use crate::trajectory::{Follower, JointLimits, Plan, Tuning};

pub const AXES: usize = 3;
/// Final position error (rad) within which the move counts as arrived.
const ARRIVED_RAD: f64 = 0.05;
/// Speed (rad/s) under which an axis counts as at rest.
const REST_RAD_S: f64 = 0.05;
/// How far (rad) an axis may sit from its homed reference when the move starts.
const HOMED_TOL_RAD: f64 = 0.1;
/// Consecutive 1 ms cycles without feedback after which the host stops the axes itself.
const SILENT_CYCLES: u32 = 50;

/// One CAN bus of the rig, with the feedback frame ids that must be arriving on it before anything moves.
pub struct Bus {
    pub iface: String,
    pub feedback: Vec<u32>,
}

pub struct Config {
    /// 'buses[b]' carries the layout's joints with 'bus=b': one vendor per bus, any number of buses.
    pub buses: Vec<Bus>,
    pub layout: Layout,
    /// Whether the bench check's timing findings fail the run.
    pub enforce_timing: bool,
    pub commission: Options,
    /// How the drives' measured current reaches the host, where a stage needs it (hard-stop homing); none: judged on speed alone.
    pub iq: Option<home_stage::Iq>,
    /// Home before commissioning (the offset is then the distance from power-up); the move then starts wherever commissioning left the axes, since a homed frame is not a position.
    pub search_first: bool,
    pub target_rad: [f64; AXES],
    pub limits: [JointLimits; AXES],
}

#[derive(Clone, Default)]
struct Buffer(Arc<Mutex<Vec<u8>>>);

impl std::io::Write for Buffer {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0
            .lock()
            .map_err(|_| std::io::ErrorKind::Other)?
            .extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// What the move left: the largest error against the plan per axis, the final position and how the motion ended.
struct Moved {
    max_error_rad: [f64; AXES],
    rms_error_rad: [f64; AXES],
    final_rad: [f64; AXES],
    final_speed_rad_s: [f64; AXES],
    stop: String,
    /// The first records that explain a stop: emergencies, state changes, quick stops and the safe stop's trigger.
    events: String,
    /// How fast the loop really ran: cycles, mean and longest period, samples read and reads that timed out.
    pace: String,
}

/// The layout as commissioning sees one bus: its joints alone, on bus 0.
fn on_bus(layout: &Layout, bus: usize) -> Layout {
    Layout {
        buses: vec![layout.buses[bus]],
        joints: layout
            .joints
            .iter()
            .filter(|j| j.bus == bus)
            .map(|j| Joint { bus: 0, ..*j })
            .collect(),
        ..layout.clone()
    }
}

/// Runs the whole sequence; 'confirm' answers the commissioning prompts.
pub fn run(cfg: &Config, confirm: &mut dyn FnMut(&str) -> bool) -> Sequence {
    let mut seq = if cfg.search_first {
        Sequence::home_first()
    } else {
        Sequence::new()
    };
    let mut moved: Option<Moved> = None;
    let ifaces: Vec<String> = cfg.buses.iter().map(|b| b.iface.clone()).collect();
    seq.set_bus_ifaces(ifaces.clone());
    seq.stage("bench_check", || {
        if let Some(j) = cfg
            .layout
            .joints
            .iter()
            .position(|j| j.bus >= cfg.buses.len())
        {
            return Err(format!(
                "joint {j} is on bus {} but {} interface(s) were given",
                cfg.layout.joints[j].bus,
                cfg.buses.len()
            ));
        }
        let mut lines = Vec::new();
        for (b, bus) in cfg.buses.iter().enumerate() {
            let line = bench_check::run(&bus.iface, &bus.feedback, cfg.enforce_timing)
                .map(|r| r.lines().last().unwrap_or("").to_string())
                .map_err(|f| format!("bus {b} ({}): {}", bus.iface, f.join("; ")))?;
            lines.push(format!("bus {b}: {line}"));
        }
        Ok(lines.join("; "))
    });
    // 'search_first' homes before commissioning's drills have moved the axes, so the offset found is the distance from power-up.
    let mut homed = [None; AXES];
    macro_rules! commission_stage {
        () => {
            let waits = std::cell::RefCell::new(Vec::new());
            seq.stage("commission", || {
                let mut lines = Vec::new();
                for (b, bus) in cfg.buses.iter().enumerate() {
                    if !cfg.layout.joints.iter().any(|j| j.bus == b) {
                        continue;
                    }
                    let report = commission::run(
                        &SocketSite(bus.iface.clone()),
                        &on_bus(&cfg.layout, b),
                        &cfg.commission,
                        &bus.iface,
                        confirm,
                    );
                    waits.borrow_mut().extend(
                        report
                            .stages
                            .iter()
                            .find(|s| s.name == "jog")
                            .and_then(|s| s.worst_wait_us),
                    );
                    if report.verdict() == Verdict::Pass {
                        lines.push(format!("bus {b}: {}", report.status_line()));
                        continue;
                    }
                    let failed: Vec<String> = report
                        .stages
                        .iter()
                        .filter(|s| !matches!(s.status.name(), "pass" | "skipped"))
                        .map(|s| {
                            let joints: Vec<String> = s
                                .joints
                                .iter()
                                .filter(|j| j.status.name() != "pass")
                                .map(|j| format!("joint {} {}", j.joint, j.detail))
                                .collect();
                            format!("{}: {} [{}]", s.name, s.detail, joints.join("; "))
                        })
                        .collect();
                    return Err(format!(
                        "bus {b} ({}): {} ({})",
                        bus.iface,
                        report.status_line(),
                        failed.join("; ")
                    ));
                }
                Ok(lines.join("; "))
            });
            seq.set_jog_worst_wait_us(waits.into_inner());
        };
    }
    macro_rules! home_stage {
        () => {
            seq.stage("home", || {
                let found = home_stage::run_on(&ifaces, &cfg.layout, cfg.iq)?;
                for h in found.iter().filter(|h| h.joint < AXES) {
                    homed[h.joint] = Some(h.position_rad);
                }
                Ok(found
                    .iter()
                    .map(home_stage::Homed::line)
                    .collect::<Vec<_>>()
                    .join("; "))
            });
        };
    }
    if cfg.search_first {
        home_stage!();
        commission_stage!();
    } else {
        commission_stage!();
        home_stage!();
    }
    seq.stage("move", || {
        let (result, m) = motion(cfg, &homed);
        moved = m;
        result
    });
    if let Some(m) = &moved {
        seq.set_stop_reason(m.stop.clone());
    }
    seq.stage("safe_stop", || match &moved {
        Some(m) if m.final_speed_rad_s.iter().all(|v| v.abs() < REST_RAD_S) => Ok(format!(
            "all axes at rest, speeds {:?} rad/s",
            m.final_speed_rad_s
        )),
        Some(m) => Err(format!(
            "axes still moving: {:?} rad/s",
            m.final_speed_rad_s
        )),
        None => Err("no move to stop".into()),
    });
    seq
}

/// The move: arm the axes in position mode, stream the jerk-limited plan at 1 kHz under the supervisor, then idle the axes. Err carries the reason; the second value is what was measured, when anything moved.
fn motion(cfg: &Config, homed: &[Option<f64>; AXES]) -> (Result<String, String>, Option<Moved>) {
    match stream(cfg, homed) {
        Ok(m) => {
            let off = (0..AXES)
                .map(|j| (m.final_rad[j] - cfg.target_rad[j]).abs())
                .fold(0.0, f64::max);
            let report = format!(
                "arrived within {off:.4} rad; max tracking error rad {:?}, rms {:?}; final speed rad/s {:?}",
                m.max_error_rad.map(|e| (e * 1e4).round() / 1e4),
                m.rms_error_rad.map(|e| (e * 1e4).round() / 1e4),
                m.final_speed_rad_s.map(|e| (e * 1e4).round() / 1e4)
            ) + &format!("; loop {}", m.pace);
            let result = if m.stop != "completed" {
                Err(format!(
                    "stopped early ({}); {report}; events: {}",
                    m.stop, m.events
                ))
            } else if off > ARRIVED_RAD {
                Err(format!("missed the target by {off:.4} rad; {report}"))
            } else {
                Ok(report)
            };
            (result, Some(m))
        }
        Err(e) => (Err(e), None),
    }
}

fn stream(cfg: &Config, homed: &[Option<f64>; AXES]) -> Result<Moved, String> {
    if let Some(j) = homed.iter().position(Option::is_none) {
        return Err(format!(
            "axis {j} has no homed reference, so the move does not start"
        ));
    }
    let joints = &cfg.layout.joints;
    let any = [RxFilter { id: 0, mask: 0 }];
    // Each drive is armed in position mode over its own bus.
    for (j, joint) in joints.iter().enumerate().take(AXES) {
        let iface = &cfg.buses[joint.bus].iface;
        let mut setup =
            SocketBus::open(iface, &any).map_err(|e| format!("cannot open {iface}: {e}"))?;
        let frames = match joint.vendor {
            Vendor::Odrive => {
                let codec = ODrive::<1>::new([joint.id]).map_err(str::to_string)?;
                std::iter::once(codec.clear_errors(0))
                    .chain(codec.arm_frames(0, ControlMode::Position))
                    .collect()
            }
            // Cyclic synchronous position: the target position object (0x607A) in the RPDO, mapped by [cia402::configure] in position mode.
            Vendor::Cia402 => {
                let (units, guard) = (joint.cia_units()?, joint.cia_guard()?);
                cia402::configure(
                    &mut setup,
                    joint.id,
                    ControlMode::Position,
                    &units,
                    guard,
                    Duration::from_millis(500),
                )
                .map_err(|e| format!("joint {j} did not take the position mapping: {e:?}"))?;
                cia402::seed_target(&mut setup, joint.id, Duration::from_millis(500))
                    .map_err(|e| format!("joint {j} did not take its target position: {e:?}"))?;
                Cia402::<1>::new([joint.id], [units], guard, cfg.layout.loop_hz)?
                    .arm(0, ControlMode::Position)
            }
            other => {
                return Err(format!(
                    "the move supports odrive and cia402 joints, not {other:?}"
                ))
            }
        };
        frames
            .iter()
            .try_for_each(|f: &Frame| setup.send(f).map_err(|e| e.kind.to_string()))?;
    }
    let nodes: [u8; AXES] = std::array::from_fn(|j| joints[j].id);
    let cia = |j: usize| -> Result<(Units, Guard), String> {
        Ok((joints[j].cia_units()?, joints[j].cia_guard()?))
    };
    let hz = cfg.layout.loop_hz;
    let order = [joints[0].vendor, joints[1].vendor, joints[2].vendor];
    use Vendor::{Cia402 as C, Odrive as O};
    let mix = |e: &'static str| e.to_string();
    match order {
        [O, O, O] => follow(cfg, homed, ODrive::<3>::new(nodes).map_err(mix)?),
        [C, C, C] => {
            let ((u0, g), (u1, _), (u2, _)) = (cia(0)?, cia(1)?, cia(2)?);
            follow(cfg, homed, Cia402::<3>::new(nodes, [u0, u1, u2], g, hz)?)
        }
        [O, O, C] => {
            let (u, g) = cia(2)?;
            let codec = Mixed::new(ODrive::<2>::new([nodes[0], nodes[1]]).map_err(mix)?, 2, Cia402::<1>::new([nodes[2]], [u], g, hz)?).map_err(mix)?;
            follow(cfg, homed, codec)
        }
        [O, C, C] => {
            let (u1, g) = cia(1)?;
            let (u2, _) = cia(2)?;
            let codec = Mixed::new(ODrive::<1>::new([nodes[0]]).map_err(mix)?, 1, Cia402::<2>::new([nodes[1], nodes[2]], [u1, u2], g, hz)?).map_err(mix)?;
            follow(cfg, homed, codec)
        }
        [C, O, O] => {
            let (u, g) = cia(0)?;
            let codec = Mixed::new(Cia402::<1>::new([nodes[0]], [u], g, hz)?, 1, ODrive::<2>::new([nodes[1], nodes[2]]).map_err(mix)?).map_err(mix)?;
            follow(cfg, homed, codec)
        }
        [C, C, O] => {
            let (u0, g) = cia(0)?;
            let (u1, _) = cia(1)?;
            let codec = Mixed::new(Cia402::<2>::new([nodes[0], nodes[1]], [u0, u1], g, hz)?, 2, ODrive::<1>::new([nodes[2]]).map_err(mix)?).map_err(mix)?;
            follow(cfg, homed, codec)
        }
        _ => Err("the move needs each vendor's joints together in the layout (all odrive joints, then all cia402 joints, or the reverse)".into()),
    }
}

/// Streams the plan through 'codec' (armed in position mode) from where the axes are, under the supervisor.
/// The joints whose feedback paces the move: all of them on a one-vendor rig; on a mixed rig only the CiA 402 joints, which answer every SYNC the loop sends, while ODrives stream at their own estimate rate (5 ms on the bench sim) and would hold a 1 kHz loop to it, stretching the host heartbeat and RPDO gaps the CiA 402 drives watch. The others' latest feedback is used and fails closed after the feedback timeout.
fn paced_by(layout: &Layout) -> u64 {
    let joints = &layout.joints[..AXES];
    if joints.iter().all(|j| j.vendor == joints[0].vendor) {
        return u64::MAX;
    }
    (0..AXES)
        .filter(|&j| joints[j].vendor == Vendor::Cia402)
        .fold(0, |m, j| m | (1 << j))
}

fn follow<C: JointCodec + Clone>(
    cfg: &Config,
    homed: &[Option<f64>; AXES],
    codec: C,
) -> Result<Moved, String> {
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    let (sensor_buses, motor_buses): (Vec<_>, Vec<_>) = cfg
        .buses
        .iter()
        .map(|b| SocketBus::open_pair(&b.iface, &filters))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?
        .into_iter()
        .unzip();
    let bus_of: [u8; AXES] = std::array::from_fn(|j| cfg.layout.joints[j].bus as u8);
    let faults = JointFaults::default();
    let inner =
        CanSensor::<_, _, AXES>::sharded(sensor_buses, codec.clone(), Duration::from_millis(50))
            .with_required(paced_by(&cfg.layout))
            .with_feedback_timeout(Duration::from_millis(50))
            .with_fault_policy(FaultPolicy::AxisGroups([0, 1, 2]), faults.clone())
            .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<AXES>::new(sink, Watch::default());
    let mut sensor = ObservedSensor::new(inner, shared.clone(), tap);
    let mut motor = ObservedMotor::new(
        CanMotor::<_, _, AXES>::sharded(motor_buses, bus_of, codec)
            .with_modes([ControlMode::Position; AXES])
            .with_faults(faults),
        shared.clone(),
    )
    .with_safe_stop(Limits {
        decel_rad_s2: [3.0; AXES],
        modes: [ControlMode::Position; AXES],
        inertia_kg_m2: [0.02; AXES],
        period_s: 1e-3,
    })
    .map_err(|e| format!("safe stop: {e:?}"))?;
    // Until the first sample, every axis is told to hold its homed position: a position-mode drive that goes live on a 0 rad command would drive the axis to 0 before the move.
    let hold: [f64; AXES] = std::array::from_fn(|j| homed[j].unwrap_or(0.0));
    let start = loop {
        let _ = motor.write(&hold);
        thread::sleep(Duration::from_millis(1));
        if let Ok(s) = sensor.read() {
            break s;
        }
    };
    for (j, h) in homed.iter().enumerate() {
        let h = h.unwrap_or(f64::NAN);
        let off = (start.values[j] - h).abs();
        if !cfg.search_first && (off.is_nan() || off > HOMED_TOL_RAD) {
            return Err(format!(
                "axis {j} is at {:.4} rad but was homed at {h:.4} rad, so the move does not start",
                start.values[j]
            ));
        }
    }
    let plan = Plan::trapezoid(&cfg.limits, start.values, cfg.target_rad).map_err(|e| {
        format!(
            "plan from measured start {:?} rad to {:?}: {e:?}",
            start.values, cfg.target_rad
        )
    })?;
    let reference = plan.clone();
    let total_s = plan.duration_s();
    let tuning = Tuning {
        kp: 0.0,
        kd: 0.0,
        inertia_kg_m2: 0.02,
        breach_rad: 0.3,
    };
    let mut follower = Follower::new(
        plan,
        [ControlMode::Position; AXES],
        [tuning; AXES],
        shared,
        50,
    );
    let (t0, mut next, mut cursor, mut silent) = (Instant::now(), Instant::now(), 0, 0u32);
    let (mut last, mut max_error, mut sum_sq, mut n, mut stop) = (
        start,
        [0.0f64; AXES],
        [0.0f64; AXES],
        0u32,
        "completed".to_string(),
    );
    let (mut cycles, mut longest, mut timeouts, mut prev) =
        (0u32, Duration::ZERO, 0u32, Instant::now());
    while t0.elapsed().as_secs_f64() < total_s + 0.5 {
        (cycles, longest) = (cycles + 1, longest.max(prev.elapsed()));
        prev = Instant::now();
        let _ = motor.write(&follower.step(&last));
        next += Duration::from_millis(1);
        thread::sleep(next.saturating_duration_since(Instant::now()));
        match sensor.read() {
            Ok(s) => {
                silent = 0;
                last = s;
                let want = reference.sample(t0.elapsed().as_secs_f64().min(total_s), &mut cursor);
                for (j, e) in max_error.iter_mut().enumerate() {
                    let err = (s.values[j] - want.position[j]).abs();
                    *e = e.max(err);
                    sum_sq[j] += err * err;
                }
                n += 1;
            }
            Err(_) => {
                (silent, timeouts) = (silent + 1, timeouts + 1);
                if silent >= SILENT_CYCLES {
                    let _ = motor.emergency_stop();
                    stop = "comm_loss".into();
                    break;
                }
            }
        }
    }
    drop((sensor, motor, follower));
    let _ = logger.join();
    let text =
        String::from_utf8(buffer.0.lock().map_err(|_| "log poisoned")?.clone()).unwrap_or_default();
    let engaged = text
        .lines()
        .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
        .find(|l| l["event"] == "supervisor" && l["phase"] == "engaged");
    if let Some(e) = engaged {
        stop = e["trigger"].as_str().unwrap_or("supervisor").to_string();
    }
    let events = text
        .lines()
        .filter_map(|l| serde_json::from_str::<serde_json::Value>(l).ok())
        .filter(|l| !matches!(l["event"].as_str(), Some("telemetry" | "tracking") | None))
        .take(6)
        .map(|l| {
            format!(
                "{} joint {} state {}{}",
                l["event"].as_str().unwrap_or("?"),
                l["joint"],
                l["state"],
                l["trigger"]
                    .as_str()
                    .map_or(String::new(), |t| format!(" ({t})"))
            )
        })
        .collect::<Vec<_>>()
        .join(", ");
    Ok(Moved {
        max_error_rad: max_error,
        rms_error_rad: sum_sq.map(|q| (q / f64::from(n.max(1))).sqrt()),
        final_rad: last.values,
        final_speed_rad_s: last.velocities,
        stop,
        events,
        pace: format!(
            "{cycles} cycles in {:.3} s (mean {:.2} ms, longest {:.2} ms), {n} samples, {timeouts} reads timed out",
            t0.elapsed().as_secs_f64(),
            t0.elapsed().as_secs_f64() * 1e3 / f64::from(cycles.max(1)),
            longest.as_secs_f64() * 1e3
        ),
    })
}
