//! The bench bring-up as one call over a real or simulated ODrive bus: bench check, commissioning, homing of every joint, a jerk-limited synchronised three-axis move streamed at 1 kHz under the coordinated safe stop, and a rest check, run through the fail-closed [Sequence] so a failed stage stops everything after it and the report carries each stage's result, the tracking error and why the motion stopped.

use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::bench::Sequence;
use crate::bench_check;
use crate::can::cia402::{self, Cia402, Units};
use crate::can::driver::{FaultPolicy, JointFaults};
use crate::can::home_stage;
use crate::can::layout::Layout;
use crate::can::layout::{Joint, Vendor};
use crate::can::odrive::ODrive;
use crate::can::socket::{RxFilter, SocketBus};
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

pub struct Config {
    pub iface: String,
    pub layout: Layout,
    /// Feedback frame ids that must be arriving before anything moves.
    pub feedback: Vec<u32>,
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
}

/// Runs the whole sequence; 'confirm' answers the commissioning prompts.
pub fn run(cfg: &Config, confirm: &mut dyn FnMut(&str) -> bool) -> Sequence {
    let mut seq = if cfg.search_first {
        Sequence::home_first()
    } else {
        Sequence::new()
    };
    let mut moved: Option<Moved> = None;
    seq.stage("bench_check", || {
        bench_check::run(&cfg.iface, &cfg.feedback, cfg.enforce_timing)
            .map(|r| r.lines().last().unwrap_or("").to_string())
            .map_err(|f| f.join("; "))
    });
    // 'search_first' homes before commissioning's drills have moved the axes, so the offset found is the distance from power-up.
    let mut homed = [None; AXES];
    macro_rules! commission_stage {
        () => {
            seq.stage("commission", || {
                let report = commission::run(
                    &SocketSite(cfg.iface.clone()),
                    &cfg.layout,
                    &cfg.commission,
                    &cfg.iface,
                    confirm,
                );
                if report.verdict() == Verdict::Pass {
                    return Ok(report.status_line());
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
                Err(format!("{} ({})", report.status_line(), failed.join("; ")))
            });
        };
    }
    macro_rules! home_stage {
        () => {
            seq.stage("home", || {
                let found = home_stage::run(&cfg.iface, &cfg.layout, cfg.iq)?;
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
            );
            let result = if m.stop != "completed" {
                Err(format!("stopped early ({}); {report}", m.stop))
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
    let vendor = cfg.layout.joints[0].vendor;
    if cfg.layout.joints.iter().any(|j| j.vendor != vendor) {
        return Err("the move takes one vendor on the bus".into());
    }
    let nodes: [u8; AXES] = std::array::from_fn(|j| cfg.layout.joints[j].id);
    let any = [RxFilter { id: 0, mask: 0 }];
    let mut setup =
        SocketBus::open(&cfg.iface, &any).map_err(|e| format!("cannot open {}: {e}", cfg.iface))?;
    let send = |bus: &mut SocketBus, frames: Vec<Frame>| -> Result<(), String> {
        frames
            .iter()
            .try_for_each(|f| bus.send(f).map_err(|e| e.kind.to_string()))
    };
    match vendor {
        Vendor::Odrive => {
            let codec = ODrive::<AXES>::new(nodes).map_err(str::to_string)?;
            for j in 0..AXES {
                let frames = std::iter::once(codec.clear_errors(j))
                    .chain(codec.arm_frames(j, ControlMode::Position));
                send(&mut setup, frames.collect())?;
            }
            drop(setup);
            follow(cfg, homed, codec)
        }
        // Cyclic synchronous position: the target position object (0x607A) in the RPDO, mapped by [cia402::configure] in position mode.
        Vendor::Cia402 => {
            let joints = &cfg.layout.joints;
            let units: [Units; AXES] = {
                let u = joints
                    .iter()
                    .map(Joint::cia_units)
                    .collect::<Result<Vec<_>, _>>()?;
                std::array::from_fn(|j| u[j])
            };
            let guard = joints[0].cia_guard()?;
            let codec = Cia402::<AXES>::new(nodes, units, guard, cfg.layout.loop_hz)?;
            for j in 0..AXES {
                cia402::configure(
                    &mut setup,
                    nodes[j],
                    ControlMode::Position,
                    &units[j],
                    guard,
                    Duration::from_millis(500),
                )
                .map_err(|e| format!("joint {j} did not take the position mapping: {e:?}"))?;
                cia402::seed_target(&mut setup, nodes[j], Duration::from_millis(500))
                    .map_err(|e| format!("joint {j} did not take its target position: {e:?}"))?;
                send(&mut setup, codec.arm(j, ControlMode::Position))?;
            }
            drop(setup);
            follow(cfg, homed, codec)
        }
        other => Err(format!(
            "the move supports odrive and cia402 joints, not {other:?}"
        )),
    }
}

/// Streams the plan through 'codec' (armed in position mode) from where the axes are, under the supervisor.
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
    let (sensor_bus, motor_bus) =
        SocketBus::open_pair(&cfg.iface, &filters).map_err(|e| e.to_string())?;
    let faults = JointFaults::default();
    let inner = CanSensor::<_, _, AXES>::new(sensor_bus, codec.clone(), Duration::from_millis(50))
        .with_feedback_timeout(Duration::from_millis(50))
        .with_fault_policy(FaultPolicy::AxisGroups([0, 1, 2]), faults.clone())
        .observe();
    let buffer = Buffer::default();
    let (sink, logger) = spawn_logger(buffer.clone(), 8192);
    let shared = Shared::<AXES>::new(sink, Watch::default());
    let mut sensor = ObservedSensor::new(inner, shared.clone(), tap);
    let mut motor = ObservedMotor::new(
        CanMotor::<_, _, AXES>::new(motor_bus, codec)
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
    while t0.elapsed().as_secs_f64() < total_s + 0.5 {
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
                silent += 1;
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
    Ok(Moved {
        max_error_rad: max_error,
        rms_error_rad: sum_sq.map(|q| (q / f64::from(n.max(1))).sqrt()),
        final_rad: last.values,
        final_speed_rad_s: last.velocities,
        stop,
    })
}
