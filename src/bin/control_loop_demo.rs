//! Command-line demo that runs the real loop on a simulated 3-joint plant and prints rate, jitter and e-stop results for quick checks on a given machine.
//!
//! Usage: control_loop_demo [--hz 500] [--seconds 5] [--spin-us 100] [--telemetry]
//!                          [--freeze-sensor-at 2.0] [--rt [--rt-prio 80] [--rt-cpu N]] [--jsonl PATH]
//!                          [--can IFACE [--odrive N0,N1,N2 [--odrive-arm]] [--vendor generic|ak|rmd|ak-servo] [--modes torque,velocity,position]] [--max-torque NM]
//!
//! `--can` runs the loop over SocketCAN (build with `--features socketcan`): against `examples/can_sim_drive`, or
//! with `--odrive` against three ODrive axes with those node ids (see ODRIVE.md). `--odrive-arm` first puts each
//! axis in torque control and closed loop. `--modes m0,m1,m2` runs each joint in its own mode (torque, velocity or position, default torque); the
//! setpoint is then a speed (rad/s) or a position (rad) that the drive tracks, within per-mode safety limits. `--max-torque` lowers the command clamp (default 5.0 N*m).
//!
//! `--layout NAME|FILE` only validates a joint and bus layout (presets `mixed-6`, `fd-24x3` and `mixed-rate`, or a file under `layouts/`) and prints its per-bus plan; `--layout-v2` also prints it as a version 2 file, which is how a version 1 file is migrated.
//! `--event-log PATH [--event-hz H]` (with `--can`) writes the `control.events/1` log (docs/event_log_schema.md). `--safe-stop DECEL` (with `--can`) arms the coordinated safe stop: when any joint trips, every joint ramps to zero velocity at DECEL rad/s^2 and holds; typing reset on stdin asks for the operator reset, granted only once every joint is healthy and reporting.
//!
//! `--telemetry-jsonl PATH` writes one `control.cycle/1` line per cycle (latency, bus load, stale feedback count); the bus load needs `--can` and uses `--bitrate`.
//!
//! `--cpu-time` also records thread CPU time per cycle (valid on a loaded host). `--hold-after N` and `--max-overruns M` set the
//! overrun policy: N consecutive overruns hold the last safe command, more than M e-stop (defaults 2 and 5).
//!
//! `--rt` runs the loop thread real-time (see RT.md): SCHED_FIFO, mlockall, CPU pinning, absolute-deadline sleeps; steps the
//! OS denies are logged as warnings and the run continues. It applies to the plain demo and to `--sim-odrive soak`.
//!
//! `--sim-odrive step|soak|heartbeat|axis-error` instead runs one end-to-end scenario through the ODrive codec against
//! a simulated drive on an in-memory bus (`soak` takes `--sim-seconds S` and `--k COMPRESSION`, default 3600 and 6).
//!
//! Multi-axis: `--sim-odrive fleet-load|fleet-cpu|fleet-estop|fleet-plan --axes N` (1, 2, 3, 4, 6, 8, 12 or 24) with `--buses K` (default 1)
//! CAN buses the axes are split over automatically, `--bitrate BPS`
//! (default 1000000), `--max-util F` (0.7) and `--loop-hz HZ` (500). The config is refused with an explanation if its worst-case
//! bus load is over the limit. `fleet-load` also measures the load, `fleet-cpu` leaves the meter off to time the tick, and
//! `fleet-estop` injects an axis fault `--trials T` times (default 20) under `--policy all|halves` (every axis, or only the
//! fault's half of the axes, or the fault's bus with `bus`). `fleet-plan` only prints the axis-to-bus assignment and each bus's computed load, and with
//! `--sim-time` (with `--seed S`, default 1) runs `fleet-load` and `fleet-estop` on deterministic simulated time instead of the wall clock: the same loop, codec and detectors over
//! a bus model with exact frame timing, so a seed fixes every figure whatever else the host is doing.
//! `fleet-healthy --runs R` repeats a fault-free run and prints how many tripped a detector (the false-trip rate); `--fw-jitter` gives the simulated drives assumed firmware timing noise (1 ms jitter, 0.5 % of frames up to 3 ms late).
//! `--fd-data-bitrate BPS` computes it for CAN FD frames (planning arithmetic, and with --sim-time a bus model charging FD frames their stuffed worst case; the wall-clock simulator and SocketCAN driver are classic CAN). With `--can ... --odrive ... --bitrate BPS` the real run is checked against the same budget first.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::shard::{assign, Assignment};
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::can::ControlMode;
use quantum_control_core::can::ODrive;
use quantum_control_core::rt::{self, RtConfig};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::{
    run_loop, telemetry, LoopConfig, LoopReport, ModeController, PdController, SafetyConfig,
    SetpointSource, StopFlag, Watchdog,
};

const JOINTS: usize = 3;
/// How long a CAN run waits for every axis's first feedback before giving up.
#[cfg(feature = "socketcan")]
const STARTUP_TIMEOUT: Duration = Duration::from_secs(2);

/// The loop's controller: PD for torque joints, the setpoint passed through for speed and position joints.
type DemoController = ModeController<JOINTS, PdController<JOINTS>>;

type Run = (LoopReport, [f64; JOINTS], Option<[f64; JOINTS]>);

/// The joints and search timeout of '--index-layout NAME|FILE' for the run's ODrive nodes (none without the flag); a layout that does not match the nodes exits 2.
#[cfg_attr(not(feature = "socketcan"), allow(dead_code))]
fn index_arg(args: &[String], nodes: [u8; JOINTS]) -> (u64, Duration) {
    use quantum_control_core::can::layout::Layout;

    let Some(name) = arg(args, "--index-layout") else {
        return (0, Duration::ZERO);
    };
    let layout = match Layout::preset(&name) {
        Some(preset) => preset,
        None => Layout::load(&name),
    };
    layout
        .and_then(|l| l.validate().map(|_| l))
        .map_err(|e| e.to_string())
        .and_then(|l| quantum_control_core::can::odrive_index::index_plan(&l, nodes))
        .unwrap_or_else(|e| {
            eprintln!("--index-layout: {e}\nstatus            : refused (exit 2)");
            std::process::exit(2);
        })
}

/// Validates a layout preset name or file against the bus budget, queuing tolerances and stop bound, prints its plan, and exits non-zero with the reason if it is refused.
fn check_layout(name_or_path: &str, print_v2: bool) {
    use quantum_control_core::can::layout::Layout;

    let layout = match Layout::preset(name_or_path) {
        Some(preset) => preset,
        None => Layout::load(name_or_path),
    };
    match layout.and_then(|l| l.validate().map(|plan| (l, plan))) {
        Ok((layout, plan)) => {
            print!("layout {name_or_path}: ok\n{plan}");
            println!("status            : ok (exit 0)");
            if print_v2 {
                print!("\n{}", layout.to_text());
            }
        }
        Err(e) => {
            eprintln!("layout {name_or_path}: refused: {e}");
            eprintln!("status            : refused (exit 2)");
            std::process::exit(2);
        }
    }
}

fn parse_modes(list: &str) -> [ControlMode; JOINTS] {
    let modes: Vec<ControlMode> = list
        .split(',')
        .map(|m| match m.trim() {
            "torque" => ControlMode::Torque,
            "velocity" => ControlMode::Velocity,
            "position" => ControlMode::Position,
            other => panic!("--modes {other}: expected torque, velocity or position"),
        })
        .collect();
    modes
        .try_into()
        .unwrap_or_else(|_| panic!("--modes needs {JOINTS} comma-separated modes"))
}

fn parse_nodes(list: &str) -> [u8; JOINTS] {
    let nodes: Vec<u8> = list
        .split(',')
        .map(|n| n.trim().parse().expect("--odrive node id"))
        .collect();
    nodes
        .try_into()
        .unwrap_or_else(|_| panic!("--odrive needs {JOINTS} comma-separated node ids"))
}

/// The ODrive axes of a `--can` run: node ids, whether to arm them first, and how fast faults must be seen.
#[cfg_attr(not(feature = "socketcan"), allow(dead_code))] // only the SocketCAN build reads it
struct Odrive {
    nodes: [u8; JOINTS],
    arm: bool,
    detection: Detection,
    /// The joints (bit i) that must find their encoder index before the loop starts, and the longest a search may take.
    index: (u64, Duration),
}

/// The same loop over SocketCAN: feedback must arrive within a quarter period, or the watchdog e-stops.
/// One-line exit summary of a CAN run for bring-up: what the drives and the operator did, and why the run ended.
#[cfg_attr(not(feature = "socketcan"), allow(dead_code))]
#[allow(clippy::too_many_arguments)]
fn bringup_summary(
    nodes_seen: u32,
    nodes: usize,
    heartbeats_lost: u64,
    axis_errors: u64,
    bus_offs: u64,
    operator_stops: u64,
    operator_resets: u64,
    deadline_misses: u64,
    exit: &str,
) -> String {
    format!(
        "bring-up summary  : nodes seen {nodes_seen}/{nodes}, heartbeats lost {heartbeats_lost}, axis errors {axis_errors}, bus-off events {bus_offs}, operator stops {operator_stops}, resets {operator_resets}, deadline misses {deadline_misses}, exit: {exit}"
    )
}

#[cfg(feature = "socketcan")]
fn run_can(
    ifname: &str,
    vendor: Option<&str>,
    odrive: Option<Odrive>,
    cfg: &LoopConfig,
    controller: &mut DemoController,
    watchdog: &mut Watchdog<JOINTS>,
    setpoints: &mut impl SetpointSource<JOINTS>,
) -> Run {
    use quantum_control_core::can::cubemars::{Gains, Range};
    use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
    use quantum_control_core::can::{Ak, GenericV1, ODrive, Rmd};

    match vendor {
        Some("ak-servo") => {
            let codec = quantum_control_core::can::AkServo::new(
                [1, 2, 3],
                quantum_control_core::can::ak_servo::ServoScale::AK70_10,
            )
            .expect("AK ids");
            return run_over(
                ifname, codec, false, None, cfg, controller, watchdog, setpoints,
            );
        }
        Some("ak") => {
            let codec = Ak::new([1, 2, 3], Range::AK70_10, Gains::default()).expect("AK ids");
            return run_over(
                ifname, codec, true, None, cfg, controller, watchdog, setpoints,
            );
        }
        Some("rmd") => {
            let codec = Rmd::new([1, 2, 3], RMD_X8_NM_PER_A, 0).expect("RMD ids");
            return run_over(
                ifname, codec, false, None, cfg, controller, watchdog, setpoints,
            );
        }
        Some("cia402") => return run_cia402(ifname, cfg, controller, watchdog, setpoints),
        Some("generic") | None => {}
        Some(other) => panic!("--vendor {other}: expected generic, ak, rmd, ak-servo or cia402"),
    }
    let Some(Odrive {
        nodes,
        arm,
        detection,
        index,
    }) = odrive
    else {
        return run_over(
            ifname, GenericV1, false, None, cfg, controller, watchdog, setpoints,
        );
    };
    let mut codec = ODrive::new(nodes).unwrap_or_else(|e| panic!("--odrive: {e}"));
    if index.0 != 0 {
        codec = index_home(ifname, codec, index);
    }
    run_over(
        ifname,
        codec,
        arm,
        Some(detection),
        cfg,
        controller,
        watchdog,
        setpoints,
    )
}

/// Runs the encoder-index search of the joints the layout asked for before the loop; a failure leaves the axis idle and exits 1 with the common status line.
#[cfg(feature = "socketcan")]
fn index_home(
    ifname: &str,
    codec: quantum_control_core::can::ODrive<JOINTS>,
    (joints, timeout): (u64, Duration),
) -> quantum_control_core::can::ODrive<JOINTS> {
    use quantum_control_core::can::odrive_index::home_by_index;
    use quantum_control_core::can::socket::{RxFilter, SocketBus};

    let mut bus = SocketBus::open(ifname, &[RxFilter { id: 0, mask: 0 }])
        .unwrap_or_else(|e| panic!("open {ifname}: {e}"));
    match home_by_index(codec, joints, &mut bus, timeout) {
        Ok(gated) => {
            println!("index homing      : ok (joints {joints:#b})");
            gated
        }
        Err((joint, why)) => {
            eprintln!("index homing      : joint {joint}: {why}; the axis was set idle");
            eprintln!("status            : fail (exit 1)");
            std::process::exit(1);
        }
    }
}

/// Three CiA 402 servos (nodes 1 to 3, rated 5 N m, 200 ms host-death guard): each is configured over SDO for its joint's mode, then the loop runs as for any other vendor.
#[cfg(feature = "socketcan")]
fn run_cia402(
    ifname: &str,
    cfg: &LoopConfig,
    controller: &mut DemoController,
    watchdog: &mut Watchdog<JOINTS>,
    setpoints: &mut impl SetpointSource<JOINTS>,
) -> Run {
    use quantum_control_core::can::cia402::{configure, Cia402, Guard, Units};
    use quantum_control_core::can::socket::{RxFilter, SocketBus};

    const NODES: [u8; JOINTS] = [1, 2, 3];
    let (units, guard) = (Units::new(5.0), Guard { consumer_ms: 200 });
    let codec = Cia402::new(
        NODES,
        [units; JOINTS],
        guard,
        cfg.period().as_secs_f64().recip(),
    )
    .unwrap_or_else(|e| panic!("cia402: {e}"));
    let mut setup = SocketBus::open(ifname, &[RxFilter { id: 0, mask: 0 }])
        .unwrap_or_else(|e| panic!("open {ifname}: {e}"));
    for (&node, &mode) in NODES.iter().zip(controller.modes()) {
        if let Err(e) = configure(
            &mut setup,
            node,
            mode,
            &units,
            guard,
            Duration::from_millis(500),
        ) {
            eprintln!("CiA 402 node {node} on {ifname}: {e}");
            std::process::exit(1);
        }
    }
    drop(setup);
    run_over(
        ifname, codec, true, None, cfg, controller, watchdog, setpoints,
    )
}

/// Sends each joint's arming frames for its own mode (closed loop, enter control mode), then waits so the drives' own reports show the new state before the loop judges them.
static EVENT_LOG: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
static SAFE_STOP: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
static EVENT_HZ: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
/// Registers the event-log state for the operator's typed reset without keeping it alive, so the logger thread can finish once the run drops its own handles.
#[cfg(feature = "socketcan")]
fn register_operator(shared: &std::sync::Arc<quantum_control_core::events_tap::Shared<JOINTS>>) {
    let _ = OPERATOR_SHARED.set(std::sync::Arc::downgrade(shared));
}

/// The event-log state the operator's typed reset talks to, set once the event log or safe stop is running; weak, so this static never keeps the log's sink open and the logger thread can finish at exit.
#[cfg(feature = "socketcan")]
static OPERATOR_SHARED: std::sync::OnceLock<
    std::sync::Weak<quantum_control_core::events_tap::Shared<JOINTS>>,
> = std::sync::OnceLock::new();

#[cfg(feature = "socketcan")]
fn event_log_path() -> Option<String> {
    EVENT_LOG.get().cloned().flatten()
}

#[cfg(feature = "socketcan")]
fn arm_all<C: quantum_control_core::can::JointCodec>(
    bus: &mut quantum_control_core::can::socket::Commander,
    codec: &C,
    modes: &[ControlMode; JOINTS],
) {
    use quantum_control_core::can::FrameBus;

    for (joint, &mode) in modes.iter().enumerate() {
        for frame in codec.arm(joint, mode) {
            bus.send(&frame).expect("send arm frame");
        }
    }
    std::thread::sleep(Duration::from_millis(500));
}

#[cfg(feature = "socketcan")]
#[allow(clippy::too_many_arguments)] // the loop parts and the arm flag are separate on purpose
fn run_over<C: quantum_control_core::can::JointCodec + Clone>(
    ifname: &str,
    codec: C,
    arm: bool,
    detection: Option<Detection>,
    cfg: &LoopConfig,
    controller: &mut DemoController,
    watchdog: &mut Watchdog<JOINTS>,
    setpoints: &mut impl SetpointSource<JOINTS>,
) -> Run {
    use quantum_control_core::can::socket::{RxFilter, SocketBus};
    use quantum_control_core::can::{CanMotor, CanSensor};
    use quantum_control_core::traits::SensorInput;

    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    // The motor socket only transmits.
    let bus_counter;
    let (sensor_bus, motor_bus) =
        SocketBus::open_pair(ifname, &filters).unwrap_or_else(|e| panic!("open {ifname}: {e}"));
    // Bus load is counted as the bus carries each frame (exact stuffed length), at the bitrate the load is reported against.
    let budgets = vec![BusBudget::new(cfg.bus_bps as u32, MAX_BUS_UTILISATION)];
    bus_counter = sensor_bus.try_clone().ok();
    let mut sensor = CanSensor::<_, _, JOINTS>::new(sensor_bus, codec.clone(), cfg.period() / 4)
        .with_budgets(budgets.clone());
    let event_log = event_log_path();
    let safe_stop = SAFE_STOP.get().copied();
    let faults = quantum_control_core::can::driver::JointFaults::default();
    if safe_stop.is_some() {
        // A faulted joint is isolated, so the supervisor can stop the others instead of the whole loop e-stopping.
        sensor = sensor.with_fault_policy(
            quantum_control_core::can::driver::FaultPolicy::AxisGroups(std::array::from_fn(|j| {
                j as u8
            })),
            faults.clone(),
        );
    }
    if let Some(d) = detection {
        sensor = sensor
            .with_health_timeout(d.heartbeat_timeout())
            .with_feedback_timeout(d.estimate_timeout());
    }
    // The motor transmits through the sensor's own socket, so the sensor never hears the host's commands (AK commands share the reply id).
    let mut motor_bus = motor_bus;
    // A handle for the operator's stdin thread, sharing the bus-off latch with the motor's handle.
    let operator_bus = motor_bus.try_clone().ok();
    if arm {
        arm_all(&mut motor_bus, &codec, controller.modes());
    }
    let mut motor = CanMotor::<_, _, JOINTS>::new(motor_bus, codec)
        .with_modes(*controller.modes())
        .with_budgets(budgets);
    if safe_stop.is_some() {
        motor = motor.with_faults(faults);
    }
    // Startup: the drives may not have streamed yet, and a read waits only a quarter period, so wait (bounded) for the first feedback.
    if let Err(e) = sensor.wait_for_feedback(STARTUP_TIMEOUT) {
        eprintln!("CAN startup on {ifname}: {}", e.kind);
        std::process::exit(1);
    }
    // Slew-limit speed and position setpoints from where the joints are, not from zero.
    if let Ok(s) = sensor.read() {
        watchdog.seed(controller.start(&s));
    }
    let stop = StopFlag::new();
    let operator_stop = stop.clone();
    let bringup = sensor.bringup_tally();
    // On every CAN run, typing "reset" asks for the operator reset (when the event log or safe stop is on, the motor grants it only when every joint is healthy and reporting). The same typed reset is the only thing that re-enables a bus after a bus-off, and only once the controller reported its restart.
    std::thread::spawn(move || {
        if let Some(bus) = &operator_bus {
            quantum_control_core::can::socket::serve_operator(
                bus,
                std::io::stdin().lock(),
                || {
                    if let Some(shared) = OPERATOR_SHARED.get().and_then(std::sync::Weak::upgrade) {
                        shared.request_reset();
                    }
                },
                || operator_stop.stop(),
                |line| eprintln!("{line}"),
            );
        }
    });
    if event_log.is_some() || safe_stop.is_some() {
        use quantum_control_core::can::Observation;
        use quantum_control_core::events::spawn_logger;
        use quantum_control_core::events_tap::{
            tap_silent, ObservedMotor, ObservedSensor, Shared, Watch,
        };
        use quantum_control_core::supervisor::Limits;
        let out: Box<dyn std::io::Write + Send> = match &event_log {
            Some(path) => Box::new(
                std::fs::File::create(path).unwrap_or_else(|e| panic!("--event-log {path}: {e}")),
            ),
            None => Box::new(std::io::sink()),
        };
        let (sink, logger) = spawn_logger(out, 4096);
        let hz = cfg.hz;
        let every = EVENT_HZ
            .get()
            .map_or(100, |&h| (hz / h).round().max(1.0) as u64);
        let shared = Shared::<JOINTS>::new(
            sink,
            Watch {
                telemetry_every: every,
                ..Watch::default()
            },
        );
        register_operator(&shared);
        let within = cfg.period() * Watch::default().stale_cycles;
        let mut sensor = ObservedSensor::new(
            sensor.observe(),
            shared.clone(),
            move |s: &mut CanSensor<_, _, JOINTS>, out: &mut [Observation; 64]| {
                tap_silent(s, out, within)
            },
        );
        let mut motor = ObservedMotor::new(motor, shared);
        if let Some(decel) = safe_stop {
            // The demo plant's inertia is 0.02 kg m^2 (see shared_plant above).
            let limits = Limits {
                decel_rad_s2: [decel; JOINTS],
                modes: *controller.modes(),
                inertia_kg_m2: [0.02; JOINTS],
                period_s: cfg.period().as_secs_f64(),
            };
            motor = motor
                .with_safe_stop(limits)
                .unwrap_or_else(|e| panic!("--safe-stop: {e}"));
        }
        let run = run_loop(
            cfg,
            &mut sensor,
            &mut motor,
            controller,
            watchdog,
            setpoints,
            &stop,
        );
        drop(sensor);
        drop(motor);
        let summary = logger.join().expect("event log thread");
        println!(
            "event log         : {} records written, {} dropped",
            summary.written, summary.dropped
        );
        let exit = if stop.is_stopped() {
            "operator stop"
        } else if let Some(r) = run.0.estop_reason {
            match r {
                quantum_control_core::safety::EstopReason::StaleSensor => "e-stop: stale sensor",
                quantum_control_core::safety::EstopReason::SensorError => "e-stop: sensor error",
                quantum_control_core::safety::EstopReason::MotorError => "e-stop: motor error",
                quantum_control_core::safety::EstopReason::DeadlineMisses => {
                    "e-stop: deadline misses"
                }
                quantum_control_core::safety::EstopReason::NonFiniteCommand => {
                    "e-stop: non-finite command"
                }
                quantum_control_core::safety::EstopReason::External => "e-stop: external",
            }
        } else {
            "duration reached"
        };
        println!(
            "{}",
            bringup_summary(
                bringup.nodes_seen(),
                JOINTS,
                bringup.heartbeats_lost(),
                bringup.axis_errors(),
                bus_counter.as_ref().map_or(0, |b| b.bus_off_events()),
                u64::from(stop.is_stopped()),
                bus_counter.as_ref().map_or(0, |b| b.operator_reset_count()),
                run.0.deadline_misses,
                exit,
            )
        );
        return run;
    }
    let run = run_loop(
        cfg,
        &mut sensor,
        &mut motor,
        controller,
        watchdog,
        setpoints,
        &stop,
    );
    let exit = if stop.is_stopped() {
        "operator stop"
    } else if let Some(r) = run.0.estop_reason {
        match r {
            quantum_control_core::safety::EstopReason::StaleSensor => "e-stop: stale sensor",
            quantum_control_core::safety::EstopReason::SensorError => "e-stop: sensor error",
            quantum_control_core::safety::EstopReason::MotorError => "e-stop: motor error",
            quantum_control_core::safety::EstopReason::DeadlineMisses => "e-stop: deadline misses",
            quantum_control_core::safety::EstopReason::NonFiniteCommand => {
                "e-stop: non-finite command"
            }
            quantum_control_core::safety::EstopReason::External => "e-stop: external",
        }
    } else {
        "duration reached"
    };
    println!(
        "{}",
        bringup_summary(
            bringup.nodes_seen(),
            JOINTS,
            bringup.heartbeats_lost(),
            bringup.axis_errors(),
            bus_counter.as_ref().map_or(0, |b| b.bus_off_events()),
            u64::from(stop.is_stopped()),
            bus_counter.as_ref().map_or(0, |b| b.operator_reset_count()),
            run.0.deadline_misses,
            exit,
        )
    );
    run
}

#[cfg(not(feature = "socketcan"))]
fn run_can(
    _: &str,
    _: Option<&str>,
    _: Option<Odrive>,
    _: &LoopConfig,
    _: &mut DemoController,
    _: &mut Watchdog<JOINTS>,
    _: &mut impl SetpointSource<JOINTS>,
) -> Run {
    eprintln!("--can needs a build with --features socketcan");
    std::process::exit(2)
}

/// One ODrive-simulator scenario (see `can::scenarios`); a safety scenario that fails to e-stop exits non-zero.
fn sim_odrive(mode: &str, args: &[String], rt: Option<RtConfig>) {
    use quantum_control_core::can::scenarios::{
        axis_error, heartbeat_loss, soak, step_comparison, LOOP_HZ,
    };

    let jsonl = arg(args, "--jsonl");
    let publish = |event: &str, report: &LoopReport, k: f64| {
        let period = Duration::from_secs_f64(1.0 / (LOOP_HZ * k));
        report
            .publish(event, jsonl.as_deref(), period)
            .expect("write --jsonl");
    };
    match mode {
        "step" => println!("{}", step_comparison(1.0, 2.0)),
        "soak" => {
            let secs =
                arg(args, "--sim-seconds").map_or(3600.0, |v| v.parse().expect("--sim-seconds"));
            let k = arg(args, "--k").map_or(6.0, |v| v.parse().expect("--k"));
            let run = soak(secs, k, rt);
            println!(
                "{run}
{}",
                run.report.summary
            );
            publish("soak", &run.report, k);
        }
        "fleet-load" | "fleet-cpu" | "fleet-estop" | "fleet-plan" | "fleet-healthy" => {
            let axes = arg(args, "--axes").map_or(2, |v| v.parse().expect("--axes"));
            match axes {
                1 => fleet::<1>(mode, args),
                2 => fleet::<2>(mode, args),
                3 => fleet::<3>(mode, args),
                4 => fleet::<4>(mode, args),
                6 => fleet::<6>(mode, args),
                8 => fleet::<8>(mode, args),
                12 => fleet::<12>(mode, args),
                24 => fleet::<24>(mode, args),
                n => {
                    eprintln!("--axes {n}: supported counts are 1, 2, 3, 4, 6, 8, 12, 24");
                    std::process::exit(2);
                }
            }
        }
        "heartbeat" | "axis-error" => {
            let run = if mode == "heartbeat" {
                heartbeat_loss()
            } else {
                axis_error()
            };
            println!("{run}");
            publish("demo", &run.report, 1.0);
            if run.latency.is_none() {
                std::process::exit(1);
            }
        }
        other => {
            eprintln!(
                "--sim-odrive: unknown scenario {other:?} (step, soak, heartbeat, axis-error)"
            );
            std::process::exit(2);
        }
    }
}

/// The bus budget from `--bitrate` and `--max-util`; with `plan` or `--sim-time`, `--fd-data-bitrate` makes it CAN FD.
fn bus_budget(args: &[String], plan: bool) -> BusBudget {
    let bitrate = arg(args, "--bitrate").map_or(1_000_000, |v| v.parse().expect("--bitrate"));
    let max_util =
        arg(args, "--max-util").map_or(MAX_BUS_UTILISATION, |v| v.parse().expect("--max-util"));
    match arg(args, "--fd-data-bitrate") {
        None => BusBudget::new(bitrate, max_util),
        Some(v) if plan || args.iter().any(|a| a == "--sim-time") => {
            BusBudget::fd(bitrate, v.parse().expect("--fd-data-bitrate"), max_util)
        }
        Some(_) => {
            eprintln!("--fd-data-bitrate needs fleet-plan or --sim-time: the wall-clock simulator and SocketCAN driver send classic CAN");
            std::process::exit(2);
        }
    }
}

/// Drive signal timing: `--detect default|fast|fast1k` (10/100 ms or 5/6 ms estimate/heartbeat periods; fast1k is fast with the longer tolerances a 1 kHz loop allows), then `--est-ms`, `--hb-ms`, `--misses` (both streams) and `--est-misses` / `--hb-misses` override.
fn detection(args: &[String]) -> Detection {
    let mut d = match arg(args, "--detect").as_deref() {
        None | Some("default") => Detection::ODRIVE_DEFAULT,
        Some("fast") => Detection::FAST,
        Some("fast1k") => Detection::FAST_1KHZ,
        Some(other) => {
            eprintln!("--detect {other:?}: use default, fast or fast1k");
            std::process::exit(2);
        }
    };
    let ms = |name: &str| {
        arg(args, name).map(|v| Duration::from_millis(v.parse().expect("period in ms")))
    };
    d.estimate_period = ms("--est-ms").unwrap_or(d.estimate_period);
    d.heartbeat_period = ms("--hb-ms").unwrap_or(d.heartbeat_period);
    let tolerance = |name: &str| arg(args, name).map(|v| v.parse().expect("tolerance in periods"));
    let both = tolerance("--misses");
    d.estimate_tolerance = tolerance("--est-misses")
        .or(both)
        .unwrap_or(d.estimate_tolerance);
    d.heartbeat_tolerance = tolerance("--hb-misses")
        .or(both)
        .unwrap_or(d.heartbeat_tolerance);
    d
}

/// The automatic axis-to-bus assignment for `N` axes (node ids 1..=N); a config no assignment fits exits with the reason.
fn plan<const N: usize>(
    budget: &BusBudget,
    buses: usize,
    hz: f64,
    detection: &Detection,
) -> Assignment<N> {
    let codec = ODrive::new(std::array::from_fn::<_, N, _>(|i| i as u8 + 1)).expect("node ids");
    assign::<N>(budget, buses, &codec.traffic(hz, detection)).unwrap_or_else(|e| {
        eprintln!("bus budget: {e}");
        std::process::exit(2)
    })
}

/// One multi-axis scenario with `N` axes (see `can::fleet`); a config over its bus budget exits with the reason.
fn fleet<const N: usize>(mode: &str, args: &[String]) {
    use quantum_control_core::can::driver::FaultPolicy;
    use quantum_control_core::can::fleet::{healthy_runs, isolation, run, Fault};
    use quantum_control_core::can::scenarios::{RigConfig, LOOP_HZ};
    use quantum_control_core::can::simrun;

    let loop_hz = arg(args, "--loop-hz").map_or(LOOP_HZ, |v| v.parse().expect("--loop-hz"));
    let buses = arg(args, "--buses").map_or(1, |v| v.parse().expect("--buses"));
    let (policy, label): (FaultPolicy<N>, &str) = match arg(args, "--policy").as_deref() {
        None | Some("all") => (FaultPolicy::AllAxes, "all axes"),
        Some("bus") => (
            FaultPolicy::AxisGroups(
                plan::<N>(&bus_budget(args, false), buses, loop_hz, &detection(args)).bus_of,
            ),
            "fault's bus",
        ),
        Some("halves") => (
            FaultPolicy::AxisGroups(std::array::from_fn(|i| u8::from(i >= N / 2))),
            "fault's half",
        ),
        Some(other) => {
            eprintln!("--policy {other:?}: use all, halves or bus");
            std::process::exit(2);
        }
    };
    let preset =
        (arg(args, "--preset").as_deref() == Some("fd-24x3")).then(RigConfig::<24>::fd_24x3);
    if arg(args, "--preset").is_some() && (preset.is_none() || N != 24) {
        eprintln!("--preset fd-24x3 is the only preset, and needs --axes 24");
        std::process::exit(2);
    }
    let cfg = RigConfig::<N> {
        policy,
        loop_hz: preset.as_ref().map_or(loop_hz, |p| p.loop_hz),
        budget: preset
            .as_ref()
            .map_or(bus_budget(args, mode == "fleet-plan"), |p| p.budget),
        buses: preset.as_ref().map_or(buses, |p| p.buses),
        detection: preset.as_ref().map_or(detection(args), |p| p.detection),
        meter: mode == "fleet-load",
        node: drive_node(args),
        rt: rt_config(args),
        ..Default::default()
    };
    if mode == "fleet-plan" {
        let a = plan::<N>(&cfg.budget, cfg.buses, cfg.loop_hz, &cfg.detection);
        for (bus, (axes, load)) in a.loads.iter().enumerate() {
            println!(
                "bus {bus}: {axes:>2} axes, worst case {:6.1} kbit/s = {:5.1} % of {:.0} kbit/s",
                load.worst_bps / 1e3,
                load.utilisation * 100.0,
                f64::from(cfg.budget.bitrate_bps) / 1e3
            );
        }
        return;
    }
    let (sim_time, seed) = (
        args.iter().any(|a| a == "--sim-time"),
        arg(args, "--seed").map_or(1, |v| v.parse().expect("--seed")),
    );
    if mode == "fleet-healthy" {
        let runs = arg(args, "--runs").map_or(20, |v| v.parse().expect("--runs"));
        let seconds = arg(args, "--sim-seconds").map_or(3.0, |v| v.parse().expect("--sim-seconds"));
        let result = if sim_time {
            simrun::healthy_runs::<N>(cfg, seconds, seed..seed + runs as u64)
        } else {
            healthy_runs::<N>(cfg, seconds, runs)
        };
        match result {
            Ok(tally) => println!("{tally}"),
            Err(e) => {
                eprintln!("bus budget: {e}");
                std::process::exit(2);
            }
        }
        return;
    }
    if mode == "fleet-estop" {
        let trials = arg(args, "--trials").map_or(20, |v| v.parse().expect("--trials"));
        let fault = match arg(args, "--fault").as_deref() {
            None | Some("error") => Fault::AxisError,
            Some("estimates") => Fault::EstimatesLost,
            Some("heartbeat") => Fault::HeartbeatLost,
            Some(other) => {
                eprintln!("--fault {other:?}: use error, estimates or heartbeat");
                std::process::exit(2);
            }
        };
        let result = if sim_time {
            simrun::isolation::<N>(cfg, fault, label, trials, seed)
        } else {
            isolation::<N>(cfg, fault, label, trials)
        };
        match result {
            Ok(run) => println!("{run}"),
            Err(e) => {
                eprintln!("bus budget: {e}");
                std::process::exit(2);
            }
        }
        return;
    }
    let seconds = arg(args, "--sim-seconds").map_or(5.0, |v| v.parse().expect("--sim-seconds"));
    let fleet_run = if sim_time {
        simrun::run(cfg, seconds, seed).map(|f| f.run)
    } else {
        run(cfg, seconds)
    };
    match fleet_run {
        Ok(run) => {
            println!(
                "{run}
{}",
                run.report.summary
            );
            if let Some(path) = arg(args, "--jsonl") {
                run.report
                    .publish("fleet", Some(&path), Duration::from_secs_f64(1.0 / loop_hz))
                    .expect("write --jsonl");
            }
        }
        Err(e) => {
            eprintln!("bus budget: {e}");
            std::process::exit(2);
        }
    }
}

/// With `--bitrate`, refuses an `--odrive` run whose worst-case bus load is over the `--max-util` limit.
fn check_bus(args: &[String], nodes: [u8; JOINTS], hz: f64) {
    if arg(args, "--bitrate").is_none() {
        return;
    }
    let codec = ODrive::new(nodes).unwrap_or_else(|e| panic!("--odrive: {e}"));
    let detection = detection(args);
    match bus_budget(args, false).check(JOINTS, &codec.traffic(hz, &detection)) {
        Ok(load) => println!(
            "bus load      : {:.1} % worst case of the limit {:.0} %; {}",
            load.utilisation * 100.0,
            bus_budget(args, false).max_utilisation * 100.0,
            detection.bounds(
                hz,
                bus_budget(args, false).stop_delay(JOINTS, &codec.traffic(hz, &detection))
            )
        ),
        Err(e) => {
            eprintln!("bus budget: {e}");
            std::process::exit(2);
        }
    }
}

/// `--rt` asks for real-time mode: SCHED_FIFO `--rt-prio` (default 80), pinned to `--rt-cpu` (default: the last allowed CPU).
fn rt_config(args: &[String]) -> Option<RtConfig> {
    args.iter().any(|a| a == "--rt").then(|| RtConfig {
        priority: arg(args, "--rt-prio").map_or(80, |v| v.parse().expect("--rt-prio")),
        cpu: arg(args, "--rt-cpu")
            .map(|v| v.parse().expect("--rt-cpu"))
            .or_else(rt::default_cpu),
        isolated: args.iter().any(|a| a == "--rt-isolated"),
    })
}

/// The simulated drives of a fleet run: exact unless `--fw-jitter` (with `--late-ms`) adds assumed firmware timing noise, real-time under `--rt`.
fn drive_node(args: &[String]) -> SimOdriveConfig {
    let mut node = SimOdriveConfig::default();
    if args.iter().any(|a| a == "--fw-jitter") {
        node = node.with_firmware_jitter();
        if let Some(ms) = arg(args, "--late-ms") {
            node.late_delay = Duration::from_millis(ms.parse().expect("--late-ms"));
        }
    }
    node.rt = drive_rt(args, rt_config(args));
    node
}

/// The simulated drives under `--rt`: above the loop in priority and on their own CPU (`--rt-drive-cpu`), as hardware that never waits for the host.
fn drive_rt(args: &[String], rt: Option<RtConfig>) -> Option<RtConfig> {
    rt.map(|loop_rt| RtConfig {
        priority: (loop_rt.priority + 10).min(99),
        cpu: arg(args, "--rt-drive-cpu")
            .map(|v| v.parse().expect("--rt-drive-cpu"))
            .or_else(rt::default_drive_cpu),
        ..loop_rt
    })
}

fn arg(args: &[String], name: &str) -> Option<String> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1).cloned())
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let rt = rt_config(&args);
    if let Some(mode) = arg(&args, "--sim-odrive") {
        return sim_odrive(&mode, &args, rt);
    }
    if let Some(layout) = arg(&args, "--layout") {
        return check_layout(&layout, args.iter().any(|a| a == "--layout-v2"));
    }
    let hz: f64 = arg(&args, "--hz")
        .map(|v| v.parse().expect("--hz"))
        .unwrap_or(500.0);
    let seconds: f64 = arg(&args, "--seconds")
        .map(|v| v.parse().expect("--seconds"))
        .unwrap_or(5.0);
    let spin_us: u64 = arg(&args, "--spin-us")
        .map(|v| v.parse().expect("--spin-us"))
        .unwrap_or(100);
    let freeze_at: Option<f64> =
        arg(&args, "--freeze-sensor-at").map(|v| v.parse().expect("--freeze-sensor-at"));
    let _ = EVENT_LOG.set(arg(&args, "--event-log"));
    if let Some(d) = arg(&args, "--safe-stop") {
        let _ = SAFE_STOP.set(d.parse().expect("--safe-stop"));
    }
    if let Some(h) = arg(&args, "--event-hz") {
        let _ = EVENT_HZ.set(h.parse().expect("--event-hz"));
    }
    let telemetry_jsonl = arg(&args, "--telemetry-jsonl");
    let want_telemetry = telemetry_jsonl.is_some() || args.iter().any(|a| a == "--telemetry");
    let jsonl = arg(&args, "--jsonl");
    let can_if = arg(&args, "--can");
    let odrive = arg(&args, "--odrive").map(|v| parse_nodes(&v));
    let vendor = arg(&args, "--vendor");
    let odrive_arm = args.iter().any(|a| a == "--odrive-arm");
    let mut safety = SafetyConfig::default();
    if let Some(v) = arg(&args, "--max-torque") {
        safety.max_command = v.parse().expect("--max-torque");
        safety.max_delta_per_cycle = safety.max_command / 5.0;
    }
    if let Some(v) = arg(&args, "--hold-after") {
        safety.hold_after_overruns = v.parse().expect("--hold-after");
    }
    if let Some(v) = arg(&args, "--max-overruns") {
        safety.max_consecutive_overruns = v.parse().expect("--max-overruns");
    }

    let plant = shared_plant::<JOINTS>(0.02, 0.05);
    let mut motor = SharedMotor(plant.clone());
    let mut sensor = SimSensor::new(plant.clone());
    let t0 = std::time::Instant::now();
    if let Some(f) = freeze_at {
        sensor.freeze_after = Some(t0 + Duration::from_secs_f64(f));
    }
    let modes = arg(&args, "--modes").map_or([ControlMode::Torque; JOINTS], |v| parse_modes(&v));
    if can_if.is_none() && modes.iter().any(|&m| m != ControlMode::Torque) {
        eprintln!("--modes needs --can: the simulated plant takes torque only");
        std::process::exit(2);
    }
    let mut controller = ModeController::new(PdController::<JOINTS>::uniform(4.0, 0.4), modes);
    let mut watchdog = Watchdog::<JOINTS>::new(safety);
    watchdog.set_channels(controller.channels(&safety, hz));

    // Step target: joints move to [1.0, -0.5, 0.25] rad after 0.2 s.
    let mut setpoints = |t: Duration| {
        if t.as_secs_f64() < 0.2 {
            [0.0; JOINTS]
        } else {
            [1.0, -0.5, 0.25]
        }
    };

    let collector = want_telemetry.then(|| match &telemetry_jsonl {
        Some(path) => telemetry::spawn_jsonl_collector(
            std::fs::File::create(path).unwrap_or_else(|e| panic!("--telemetry-jsonl {path}: {e}")),
        ),
        None => telemetry::spawn_collector(),
    });
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_secs_f64(seconds),
        spin_tail: Duration::from_micros(spin_us),
        absolute_sleep: rt.is_some(),
        cpu_time: args.iter().any(|a| a == "--cpu-time"),
        bus_bps: if can_if.is_some() {
            arg(&args, "--bitrate").map_or(1_000_000.0, |v| v.parse().expect("--bitrate"))
        } else {
            0.0
        },
        run_after_estop: true,
        telemetry: collector.as_ref().map(|(tx, _)| tx.clone()),
    };

    // After the telemetry thread exists, so only the loop thread is real-time.
    if let Some(cfg) = rt {
        println!("rt            : {}", rt::enter(&cfg));
    }
    if let Some(nodes) = odrive {
        check_bus(&args, nodes, hz);
    }
    println!("quantum-control-core demo: {hz} Hz for {seconds} s, {JOINTS} joints, spin tail {spin_us} us");
    // First bring-up on real drives: refuse a CAN run whose command clamp is above the bring-up cap, unless the operator overrides it.
    if can_if.is_some() {
        let allow = args.iter().any(|a| a == "--bringup-allow-limits");
        if let Some(why) =
            quantum_control_core::safety::bringup_clamp_check(safety.max_command, allow)
        {
            eprintln!("refusing to start: {why}");
            std::process::exit(2);
        }
    }
    let (report, last_cmd, last_pos) = match can_if {
        Some(ifname) => run_can(
            &ifname,
            vendor.as_deref(),
            odrive.map(|nodes| Odrive {
                nodes,
                arm: odrive_arm,
                detection: detection(&args),
                index: index_arg(&args, nodes),
            }),
            &cfg,
            &mut controller,
            &mut watchdog,
            &mut setpoints,
        ),
        None => run_loop(
            &cfg,
            &mut sensor,
            &mut motor,
            &mut controller,
            &mut watchdog,
            &mut setpoints,
            &StopFlag::new(),
        ),
    };

    println!(
        "elapsed           : {:.3} s   achieved rate: {:.2} Hz (period {:.0} us)",
        report.elapsed.as_secs_f64(),
        report.achieved_hz,
        cfg.period().as_secs_f64() * 1e6
    );
    println!("{}", report.summary);
    report
        .publish("demo", jsonl.as_deref(), cfg.period())
        .expect("write --jsonl");
    println!(
        "deadline misses   : {}   clamped cycles: {}",
        report.deadline_misses, report.clamps
    );
    match report.estop_reason {
        Some(r) => println!(
            "safety            : {:?} ({r:?} at cycle {})",
            report.final_safety,
            report
                .estop_cycle
                .map(|c| c.to_string())
                .unwrap_or_default()
        ),
        None => println!("safety            : {:?}", report.final_safety),
    }
    if let Some(p) = last_pos {
        println!(
            "final position    : {:?}",
            p.map(|v| (v * 1000.0).round() / 1000.0)
        );
    }
    println!(
        "last command      : {:?}",
        last_cmd.map(|v| (v * 1000.0).round() / 1000.0)
    );

    if let Some((tx, handle)) = collector {
        drop(tx);
        drop(cfg);
        let s = handle.join().expect("telemetry thread");
        println!(
            "telemetry (tokio) : received {} samples, max jitter {:.1} us, max latency {:.1} us, max bus load {:.1} %, stale feedback {}, estop seen {}",
            s.received,
            s.max_jitter_us,
            s.max_latency_us,
            s.max_bus_load * 100.0,
            s.stale_feedback,
            s.estop_seen
        );
    }
}

/// The operator's registration must not keep the event-log sink open: once the run drops its handles, the logger thread ends and joins within a bounded time.
#[cfg(all(test, feature = "socketcan"))]
mod operator_registration_tests {
    use super::*;

    #[test]
    fn the_logger_thread_joins_after_the_run_with_the_operator_registered() {
        let (sink, logger) = quantum_control_core::events::spawn_logger(std::io::sink(), 64);
        let shared =
            quantum_control_core::events_tap::Shared::<JOINTS>::new(sink, Default::default());
        register_operator(&shared);
        assert!(OPERATOR_SHARED
            .get()
            .and_then(std::sync::Weak::upgrade)
            .is_some());
        drop(shared);
        let (done, joined) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = logger.join();
            let _ = done.send(());
        });
        joined
            .recv_timeout(std::time::Duration::from_secs(5))
            .expect("the logger thread did not finish: something still holds the event-log sink");
    }
}

#[cfg(test)]
mod bringup_summary_tests {
    #[test]
    fn the_bringup_summary_is_one_line_naming_every_count_and_the_exit() {
        let line = super::bringup_summary(2, 3, 1, 0, 1, 1, 2, 4, "operator stop");
        assert_eq!(
            line,
            "bring-up summary  : nodes seen 2/3, heartbeats lost 1, axis errors 0, bus-off events 1, operator stops 1, resets 2, deadline misses 4, exit: operator stop"
        );
        assert!(!line.contains('\n'));
    }
}
