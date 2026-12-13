//! Command-line demo that runs the real loop on a simulated 3-joint plant and prints rate, jitter and e-stop results for quick checks on a given machine.
//!
//! Usage: control_loop_demo [--hz 500] [--seconds 5] [--spin-us 100] [--telemetry]
//!                          [--freeze-sensor-at 2.0] [--rt [--rt-prio 80] [--rt-cpu N]] [--jsonl PATH]
//!                          [--can IFACE [--odrive N0,N1,N2 [--odrive-arm]]] [--max-torque NM]
//!
//! `--can` runs the loop over SocketCAN (build with `--features socketcan`): against `examples/can_sim_drive`, or
//! with `--odrive` against three ODrive axes with those node ids (see ODRIVE.md). `--odrive-arm` first puts each
//! axis in torque control and closed loop. `--max-torque` lowers the command clamp (default 5.0 N*m).
//!
//! `--cpu-time` also records thread CPU time per cycle (valid on a loaded host). `--hold-after N` and `--max-overruns M` set the
//! overrun policy: N consecutive overruns hold the last safe command, more than M e-stop (defaults 2 and 5).
//!
//! `--rt` runs the loop thread real-time (see RT.md): SCHED_FIFO, mlockall, CPU pinning, absolute-deadline sleeps; steps the
//! OS denies are logged as warnings and the run continues. It applies to the plain demo and to `--sim-odrive soak`.
//!
//! `--sim-odrive step|soak|heartbeat|axis-error` instead runs one end-to-end scenario through the ODrive codec against
//! a simulated drive on an in-memory bus (`soak` takes `--sim-seconds S` and `--k COMPRESSION`, default 3600 and 6).

use std::time::Duration;

use quantum_control_core::rt::{self, RtConfig};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::{
    run_loop, telemetry, LoopConfig, LoopReport, PdController, SafetyConfig, SetpointSource,
    StopFlag, Watchdog,
};

const JOINTS: usize = 3;

type Run = (LoopReport, [f64; JOINTS], Option<[f64; JOINTS]>);

fn parse_nodes(list: &str) -> [u8; JOINTS] {
    let nodes: Vec<u8> = list
        .split(',')
        .map(|n| n.trim().parse().expect("--odrive node id"))
        .collect();
    nodes
        .try_into()
        .unwrap_or_else(|_| panic!("--odrive needs {JOINTS} comma-separated node ids"))
}

/// The same loop over SocketCAN: feedback must arrive within a quarter period, or the watchdog e-stops.
#[cfg(feature = "socketcan")]
fn run_can(
    ifname: &str,
    odrive: Option<[u8; JOINTS]>,
    arm: bool,
    cfg: &LoopConfig,
    controller: &mut PdController<JOINTS>,
    watchdog: &mut Watchdog<JOINTS>,
    setpoints: &mut impl SetpointSource<JOINTS>,
) -> Run {
    use quantum_control_core::can::socket::SocketBus;
    use quantum_control_core::can::{ControlMode, FrameBus, GenericV1, ODrive};

    let Some(nodes) = odrive else {
        return run_over(
            ifname, GenericV1, None, cfg, controller, watchdog, setpoints,
        );
    };
    let codec = ODrive::new(nodes).unwrap_or_else(|e| panic!("--odrive: {e}"));
    if arm {
        let mut bus = SocketBus::open(ifname, &[]).unwrap_or_else(|e| panic!("open {ifname}: {e}"));
        for joint in 0..JOINTS {
            for frame in codec.arm_frames(joint, ControlMode::Torque) {
                bus.send(&frame).expect("send arm frame");
            }
        }
        // Let each axis's next heartbeat report the new state before the loop starts judging it.
        std::thread::sleep(Duration::from_millis(500));
    }
    // Three and a half default heartbeat periods: a silent drive e-stops even while its estimates keep coming.
    let health = Some(Duration::from_millis(350));
    run_over(ifname, codec, health, cfg, controller, watchdog, setpoints)
}

#[cfg(feature = "socketcan")]
fn run_over<C: quantum_control_core::can::JointCodec + Copy>(
    ifname: &str,
    codec: C,
    health_timeout: Option<Duration>,
    cfg: &LoopConfig,
    controller: &mut PdController<JOINTS>,
    watchdog: &mut Watchdog<JOINTS>,
    setpoints: &mut impl SetpointSource<JOINTS>,
) -> Run {
    use quantum_control_core::can::socket::{RxFilter, SocketBus};
    use quantum_control_core::can::{CanMotor, CanSensor};

    let open = |filters: &[RxFilter]| {
        SocketBus::open(ifname, filters).unwrap_or_else(|e| panic!("open {ifname}: {e}"))
    };
    let filters: Vec<RxFilter> = codec
        .feedback_filters()
        .into_iter()
        .map(|(id, mask)| RxFilter { id, mask })
        .collect();
    // The motor socket only transmits.
    let mut sensor = CanSensor::<_, _, JOINTS>::new(open(&filters), codec, cfg.period() / 4);
    if let Some(timeout) = health_timeout {
        sensor = sensor.with_health_timeout(timeout);
    }
    let mut motor = CanMotor::<_, _, JOINTS>::new(open(&[]), codec);
    run_loop(
        cfg,
        &mut sensor,
        &mut motor,
        controller,
        watchdog,
        setpoints,
        &StopFlag::new(),
    )
}

#[cfg(not(feature = "socketcan"))]
fn run_can(
    _: &str,
    _: Option<[u8; JOINTS]>,
    _: bool,
    _: &LoopConfig,
    _: &mut PdController<JOINTS>,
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

/// `--rt` asks for real-time mode: SCHED_FIFO `--rt-prio` (default 80), pinned to `--rt-cpu` (default: the last allowed CPU).
fn rt_config(args: &[String]) -> Option<RtConfig> {
    args.iter().any(|a| a == "--rt").then(|| RtConfig {
        priority: arg(args, "--rt-prio").map_or(80, |v| v.parse().expect("--rt-prio")),
        cpu: arg(args, "--rt-cpu")
            .map(|v| v.parse().expect("--rt-cpu"))
            .or_else(rt::default_cpu),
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
    let want_telemetry = args.iter().any(|a| a == "--telemetry");
    let jsonl = arg(&args, "--jsonl");
    let can_if = arg(&args, "--can");
    let odrive = arg(&args, "--odrive").map(|v| parse_nodes(&v));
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
    let mut controller = PdController::<JOINTS>::uniform(4.0, 0.4);
    let mut watchdog = Watchdog::<JOINTS>::new(safety);

    // Step target: joints move to [1.0, -0.5, 0.25] rad after 0.2 s.
    let mut setpoints = |t: Duration| {
        if t.as_secs_f64() < 0.2 {
            [0.0; JOINTS]
        } else {
            [1.0, -0.5, 0.25]
        }
    };

    let collector = if want_telemetry {
        Some(telemetry::spawn_collector())
    } else {
        None
    };
    let cfg = LoopConfig {
        hz,
        duration: Duration::from_secs_f64(seconds),
        spin_tail: Duration::from_micros(spin_us),
        absolute_sleep: rt.is_some(),
        cpu_time: args.iter().any(|a| a == "--cpu-time"),
        run_after_estop: true,
        telemetry: collector.as_ref().map(|(tx, _)| tx.clone()),
    };

    // After the telemetry thread exists, so only the loop thread is real-time.
    if let Some(cfg) = rt {
        println!("rt            : {}", rt::enter(&cfg));
    }
    println!("quantum-control-core demo: {hz} Hz for {seconds} s, {JOINTS} joints, spin tail {spin_us} us");
    let (report, last_cmd, last_pos) = match can_if {
        Some(ifname) => run_can(
            &ifname,
            odrive,
            odrive_arm,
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
            "telemetry (tokio) : received {} samples, max jitter {:.1} us, estop seen {}",
            s.received, s.max_jitter_us, s.estop_seen
        );
    }
}
