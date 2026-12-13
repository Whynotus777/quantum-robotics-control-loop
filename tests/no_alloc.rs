//! A counting global allocator on simulated time, so the result does not depend on host load, that proves the loop tick makes zero heap allocations in steady state, on the simulated plant, through the ODrive codec and bus, and with telemetry attached, so allocation-freedom is a tested property instead of a comment.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::time::Duration;

use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::FaultPolicy;
use quantum_control_core::can::scenarios::RigConfig;
use quantum_control_core::can::simrun::SimRig;
use quantum_control_core::can::simtime::Injection;
use quantum_control_core::clock::{Clock, VirtualClock};
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::telemetry;
use quantum_control_core::traits::{IoError, Sample, SensorInput};
use quantum_control_core::{
    run_loop, run_loop_with, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog,
};

thread_local! {
    // Const-initialised and drop-free, so touching it from inside the allocator never allocates.
    static ALLOCATIONS: Cell<u64> = const { Cell::new(0) };
}

struct Counting;

fn count() {
    ALLOCATIONS.with(|c| c.set(c.get() + 1));
}

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count();
        System.alloc(layout)
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count();
        System.alloc_zeroed(layout)
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        count();
        System.realloc(ptr, layout, new_size)
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        System.dealloc(ptr, layout)
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// Notes this thread's allocation count at the start of every tick (the sensor read is the tick's first step), into a buffer sized up front.
struct Probe<S> {
    inner: S,
    marks: Vec<u64>,
}

impl<S> Probe<S> {
    fn new(inner: S, ticks: usize) -> Self {
        Self {
            inner,
            marks: Vec::with_capacity(ticks + 8),
        }
    }

    /// Allocations made by each whole tick (wake-up, sense, control, safety, actuate, accounting) after `warmup` ticks.
    fn per_tick(&self, warmup: usize) -> Vec<u64> {
        self.marks
            .windows(2)
            .skip(warmup)
            .map(|w| w[1] - w[0])
            .collect()
    }
}

impl<S: SensorInput<N>, const N: usize> SensorInput<N> for Probe<S> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        self.marks.push(ALLOCATIONS.with(Cell::get));
        self.inner.read()
    }
}

fn config(hz: f64, ticks: usize) -> LoopConfig {
    LoopConfig {
        hz,
        duration: Duration::from_secs_f64(ticks as f64 / hz),
        run_after_estop: false,
        ..Default::default()
    }
}

fn lenient<const N: usize>() -> Watchdog<N> {
    Watchdog::new(SafetyConfig {
        sensor_timeout: Duration::from_secs(1),
        max_consecutive_overruns: u64::MAX,
        ..Default::default()
    })
}

fn assert_silent(probe: &Probe<impl Sized>, ticks: usize, what: &str) {
    let per_tick = probe.per_tick(50);
    assert!(
        per_tick.len() >= ticks - 100,
        "{what}: only {} ticks measured",
        per_tick.len()
    );
    let total: u64 = per_tick.iter().sum();
    assert_eq!(
        total,
        0,
        "{what}: {total} allocations over {} steady-state ticks, in {} of them",
        per_tick.len(),
        per_tick.iter().filter(|&&n| n > 0).count()
    );
}

#[test]
fn a_tick_on_the_simulated_plant_allocates_nothing() {
    let plant = shared_plant::<1>(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let mut sensor = Probe::new(SimSensor::new(plant.clone()), 400);
    run_loop_with(
        &clock,
        &config(1000.0, 400),
        &mut sensor,
        &mut SharedMotor(plant),
        &mut PdController::<1>::uniform(4.0, 0.4),
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    assert_silent(&sensor, 400, "sim plant");
}

#[test]
fn a_tick_through_the_odrive_codec_and_bus_allocates_nothing() {
    let mut rig = SimRig::<1>::build(RigConfig::default(), 1).expect("fits");
    let (cfg, mut controller, world) = (config(500.0, 1000), rig.controller(), rig.world.clone());
    let mut sensor = Probe::new(rig.sensor, 1000);
    run_loop_with(
        &world,
        &cfg,
        &mut sensor,
        &mut rig.motor,
        &mut controller,
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    assert_silent(&sensor, 1000, "ODrive codec over the simulated bus");
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_tick_with_telemetry_attached_allocates_nothing() {
    let (tx, collector) = telemetry::spawn_collector();
    let plant = shared_plant::<1>(0.02, 0.05);
    let mut sensor = Probe::new(SimSensor::new(plant.clone()), 1500);
    let cfg = LoopConfig {
        telemetry: Some(tx),
        ..config(1000.0, 1500)
    };
    run_loop(
        &cfg,
        &mut sensor,
        &mut SharedMotor(plant),
        &mut PdController::<1>::uniform(4.0, 0.4),
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    drop(cfg);
    assert!(collector.join().unwrap().received > 0, "telemetry flowed");
    assert_silent(&sensor, 1500, "telemetry hand-off");
}

/// Twelve axes on one bus under per-group isolation with fast detection, and an estimate feed that dies a second in, so the
/// ticks that detect, contain and e-stop the faulted group are inside what is measured.
#[test]
fn a_twelve_axis_tick_through_fault_detection_and_isolation_allocates_nothing() {
    isolating::<12>(
        RigConfig {
            loop_hz: 160.0,
            detection: Detection {
                heartbeat_period: Duration::from_millis(10),
                ..Detection::FAST
            },
            policy: FaultPolicy::AxisGroups([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1]),
            ..Default::default()
        },
        160.0,
        480,
        0b11_1111,
        "12 axes through fault detection and isolation",
    );
}

/// 24 axes sharded over four buses at 500 Hz with fast detection, one group per bus, and one bus's estimate feed dying two seconds in, so the multi-bus read and the per-bus isolation are inside what is measured.
#[test]
fn a_twenty_four_axis_tick_over_four_buses_allocates_nothing() {
    isolating::<24>(
        RigConfig {
            buses: 4,
            policy: FaultPolicy::AxisGroups(std::array::from_fn(|i| (i / 6) as u8)),
            ..Default::default()
        },
        500.0,
        1500,
        0b11_1111,
        "24 axes over 4 buses",
    );
}

/// Runs the loop on simulated time with axis 0's estimates muted a third of the way in, and checks that the group in `mask` was isolated while the rest kept running and no tick allocated.
fn isolating<const N: usize>(cfg: RigConfig<N>, hz: f64, ticks: usize, mask: u64, what: &str) {
    let mut rig = SimRig::<N>::build(cfg, 1).expect("fits");
    let world = rig.world.clone();
    let fault_at = world.now() + Duration::from_secs_f64(ticks as f64 / hz / 3.0);
    world.schedule(fault_at, 0, Injection::MuteEstimates);
    let (cfg, mut controller) = (config(hz, ticks), rig.controller());
    let mut sensor = Probe::new(rig.sensor, ticks);
    let report = run_loop_with(
        &world,
        &cfg,
        &mut sensor,
        &mut rig.motor,
        &mut controller,
        &mut lenient(),
        &mut |_| [1.0; N],
        &StopFlag::new(),
    )
    .0;
    assert_eq!(
        rig.faults.mask() & mask,
        mask,
        "{what}: the faulted group was isolated during the measured ticks"
    );
    assert!(
        report.estop_reason.is_none(),
        "{what}: the other axes kept running"
    );
    assert_silent(&sensor, ticks, what);
}

/// The event log attached to the loop through the sensor and motor wrappers: emitting records must not allocate on the control thread.
#[test]
fn a_tick_with_the_event_log_attached_allocates_nothing() {
    use quantum_control_core::can::Observation;
    use quantum_control_core::events::spawn_logger;
    use quantum_control_core::events_tap::{ObservedMotor, ObservedSensor, Shared, Tapped, Watch};

    let (sink, logger) = spawn_logger(std::io::sink(), 4096);
    let shared = Shared::<1>::new(
        sink.clone(),
        Watch {
            telemetry_every: 10,
            ..Watch::default()
        },
    );
    let plant = shared_plant::<1>(0.02, 0.05);
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let observed = ObservedSensor::new(
        SimSensor::new(plant.clone()),
        shared.clone(),
        |_: &mut SimSensor<1>, _: &mut [Observation; 64]| Tapped::default(),
    );
    let mut sensor = Probe::new(observed, 1500);
    let mut motor = ObservedMotor::new(SharedMotor(plant), shared);
    run_loop_with(
        &clock,
        &config(1000.0, 1500),
        &mut sensor,
        &mut motor,
        &mut PdController::<1>::uniform(4.0, 0.4),
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    drop(sink);
    drop(sensor);
    drop(motor);
    let summary = logger.join().unwrap();
    assert!(
        summary.written > 100,
        "the log received records: {summary:?}"
    );
    assert_eq!(summary.dropped, 0);
}

/// The safe stop engaged mid-run: a joint driven into a known hard stop trips it, and the ticks that detect, log and ramp must allocate nothing either.
#[test]
fn a_tick_through_a_hard_stop_trip_and_the_safe_stop_ramp_allocates_nothing() {
    use quantum_control_core::can::{ControlMode, Observation};
    use quantum_control_core::events::spawn_logger;
    use quantum_control_core::events_tap::{ObservedMotor, ObservedSensor, Shared, Tapped, Watch};
    use quantum_control_core::supervisor::Limits;

    let (sink, logger) = spawn_logger(std::io::sink(), 4096);
    let stops = [(-1.0, 0.3)];
    let shared = Shared::<1>::with_stops(
        sink.clone(),
        Watch {
            push_nm: 0.3,
            ..Watch::default()
        },
        stops,
    );
    let plant = shared_plant::<1>(0.02, 0.05);
    plant.lock().unwrap().stops = stops;
    let clock = VirtualClock::new();
    plant.lock().unwrap().follow_clock(clock.shared());
    let observed = ObservedSensor::new(
        SimSensor::new(plant.clone()),
        shared.clone(),
        |_: &mut SimSensor<1>, _: &mut [Observation; 64]| Tapped::default(),
    );
    let mut sensor = Probe::new(observed, 1500);
    let limits = Limits {
        decel_rad_s2: [5.0],
        modes: [ControlMode::Torque],
        inertia_kg_m2: [0.02],
        period_s: 1e-3,
    };
    let mut motor = ObservedMotor::new(SharedMotor(plant), shared.clone())
        .with_safe_stop(limits)
        .unwrap();
    run_loop_with(
        &clock,
        &config(1000.0, 1500),
        &mut sensor,
        &mut motor,
        &mut PdController::<1>::uniform(4.0, 0.4),
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    assert!(
        shared.tripped().is_some(),
        "the hard stop tripped the safe stop"
    );
    assert_silent(&sensor, 1500, "hard stop trip and safe stop ramp");
    drop((sink, sensor, motor, shared));
    logger.join().unwrap();
}
