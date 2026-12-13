//! A counting global allocator that proves the loop tick makes zero heap allocations in steady state, on the simulated plant, through the ODrive codec and bus, and with telemetry attached, so allocation-freedom is a tested property instead of a comment.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::time::Duration;

use quantum_control_core::can::detection::Detection;
use quantum_control_core::can::driver::FaultPolicy;
use quantum_control_core::can::scenarios::{Rig, RigConfig};
use quantum_control_core::can::sim_odrive::SimOdriveConfig;
use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
use quantum_control_core::telemetry;
use quantum_control_core::traits::{IoError, Sample, SensorInput};
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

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
    let mut sensor = Probe::new(SimSensor::new(plant.clone()), 400);
    run_loop(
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
    let rig = Rig::<1>::new(1.0, SimOdriveConfig::default());
    let (cfg, mut controller) = (config(500.0, 1000), rig.controller());
    let Rig {
        node,
        sensor,
        mut motor,
        ..
    } = rig;
    let mut sensor = Probe::new(sensor, 1000);
    run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut controller,
        &mut lenient(),
        &mut |_| [1.0],
        &StopFlag::new(),
    );
    drop(node);
    assert_silent(&sensor, 1000, "ODrive codec over the in-memory bus");
}

#[test]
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

/// FAST periods with long tolerances: these tests measure allocations, not detection speed, so a descheduled drive thread must not end the run.
fn patient() -> Detection {
    Detection {
        estimate_tolerance: 3.5,
        heartbeat_tolerance: 3.5,
        ..Detection::FAST
    }
}

/// Twelve axes on one bus under per-group isolation with fast detection, and an estimate feed that dies mid-run, so the
/// ticks that detect, contain and e-stop the faulted group are inside what is measured.
#[test]
fn a_twelve_axis_tick_through_fault_detection_and_isolation_allocates_nothing() {
    let rig = Rig::<12>::build(RigConfig {
        loop_hz: 160.0,
        detection: Detection {
            heartbeat_period: Duration::from_millis(10),
            ..patient()
        },
        policy: FaultPolicy::AxisGroups([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1]),
        ..Default::default()
    })
    .expect("12 axes at 160 Hz fit 1 Mbit/s");
    let (cfg, mut controller) = (config(160.0, 480), rig.controller());
    let Rig {
        node,
        sensor,
        mut motor,
        faults,
        ..
    } = rig;
    let mut sensor = Probe::new(sensor, 480);
    let report = std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_secs(1));
            node.mute_estimates(0, true);
        });
        run_loop(
            &cfg,
            &mut sensor,
            &mut motor,
            &mut controller,
            &mut lenient(),
            &mut |_| [1.0; 12],
            &StopFlag::new(),
        )
        .0
    });
    assert_eq!(
        faults.mask(),
        0b11_1111,
        "the faulted group was isolated during the measured ticks"
    );
    assert!(
        report.estop_reason.is_none(),
        "the other group kept running"
    );
    assert_silent(
        &sensor,
        480,
        "12 axes through fault detection and isolation",
    );
}

/// 24 axes sharded over four buses at 500 Hz with fast detection, one group per bus, and one bus's estimate feed dying mid-run, so the multi-bus read and the per-bus isolation are inside what is measured.
#[test]
fn a_twenty_four_axis_tick_over_four_buses_allocates_nothing() {
    let rig = Rig::<24>::build(RigConfig {
        buses: 4,
        detection: patient(),
        policy: FaultPolicy::AxisGroups(std::array::from_fn(|i| (i / 6) as u8)),
        ..Default::default()
    })
    .expect("6 axes per bus fit 1 Mbit/s");
    let (cfg, mut controller) = (config(500.0, 1500), rig.controller());
    let Rig {
        node,
        sensor,
        mut motor,
        faults,
        ..
    } = rig;
    let mut sensor = Probe::new(sensor, 1500);
    let report = std::thread::scope(|s| {
        s.spawn(|| {
            std::thread::sleep(Duration::from_secs(2));
            node.mute_estimates(0, true);
        });
        run_loop(
            &cfg,
            &mut sensor,
            &mut motor,
            &mut controller,
            &mut lenient(),
            &mut |_| [1.0; 24],
            &StopFlag::new(),
        )
        .0
    });
    assert_eq!(
        faults.mask() & 0b11_1111,
        0b11_1111,
        "bus 0's group was isolated"
    );
    assert!(
        report.estop_reason.is_none(),
        "the other buses kept running"
    );
    assert_silent(&sensor, 1500, "24 axes over 4 buses");
}
