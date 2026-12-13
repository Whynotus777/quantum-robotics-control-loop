//! A counting global allocator proves that following a through-waypoint trajectory makes zero heap allocations per cycle, including the cycles that log tracking records and the one that logs a breach, in all three joint modes.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::time::{Duration, Instant};

use quantum_control_core::can::ControlMode;
use quantum_control_core::events::spawn_logger;
use quantum_control_core::events_tap::{Shared, Watch};
use quantum_control_core::traits::Sample;
use quantum_control_core::trajectory::{Follower, JointLimits, Plan, Tuning, Waypoint};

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

#[test]
fn following_a_plan_allocates_nothing_per_cycle() {
    let limits = JointLimits {
        min_rad: -3.0,
        max_rad: 3.0,
        velocity_rad_s: 2.0,
        accel_rad_s2: 5.0,
        jerk_rad_s3: 50.0,
    };
    let route: Vec<_> = (1..=4)
        .map(|i| Waypoint {
            t_s: f64::from(i),
            position: [0.2 * f64::from(i % 2), 0.1, -0.2 * f64::from(i % 2)],
        })
        .collect();
    let plan = Plan::through(&[limits; 3], [0.0; 3], &route).unwrap();
    let (sink, logger) = spawn_logger(std::io::sink(), 1 << 16);
    let shared = Shared::<3>::new(sink, Watch::default());
    let tuning = Tuning {
        kp: 5.0,
        kd: 0.5,
        inertia_kg_m2: 0.02,
        breach_rad: 0.05,
    };
    let modes = [
        ControlMode::Position,
        ControlMode::Velocity,
        ControlMode::Torque,
    ];
    let mut follower = Follower::new(plan, modes, [tuning; 3], shared, 10);
    let t0 = Instant::now();
    let before = ALLOCATIONS.with(Cell::get);
    // The measured joints sit still, so the error grows past the breach limit during the run.
    for k in 0..5000u64 {
        let s = Sample::new([0.0; 3], [0.0; 3], t0 + Duration::from_millis(k), k);
        let _ = follower.step(&s);
    }
    let allocated = ALLOCATIONS.with(Cell::get) - before;
    drop(follower);
    logger.join().unwrap();
    assert_eq!(allocated, 0, "heap allocations in 5000 cycles");
}
