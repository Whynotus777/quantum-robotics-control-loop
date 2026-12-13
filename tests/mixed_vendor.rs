//! Runs the real loop over a rig that mixes vendors across buses (ODrive on bus 0, CubeMars AK on bus 1, MyActuator RMD-X on bus 2), each bus answered by a drive speaking its own protocol, to prove one codec, one sensor and one motor serve all three.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::cubemars::{Gains, Range};
use quantum_control_core::can::mem::{MemBus, MemHub};
use quantum_control_core::can::myactuator::RMD_X8_NM_PER_A;
use quantum_control_core::can::{
    Ak, CanMotor, CanSensor, DriveMsg, DriveSide, FrameBus, JointFeedback, Mixed, ODrive, Rmd,
};
use quantum_control_core::safety::EstopReason;
use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};

const N: usize = 6;
const BUS_OF: [u8; N] = [0, 0, 1, 1, 2, 2];
const TARGET: [f64; N] = [0.3, -0.2, 0.25, -0.15, 0.2, -0.1];

type Rig = Mixed<ODrive<2>, Mixed<Ak<2>, Rmd<2>>>;

fn rig() -> Rig {
    let odrive = ODrive::new([1, 2]).unwrap();
    let ak = Ak::new([1, 2], Range::AK70_10, Gains::default()).unwrap();
    let rmd = Rmd::new([1, 2], RMD_X8_NM_PER_A, 0).unwrap();
    Mixed::new(odrive, 2, Mixed::new(ak, 2, rmd).unwrap()).unwrap()
}

/// One simulated drive per bus, all moving the same plant: a damped unit inertia stepped every millisecond.
fn spawn_drives(
    buses: [MemBus; 3],
    alive: Arc<AtomicBool>,
    silent_bus: Option<usize>,
    estops: Arc<AtomicU32>,
) -> thread::JoinHandle<()> {
    let sides: [Box<dyn DriveSide + Send>; 3] = [
        Box::new(ODrive::<2>::new([1, 2]).unwrap()),
        Box::new(Ak::<2>::new([1, 2], Range::AK70_10, Gains::default()).unwrap()),
        Box::new(Rmd::<2>::new([1, 2], RMD_X8_NM_PER_A, 0).unwrap()),
    ];
    thread::spawn(move || {
        let mut buses = buses;
        let (mut torque, mut pos, mut vel) = ([0.0f64; N], [0.0f64; N], [0.0f64; N]);
        let mut next = Instant::now();
        while alive.load(Ordering::SeqCst) {
            for (b, (bus, side)) in buses.iter_mut().zip(&sides).enumerate() {
                while let Some(frame) = bus.recv(Duration::ZERO).unwrap() {
                    match side.decode_host(&frame) {
                        Some(DriveMsg::Command(j, c)) => torque[2 * b + j] = c.torque_nm,
                        Some(DriveMsg::Estop(_)) => {
                            estops.fetch_or(1 << b, Ordering::SeqCst);
                        }
                        None => {}
                    }
                }
            }
            for j in 0..N {
                vel[j] += (torque[j] - 0.5 * vel[j]) * 1e-3;
                pos[j] += vel[j] * 1e-3;
            }
            for (b, (bus, side)) in buses.iter_mut().zip(&sides).enumerate() {
                if silent_bus == Some(b) {
                    continue;
                }
                for j in 0..2 {
                    let k = 2 * b + j;
                    let fb = JointFeedback {
                        position_rad: pos[k],
                        velocity_rad_s: vel[k],
                        torque_nm: torque[k],
                    };
                    bus.send(&side.encode_feedback(j, &fb)).unwrap();
                }
            }
            next += Duration::from_millis(1);
            thread::sleep(next.saturating_duration_since(Instant::now()));
        }
    })
}

fn run(silent_bus: Option<usize>) -> (Option<EstopReason>, u32) {
    let hub = MemHub::new();
    let host = |b| hub.endpoint_on(b);
    let mut sensor = CanSensor::<_, _, N>::sharded(
        vec![host(0), host(1), host(2)],
        rig(),
        Duration::from_millis(5),
    );
    let mut motor = CanMotor::<_, _, N>::sharded(vec![host(0), host(1), host(2)], BUS_OF, rig());
    let (alive, estops) = (Arc::new(AtomicBool::new(true)), Arc::new(AtomicU32::new(0)));
    let drives = spawn_drives(
        [hub.endpoint_on(0), hub.endpoint_on(1), hub.endpoint_on(2)],
        alive.clone(),
        silent_bus,
        estops.clone(),
    );
    let cfg = LoopConfig {
        hz: 200.0,
        duration: Duration::from_millis(600),
        ..Default::default()
    };
    let mut watchdog = Watchdog::<N>::new(SafetyConfig {
        sensor_timeout: Duration::from_millis(50),
        max_consecutive_overruns: 1_000_000,
        ..Default::default()
    });
    let (report, _, _) = run_loop(
        &cfg,
        &mut sensor,
        &mut motor,
        &mut PdController::<N>::uniform(4.0, 0.4),
        &mut watchdog,
        &mut |_| TARGET,
        &StopFlag::new(),
    );
    alive.store(false, Ordering::SeqCst);
    drives.join().unwrap();
    (report.estop_reason, estops.load(Ordering::SeqCst))
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn one_loop_drives_three_vendors_on_three_buses() {
    let (reason, estops) = run(None);
    assert_eq!((reason, estops), (None, 0));
}

#[test]
#[ignore = "wall-clock: runs in the real-time job"]
fn a_silent_vendor_bus_trips_the_estop_and_every_vendor_receives_its_own_estop_frame() {
    let (reason, estops) = run(Some(2));
    assert!(
        matches!(
            reason,
            Some(EstopReason::SensorError | EstopReason::StaleSensor)
        ),
        "{reason:?}"
    );
    assert_eq!(
        estops, 0b111,
        "each bus's drive must hear its vendor's e-stop"
    );
}

#[test]
fn codecs_that_claim_the_same_frame_ids_cannot_be_mixed() {
    // ODrive node 0 owns ids 0x01 and 0x09, which AK driver id 1 also claims.
    let odrive = ODrive::<1>::new([0]).unwrap();
    let ak = Ak::<1>::new([1], Range::AK70_10, Gains::default()).unwrap();
    assert!(Mixed::new(odrive, 1, ak).is_err());
}
