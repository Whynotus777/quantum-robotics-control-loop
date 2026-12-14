//! Ignored end-to-end test of CiA 402 homing mode (object 0x6098) over a Linux virtual CAN interface against a simulated servo: a configured method homes the drive and the stage reports where it ended, and a drive that raises the homing error bit or does not know the method fails the stage. Run by scripts/run_vcan.sh.
#![cfg(all(feature = "socketcan", target_os = "linux"))]

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use quantum_control_core::can::cia402::Units;
use quantum_control_core::can::home_stage;
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::sim_cia402::SimCia402;
use quantum_control_core::can::sim_drive::SimDrive;
use quantum_control_core::can::socket::{RxFilter, SocketBus};

fn ifname() -> String {
    std::env::var("CAN_IF").unwrap_or_else(|_| "vcan0".into())
}

/// Runs the homing stage against a simulated servo, 'method' being the layout's home_method.
fn home(method: i32, setup: impl FnOnce(&SimCia402<1>)) -> Result<Vec<home_stage::Homed>, String> {
    let sim = SimCia402::new([1], [Units::new(5.0)]).with_home_at(0.25);
    setup(&sim);
    let mut bus = SocketBus::open(&ifname(), &[RxFilter { id: 0, mask: 0 }]).expect("drive side");
    let alive = Arc::new(AtomicBool::new(true));
    let drive = {
        let (alive, sim) = (alive.clone(), sim.clone());
        thread::spawn(move || {
            let mut d = SimDrive::<1>::new(Box::new(sim));
            let mut next = Instant::now();
            while alive.load(Ordering::SeqCst) {
                d.tick(&mut bus).expect("drive tick");
                next += Duration::from_millis(1);
                thread::sleep(next.saturating_duration_since(Instant::now()));
            }
        })
    };
    let layout = Layout::parse(&format!(
        "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=1 mode=position rated=5 bus=0 hz=500 home_method={method} home_timeout=2\n"
    ))
    .expect("layout");
    let result = home_stage::run(&ifname(), &layout, None);
    alive.store(false, Ordering::SeqCst);
    drive.join().unwrap();
    result
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_cia402_drive_homes_by_its_configured_method_and_reports_where_it_ended() {
    let homed = home(17, |_| {}).expect("homed");
    eprintln!("{}", homed[0].line());
    assert!((homed[0].position_rad - 0.25).abs() < 1e-3, "{homed:?}");
    assert_eq!(homed[0].method, "cia402 homing method 17");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_cia402_drive_that_raises_the_homing_error_fails_the_stage() {
    let e = home(17, |s| s.fail_homing(0, true)).expect_err("must fail");
    assert!(e.contains("homing error"), "{e}");
}

#[test]
#[ignore = "needs a vcan interface; run by scripts/run_vcan.sh"]
fn a_homing_method_the_drive_does_not_know_fails_the_stage() {
    let e = home(100, |_| {}).expect_err("must fail");
    assert!(e.contains("homing error"), "{e}");
}
