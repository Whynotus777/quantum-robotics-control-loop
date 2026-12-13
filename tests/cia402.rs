//! The CiA 402 driver on the stepped bus against a simulated CANopen servo: confirmed SDO configuration, NMT start, the power state machine, CSP, CSV and CST driven by SYNC, a latched fault and its reset, the e-stop and the sensor watchdog, plus the layout vendor and the scan's identity read.

use std::time::Duration;

use quantum_control_core::can::bus_load::BusBudget;
use quantum_control_core::can::cia402::{configure, read_object, Cia402, ConfigError, IDENTITY};
use quantum_control_core::can::layout::Layout;
use quantum_control_core::can::scan::{scan, Finding};
use quantum_control_core::can::scenarios::MAX_BUS_UTILISATION;
use quantum_control_core::can::sim_cia402::{SimCia402, State};
use quantum_control_core::can::stepped::{StepBus, StepWorld};
use quantum_control_core::can::{CanMotor, CanSensor, ControlMode, FrameBus, JointCodec};
use quantum_control_core::clock::Clock;
use quantum_control_core::traits::{MotorOutput, SensorInput};

const MS: Duration = Duration::from_millis(1);
const RATED_NM: f64 = 5.0;

struct Rig {
    world: StepWorld<1>,
    sim: SimCia402<1>,
    codec: Cia402<1>,
    sensor: CanSensor<StepBus<1>, Cia402<1>, 1>,
    motor: CanMotor<StepBus<1>, Cia402<1>, 1>,
    velocity: f64,
    position: f64,
    torque: f64,
}

/// A configured, NMT-started drive on node 1 in `mode`, with the host's sensor and motor halves on the stepped bus.
fn rig(mode: ControlMode) -> Rig {
    let sim = SimCia402::new([1], RATED_NM);
    let world = StepWorld::<1>::new(Box::new(sim.clone()));
    let codec = Cia402::new([1], RATED_NM).unwrap();
    let mut setup = world.endpoint(true);
    configure(&mut setup, 1, mode, 20 * MS).expect("configure");
    for f in codec.arm(0, mode) {
        setup.send(&f).unwrap();
    }
    drop(setup);
    Rig {
        sensor: CanSensor::new(world.endpoint(true), codec.clone(), 20 * MS),
        motor: CanMotor::new(world.endpoint(false), codec.clone()).with_modes([mode]),
        world,
        sim,
        codec,
        velocity: 0.0,
        position: 0.0,
        torque: 0.0,
    }
}

impl Rig {
    /// One 1 ms cycle: the command and SYNC go out, the drive steps, the sensor reads what came back.
    fn cycle(&mut self, value: f64) -> Result<(), quantum_control_core::traits::IoError> {
        self.motor.write(&[value])?;
        self.world
            .sleep_until(self.world.now() + MS, Duration::ZERO);
        let s = self.sensor.read()?;
        (self.position, self.velocity) = (s.values[0], s.velocities[0]);
        self.torque = s.torques[0];
        Ok(())
    }

    fn run(&mut self, value: f64, cycles: usize) {
        for _ in 0..cycles {
            let _ = self.cycle(value);
        }
    }
}

#[test]
fn the_host_walks_the_power_state_machine_up_to_operation_enabled() {
    let mut r = rig(ControlMode::Torque);
    let mut seen = vec![r.sim.state(0)];
    for _ in 0..20 {
        let _ = r.cycle(0.0);
        if seen.last() != Some(&r.sim.state(0)) {
            seen.push(r.sim.state(0));
        }
    }
    assert_eq!(
        seen,
        [
            State::SwitchOnDisabled,
            State::ReadyToSwitchOn,
            State::SwitchedOn,
            State::OperationEnabled
        ]
    );
}

#[test]
fn nothing_moves_before_nmt_start() {
    let sim = SimCia402::new([1], RATED_NM);
    let world = StepWorld::<1>::new(Box::new(sim.clone()));
    let codec = Cia402::new([1], RATED_NM).unwrap();
    let mut motor = CanMotor::new(world.endpoint(false), codec).with_modes([ControlMode::Torque]);
    for _ in 0..20 {
        motor.write(&[1.0]).unwrap();
        world.sleep_until(world.now() + MS, Duration::ZERO);
    }
    assert!(!sim.operational(0));
    assert_eq!(sim.state(0), State::SwitchOnDisabled);
}

#[test]
fn cst_applies_the_commanded_torque() {
    let mut r = rig(ControlMode::Torque);
    r.run(1.0, 200);
    assert!((r.torque - 1.0).abs() < 0.02, "torque {}", r.torque);
    assert!(r.velocity > 1.0, "velocity {}", r.velocity);
}

#[test]
fn csv_tracks_a_velocity() {
    let mut r = rig(ControlMode::Velocity);
    r.run(1.0, 1500);
    assert!((r.velocity - 1.0).abs() < 0.15, "velocity {}", r.velocity);
}

#[test]
fn csp_tracks_a_position() {
    let mut r = rig(ControlMode::Position);
    r.run(0.5, 1500);
    assert!((r.position - 0.5).abs() < 0.03, "position {}", r.position);
}

#[test]
fn a_fault_latches_until_the_cause_is_cleared_and_a_reset_is_sent() {
    let mut r = rig(ControlMode::Velocity);
    r.run(1.0, 800);
    assert_eq!(r.sim.state(0), State::OperationEnabled);
    r.sim.inject_fault(0);
    for _ in 0..300 {
        assert!(
            r.cycle(1.0).is_err(),
            "the sensor reports the fault every cycle"
        );
    }
    assert_eq!(
        r.sim.state(0),
        State::Fault,
        "the host does not reset a fault itself"
    );

    let mut bus = r.world.endpoint(false);
    bus.send(&r.codec.fault_reset(0)).unwrap();
    r.run(1.0, 5);
    assert_eq!(
        r.sim.state(0),
        State::Fault,
        "a reset does not clear a cause that persists"
    );

    r.sim.clear_fault_cause(0);
    r.run(1.0, 2); // the host sends controlword 0 while faulted: the reset edge needs it
    bus.send(&r.codec.fault_reset(0)).unwrap();
    r.run(1.0, 800);
    assert_eq!(r.sim.state(0), State::OperationEnabled);
    assert!((r.velocity - 1.0).abs() < 0.15, "velocity {}", r.velocity);
}

#[test]
fn the_estop_disables_voltage_at_once_latches_and_rearming_walks_back_up() {
    let mut r = rig(ControlMode::Velocity);
    r.run(2.0, 800);
    assert_eq!(r.sim.state(0), State::OperationEnabled);
    r.motor.emergency_stop().unwrap();
    r.motor.emergency_stop().unwrap(); // idempotent
    r.world.sleep_until(r.world.now() + 3 * MS, Duration::ZERO);
    assert_eq!(r.sim.state(0), State::SwitchOnDisabled);
    assert_eq!(r.motor.write(&[2.0]).unwrap_err().kind, "e-stopped");
    r.motor.rearm();
    r.run(2.0, 800);
    assert_eq!(r.sim.state(0), State::OperationEnabled);
}

#[test]
fn without_sync_the_sensor_times_out() {
    let mut r = rig(ControlMode::Torque);
    r.run(0.0, 20);
    let fresh = r.sensor.read().unwrap();
    // The host stops cycling: no SYNC, no TPDOs, so the sample stops advancing and ages.
    r.world.sleep_until(r.world.now() + 50 * MS, Duration::ZERO);
    let stale = r.sensor.read().unwrap();
    assert_eq!(stale.sequence, fresh.sequence);
    assert!(r.world.now() - stale.captured_at >= 40 * MS);
}

#[test]
fn configuration_writes_the_mapping_and_mode_and_refuses_what_the_drive_refuses() {
    let r = rig(ControlMode::Position);
    assert_eq!(r.sim.object(0, 0x6060, 0), Some(8));
    assert_eq!(r.sim.object(0, 0x1600, 2), Some(0x607A_0020));
    assert_eq!(r.sim.object(0, 0x1400, 2), Some(255));
    assert_eq!(r.sim.object(0, 0x1A00, 0), Some(3));
    assert_eq!(r.sim.object(0, 0x1801, 2), Some(1));

    let mut bus = r.world.endpoint(true);
    assert_eq!(read_object(&mut bus, 1, IDENTITY, 2, 20 * MS), Ok(0x402));
    assert_eq!(
        read_object(&mut bus, 1, 0x2222, 0, 20 * MS),
        Err(ConfigError::Aborted {
            index: 0x2222,
            sub: 0,
            code: 0x0602_0000
        })
    );
    let silent = StepWorld::<1>::new(Box::new(SimCia402::new([2], RATED_NM)));
    assert_eq!(
        configure(&mut silent.endpoint(true), 1, ControlMode::Torque, 5 * MS),
        Err(ConfigError::NoReply {
            index: 0x6060,
            sub: 0
        })
    );
}

const BUDGET: BusBudget = BusBudget::new(1_000_000, MAX_BUS_UTILISATION);

fn layout(joints: &[&str]) -> Layout {
    let mut text = String::from("layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\n");
    for (i, j) in joints.iter().enumerate() {
        text += &format!("joint {i} {j} bus=0 hz=500\n");
    }
    Layout::parse(&text).expect("layout")
}

#[test]
fn the_cia402_vendor_loads_and_costs_bus_time_and_a_bad_node_id_is_refused() {
    let l = layout(&["cia402 id=3 mode=position", "cia402 id=4 mode=velocity"]);
    let plan = l.validate().unwrap();
    assert!(plan.buses[0].load.utilisation > 0.0);
    let bad = "layout 2\nloop_hz 500\ndetection fast\nbus 0 classic 1000000\njoint 0 cia402 id=200 mode=position bus=0 hz=500\n";
    assert!(Layout::parse(bad).is_err());
}

#[test]
fn the_scan_reads_the_identity_object_by_sdo_and_flags_a_node_that_is_not_a_drive() {
    let l = layout(&["cia402 id=3 mode=position"]);
    let identity = [0x0000_0A11, 0x402, 0x0001_0002, 77];
    let sim = SimCia402::new([3], RATED_NM).with_identity(identity);
    let world = StepWorld::<1>::new(Box::new(sim));
    let r = scan(&mut world.endpoint(true), &l.joints, BUDGET, 100 * MS).unwrap();
    let n = &r.nodes[0];
    assert_eq!((n.vendor, n.id), ("cia402", 3));
    assert_eq!(n.identity.profile(), Some(402));
    assert_eq!(
        [
            n.identity.vendor_id,
            n.identity.product_code,
            n.identity.revision,
            n.identity.serial
        ],
        identity.map(Some)
    );
    assert!(r.matches(), "{:?}", r.findings);
    assert!(r.to_json().contains("\"serial\":77"));

    let plc = SimCia402::new([3], RATED_NM).with_device_type(0x0001_0191);
    let world = StepWorld::<1>::new(Box::new(plc));
    let r = scan(&mut world.endpoint(true), &l.joints, BUDGET, 100 * MS).unwrap();
    assert_eq!(
        r.findings,
        [Finding::NotCia402 {
            id: 3,
            device_type: 0x0001_0191
        }]
    );

    let none = StepWorld::<1>::new(Box::new(SimCia402::new([9], RATED_NM)));
    let r = scan(&mut none.endpoint(true), &l.joints, BUDGET, 100 * MS).unwrap();
    assert_eq!(
        r.findings,
        [Finding::Missing {
            vendor: "cia402",
            id: 3
        }]
    );
}
