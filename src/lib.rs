//! Fixed-rate sense, control, safety, actuate loop behind hardware traits, so one allocation-free hot path serves simulated and real robots alike.
//!
//! The loop runs `sense -> control -> safety filter -> actuate` at a fixed
//! rate (default 500 Hz) on a dedicated thread. Hardware sits behind the
//! [`SensorInput`] and [`MotorOutput`] traits, so simulated and real drivers
//! are interchangeable. A [`Watchdog`] clamps commands and latches an e-stop on
//! stale sensor data, I/O errors, non-finite commands or repeated deadline
//! misses.
//!
//! Where it sits (top = slow / non-real-time, bottom = fastest):
//!
//! ```text
//!  Policy / mission logic (planning, models)                    ~1-200 Hz
//!            |  semantic skills / action targets
//!  Command gateway (ownership, heartbeat, e-stop requests)      event driven
//!            |  setpoints: joint targets, force/torque targets
//!  THIS CRATE: fixed-rate loop  Sensor -> PD -> watchdog -> Motor
//!            |  MotorOutput trait  (SocketCAN in `can`; EtherCAT / serial later)
//!  Motor controllers / servos                                   drive firmware
//! ```
//!
//! # Example
//!
//! A simulated 1-joint plant under PD control for a quarter of a second:
//!
//! ```
//! use std::time::Duration;
//! use quantum_control_core::sim::{shared_plant, SharedMotor, SimSensor};
//! use quantum_control_core::{run_loop, LoopConfig, PdController, SafetyConfig, StopFlag, Watchdog};
//!
//! let plant = shared_plant::<1>(0.02, 0.05);
//! let mut motor = SharedMotor(plant.clone());
//! let mut sensor = SimSensor::new(plant);
//! let mut controller = PdController::<1>::uniform(4.0, 0.4);
//! let mut watchdog = Watchdog::<1>::new(SafetyConfig::default());
//! let mut setpoint = |_t: Duration| [1.0];
//! let cfg = LoopConfig { hz: 200.0, duration: Duration::from_millis(250), ..Default::default() };
//!
//! let (report, _last_command, last_position) =
//!     run_loop(&cfg, &mut sensor, &mut motor, &mut controller, &mut watchdog, &mut setpoint, &StopFlag::new());
//!
//! assert_eq!(report.stats.cycles, 50);
//! assert!(last_position.unwrap()[0] > 0.0, "the joint moved toward the target");
//! ```
//!
//! Everything here is `std`-only apart from the optional tokio telemetry task.

pub mod alerts;
pub mod bench;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod bench_check;
#[cfg(all(feature = "socketcan", target_os = "linux"))]
pub mod bringup;
pub mod calibration;
pub mod can;
pub mod clock;
pub mod commission;
pub mod controller;
pub mod events;
pub mod events_tap;
pub mod homing;
pub mod hostload;
pub mod loop_rt;
pub mod phase;
pub mod read_budget;
pub mod readiness;
pub mod report;
pub mod rt;
pub mod safety;
pub mod sim;
pub mod stats;
pub mod step;
pub mod supervisor;
pub mod telemetry;
pub mod traits;
pub mod trajectory;

pub use controller::{Controller, ModeController, PdController};
pub use loop_rt::{run_loop, run_loop_with, LoopConfig, LoopReport, SetpointSource, StopFlag};
pub use safety::{SafetyAction, SafetyConfig, SafetyState, Watchdog};
pub use sim::{SimMotor, SimSensor};
pub use stats::{LoopStats, StatsSummary};
pub use traits::{MotorOutput, Sample, SensorInput};
