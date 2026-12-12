//! Quantum Robotics hard real-time control-loop core (skeleton).
//!
//! Layers (top = slow / non-real-time, bottom = hard real-time):
//!
//! ```text
//!  VLM / VLA / mission logic (Python: quantum-drone-ai ai/physical_ai/*)   ~1-200 Hz
//!            |  semantic skills / action targets (never raw motor commands)
//!  Operator gateway + safety ownership (operator_gateway/*)               event driven
//!            |  setpoints: joint targets, force/torque targets
//!  THIS CRATE: fixed-rate loop  Sensor -> PD -> watchdog -> Motor          50-1000 Hz
//!            |  MotorOutput trait  (CAN / EtherCAT / serial drivers later)
//!  Motor controllers / servos                                             drive firmware
//! ```
//!
//! Everything here is `std`-only apart from the optional tokio telemetry task.

pub mod controller;
pub mod loop_rt;
pub mod safety;
pub mod sim;
pub mod stats;
pub mod telemetry;
pub mod traits;

pub use controller::{Controller, PdController};
pub use loop_rt::{run_loop, LoopConfig, LoopReport, SetpointSource, StopFlag};
pub use safety::{SafetyAction, SafetyConfig, SafetyState, Watchdog};
pub use sim::{SimMotor, SimSensor};
pub use stats::{LoopStats, StatsSummary};
pub use traits::{MotorOutput, Sample, SensorInput};
