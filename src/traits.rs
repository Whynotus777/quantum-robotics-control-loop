//! Hardware-abstraction traits with fixed-size samples, so one loop drives simulated or real devices with no heap traffic or dynamic dispatch per cycle.
//!
//! Real drivers (CAN, EtherCAT, serial, SPI) and the simulator implement the same traits.

use std::time::Instant;

/// One sensor reading with a capture timestamp (monotonic clock).
#[derive(Debug, Clone, Copy)]
pub struct Sample<const N: usize> {
    /// Joint positions (rad) or other measured state, fixed-size to avoid allocation.
    pub values: [f64; N],
    /// Measured velocities (rad/s). May be estimated by the driver.
    pub velocities: [f64; N],
    /// When the sample was captured.
    pub captured_at: Instant,
    /// Monotonic sequence number from the sensor; unchanged means "no new data".
    pub sequence: u64,
    /// Measured joint torque (N m) where the device reports it; NaN where it does not.
    pub torques: [f64; N],
}

impl<const N: usize> Sample<N> {
    /// A sample without torque readings.
    pub fn new(
        values: [f64; N],
        velocities: [f64; N],
        captured_at: Instant,
        sequence: u64,
    ) -> Self {
        Self {
            values,
            velocities,
            captured_at,
            sequence,
            torques: [f64::NAN; N],
        }
    }
}

/// A source of sensor data: encoders, IMU, tactile arrays, ...
pub trait SensorInput<const N: usize> {
    /// Read the latest sample. Must be non-blocking and bounded in time.
    /// Returns `Err` on a device/bus error; the watchdog treats that as a fault.
    fn read(&mut self) -> Result<Sample<N>, IoError>;

    /// Worst-case bits of every frame received so far (see `can::bus_load::frame_bits`); zero for a device that is not a bus.
    fn bus_bits(&self) -> u64 {
        0
    }
}

/// A sink for actuator commands: motor drivers, servo buses, ...
pub trait MotorOutput<const N: usize> {
    /// Write one command vector (e.g. torque, current or PWM per joint).
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError>;
    /// Put actuators in a safe state (zero torque / brakes). Must be idempotent.
    fn emergency_stop(&mut self) -> Result<(), IoError>;

    /// Worst-case bits of every frame sent so far (see `can::bus_load::frame_bits`); zero for a device that is not a bus.
    fn bus_bits(&self) -> u64 {
        0
    }
}

/// Minimal I/O error type (kept allocation-free).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoError {
    pub kind: &'static str,
}

impl std::fmt::Display for IoError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "I/O error: {}", self.kind)
    }
}
impl std::error::Error for IoError {}
