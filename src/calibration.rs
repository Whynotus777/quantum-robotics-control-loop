//! Per-joint calibration between a drive's raw encoder frame and the joint frame the loop works in (zero offset, direction sign, soft position limits), as wrappers around any sensor and motor so no driver needs to know about it.

use crate::can::ControlMode;
use crate::traits::{IoError, MotorOutput, Sample, SensorInput};

/// Joint position is `sign * (raw - offset_rad)`; a joint outside `[min_rad, max_rad]` is a fault ("soft limit"), and position setpoints are clamped into it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Calibration {
    pub offset_rad: f64,
    /// +1 or -1: which way the joint turns for a positive raw increase.
    pub sign: f64,
    pub min_rad: f64,
    pub max_rad: f64,
}

impl Calibration {
    pub const IDENTITY: Self = Self {
        offset_rad: 0.0,
        sign: 1.0,
        min_rad: f64::NEG_INFINITY,
        max_rad: f64::INFINITY,
    };

    pub fn joint_position(&self, raw: f64) -> f64 {
        self.sign * (raw - self.offset_rad)
    }

    pub fn raw_position(&self, joint: f64) -> f64 {
        self.offset_rad + self.sign * joint
    }
}

/// A sensor in the joint frame: positions and velocities calibrated, and an error as soon as any joint is outside its soft limits.
pub struct CalibratedSensor<S, const N: usize> {
    inner: S,
    cal: [Calibration; N],
}

impl<S, const N: usize> CalibratedSensor<S, N> {
    pub fn new(inner: S, cal: [Calibration; N]) -> Self {
        Self { inner, cal }
    }
}

impl<S: SensorInput<N>, const N: usize> SensorInput<N> for CalibratedSensor<S, N> {
    fn read(&mut self) -> Result<Sample<N>, IoError> {
        let mut sample = self.inner.read()?;
        for (j, c) in self.cal.iter().enumerate() {
            sample.values[j] = c.joint_position(sample.values[j]);
            sample.velocities[j] *= c.sign;
            sample.torques[j] *= c.sign;
            if !(c.min_rad..=c.max_rad).contains(&sample.values[j]) {
                return Err(IoError { kind: "soft limit" });
            }
        }
        Ok(sample)
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

/// A motor in the joint frame: torques and speeds flip with the sign, position setpoints are clamped to the soft limits and moved to the raw frame.
pub struct CalibratedMotor<M, const N: usize> {
    inner: M,
    cal: [Calibration; N],
    modes: [ControlMode; N],
}

impl<M, const N: usize> CalibratedMotor<M, N> {
    pub fn new(inner: M, cal: [Calibration; N], modes: [ControlMode; N]) -> Self {
        Self { inner, cal, modes }
    }
}

impl<M: MotorOutput<N>, const N: usize> MotorOutput<N> for CalibratedMotor<M, N> {
    fn write(&mut self, command: &[f64; N]) -> Result<(), IoError> {
        let mut raw = *command;
        for (j, c) in self.cal.iter().enumerate() {
            raw[j] = match self.modes[j] {
                ControlMode::Torque | ControlMode::Velocity => c.sign * command[j],
                ControlMode::Position => c.raw_position(command[j].clamp(c.min_rad, c.max_rad)),
            };
        }
        self.inner.write(&raw)
    }

    fn emergency_stop(&mut self) -> Result<(), IoError> {
        self.inner.emergency_stop()
    }

    fn bus_bits(&self) -> u64 {
        self.inner.bus_bits()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    struct Fixed([f64; 2]);
    impl SensorInput<2> for Fixed {
        fn read(&mut self) -> Result<Sample<2>, IoError> {
            Ok(Sample {
                values: self.0,
                velocities: [1.0, 1.0],
                captured_at: Instant::now(),
                sequence: 1,
                torques: [f64::NAN; 2],
            })
        }
    }

    struct Last([f64; 2]);
    impl MotorOutput<2> for &mut Last {
        fn write(&mut self, c: &[f64; 2]) -> Result<(), IoError> {
            self.0 = *c;
            Ok(())
        }
        fn emergency_stop(&mut self) -> Result<(), IoError> {
            Ok(())
        }
    }

    const FLIPPED: Calibration = Calibration {
        offset_rad: 2.0,
        sign: -1.0,
        min_rad: -1.0,
        max_rad: 1.0,
    };

    #[test]
    fn positions_and_speeds_are_read_in_the_joint_frame() {
        let mut s = CalibratedSensor::new(Fixed([2.5, 0.3]), [FLIPPED, Calibration::IDENTITY]);
        let sample = s.read().unwrap();
        assert_eq!(sample.values, [-0.5, 0.3]);
        assert_eq!(sample.velocities, [-1.0, 1.0]);
    }

    #[test]
    fn a_joint_outside_its_soft_limits_is_a_fault() {
        let mut s = CalibratedSensor::new(Fixed([0.9, 0.0]), [FLIPPED, Calibration::IDENTITY]);
        assert_eq!(s.read().unwrap_err().kind, "soft limit");
    }

    #[test]
    fn commands_return_to_the_raw_frame_and_position_setpoints_stop_at_the_limits() {
        let mut last = Last([0.0; 2]);
        let modes = [ControlMode::Position, ControlMode::Torque];
        let mut m = CalibratedMotor::new(&mut last, [FLIPPED, FLIPPED], modes);
        m.write(&[0.5, 0.5]).unwrap();
        assert_eq!(m.inner.0, [1.5, -0.5]);
        m.write(&[9.0, 0.0]).unwrap();
        assert_eq!(
            m.inner.0[0], 1.0,
            "raw = 2 - 1, the setpoint clamped to the +1 limit"
        );
    }

    #[test]
    fn the_two_frames_round_trip() {
        for raw in [-3.0, 0.0, 2.0, 5.5] {
            assert!((FLIPPED.raw_position(FLIPPED.joint_position(raw)) - raw).abs() < 1e-12);
        }
    }
}
