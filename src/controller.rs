//! Controllers. The loop is generic over `Controller`, so a learned policy
//! (via a lock-free hand-off from Python) can replace the PD law later.

pub trait Controller<const N: usize> {
    /// Compute a command from the latest measurement and the target.
    fn step(
        &mut self,
        measured: &[f64; N],
        velocity: &[f64; N],
        target: &[f64; N],
        dt: f64,
    ) -> [f64; N];
    fn reset(&mut self) {}
}

/// Per-joint PD controller: u = kp * (target - x) - kd * v.
#[derive(Debug, Clone, Copy)]
pub struct PdController<const N: usize> {
    pub kp: [f64; N],
    pub kd: [f64; N],
}

impl<const N: usize> PdController<N> {
    pub fn uniform(kp: f64, kd: f64) -> Self {
        Self {
            kp: [kp; N],
            kd: [kd; N],
        }
    }
}

impl<const N: usize> Controller<N> for PdController<N> {
    fn step(
        &mut self,
        measured: &[f64; N],
        velocity: &[f64; N],
        target: &[f64; N],
        _dt: f64,
    ) -> [f64; N] {
        let mut out = [0.0; N];
        for i in 0..N {
            out[i] = self.kp[i] * (target[i] - measured[i]) - self.kd[i] * velocity[i];
        }
        out
    }
}
