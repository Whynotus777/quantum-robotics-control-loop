//! A simulated ODrive CANSimple node on any frame bus (a thread around the existing plant that answers host frames and emits encoder estimates and heartbeats at ODrive rates), so the real codec and loop are exercised end to end with jitter, dropped frames and axis errors and no hardware.
//!
//! Per axis it follows the documented state machine: it powers up in idle and velocity control, applies torque
//! commands only in closed loop with the torque control mode, goes idle on any axis error, latches an e-stop until
//! Clear_Errors, and reports errors in its next heartbeat. Position and velocity inputs are ignored: the host
//! loop commands torque, and a real drive would close those loops itself.

use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use super::odrive::{
    decode_host, encode_estimates, encode_heartbeat, AxisState, HostMsg, ESTOP_REQUESTED,
};
use super::{Frame, FrameBus};
use crate::sim::{SharedMotor, SimMotor, SimSensor};
use crate::traits::{MotorOutput, SensorInput};

const TAU: f64 = std::f64::consts::TAU;
const CONTROL_TORQUE: u32 = 1;
const CONTROL_VELOCITY: u32 = 2;
/// Longest the node sleeps, so injected faults take effect promptly.
const POLL: Duration = Duration::from_millis(1);

#[derive(Debug, Clone, Copy)]
pub struct SimOdriveConfig {
    /// Get_Encoder_Estimates period (ODrive default 10 ms).
    pub estimate_period: Duration,
    /// Heartbeat period (ODrive default 100 ms).
    pub heartbeat_period: Duration,
    /// Each periodic frame is sent up to this long after its nominal time.
    pub jitter: Duration,
    /// Probability that a periodic frame is lost on the bus.
    pub drop_probability: f64,
    pub seed: u64,
}

impl Default for SimOdriveConfig {
    fn default() -> Self {
        Self {
            estimate_period: Duration::from_millis(10),
            heartbeat_period: Duration::from_millis(100),
            jitter: Duration::ZERO,
            drop_probability: 0.0,
            seed: 1,
        }
    }
}

impl SimOdriveConfig {
    /// The same node running `factor` times faster, to compress a long run into less wall time.
    pub fn compressed(mut self, factor: f64) -> Self {
        self.estimate_period = self.estimate_period.div_f64(factor);
        self.heartbeat_period = self.heartbeat_period.div_f64(factor);
        self.jitter = self.jitter.div_f64(factor);
        self
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SimOdriveStats {
    pub estimates_sent: u64,
    pub heartbeats_sent: u64,
    pub frames_dropped: u64,
    pub torque_commands_applied: u64,
}

#[derive(Default)]
struct Shared {
    stop: AtomicBool,
    mute_heartbeats: AtomicBool,
    injected_error: AtomicU32,
    estop_at: Mutex<Option<Instant>>,
    estimates: AtomicU64,
    heartbeats: AtomicU64,
    dropped: AtomicU64,
    applied: AtomicU64,
}

/// Handle to a running simulated node; dropping it stops the thread.
pub struct SimOdrive {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl SimOdrive {
    /// Starts one node per joint of `plant` (node ids `nodes`) on `bus`.
    pub fn spawn<B, const N: usize>(
        bus: B,
        nodes: [u8; N],
        plant: Arc<Mutex<SimMotor<N>>>,
        cfg: SimOdriveConfig,
    ) -> Self
    where
        B: FrameBus + Send + 'static,
    {
        let shared = Arc::new(Shared::default());
        let thread = thread::spawn({
            let shared = shared.clone();
            move || Node::new(bus, nodes, plant, cfg, shared).run()
        });
        Self {
            shared,
            thread: Some(thread),
        }
    }

    /// Raises `bits` in every axis's error word: the axis idles at once and the next heartbeat reports it.
    pub fn inject_axis_error(&self, bits: u32) {
        self.shared.injected_error.fetch_or(bits, Relaxed);
    }

    /// Stops (or resumes) heartbeats while estimates keep flowing, like a drive whose heartbeat producer died.
    pub fn mute_heartbeats(&self, mute: bool) {
        self.shared.mute_heartbeats.store(mute, Relaxed);
    }

    /// When the first Estop frame reached the node.
    pub fn estop_received_at(&self) -> Option<Instant> {
        *self.shared.estop_at.lock().expect("estop_at")
    }

    pub fn stats(&self) -> SimOdriveStats {
        SimOdriveStats {
            estimates_sent: self.shared.estimates.load(Relaxed),
            heartbeats_sent: self.shared.heartbeats.load(Relaxed),
            frames_dropped: self.shared.dropped.load(Relaxed),
            torque_commands_applied: self.shared.applied.load(Relaxed),
        }
    }
}

impl Drop for SimOdrive {
    fn drop(&mut self) {
        self.shared.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// A periodic emission: nominal grid time plus a random per-frame delay.
struct Tick {
    period: Duration,
    grid: Instant,
    at: Instant,
}

impl Tick {
    fn new(period: Duration, now: Instant) -> Self {
        Self {
            period,
            grid: now,
            at: now,
        }
    }

    fn advance(&mut self, jitter: Duration, rand: f64) {
        self.grid += self.period;
        self.at = self.grid + jitter.mul_f64(rand);
    }
}

struct Axis {
    node: u8,
    state: AxisState,
    error: u32,
    control_mode: u32,
    torque_nm: f64,
}

struct Node<B, const N: usize> {
    bus: B,
    axes: [Axis; N],
    motor: SharedMotor<N>,
    sensor: SimSensor<N>,
    cfg: SimOdriveConfig,
    shared: Arc<Shared>,
    rng: u64,
}

impl<B: FrameBus, const N: usize> Node<B, N> {
    fn new(
        bus: B,
        nodes: [u8; N],
        plant: Arc<Mutex<SimMotor<N>>>,
        cfg: SimOdriveConfig,
        shared: Arc<Shared>,
    ) -> Self {
        Self {
            bus,
            axes: nodes.map(|node| Axis {
                node,
                state: AxisState::Idle,
                error: 0,
                control_mode: CONTROL_VELOCITY,
                torque_nm: 0.0,
            }),
            motor: SharedMotor(plant.clone()),
            sensor: SimSensor::new(plant),
            rng: cfg.seed | 1,
            cfg,
            shared,
        }
    }

    /// Uniform in [0, 1) from xorshift64*, so a seed reproduces the same bus behavior.
    fn rand(&mut self) -> f64 {
        self.rng ^= self.rng >> 12;
        self.rng ^= self.rng << 25;
        self.rng ^= self.rng >> 27;
        (self.rng.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn run(mut self) {
        let start = Instant::now();
        let mut estimates = Tick::new(self.cfg.estimate_period, start);
        let mut heartbeats = Tick::new(self.cfg.heartbeat_period, start);
        while !self.shared.stop.load(Relaxed) {
            self.apply_injected_error();
            let now = Instant::now();
            let wait = estimates
                .at
                .min(heartbeats.at)
                .saturating_duration_since(now)
                .min(POLL);
            let mut next = self.bus.recv(wait);
            // Handle everything queued before reporting state, so a heartbeat never lags a command already received.
            while let Ok(Some(frame)) = next {
                self.handle(&frame);
                next = self.bus.recv(Duration::ZERO);
            }
            let now = Instant::now();
            if now >= estimates.at {
                self.emit_estimates();
                let r = self.rand();
                estimates.advance(self.cfg.jitter, r);
            }
            if now >= heartbeats.at {
                if !self.shared.mute_heartbeats.load(Relaxed) {
                    self.emit_heartbeats();
                }
                let r = self.rand();
                heartbeats.advance(self.cfg.jitter, r);
            }
        }
    }

    fn apply_injected_error(&mut self) {
        let bits = self.shared.injected_error.swap(0, Relaxed);
        if bits != 0 {
            for axis in &mut self.axes {
                axis.error |= bits;
            }
            self.idle_faulted_axes();
        }
    }

    /// A faulted axis drops out of closed loop and stops driving torque.
    fn idle_faulted_axes(&mut self) {
        for axis in self.axes.iter_mut().filter(|a| a.error != 0) {
            axis.state = AxisState::Idle;
            axis.torque_nm = 0.0;
        }
        self.drive();
    }

    fn drive(&mut self) {
        let torques = std::array::from_fn(|i| self.axes[i].torque_nm);
        let _ = self.motor.write(&torques);
    }

    fn handle(&mut self, frame: &Frame) {
        let Some((node, msg)) = decode_host(frame) else {
            return;
        };
        let Some(i) = self.axes.iter().position(|a| a.node == node) else {
            return;
        };
        let axis = &mut self.axes[i];
        match msg {
            HostMsg::Torque(nm)
                if axis.state == AxisState::ClosedLoopControl
                    && axis.control_mode == CONTROL_TORQUE =>
            {
                axis.torque_nm = nm;
                self.shared.applied.fetch_add(1, Relaxed);
                self.drive();
            }
            HostMsg::SetControllerMode { control_mode, .. } => axis.control_mode = control_mode,
            HostMsg::SetAxisState(state) => {
                axis.state = if state == AxisState::ClosedLoopControl as u32 && axis.error == 0 {
                    AxisState::ClosedLoopControl
                } else {
                    AxisState::Idle
                };
                if axis.state == AxisState::Idle {
                    axis.torque_nm = 0.0;
                    self.drive();
                }
            }
            HostMsg::Estop => {
                self.shared
                    .estop_at
                    .lock()
                    .expect("estop_at")
                    .get_or_insert_with(Instant::now);
                axis.error |= ESTOP_REQUESTED;
                self.idle_faulted_axes();
                let _ = self.motor.emergency_stop();
            }
            HostMsg::ClearErrors => {
                axis.error = 0;
                if self.axes.iter().all(|a| a.error == 0) {
                    self.motor.0.lock().expect("plant").estopped = false;
                }
            }
            _ => {}
        }
    }

    fn lost(&mut self) -> bool {
        let lost = self.rand() < self.cfg.drop_probability;
        if lost {
            self.shared.dropped.fetch_add(1, Relaxed);
        }
        lost
    }

    fn emit_estimates(&mut self) {
        let Ok(sample) = self.sensor.read() else {
            return;
        };
        for i in 0..N {
            if !self.lost() {
                let frame = encode_estimates(
                    self.axes[i].node,
                    (sample.values[i] / TAU) as f32,
                    (sample.velocities[i] / TAU) as f32,
                );
                let _ = self.bus.send(&frame);
                self.shared.estimates.fetch_add(1, Relaxed);
            }
        }
    }

    fn emit_heartbeats(&mut self) {
        for i in 0..N {
            if !self.lost() {
                let axis = &self.axes[i];
                let _ = self
                    .bus
                    .send(&encode_heartbeat(axis.node, axis.error, axis.state));
                self.shared.heartbeats.fetch_add(1, Relaxed);
            }
        }
    }
}
