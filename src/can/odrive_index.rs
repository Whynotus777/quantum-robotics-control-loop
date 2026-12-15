//! The ODrive encoder-index search as a fail-closed state machine: request it, require the heartbeat to show it running and then end idle with no error before a timeout, and only then open the shared homed mask that gates position moves.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

use super::layout::Layout;
use super::odrive::{decode_heartbeat, AxisState, ODrive};
use super::FrameBus;

/// Which joints have completed their index search; shared by the search and the codec's gate. A copyable handle on a mask that lives for the process, so the codec stays 'Copy'.
#[derive(Debug, Clone, Copy)]
pub struct HomedMask(&'static AtomicU64);

impl Default for HomedMask {
    fn default() -> Self {
        Self::new()
    }
}

impl HomedMask {
    /// A new mask with no joint homed; its few bytes are never freed.
    pub fn new() -> Self {
        Self(Box::leak(Box::new(AtomicU64::new(0))))
    }
    pub fn mark(&self, joint: usize) {
        self.0.fetch_or(1 << joint, Relaxed);
    }
    pub fn is_homed(&self, joint: usize) -> bool {
        self.0.load(Relaxed) & (1 << joint) != 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Failure {
    /// The search was not seen to start and finish in time.
    Timeout,
    /// The axis reported this error word.
    AxisError(u32),
    /// The bus failed.
    Io,
}

impl std::fmt::Display for Failure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Timeout => f.write_str("the index search did not finish in time"),
            Self::AxisError(e) => {
                write!(f, "the axis reported error {e:#x} during the index search")
            }
            Self::Io => f.write_str("the bus failed during the index search"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Request,
    Wait,
    Homed,
    Stop(Failure),
}

/// Pure search logic: homed only after the heartbeat showed the search state (6) and then idle with no error.
///
/// End state, from ODrive's sources and docs: a directly requested state runs as the task chain [requested state, IDLE]
/// (Firmware/MotorControl/axis.cpp, ODrive 0.5.x, commit f9b5419c, Axis::run_state_machine_loop), a failed step goes to idle
/// with an error set, and the 0.6.12 hardware-config guide only says the motor turns until the index is found and stops there.
/// The next-state chaining (offset calibration, closed loop) belongs to STARTUP_SEQUENCE, which this crate never requests, so
/// idle is the one documented end state and a drive found armed in closed loop is not accepted. The 0.6 documentation does not
/// say whether the search sets Procedure_Result, so the rule does not rely on it. 0.6.x firmware is closed source: unverified on hardware.
pub struct IndexSearch {
    timeout: Duration,
    requested: bool,
    searching: bool,
}

impl IndexSearch {
    pub fn new(timeout: Duration) -> Self {
        Self {
            timeout,
            requested: false,
            searching: false,
        }
    }

    /// One poll: 'heartbeat' is the newest (error word, axis state) seen, if any.
    pub fn step(&mut self, elapsed: Duration, heartbeat: Option<(u32, u8)>) -> Step {
        if !self.requested {
            self.requested = true;
            return Step::Request;
        }
        if let Some((error, state)) = heartbeat {
            if error != 0 {
                return Step::Stop(Failure::AxisError(error));
            }
            if state == AxisState::EncoderIndexSearch as u8 {
                self.searching = true;
            } else if self.searching && state == AxisState::Idle as u8 {
                return Step::Homed;
            }
        }
        if elapsed > self.timeout {
            return Step::Stop(Failure::Timeout);
        }
        Step::Wait
    }
}

/// Clears the axis's latched errors (commissioning's e-stop drill leaves ESTOP_REQUESTED) and waits for a heartbeat that reports none, resending the clear every 50 ms: a drive whose e-stop is still latched refuses the index search, so the search starts only once the clear is confirmed.
pub fn clear_errors_confirmed<B: FrameBus>(
    codec: &ODrive<1>,
    bus: &mut B,
    timeout: Duration,
) -> Result<(), String> {
    let node = codec.nodes()[0];
    let start = Instant::now();
    let (mut sent, mut last): (Option<Instant>, Option<u32>) = (None, None);
    while start.elapsed() < timeout {
        if sent.is_none_or(|t| t.elapsed() >= Duration::from_millis(50)) {
            bus.send(&codec.clear_errors(0))
                .map_err(|e| e.kind.to_string())?;
            sent = Some(Instant::now());
        }
        let frame = bus
            .recv(Duration::from_millis(5))
            .map_err(|e| e.kind.to_string())?;
        match frame.as_ref().and_then(decode_heartbeat) {
            Some((n, 0, _)) if n == node => return Ok(()),
            Some((n, error, _)) if n == node => last = Some(error),
            _ => {}
        }
    }
    Err(match last {
        Some(e) => format!(
            "the axis still reports error {e:#x} {} ms after the clear",
            timeout.as_millis()
        ),
        None => format!(
            "no heartbeat within {} ms of the clear",
            timeout.as_millis()
        ),
    })
}

/// Gates 'codec' on the joints in 'index_joints' (bit i is joint i) and runs their searches one after another before any position move; the first failure stops there with the joint's index and leaves every searched axis idle.
pub fn home_by_index<B: FrameBus, const N: usize>(
    codec: ODrive<N>,
    index_joints: u64,
    bus: &mut B,
    timeout: Duration,
) -> Result<ODrive<N>, (usize, Failure)> {
    let homed = HomedMask::new();
    let gated = codec.requiring_index(index_joints, homed);
    for joint in (0..N).filter(|j| index_joints & (1 << j) != 0) {
        run_index_search(&gated, bus, joint, &homed, timeout).map_err(|e| (joint, e))?;
    }
    Ok(gated)
}

/// The joints and the longest search timeout a layout asks for, for a run whose joints are the ODrives 'nodes': refuses a layout that does not describe exactly those drives.
pub fn index_plan<const N: usize>(
    layout: &Layout,
    nodes: [u8; N],
) -> Result<(u64, Duration), String> {
    let ids: Vec<u8> = layout.joints.iter().map(|j| j.id).collect();
    if ids != nodes {
        return Err(format!(
            "the layout's joints {ids:?} are not the --odrive nodes {nodes:?}"
        ));
    }
    let timeout = layout
        .joints
        .iter()
        .filter(|j| j.homes_by_index())
        .map(|j| j.setup.index_timeout())
        .max()
        .unwrap_or_default();
    Ok((layout.index_joints(), timeout))
}

/// Runs the search on 'joint' over 'bus': marks it homed on success; on any failure sends the axis to idle (disabled) and leaves it unhomed.
pub fn run_index_search<B: FrameBus, const N: usize>(
    codec: &ODrive<N>,
    bus: &mut B,
    joint: usize,
    homed: &HomedMask,
    timeout: Duration,
) -> Result<(), Failure> {
    let mut search = IndexSearch::new(timeout);
    let start = Instant::now();
    let mut heartbeat = None;
    loop {
        match search.step(start.elapsed(), heartbeat) {
            Step::Request => {
                let frame = codec.set_axis_state(joint, AxisState::EncoderIndexSearch);
                bus.send(&frame).map_err(|_| Failure::Io)?;
            }
            Step::Wait => {}
            Step::Homed => {
                homed.mark(joint);
                return Ok(());
            }
            Step::Stop(why) => {
                let _ = bus.send(&codec.set_axis_state(joint, AxisState::Idle));
                return Err(why);
            }
        }
        match bus.recv(Duration::from_millis(2)) {
            Ok(Some(f)) => {
                if let Some((node, error, state)) = decode_heartbeat(&f) {
                    if node == codec.nodes()[joint] {
                        heartbeat = Some((error, state));
                    }
                }
            }
            Ok(None) => {}
            Err(_) => {
                let _ = bus.send(&codec.set_axis_state(joint, AxisState::Idle));
                return Err(Failure::Io);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u8 = AxisState::EncoderIndexSearch as u8;
    const IDLE: u8 = AxisState::Idle as u8;

    #[test]
    fn homed_only_after_the_search_state_was_seen_and_the_axis_ended_idle_without_error() {
        let mut s = IndexSearch::new(Duration::from_secs(1));
        assert_eq!(s.step(Duration::ZERO, None), Step::Request);
        assert_eq!(
            s.step(Duration::ZERO, Some((0, IDLE))),
            Step::Wait,
            "idle before the search started is not homed"
        );
        assert_eq!(s.step(Duration::ZERO, Some((0, S))), Step::Wait);
        assert_eq!(s.step(Duration::ZERO, Some((0, IDLE))), Step::Homed);
    }

    #[test]
    fn an_error_or_a_timeout_fails_the_search() {
        let mut s = IndexSearch::new(Duration::from_millis(10));
        s.step(Duration::ZERO, None);
        assert_eq!(
            s.step(Duration::ZERO, Some((0x40, S))),
            Step::Stop(Failure::AxisError(0x40))
        );
        let mut s = IndexSearch::new(Duration::from_millis(10));
        s.step(Duration::ZERO, None);
        assert_eq!(
            s.step(Duration::from_millis(11), Some((0, S))),
            Step::Stop(Failure::Timeout)
        );
    }

    #[test]
    fn a_drive_that_goes_on_to_closed_loop_after_the_search_is_not_homed() {
        // Only idle is a documented end state of a directly requested search; an armed axis is refused and the caller idles it.
        let mut s = IndexSearch::new(Duration::from_millis(10));
        s.step(Duration::ZERO, None);
        assert_eq!(s.step(Duration::ZERO, Some((0, S))), Step::Wait);
        let closed = AxisState::ClosedLoopControl as u8;
        assert_eq!(s.step(Duration::ZERO, Some((0, closed))), Step::Wait);
        assert_eq!(
            s.step(Duration::from_millis(11), Some((0, closed))),
            Step::Stop(Failure::Timeout)
        );
    }
}
