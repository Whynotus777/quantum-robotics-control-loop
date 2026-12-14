//! The ODrive encoder-index search as a fail-closed state machine: request it, require the heartbeat to show it running and then end idle with no error before a timeout, and only then open the shared homed mask that gates position moves.

use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Request,
    Wait,
    Homed,
    Stop(Failure),
}

/// Pure search logic: homed only after the heartbeat showed the search state and then idle with no error.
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
}
