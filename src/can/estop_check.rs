//! Proves a hardware e-stop cut the drives' power: after the operator presses it, every ODrive must go silent for a set time or report a DC-bus undervoltage error within the window, and anything else (a drive still beating, one never heard) fails the check.

use std::time::Duration;

use super::odrive::decode_heartbeat;
use super::FrameBus;
use crate::clock::Clock;

/// ODrive.Error.DC_BUS_UNDER_VOLTAGE (docs.odriverobotics.com, ODrive API reference, 0.6.12).
pub const DC_BUS_UNDER_VOLTAGE: u32 = 0x200;

/// What one drive has shown since the check began.
#[derive(Default, Clone, Copy)]
struct Seen {
    last_beat: Option<std::time::Instant>,
    undervoltage: bool,
}

/// Listens on 'bus' for 'window' and passes only if each of 'nodes' was heard at least once and then either reported an undervoltage error or sent no heartbeat for 'silence'. A drive never heard cannot be told from one that was already off, so it fails the check.
pub fn verify_power_cut<B: FrameBus, K: Clock>(
    bus: &mut B,
    clock: &K,
    nodes: &[u8],
    window: Duration,
    silence: Duration,
) -> Result<String, String> {
    let end = clock.now() + window;
    let mut seen = vec![Seen::default(); nodes.len()];
    let cut = |s: &Seen, now| s.undervoltage || s.last_beat.is_some_and(|t| now - t >= silence);
    loop {
        let now = clock.now();
        if seen.iter().all(|s| cut(s, now)) {
            return Ok(format!("{} drive(s) lost power", nodes.len()));
        }
        if now >= end {
            break;
        }
        if let Ok(Some(f)) = bus.recv(Duration::from_millis(10)) {
            if let Some((node, error, _)) = decode_heartbeat(&f) {
                if let Some(i) = nodes.iter().position(|&n| n == node) {
                    seen[i].last_beat = Some(clock.now());
                    seen[i].undervoltage |= error & DC_BUS_UNDER_VOLTAGE != 0;
                }
            }
        }
    }
    let now = clock.now();
    let why: Vec<String> = nodes
        .iter()
        .zip(&seen)
        .filter(|(_, s)| !cut(s, now))
        .map(|(n, s)| match s.last_beat {
            Some(_) => format!("node {n} was still sending heartbeats"),
            None => format!("node {n} was never heard, so its power cut cannot be shown"),
        })
        .collect();
    Err(format!(
        "power was not cut within {} s: {}",
        window.as_secs_f64(),
        why.join("; ")
    ))
}
