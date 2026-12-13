//! Classic-CAN bus-load arithmetic (worst-case and exact stuffed frame lengths, a utilisation budget checked when a rig is configured, and a meter for the frames actually sent), so a multi-axis config that cannot fit its bus is rejected with a clear error before anything runs.
//!
//! Frame length counts SOF to inter-frame space for an 11-bit id: `47 + 8 * len` bits unstuffed, plus up to
//! `floor((34 + 8 * len - 1) / 4)` stuff bits in the stuffed region (SOF to CRC), the standard worst case.
//! The model is arithmetic on rates; it does not simulate arbitration or queueing delay.

use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

use super::Frame;

/// Worst-case bits on the wire for a classic frame with `len` data bytes, including stuffing and the 3-bit inter-frame space.
pub const fn worst_case_bits(len: u8) -> u32 {
    let bits = 8 * len as u32;
    47 + bits + (34 + bits - 1) / 4
}

/// Exact bits on the wire for `frame`: its real bit pattern with the CAN CRC-15 and the stuff bits it actually needs.
pub fn exact_bits(frame: &Frame) -> u32 {
    let mut bits = [false; 98];
    let mut n = 0;
    let len = frame.len.min(8);
    push(&mut bits, &mut n, 0, 1); // SOF
    push(&mut bits, &mut n, frame.id & 0x7FF, 11);
    push(&mut bits, &mut n, 0, 3); // RTR, IDE, r0
    push(&mut bits, &mut n, u32::from(len), 4);
    for byte in &frame.data[..len as usize] {
        push(&mut bits, &mut n, u32::from(*byte), 8);
    }
    let crc = bits[..n].iter().fold(0u32, |crc, &bit| {
        let feedback = u32::from(bit) ^ ((crc >> 14) & 1);
        ((crc << 1) & 0x7FFF) ^ if feedback == 1 { 0x4599 } else { 0 }
    });
    push(&mut bits, &mut n, crc, 15);
    // Stuffing: after five equal bits (stuff bits count) the sender inserts the opposite one.
    let (mut stuffed, mut last, mut run) = (n as u32, bits[0], 0);
    for &bit in &bits[..n] {
        run = if bit == last { run + 1 } else { 1 };
        last = bit;
        if run == 5 {
            stuffed += 1;
            last = !bit;
            run = 1;
        }
    }
    stuffed + 13 // CRC delimiter, ACK slot and delimiter, EOF, inter-frame space
}

/// Appends the low `width` bits of `value`, most significant first.
fn push(bits: &mut [bool; 98], n: &mut usize, value: u32, width: u32) {
    for shift in (0..width).rev() {
        bits[*n] = (value >> shift) & 1 == 1;
        *n += 1;
    }
}

/// Counts the frames and exact bits sent on a bus, so measured load can be compared with the computed budget.
#[derive(Debug, Default)]
pub struct BusMeter {
    frames: AtomicU64,
    bits: AtomicU64,
}

impl BusMeter {
    pub fn record(&self, frame: &Frame) {
        self.frames.fetch_add(1, Relaxed);
        self.bits.fetch_add(u64::from(exact_bits(frame)), Relaxed);
    }

    pub fn frames(&self) -> u64 {
        self.frames.load(Relaxed)
    }

    pub fn bits(&self) -> u64 {
        self.bits.load(Relaxed)
    }
}

/// One periodic message: `len` data bytes sent `hz` times a second.
#[derive(Debug, Clone, Copy)]
pub struct Stream {
    pub len: u8,
    pub hz: f64,
}

impl Stream {
    fn worst_bps(&self) -> f64 {
        self.hz * f64::from(worst_case_bits(self.len))
    }
}

/// What each axis puts on the bus: one command stream at the loop rate, plus feedback and status streams.
#[derive(Debug, Clone)]
pub struct AxisTraffic {
    pub command: Stream,
    pub background: Vec<Stream>,
}

/// A bus speed and the utilisation a configuration may use of it (the rest is headroom for retries, e-stop bursts and other nodes).
#[derive(Debug, Clone, Copy)]
pub struct BusBudget {
    pub bitrate_bps: u32,
    pub max_utilisation: f64,
}

impl BusBudget {
    pub const fn new(bitrate_bps: u32, max_utilisation: f64) -> Self {
        Self {
            bitrate_bps,
            max_utilisation,
        }
    }

    /// Worst-case load of `axes` axes with `traffic`, or the reason it does not fit.
    pub fn check(&self, axes: usize, traffic: &AxisTraffic) -> Result<BusLoad, BusLoadError> {
        let command_bps = traffic.command.worst_bps();
        let background_bps: f64 = traffic.background.iter().map(Stream::worst_bps).sum();
        let usable = self.max_utilisation * f64::from(self.bitrate_bps);
        let worst_bps = axes as f64 * (command_bps + background_bps);
        let load = BusLoad {
            worst_bps,
            utilisation: worst_bps / f64::from(self.bitrate_bps),
        };
        if load.utilisation <= self.max_utilisation {
            return Ok(load);
        }
        Err(BusLoadError {
            load,
            budget: *self,
            axes,
            command_hz: traffic.command.hz,
            max_axes: (usable / (command_bps + background_bps)).floor() as usize,
            max_command_hz: ((usable / axes as f64 - background_bps)
                / f64::from(worst_case_bits(traffic.command.len)))
            .max(0.0),
        })
    }
}

/// The computed worst-case load of a configuration.
#[derive(Debug, Clone, Copy)]
pub struct BusLoad {
    pub worst_bps: f64,
    /// `worst_bps` over the bitrate.
    pub utilisation: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct BusLoadError {
    pub load: BusLoad,
    pub budget: BusBudget,
    pub axes: usize,
    pub command_hz: f64,
    /// Most axes that fit at `command_hz`.
    pub max_axes: usize,
    /// Highest command rate that fits with `axes` axes.
    pub max_command_hz: f64,
}

impl fmt::Display for BusLoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} axes at {:.0} Hz need {:.0} kbit/s worst case, {:.1} % of a {} kbit/s bus; the limit is {:.0} %. Use at most {} axes per bus, or a loop rate of at most {:.0} Hz, or a faster bus",
            self.axes,
            self.command_hz,
            self.load.worst_bps / 1e3,
            self.load.utilisation * 100.0,
            self.budget.bitrate_bps / 1000,
            self.budget.max_utilisation * 100.0,
            self.max_axes,
            self.max_command_hz
        )
    }
}

impl std::error::Error for BusLoadError {}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(id: u32, data: &[u8]) -> Frame {
        let mut f = Frame {
            id,
            len: data.len() as u8,
            ..Default::default()
        };
        f.data[..data.len()].copy_from_slice(data);
        f
    }

    #[test]
    fn worst_case_lengths_match_the_standard_formula() {
        assert_eq!([0, 4, 8].map(worst_case_bits), [55, 95, 135]);
    }

    #[test]
    fn exact_length_sits_between_unstuffed_and_worst_case() {
        for id in [0x000, 0x001, 0x2AA, 0x7FF, 0x123, 0x3E0] {
            for len in 0..=8u8 {
                for fill in [0x00, 0xFF, 0xA5, 0x0F] {
                    let bits = exact_bits(&frame(id, &vec![fill; len as usize]));
                    let (floor, ceiling) = (47 + 8 * u32::from(len), worst_case_bits(len));
                    assert!(
                        (floor..=ceiling).contains(&bits),
                        "id {id:#x} len {len} fill {fill:#x}: {bits}"
                    );
                }
            }
        }
    }

    #[test]
    fn runs_of_equal_bits_cost_stuff_bits() {
        let plain = exact_bits(&frame(0x2AA, &[0xAA; 2]));
        let runs = exact_bits(&frame(0x000, &[0x00; 2]));
        assert!(runs > plain, "{runs} vs {plain}");
    }

    #[test]
    fn the_meter_counts_frames_and_their_exact_bits() {
        let meter = BusMeter::default();
        let f = frame(0x021, &[1, 2, 3, 4]);
        (0..3).for_each(|_| meter.record(&f));
        assert_eq!(
            (meter.frames(), meter.bits()),
            (3, 3 * u64::from(exact_bits(&f)))
        );
    }

    fn odrive_like(loop_hz: f64) -> AxisTraffic {
        AxisTraffic {
            command: Stream {
                len: 4,
                hz: loop_hz,
            },
            background: vec![Stream { len: 8, hz: 100.0 }, Stream { len: 8, hz: 10.0 }],
        }
    }

    #[test]
    fn a_fitting_config_reports_its_load() {
        let load = BusBudget::new(1_000_000, 0.7)
            .check(6, &odrive_like(500.0))
            .unwrap();
        assert!((load.worst_bps - 6.0 * (500.0 * 95.0 + 110.0 * 135.0)).abs() < 1e-6);
        assert!(
            (load.utilisation - 0.374).abs() < 1e-3,
            "{}",
            load.utilisation
        );
    }

    #[test]
    fn an_over_budget_config_is_rejected_with_what_would_fit() {
        let err = BusBudget::new(500_000, 0.7)
            .check(6, &odrive_like(500.0))
            .unwrap_err();
        assert!(err.load.utilisation > 0.7);
        assert_eq!(err.max_axes, 5);
        assert!(BusBudget::new(500_000, 0.7)
            .check(err.max_axes, &odrive_like(500.0))
            .is_ok());
        assert!(BusBudget::new(500_000, 0.7)
            .check(6, &odrive_like(err.max_command_hz))
            .is_ok());
        let text = err.to_string();
        assert!(
            text.contains("6 axes at 500 Hz")
                && text.contains("500 kbit/s")
                && text.contains("at most 5 axes"),
            "{text}"
        );
    }

    #[test]
    fn the_limit_is_inclusive() {
        let t = AxisTraffic {
            command: Stream { len: 0, hz: 1000.0 },
            background: vec![],
        };
        // 55 bits at 1000 Hz is exactly 55 kbit/s: 11 % of 500 kbit/s.
        assert!(BusBudget::new(500_000, 0.11).check(1, &t).is_ok());
        assert!(BusBudget::new(500_000, 0.10).check(1, &t).is_err());
    }
}
