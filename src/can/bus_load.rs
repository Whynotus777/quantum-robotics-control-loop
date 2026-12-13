//! CAN bus-load arithmetic (worst-case and exact stuffed frame lengths for classic CAN and CAN FD, a utilisation budget checked when a rig is configured, and a meter for the frames actually sent), so a multi-axis config that cannot fit its bus is rejected with a clear error before anything runs.
//!
//! Classic frame length counts SOF to inter-frame space for an 11-bit id: `47 + 8 * len` bits unstuffed, plus up to
//! `floor((34 + 8 * len - 1) / 4)` stuff bits in the stuffed region (SOF to CRC), the standard worst case.
//!
//! CAN FD frames with the bit-rate switch (ISO 11898-1 layout, as tabulated in the Linux kernel's `can/length.h`; ODrive
//! Pro, S1 and Micro send them with `tx_brs`, payloads of at most 8 bytes) carry SOF to BRS (17 bits) and the tail from CRC
//! delimiter to inter-frame space (13 bits) at the nominal bitrate, and ESI, DLC, data, the 4-bit stuff count, the 17-bit
//! CRC and its 6 fixed stuff bits (`32 + 8 * len` bits) at the data bitrate: `62 + 8 * len` bits unstuffed. Dynamic stuff
//! bits are bounded from above, 4 in the first part and `floor((5 + 8 * len) / 4)` in the second, which may exceed the
//! standard's exact worst case by a bit or two; that only reserves a little more bus than needed.
//!
//! This module is arithmetic on rates; arbitration and queuing are in [`super::queuing`] (analysis) and
//! [`super::simtime`] (simulation). Classic frames are timed exactly there; CAN FD frames by the stuffed worst case above.

use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::Duration;

use super::Frame;

/// Worst-case bits on the wire for a classic frame with `len` data bytes, including stuffing and the 3-bit inter-frame space.
pub const fn worst_case_bits(len: u8) -> u32 {
    let bits = 8 * len as u32;
    47 + bits + (34 + bits - 1) / 4
}

/// Worst-case bits on the wire for a classic frame with a 29-bit id and `len` data bytes: 20 more header bits than the standard frame, stuffed over the longer region (SOF to CRC, 54 + 8 len bits).
pub const fn worst_case_bits_extended(len: u8) -> u32 {
    let bits = 8 * len as u32;
    67 + bits + (54 + bits - 1) / 4
}

/// Worst-case bits `frame` occupies on a classic bus (CAN FD frames are cheaper, so this over-reports them): cheap enough to count every frame in the loop.
pub const fn frame_bits(frame: &Frame) -> u32 {
    if frame.extended {
        worst_case_bits_extended(frame.len)
    } else {
        worst_case_bits(frame.len)
    }
}

/// Worst-case bits of a CAN FD frame with bit-rate switch and 11-bit id, as (bits at the nominal bitrate, bits at the data bitrate); `len` is at most 8.
pub const fn fd_worst_case_bits(len: u8) -> (u32, u32) {
    fd_worst_case_bits_for(len, false)
}

/// [`fd_worst_case_bits`] for a frame that may have a 29-bit id: 19 more header bits at the nominal rate (SRR, IDE and the 18 id bits, less the RRS bit), stuffed over the longer region.
pub const fn fd_worst_case_bits_for(len: u8, extended: bool) -> (u32, u32) {
    let head = if extended { 36 } else { 17 };
    let payload = 8 * len as u32;
    (head + (head - 1) / 4 + 13, 32 + payload + (5 + payload) / 4)
}

/// Exact bits of `frame` as a CAN FD frame with bit-rate switch, as (nominal-rate bits, data-rate bits): its real header and payload with the dynamic stuff bits they need (one after the BRS bit is already sent at the data rate), the 4-bit stuff count, the 17-bit CRC with its 6 fixed stuff bits, and the tail. The CRC and stuff-count values do not change the length, so they are not computed.
pub fn exact_fd_bits(frame: &Frame) -> (u32, u32) {
    let mut bits = [false; 128];
    let mut n = 0;
    let len = frame.len.min(8);
    push(&mut bits, &mut n, 0, 1); // SOF
    if frame.extended {
        push(&mut bits, &mut n, frame.id >> 18, 11);
        push(&mut bits, &mut n, 0b11, 2); // SRR, IDE
        push(&mut bits, &mut n, frame.id & 0x3FFFF, 18);
        push(&mut bits, &mut n, 0b010, 3); // r1, FDF, res
    } else {
        push(&mut bits, &mut n, frame.id & 0x7FF, 11);
        push(&mut bits, &mut n, 0b0010, 4); // RRS, IDE, FDF, res
    }
    push(&mut bits, &mut n, 1, 1); // BRS
    let head = n;
    push(&mut bits, &mut n, 0, 1); // ESI
    push(&mut bits, &mut n, u32::from(len), 4);
    for byte in &frame.data[..len as usize] {
        push(&mut bits, &mut n, u32::from(*byte), 8);
    }
    let (mut nominal, mut data, mut last, mut run) = (0, 0, bits[0], 0);
    for (i, &bit) in bits[..n].iter().enumerate() {
        run = if bit == last { run + 1 } else { 1 };
        last = bit;
        if run == 5 {
            if i + 1 < head {
                nominal += 1;
            } else {
                data += 1;
            }
            last = !bit;
            run = 1;
        }
    }
    (head as u32 + nominal + 13, 32 + 8 * u32::from(len) + data)
}

/// Exact bits on the wire for `frame`: its real bit pattern with the CAN CRC-15 and the stuff bits it actually needs.
pub fn exact_bits(frame: &Frame) -> u32 {
    let mut bits = [false; 128];
    let mut n = 0;
    let len = frame.len.min(8);
    push(&mut bits, &mut n, 0, 1); // SOF
    if frame.extended {
        // 29-bit id: base id, SRR, IDE, id extension, RTR, r1, r0 (20 bits more than the standard header).
        push(&mut bits, &mut n, frame.id >> 18, 11);
        push(&mut bits, &mut n, 0b11, 2); // SRR, IDE
        push(&mut bits, &mut n, frame.id & 0x3FFFF, 18);
        push(&mut bits, &mut n, 0, 3); // RTR, r1, r0
    } else {
        push(&mut bits, &mut n, frame.id & 0x7FF, 11);
        push(&mut bits, &mut n, 0, 3); // RTR, IDE, r0
    }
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
fn push(bits: &mut [bool; 128], n: &mut usize, value: u32, width: u32) {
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
    /// 29-bit identifier frames, which are longer on the wire.
    pub extended: bool,
}

impl Stream {
    /// Worst-case bits per second, as nominal-bitrate bit times (see `BusBudget::equivalent_bits`).
    pub(crate) fn worst_bps(&self, budget: &BusBudget) -> f64 {
        self.hz * budget.equivalent_bits_for(self.len, self.extended)
    }
}

/// How frames travel on a bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Framing {
    Classic,
    /// CAN FD frames with the bit-rate switch: the data phase runs at `data_bitrate_bps` (ODrive: an integer divisor of 10 Mbit/s).
    Fd {
        data_bitrate_bps: u32,
    },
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
    /// Nominal (arbitration) bitrate.
    pub bitrate_bps: u32,
    pub max_utilisation: f64,
    pub framing: Framing,
}

impl BusBudget {
    pub const fn new(bitrate_bps: u32, max_utilisation: f64) -> Self {
        Self {
            bitrate_bps,
            max_utilisation,
            framing: Framing::Classic,
        }
    }

    /// A CAN FD bus: arbitration at `bitrate_bps`, data phase at `data_bitrate_bps`.
    pub const fn fd(bitrate_bps: u32, data_bitrate_bps: u32, max_utilisation: f64) -> Self {
        Self {
            framing: Framing::Fd { data_bitrate_bps },
            ..Self::new(bitrate_bps, max_utilisation)
        }
    }

    /// [`Self::equivalent_bits`] for a frame that may be extended: classic extended frames add their extra header and stuffing, CAN FD extended frames their 19 extra header bits and the stuffing of the longer region.
    pub fn equivalent_bits_for(&self, len: u8, extended: bool) -> f64 {
        if !extended {
            self.equivalent_bits(len)
        } else if matches!(self.framing, Framing::Classic) {
            f64::from(worst_case_bits_extended(len))
        } else {
            self.fd_equivalent(fd_worst_case_bits_for(len, true))
        }
    }

    /// Worst-case time of a frame with `len` data bytes, in bit times at the nominal bitrate.
    pub fn equivalent_bits(&self, len: u8) -> f64 {
        match self.framing {
            Framing::Classic => f64::from(worst_case_bits(len)),
            Framing::Fd { .. } => self.fd_equivalent(fd_worst_case_bits(len)),
        }
    }

    /// A CAN FD frame of (nominal, data) bits in nominal-rate bit times: data-phase bits are shorter by the rate ratio.
    fn fd_equivalent(&self, (nominal, data): (u32, u32)) -> f64 {
        let Framing::Fd { data_bitrate_bps } = self.framing else {
            return f64::from(nominal + data);
        };
        f64::from(nominal)
            + f64::from(data) * f64::from(self.bitrate_bps) / f64::from(data_bitrate_bps)
    }

    /// Bits `frame` occupies on this bus, in nominal-rate bit times: its exact stuffed length, with the data phase of a CAN FD frame counted at the data rate.
    pub fn wire_bits(&self, frame: &Frame) -> u64 {
        match self.framing {
            Framing::Classic => u64::from(exact_bits(frame)),
            Framing::Fd { .. } => self.fd_equivalent(exact_fd_bits(frame)).ceil() as u64,
        }
    }

    /// Bus time of `frame`, exact on both.
    pub fn wire_time(&self, frame: &Frame) -> Duration {
        match self.framing {
            Framing::Classic => Duration::from_nanos(
                u64::from(exact_bits(frame)) * 1_000_000_000 / u64::from(self.bitrate_bps),
            ),
            Framing::Fd { .. } => Duration::from_secs_f64(
                self.fd_equivalent(exact_fd_bits(frame)) / f64::from(self.bitrate_bps),
            ),
        }
    }

    /// Bus time of a frame of `len` bytes at the worst-case stuffing the queuing analysis assumes for every frame.
    pub fn worst_case_time(&self, len: u8) -> Duration {
        Duration::from_secs_f64(self.equivalent_bits(len.min(8)) / f64::from(self.bitrate_bps))
    }

    /// Worst-case bus time added to fault detection on a bus of `axes` axes: a frame in flight plus every frame all axes could
    /// have pending at one instant (a command and one frame of each background stream per axis) delays the last good frame of a
    /// silent drive, and delays the Estop frames again by the same, which then take their own time one after another.
    pub fn stop_delay(&self, axes: usize, traffic: &AxisTraffic) -> Duration {
        self.stop_delay_of(&vec![traffic; axes])
    }

    /// [`Self::stop_delay`] for axes with different traffic, such as drives of several vendors on one bus.
    pub fn stop_delay_of(&self, axes: &[&AxisTraffic]) -> Duration {
        self.stop_delay_slot(axes, &vec![true; axes.len()])
    }

    /// [`Self::stop_delay_of`] for one cycle of a slot schedule: only the axes with `due[i]` have a command pending (every axis still gets its Estop frame).
    pub fn stop_delay_slot(&self, axes: &[&AxisTraffic], due: &[bool]) -> Duration {
        let extended = axes.iter().any(|t| t.command.extended);
        let per_axis = |(t, &d): (&&AxisTraffic, &bool)| {
            let command = if d {
                self.equivalent_bits_for(t.command.len, t.command.extended)
            } else {
                0.0
            };
            command
                + t.background
                    .iter()
                    .map(|s| self.equivalent_bits_for(s.len, s.extended))
                    .sum::<f64>()
        };
        let flush =
            self.equivalent_bits_for(8, extended) + axes.iter().zip(due).map(per_axis).sum::<f64>();
        let estops: f64 = axes
            .iter()
            .map(|t| self.equivalent_bits_for(0, t.command.extended))
            .sum();
        Duration::from_secs_f64((2.0 * flush + estops) / f64::from(self.bitrate_bps))
    }

    /// Worst-case load of axes with different traffic on this bus (no refusal: compare `utilisation` with `max_utilisation`).
    pub fn load_of(&self, axes: &[&AxisTraffic]) -> BusLoad {
        let worst_bps: f64 = axes
            .iter()
            .map(|t| {
                t.command.worst_bps(self)
                    + t.background.iter().map(|s| s.worst_bps(self)).sum::<f64>()
            })
            .sum();
        BusLoad {
            worst_bps,
            utilisation: worst_bps / f64::from(self.bitrate_bps),
        }
    }

    /// Worst-case load of `axes` axes with `traffic`, or the reason it does not fit.
    pub fn check(&self, axes: usize, traffic: &AxisTraffic) -> Result<BusLoad, BusLoadError> {
        let command_bps = traffic.command.worst_bps(self);
        let background_bps: f64 = traffic.background.iter().map(|s| s.worst_bps(self)).sum();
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
                / self.equivalent_bits(traffic.command.len))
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
            "{} axes at {:.0} Hz need {:.0} kbit/s worst case, {:.1} % of a {} kbit/s bus{}; the limit is {:.0} %. Use at most {} axes per bus, or a loop rate of at most {:.0} Hz, or a faster bus",
            self.axes,
            self.command_hz,
            self.load.worst_bps / 1e3,
            self.load.utilisation * 100.0,
            self.budget.bitrate_bps / 1000,
            match self.budget.framing {
                Framing::Classic => String::new(),
                Framing::Fd { data_bitrate_bps } => format!(" (CAN FD, {} kbit/s data phase)", data_bitrate_bps / 1000),
            },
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
    fn fd_lengths_follow_the_iso_field_table() {
        // 62 bits of fixed fields plus the payload, before dynamic stuffing (the kernel's CRC21 figure of 67 is 62 + 4 + 1).
        for len in 0..=8u8 {
            let (nominal, data) = fd_worst_case_bits(len);
            let stuffing = 4 + (5 + 8 * u32::from(len)) / 4;
            assert_eq!(nominal + data, 62 + 8 * u32::from(len) + stuffing);
        }
        assert_eq!(fd_worst_case_bits(8), (34, 113));
    }

    #[test]
    fn fd_frames_take_less_bus_time_than_classic_but_more_than_the_data_phase_alone() {
        let (classic, fd) = (
            BusBudget::new(1_000_000, 0.7),
            BusBudget::fd(1_000_000, 5_000_000, 0.7),
        );
        for len in [0, 4, 8] {
            assert!(
                fd.equivalent_bits(len) < classic.equivalent_bits(len),
                "len {len}"
            );
            assert!(fd.equivalent_bits(len) > 34.0);
        }
        // Same data rate as nominal: only the longer header and the fixed stuff bits differ from classic.
        let flat = BusBudget::fd(1_000_000, 1_000_000, 0.7);
        assert!(flat.equivalent_bits(8) > classic.equivalent_bits(8));
    }

    #[test]
    fn fd_carries_axes_a_classic_bus_refuses() {
        let (classic, fd) = (
            BusBudget::new(1_000_000, 0.7),
            BusBudget::fd(1_000_000, 5_000_000, 0.7),
        );
        let traffic = odrive_like(500.0);
        assert!(classic.check(12, &traffic).is_err());
        let load = fd
            .check(12, &traffic)
            .expect("12 axes fit with a 5 Mbit/s data phase");
        assert!(load.utilisation < 0.5, "{}", load.utilisation);
        let err = fd.check(40, &traffic).unwrap_err();
        assert!(
            err.to_string().contains("CAN FD, 5000 kbit/s data phase"),
            "{err}"
        );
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
                extended: false,
            },
            background: vec![
                Stream {
                    len: 8,
                    hz: 100.0,
                    extended: false,
                },
                Stream {
                    len: 8,
                    hz: 10.0,
                    extended: false,
                },
            ],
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
            command: Stream {
                len: 0,
                hz: 1000.0,
                extended: false,
            },
            background: vec![],
        };
        // 55 bits at 1000 Hz is exactly 55 kbit/s: 11 % of 500 kbit/s.
        assert!(BusBudget::new(500_000, 0.11).check(1, &t).is_ok());
        assert!(BusBudget::new(500_000, 0.10).check(1, &t).is_err());
    }

    #[test]
    fn extended_frames_are_longer_than_standard_ones_by_their_extra_header_and_stuffing() {
        let data = [0x12, 0x34, 0x56, 0x78, 0x9a, 0xbc, 0xde, 0xf0];
        let std = Frame {
            id: 0x123,
            len: 8,
            data,
            extended: false,
        };
        let ext = Frame {
            id: 0x123,
            len: 8,
            data,
            extended: true,
        };
        let (a, b) = (exact_bits(&std), exact_bits(&ext));
        println!("exact bits: standard {a}, extended {b}, delta {}", b - a);
        assert!(b > a && (20..=20 + 10).contains(&(b - a)), "{a} {b}");
        for len in 0..=8u8 {
            assert!(worst_case_bits_extended(len) > worst_case_bits(len));
            assert!(exact_bits(&Frame { len, ..ext }) <= worst_case_bits_extended(len));
        }
        let classic = BusBudget::new(1_000_000, 0.7);
        assert_eq!(
            classic.equivalent_bits_for(8, false),
            f64::from(worst_case_bits(8))
        );
        assert_eq!(
            classic.equivalent_bits_for(8, true),
            f64::from(worst_case_bits_extended(8))
        );
        assert_eq!(classic.wire_bits(&ext), u64::from(b));
        let fd = BusBudget::fd(1_000_000, 5_000_000, 0.7);
        let (nominal_std, nominal_ext) = (exact_fd_bits(&std).0, exact_fd_bits(&ext).0);
        assert!(
            (19..=19 + 5).contains(&(nominal_ext - nominal_std)),
            "{nominal_std} {nominal_ext}"
        );
        assert!(fd.wire_bits(&ext) > fd.wire_bits(&std));
    }

    #[test]
    fn exact_fd_length_matches_a_hand_counted_frame() {
        // Id 0x555, no data: 17 header bits with no run of five, then ESI and DLC are five zeros, which need one data-phase stuff bit.
        assert_eq!(exact_fd_bits(&frame(0x555, &[])), (17 + 13, 32 + 1));
        // Id 0x000: SOF and the id are 12 zeros, two stuff bits at the nominal rate before the dominant RRS and IDE.
        let zeros = exact_fd_bits(&frame(0, &[0; 8]));
        assert!(zeros.0 >= 17 + 13 + 2 && zeros.1 > 32 + 64, "{zeros:?}");
    }

    #[test]
    fn exact_fd_length_sits_between_unstuffed_and_worst_case_in_both_phases() {
        for extended in [false, true] {
            for id in [0x000, 0x001, 0x2AA, 0x7FF, 0x123, 0x1555_5555] {
                for len in 0..=8u8 {
                    for fill in [0x00, 0xFF, 0xA5, 0x0F] {
                        let f = Frame {
                            extended,
                            ..frame(id, &vec![fill; len as usize])
                        };
                        let (nominal, data) = exact_fd_bits(&f);
                        let (worst_nominal, worst_data) = fd_worst_case_bits_for(len, extended);
                        let head = if extended { 36 } else { 17 };
                        assert!(
                            (head + 13..=worst_nominal).contains(&nominal)
                                && (32 + 8 * u32::from(len)..=worst_data).contains(&data),
                            "ext {extended} id {id:#x} len {len} fill {fill:#x}: {nominal} {data}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn a_standard_frame_outranks_an_extended_one_with_the_same_leading_id_bits() {
        let std = |id| Frame {
            id,
            len: 0,
            data: [0; 8],
            extended: false,
        };
        let ext = |id| Frame {
            id,
            len: 0,
            data: [0; 8],
            extended: true,
        };
        assert!(std(0x123).arbitration_key() < ext(0x123 << 18).arbitration_key());
        assert!(ext((0x122 << 18) | 0x3FFFF).arbitration_key() < std(0x123).arbitration_key());
        assert!(std(0x122).arbitration_key() < std(0x123).arbitration_key());
        assert!(ext(0x123 << 18).arbitration_key() < ext((0x123 << 18) | 1).arbitration_key());
    }
}
