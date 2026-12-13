//! Worst-case queuing on a CAN bus: the response time of every periodic stream when frames arbitrate by id and a frame in flight cannot be preempted (the response-time analysis of Davis, Burns, Bril and Lukkien, 2007, over the bus's own frame times), so the lateness a healthy drive's frames can suffer from other traffic is a computed number a detector tolerance can be checked against.
//!
//! Every axis on a bus sends the same streams, ranked node-major (axis 0 wins over axis 1) and, within an axis, in the
//! order of [`AxisTraffic::background`] and then its command, a close match to ODrive ids (`node << 5 | cmd`) because
//! swapping two frames of one axis moves a response by at most one frame time. Streams are released at their critical
//! instant, all at once, with no clock drift or sender jitter (add a sender's jitter to the response to cover it).

use std::fmt;
use std::time::Duration;

use super::bus_load::{AxisTraffic, BusBudget};
use super::detection::Detection;

/// Iterations before a response is declared not to converge (it does not when utilisation is at or over 100 %).
const MAX_ITERATIONS: usize = 10_000;
/// A response above this is reported as unbounded rather than computed further.
const HORIZON_S: f64 = 10.0;

/// Worst-case response of each stream class (the worst over the axes on the bus): from a frame joining the queue to its last bit on the wire.
#[derive(Debug, Clone, PartialEq)]
pub struct Responses {
    pub command: Duration,
    /// In the order of [`AxisTraffic::background`].
    pub background: Vec<Duration>,
}

/// The bus cannot carry the traffic: some stream's responses grow without bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Overloaded;

impl fmt::Display for Overloaded {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("the bus is overloaded: queuing delay does not converge")
    }
}

impl std::error::Error for Overloaded {}

/// Queuing alone would trip a healthy bus: a drive stream can arrive later than its detector tolerates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QueuingError {
    Overloaded(Overloaded),
    Late {
        stream: &'static str,
        late: Duration,
        tolerated: Duration,
    },
}

impl fmt::Display for QueuingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Overloaded(o) => o.fmt(f),
            Self::Late {
                stream,
                late,
                tolerated,
            } => write!(
                f,
                "{stream} frames can queue {:.2} ms behind other traffic, more than the {:.2} ms their detector tolerates",
                late.as_secs_f64() * 1e3,
                tolerated.as_secs_f64() * 1e3
            ),
        }
    }
}

impl std::error::Error for QueuingError {}

impl Detection {
    /// Whether `axes` axes of `traffic` (an ODrive's: estimates, then heartbeat) on `budget` keep every healthy frame inside the silence this detection tolerates: a frame is late by its response less its own bus time, and the tolerance leaves (tolerance - 1) periods for that.
    pub fn check_queuing(
        &self,
        budget: &BusBudget,
        axes: usize,
        traffic: &AxisTraffic,
    ) -> Result<(), QueuingError> {
        let responses = budget
            .responses(axes, traffic)
            .map_err(QueuingError::Overloaded)?;
        self.check_responses(budget, &responses, traffic)
    }

    /// Whether one axis's `responses` (from [`BusBudget::responses`] or [`BusBudget::responses_mixed`]) keep its `traffic` inside the silence this detection tolerates.
    pub fn check_responses(
        &self,
        budget: &BusBudget,
        responses: &Responses,
        traffic: &AxisTraffic,
    ) -> Result<(), QueuingError> {
        let streams = [
            ("estimates", self.estimate_tolerance, self.estimate_period),
            ("heartbeat", self.heartbeat_tolerance, self.heartbeat_period),
        ];
        for ((stream, tolerance, period), (response, s)) in streams
            .into_iter()
            .zip(responses.background.iter().zip(&traffic.background))
        {
            let own = budget.equivalent_bits_for(s.len, s.extended) / f64::from(budget.bitrate_bps);
            let late = Duration::from_secs_f64((response.as_secs_f64() - own).max(0.0));
            let tolerated = period.mul_f64(tolerance - 1.0);
            if late > tolerated {
                return Err(QueuingError::Late {
                    stream,
                    late,
                    tolerated,
                });
            }
        }
        Ok(())
    }
}

/// In which order frames queued at one node reach the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxOrder {
    /// The controller offers its lowest-id frame: SocketCAN with several transmit buffers that the driver orders by id, or one frame per node.
    ById,
    /// The host's transmit queue is first in, first out (SocketCAN's default queueing discipline): the loop enqueues one command per
    /// axis in axis order each cycle, and a command waits behind every command enqueued before it, whatever its id.
    HostFifo,
}

impl BusBudget {
    /// [`Self::responses`] with the host's transmit order chosen.
    pub fn responses_with(
        &self,
        axes: usize,
        traffic: &AxisTraffic,
        order: TxOrder,
    ) -> Result<Responses, Overloaded> {
        let mut r = self.responses(axes, traffic)?;
        if order == TxOrder::HostFifo {
            r.command = self.fifo_command_response(axes, traffic)?;
        }
        Ok(r)
    }

    /// Response of the last command of a cycle when the host queue is FIFO: it is enqueued behind the cycle's other commands, and
    /// the oldest command still queued may be from an earlier cycle, so the queue is analysed as one FIFO stream of `axes` frames
    /// per cycle whose instances are the commands in enqueue order; every drive frame can delay the frame at its head (the head may
    /// be any axis's command), and a frame in flight blocks it.
    fn fifo_command_response(
        &self,
        axes: usize,
        traffic: &AxisTraffic,
    ) -> Result<Duration, Overloaded> {
        let bit = f64::from(self.bitrate_bps).recip();
        let drives: Vec<(f64, f64)> = (0..axes)
            .flat_map(|_| &traffic.background)
            .map(|s| {
                (
                    self.equivalent_bits_for(s.len, s.extended) * bit,
                    s.hz.recip(),
                )
            })
            .collect();
        let (c, t) = (
            self.equivalent_bits_for(traffic.command.len, traffic.command.extended) * bit,
            traffic.command.hz.recip(),
        );
        let n = axes as f64;
        let blocking = drives.iter().map(|m| m.0).fold(c, f64::max);
        // Longest the queue can hold a command, over every instance inside its busy period.
        let fixpoint = |base: f64| {
            let mut w = base;
            for _ in 0..MAX_ITERATIONS {
                let next = base
                    + drives
                        .iter()
                        .map(|&(ck, tk)| ((w + bit) / tk).ceil() * ck)
                        .sum::<f64>();
                if (next - w).abs() < 1e-12 {
                    return Ok(w);
                }
                if next > HORIZON_S {
                    break;
                }
                w = next;
            }
            Err(Overloaded)
        };
        let busy = {
            let mut b = blocking + n * c;
            loop {
                let next = blocking
                    + (b / t).ceil() * n * c
                    + drives
                        .iter()
                        .map(|&(ck, tk)| (b / tk).ceil() * ck)
                        .sum::<f64>();
                if (next - b).abs() < 1e-12 {
                    break b;
                }
                if next > HORIZON_S {
                    return Err(Overloaded);
                }
                b = next;
            }
        };
        let instances = ((busy / t).ceil().max(1.0) * n) as usize;
        (0..instances)
            .try_fold(0.0f64, |worst, q| {
                let queued = blocking + q as f64 * c;
                let released = (q / axes) as f64 * t;
                Ok(worst.max(fixpoint(queued)? + c - released))
            })
            .map(Duration::from_secs_f64)
    }

    /// Worst-case responses of `axes` axes with `traffic` sharing this bus, or [`Overloaded`].
    pub fn responses(&self, axes: usize, traffic: &AxisTraffic) -> Result<Responses, Overloaded> {
        let each = self.responses_mixed(&vec![traffic; axes])?;
        let mut worst = Responses {
            command: Duration::ZERO,
            background: vec![Duration::ZERO; traffic.background.len()],
        };
        for r in each {
            worst.command = worst.command.max(r.command);
            for (w, b) in worst.background.iter_mut().zip(r.background) {
                *w = (*w).max(b);
            }
        }
        Ok(worst)
    }

    /// Worst-case responses of axes with different traffic sharing this bus, one entry per axis in the order given (which is also their priority: the first wins arbitration), or [`Overloaded`].
    pub fn responses_mixed(&self, axes: &[&AxisTraffic]) -> Result<Vec<Responses>, Overloaded> {
        self.responses_slot(axes, &vec![true; axes.len()])
    }

    /// [`Self::responses_mixed`] for one cycle of a slot schedule: only the axes with `due[i]` send their command (the rest keep their background streams and answer `Duration::ZERO` for the command), so commands scheduled in other slots add no queuing.
    pub fn responses_slot(
        &self,
        axes: &[&AxisTraffic],
        due: &[bool],
    ) -> Result<Vec<Responses>, Overloaded> {
        let bit = f64::from(self.bitrate_bps).recip();
        let set: Vec<(f64, f64)> = axes
            .iter()
            .zip(due)
            .flat_map(|(t, &d)| t.background.iter().chain(d.then_some(&t.command)))
            .map(|s| {
                (
                    self.equivalent_bits_for(s.len, s.extended) * bit,
                    s.hz.recip(),
                )
            })
            .collect();
        let secs = Duration::from_secs_f64;
        let mut next = 0;
        axes.iter()
            .zip(due)
            .map(|(t, &d)| {
                let background = (0..t.background.len())
                    .map(|k| response(&set, next + k, bit).map(secs))
                    .collect::<Result<Vec<_>, _>>()?;
                let command = if d {
                    secs(response(&set, next + background.len(), bit)?)
                } else {
                    Duration::ZERO
                };
                next += background.len() + usize::from(d);
                Ok(Responses {
                    command,
                    background,
                })
            })
            .collect()
    }
}

/// Response of message `i` of `set` (frame time, period; lower index wins arbitration) over its busy period, which may span several of its own releases.
fn response(set: &[(f64, f64)], i: usize, bit: f64) -> Result<f64, Overloaded> {
    let (c, t) = set[i];
    let blocking = set[i + 1..].iter().map(|m| m.0).fold(0.0, f64::max);
    let fixpoint = |base: f64, slack: f64| {
        let mut w = base;
        for _ in 0..MAX_ITERATIONS {
            let next = base
                + set[..i]
                    .iter()
                    .map(|&(ck, tk)| ((w + slack) / tk).ceil() * ck)
                    .sum::<f64>();
            if (next - w).abs() < 1e-12 {
                return Ok(w);
            }
            if next > HORIZON_S {
                break;
            }
            w = next;
        }
        Err(Overloaded)
    };
    // Length of the busy period at this priority, including this stream's own releases.
    let busy = {
        let mut b = blocking + c;
        for _ in 0..MAX_ITERATIONS {
            let next = blocking
                + set[..=i]
                    .iter()
                    .map(|&(ck, tk)| (b / tk).ceil() * ck)
                    .sum::<f64>();
            if (next - b).abs() < 1e-12 {
                break;
            }
            if next > HORIZON_S {
                return Err(Overloaded);
            }
            b = next;
        }
        b
    };
    let releases = (busy / t).ceil().max(1.0) as usize;
    (0..releases).try_fold(0.0f64, |worst, q| {
        let queued = blocking + q as f64 * c;
        Ok(worst.max(fixpoint(queued, bit)? + c - q as f64 * t))
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can::bus_load::Stream;

    fn traffic(command_hz: f64) -> AxisTraffic {
        AxisTraffic {
            command: Stream {
                len: 8,
                hz: command_hz,
                extended: false,
            },
            background: vec![
                Stream {
                    len: 8,
                    hz: 200.0,
                    extended: false,
                },
                Stream {
                    len: 1,
                    hz: 166.0,
                    extended: false,
                },
            ],
        }
    }

    #[test]
    fn a_lone_stream_waits_for_nothing_but_a_frame_in_flight() {
        let budget = BusBudget::new(1_000_000, 0.7);
        let one = AxisTraffic {
            command: Stream {
                len: 8,
                hz: 100.0,
                extended: false,
            },
            background: vec![],
        };
        let r = budget.responses(1, &one).unwrap();
        let frame = budget.equivalent_bits(8) / 1e6;
        assert!((r.command.as_secs_f64() - frame).abs() < 1e-9, "{r:?}");
    }

    #[test]
    fn responses_grow_with_the_axes_sharing_the_bus_and_are_longest_for_the_lowest_priority() {
        let budget = BusBudget::new(1_000_000, 0.7);
        let (few, many) = (
            budget.responses(2, &traffic(500.0)).unwrap(),
            budget.responses(6, &traffic(500.0)).unwrap(),
        );
        assert!(many.command > few.command && many.background[0] > few.background[0]);
    }

    #[test]
    fn faster_framing_shortens_the_queue() {
        let classic = BusBudget::new(1_000_000, 0.7);
        let fd = BusBudget::fd(1_000_000, 5_000_000, 0.7);
        let t = traffic(1000.0);
        assert!(fd.responses(4, &t).unwrap().command < classic.responses(4, &t).unwrap().command);
    }

    #[test]
    fn a_bus_over_capacity_is_overloaded_whatever_the_utilisation_limit() {
        let budget = BusBudget::new(1_000_000, 0.7);
        assert_eq!(budget.responses(12, &traffic(1000.0)), Err(Overloaded));
    }

    #[test]
    fn the_analysis_bounds_a_simulated_critical_instant_within_one_blocking_frame() {
        let budget = BusBudget::new(1_000_000, 0.7);
        let t = traffic(500.0);
        let r = budget.responses(5, &t).unwrap();
        // Every stream of 5 axes released at t = 0 on an idle bus, arbitrated by rank, repeated for a second.
        let bit = 1e-6;
        let streams: Vec<_> = t.background.iter().chain([&t.command]).collect();
        let set: Vec<(f64, f64)> = (0..5)
            .flat_map(|_| &streams)
            .map(|s| {
                (
                    budget.equivalent_bits_for(s.len, s.extended) * bit,
                    s.hz.recip(),
                )
            })
            .collect();
        let (mut free, mut worst) = (0.0f64, vec![0.0f64; streams.len()]);
        let mut next = vec![0.0f64; set.len()];
        while free < 1.0 {
            let ready = |i: &usize| next[*i] <= free + 1e-12;
            let pick = (0..set.len())
                .find(ready)
                .or_else(|| (0..set.len()).min_by(|&a, &b| next[a].total_cmp(&next[b])));
            let i = pick.unwrap();
            free = free.max(next[i]) + set[i].0;
            let slot = i % streams.len();
            worst[slot] = worst[slot].max(free - next[i]);
            next[i] += set[i].1;
        }
        let blocking = set.iter().map(|m| m.0).fold(0.0, f64::max);
        let bound = [r.background[0], r.background[1], r.command];
        for (sim, bound) in worst.iter().zip(bound) {
            let bound = bound.as_secs_f64();
            assert!(
                *sim <= bound + 1e-9 && *sim >= bound - blocking - 1e-9,
                "{sim} vs {bound}"
            );
        }
    }

    #[test]
    fn a_detection_whose_tolerance_queuing_alone_exceeds_is_rejected() {
        let budget = BusBudget::new(1_000_000, 0.7);
        let codec = crate::can::odrive::ODrive::<1>::new([1]).unwrap();
        let fast = Detection::FAST;
        let traffic = codec.traffic(500.0, &fast);
        assert_eq!(fast.check_queuing(&budget, 6, &traffic), Ok(()));
        let tight = Detection {
            estimate_tolerance: 1.05,
            ..fast
        };
        let err = tight.check_queuing(&budget, 6, &codec.traffic(500.0, &tight));
        assert!(
            matches!(
                err,
                Err(QueuingError::Late {
                    stream: "estimates",
                    ..
                })
            ),
            "{err:?}"
        );
        let slow = codec.traffic(1000.0, &Detection::FAST_1KHZ);
        assert!(
            Detection::FAST_1KHZ
                .check_queuing(&budget, 12, &slow)
                .is_err(),
            "12 axes at 1 kHz exceed one bus"
        );
    }
}
