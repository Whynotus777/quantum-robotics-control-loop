//! Automatic axis-to-bus assignment under a per-bus utilisation budget (balanced blocks of neighbouring axes, each bus checked against the same worst-case arithmetic as a single bus), with a config-time error that says how many buses the config needs, so spreading axes over CAN interfaces is decided by the budget instead of by hand.
//!
//! Axes are assumed to carry identical traffic and every bus the same speed, so the best assignment is the most even one:
//! contiguous blocks (axis 0.. on bus 0, the next on bus 1, ...) whose sizes differ by at most one. A bus count above the
//! axis count leaves the extra buses unused.

use std::fmt;

use super::bus_load::{AxisTraffic, BusBudget, BusLoad, BusLoadError};

/// Which bus carries each axis, with the computed worst-case load of every bus used.
#[derive(Debug, Clone)]
pub struct Assignment<const N: usize> {
    pub bus_of: [u8; N],
    /// Axes carried and worst-case load, per bus.
    pub loads: Vec<(usize, BusLoad)>,
}

impl<const N: usize> Assignment<N> {
    /// Buses actually used.
    pub fn buses(&self) -> usize {
        self.loads.len()
    }

    /// The axes on `bus` as a bit mask (bit i is axis i).
    pub fn mask(&self, bus: usize) -> u64 {
        (0..N)
            .filter(|&i| usize::from(self.bus_of[i]) == bus)
            .fold(0, |mask, i| mask | (1u64 << i))
    }
}

/// No assignment of the axes to the given buses fits the budget.
#[derive(Debug, Clone, Copy)]
pub struct ShardError {
    pub axes: usize,
    pub buses: usize,
    /// Axes on the fullest bus of the best (most even) assignment.
    pub busiest: usize,
    /// Why that bus does not fit, with what would.
    pub source: BusLoadError,
    /// Fewest buses of this speed that would carry the axes; `None` if one axis alone exceeds the budget.
    pub min_buses: Option<usize>,
}

impl fmt::Display for ShardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.buses == 1 {
            return self.source.fmt(f);
        }
        write!(
            f,
            "{} axes over {} buses leave {} on the busiest: {}",
            self.axes, self.buses, self.busiest, self.source
        )?;
        match self.min_buses {
            Some(n) => write!(f, "; {n} buses of this speed would carry them"),
            None => write!(
                f,
                "; no number of buses helps, since one axis alone exceeds the budget"
            ),
        }
    }
}

impl std::error::Error for ShardError {}

/// Splits `N` axes with `traffic` over up to `buses` buses (at least one) so that every bus is within `budget`.
pub fn assign<const N: usize>(
    budget: &BusBudget,
    buses: usize,
    traffic: &AxisTraffic,
) -> Result<Assignment<N>, ShardError> {
    assert!(buses > 0, "at least one bus");
    let used = buses.min(N);
    let (base, extra) = (N / used, N % used);
    let busiest = base + usize::from(extra > 0);
    let mut loads = Vec::with_capacity(used);
    let mut bus_of = [0u8; N];
    let mut next = 0;
    for bus in 0..used {
        let size = base + usize::from(bus < extra);
        let load = budget.check(size, traffic).map_err(|source| ShardError {
            axes: N,
            buses,
            busiest,
            source,
            min_buses: (source.max_axes > 0).then(|| N.div_ceil(source.max_axes)),
        })?;
        bus_of[next..next + size].fill(bus as u8);
        loads.push((size, load));
        next += size;
    }
    Ok(Assignment { bus_of, loads })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::can::bus_load::Stream;
    use crate::can::detection::Detection;
    use crate::can::ODrive;

    fn fast(loop_hz: f64) -> AxisTraffic {
        ODrive::<1>::new([1])
            .unwrap()
            .traffic(loop_hz, &Detection::FAST)
    }

    const MBIT: BusBudget = BusBudget::new(1_000_000, 0.7);

    #[test]
    fn axes_split_into_even_contiguous_blocks() {
        let a = assign::<10>(&MBIT, 4, &fast(100.0)).unwrap();
        assert_eq!(a.bus_of, [0, 0, 0, 1, 1, 1, 2, 2, 3, 3]);
        assert_eq!(
            a.loads.iter().map(|l| l.0).collect::<Vec<_>>(),
            [3, 3, 2, 2]
        );
        assert_eq!(a.mask(1), 0b11_1000);
        assert!(a
            .loads
            .windows(2)
            .all(|w| w[0].1.utilisation >= w[1].1.utilisation));
    }

    #[test]
    fn spare_buses_stay_unused() {
        let a = assign::<2>(&MBIT, 4, &fast(500.0)).unwrap();
        assert_eq!((a.buses(), a.bus_of), (2, [0, 1]));
    }

    #[test]
    fn one_bus_is_the_plain_budget_check() {
        let err = assign::<12>(&MBIT, 1, &fast(500.0)).unwrap_err();
        assert_eq!(err.to_string(), err.source.to_string());
        assert_eq!(err.min_buses, Some(2));
    }

    #[test]
    fn a_config_no_assignment_fits_names_the_buses_it_needs() {
        // 24 FAST axes at 500 Hz: 6 per bus is 58 % of 1 Mbit/s, 12 per bus is 116 %.
        let err = assign::<24>(&MBIT, 2, &fast(500.0)).unwrap_err();
        assert_eq!(
            (err.busiest, err.source.max_axes, err.min_buses),
            (12, 7, Some(4))
        );
        let text = err.to_string();
        assert!(
            text.contains("24 axes over 2 buses leave 12 on the busiest")
                && text.contains("4 buses of this speed"),
            "{text}"
        );
        assert!(assign::<24>(&MBIT, 4, &fast(500.0)).is_ok());
    }

    #[test]
    fn an_axis_that_cannot_fit_alone_says_more_buses_do_not_help() {
        let heavy = AxisTraffic {
            command: Stream {
                len: 8,
                hz: 10_000.0,
            },
            background: vec![],
        };
        let err = assign::<4>(&MBIT, 4, &heavy).unwrap_err();
        assert_eq!(err.min_buses, None);
        assert!(
            err.to_string().contains("no number of buses helps"),
            "{err}"
        );
    }
}
