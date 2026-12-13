//! Which joints are commanded in which loop cycle: every joint has a period of whole cycles and a slot within it, and slow joints are spread over the slots so no cycle carries more commands than it must.

/// Most cycles in one repeat of a schedule (the least common multiple of its periods).
pub const MAX_HYPERPERIOD: u32 = 64;

/// Joint `j` is commanded in cycles `c` with `c % period[j] == slot[j]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Schedule<const N: usize> {
    pub period: [u32; N],
    pub slot: [u32; N],
}

impl<const N: usize> Schedule<N> {
    /// Every joint in every cycle.
    pub const EVERY_CYCLE: Self = Self {
        period: [1; N],
        slot: [0; N],
    };

    pub fn due(&self, cycle: u64, joint: usize) -> bool {
        cycle % u64::from(self.period[joint]) == u64::from(self.slot[joint])
    }

    /// The joints commanded every cycle (bit `j` for joint `j`): a new sample waits for these, and slow joints' latest feedback is carried.
    pub fn every_cycle(&self) -> u64 {
        (0..N)
            .filter(|&j| self.period[j] == 1)
            .fold(0, |mask, j| mask | (1 << j))
    }
}

/// Cycles in one repeat of `periods`, or `None` if that is over [`MAX_HYPERPERIOD`].
pub fn hyperperiod(periods: &[u32]) -> Option<u32> {
    fn gcd(a: u32, b: u32) -> u32 {
        if b == 0 {
            a
        } else {
            gcd(b, a % b)
        }
    }
    periods.iter().try_fold(1u32, |h, &p| {
        let g = gcd(h, p);
        (h / g).checked_mul(p).filter(|&l| l <= MAX_HYPERPERIOD)
    })
}

/// A slot for every joint of one bus: the explicit ones are kept, and the rest go slowest first into the slot whose busiest cycle carries the fewest commands, so slow joints land in different cycles.
pub fn spread(periods: &[u32], explicit: &[Option<u32>]) -> Vec<u32> {
    let cycles = hyperperiod(periods).unwrap_or(1) as usize;
    let mut load = vec![0u32; cycles];
    let mut slot = vec![0u32; periods.len()];
    let place = |load: &mut [u32], period: u32, slot: u32| {
        for c in (slot as usize..load.len()).step_by(period as usize) {
            load[c] += 1;
        }
    };
    for (j, e) in explicit.iter().enumerate() {
        if let Some(s) = *e {
            slot[j] = s;
            place(&mut load, periods[j], s);
        }
    }
    let mut free: Vec<usize> = (0..periods.len())
        .filter(|&j| explicit[j].is_none())
        .collect();
    free.sort_by_key(|&j| std::cmp::Reverse(periods[j]));
    for j in free {
        let busiest = |s: u32| {
            (s as usize..cycles)
                .step_by(periods[j] as usize)
                .map(|c| load[c])
                .max()
                .unwrap_or(0)
        };
        slot[j] = (0..periods[j]).min_by_key(|&s| busiest(s)).unwrap_or(0);
        place(&mut load, periods[j], slot[j]);
    }
    slot
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_joint_is_due_once_per_period_in_its_slot() {
        let s = Schedule::<3> {
            period: [1, 4, 4],
            slot: [0, 1, 3],
        };
        let due = |j| (0..8).filter(|&c| s.due(c, j)).collect::<Vec<_>>();
        assert_eq!(
            (due(0), due(1), due(2)),
            ((0..8).collect(), vec![1, 5], vec![3, 7])
        );
        assert_eq!(s.every_cycle(), 0b001);
    }

    #[test]
    fn slow_joints_spread_over_different_cycles() {
        assert_eq!(spread(&[4, 4, 4, 4], &[None; 4]), [0, 1, 2, 3]);
        // Two 250 Hz joints and a 500 Hz one at a 1 kHz loop: the 500 Hz joint takes one parity, the 250 Hz joints the other's two phases.
        let slots = spread(&[4, 4, 2], &[None; 3]);
        let mut count = [0; 4];
        for (j, &p) in [4u32, 4, 2].iter().enumerate() {
            (slots[j] as usize..4)
                .step_by(p as usize)
                .for_each(|c| count[c] += 1);
        }
        assert!(count.iter().all(|&n| n <= 2), "{slots:?} {count:?}");
        assert_eq!(*count.iter().max().unwrap(), 2);
        // An explicit slot is kept and the rest avoid it.
        assert_eq!(spread(&[4, 4], &[Some(2), None]), [2, 0]);
    }

    #[test]
    fn the_hyperperiod_is_the_least_common_multiple_up_to_a_limit() {
        assert_eq!(hyperperiod(&[1, 4, 2]), Some(4));
        assert_eq!(hyperperiod(&[4, 6]), Some(12));
        assert_eq!(hyperperiod(&[7, 11]), None);
    }
}
