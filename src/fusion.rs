//! Matches each position fix with the heading at that instant (spec p. 6, "Fusion").
//!
//! Fixes wait in a queue until a compass sample at or after their time arrives, or until
//! they have waited too long. They always leave in order.

use crate::compass::history::{History, Sample};
use crate::error::SettingsError;
use crate::gnss::fix::Fix;
use crate::ring::Ring;

/// Enough for the largest allowed `max_pending` (1024, spec p. 6), plus the fix that overflows it.
pub const MAX_QUEUE: usize = 1025;

const FULL_CIRCLE: i64 = 36_000;
const HALF_CIRCLE: i64 = 18_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NavSolution {
    pub fix: Fix,
    pub heading_cdeg: Option<u16>,
}

#[derive(Debug)]
pub struct Fusion<'a> {
    pending: Ring<'a, Fix>,
    max_interp_gap_ms: u64,
    max_wait_ms: u64,
    max_pending: usize,
}

impl<'a> Fusion<'a> {
    /// Refuses storage that holds fewer than `max_pending + 1` fixes. With less, a full
    /// queue would drop its oldest fix with no nav output.
    pub fn new(
        max_interp_gap_ms: u32,
        max_wait_ms: u32,
        max_pending: usize,
        storage: &'a mut [Fix],
    ) -> Result<Self, SettingsError> {
        let needed = max_pending.saturating_add(1);
        if storage.len() < needed {
            return Err(SettingsError::FixStorageTooSmall { needed });
        }
        Ok(Self {
            pending: Ring::new(storage),
            max_interp_gap_ms: max_interp_gap_ms.into(),
            max_wait_ms: max_wait_ms.into(),
            max_pending,
        })
    }

    /// Adds a fix to the end of the queue.
    pub fn push(&mut self, fix: Fix) {
        self.pending.push(fix);
    }

    /// Removes the oldest fix if its heading is settled, following the three rules on spec
    /// p. 6. Call until it returns `None`.
    /// `now_ms` is given only when handling a tick, since only a tick ends a wait.
    pub fn resolve(&mut self, history: &History, now_ms: Option<u64>) -> Option<NavSolution> {
        let fix = self.pending.get(0)?;
        let heading_cdeg = match history.around(fix.time_ms) {
            // A sample at the fix's time, or samples on both sides (rules 1 and 2).
            (Some(before), Some(after)) => self.heading_between(before, after, fix.time_ms),
            // Only a later sample: nothing to interpolate from (rule 2).
            (None, Some(_)) => None,
            // No later sample yet: wait until a tick max_wait_ms past the fix (rule 3).
            (_, None) => {
                let deadline = fix.time_ms.saturating_add(self.max_wait_ms);
                if now_ms.is_none_or(|now| now < deadline) {
                    return None; // keep waiting
                }
                None
            }
        };
        self.pending.pop();
        Some(NavSolution { fix, heading_cdeg })
    }

    /// Gives up on the oldest fix if the queue holds more than `max_pending` (spec p. 6).
    /// Call after resolving.
    pub fn pop_overflow(&mut self) -> Option<NavSolution> {
        if self.pending.len() > self.max_pending {
            self.give_up()
        } else {
            None
        }
    }

    /// Gives up on the oldest fix.
    fn give_up(&mut self) -> Option<NavSolution> {
        self.pending.pop().map(|fix| NavSolution {
            fix,
            heading_cdeg: None,
        })
    }

    /// The `seq` of each waiting fix, oldest first.
    pub fn pending(&self) -> impl Iterator<Item = u16> {
        self.pending.iter().map(|fix| fix.seq)
    }

    fn heading_between(&self, before: Sample, after: Sample, t_ms: u64) -> Option<u16> {
        if before == after {
            return Some(before.heading_cdeg); // a sample at exactly this time
        }
        if after.t_ms - before.t_ms > self.max_interp_gap_ms {
            return None;
        }
        Some(interpolate(before, after, t_ms))
    }
}

/// The heading at `t_ms`, going the shorter way around the circle from `a` to `b`
/// (formula on spec p. 6).
/// Needs `a.t_ms < b.t_ms`, with `t_ms` between them.
fn interpolate(a: Sample, b: Sample, t_ms: u64) -> u16 {
    let start = i64::from(a.heading_cdeg);
    let end = i64::from(b.heading_cdeg);
    let delta = (end - start + HALF_CIRCLE).rem_euclid(FULL_CIRCLE) - HALF_CIRCLE;

    // The gap is at most 60,000 ms, so these products are far from overflowing.
    let elapsed = (t_ms - a.t_ms) as i64;
    let gap = (b.t_ms - a.t_ms) as i64;
    let turned = div_round(delta * elapsed, gap);
    (start + turned).rem_euclid(FULL_CIRCLE) as u16
}

/// Divides and rounds to the nearest integer, with halves away from zero (spec p. 6).
fn div_round(numerator: i64, denominator: i64) -> i64 {
    let half = denominator / 2;
    let half = if numerator < 0 { -half } else { half };
    (numerator + half) / denominator
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn sample(t_ms: u64, heading_cdeg: u16) -> Sample {
        Sample { t_ms, heading_cdeg }
    }

    fn fix(seq: u16, time_ms: u64) -> Fix {
        Fix {
            seq,
            time_ms,
            ..Fix::default()
        }
    }

    /// Resolves all it can and returns (seq, heading) pairs.
    fn resolve_all(f: &mut Fusion, h: &History, now_ms: Option<u64>) -> Vec<(u16, Option<u16>)> {
        std::iter::from_fn(|| f.resolve(h, now_ms))
            .map(|nav| (nav.fix.seq, nav.heading_cdeg))
            .collect()
    }

    #[test]
    fn interpolation_examples_from_the_spec() {
        // The worked example in the fusion rules (spec p. 6).
        assert_eq!(interpolate(sample(1000, 35900), sample(1100, 100), 1050), 0);
        // Base example, fix 1 (spec p. 8).
        assert_eq!(
            interpolate(sample(1000, 35900), sample(1050, 100), 1005),
            35920
        );
        // Uplink example (spec p. 14-15): 9.17 rounds to 9, and 9.5 rounds to 10.
        assert_eq!(
            interpolate(sample(1050, 1010), sample(1110, 1020), 1105),
            1019
        );
        assert_eq!(
            interpolate(sample(1110, 1020), sample(1210, 1030), 1205),
            1030
        );
    }

    #[test]
    fn interpolation_turns_either_way() {
        assert_eq!(interpolate(sample(0, 100), sample(100, 35900), 75), 35950);
        // Halves go away from zero when turning left too: -9.5 becomes -10.
        assert_eq!(interpolate(sample(0, 1030), sample(100, 1020), 95), 1020);
        // Exactly opposite: the spec's formula turns left.
        assert_eq!(interpolate(sample(0, 0), sample(100, 18000), 50), 27000);
    }

    #[test]
    fn div_round_matches_exact_rounding() {
        for n in -500..=500i64 {
            for d in 1..=20i64 {
                // Compare in halves: floor(|n|/d + 1/2) with the sign put back.
                let expected = (2 * n.abs() + d) / (2 * d) * n.signum();
                assert_eq!(div_round(n, d), expected, "{n}/{d}");
            }
        }
    }

    #[test]
    fn exact_match_needs_no_neighbours() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let mut h = History::new(1000, &mut samples);
        let mut f = Fusion::new(120, 250, 4, &mut fixes).unwrap();
        h.push(sample(1000, 500));
        f.push(fix(1, 1000));
        assert_eq!(resolve_all(&mut f, &h, None), [(1, Some(500))]);
    }

    #[test]
    fn interpolation_gap_limit_is_inclusive() {
        for (gap, expected) in [(120, Some(100)), (121, None)] {
            let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
            let mut h = History::new(1000, &mut samples);
            let mut f = Fusion::new(120, 250, 4, &mut fixes).unwrap();
            h.push(sample(1000, 100));
            h.push(sample(1000 + gap, 100));
            f.push(fix(1, 1050));
            assert_eq!(resolve_all(&mut f, &h, None), [(1, expected)]);
        }
    }

    #[test]
    fn fix_older_than_every_sample_gets_null() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let mut h = History::new(1000, &mut samples);
        let mut f = Fusion::new(120, 250, 4, &mut fixes).unwrap();
        h.push(sample(1000, 100));
        f.push(fix(1, 990));
        assert_eq!(resolve_all(&mut f, &h, None), [(1, None)]);
    }

    #[test]
    fn only_a_tick_at_the_deadline_ends_the_wait() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let h = History::new(1000, &mut samples);
        let mut f = Fusion::new(120, 250, 4, &mut fixes).unwrap();
        f.push(fix(1, 1000));
        f.push(fix(2, 1100));
        assert_eq!(resolve_all(&mut f, &h, None), []);
        assert_eq!(resolve_all(&mut f, &h, Some(1249)), []);
        assert_eq!(resolve_all(&mut f, &h, Some(1250)), [(1, None)]);
        assert_eq!(f.pending().collect::<Vec<_>>(), [2]);
    }

    #[test]
    fn quiet_compass_gives_null_not_the_last_heading() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let mut h = History::new(1000, &mut samples);
        let mut f = Fusion::new(120, 250, 4, &mut fixes).unwrap();
        h.push(sample(990, 500));
        f.push(fix(1, 1000));
        assert_eq!(resolve_all(&mut f, &h, Some(1249)), []);
        assert_eq!(resolve_all(&mut f, &h, Some(1250)), [(1, None)]);
    }

    #[test]
    fn zero_wait_still_waits_for_the_fix_time() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let h = History::new(1000, &mut samples);
        let mut f = Fusion::new(120, 0, 4, &mut fixes).unwrap();
        f.push(fix(1, 1000));
        assert_eq!(resolve_all(&mut f, &h, Some(999)), []);
        assert_eq!(resolve_all(&mut f, &h, Some(1000)), [(1, None)]);
    }

    #[test]
    fn one_sample_can_release_several_fixes_in_order() {
        let (mut samples, mut fixes) = ([Sample::default(); 8], [Fix::default(); 8]);
        let mut h = History::new(1000, &mut samples);
        let mut f = Fusion::new(300, 250, 4, &mut fixes).unwrap();
        h.push(sample(1000, 0));
        f.push(fix(1, 1050));
        f.push(fix(2, 1150));
        f.push(fix(3, 1250));
        h.push(sample(1200, 200));
        assert_eq!(
            resolve_all(&mut f, &h, None),
            [(1, Some(50)), (2, Some(150))]
        );
        assert_eq!(f.pending().collect::<Vec<_>>(), [3]);
    }

    #[test]
    fn overflow_gives_up_on_the_oldest() {
        let mut fixes = [Fix::default(); 3];
        let mut f = Fusion::new(120, 250, 2, &mut fixes).unwrap();
        f.push(fix(1, 1000));
        f.push(fix(2, 1100));
        assert_eq!(f.pop_overflow(), None);
        f.push(fix(3, 1200));
        let nav = f.pop_overflow().unwrap();
        assert_eq!((nav.fix.seq, nav.heading_cdeg), (1, None));
        assert_eq!(f.pop_overflow(), None);
        assert_eq!(f.pending().collect::<Vec<_>>(), [2, 3]);
    }

    #[test]
    fn storage_must_hold_max_pending_plus_one() {
        let mut fixes = [Fix::default(); 3];
        assert!(Fusion::new(120, 250, 2, &mut fixes).is_ok());
        assert_eq!(
            Fusion::new(120, 250, 2, &mut fixes[..2]).err(),
            Some(SettingsError::FixStorageTooSmall { needed: 3 })
        );
    }
}
