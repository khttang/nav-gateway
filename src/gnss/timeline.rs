//! Follows the receiver's sequence numbers: detects restarts, counts lost fixes, and
//! repairs bad timestamps (spec p. 5).

use super::fix::Fix;

/// A larger step in `seq` than this, or no step at all, means the receiver restarted
/// (spec p. 5). The step is counted mod 65536, so `seq` wrapping from 65535 to 0 is a step of 1.
const MAX_STEP: u16 = 32767;

/// The newest accepted fix.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Last {
    pub seq: u16,
    /// Corrected time.
    pub time_ms: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Accepted {
    /// The fix, with its corrected time.
    pub fix: Fix,
    /// The receiver's timestamp was bad and has been replaced.
    pub corrected: bool,
    /// The receiver restarted, and this fix is the first of a new timeline.
    pub restarted: bool,
}

#[derive(Debug)]
pub struct Timeline {
    gnss_period_ms: u64,
    max_jitter_ms: u64,
    last: Option<Last>,
    lost_fixes: u64,
    restarts: u64,
}

impl Timeline {
    pub fn new(gnss_period_ms: u32, max_jitter_ms: u32) -> Self {
        Self {
            gnss_period_ms: gnss_period_ms.into(),
            max_jitter_ms: max_jitter_ms.into(),
            last: None,
            lost_fixes: 0,
            restarts: 0,
        }
    }

    pub fn accept(&mut self, mut fix: Fix) -> Accepted {
        let mut corrected = false;
        let mut restarted = false;

        // Spec p. 5, "Sequence Numbers and Restarts" and "Timestamp Correction".
        // The first fix of all, and the first after a restart, keep their timestamps.
        if let Some(last) = self.last {
            let step = fix.seq.wrapping_sub(last.seq);
            if (1..=MAX_STEP).contains(&step) {
                // A step of d means d - 1 fixes were lost (spec p. 5).
                self.lost_fixes += u64::from(step) - 1;

                // The spec asks for exact arithmetic that never overflows (p. 5).
                // Fix times are below 2^63 and one step adds less than 2^31, so reaching
                // the saturation point would take billions of consecutive bad timestamps.
                let expected = last
                    .time_ms
                    .saturating_add(u64::from(step) * self.gnss_period_ms);
                // Off by more than max_jitter_ms: use the expected time (spec p. 5).
                if fix.time_ms.abs_diff(expected) > self.max_jitter_ms {
                    fix.time_ms = expected;
                    corrected = true;
                }
            } else {
                // A restart when seq was high can look like a step forward and be missed:
                // see harness/tests/examples/restart_missed.txt. The spec's rule is kept.
                self.restarts += 1;
                restarted = true;
            }
        }

        self.last = Some(Last {
            seq: fix.seq,
            time_ms: fix.time_ms,
        });
        Accepted {
            fix,
            corrected,
            restarted,
        }
    }

    pub fn last(&self) -> Option<Last> {
        self.last
    }

    pub fn lost_fixes(&self) -> u64 {
        self.lost_fixes
    }

    pub fn restarts(&self) -> u64 {
        self.restarts
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn timeline() -> Timeline {
        Timeline::new(100, 10)
    }

    /// Accepts a fix and returns (corrected time, corrected, restarted).
    fn accept(timeline: &mut Timeline, seq: u16, time_ms: u64) -> (u64, bool, bool) {
        let a = timeline.accept(Fix {
            seq,
            time_ms,
            lat: 0,
            lon: 0,
            sog_cmps: None,
            fix_type: 1,
            sats: 5,
        });
        (a.fix.time_ms, a.corrected, a.restarted)
    }

    /// Fixes 1, 2 and 4 of the base example (spec p. 8), then a restart of our own.
    #[test]
    fn spec_example() {
        let mut t = timeline();
        assert_eq!(accept(&mut t, 1, 1005), (1005, false, false));
        assert_eq!(accept(&mut t, 2, 9999), (1105, true, false));
        assert_eq!(accept(&mut t, 4, 1305), (1305, false, false)); // fix 3 was lost
        assert_eq!(accept(&mut t, 0, 5000), (5000, false, true));
        assert_eq!(t.lost_fixes(), 1);
        assert_eq!(t.restarts(), 1);
        assert_eq!(
            t.last(),
            Some(Last {
                seq: 0,
                time_ms: 5000
            })
        );
    }

    #[test]
    fn jitter_limit_is_inclusive_in_both_directions() {
        for (time_ms, expected) in [
            (1110, (1110, false, false)),
            (1111, (1100, true, false)),
            (1090, (1090, false, false)),
            (1089, (1100, true, false)),
        ] {
            let mut t = timeline();
            accept(&mut t, 1, 1000);
            assert_eq!(accept(&mut t, 2, time_ms), expected);
        }
    }

    #[test]
    fn jitter_within_the_limit_moves_the_next_expected_time() {
        let mut t = timeline();
        accept(&mut t, 1, 1000);
        accept(&mut t, 2, 1110);
        assert_eq!(accept(&mut t, 3, 1220), (1220, false, false));
    }

    #[test]
    fn lost_fixes_add_up_and_survive_a_restart() {
        let mut t = timeline();
        accept(&mut t, 1, 1000);
        accept(&mut t, 3, 1200); // lost 2
        accept(&mut t, 4, 1300);
        accept(&mut t, 8, 1700); // lost 5, 6, and 7
        assert_eq!(t.lost_fixes(), 4);

        accept(&mut t, 0, 50); // restart
        assert_eq!(t.lost_fixes(), 4);
    }

    #[test]
    fn seq_wraps_without_a_restart() {
        let mut t = timeline();
        accept(&mut t, 65535, 1000);
        assert_eq!(accept(&mut t, 0, 1100), (1100, false, false));
        assert_eq!(t.lost_fixes(), 0);
    }

    #[test]
    fn restart_boundary() {
        let mut t = timeline();
        accept(&mut t, 0, 0);
        assert_eq!(accept(&mut t, 32767, 3_276_700), (3_276_700, false, false));
        assert_eq!(t.lost_fixes(), 32766);

        let mut t = timeline();
        accept(&mut t, 0, 0);
        assert_eq!(accept(&mut t, 32768, 7), (7, false, true));
        assert_eq!(accept(&mut t, 32768, 8), (8, false, true)); // repeated seq
        assert_eq!(t.lost_fixes(), 0);
        assert_eq!(t.restarts(), 2);
    }

    #[test]
    fn times_near_the_limit_stay_exact() {
        let max = (1u64 << 63) - 1;
        let mut t = Timeline::new(60_000, 0);
        accept(&mut t, 0, max);
        let expected = max + 32767 * 60_000;
        assert_eq!(accept(&mut t, 32767, 0), (expected, true, false));
    }

    /// The spec trusts the first timestamp, so a bad one shifts the whole timeline.
    #[test]
    fn bad_first_timestamp_is_kept_until_the_next_restart() {
        let mut t = timeline();
        accept(&mut t, 1, 900_000);
        assert_eq!(accept(&mut t, 2, 1100), (900_100, true, false));
        assert_eq!(accept(&mut t, 3, 1200), (900_200, true, false));

        assert_eq!(accept(&mut t, 0, 50), (50, false, true)); // restart
        assert_eq!(accept(&mut t, 1, 150), (150, false, false));
    }

    /// Known weakness of the spec's rule: going from 40000 back to 0 looks like going
    /// forward by 25536. The restart is missed, and good timestamps get replaced.
    #[test]
    fn restart_from_a_high_seq_is_mistaken_for_lost_fixes() {
        let mut t = timeline();
        assert_eq!(accept(&mut t, 40000, 4_000_000), (4_000_000, false, false));
        assert_eq!((t.lost_fixes(), t.restarts()), (0, 0));

        // The receiver reboots and is back 5 seconds later with a good clock. The step
        // from 40000 to 0 is 25536, so 25535 fixes are counted as lost and no restart.
        assert_eq!(accept(&mut t, 0, 4_005_000), (6_553_600, true, false));
        assert_eq!((t.lost_fixes(), t.restarts()), (25535, 0));

        // Each later fix is a step of 1: nothing more is lost, but its time is replaced too.
        assert_eq!(accept(&mut t, 1, 4_005_100), (6_553_700, true, false));
        assert_eq!((t.lost_fixes(), t.restarts()), (25535, 0));
        assert_eq!(accept(&mut t, 2, 4_005_200), (6_553_800, true, false));
        assert_eq!((t.lost_fixes(), t.restarts()), (25535, 0));
    }
}
