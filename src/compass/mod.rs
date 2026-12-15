//! Everything specific to the compass on the CAN bus (spec p. 4-6).

pub mod decode;
pub mod history;

use decode::{Reading, is_compass};
use history::{History, Sample};

/// Reported by `get_state` (spec p. 7).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CompassStats {
    /// Time of the newest frame that was not bad.
    pub last_t_ms: Option<u64>,
    /// Newest usable heading.
    pub last_heading_cdeg: Option<u16>,
    pub samples: u64,
    pub unusable: u64,
    pub bad_frames: u64,
}

#[derive(Debug)]
pub struct Compass<'a> {
    address: u8,
    history: History<'a>,
    stats: CompassStats,
}

impl<'a> Compass<'a> {
    pub fn new(address: u8, history: History<'a>) -> Self {
        Self {
            address,
            history,
            stats: CompassStats::default(),
        }
    }

    /// Handles one CAN frame. Returns `None` if it is not from the compass (spec p. 5) or is
    /// bad (spec p. 6).
    pub fn receive(&mut self, id: u32, data: &[u8], t_ms: u64) -> Option<Reading> {
        if !is_compass(id, self.address) {
            return None;
        }

        // Bad: not exactly 8 data bytes, or not later than the previous frame (spec p. 6).
        let in_order = self.stats.last_t_ms.is_none_or(|last| t_ms > last);
        let (Ok(data), true) = (data.try_into(), in_order) else {
            self.stats.bad_frames += 1;
            return None;
        };

        let reading = Reading::decode(data, t_ms);
        // Every frame that is not bad counts, unusable ones too (spec p. 7).
        self.stats.last_t_ms = Some(t_ms);
        if let Some(heading_cdeg) = reading.heading_cdeg {
            self.stats.samples += 1;
            self.stats.last_heading_cdeg = Some(heading_cdeg);
            self.history.push(Sample { t_ms, heading_cdeg });
        } else {
            self.stats.unusable += 1;
        }
        Some(reading)
    }

    pub fn history(&self) -> &History<'a> {
        &self.history
    }

    pub fn stats(&self) -> CompassStats {
        self.stats
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: u32 = 0x0CFF_102A;
    const GOOD: [u8; 8] = [0x64, 0, 0, 0, 1, 0, 0, 0]; // 1.00 degrees
    const UNAVAILABLE: [u8; 8] = [0xFF, 0xFF, 0, 0, 1, 0, 0, 0];

    #[test]
    fn other_traffic_is_ignored_without_counting() {
        let mut storage = [Sample::default(); 4];
        let mut c = Compass::new(42, History::new(1000, &mut storage));
        assert_eq!(c.receive(0x0CFF_102B, &GOOD, 1000), None);
        assert_eq!(c.receive(0x0CFF_112A, &[], 1000), None);
        assert_eq!(c.stats(), CompassStats::default());
    }

    #[test]
    fn bad_frames_change_nothing_but_their_counter() {
        let mut storage = [Sample::default(); 4];
        let mut c = Compass::new(42, History::new(1000, &mut storage));
        c.receive(ID, &GOOD, 1000);
        let before = c.stats();

        assert_eq!(c.receive(ID, &GOOD[..7], 2000), None); // too short
        assert_eq!(c.receive(ID, &[0; 9], 2000), None); // too long
        assert_eq!(c.receive(ID, &GOOD, 1000), None); // same time
        assert_eq!(c.receive(ID, &GOOD, 999), None); // earlier
        assert_eq!(
            c.stats(),
            CompassStats {
                bad_frames: 4,
                ..before
            }
        );
        assert!(c.receive(ID, &GOOD, 1001).is_some());
    }

    #[test]
    fn unusable_frames_advance_time_but_are_not_kept() {
        let mut storage = [Sample::default(); 4];
        let mut c = Compass::new(42, History::new(1000, &mut storage));
        c.receive(ID, &GOOD, 1000);
        let reading = c.receive(ID, &UNAVAILABLE, 1050).unwrap();

        assert_eq!(reading.heading_cdeg, None);
        assert_eq!(
            c.stats(),
            CompassStats {
                last_t_ms: Some(1050),
                last_heading_cdeg: Some(100),
                samples: 1,
                unusable: 1,
                bad_frames: 0,
            }
        );
        assert_eq!(c.history().around(1050).1, None);
        assert_eq!(c.receive(ID, &GOOD, 1050), None); // not later than the unusable one
    }

    #[test]
    fn counters_add_up_and_the_newest_usable_heading_is_reported() {
        let mut storage = [Sample::default(); 4];
        let mut c = Compass::new(42, History::new(1000, &mut storage));
        c.receive(ID, &GOOD, 1000);
        c.receive(ID, &[0xC8, 0, 0, 0, 1, 0, 0, 0], 1050); // 2.00 degrees
        c.receive(ID, &UNAVAILABLE, 1100);
        c.receive(ID, &UNAVAILABLE, 1150);
        assert_eq!(
            c.stats(),
            CompassStats {
                last_t_ms: Some(1150),
                last_heading_cdeg: Some(200),
                samples: 2,
                unusable: 2,
                bad_frames: 0,
            }
        );
    }

    #[test]
    fn full_size_history_fits_the_worst_case() {
        let mut storage = std::vec![Sample::default(); history::MAX_SAMPLES];
        let mut c = Compass::new(42, History::new(600_000, &mut storage));
        for t in 0..=600_000 {
            c.receive(ID, &GOOD, t);
        }
        assert!(c.history().around(0).0.is_some()); // the oldest is still kept
        c.receive(ID, &GOOD, 600_001);
        assert!(c.history().around(0).0.is_none());
    }
}
