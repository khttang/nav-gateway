//! Recent usable compass samples, in a ring buffer ordered by time.

/// Enough for the longest allowed `history_ms` (600,000) with a sample every millisecond.
pub const MAX_SAMPLES: usize = 600_001;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    pub t_ms: u64,
    pub heading_cdeg: u16,
}

impl Sample {
    /// Filler for unused storage.
    pub const EMPTY: Self = Self {
        t_ms: 0,
        heading_cdeg: 0,
    };
}

#[derive(Debug)]
pub struct History<'a> {
    storage: &'a mut [Sample],
    /// Where the oldest sample is in `storage`.
    start: usize,
    len: usize,
    history_ms: u64,
}

impl<'a> History<'a> {
    /// `storage` should hold `history_ms + 1` samples. With less, the oldest are dropped early.
    pub fn new(history_ms: u32, storage: &'a mut [Sample]) -> Self {
        Self {
            storage,
            start: 0,
            len: 0,
            history_ms: history_ms.into(),
        }
    }

    /// Adds a sample, which must be later than all others, and drops those now too old.
    pub fn push(&mut self, sample: Sample) {
        while let Some(oldest) = self.get(0)
            && (sample.t_ms.saturating_sub(oldest.t_ms) > self.history_ms
                || self.len == self.storage.len())
        {
            self.start = self.slot(1);
            self.len -= 1;
        }

        let end = self.slot(self.len);
        if let Some(slot) = self.storage.get_mut(end) {
            *slot = sample;
            self.len += 1;
        }
    }

    /// The nearest samples at or before `t_ms`, and at or after it.
    /// A sample at exactly `t_ms` is returned as both.
    pub fn around(&self, t_ms: u64) -> (Option<Sample>, Option<Sample>) {
        // Binary search for the first sample at or after t_ms.
        let mut low = 0;
        let mut high = self.len;
        while low < high {
            let middle = low + (high - low) / 2;
            if self.get(middle).is_some_and(|s| s.t_ms < t_ms) {
                low = middle + 1;
            } else {
                high = middle;
            }
        }

        let after = self.get(low);
        let before = match after {
            Some(sample) if sample.t_ms == t_ms => after,
            _ => low.checked_sub(1).and_then(|i| self.get(i)),
        };
        (before, after)
    }

    /// The sample at `index`, counting from the oldest.
    fn get(&self, index: usize) -> Option<Sample> {
        if index >= self.len {
            return None;
        }
        self.storage.get(self.slot(index)).copied()
    }

    /// The place in `storage` that is `index` after the oldest sample. `index` is at most
    /// `storage.len()`, so one subtraction is enough to wrap around.
    fn slot(&self, index: usize) -> usize {
        let slot = self.start + index;
        if slot >= self.storage.len() {
            slot - self.storage.len()
        } else {
            slot
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn sample(t_ms: u64) -> Sample {
        Sample {
            t_ms,
            heading_cdeg: (t_ms % 36_000) as u16,
        }
    }

    fn times(history: &History) -> Vec<u64> {
        (0..history.len)
            .map(|i| history.get(i).unwrap().t_ms)
            .collect()
    }

    #[test]
    fn around_finds_neighbours_and_exact_matches() {
        let mut storage = [Sample::EMPTY; 8];
        let mut h = History::new(1000, &mut storage);
        assert_eq!(h.around(5), (None, None));

        h.push(sample(100));
        h.push(sample(200));
        assert_eq!(h.around(50), (None, Some(sample(100))));
        assert_eq!(h.around(100), (Some(sample(100)), Some(sample(100))));
        assert_eq!(h.around(150), (Some(sample(100)), Some(sample(200))));
        assert_eq!(h.around(250), (Some(sample(200)), None));
    }

    #[test]
    fn age_limit_is_inclusive() {
        let mut storage = [Sample::EMPTY; 8];
        let mut h = History::new(100, &mut storage);
        h.push(sample(1000));
        h.push(sample(1100));
        assert_eq!(times(&h), [1000, 1100]);
        h.push(sample(1101));
        assert_eq!(times(&h), [1100, 1101]);
    }

    #[test]
    fn history_plus_one_slots_are_enough() {
        let mut storage = [Sample::EMPTY; 11];
        let mut h = History::new(10, &mut storage);
        for t in 0..100 {
            h.push(sample(t));
        }
        assert_eq!(times(&h), (89..100).collect::<Vec<_>>());
    }

    #[test]
    fn short_storage_drops_the_oldest_and_never_panics() {
        let mut storage = [Sample::EMPTY; 3];
        let mut h = History::new(1000, &mut storage);
        for t in 0..10 {
            h.push(sample(t));
        }
        assert_eq!(times(&h), [7, 8, 9]);

        let mut h = History::new(1000, &mut []);
        h.push(sample(1));
        assert_eq!(h.around(1), (None, None));
    }

    #[test]
    fn agrees_with_a_simple_list() {
        let mut storage = [Sample::EMPTY; 51];
        let mut h = History::new(50, &mut storage);
        let mut list: Vec<Sample> = Vec::new();
        let mut t = 0;
        for i in 0..2_000u64 {
            t += 1 + (i * i) % 13; // uneven steps
            h.push(sample(t));
            list.push(sample(t));
            list.retain(|s| t - s.t_ms <= 50);

            for query in t.saturating_sub(60)..t + 3 {
                let before = list.iter().rev().find(|s| s.t_ms <= query).copied();
                let after = list.iter().find(|s| s.t_ms >= query).copied();
                assert_eq!(h.around(query), (before, after));
            }
        }
    }
}
