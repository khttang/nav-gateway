//! A first-in, first-out ring buffer over storage lent by the caller. Its size never
//! changes, so memory cannot grow (spec p. 3).
//!
//! Why not `VecDeque` with a length cap: it would be shorter, but it needs a heap, and
//! this library is `no_std` and never allocates. Why borrow the storage instead of owning
//! an array `[T; N]`: the event ring holds 65,536 events (2.6 MB), too big to keep inside a
//! struct that may live on the stack. The caller allocates it once at startup instead.
//! When full, `push` drops the oldest item, so the gateway keeps working and keeps the
//! newest data. No method can panic, even with zero capacity.

#[derive(Debug)]
pub struct Ring<'a, T> {
    storage: &'a mut [T],
    /// Where the oldest item is in `storage`.
    start: usize,
    len: usize,
}

impl<'a, T: Copy> Ring<'a, T> {
    /// The current contents of `storage` are ignored.
    pub fn new(storage: &'a mut [T]) -> Self {
        Self {
            storage,
            start: 0,
            len: 0,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn capacity(&self) -> usize {
        self.storage.len()
    }

    /// Adds an item at the back. If the ring is full, the oldest item is dropped.
    pub fn push(&mut self, item: T) {
        if self.len == self.capacity() {
            self.pop();
        }
        let end = self.slot(self.len);
        if let Some(slot) = self.storage.get_mut(end) {
            *slot = item;
            self.len += 1;
        }
    }

    /// Removes and returns the oldest item.
    pub fn pop(&mut self) -> Option<T> {
        let oldest = self.get(0)?;
        self.start = self.slot(1);
        self.len -= 1;
        Some(oldest)
    }

    /// The item at `index`, counting from the oldest.
    pub fn get(&self, index: usize) -> Option<T> {
        if index >= self.len {
            return None;
        }
        self.storage.get(self.slot(index)).copied()
    }

    /// All items, oldest first.
    pub fn iter(&self) -> impl Iterator<Item = T> {
        (0..self.len).filter_map(|i| self.get(i))
    }

    /// All items, oldest first, for changing them in place.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut T> {
        // The items run from `start` to the end of the storage, then on from the front.
        let (front, back) = self
            .storage
            .split_at_mut_checked(self.start)
            .unwrap_or_default();
        back.iter_mut().chain(front).take(self.len)
    }

    /// The place in `storage` that is `index` after the oldest item. `index` is at most
    /// the capacity, so one subtraction is enough to wrap around.
    fn slot(&self, index: usize) -> usize {
        let slot = self.start + index;
        if slot >= self.capacity() {
            slot - self.capacity()
        } else {
            slot
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{collections::VecDeque, vec::Vec};

    #[test]
    fn full_ring_drops_the_oldest() {
        let mut storage = [0; 3];
        let mut ring = Ring::new(&mut storage);
        for i in 1..=5 {
            ring.push(i);
        }
        assert_eq!(ring.iter().collect::<Vec<_>>(), [3, 4, 5]);
    }

    #[test]
    fn zero_capacity_never_panics() {
        let mut ring = Ring::new(&mut []);
        ring.push(1);
        assert!(ring.is_empty());
        assert_eq!(ring.pop(), None);
    }

    #[test]
    fn agrees_with_a_deque() {
        let mut storage = [0; 7];
        let mut ring = Ring::new(&mut storage);
        let mut deque = VecDeque::new();
        for i in 0..1_000 {
            // Two pops for every three pushes, so the ring fills up and overflows.
            if i % 5 < 2 {
                assert_eq!(ring.pop(), deque.pop_front());
            } else {
                ring.push(i);
                deque.push_back(i);
                if deque.len() > 7 {
                    deque.pop_front();
                }
            }
            assert!(ring.iter().eq(deque.iter().copied()));
            assert!(ring.iter_mut().eq(deque.iter_mut()));
        }
    }
}
