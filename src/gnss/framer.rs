//! Finds valid frames in the noisy serial byte stream (spec p. 5, "Framing").
//!
//! Frame layout (spec p. 4): sync `A5 5A`, msg_id (1), length (2, little-endian), payload, CRC (2).
//! The CRC covers msg_id, length, and payload.

use super::crc::crc16;

const SYNC: [u8; 2] = [0xA5, 0x5A];
const HEADER_LEN: usize = 5;
const CRC_LEN: usize = 2;
const MAX_PAYLOAD: usize = 256; // spec p. 4
const MAX_FRAME: usize = HEADER_LEN + MAX_PAYLOAD + CRC_LEN;

#[derive(Debug, Clone)]
pub struct Frame {
    pub msg_id: u8,
    len: usize,
    bytes: [u8; MAX_PAYLOAD],
}

impl Frame {
    fn new(msg_id: u8, payload: &[u8]) -> Self {
        let mut frame = Self {
            msg_id,
            len: payload.len(),
            bytes: [0; MAX_PAYLOAD],
        };
        for (to, from) in frame.bytes.iter_mut().zip(payload) {
            *to = *from;
        }
        frame
    }

    pub fn payload(&self) -> &[u8] {
        self.bytes.get(..self.len).unwrap_or_default()
    }
}

/// Counters reported by `get_state` (spec p. 7).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FramerStats {
    pub frames: u64,
    pub crc_errors: u64,
    pub length_errors: u64,
    pub skipped_bytes: u64,
}

/// Push one byte at a time, and after each byte call `next_frame` until it returns `None`.
/// Used that way, the buffer never needs to hold more than one maximum-size frame.
#[derive(Debug)]
pub struct Framer {
    /// The first `len` bytes are not yet known to be part of a valid frame or skipped.
    buf: [u8; MAX_FRAME],
    len: usize,
    stats: FramerStats,
}

impl Default for Framer {
    fn default() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            len: 0,
            stats: FramerStats::default(),
        }
    }
}

impl Framer {
    pub fn push(&mut self, byte: u8) {
        // Only full if the caller did not drain `next_frame`. Losing a byte beats crashing.
        if self.len == MAX_FRAME {
            self.skip(1);
        }
        if let Some(slot) = self.buf.get_mut(self.len) {
            *slot = byte;
            self.len += 1;
        }
    }

    /// Returns the next valid frame, or `None` if more bytes are needed.
    ///
    /// One byte can complete several frames: if it completes a frame whose CRC is wrong,
    /// the rescan may find good frames inside the rejected one.
    pub fn next_frame(&mut self) -> Option<Frame> {
        loop {
            self.skip_to_sync();

            // From here on, buf starts with the sync bytes (or is too short to tell).
            let buf = self.buf.get(..self.len)?;
            let &[_, _, msg_id, len_lo, len_hi, ..] = buf else {
                return None;
            };
            let payload_len = usize::from(u16::from_le_bytes([len_lo, len_hi]));
            // After a length or CRC error, scanning resumes one byte later (spec p. 5).
            if payload_len > MAX_PAYLOAD {
                self.stats.length_errors += 1;
                self.skip(1);
                continue;
            }

            // `get` returns None until enough bytes have arrived.
            let crc_start = HEADER_LEN + payload_len;
            let frame_end = crc_start + CRC_LEN;
            let covered = buf.get(SYNC.len()..crc_start)?;
            let payload = buf.get(HEADER_LEN..crc_start)?;
            let crc_bytes = buf.get(crc_start..frame_end)?;

            if crc16(covered).to_le_bytes() != crc_bytes {
                self.stats.crc_errors += 1;
                self.skip(1);
                continue;
            }

            let frame = Frame::new(msg_id, payload);
            self.remove(frame_end);
            self.stats.frames += 1;
            return Some(frame);
        }
    }

    pub fn stats(&self) -> FramerStats {
        self.stats
    }

    /// Skips bytes until buf starts with the sync bytes, or with a final `A5` whose
    /// partner may still arrive, or is empty.
    fn skip_to_sync(&mut self) {
        let buf = self.buf.get(..self.len).unwrap_or_default();
        let start = (0..buf.len())
            .find(|&i| {
                let rest = buf.get(i..).unwrap_or_default();
                rest.starts_with(&SYNC) || rest == [SYNC[0]]
            })
            .unwrap_or(buf.len());
        self.skip(start);
    }

    /// Drops bytes from the front of buf that did not end up in a valid frame. Each one is
    /// counted as a skipped byte (spec p. 5).
    fn skip(&mut self, count: usize) {
        self.stats.skipped_bytes += self.remove(count) as u64;
    }

    /// Removes up to `count` bytes from the front of buf and returns how many it removed.
    fn remove(&mut self, count: usize) -> usize {
        let count = count.min(self.len);
        if count > 0 {
            self.buf.copy_within(count..self.len, 0);
            self.len -= count;
        }
        count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{format, vec::Vec};

    // Frames from the spec's base example (spec p. 8), 29 bytes each.
    const FIX_1: &str = "a55a0116000100ed030000000000008779f411cf2dbac50002040ea444";
    const FIX_3_CORRUPTED: &str = "a55a0116000300b5040000000100008779f411cf2dbac50002040e8cce";
    const FIX_4: &str = "a55a011600040019050000000000008779f411cf2dbac50002040e92d6";

    fn hex(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }

    fn frame(msg_id: u8, payload: &[u8]) -> Vec<u8> {
        let mut bytes = SYNC.to_vec();
        bytes.push(msg_id);
        bytes.extend((payload.len() as u16).to_le_bytes());
        bytes.extend(payload);
        bytes.extend(crc16(&bytes[2..]).to_le_bytes());
        bytes
    }

    /// Feeds bytes the way the gateway will, checking that the buffer is never full.
    fn feed(framer: &mut Framer, bytes: &[u8]) -> Vec<Frame> {
        let mut frames = Vec::new();
        for &byte in bytes {
            let skipped = framer.stats().skipped_bytes;
            framer.push(byte);
            assert_eq!(
                framer.stats().skipped_bytes,
                skipped,
                "push had to drop a byte"
            );
            while let Some(frame) = framer.next_frame() {
                frames.push(frame);
            }
        }
        frames
    }

    /// The first two reads of the base example (spec p. 8).
    #[test]
    fn spec_example_noise_then_a_frame_split_across_reads() {
        let mut framer = Framer::default();
        assert!(feed(&mut framer, &hex("ff00a55a0116000100ed0300")).is_empty());
        let frames = feed(&mut framer, &hex("00000000008779f411cf2dbac50002040ea444"));

        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].msg_id, 0x01);
        assert_eq!(frames[0].payload(), &hex(FIX_1)[5..27]);
        assert_eq!(framer.stats().skipped_bytes, 2);
    }

    /// Fixes 3 and 4 of the base example (spec p. 8).
    #[test]
    fn spec_example_corrupted_frame_is_skipped_and_the_next_is_found() {
        let mut framer = Framer::default();
        let frames = feed(&mut framer, &hex(&format!("{FIX_3_CORRUPTED}{FIX_4}")));

        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].payload(), &hex(FIX_4)[5..27]);
        assert_eq!(
            framer.stats(),
            FramerStats {
                frames: 1,
                crc_errors: 1,
                length_errors: 0,
                skipped_bytes: 29
            }
        );
    }

    #[test]
    fn good_frames_hidden_by_a_corrupted_length_are_recovered() {
        // A false header claims 60 bytes of payload, which swallows two good frames.
        let mut bytes = hex("a55a013c00");
        bytes.extend(hex(FIX_1));
        bytes.extend(hex(FIX_4));
        bytes.extend([0; 4]); // the rest of the claimed payload and CRC

        let mut framer = Framer::default();
        let frames = feed(&mut framer, &bytes);

        assert_eq!(frames.len(), 2);
        assert_eq!(frames[0].payload(), &hex(FIX_1)[5..27]);
        assert_eq!(frames[1].payload(), &hex(FIX_4)[5..27]);
        assert_eq!(framer.stats().crc_errors, 1);
        assert_eq!(framer.stats().skipped_bytes, 5 + 4);
    }

    #[test]
    fn length_limit_is_256() {
        let mut framer = Framer::default();
        let payload: Vec<u8> = (0..=255).collect();
        let frames = feed(&mut framer, &frame(7, &payload));
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].msg_id, 7);
        assert_eq!(frames[0].payload(), payload);
        assert_eq!(framer.stats().length_errors, 0);

        // 257 is rejected as soon as the header is complete.
        assert!(feed(&mut framer, &hex("a55a010101")).is_empty());
        assert_eq!(framer.stats().length_errors, 1);
        assert_eq!(framer.stats().skipped_bytes, 5);
    }

    #[test]
    fn empty_payload_is_a_valid_frame() {
        let mut framer = Framer::default();
        let frames = feed(&mut framer, &frame(9, &[]));
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].msg_id, 9);
        assert!(frames[0].payload().is_empty());
    }

    #[test]
    fn repeated_first_sync_byte_does_not_hide_a_frame() {
        let mut framer = Framer::default();
        assert!(feed(&mut framer, &[0xA5]).is_empty());
        assert_eq!(framer.stats().skipped_bytes, 0); // may still be a sync
        let frames = feed(&mut framer, &hex(FIX_1));
        assert_eq!(frames.len(), 1);
        assert_eq!(frames[0].payload(), &hex(FIX_1)[5..27]);
        assert_eq!(framer.stats().skipped_bytes, 1);
    }

    #[test]
    fn pushing_without_draining_drops_the_oldest_bytes() {
        let mut framer = Framer::default();
        for _ in 0..1_000 {
            framer.push(0xA5);
        }
        assert_eq!(framer.len, MAX_FRAME);
        assert_eq!(framer.stats().skipped_bytes as usize, 1_000 - MAX_FRAME);

        // The newest bytes are kept, so a frame that arrives last is still found.
        for byte in hex(FIX_1) {
            framer.push(byte);
        }
        let frame = framer.next_frame().unwrap();
        assert_eq!(frame.payload(), &hex(FIX_1)[5..27]);
    }

    #[test]
    fn every_byte_is_accounted_for_on_random_input() {
        // A small fixed-seed generator, biased towards sync bytes and short lengths.
        let mut state: u32 = 1;
        let mut next = || {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (state >> 16) as u8
        };
        // Real frames are mixed in, since random bytes almost never have a matching CRC.
        let mut bytes = Vec::new();
        for _ in 0..200 {
            bytes.extend((0..1_000).map(|_| match next() % 4 {
                0 => 0xA5,
                1 => 0x5A,
                2 => 0x00,
                _ => next(),
            }));
            bytes.extend(hex(FIX_1));
        }
        bytes.extend([0; MAX_FRAME]); // completes any false frame still waiting
        bytes.extend(&hex(FIX_1)[..10]); // ends partway through a frame

        let mut framer = Framer::default();
        let frames = feed(&mut framer, &bytes);

        assert_eq!(frames.len(), 200);
        assert_eq!(framer.stats().frames, 200);
        for frame in &frames {
            assert_eq!(frame.payload(), &hex(FIX_1)[5..27]);
        }
        assert_eq!(framer.len, 10);
        let in_frames = frames.len() * hex(FIX_1).len();
        let skipped = framer.stats().skipped_bytes as usize;
        assert_eq!(in_frames + skipped + framer.len, bytes.len());
        assert!(framer.stats().crc_errors > 0);
        assert!(framer.stats().length_errors > 0);
    }
}
