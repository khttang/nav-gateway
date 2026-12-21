//! Keeps the receiver configured (spec p. 9-10): sends one setting at a time, waits for
//! the answer, sends again when none comes, and starts over after a receiver restart.

use super::crc::crc16;
use crate::error::{SettingsError, in_range};

pub const MAX_ITEMS: usize = 16;

// Message types (spec p. 9).
const CFG: u8 = 0x10;
pub const ACK: u8 = 0x11;
pub const NAK: u8 = 0x12;

/// A complete CFG frame: header (5), payload (4), and CRC (2).
pub type CfgFrame = [u8; 11];

/// The `config` object of `init` (spec p. 10).
#[derive(Debug, Clone, Copy)]
pub struct ConfigSettings<'s> {
    /// Key and value of each item, in the order they are sent: 1 to `MAX_ITEMS` items,
    /// with unique keys. `check` checks this.
    pub items: &'s [(u8, u16)],
    pub ack_timeout_ms: u32,
    pub max_backoff_ms: u32,
}

impl ConfigSettings<'_> {
    /// Checks the limits on spec p. 10.
    pub fn check(&self) -> Result<(), SettingsError> {
        if !(1..=MAX_ITEMS).contains(&self.items.len()) {
            return Err(SettingsError::ItemCount);
        }
        for (i, &(key, _)) in self.items.iter().enumerate() {
            if self
                .items
                .iter()
                .skip(i + 1)
                .any(|&(other, _)| other == key)
            {
                return Err(SettingsError::DuplicateKey(key));
            }
        }
        in_range("ack_timeout_ms", self.ack_timeout_ms, 1, 60_000)?;
        let min_backoff = self.ack_timeout_ms.into();
        in_range("max_backoff_ms", self.max_backoff_ms, min_backoff, 600_000)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    Pending,
    InFlight,
    Applied,
    Rejected,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Item {
    pub key: u8,
    pub value: u16,
    pub status: Status,
}

/// The transmission waiting for an answer. Its item has the status `InFlight`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InFlight {
    pub key: u8,
    pub value: u16,
    pub txn: u8,
    pub retries: u64,
    pub deadline_ms: u64,
    timeout_ms: u64,
}

/// What an answer from the receiver changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    Applied { key: u8, value: u16 },
    Rejected { key: u8, value: u16, reason: u8 },
}

/// The key given to `set` is not in the configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UnknownKey;

#[derive(Debug)]
pub struct Config {
    /// Filled from the front; the rest are `None`.
    items: [Option<Item>; MAX_ITEMS],
    ack_timeout_ms: u64,
    max_backoff_ms: u64,
    in_flight: Option<InFlight>,
    last_txn: u8,
    /// Time of the newest tick. Nothing is sent before the first one.
    now_ms: Option<u64>,
    ignored_replies: u64,
}

impl Config {
    /// Refuses settings that `ConfigSettings::check` refuses.
    pub fn new(settings: ConfigSettings) -> Result<Self, SettingsError> {
        settings.check()?;
        let mut items = [None; MAX_ITEMS];
        for (slot, &(key, value)) in items.iter_mut().zip(settings.items) {
            *slot = Some(Item {
                key,
                value,
                status: Status::Pending,
            });
        }
        Ok(Self {
            items,
            ack_timeout_ms: settings.ack_timeout_ms.into(),
            max_backoff_ms: settings.max_backoff_ms.into(),
            in_flight: None,
            last_txn: 0,
            now_ms: None,
            ignored_replies: 0,
        })
    }

    /// Advances the clock. Returns the frame in flight if its deadline is reached; the
    /// timeout then doubles, up to `max_backoff_ms` (spec p. 9).
    pub fn tick(&mut self, now_ms: u64) -> Option<CfgFrame> {
        self.now_ms = Some(now_ms);
        let sent = self.in_flight.as_mut()?;
        if now_ms < sent.deadline_ms {
            return None;
        }
        sent.retries += 1;
        sent.timeout_ms = (sent.timeout_ms * 2).min(self.max_backoff_ms);
        sent.deadline_ms = now_ms.saturating_add(sent.timeout_ms);
        Some(cfg_frame(sent.txn, sent.key, sent.value))
    }

    /// Sends the first pending item in list order, if nothing is in flight and a tick has
    /// happened (spec p. 9). Call after every change.
    pub fn send_next(&mut self) -> Option<CfgFrame> {
        let now_ms = self.now_ms?;
        if self.in_flight.is_some() {
            return None;
        }
        let item = self
            .items
            .iter_mut()
            .flatten()
            .find(|item| item.status == Status::Pending)?;

        item.status = Status::InFlight;
        self.last_txn = match self.last_txn {
            u8::MAX => 1, // 1 to 255, then 1 again (spec p. 9)
            txn => txn + 1,
        };
        self.in_flight = Some(InFlight {
            key: item.key,
            value: item.value,
            txn: self.last_txn,
            retries: 0,
            deadline_ms: now_ms.saturating_add(self.ack_timeout_ms),
            timeout_ms: self.ack_timeout_ms,
        });
        Some(cfg_frame(self.last_txn, item.key, item.value))
    }

    /// Handles the payload of an ACK. Returns `None` if it is ignored.
    pub fn ack(&mut self, payload: &[u8]) -> Option<Reply> {
        let &[txn, key] = payload else {
            self.ignored_replies += 1;
            return None;
        };
        let value = self.finish(txn, key, Status::Applied)?;
        Some(Reply::Applied { key, value })
    }

    /// Handles the payload of a NAK. Returns `None` if it is ignored.
    pub fn nak(&mut self, payload: &[u8]) -> Option<Reply> {
        let &[txn, key, reason] = payload else {
            self.ignored_replies += 1;
            return None;
        };
        let value = self.finish(txn, key, Status::Rejected)?;
        Some(Reply::Rejected { key, value, reason })
    }

    /// The receiver restarted and forgot everything. Rejected items stay rejected (our
    /// choice, left open on spec p. 10).
    pub fn restart(&mut self) {
        self.in_flight = None;
        for item in self.items.iter_mut().flatten() {
            if matches!(item.status, Status::Applied | Status::InFlight) {
                item.status = Status::Pending;
            }
        }
    }

    /// Changes the desired value of an item, which makes it pending again.
    pub fn set(&mut self, key: u8, value: u16) -> Result<(), UnknownKey> {
        let item = self.item_mut(key).ok_or(UnknownKey)?;
        item.value = value;
        item.status = Status::Pending;
        // The old value's transmission is abandoned, so a late answer to it is ignored.
        if self.in_flight.is_some_and(|sent| sent.key == key) {
            self.in_flight = None;
        }
        Ok(())
    }

    pub fn items(&self) -> impl Iterator<Item = Item> {
        self.items.iter().flatten().copied()
    }

    pub fn in_flight(&self) -> Option<InFlight> {
        self.in_flight
    }

    pub fn ignored_replies(&self) -> u64 {
        self.ignored_replies
    }

    /// Gives the item in flight its final status and returns its value. An answer that
    /// does not match it is counted and changes nothing.
    fn finish(&mut self, txn: u8, key: u8, status: Status) -> Option<u16> {
        let Some(sent) = self.in_flight.filter(|s| s.txn == txn && s.key == key) else {
            self.ignored_replies += 1;
            return None;
        };
        self.in_flight = None;
        self.item_mut(key)?.status = status;
        Some(sent.value)
    }

    fn item_mut(&mut self, key: u8) -> Option<&mut Item> {
        self.items.iter_mut().flatten().find(|item| item.key == key)
    }
}

/// Builds a CFG message (spec p. 9) in the frame format on spec p. 4.
fn cfg_frame(txn: u8, key: u8, value: u16) -> CfgFrame {
    let [value_lo, value_hi] = value.to_le_bytes();
    // Everything the CRC covers: msg_id, length (4), and payload.
    let covered = [CFG, 4, 0, txn, key, value_lo, value_hi];
    let [crc_lo, crc_hi] = crc16(&covered).to_le_bytes();
    let [a, b, c, d, e, f, g] = covered;
    [0xA5, 0x5A, a, b, c, d, e, f, g, crc_lo, crc_hi]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gnss::framer::Framer;
    use std::{vec, vec::Vec};

    /// The items and limits of the spec's example (p. 10).
    fn config() -> Config {
        Config::new(ConfigSettings {
            items: &[(1, 10), (2, 3), (3, 1)],
            ack_timeout_ms: 200,
            max_backoff_ms: 800,
        })
        .unwrap()
    }

    /// Ticks the way the gateway does.
    fn tick(c: &mut Config, now_ms: u64) -> Option<CfgFrame> {
        c.tick(now_ms).or_else(|| c.send_next())
    }

    fn statuses(c: &Config) -> Vec<Status> {
        c.items().map(|item| item.status).collect()
    }

    use Status::*;

    /// The first CFG frame of the configuration example (spec p. 11).
    #[test]
    fn frame_matches_the_spec_example_and_our_own_framer() {
        let frame = cfg_frame(1, 1, 10);
        let expected = [
            0xa5, 0x5a, 0x10, 0x04, 0x00, 0x01, 0x01, 0x0a, 0x00, 0x5b, 0x6e,
        ];
        assert_eq!(frame, expected);

        let mut framer = Framer::default();
        frame.iter().for_each(|&byte| framer.push(byte));
        let decoded = framer.next_frame().unwrap();
        assert_eq!(decoded.msg_id, CFG);
        assert_eq!(decoded.payload(), [1, 1, 10, 0]);
    }

    #[test]
    fn nothing_is_sent_before_the_first_tick() {
        let mut c = config();
        assert_eq!(c.send_next(), None);
        c.set(1, 11).unwrap();
        c.restart();
        assert_eq!(c.send_next(), None);
        assert_eq!(tick(&mut c, 0), Some(cfg_frame(1, 1, 11)));
    }

    #[test]
    fn retries_double_the_timeout_up_to_the_limit() {
        let mut c = config();
        let frame = tick(&mut c, 1000);
        assert_eq!(frame, Some(cfg_frame(1, 1, 10)));
        // The deadline counts from the tick that resent the frame, not the old deadline.
        for (now_ms, resent, deadline_ms) in [
            (1199, false, 1200),
            (1250, true, 1650), // 400 ms
            (1649, false, 1650),
            (1650, true, 2450), // 800 ms
            (2450, true, 3250), // still 800 ms
        ] {
            assert_eq!(tick(&mut c, now_ms), frame.filter(|_| resent));
            assert_eq!(c.in_flight().unwrap().deadline_ms, deadline_ms);
        }
        assert_eq!(c.in_flight().unwrap().retries, 3);

        // The next item starts again with the first timeout.
        c.ack(&[1, 1]);
        c.send_next();
        assert_eq!(c.in_flight().unwrap().deadline_ms, 2450 + 200);
    }

    #[test]
    fn backoff_limit_that_is_not_a_doubling() {
        let mut c = Config::new(ConfigSettings {
            items: &[(1, 10)],
            ack_timeout_ms: 200,
            max_backoff_ms: 300,
        })
        .unwrap();
        tick(&mut c, 0);
        tick(&mut c, 200);
        assert_eq!(c.in_flight().unwrap().deadline_ms, 500);
    }

    #[test]
    fn answers_that_do_not_match_are_counted_and_ignored() {
        let mut c = config();
        assert_eq!(c.ack(&[1, 1]), None); // nothing in flight
        tick(&mut c, 0);
        assert_eq!(c.ack(&[2, 1]), None); // wrong txn
        assert_eq!(c.ack(&[1, 2]), None); // wrong key
        assert_eq!(c.ack(&[1, 1, 0]), None); // wrong length
        assert_eq!(c.nak(&[1, 1]), None); // wrong length
        assert_eq!(c.ignored_replies(), 5);
        assert_eq!(statuses(&c), [InFlight, Pending, Pending]);

        let applied = Reply::Applied { key: 1, value: 10 };
        assert_eq!(c.ack(&[1, 1]), Some(applied));
        assert_eq!(c.ack(&[1, 1]), None); // a second copy
        assert_eq!(c.ignored_replies(), 6);
        assert_eq!(statuses(&c), [Applied, Pending, Pending]);
    }

    #[test]
    fn restart_keeps_rejected_items_rejected() {
        let mut c = config();
        tick(&mut c, 0);
        c.ack(&[1, 1]);
        c.send_next();
        assert!(c.nak(&[2, 2, 7]).is_some());
        c.send_next();
        assert_eq!(statuses(&c), [Applied, Rejected, InFlight]);

        c.restart();
        assert_eq!(statuses(&c), [Pending, Rejected, Pending]);
        assert_eq!(c.send_next(), Some(cfg_frame(4, 1, 10)));
        assert_eq!(c.ack(&[3, 3]), None); // the abandoned transmission
    }

    #[test]
    fn set_on_the_item_in_flight_abandons_it() {
        let mut c = config();
        tick(&mut c, 0);
        c.set(1, 11).unwrap();
        assert_eq!(c.send_next(), Some(cfg_frame(2, 1, 11)));
        assert_eq!(c.ack(&[1, 1]), None); // late answer for the old value
        assert!(c.ack(&[2, 1]).is_some());
    }

    #[test]
    fn set_on_another_item_leaves_the_one_in_flight() {
        let mut c = config();
        tick(&mut c, 0);
        c.set(2, 4).unwrap();
        assert_eq!(c.send_next(), None);
        assert_eq!(c.in_flight().unwrap().key, 1);
        assert_eq!(c.set(9, 1), Err(UnknownKey));
    }

    #[test]
    fn transaction_ids_go_from_255_to_1() {
        let mut c = config();
        tick(&mut c, 0);
        let mut txns = vec![];
        for _ in 0..256 {
            txns.push(c.in_flight().unwrap().txn);
            c.restart();
            c.send_next();
        }
        assert_eq!(txns[..2], [1, 2]);
        assert_eq!(txns[254..], [255, 1]);
    }

    fn settings(
        items: &[(u8, u16)],
        ack_timeout_ms: u32,
        max_backoff_ms: u32,
    ) -> Result<(), SettingsError> {
        Config::new(ConfigSettings {
            items,
            ack_timeout_ms,
            max_backoff_ms,
        })
        .map(|_| ())
    }

    #[test]
    fn item_count_must_be_from_1_to_16() {
        let all: Vec<(u8, u16)> = (0..17).map(|key| (key, 0)).collect();
        assert_eq!(settings(&[], 200, 800), Err(SettingsError::ItemCount));
        assert_eq!(settings(&all[..1], 200, 800), Ok(()));
        assert_eq!(settings(&all[..16], 200, 800), Ok(()));
        assert_eq!(settings(&all, 200, 800), Err(SettingsError::ItemCount));
    }

    #[test]
    fn keys_must_be_unique() {
        let items = [(5, 1), (6, 1), (5, 2)];
        assert_eq!(
            settings(&items, 200, 800),
            Err(SettingsError::DuplicateKey(5))
        );
    }

    #[test]
    fn timeouts_must_be_in_range() {
        let items = [(1, 10)];
        let timeout = |min, max| SettingsError::OutOfRange {
            name: "ack_timeout_ms",
            min,
            max,
        };
        let backoff = |min, max| SettingsError::OutOfRange {
            name: "max_backoff_ms",
            min,
            max,
        };
        assert_eq!(settings(&items, 0, 800), Err(timeout(1, 60_000)));
        assert_eq!(settings(&items, 1, 1), Ok(()));
        assert_eq!(settings(&items, 60_000, 600_000), Ok(()));
        assert_eq!(settings(&items, 60_001, 600_000), Err(timeout(1, 60_000)));
        assert_eq!(settings(&items, 200, 199), Err(backoff(200, 600_000)));
        assert_eq!(settings(&items, 200, 600_001), Err(backoff(200, 600_000)));
    }
}
