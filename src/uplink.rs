//! Reports to shore over a slow link that loses packets (spec p. 13): every event until
//! shore acknowledges it, and the newest navigation solution.
//!
//! This only decides what to send. It does no I/O and never waits for the link: sending the
//! packet is the caller's job, and an acknowledgement is just another input whenever it
//! arrives. So a slow or dead link cannot hold up the sensors or fusion.

use crate::error::{SettingsError, in_range};
use crate::fusion::NavSolution;
use crate::gateway::{Event, EventKind};
use crate::ring::Ring;

/// How many unacknowledged events to hold. The spec asks for at least 256 (p. 13). Beyond
/// this limit the oldest is dropped (our choice, left open on spec p. 13).
pub const MAX_UNACKED: usize = 65_536;

// Message sizes in bytes (spec p. 13).
const HEADER: usize = 4;
const EVENT: usize = 12;
const NAV: usize = 20;

/// The most events that fit in the largest allowed packet (1500 bytes, spec p. 13).
const MAX_EVENTS: usize = (1500 - HEADER) / EVENT;

/// The `uplink` object of `init` (spec p. 13-14).
#[derive(Debug, Clone, Copy)]
pub struct UplinkSettings {
    pub budget_bytes: usize,
    pub rto_ms: u32,
}

impl UplinkSettings {
    /// Checks the limits on spec p. 13-14.
    pub fn check(&self) -> Result<(), SettingsError> {
        let budget_bytes = u64::try_from(self.budget_bytes).unwrap_or(u64::MAX);
        in_range("budget_bytes", budget_bytes, 24, 1500)?;
        in_range("rto_ms", self.rto_ms, 1, 600_000)
    }
}

/// An event that shore has not acknowledged.
#[derive(Debug, Clone, Copy)]
pub struct Unacked {
    event: Event,
    last_sent_ms: Option<u64>,
}

impl Unacked {
    /// Filler for unused storage.
    pub const EMPTY: Self = Self {
        event: Event {
            id: 0,
            kind: EventKind::ConfigReapplied,
        },
        last_sent_ms: None,
    };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    /// Filled from the front; the rest are `None`.
    events: [Option<Event>; MAX_EVENTS],
    pub nav: Option<NavSolution>,
    pub bytes: usize,
}

impl Packet {
    pub fn events(&self) -> impl Iterator<Item = Event> {
        self.events.iter().flatten().copied()
    }
}

/// Shore acknowledged an event that was never sent, which is an error (spec p. 14).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AckTooHigh;

#[derive(Debug)]
pub struct Uplink<'a> {
    budget_bytes: usize,
    rto_ms: u64,
    /// Oldest first, so the ids only go up.
    unacked: Ring<'a, Unacked>,
    /// Shore has every event up to and including this one.
    acked: u64,
    newest_sent_event: u64,
    /// The newest solution, until it is sent.
    unsent_nav: Option<NavSolution>,
    last_nav_sent: Option<NavSolution>,
    /// The last packet had no room for a waiting solution, so the next one puts it first.
    nav_passed_over: bool,
}

impl<'a> Uplink<'a> {
    /// Refuses settings that `UplinkSettings::check` refuses. `storage` sets how many
    /// unacknowledged events can be held.
    pub fn new(
        settings: UplinkSettings,
        storage: &'a mut [Unacked],
    ) -> Result<Self, SettingsError> {
        settings.check()?;
        Ok(Self {
            budget_bytes: settings.budget_bytes,
            rto_ms: settings.rto_ms.into(),
            unacked: Ring::new(storage),
            acked: 0,
            newest_sent_event: 0,
            unsent_nav: None,
            last_nav_sent: None,
            nav_passed_over: false,
        })
    }

    /// Adds an event to report.
    pub fn add_event(&mut self, event: Event) {
        self.unacked.push(Unacked {
            event,
            last_sent_ms: None,
        });
    }

    /// Replaces the solution to report, since shore only wants the newest (spec p. 13).
    pub fn set_nav(&mut self, nav: NavSolution) {
        self.unsent_nav = Some(nav);
    }

    /// Builds the packet for a tick, or returns `None` if there is nothing to send.
    ///
    /// Sharing the budget is our choice (spec p. 13): events go first, but a solution that
    /// did not fit goes first in the next packet. So when both are always waiting, they
    /// take turns. Either way, the rest of the packet is filled with whatever still fits.
    pub fn next_packet(&mut self, now_ms: u64) -> Option<Packet> {
        let mut packet = Packet {
            events: [None; MAX_EVENTS],
            nav: None,
            bytes: HEADER,
        };
        if self.nav_passed_over {
            self.fill_nav(&mut packet);
        }
        self.fill_events(&mut packet, now_ms);
        self.fill_nav(&mut packet);
        self.nav_passed_over = self.unsent_nav.is_some();

        (packet.bytes > HEADER).then_some(packet)
    }

    /// Handles an acknowledgement of every event up to and including `ack`. Returns the
    /// highest one so far (spec p. 14).
    pub fn ack(&mut self, ack: u64) -> Result<u64, AckTooHigh> {
        if ack > self.newest_sent_event {
            return Err(AckTooHigh);
        }
        self.acked = self.acked.max(ack);
        while self
            .unacked
            .get(0)
            .is_some_and(|u| u.event.id <= self.acked)
        {
            self.unacked.pop();
        }
        Ok(self.acked)
    }

    pub fn acked(&self) -> u64 {
        self.acked
    }

    pub fn unacked(&self) -> usize {
        self.unacked.len()
    }

    pub fn last_nav_sent(&self) -> Option<NavSolution> {
        self.last_nav_sent
    }

    /// Adds the unsent solution, if there is one and it fits.
    fn fill_nav(&mut self, packet: &mut Packet) {
        if packet.bytes + NAV <= self.budget_bytes
            && let Some(nav) = self.unsent_nav.take()
        {
            packet.nav = Some(nav);
            packet.bytes += NAV;
            self.last_nav_sent = packet.nav;
        }
    }

    /// Adds as many due events as fit, oldest first. An event is due if it was never sent,
    /// or if `rto_ms` have passed since (spec p. 13).
    fn fill_events(&mut self, packet: &mut Packet, now_ms: u64) {
        let mut slots = packet.events.iter_mut();
        for unacked in self.unacked.iter_mut() {
            if packet.bytes + EVENT > self.budget_bytes {
                return;
            }
            let due = unacked
                .last_sent_ms
                .is_none_or(|sent| now_ms >= sent + self.rto_ms);
            if !due {
                continue;
            }
            let Some(slot) = slots.next() else {
                return;
            };
            *slot = Some(unacked.event);
            packet.bytes += EVENT;
            unacked.last_sent_ms = Some(now_ms);
            self.newest_sent_event = self.newest_sent_event.max(unacked.event.id);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gnss::fix::Fix;
    use std::{collections::BTreeMap, vec, vec::Vec};

    fn uplink(budget_bytes: usize, storage: &mut [Unacked]) -> Uplink<'_> {
        let settings = UplinkSettings {
            budget_bytes,
            rto_ms: 400,
        };
        Uplink::new(settings, storage).unwrap()
    }

    fn event(id: u64) -> Event {
        Event {
            id,
            kind: EventKind::ConfigReapplied,
        }
    }

    fn nav(seq: u16) -> NavSolution {
        NavSolution {
            fix: Fix {
                seq,
                ..Fix::default()
            },
            heading_cdeg: None,
        }
    }

    /// The next packet as (event ids, seq of the solution, bytes).
    fn send(u: &mut Uplink, now_ms: u64) -> Option<(Vec<u64>, Option<u16>, usize)> {
        let packet = u.next_packet(now_ms)?;
        let ids = packet.events().map(|e| e.id).collect();
        Some((ids, packet.nav.map(|n| n.fix.seq), packet.bytes))
    }

    #[test]
    fn events_wait_for_rto_and_solutions_are_sent_once() {
        let mut storage = [Unacked::EMPTY; 4];
        let mut u = uplink(40, &mut storage);
        assert_eq!(send(&mut u, 0), None);

        u.add_event(event(1));
        u.set_nav(nav(7));
        assert_eq!(send(&mut u, 1000), Some((vec![1], Some(7), 36)));
        assert_eq!(send(&mut u, 1399), None);
        assert_eq!(send(&mut u, 1400), Some((vec![1], None, 16)));
        assert_eq!(u.last_nav_sent(), Some(nav(7)));
    }

    #[test]
    fn only_the_newest_solution_is_sent() {
        let mut u = uplink(40, &mut []);
        u.set_nav(nav(1));
        u.set_nav(nav(2));
        assert_eq!(send(&mut u, 0), Some((vec![], Some(2), 24)));
        assert_eq!(send(&mut u, 100), None);
    }

    #[test]
    #[rustfmt::skip]
    fn events_and_solutions_take_turns_when_both_do_not_fit() {
        // With 24 bytes a packet holds one or the other; with 40, three events or both.
        // Each entry is (events, has a solution, bytes), where bytes is the 4-byte header
        // plus 12 per event and 20 for a solution (spec p. 13).
        for (budget, expected) in [
            (24, [(1, false, 16), (0, true, 24), (1, false, 16), (0, true, 24)]),
            (40, [(3, false, 40), (1, true, 36), (3, false, 40), (1, true, 36)]),
        ] {
            let mut storage = [Unacked::EMPTY; 20];
            let mut u = uplink(budget, &mut storage);
            (1..=20).for_each(|id| u.add_event(event(id)));
            for (i, (n_events, has_nav, bytes)) in expected.into_iter().enumerate() {
                u.set_nav(nav(i as u16)); // a new solution before every tick
                let (ids, nav, sent_bytes) = send(&mut u, i as u64 * 100).unwrap();
                assert_eq!(
                    (ids.len(), nav.is_some(), sent_bytes),
                    (n_events, has_nav, bytes)
                );
            }
        }
    }

    #[test]
    fn acks_are_cumulative_and_old_ones_are_ignored() {
        let mut storage = [Unacked::EMPTY; 4];
        let mut u = uplink(40, &mut storage);
        (1..=4).for_each(|id| u.add_event(event(id)));
        assert_eq!(u.ack(0), Ok(0));
        assert_eq!(u.ack(1), Err(AckTooHigh)); // not sent yet

        send(&mut u, 0); // events 1 to 3
        assert_eq!(u.ack(4), Err(AckTooHigh));
        assert_eq!(u.ack(2), Ok(2));
        assert_eq!(u.ack(1), Ok(2));
        assert_eq!(u.unacked(), 2);
        assert_eq!(send(&mut u, 400), Some((vec![3, 4], None, 28)));
    }

    #[test]
    fn too_many_events_drop_the_oldest() {
        let mut storage = [Unacked::EMPTY; 3];
        let mut u = uplink(40, &mut storage);
        (1..=5).for_each(|id| u.add_event(event(id)));
        assert_eq!(u.unacked(), 3);
        assert_eq!(send(&mut u, 0), Some((vec![3, 4, 5], None, 40)));
        assert_eq!(u.ack(5), Ok(5));
        assert_eq!(u.unacked(), 0);
    }

    #[test]
    fn largest_packet_is_filled() {
        let mut storage = vec![Unacked::EMPTY; 300];
        let mut u = uplink(1500, &mut storage);
        (1..=300).for_each(|id| u.add_event(event(id)));
        let (ids, _, bytes) = send(&mut u, 0).unwrap();
        assert_eq!((ids.len(), bytes), (124, 1492));
    }

    /// Simulates a link that loses half of all packets and acknowledgements, and checks
    /// every rule on spec p. 13 against a simple model of what was sent.
    #[test]
    fn every_event_arrives_over_a_bad_link() {
        for budget in [24, 27, 36, 40, 60, 200, 1500] {
            let mut storage = vec![Unacked::EMPTY; 1000];
            let mut u = uplink(budget, &mut storage);
            let mut random: u32 = 1;
            let mut chance = |percent: u32| {
                random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (random >> 16) % 100 < percent
            };

            let mut last_sent: BTreeMap<u64, u64> = BTreeMap::new();
            let mut received = vec![false; 301];
            received[0] = true;
            let mut arriving = Vec::new(); // (time, ack)
            let mut newest = 0;
            let mut unsent_nav = None;
            let mut now = 0;
            while u.acked() < 300 {
                now += 100;
                assert!(now < 10_000_000, "events never arrive");
                if newest < 300 && chance(30) {
                    newest += 1;
                    u.add_event(event(newest));
                }
                if chance(70) {
                    unsent_nav = Some((now / 100) as u16);
                    u.set_nav(nav((now / 100) as u16));
                }
                arriving.retain(|&(time, ack)| {
                    if time <= now {
                        u.ack(ack).unwrap();
                    }
                    time > now
                });

                let acked = u.acked();
                let due = |id: &u64, last_sent: &BTreeMap<u64, u64>| {
                    last_sent.get(id).is_none_or(|sent| now - sent >= 400)
                };
                let mut waiting: Vec<u64> = (acked + 1..=newest)
                    .filter(|id| due(id, &last_sent))
                    .collect();

                let (ids, sent_nav, bytes) = send(&mut u, now).unwrap_or((vec![], None, 4));
                assert_eq!(bytes, 4 + 12 * ids.len() + sent_nav.map_or(0, |_| 20));
                assert!(bytes <= budget);
                for id in &ids {
                    assert!(waiting.contains(id), "{id} must not be sent now");
                    last_sent.insert(*id, now);
                }
                if sent_nav.is_some() {
                    assert_eq!(sent_nav, unsent_nav.take());
                }
                // Nothing that would still fit was left out.
                waiting.retain(|id| !ids.contains(id));
                assert!(waiting.is_empty() || bytes + 12 > budget);
                assert!(unsent_nav.is_none() || bytes + 20 > budget);

                if !ids.is_empty() && chance(50) {
                    ids.iter().for_each(|&id| received[id as usize] = true);
                    let ack = received.iter().take_while(|&&r| r).count() as u64 - 1;
                    if chance(50) {
                        arriving.push((now + 1500, ack));
                    }
                }
            }
            assert_eq!(u.unacked(), 0);
        }
    }

    #[test]
    fn settings_must_be_in_range() {
        let mut storage = [Unacked::EMPTY; 4];
        let mut check = |budget_bytes, rto_ms| {
            Uplink::new(
                UplinkSettings {
                    budget_bytes,
                    rto_ms,
                },
                &mut storage,
            )
            .map(|_| ())
        };
        let budget = SettingsError::OutOfRange {
            name: "budget_bytes",
            min: 24,
            max: 1500,
        };
        let rto = SettingsError::OutOfRange {
            name: "rto_ms",
            min: 1,
            max: 600_000,
        };
        assert_eq!(check(23, 400), Err(budget));
        assert_eq!(check(24, 400), Ok(()));
        assert_eq!(check(1500, 400), Ok(()));
        assert_eq!(check(1501, 400), Err(budget));
        assert_eq!(check(100, 0), Err(rto));
        assert_eq!(check(100, 1), Ok(()));
        assert_eq!(check(100, 600_000), Ok(()));
        assert_eq!(check(100, 600_001), Err(rto));
    }
}
