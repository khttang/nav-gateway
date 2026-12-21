//! Connects the sensors to fusion and numbers the events.
//!
//! The components never call each other: every step that involves two of them is here.

use crate::compass::decode::Reading;
use crate::compass::history::{History, Sample};
use crate::compass::{Compass, CompassStats};
use crate::error::{SettingsError, in_range};
use crate::fusion::{Fusion, NavSolution};
use crate::gnss::config::{self, CfgFrame, Config, ConfigSettings, Reply, UnknownKey};
use crate::gnss::fix::{self, Fix};
use crate::gnss::framer::{Frame, Framer, FramerStats};
use crate::gnss::timeline::{Accepted, Last, Timeline};
use crate::uplink::{AckTooHigh, Packet, Unacked, Uplink, UplinkSettings};

/// The parameters of `init` (spec p. 6).
#[derive(Debug, Clone, Copy)]
pub struct Settings {
    pub gnss_period_ms: u32,
    pub max_jitter_ms: u32,
    pub compass_address: u8,
    pub max_interp_gap_ms: u32,
    pub max_wait_ms: u32,
    pub max_pending: usize,
    pub history_ms: u32,
}

/// Memory lent to the gateway, since it never allocates.
#[derive(Debug)]
pub struct Storage<'a> {
    /// Should hold `history_ms + 1` samples.
    pub samples: &'a mut [Sample],
    /// Must hold at least `max_pending + 1` fixes.
    pub fixes: &'a mut [Fix],
    /// Should hold at least 256 events (spec p. 13). Only used with an uplink.
    pub events: &'a mut [Unacked],
}

/// Something the gateway produced while handling an input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    Fix(Accepted),
    Nav(NavSolution),
    Event(Event),
    /// A frame to write to the GNSS serial port (spec p. 10, `tx`).
    Tx(CfgFrame),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// Counts from 1 across all kinds of event (spec p. 6).
    pub id: u64,
    pub kind: EventKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    GnssRestarted { seq: u16, time_ms: u64 },
    // Follow-on 1, spec p. 10.
    ConfigApplied { key: u8, value: u16 },
    ConfigRejected { key: u8, value: u16, reason: u8 },
    ConfigReapplied,
}

/// A tick was earlier than the previous one, which is not allowed (spec p. 7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClockWentBack;

/// Reported by `get_state` (spec p. 7).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GnssState {
    pub last: Option<Last>,
    pub framer: FramerStats,
    pub ignored_frames: u64,
    pub bad_fixes: u64,
    pub lost_fixes: u64,
    pub restarts: u64,
}

/// Each input is a method. Results are handed to `out` one at a time, in order, because
/// one input can produce any number of them and there is no heap to collect them in.
#[derive(Debug)]
pub struct Gateway<'a> {
    framer: Framer,
    timeline: Timeline,
    compass: Compass<'a>,
    fusion: Fusion<'a>,
    /// Only if `init` had a `config` object.
    config: Option<Config>,
    /// Only if `init` had an `uplink` object.
    uplink: Option<Uplink<'a>>,
    ignored_frames: u64,
    bad_fixes: u64,
    last_event_id: u64,
    last_tick_ms: Option<u64>,
}

impl<'a> Gateway<'a> {
    /// Checks every setting, so that no front end can skip a check.
    pub fn check_settings(
        settings: &Settings,
        config: Option<&ConfigSettings>,
        uplink: Option<&UplinkSettings>,
    ) -> Result<(), SettingsError> {
        config.map(ConfigSettings::check).transpose()?;
        uplink.map(UplinkSettings::check).transpose()?;
        check(settings)
    }

    /// Refuses settings that `check_settings` refuses, and storage with too little room for
    /// fixes. The storage is then lost, so a front end that wants to try again calls
    /// `check_settings` first.
    pub fn new(
        settings: Settings,
        config: Option<ConfigSettings>,
        uplink: Option<UplinkSettings>,
        storage: Storage<'a>,
    ) -> Result<Self, SettingsError> {
        // Config and Uplink check their own settings.
        check(&settings)?;
        let config = config.map(Config::new).transpose()?;
        let uplink = uplink
            .map(|settings| Uplink::new(settings, storage.events))
            .transpose()?;

        let history = History::new(settings.history_ms, storage.samples);
        Ok(Self {
            framer: Framer::default(),
            timeline: Timeline::new(settings.gnss_period_ms, settings.max_jitter_ms),
            compass: Compass::new(settings.compass_address, history),
            fusion: Fusion::new(
                settings.max_interp_gap_ms,
                settings.max_wait_ms,
                settings.max_pending,
                storage.fixes,
            )?,
            config,
            uplink,
            ignored_frames: 0,
            bad_fixes: 0,
            last_event_id: 0,
            last_tick_ms: None,
        })
    }

    /// Handles bytes read from the GNSS serial port (spec p. 7).
    pub fn serial_rx(&mut self, bytes: &[u8], out: &mut impl FnMut(Output)) {
        for &byte in bytes {
            self.framer.push(byte);
            while let Some(frame) = self.framer.next_frame() {
                self.handle_frame(&frame, out);
            }
        }
    }

    /// Handles one CAN frame (spec p. 7). Returns `None` if it is not from the compass or is
    /// bad.
    pub fn can_rx(
        &mut self,
        id: u32,
        data: &[u8],
        t_ms: u64,
        out: &mut impl FnMut(Output),
    ) -> Option<Reading> {
        let reading = self.compass.receive(id, data, t_ms)?;
        // Fixes are resolved after every usable sample (spec p. 6).
        if reading.heading_cdeg.is_some() {
            self.resolve(None, out);
        }
        Some(reading)
    }

    /// Advances the gateway's clock (spec p. 7). Returns the packet to send to shore, if
    /// there is one (spec p. 13).
    pub fn tick(
        &mut self,
        now_ms: u64,
        out: &mut impl FnMut(Output),
    ) -> Result<Option<Packet>, ClockWentBack> {
        if self.last_tick_ms.is_some_and(|last| now_ms < last) {
            return Err(ClockWentBack);
        }
        self.last_tick_ms = Some(now_ms);
        self.resolve(Some(now_ms), out); // after every tick (spec p. 6)

        if let Some(frame) = self.config.as_mut().and_then(|c| c.tick(now_ms)) {
            out(Output::Tx(frame));
        }
        self.send_config(out);

        // Last, so that the packet includes everything this tick produced.
        Ok(self.uplink.as_mut().and_then(|u| u.next_packet(now_ms)))
    }

    /// Handles an acknowledgement from shore. Returns the highest one so far (spec p. 14).
    /// Without an uplink nothing was ever sent, so every acknowledgement is too high.
    pub fn uplink_ack(&mut self, ack: u64) -> Result<u64, AckTooHigh> {
        self.uplink.as_mut().ok_or(AckTooHigh)?.ack(ack)
    }

    /// Changes the desired value of a configuration item (spec p. 10). Without a
    /// configuration, every key is unknown.
    pub fn set_config(
        &mut self,
        key: u8,
        value: u16,
        out: &mut impl FnMut(Output),
    ) -> Result<(), UnknownKey> {
        self.config.as_mut().ok_or(UnknownKey)?.set(key, value)?;
        self.send_config(out);
        Ok(())
    }

    pub fn gnss_state(&self) -> GnssState {
        GnssState {
            last: self.timeline.last(),
            framer: self.framer.stats(),
            ignored_frames: self.ignored_frames,
            bad_fixes: self.bad_fixes,
            lost_fixes: self.timeline.lost_fixes(),
            restarts: self.timeline.restarts(),
        }
    }

    pub fn compass_state(&self) -> CompassStats {
        self.compass.stats()
    }

    pub fn config(&self) -> Option<&Config> {
        self.config.as_ref()
    }

    pub fn uplink(&self) -> Option<&Uplink<'a>> {
        self.uplink.as_ref()
    }

    /// The `seq` of each fix waiting for a heading, oldest first.
    pub fn pending(&self) -> impl Iterator<Item = u16> {
        self.fusion.pending()
    }

    fn handle_frame(&mut self, frame: &Frame, out: &mut impl FnMut(Output)) {
        match (frame.msg_id, &mut self.config) {
            (fix::MSG_ID, _) => match Fix::decode(frame.payload()) {
                Some(fix) => self.accept_fix(fix, out),
                None => self.bad_fixes += 1,
            },
            (config::ACK, Some(config)) => {
                let reply = config.ack(frame.payload());
                self.handle_reply(reply, out);
            }
            (config::NAK, Some(config)) => {
                let reply = config.nak(frame.payload());
                self.handle_reply(reply, out);
            }
            // Unknown frames (spec p. 4), and replies without a configuration (spec p. 9).
            _ => self.ignored_frames += 1,
        }
    }

    /// Handles the receiver's answer to a configuration frame (spec p. 9). `None` is an
    /// answer that `Config` ignored.
    fn handle_reply(&mut self, reply: Option<Reply>, out: &mut impl FnMut(Output)) {
        match reply {
            Some(Reply::Applied { key, value }) => {
                self.emit(EventKind::ConfigApplied { key, value }, out);
            }
            Some(Reply::Rejected { key, value, reason }) => {
                self.emit(EventKind::ConfigRejected { key, value, reason }, out);
            }
            None => {}
        }
        self.send_config(out);
    }

    fn accept_fix(&mut self, fix: Fix, out: &mut impl FnMut(Output)) {
        let accepted = self.timeline.accept(fix);
        if accepted.restarted {
            self.handle_restart(accepted.fix, out);
        }
        out(Output::Fix(accepted));

        // Resolve after every accepted fix, then check the queue's length (spec p. 6).
        self.fusion.push(accepted.fix);
        self.resolve(None, out);
        if let Some(nav) = self.fusion.pop_overflow() {
            self.emit_nav(nav, out);
        }
    }

    /// `first` is the first fix after the restart.
    fn handle_restart(&mut self, first: Fix, out: &mut impl FnMut(Output)) {
        // Fixes from the old timeline keep waiting for their heading (our choice, left open
        // on spec p. 6). The compass does not depend on the receiver, and their times are on
        // the same clock, so their headings still come. The usual limits, max_wait_ms and
        // max_pending, still apply.
        let kind = EventKind::GnssRestarted {
            seq: first.seq,
            time_ms: first.time_ms,
        };
        self.emit(kind, out);

        // Applied items and the one in flight go back to pending (spec p. 10).
        if let Some(config) = &mut self.config {
            config.restart();
            self.emit(EventKind::ConfigReapplied, out);
            self.send_config(out);
        }
    }

    /// Sends the next configuration item, if there is one to send.
    fn send_config(&mut self, out: &mut impl FnMut(Output)) {
        if let Some(frame) = self.config.as_mut().and_then(Config::send_next) {
            out(Output::Tx(frame));
        }
    }

    /// Events are numbered from 1, across all types (spec p. 6).
    fn emit(&mut self, kind: EventKind, out: &mut impl FnMut(Output)) {
        self.last_event_id += 1;
        let event = Event {
            id: self.last_event_id,
            kind,
        };
        if let Some(uplink) = &mut self.uplink {
            uplink.add_event(event);
        }
        out(Output::Event(event));
    }

    fn emit_nav(&mut self, nav: NavSolution, out: &mut impl FnMut(Output)) {
        if let Some(uplink) = &mut self.uplink {
            uplink.set_nav(nav);
        }
        out(Output::Nav(nav));
    }

    /// `now_ms` is given only when handling a tick.
    fn resolve(&mut self, now_ms: Option<u64>, out: &mut impl FnMut(Output)) {
        while let Some(nav) = self.fusion.resolve(self.compass.history(), now_ms) {
            self.emit_nav(nav, out);
        }
    }
}

/// Checks the limits on spec p. 6.
fn check(s: &Settings) -> Result<(), SettingsError> {
    // Checked first, because the limits of other settings depend on them.
    in_range("gnss_period_ms", s.gnss_period_ms, 1, 60_000)?;
    in_range("max_interp_gap_ms", s.max_interp_gap_ms, 1, 60_000)?;

    let max_jitter = u64::from(s.gnss_period_ms) - 1;
    in_range("max_jitter_ms", s.max_jitter_ms, 0, max_jitter)?;
    in_range("compass_address", s.compass_address, 0, 253)?;
    in_range("max_wait_ms", s.max_wait_ms, 0, 60_000)?;
    in_range("max_pending", s.max_pending as u64, 1, 1024)?;
    let min_history = s.max_interp_gap_ms.into();
    in_range("history_ms", s.history_ms, min_history, 600_000)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gnss::crc::crc16;
    use std::{vec, vec::Vec};

    const COMPASS_ID: u32 = 0x0CFF_102A;

    /// Runs a test with a gateway that has the spec's example settings (spec p. 8), but
    /// `max_pending` 2.
    fn with_gateway(test: impl FnOnce(&mut Gateway)) {
        with_gateway_and_config(false, test);
    }

    fn with_gateway_and_config(config_on: bool, test: impl FnOnce(&mut Gateway)) {
        let settings = Settings {
            gnss_period_ms: 100,
            max_jitter_ms: 10,
            compass_address: 42,
            max_interp_gap_ms: 120,
            max_wait_ms: 250,
            max_pending: 2,
            history_ms: 1000,
        };
        let storage = Storage {
            samples: &mut [Sample::default(); 1001],
            fixes: &mut [Fix::default(); 3],
            events: &mut [Unacked::EMPTY; 8],
        };
        let config = ConfigSettings {
            items: &[(1, 10), (2, 3)],
            ack_timeout_ms: 200,
            max_backoff_ms: 800,
        };
        test(
            &mut Gateway::new(
                settings,
                config_on.then_some(config),
                Some(UplinkSettings {
                    budget_bytes: 40,
                    rto_ms: 400,
                }),
                storage,
            )
            .unwrap(),
        );
    }

    fn frame(msg_id: u8, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0xA5, 0x5A, msg_id];
        bytes.extend((payload.len() as u16).to_le_bytes());
        bytes.extend(payload);
        bytes.extend(crc16(&bytes[2..]).to_le_bytes());
        bytes
    }

    fn fix_frame(seq: u16, time_ms: u64) -> Vec<u8> {
        let mut payload = [0; 22];
        payload[..2].copy_from_slice(&seq.to_le_bytes());
        payload[2..10].copy_from_slice(&time_ms.to_le_bytes());
        frame(fix::MSG_ID, &payload)
    }

    /// A short form of each output, to keep the expected results readable.
    #[derive(Debug, PartialEq)]
    enum Short {
        Fix(u16),
        Nav(u16, Option<u16>),
        Restarted {
            id: u64,
            seq: u16,
        },
        Event(u64, EventKind),
        /// Transaction id and key.
        Tx(u8, u8),
    }

    fn collect(run: impl FnOnce(&mut dyn FnMut(Output))) -> Vec<Short> {
        let mut outputs = Vec::new();
        run(&mut |output| {
            outputs.push(match output {
                Output::Fix(a) => Short::Fix(a.fix.seq),
                Output::Nav(n) => Short::Nav(n.fix.seq, n.heading_cdeg),
                Output::Event(Event {
                    id,
                    kind: EventKind::GnssRestarted { seq, .. },
                }) => Short::Restarted { id, seq },
                Output::Event(Event { id, kind }) => Short::Event(id, kind),
                Output::Tx(frame) => Short::Tx(frame[5], frame[6]),
            })
        });
        outputs
    }

    fn serial(g: &mut Gateway, bytes: &[u8]) -> Vec<Short> {
        collect(|mut out| g.serial_rx(bytes, &mut out))
    }

    fn compass(g: &mut Gateway, heading: u16, t_ms: u64) -> Vec<Short> {
        let [lo, hi] = heading.to_le_bytes();
        collect(|mut out| {
            g.can_rx(COMPASS_ID, &[lo, hi, 0, 0, 1, 0, 0, 0], t_ms, &mut out);
        })
    }

    fn tick(g: &mut Gateway, now_ms: u64) -> Vec<Short> {
        collect(|mut out| {
            g.tick(now_ms, &mut out).unwrap();
        })
    }

    #[test]
    fn a_fix_waiting_at_a_restart_still_gets_its_heading() {
        with_gateway(|g| {
            compass(g, 100, 950);
            serial(g, &fix_frame(7, 1000));
            assert_eq!(
                serial(g, &fix_frame(0, 5000)),
                [Short::Restarted { id: 1, seq: 0 }, Short::Fix(0)]
            );
            assert_eq!(g.pending().collect::<Vec<_>>(), [7, 0]);

            // The next compass sample resolves the old fix; the new one keeps waiting.
            assert_eq!(compass(g, 200, 1050), [Short::Nav(7, Some(150))]);
            assert_eq!(g.pending().collect::<Vec<_>>(), [0]);

            // A repeated seq is another restart, and event ids keep counting.
            assert!(serial(g, &fix_frame(0, 5100)).contains(&Short::Restarted { id: 2, seq: 0 }));
        });
    }

    #[test]
    fn a_fix_that_overfills_the_queue_pushes_out_the_oldest() {
        with_gateway(|g| {
            let bytes = [fix_frame(1, 1000), fix_frame(2, 1100), fix_frame(3, 1200)].concat();
            assert_eq!(
                serial(g, &bytes),
                [
                    Short::Fix(1),
                    Short::Fix(2),
                    Short::Fix(3),
                    Short::Nav(1, None)
                ]
            );
            assert_eq!(g.pending().collect::<Vec<_>>(), [2, 3]);
        });
    }

    #[test]
    fn a_fix_the_compass_is_already_past_is_resolved_at_once() {
        with_gateway(|g| {
            compass(g, 100, 1000);
            compass(g, 200, 1100);
            assert_eq!(
                serial(g, &fix_frame(1, 1050)),
                [Short::Fix(1), Short::Nav(1, Some(150))]
            );
        });
    }

    #[test]
    fn unusable_compass_frames_do_not_release_fixes() {
        with_gateway(|g| {
            compass(g, 100, 1000);
            serial(g, &fix_frame(1, 1050));
            assert_eq!(compass(g, 0xFFFF, 1100), []);
            assert_eq!(compass(g, 300, 1120), [Short::Nav(1, Some(183))]);
        });
    }

    #[test]
    fn clock_cannot_go_back_and_a_rejected_tick_changes_nothing() {
        with_gateway(|g| {
            serial(g, &fix_frame(1, 1000));
            assert_eq!(tick(g, 1200), []);
            assert_eq!(g.tick(1199, &mut |_| {}), Err(ClockWentBack));
            assert_eq!(tick(g, 1200), []); // the same time is allowed
            assert_eq!(tick(g, 1250), [Short::Nav(1, None)]);
        });
    }

    #[test]
    fn frames_that_are_not_good_fixes_are_counted_and_skipped() {
        with_gateway(|g| {
            let bytes = [
                fix_frame(1, 1000),
                frame(0x01, &[0; 21]), // a FIX of the wrong size
                frame(0x7F, &[1, 2, 3]),
                fix_frame(2, 1100),
            ]
            .concat();
            assert_eq!(serial(g, &bytes), [Short::Fix(1), Short::Fix(2)]);

            let state = g.gnss_state();
            assert_eq!(state.framer.frames, 4);
            assert_eq!(state.framer.skipped_bytes, 0);
            assert_eq!((state.bad_fixes, state.ignored_frames), (1, 1));
            assert_eq!((state.lost_fixes, state.restarts), (0, 0));
        });
    }

    #[test]
    fn one_read_can_hold_an_ack_and_then_a_restart() {
        with_gateway_and_config(true, |g| {
            serial(g, &fix_frame(5, 1000));
            assert_eq!(tick(g, 1000), [Short::Tx(1, 1)]);

            let bytes = [frame(config::ACK, &[1, 1]), fix_frame(0, 2000)].concat();
            assert_eq!(
                serial(g, &bytes),
                [
                    Short::Event(1, EventKind::ConfigApplied { key: 1, value: 10 }),
                    Short::Tx(2, 2),
                    Short::Restarted { id: 2, seq: 0 },
                    Short::Event(3, EventKind::ConfigReapplied),
                    Short::Tx(3, 1), // starts over with the first item
                    Short::Fix(0),
                ]
            );
        });
    }

    #[test]
    fn answers_are_ignored_frames_without_a_configuration() {
        for (config_on, ignored_frames) in [(false, 2), (true, 0)] {
            with_gateway_and_config(config_on, |g| {
                serial(g, &frame(config::ACK, &[1, 1]));
                serial(g, &frame(config::NAK, &[1, 1, 7]));
                assert_eq!(g.gnss_state().ignored_frames, ignored_frames);
                assert_eq!(g.config().is_some(), config_on);
            });
        }
    }

    #[test]
    fn set_config_sends_at_once_when_nothing_is_in_flight() {
        with_gateway_and_config(true, |g| {
            tick(g, 0);
            serial(g, &frame(config::ACK, &[1, 1]));
            serial(g, &frame(config::NAK, &[2, 2, 7]));
            let sent = collect(|mut out| g.set_config(2, 4, &mut out).unwrap());
            assert_eq!(sent, [Short::Tx(3, 2)]);
            assert_eq!(g.set_config(9, 4, &mut |_| {}), Err(UnknownKey));
        });
        with_gateway(|g| assert_eq!(g.set_config(1, 4, &mut |_| {}), Err(UnknownKey)));
    }

    /// Deadlines past the end of the clock stop at its last value instead of overflowing.
    #[test]
    fn the_largest_clock_values_do_not_overflow() {
        const END: u64 = u64::MAX;
        with_gateway_and_config(true, |g| {
            assert_eq!(tick(g, END - 300), [Short::Tx(1, 1)]);
            let applied = EventKind::ConfigApplied { key: 1, value: 10 };
            assert_eq!(
                serial(g, &frame(config::ACK, &[1, 1])),
                [Short::Event(1, applied), Short::Tx(2, 2)]
            );
            assert_eq!(tick(g, END - 300), []); // sends event 1 to shore

            // Item 2 is sent again at END - 100, with its next deadline 400 ms later.
            assert_eq!(tick(g, END - 100), [Short::Tx(2, 2)]);

            // Both the item and the event are due at END.
            let mut sent = None;
            let outputs = collect(|mut out| sent = g.tick(END, &mut out).unwrap());
            assert_eq!(outputs, [Short::Tx(2, 2)]);
            let packet = sent.unwrap();
            assert_eq!(packet.events().map(|e| e.id).collect::<Vec<_>>(), [1]);

            // A first send at END also needs a deadline.
            serial(g, &frame(config::ACK, &[2, 2]));
            let outputs = collect(|mut out| g.set_config(1, 11, &mut out).unwrap());
            assert_eq!(outputs, [Short::Tx(3, 1)]);
        });
    }

    #[test]
    fn the_largest_compass_times_do_not_overflow() {
        with_gateway(|g| {
            serial(g, &fix_frame(1, (1 << 63) - 1)); // the latest time a fix can have
            assert_eq!(compass(g, 100, u64::MAX - 1), [Short::Nav(1, None)]);
            assert_eq!(compass(g, 200, u64::MAX), []);
            assert_eq!(g.compass_state().samples, 2);
        });
    }

    #[test]
    fn packet_includes_what_the_same_tick_produced() {
        with_gateway(|g| {
            serial(g, &fix_frame(1, 1000));
            let packet = g.tick(1250, &mut |_| {}).unwrap().unwrap();
            assert_eq!(packet.nav.map(|nav| nav.fix.seq), Some(1));
            assert_eq!(packet.events().count(), 0);

            serial(g, &fix_frame(0, 5000)); // restart: event 1
            let packet = g.tick(1300, &mut |_| {}).unwrap().unwrap();
            assert_eq!(packet.events().map(|e| e.id).collect::<Vec<_>>(), [1]);
            assert_eq!(packet.nav, None);
            assert_eq!(g.uplink_ack(2), Err(AckTooHigh));
            assert_eq!(g.uplink_ack(1), Ok(1));
        });
    }

    /// The `init` settings of the spec's examples (spec p. 8).
    const EXAMPLE: Settings = Settings {
        gnss_period_ms: 100,
        max_jitter_ms: 10,
        compass_address: 42,
        max_interp_gap_ms: 120,
        max_wait_ms: 250,
        max_pending: 8,
        history_ms: 1000,
    };

    #[test]
    fn settings_must_be_in_range() {
        let out_of_range = |name, min, max| Err(SettingsError::OutOfRange { name, min, max });
        let cases = [
            (
                Settings {
                    gnss_period_ms: 0,
                    ..EXAMPLE
                },
                out_of_range("gnss_period_ms", 1, 60_000),
            ),
            (
                Settings {
                    gnss_period_ms: 60_000,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    gnss_period_ms: 60_001,
                    ..EXAMPLE
                },
                out_of_range("gnss_period_ms", 1, 60_000),
            ),
            (
                Settings {
                    max_interp_gap_ms: 0,
                    ..EXAMPLE
                },
                out_of_range("max_interp_gap_ms", 1, 60_000),
            ),
            (
                Settings {
                    max_interp_gap_ms: 60_001,
                    ..EXAMPLE
                },
                out_of_range("max_interp_gap_ms", 1, 60_000),
            ),
            (
                Settings {
                    max_jitter_ms: 0,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    max_jitter_ms: 99,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    max_jitter_ms: 100,
                    ..EXAMPLE
                },
                out_of_range("max_jitter_ms", 0, 99),
            ),
            (
                Settings {
                    compass_address: 253,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    compass_address: 254,
                    ..EXAMPLE
                },
                out_of_range("compass_address", 0, 253),
            ),
            (
                Settings {
                    max_wait_ms: 0,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    max_wait_ms: 60_001,
                    ..EXAMPLE
                },
                out_of_range("max_wait_ms", 0, 60_000),
            ),
            (
                Settings {
                    max_pending: 0,
                    ..EXAMPLE
                },
                out_of_range("max_pending", 1, 1024),
            ),
            (
                Settings {
                    max_pending: 1024,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    max_pending: 1025,
                    ..EXAMPLE
                },
                out_of_range("max_pending", 1, 1024),
            ),
            (
                Settings {
                    history_ms: 120,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    history_ms: 119,
                    ..EXAMPLE
                },
                out_of_range("history_ms", 120, 600_000),
            ),
            (
                Settings {
                    history_ms: 600_000,
                    ..EXAMPLE
                },
                Ok(()),
            ),
            (
                Settings {
                    history_ms: 600_001,
                    ..EXAMPLE
                },
                out_of_range("history_ms", 120, 600_000),
            ),
        ];
        for (settings, expected) in cases {
            assert_eq!(check(&settings), expected, "{settings:?}");
        }
    }

    #[test]
    fn new_refuses_fix_storage_that_is_too_small() {
        let storage = Storage {
            samples: &mut [],
            fixes: &mut [Fix::default(); 8],
            events: &mut [],
        };
        assert_eq!(
            Gateway::new(EXAMPLE, None, None, storage).err(),
            Some(SettingsError::FixStorageTooSmall { needed: 9 })
        );
    }

    #[test]
    fn new_refuses_bad_settings() {
        let mut samples = vec![Sample::default(); 1001];
        let mut fixes = [Fix::default(); 9];
        let mut events = [Unacked::EMPTY; 8];
        let mut new = |settings, config, uplink| {
            let storage = Storage {
                samples: &mut samples,
                fixes: &mut fixes,
                events: &mut events,
            };
            Gateway::new(settings, config, uplink, storage).map(|_| ())
        };
        let config = ConfigSettings {
            items: &[(5, 1), (5, 2)],
            ack_timeout_ms: 200,
            max_backoff_ms: 800,
        };
        let uplink = UplinkSettings {
            budget_bytes: 23,
            rto_ms: 400,
        };
        assert_eq!(new(EXAMPLE, None, None), Ok(()));
        let bad = Settings {
            max_wait_ms: 60_001,
            ..EXAMPLE
        };
        let max_wait = SettingsError::OutOfRange {
            name: "max_wait_ms",
            min: 0,
            max: 60_000,
        };
        assert_eq!(new(bad, None, None), Err(max_wait));
        let duplicate = SettingsError::DuplicateKey(5);
        assert_eq!(new(EXAMPLE, Some(config), None), Err(duplicate));
        let budget = SettingsError::OutOfRange {
            name: "budget_bytes",
            min: 24,
            max: 1500,
        };
        assert_eq!(new(EXAMPLE, None, Some(uplink)), Err(budget));
    }
}
