//! Checks the whole gateway against long random inputs: noise, corrupted and split
//! frames, bad timestamps, restarts, and a compass that goes quiet (spec p. 3).

#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use nav_gateway::compass::history::Sample;
use nav_gateway::gateway::{Gateway, Output, Settings, Storage};
use nav_gateway::gnss::config::ConfigSettings;
use nav_gateway::gnss::crc::crc16;
use nav_gateway::gnss::fix::Fix;
use nav_gateway::uplink::{Unacked, UplinkSettings};

const MAX_PENDING: usize = 8;

#[derive(Clone)]
enum Input {
    Serial(Vec<u8>),
    Can { id: u32, data: Vec<u8>, t_ms: u64 },
    Tick(u64),
    SetConfig { key: u8, value: u16 },
}

/// A small generator with a fixed seed, so that a failure can be repeated.
struct Random(u64);

impl Random {
    fn below(&mut self, limit: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % limit
    }

    fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }
}

fn frame(msg_id: u8, payload: &[u8]) -> Vec<u8> {
    let mut bytes = vec![0xA5, 0x5A, msg_id];
    bytes.extend((payload.len() as u16).to_le_bytes());
    bytes.extend(payload);
    bytes.extend(crc16(&bytes[2..]).to_le_bytes());
    bytes
}

/// About `steps` x 50 ms of a vessel's life, with every fault in the spec's fault model (spec p. 3).
fn random_inputs(seed: u64, steps: u64) -> Vec<Input> {
    let mut random = Random(seed);
    let mut inputs = Vec::new();
    let mut seq: u16 = 65_000; // wraps early on
    for step in 1..=steps {
        let now = step * 50;

        if !random.chance(10) && step % 100 > 10 {
            let heading = match random.below(20) {
                0 => 0xFFFF,
                1 => 36_000,
                _ => random.below(36_000) as u16,
            };
            let mut data = heading.to_le_bytes().to_vec();
            data.extend([0, 0, random.below(4) as u8, 0, 0, 0]);
            data.truncate(if random.chance(2) { 5 } else { 8 });
            let id = if random.chance(5) {
                0x0CFF_102B
            } else {
                0x0CFF_102A
            };
            let t_ms = now - random.below(60).min(now); // sometimes out of order
            inputs.push(Input::Can { id, data, t_ms });
        }

        let mut bytes = Vec::new();
        if step % 2 == 0 {
            seq = if random.chance(1) {
                0
            } else {
                seq.wrapping_add(1)
            };
            let time = if random.chance(3) {
                random.below(1 << 62)
            } else {
                now - random.below(5)
            };
            let mut payload = seq.to_le_bytes().to_vec();
            payload.extend(time.to_le_bytes());
            payload.extend([0; 12]);
            bytes.extend(frame(0x01, &payload));
        }
        if random.chance(20) {
            let answer = [random.below(6) as u8, random.below(4) as u8, 7];
            let (msg_id, len) = if random.chance(50) {
                (0x11, 2)
            } else {
                (0x12, 3)
            };
            bytes.extend(frame(msg_id, &answer[..len]));
        }
        // The line can change, drop, or add bytes.
        if random.chance(10) && !bytes.is_empty() {
            let at = random.below(bytes.len() as u64) as usize;
            match random.below(3) {
                0 => bytes[at] ^= 1 << random.below(8),
                1 => drop(bytes.remove(at)),
                _ => bytes.insert(at, [0xA5, 0x5A, 0x00][random.below(3) as usize]),
            }
        }
        inputs.push(Input::Serial(bytes));

        if random.chance(2) {
            let (key, value) = (random.below(4) as u8, random.below(100) as u16);
            inputs.push(Input::SetConfig { key, value });
        }
        inputs.push(Input::Tick(now));
    }
    inputs
}

/// Runs the inputs through a new gateway. Returns everything it produced except packets,
/// and the `seq` of each fix still waiting.
fn run(inputs: &[Input], with_uplink: bool) -> (Vec<Output>, Vec<u16>) {
    let settings = Settings {
        gnss_period_ms: 100,
        max_jitter_ms: 10,
        compass_address: 42,
        max_interp_gap_ms: 120,
        max_wait_ms: 250,
        max_pending: MAX_PENDING,
        history_ms: 1000,
    };
    let config = ConfigSettings {
        items: &[(1, 10), (2, 3), (3, 1)],
        ack_timeout_ms: 200,
        max_backoff_ms: 800,
    };
    let uplink = UplinkSettings {
        budget_bytes: 40,
        rto_ms: 400,
    };
    let storage = Storage {
        samples: &mut [Sample::default(); 1001],
        fixes: &mut [Fix::default(); MAX_PENDING + 1],
        events: &mut [Unacked::EMPTY; 256],
    };
    let mut gateway = Gateway::new(
        settings,
        Some(config),
        with_uplink.then_some(uplink),
        storage,
    )
    .unwrap();

    let mut outputs = Vec::new();
    let mut out = |output| outputs.push(output);
    for (i, input) in inputs.iter().enumerate() {
        match input {
            Input::Serial(bytes) => gateway.serial_rx(bytes, &mut out),
            Input::Can { id, data, t_ms } => {
                gateway.can_rx(*id, data, *t_ms, &mut out);
            }
            Input::Tick(now_ms) => {
                gateway.tick(*now_ms, &mut out).unwrap();
            }
            Input::SetConfig { key, value } => {
                let _ = gateway.set_config(*key, *value, &mut out); // key 0 is unknown
            }
        }
        // Shore answers only now and then, so events pile up in between.
        if i % 1000 == 999
            && let Some(uplink) = gateway.uplink()
        {
            let _ = gateway.uplink_ack(uplink.acked() + 1);
        }
        assert!(gateway.pending().count() <= MAX_PENDING);
    }
    let pending = gateway.pending().collect();
    (outputs, pending)
}

#[test]
fn every_fix_gets_one_solution_in_order_and_events_are_numbered() {
    for seed in 1..=20 {
        let (outputs, pending) = run(&random_inputs(seed, 5_000), true);
        let mut accepted = Vec::new();
        let mut solved = Vec::new();
        let mut events = Vec::new();
        for output in outputs {
            match output {
                Output::Fix(a) => accepted.push((a.fix.seq, a.fix.time_ms)),
                Output::Nav(nav) => solved.push((nav.fix.seq, nav.fix.time_ms)),
                Output::Event(event) => events.push(event.id),
                Output::Tx(_) => {}
            }
        }
        assert!(solved.len() > 1_000 && events.len() > 10);
        let (done, waiting) = accepted.split_at(solved.len());
        assert_eq!(done, solved);
        assert!(waiting.iter().map(|(seq, _)| *seq).eq(pending));
        assert!(events.iter().copied().eq(1..=events.len() as u64));
    }
}

/// The uplink must not affect navigation: turning it on changes no other output.
#[test]
fn uplink_does_not_change_anything_else() {
    for seed in 1..=20 {
        let inputs = random_inputs(seed, 5_000);
        assert!(run(&inputs, true) == run(&inputs, false), "seed {seed}");
    }
}

/// A serial read can end anywhere (spec p. 3), so where it ends must not matter.
#[test]
fn splitting_reads_changes_nothing() {
    for seed in 1..=20 {
        let inputs = random_inputs(seed, 2_000);
        let mut random = Random(seed);
        let mut split = Vec::new();
        for input in &inputs {
            match input {
                Input::Serial(bytes) if bytes.len() > 1 => {
                    let at = random.below(bytes.len() as u64) as usize;
                    split.push(Input::Serial(bytes[..at].to_vec()));
                    split.push(Input::Serial(bytes[at..].to_vec()));
                }
                _ => split.push(input.clone()),
            }
        }
        assert!(run(&inputs, false) == run(&split, false), "seed {seed}");
    }
}

#[test]
fn splitting_one_stream_at_every_point_changes_nothing() {
    let mut stream = vec![0x00, 0xA5]; // noise
    for (seq, time_ms) in [(1u16, 1000u64), (2, 1100), (0, 1200)] {
        let mut payload = seq.to_le_bytes().to_vec();
        payload.extend(time_ms.to_le_bytes());
        payload.extend([0; 12]);
        stream.extend(frame(0x01, &payload));
    }
    let tick = Input::Tick(900);
    let expected = run(&[tick.clone(), Input::Serial(stream.clone())], false);
    assert!(
        expected
            .0
            .iter()
            .filter(|o| matches!(o, Output::Fix(_)))
            .count()
            == 3
    );
    for at in 0..=stream.len() {
        let (first, second) = stream.split_at(at);
        let parts = [
            tick.clone(),
            Input::Serial(first.to_vec()),
            Input::Serial(second.to_vec()),
        ];
        assert!(run(&parts, false) == expected, "split at {at}");
    }
}
