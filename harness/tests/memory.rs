//! Checks that the program's memory does not grow over a long run (spec p. 3: memory must
//! not grow without bound, whatever the input).
//!
//! One run of the real program gets a vessel's normal traffic: compass samples, fixes, ticks,
//! a receiver restart every 50 fixes, and a configuration that the receiver never answers.
//! Its resident memory is read with `ps` after a warm-up and again at the end, while the
//! program is still running. Run with `--nocapture` to see the two figures.

#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

#[allow(dead_code)] // only INIT is used here
mod common;

use common::INIT;
use std::io::{BufRead, BufReader, Write};
use std::process::{Command, Stdio};
use std::sync::mpsc;

/// Compass samples per phase, one every 50 ms. Each comes with a tick, and every second one
/// with a fix, so a phase has 2.5 commands per sample.
const WARM_UP_SAMPLES: u64 = 40_000;
const MEASURED_SAMPLES: u64 = 200_000;

/// How much the memory may grow between the two readings. Steady memory stays well below.
const MAX_GROWTH_KB: u64 = 1024;

/// All storage is reserved at startup (about 12 MB), so this is a generous upper bound.
const MAX_TOTAL_KB: u64 = 64 * 1024;

/// CRC-16/CCITT-FALSE (spec p. 4).
fn crc16(bytes: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// A FIX frame (spec p. 4) at a fixed position.
fn fix_frame(seq: u16, time_ms: u64) -> Vec<u8> {
    let mut covered = vec![0x01, 22, 0]; // msg_id, length
    covered.extend(seq.to_le_bytes());
    covered.extend(time_ms.to_le_bytes());
    covered.extend(301_234_567_i32.to_le_bytes());
    covered.extend((-977_654_321_i32).to_le_bytes());
    covered.extend(512_u16.to_le_bytes());
    covered.extend([4, 14]); // fix_type, sats
    let mut frame = vec![0xA5, 0x5A];
    frame.extend(&covered);
    frame.extend(crc16(&covered).to_le_bytes());
    frame
}

/// The commands for compass samples `from..to`.
fn commands(from: u64, to: u64) -> Vec<u8> {
    let mut text = String::new();
    for i in from..to {
        let t_ms = 1000 + 50 * i;
        let heading = ((i * 20) % 36_000) as u16;
        let mut data = heading.to_le_bytes().to_vec();
        data.extend([0x90, 0x01, 0x01, 0xFF, 0xFF, 0xFF]); // rate, calibrated, reserved
        text += &format!(
            "{{\"command\":\"can_rx\",\"parameters\":{{\"id\":\"0CFF102A\",\"data\":\"{}\",\"t_ms\":{t_ms}}}}}\n",
            hex::encode(data)
        );
        if i % 2 == 0 {
            // seq goes back to 0 every 50 fixes: a receiver restart, with its events.
            let seq = ((i / 2) % 50) as u16;
            text += &format!(
                "{{\"command\":\"serial_rx\",\"parameters\":{{\"bytes\":\"{}\"}}}}\n",
                hex::encode(fix_frame(seq, t_ms + 5))
            );
        }
        text += &format!("{{\"command\":\"tick\",\"parameters\":{{\"now_ms\":{t_ms}}}}}\n");
    }
    text.into_bytes()
}

/// Resident memory of a process in KB, as `ps` reports it.
fn resident_kb(pid: u32) -> u64 {
    let output = Command::new("ps")
        .args(["-o", "rss=", "-p", &pid.to_string()])
        .output()
        .unwrap();
    String::from_utf8(output.stdout)
        .unwrap()
        .trim()
        .parse()
        .unwrap()
}

#[test]
fn memory_does_not_grow_over_a_long_run() {
    let init = INIT.replace(
        r#""history_ms":1000"#,
        r#""history_ms":1000,"config":{"items":[{"key":1,"value":10},{"key":2,"value":3}],"ack_timeout_ms":200,"max_backoff_ms":800},"uplink":{"budget_bytes":40,"rto_ms":400}"#,
    );
    let mut warm_up = init.into_bytes();
    warm_up.push(b'\n');
    warm_up.extend(commands(0, WARM_UP_SAMPLES));
    let measured = commands(WARM_UP_SAMPLES, WARM_UP_SAMPLES + MEASURED_SAMPLES);
    let lines = |bytes: &[u8]| bytes.iter().filter(|&&b| b == b'\n').count();
    let warm_up_lines = lines(&warm_up);
    let all_lines = warm_up_lines + lines(&measured);

    let mut child = Command::new(env!("CARGO_BIN_EXE_nav-gateway"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let pid = child.id();

    // As in common::run, the input is written from another thread so that neither side can
    // block the other. Here the writer also pauses after each phase until this thread has
    // read the memory, and keeps stdin open until then, so that the program is still running.
    let mut stdin = child.stdin.take().unwrap();
    let (go, wait) = mpsc::channel::<()>();
    let writer = std::thread::spawn(move || {
        stdin.write_all(&warm_up).unwrap();
        stdin.flush().unwrap();
        wait.recv().unwrap();
        stdin.write_all(&measured).unwrap();
        stdin.flush().unwrap();
        wait.recv().unwrap(); // dropping stdin then ends the program's input
    });

    let mut responses = BufReader::new(child.stdout.take().unwrap()).lines();
    let mut read_until = |count: usize| {
        for _ in 0..count {
            let line = responses.next().unwrap().unwrap();
            assert!(line.starts_with(r#"{"status":"ok""#), "{line}");
        }
    };

    read_until(warm_up_lines);
    let after_warm_up = resident_kb(pid);
    go.send(()).unwrap();

    read_until(all_lines - warm_up_lines);
    let at_end = resident_kb(pid);
    go.send(()).unwrap();

    writer.join().unwrap();
    assert!(child.wait().unwrap().success());
    assert!(responses.next().is_none(), "one response per line");

    eprintln!(
        "{all_lines} commands; resident memory {after_warm_up} KB after {warm_up_lines}, {at_end} KB at the end"
    );
    assert!(at_end <= MAX_TOTAL_KB, "{at_end} KB in total");
    assert!(
        at_end <= after_warm_up + MAX_GROWTH_KB,
        "grew from {after_warm_up} KB to {at_end} KB"
    );
}
