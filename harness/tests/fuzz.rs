//! Sends damaged commands to the program. Whatever the input, it must not crash, and
//! every line must get exactly one response (spec p. 3).

#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

mod common;

use common::{INIT, run};

const COMMANDS: [&str; 7] = [
    INIT,
    r#"{"command":"serial_rx","parameters":{"bytes":"a55a0116000100ed030000000000008779f411cf2dbac50002040ea444"}}"#,
    r#"{"command":"can_rx","parameters":{"id":"0CFF102A","data":"3c8c9001fdffffff","t_ms":1000}}"#,
    r#"{"command":"tick","parameters":{"now_ms":1360}}"#,
    r#"{"command":"set_config","parameters":{"key":1,"value":4}}"#,
    r#"{"command":"uplink_ack","parameters":{"ack":1}}"#,
    r#"{"command":"get_state","parameters":{}}"#,
];

#[test]
fn every_line_gets_one_response_whatever_it_contains() {
    let full_init = INIT.replace(
        r#""history_ms":1000"#,
        r#""history_ms":1000,"config":{"items":[{"key":1,"value":10}],"ack_timeout_ms":200,"max_backoff_ms":800},"uplink":{"budget_bytes":40,"rto_ms":400}"#,
    );
    let mut state: u64 = 1; // fixed seed, so that a failure can be repeated
    let mut below = |limit: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state % limit as u64) as usize
    };

    let mut input = full_init.into_bytes();
    let lines = 100_000;
    for _ in 1..lines {
        let mut line = COMMANDS[below(COMMANDS.len())].as_bytes().to_vec();
        for _ in 0..below(4) {
            if line.is_empty() {
                break;
            }
            let at = below(line.len());
            match below(5) {
                0 => line[at] = below(256) as u8,
                1 => line[at] = b"0123456789abcdef{}[]\",:-"[below(24)],
                2 => drop(line.remove(at)),
                3 => line.truncate(at + 1),
                _ => line.insert(at, b'0' + below(10) as u8),
            }
        }
        line.retain(|&byte| byte != b'\n');
        input.push(b'\n');
        input.extend(line);
    }

    let responses = run(&input);
    assert_eq!(responses.len(), lines);
    let accepted = responses.iter().filter(|r| r["status"] == "ok").count();
    let rejected = responses.iter().filter(|r| r["status"] == "error").count();
    assert_eq!(accepted + rejected, lines);
    assert!(accepted > 1_000 && rejected > 1_000);
}
