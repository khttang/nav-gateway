//! Shared by the tests that run the program.

use serde_json::Value;
use std::io::Write;
use std::process::{Command, Stdio};

/// The parameters used by the spec's examples (p. 6).
pub const INIT: &str = r#"{"command":"init","parameters":{"gnss_period_ms":100,"max_jitter_ms":10,"compass_address":42,"max_interp_gap_ms":120,"max_wait_ms":250,"max_pending":8,"history_ms":1000}}"#;

/// Sends the input to the program and returns its responses.
pub fn run(input: &[u8]) -> Vec<Value> {
    // Starts the real program as a second process, which runs `main` in harness/src/main.rs.
    // Cargo builds it before the tests and sets this variable to its path.
    let mut child = Command::new(env!("CARGO_BIN_EXE_nav-gateway"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();

    // The input is written from another thread while this one reads the output, because
    // pipes hold only a limited amount (often 64 KiB). Writing all the input first could
    // deadlock on a long input:
    //   1. The program answers each line, and nobody reads the answers yet, so its stdout
    //      pipe fills up and it blocks on writing.
    //   2. While blocked, it stops reading its stdin, so that pipe fills up too.
    //   3. Then this test blocks on writing, and both sides wait for each other forever.
    // With two threads, the output is always drained, so both sides keep moving.
    // When the thread finishes, `stdin` is dropped, which closes the pipe: the program
    // sees the end of its input and exits, which `wait_with_output` waits for.
    let mut stdin = child.stdin.take().unwrap();
    let input = input.to_vec();
    let writer = std::thread::spawn(move || stdin.write_all(&input).unwrap());
    let output = child.wait_with_output().unwrap();
    writer.join().unwrap();

    assert!(output.status.success());
    let text = String::from_utf8(output.stdout).unwrap();
    text.lines()
        .map(|line| serde_json::from_str(line).unwrap())
        .collect()
}
