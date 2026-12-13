//! Runs the program and compares its responses with scripts of commands and expected
//! responses.

// A failed test should panic. clippy.toml only covers functions marked #[test].
#![allow(clippy::unwrap_used, clippy::indexing_slicing)]

use serde_json::Value;
use std::io::Write;
use std::process::{Command, Stdio};

const INIT: &str = r#"{"command":"init","parameters":{"gnss_period_ms":100,"max_jitter_ms":10,"compass_address":42,"max_interp_gap_ms":120,"max_wait_ms":250,"max_pending":8,"history_ms":1000}}"#;

/// Sends the input to the program and returns its responses.
fn run(input: &[u8]) -> Vec<Value> {
    let mut child = Command::new(env!("CARGO_BIN_EXE_nav-gateway"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();

    // Written from another thread, so that neither side can block the other.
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

/// Runs a script of `{command}` lines, each followed by a `-> {response}` line.
fn check_script(script: &str) {
    let lines = || {
        script
            .lines()
            .filter(|l| !l.is_empty() && !l.starts_with('#'))
    };
    let commands: Vec<&str> = lines().filter(|l| !l.starts_with("->")).collect();
    let expected: Vec<&str> = lines().filter_map(|l| l.strip_prefix("->")).collect();
    assert!(!commands.is_empty());
    assert_eq!(commands.len(), expected.len());

    let responses = run(commands.join("\n").as_bytes());
    assert_eq!(responses.len(), commands.len());
    for ((command, expected), response) in commands.iter().zip(expected).zip(responses) {
        let expected: Value = serde_json::from_str(expected).unwrap();
        assert_eq!(response, expected, "in response to {command}");
    }
}

#[test]
fn base_example() {
    check_script(include_str!("examples/base.txt"));
}

#[test]
fn config_example() {
    check_script(include_str!("examples/config.txt"));
}

#[test]
fn config_limits() {
    let item = |key: i64, value: i64| format!(r#"{{"key":{key},"value":{value}}}"#);
    let items = |count: i64| {
        let items: Vec<String> = (0..count).map(|key| item(key, 0)).collect();
        items.join(",")
    };
    let config = |items: String, ack_timeout_ms: i64, max_backoff_ms: i64| {
        format!(
            r#"{{"items":[{items}],"ack_timeout_ms":{ack_timeout_ms},"max_backoff_ms":{max_backoff_ms}}}"#
        )
    };
    for (config, accepted) in [
        (config(items(0), 200, 800), false),
        (config(items(1), 200, 800), true),
        (config(items(16), 200, 800), true),
        (config(items(17), 200, 800), false),
        (config(item(255, 65535), 200, 800), true),
        (config(item(256, 0), 200, 800), false),
        (config(item(0, 65536), 200, 800), false),
        (config(item(-1, 0), 200, 800), false),
        (
            config([item(5, 1), item(6, 1), item(5, 2)].join(","), 200, 800),
            false,
        ), // same key
        (config(items(1), 0, 800), false),
        (config(items(1), 1, 1), true),
        (config(items(1), 60_000, 600_000), true),
        (config(items(1), 60_001, 600_000), false),
        (config(items(1), 200, 199), false),
        (config(items(1), 200, 600_001), false),
        (r#"{"items":[{"key":1,"value":1}]}"#.into(), false),
        ("null".into(), false),
        ("[]".into(), false),
    ] {
        let mut init: Value = serde_json::from_str(INIT).unwrap();
        init["parameters"]["config"] = serde_json::from_str(&config).unwrap();
        check_accepted(&[(&init.to_string(), accepted)]);
    }
}

#[test]
fn set_config_needs_a_configuration() {
    check_accepted(&[
        (INIT, true),
        (
            r#"{"command":"set_config","parameters":{"key":1,"value":1}}"#,
            false,
        ),
    ]);
}

/// Checks whether each line is accepted, after the given first line.
fn check_accepted(cases: &[(&str, bool)]) {
    let input: Vec<&str> = cases.iter().map(|(line, _)| *line).collect();
    let responses = run(input.join("\n").as_bytes());
    assert_eq!(responses.len(), cases.len());
    for ((line, accepted), response) in cases.iter().zip(responses) {
        let status = if *accepted { "ok" } else { "error" };
        assert_eq!(response["status"], status, "{line} gave {response}");
        if !accepted {
            assert!(response["payload"]["message"].is_string());
        }
    }
}

#[test]
fn init_must_come_first_and_only_once() {
    let bad_init = INIT.replace("\"max_pending\":8", "\"max_pending\":0");
    check_accepted(&[
        (r#"{"command":"get_state","parameters":{}}"#, false),
        (r#"{"command":"tick","parameters":{"now_ms":1}}"#, false),
        (&bad_init, false),
        (INIT, true), // a failed init does not count
        (INIT, false),
        (r#"{"command":"get_state","parameters":{}}"#, true),
    ]);
}

#[test]
fn init_limits() {
    for (name, value, accepted) in [
        ("gnss_period_ms", "0", false),
        ("gnss_period_ms", "60000", true),
        ("gnss_period_ms", "60001", false),
        ("max_jitter_ms", "0", true),
        ("max_jitter_ms", "99", true), // one less than gnss_period_ms
        ("max_jitter_ms", "100", false),
        ("compass_address", "0", true),
        ("compass_address", "253", true),
        ("compass_address", "254", false),
        ("compass_address", "298", false), // 42 if cut to one byte
        ("max_interp_gap_ms", "0", false),
        ("max_interp_gap_ms", "1000", true), // same as history_ms
        ("max_interp_gap_ms", "1001", false),
        ("max_wait_ms", "0", true),
        ("max_wait_ms", "60000", true),
        ("max_wait_ms", "60001", false),
        ("max_pending", "0", false),
        ("max_pending", "1024", true),
        ("max_pending", "1025", false),
        ("history_ms", "119", false), // below max_interp_gap_ms
        ("history_ms", "120", true),
        ("history_ms", "600000", true),
        ("history_ms", "600001", false),
        ("history_ms", "-1", false),
        ("history_ms", "1000.0", false),
        ("history_ms", "\"1000\"", false),
        ("history_ms", "null", false),
    ] {
        let mut init: Value = serde_json::from_str(INIT).unwrap();
        init["parameters"][name] = serde_json::from_str(value).unwrap();
        check_accepted(&[(&init.to_string(), accepted)]);
    }
}

#[test]
fn invalid_commands_get_an_error_and_change_nothing() {
    let state = r#"{"command":"get_state","parameters":{}}"#;
    let cases = [
        (INIT, true),
        (state, true),
        ("", false),
        ("hello", false),
        ("[]", false),
        ("{}", false),
        (r#"{"command":"tick","parameters":{"now_ms":5}"#, false), // not closed
        (r#"{"command":"reboot","parameters":{}}"#, false),
        (r#"{"command":7,"parameters":{}}"#, false),
        (r#"{"command":"tick"}"#, false),
        (r#"{"command":"tick","parameters":[]}"#, false),
        (r#"{"command":"tick","parameters":{}}"#, false),
        (r#"{"command":"tick","parameters":{"now_ms":"5"}}"#, false),
        (r#"{"command":"tick","parameters":{"now_ms":-5}}"#, false),
        (
            r#"{"command":"tick","parameters":{"now_ms":9223372036854775808}}"#,
            false,
        ),
        (
            r#"{"command":"serial_rx","parameters":{"bytes":"a5a"}}"#,
            false,
        ), // half a byte
        (
            r#"{"command":"serial_rx","parameters":{"bytes":"zz"}}"#,
            false,
        ),
        (r#"{"command":"serial_rx","parameters":{"bytes":5}}"#, false),
        (
            r#"{"command":"can_rx","parameters":{"id":"20000000","data":"","t_ms":1}}"#,
            false,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"+CFF102A","data":"","t_ms":1}}"#,
            false,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"","data":"","t_ms":1}}"#,
            false,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"1","data":"000000000000000000","t_ms":1}}"#,
            false,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"1","data":"","t_ms":9223372036854775808}}"#,
            false,
        ),
        (state, true),
    ];
    check_accepted(&cases);

    let input: Vec<&str> = cases.iter().map(|(line, _)| *line).collect();
    let responses = run(input.join("\n").as_bytes());
    assert_eq!(responses[1], responses[responses.len() - 1]);
}

#[test]
fn limits_that_are_still_valid() {
    check_accepted(&[
        (INIT, true),
        (r#"{"command":"serial_rx","parameters":{"bytes":""}}"#, true),
        (
            r#"{"command":"serial_rx","parameters":{"bytes":"A55a"}}"#,
            true,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"1fffffff","data":"","t_ms":1}}"#,
            true,
        ),
        (
            r#"{"command":"can_rx","parameters":{"id":"0CFF102A","data":"3c8c9001fdffffff","t_ms":9223372036854775807}}"#,
            true,
        ),
        (
            r#"{"command":"tick","parameters":{"now_ms":9223372036854775807}}"#,
            true,
        ),
        (
            r#"{"command":"tick","parameters":{"now_ms":9223372036854775806}}"#,
            false,
        ),
    ]);
}

#[test]
fn bytes_that_are_not_text_get_an_error() {
    let mut input = vec![0xFF, 0x00, 0xFE, b'\n'];
    input.extend(INIT.as_bytes());
    let responses = run(&input);
    assert_eq!(responses.len(), 2);
    assert_eq!(responses[0]["status"], "error");
    assert_eq!(responses[1]["status"], "ok");
}

#[test]
fn a_line_over_the_limit_gets_one_error_and_the_next_line_works() {
    let mut input = vec![b'x'; 17 * 1024 * 1024];
    input.push(b'\n');
    input.extend(INIT.as_bytes());
    let responses = run(&input);
    assert_eq!(responses.len(), 2);
    assert_eq!(responses[0]["status"], "error");
    assert_eq!(responses[1]["status"], "ok");
}
