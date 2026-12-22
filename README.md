# Nav sensor gateway

[![CI](https://github.com/khttang/nav-gateway/actions/workflows/ci.yml/badge.svg)](https://github.com/khttang/nav-gateway/actions/workflows/ci.yml)
![Version](https://img.shields.io/badge/Version-v0.1.0-blue?style=flat-square)
![Rust](https://img.shields.io/badge/Rust-1.88%2B-brightgreen?style=flat-square)
![no_std](https://img.shields.io/badge/core-no__std%2C%20no%20heap-orange?style=flat-square)
![unsafe](https://img.shields.io/badge/unsafe-forbidden-success?style=flat-square)
![Tests](https://img.shields.io/badge/Tests-100%2B%20passing-brightgreen?style=flat-square)
![Coverage](https://img.shields.io/badge/Coverage-%E2%89%A599%25%20lines-brightgreen?style=flat-square)

Decodes a vessel's serial GNSS receiver and CAN compass, and combines them into a
navigation solution. Includes both follow-ons: receiver configuration and the uplink.

Design doc: https://docs.google.com/document/d/1SxNLmV5Do4fl-_795FvnaxeufiNqvhfNosWdhpzXe5c/edit?usp=sharing
It also covers the known limitations, such as a receiver restart that the spec's sequence
rule cannot detect.

## Run

You need Rust 1.88 or newer ([install](https://rustup.rs)). Run everything from the top
folder of this repository.

The program has no menu or prompt. It reads one JSON command per line from stdin and writes
one JSON response per line to stdout.

**1. Try an example.** This sends the commands of the spec's first example, and prints one
response for each:

```sh
grep '^{' harness/tests/examples/base.txt | cargo run --release -q
```

The `grep` keeps only the commands: the file also holds comments and the expected responses,
which start with `->`. The other files in that folder run the same way.

**2. Type commands yourself.** Start the program:

```sh
cargo run --release
```

After it builds, it prints nothing and waits for input. Paste these lines, one at a time,
and press Enter after each. `init` must come first.

```json
{"command":"init","parameters":{"gnss_period_ms":100,"max_jitter_ms":10,"compass_address":42,"max_interp_gap_ms":120,"max_wait_ms":250,"max_pending":8,"history_ms":1000}}
{"command":"can_rx","parameters":{"id":"0CFF102A","data":"3c8c9001fdffffff","t_ms":1000}}
{"command":"get_state","parameters":{}}
```

The second one is a compass message, and its response shows the decoded heading, 359.00
degrees:

```json
{"status":"ok","payload":{"sample":{"t_ms":1000,"heading_cdeg":35900,"rate_cdps":400,"calibrated":true,"interference":false},"nav":[],"events":[]}}
```

Press Ctrl-D to quit.

## Test

```sh
cargo test
cargo clippy --workspace --all-targets
cargo cov        # coverage table; needs cargo-llvm-cov
cargo cov-html   # coverage line by line
```

| Tests | What they check |
|---|---|
| In each file under `src/` | one component at a time |
| `tests/robustness.rs` | the whole gateway on long random inputs with every fault in the spec |
| `harness/tests/examples.rs` | the program on the spec's three examples and two receiver restarts of our own, and all parameter limits |
| `harness/tests/fuzz.rs` | the program on damaged commands |
| `harness/tests/memory.rs` | the program's memory stays flat over 600,000 commands (about 14 MB); `-- --nocapture` prints the figures |

The examples are plain text in `harness/tests/examples/`, so a new one is easy to add.

## Layout

| Path | Contents |
|---|---|
| `src/` | the gateway: `no_std`, no heap, no dependencies |
| `src/gateway.rs` | connects the components below |
| `src/gnss/` | framing, fixes, restarts and timestamps, receiver configuration |
| `src/compass/` | CAN decoding and recent samples |
| `src/fusion.rs` | gives each fix its heading |
| `src/uplink.rs` | chooses what to send to shore |
| `src/ring.rs` | the fixed-size queue behind the samples, fixes, and events |
| `src/error.rs` | why settings were refused |
| `harness/` | the program: JSON, stdin, and stdout |

Comments such as `(spec p. 5)` point to the page numbers printed in the project spec.
To check that the gateway needs no operating system, build it for a microcontroller:

```sh
rustup target add thumbv7em-none-eabihf
cargo build -p nav-gateway --target thumbv7em-none-eabihf
```
