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

Needs Rust 1.88 or newer.

```sh
cargo run --release
```

The program reads one JSON command per line from stdin and writes one JSON response per
line to stdout. To run the commands of the spec's first example:

```sh
grep '^{' harness/tests/examples/base.txt | cargo run --release -q
```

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
