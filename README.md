# Nav sensor gateway

Decodes a vessel's serial GNSS receiver and CAN compass, and combines them into a
navigation solution. Includes both follow-ons: receiver configuration and the uplink.

Design doc: https://docs.google.com/document/d/1SxNLmV5Do4fl-_795FvnaxeufiNqvhfNosWdhpzXe5c/edit?usp=sharing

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
| `harness/` | the program: JSON, stdin, and stdout |

Comments such as `(spec p. 5)` point to the page numbers printed in the project spec.
To check that the gateway needs no operating system, build it for a microcontroller:

```sh
rustup target add thumbv7em-none-eabihf
cargo build -p nav-gateway --target thumbv7em-none-eabihf
```
