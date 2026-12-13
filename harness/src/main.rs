//! Connects the gateway to stdin and stdout: one JSON command per line in, one JSON
//! response per line out (spec p. 3).

mod lines;
mod protocol;
mod session;

use lines::Line;
use nav_gateway::compass::history::{MAX_SAMPLES, Sample};
use nav_gateway::fusion::MAX_QUEUE;
use nav_gateway::gateway::Storage;
use nav_gateway::gnss::fix::Fix;
use nav_gateway::uplink::{MAX_UNACKED, Unacked};
use protocol::Response;
use session::Session;
use std::io::{self, BufWriter, Write};

/// Longer lines get an error, so that endless input cannot use up the memory.
const MAX_LINE: usize = 16 * 1024 * 1024;

fn main() -> io::Result<()> {
    // Enough for any settings that `init` accepts, reserved once.
    let mut samples = vec![Sample::default(); MAX_SAMPLES];
    let mut fixes = vec![Fix::default(); MAX_QUEUE];
    let mut events = vec![Unacked::EMPTY; MAX_UNACKED];
    let mut session = Session::new(Storage {
        samples: &mut samples,
        fixes: &mut fixes,
        events: &mut events,
    });

    let mut input = io::stdin().lock();
    let mut output = BufWriter::new(io::stdout().lock());
    let mut buffer = Vec::new();
    loop {
        let response = match lines::read(&mut input, &mut buffer, MAX_LINE)? {
            Line::Complete => session.handle(&buffer),
            Line::TooLong => Response::Error {
                message: format!("line is longer than {MAX_LINE} bytes"),
            },
            Line::End => return Ok(()),
        };
        serde_json::to_writer(&mut output, &response)?;
        output.write_all(b"\n")?;
        output.flush()?; // the other side may wait for this response
    }
}
