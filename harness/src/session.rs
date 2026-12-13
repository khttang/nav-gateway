//! Runs commands against the gateway, which exists only after a successful `init`
//! (spec p. 6).

use crate::protocol::{self, Command, Outputs, Payload, Response};
use nav_gateway::gateway::{ClockWentBack, Gateway, Storage};

#[derive(Debug)]
pub struct Session<'a> {
    /// Lent to the gateway by `init`, so this is `None` once the gateway exists.
    storage: Option<Storage<'a>>,
    gateway: Option<Gateway<'a>>,
}

impl<'a> Session<'a> {
    pub fn new(storage: Storage<'a>) -> Self {
        Self {
            storage: Some(storage),
            gateway: None,
        }
    }

    /// Handles one line of input, which always gets exactly one response.
    pub fn handle(&mut self, line: &[u8]) -> Response {
        match protocol::parse(line).and_then(|command| self.run(command)) {
            Ok(payload) => Response::Ok(payload),
            Err(message) => Response::Error { message },
        }
    }

    fn run(&mut self, command: Command) -> Result<Payload, String> {
        let mut outputs = Outputs::default();
        let mut out = |output| outputs.add(output);

        match (command, &mut self.gateway) {
            (Command::Init(settings), gateway) => {
                let storage = self.storage.take().ok_or("already initialized")?;
                Ok(state(gateway.insert(Gateway::new(settings, storage))))
            }
            (_, None) => Err("not initialized".into()),
            (Command::SerialRx { bytes }, Some(gateway)) => {
                gateway.serial_rx(&bytes, &mut out);
                Ok(Payload::SerialRx {
                    fixes: outputs.fixes,
                    nav: outputs.nav,
                    events: outputs.events,
                })
            }
            (Command::CanRx { id, data, t_ms }, Some(gateway)) => {
                let sample = gateway.can_rx(id, &data, t_ms, &mut out);
                Ok(Payload::CanRx {
                    sample: sample.map(Into::into),
                    nav: outputs.nav,
                    events: outputs.events,
                })
            }
            (Command::Tick { now_ms }, Some(gateway)) => match gateway.tick(now_ms, &mut out) {
                Ok(()) => Ok(Payload::Tick {
                    nav: outputs.nav,
                    events: outputs.events,
                }),
                Err(ClockWentBack) => Err("now_ms is before the previous tick".into()),
            },
            (Command::GetState, Some(gateway)) => Ok(state(gateway)),
        }
    }
}

fn state(gateway: &Gateway) -> Payload {
    Payload::State {
        gnss: gateway.gnss_state().into(),
        compass: gateway.compass_state().into(),
        pending: gateway.pending().collect(),
    }
}
