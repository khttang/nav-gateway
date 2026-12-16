//! Runs commands against the gateway, which exists only after a successful `init`
//! (spec p. 6).

use crate::protocol::{self, Command, Outputs, Payload, Response};
use nav_gateway::gateway::{ClockWentBack, Gateway, Storage};
use nav_gateway::gnss::config::UnknownKey;
use nav_gateway::uplink::AckTooHigh;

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
            (
                Command::Init {
                    settings,
                    config,
                    uplink,
                },
                gateway,
            ) => {
                if self.storage.is_none() {
                    return Err("already initialized".into());
                }
                let items = config.as_ref().map(|c| c.items()).unwrap_or_default();
                let config = config.as_ref().map(|c| c.settings(&items));
                // Checked before the storage is lent, so that a refused init changes nothing.
                Gateway::check_settings(&settings, config.as_ref(), uplink.as_ref())
                    .map_err(|e| e.to_string())?;
                let storage = self.storage.take().ok_or("already initialized")?;
                let new = Gateway::new(settings, config, uplink, storage);
                Ok(state(gateway.insert(new.map_err(|e| e.to_string())?)))
            }
            (_, None) => Err("not initialized".into()),
            (Command::SerialRx { bytes }, Some(gateway)) => {
                gateway.serial_rx(&bytes, &mut out);
                Ok(Payload::SerialRx {
                    tx: gateway.config().map(|_| outputs.tx_hex()),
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
                Ok(packet) => Ok(Payload::Tick {
                    uplink: gateway.uplink().map(|_| packet.map(Into::into)),
                    tx: gateway.config().map(|_| outputs.tx_hex()),
                    nav: outputs.nav,
                    events: outputs.events,
                }),
                Err(ClockWentBack) => Err("now_ms is before the previous tick".into()),
            },
            (Command::SetConfig { key, value }, Some(gateway)) => {
                match gateway.set_config(key, value, &mut out) {
                    Ok(()) => Ok(Payload::SetConfig {
                        tx: outputs.tx_hex(),
                        items: gateway
                            .config()
                            .into_iter()
                            .flat_map(|c| c.items())
                            .map(Into::into)
                            .collect(),
                    }),
                    Err(UnknownKey) => Err(format!("key {key} is not in the configuration")),
                }
            }
            (Command::UplinkAck { ack }, Some(gateway)) => match gateway.uplink_ack(ack) {
                Ok(acked) => Ok(Payload::UplinkAck { acked }),
                Err(AckTooHigh) => Err("ack is higher than every event sent".into()),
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
        config: gateway.config().map(Into::into),
        uplink: gateway.uplink().map(Into::into),
    }
}
