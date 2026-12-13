//! The JSON commands and responses (spec p. 3 for the format, p. 6-7, 10, and 14 for
//! each command). Checks every parameter, so that the gateway only ever sees values in the
//! ranges the spec allows.

use nav_gateway::compass::CompassStats;
use nav_gateway::compass::decode::Reading;
use nav_gateway::fusion::NavSolution;
use nav_gateway::gateway::{Event, EventKind, GnssState, Output, Settings};
use nav_gateway::gnss::config::{Config, ConfigSettings, InFlight, Item, MAX_ITEMS, Status};
use nav_gateway::gnss::timeline::Accepted;
use nav_gateway::uplink::{Packet, Uplink, UplinkSettings};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Deserializer, Serialize};
use serde_json::{Map, Value};

/// Times must be below 2^63.
const MAX_TIME_MS: u64 = (1 << 63) - 1;
const MAX_CAN_ID: u32 = 0x1FFF_FFFF;
const MAX_CAN_DATA: usize = 8;

// ---- Commands ----

#[derive(Debug)]
pub enum Command {
    Init {
        settings: Settings,
        config: Option<ConfigParameters>,
        uplink: Option<UplinkSettings>,
    },
    SerialRx {
        bytes: Vec<u8>,
    },
    CanRx {
        id: u32,
        data: Vec<u8>,
        t_ms: u64,
    },
    Tick {
        now_ms: u64,
    },
    SetConfig {
        key: u8,
        value: u16,
    },
    UplinkAck {
        ack: u64,
    },
    GetState,
}

#[derive(Deserialize)]
struct Envelope {
    command: String,
    /// May be left out for commands that have none. Any other command then fails with
    /// a missing field.
    #[serde(default)]
    parameters: Map<String, Value>,
}

#[derive(Deserialize)]
struct InitParameters {
    gnss_period_ms: u64,
    max_jitter_ms: u64,
    compass_address: u64,
    max_interp_gap_ms: u64,
    max_wait_ms: u64,
    max_pending: u64,
    history_ms: u64,
    #[serde(default, deserialize_with = "present")]
    config: Option<ConfigParameters>,
    #[serde(default, deserialize_with = "present")]
    uplink: Option<UplinkParameters>,
}

#[derive(Deserialize)]
struct UplinkParameters {
    budget_bytes: u64,
    rto_ms: u64,
}

impl UplinkParameters {
    /// Checks the limits on spec p. 13-14.
    fn settings(&self) -> Result<UplinkSettings, String> {
        Ok(UplinkSettings {
            budget_bytes: in_range("budget_bytes", self.budget_bytes, 24, 1500)?,
            rto_ms: in_range("rto_ms", self.rto_ms, 1, 600_000)?,
        })
    }
}

#[derive(Deserialize)]
struct UplinkAckParameters {
    ack: u64,
}

/// Reads an optional object that may be left out, but must not be `null`.
fn present<'de, T: Deserialize<'de>, D: Deserializer<'de>>(d: D) -> Result<Option<T>, D::Error> {
    T::deserialize(d).map(Some)
}

#[derive(Debug, Deserialize)]
pub struct ConfigParameters {
    items: Vec<ItemParameters>,
    ack_timeout_ms: u32,
    max_backoff_ms: u32,
}

/// Also the parameters of `set_config`. The types are exactly the allowed ranges.
#[derive(Debug, Deserialize)]
struct ItemParameters {
    key: u8,
    value: u16,
}

impl ConfigParameters {
    /// Checks the limits on spec p. 10.
    fn check(&self) -> Result<(), String> {
        if !(1..=MAX_ITEMS).contains(&self.items.len()) {
            return Err(format!("items must have from 1 to {MAX_ITEMS} entries"));
        }
        for (i, item) in self.items.iter().enumerate() {
            if self
                .items
                .iter()
                .skip(i + 1)
                .any(|other| other.key == item.key)
            {
                return Err(format!("key {} is in items twice", item.key));
            }
        }
        let timeout = u64::from(self.ack_timeout_ms);
        in_range::<u32>("ack_timeout_ms", timeout, 1, 60_000)?;
        in_range::<u32>(
            "max_backoff_ms",
            self.max_backoff_ms.into(),
            timeout,
            600_000,
        )?;
        Ok(())
    }

    pub fn items(&self) -> Vec<(u8, u16)> {
        self.items
            .iter()
            .map(|item| (item.key, item.value))
            .collect()
    }

    pub fn settings<'s>(&self, items: &'s [(u8, u16)]) -> ConfigSettings<'s> {
        ConfigSettings {
            items,
            ack_timeout_ms: self.ack_timeout_ms,
            max_backoff_ms: self.max_backoff_ms,
        }
    }
}

#[derive(Deserialize)]
struct SerialRxParameters {
    bytes: String,
}

#[derive(Deserialize)]
struct CanRxParameters {
    id: String,
    data: String,
    t_ms: u64,
}

#[derive(Deserialize)]
struct TickParameters {
    now_ms: u64,
}

/// Reads one line of input. The error is the message to send back.
pub fn parse(line: &[u8]) -> Result<Command, String> {
    let Envelope {
        command,
        parameters,
    } = serde_json::from_slice(line).map_err(|e| format!("invalid command: {e}"))?;

    match command.as_str() {
        "init" => {
            let mut p: InitParameters = read(parameters)?;
            let config = p.config.take();
            if let Some(config) = &config {
                config.check()?;
            }
            let uplink = p.uplink.as_ref().map(|u| u.settings()).transpose()?;
            let settings = settings(p)?;
            Ok(Command::Init {
                settings,
                config,
                uplink,
            })
        }
        "serial_rx" => {
            let p: SerialRxParameters = read(parameters)?;
            let bytes = hex_bytes("bytes", &p.bytes)?;
            Ok(Command::SerialRx { bytes })
        }
        "can_rx" => {
            let p: CanRxParameters = read(parameters)?;
            let id = can_id(&p.id)?;
            let data = hex_bytes("data", &p.data)?;
            if data.len() > MAX_CAN_DATA {
                return Err(format!("data must be at most {MAX_CAN_DATA} bytes"));
            }
            let t_ms = in_range("t_ms", p.t_ms, 0, MAX_TIME_MS)?;
            Ok(Command::CanRx { id, data, t_ms })
        }
        "tick" => {
            let p: TickParameters = read(parameters)?;
            let now_ms = in_range("now_ms", p.now_ms, 0, MAX_TIME_MS)?;
            Ok(Command::Tick { now_ms })
        }
        "set_config" => {
            let ItemParameters { key, value } = read(parameters)?;
            Ok(Command::SetConfig { key, value })
        }
        "uplink_ack" => {
            let UplinkAckParameters { ack } = read(parameters)?;
            Ok(Command::UplinkAck { ack })
        }
        "get_state" => Ok(Command::GetState),
        _ => Err("unknown command".into()),
    }
}

fn read<T: DeserializeOwned>(parameters: Map<String, Value>) -> Result<T, String> {
    serde_json::from_value(Value::Object(parameters))
        .map_err(|e| format!("invalid parameters: {e}"))
}

/// Checks the limits on spec p. 6.
fn settings(p: InitParameters) -> Result<Settings, String> {
    // Checked first, because the limits of other settings depend on them.
    let gnss_period_ms = in_range("gnss_period_ms", p.gnss_period_ms, 1, 60_000)?;
    let max_interp_gap_ms = in_range("max_interp_gap_ms", p.max_interp_gap_ms, 1, 60_000)?;

    Ok(Settings {
        gnss_period_ms,
        max_jitter_ms: in_range("max_jitter_ms", p.max_jitter_ms, 0, p.gnss_period_ms - 1)?,
        compass_address: in_range("compass_address", p.compass_address, 0, 253)?,
        max_interp_gap_ms,
        max_wait_ms: in_range("max_wait_ms", p.max_wait_ms, 0, 60_000)?,
        max_pending: in_range("max_pending", p.max_pending, 1, 1024)?,
        history_ms: in_range("history_ms", p.history_ms, p.max_interp_gap_ms, 600_000)?,
    })
}

/// Checks a value against its limits and converts it to the type the gateway uses.
fn in_range<T: TryFrom<u64>>(name: &str, value: u64, min: u64, max: u64) -> Result<T, String> {
    match T::try_from(value) {
        Ok(converted) if (min..=max).contains(&value) => Ok(converted),
        _ => Err(format!("{name} must be from {min} to {max}")),
    }
}

fn hex_bytes(name: &str, text: &str) -> Result<Vec<u8>, String> {
    hex::decode(text).map_err(|e| format!("{name} is not valid hex: {e}"))
}

fn can_id(text: &str) -> Result<u32, String> {
    // from_str_radix alone would also accept a leading '+'.
    let all_digits = text.bytes().all(|b| b.is_ascii_hexdigit());
    match u32::from_str_radix(text, 16) {
        Ok(id) if all_digits && id <= MAX_CAN_ID => Ok(id),
        _ => Err(format!("id must be hex, at most {MAX_CAN_ID:X}")),
    }
}

// ---- Responses ----

// Only one response exists at a time, so its size does not matter.
#[allow(clippy::large_enum_variant)]
#[derive(Debug, Serialize)]
#[serde(tag = "status", content = "payload", rename_all = "snake_case")]
pub enum Response {
    Ok(Payload),
    Error { message: String },
}

#[derive(Debug, Serialize)]
#[serde(untagged)]
pub enum Payload {
    State {
        gnss: GnssJson,
        compass: CompassJson,
        pending: Vec<u16>,
        #[serde(skip_serializing_if = "Option::is_none")]
        config: Option<ConfigJson>,
        #[serde(skip_serializing_if = "Option::is_none")]
        uplink: Option<UplinkJson>,
    },
    SerialRx {
        fixes: Vec<FixJson>,
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
        #[serde(skip_serializing_if = "Option::is_none")]
        tx: Option<String>,
    },
    CanRx {
        sample: Option<SampleJson>,
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
    },
    Tick {
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
        #[serde(skip_serializing_if = "Option::is_none")]
        tx: Option<String>,
        /// The outer `None` means no uplink; the inner one means no packet (`null`).
        #[serde(skip_serializing_if = "Option::is_none")]
        uplink: Option<Option<PacketJson>>,
    },
    UplinkAck {
        acked: u64,
    },
    SetConfig {
        tx: String,
        items: Vec<ItemJson>,
    },
}

/// Sorts the gateway's outputs into the lists that the responses contain.
#[derive(Debug, Default)]
pub struct Outputs {
    pub fixes: Vec<FixJson>,
    pub nav: Vec<NavJson>,
    pub events: Vec<EventJson>,
    pub tx: Vec<u8>,
}

impl Outputs {
    pub fn add(&mut self, output: Output) {
        match output {
            Output::Fix(accepted) => self.fixes.push(accepted.into()),
            Output::Nav(solution) => self.nav.push(solution.into()),
            Output::Event(event) => self.events.push(event.into()),
            Output::Tx(frame) => self.tx.extend(frame),
        }
    }

    pub fn tx_hex(&self) -> String {
        hex::encode(&self.tx)
    }
}

#[derive(Debug, Serialize)]
pub struct GnssJson {
    last_seq: Option<u16>,
    last_time_ms: Option<u64>,
    frames: u64,
    crc_errors: u64,
    length_errors: u64,
    skipped_bytes: u64,
    ignored_frames: u64,
    bad_fixes: u64,
    lost_fixes: u64,
    restarts: u64,
}

impl From<GnssState> for GnssJson {
    fn from(state: GnssState) -> Self {
        Self {
            last_seq: state.last.map(|last| last.seq),
            last_time_ms: state.last.map(|last| last.time_ms),
            frames: state.framer.frames,
            crc_errors: state.framer.crc_errors,
            length_errors: state.framer.length_errors,
            skipped_bytes: state.framer.skipped_bytes,
            ignored_frames: state.ignored_frames,
            bad_fixes: state.bad_fixes,
            lost_fixes: state.lost_fixes,
            restarts: state.restarts,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct CompassJson {
    last_t_ms: Option<u64>,
    last_heading_cdeg: Option<u16>,
    samples: u64,
    unusable: u64,
    bad_frames: u64,
}

impl From<CompassStats> for CompassJson {
    fn from(stats: CompassStats) -> Self {
        Self {
            last_t_ms: stats.last_t_ms,
            last_heading_cdeg: stats.last_heading_cdeg,
            samples: stats.samples,
            unusable: stats.unusable,
            bad_frames: stats.bad_frames,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct FixJson {
    seq: u16,
    time_ms: u64,
    corrected: bool,
}

impl From<Accepted> for FixJson {
    fn from(accepted: Accepted) -> Self {
        Self {
            seq: accepted.fix.seq,
            time_ms: accepted.fix.time_ms,
            corrected: accepted.corrected,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct NavJson {
    seq: u16,
    time_ms: u64,
    lat: i32,
    lon: i32,
    sog_cmps: Option<u16>,
    fix_type: u8,
    sats: u8,
    heading_cdeg: Option<u16>,
}

impl From<NavSolution> for NavJson {
    fn from(nav: NavSolution) -> Self {
        Self {
            seq: nav.fix.seq,
            time_ms: nav.fix.time_ms,
            lat: nav.fix.lat,
            lon: nav.fix.lon,
            sog_cmps: nav.fix.sog_cmps,
            fix_type: nav.fix.fix_type,
            sats: nav.fix.sats,
            heading_cdeg: nav.heading_cdeg,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct SampleJson {
    t_ms: u64,
    heading_cdeg: Option<u16>,
    rate_cdps: Option<i16>,
    calibrated: bool,
    interference: bool,
}

impl From<Reading> for SampleJson {
    fn from(reading: Reading) -> Self {
        Self {
            t_ms: reading.t_ms,
            heading_cdeg: reading.heading_cdeg,
            rate_cdps: reading.rate_cdps,
            calibrated: reading.calibrated,
            interference: reading.interference,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct EventJson {
    id: u64,
    #[serde(flatten)]
    kind: EventKindJson,
}

#[derive(Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum EventKindJson {
    GnssRestarted { seq: u16, time_ms: u64 },
    ConfigApplied { key: u8, value: u16 },
    ConfigRejected { key: u8, value: u16, reason: u8 },
    ConfigReapplied,
}

impl From<Event> for EventJson {
    fn from(event: Event) -> Self {
        let kind = match event.kind {
            EventKind::GnssRestarted { seq, time_ms } => {
                EventKindJson::GnssRestarted { seq, time_ms }
            }
            EventKind::ConfigApplied { key, value } => EventKindJson::ConfigApplied { key, value },
            EventKind::ConfigRejected { key, value, reason } => {
                EventKindJson::ConfigRejected { key, value, reason }
            }
            EventKind::ConfigReapplied => EventKindJson::ConfigReapplied,
        };
        Self { id: event.id, kind }
    }
}

#[derive(Debug, Serialize)]
pub struct ConfigJson {
    items: Vec<ItemJson>,
    in_flight: Option<InFlightJson>,
    ignored_replies: u64,
}

impl From<&Config> for ConfigJson {
    fn from(config: &Config) -> Self {
        Self {
            items: config.items().map(Into::into).collect(),
            in_flight: config.in_flight().map(Into::into),
            ignored_replies: config.ignored_replies(),
        }
    }
}

#[derive(Debug, Serialize)]
pub struct ItemJson {
    key: u8,
    value: u16,
    status: &'static str,
}

impl From<Item> for ItemJson {
    fn from(item: Item) -> Self {
        Self {
            key: item.key,
            value: item.value,
            status: match item.status {
                Status::Pending => "pending",
                Status::InFlight => "in_flight",
                Status::Applied => "applied",
                Status::Rejected => "rejected",
            },
        }
    }
}

#[derive(Debug, Serialize)]
struct InFlightJson {
    key: u8,
    txn: u8,
    retries: u64,
    deadline_ms: u64,
}

impl From<InFlight> for InFlightJson {
    fn from(sent: InFlight) -> Self {
        Self {
            key: sent.key,
            txn: sent.txn,
            retries: sent.retries,
            deadline_ms: sent.deadline_ms,
        }
    }
}

#[derive(Debug, Serialize)]
pub struct UplinkJson {
    acked: u64,
    unacked: usize,
    last_nav_sent: Option<NavRefJson>,
}

impl From<&Uplink<'_>> for UplinkJson {
    fn from(uplink: &Uplink) -> Self {
        Self {
            acked: uplink.acked(),
            unacked: uplink.unacked(),
            last_nav_sent: uplink.last_nav_sent().map(Into::into),
        }
    }
}

#[derive(Debug, Serialize)]
pub struct PacketJson {
    events: Vec<u64>,
    nav: Option<NavRefJson>,
    bytes: usize,
}

impl From<Packet> for PacketJson {
    fn from(packet: Packet) -> Self {
        Self {
            events: packet.events().map(|event| event.id).collect(),
            nav: packet.nav.map(Into::into),
            bytes: packet.bytes,
        }
    }
}

/// Identifies a navigation solution.
#[derive(Debug, Serialize)]
struct NavRefJson {
    seq: u16,
    time_ms: u64,
}

impl From<NavSolution> for NavRefJson {
    fn from(nav: NavSolution) -> Self {
        Self {
            seq: nav.fix.seq,
            time_ms: nav.fix.time_ms,
        }
    }
}
