//! The JSON commands and responses (spec p. 3 for the format, p. 6-7 for each command). Checks every parameter, so that the gateway only
//! ever sees values in the ranges the spec allows.

use nav_gateway::compass::CompassStats;
use nav_gateway::compass::decode::Reading;
use nav_gateway::fusion::NavSolution;
use nav_gateway::gateway::{Event, EventKind, GnssState, Output, Settings};
use nav_gateway::gnss::timeline::Accepted;
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use serde_json::{Map, Value};

/// Times must be below 2^63.
const MAX_TIME_MS: u64 = (1 << 63) - 1;
const MAX_CAN_ID: u32 = 0x1FFF_FFFF;
const MAX_CAN_DATA: usize = 8;

// ---- Commands ----

#[derive(Debug)]
pub enum Command {
    Init(Settings),
    SerialRx { bytes: Vec<u8> },
    CanRx { id: u32, data: Vec<u8>, t_ms: u64 },
    Tick { now_ms: u64 },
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
        "init" => Ok(Command::Init(settings(read(parameters)?)?)),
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
    },
    SerialRx {
        fixes: Vec<FixJson>,
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
    },
    CanRx {
        sample: Option<SampleJson>,
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
    },
    Tick {
        nav: Vec<NavJson>,
        events: Vec<EventJson>,
    },
}

/// Sorts the gateway's outputs into the lists that the responses contain.
#[derive(Debug, Default)]
pub struct Outputs {
    pub fixes: Vec<FixJson>,
    pub nav: Vec<NavJson>,
    pub events: Vec<EventJson>,
}

impl Outputs {
    pub fn add(&mut self, output: Output) {
        match output {
            Output::Fix(accepted) => self.fixes.push(accepted.into()),
            Output::Nav(solution) => self.nav.push(solution.into()),
            Output::Event(event) => self.events.push(event.into()),
        }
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
}

impl From<Event> for EventJson {
    fn from(event: Event) -> Self {
        let kind = match event.kind {
            EventKind::GnssRestarted { seq, time_ms } => {
                EventKindJson::GnssRestarted { seq, time_ms }
            }
        };
        Self { id: event.id, kind }
    }
}
