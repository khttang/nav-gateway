//! Decodes the compass's J1939 identifier and its 8 data bytes, which are little-endian
//! (spec p. 4-5).

const COMPASS_PGN: u32 = 0xFF10;
const MAX_HEADING: u16 = 35_999;
const RATE_NOT_AVAILABLE: i16 = 0x7FFF;
const CALIBRATED: u8 = 1 << 0;
const INTERFERENCE: u8 = 1 << 1;

/// One decoded compass frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reading {
    pub t_ms: u64,
    /// 0.01 degrees. `None` means the frame is unusable: the heading is not available,
    /// the compass reports an error (spec p. 5), or it reports magnetic interference (our
    /// choice, left open on spec p. 6).
    pub heading_cdeg: Option<u16>,
    /// 0.01 degrees per second, if available.
    pub rate_cdps: Option<i16>,
    pub calibrated: bool,
    pub interference: bool,
}

impl Reading {
    pub fn decode(data: &[u8; 8], t_ms: u64) -> Self {
        let &[heading_lo, heading_hi, rate_lo, rate_hi, status, ..] = data;
        let heading = u16::from_le_bytes([heading_lo, heading_hi]);
        let rate = i16::from_le_bytes([rate_lo, rate_hi]);
        let interference = status & INTERFERENCE != 0;

        Self {
            t_ms,
            heading_cdeg: (heading <= MAX_HEADING && !interference).then_some(heading),
            rate_cdps: (rate != RATE_NOT_AVAILABLE).then_some(rate),
            calibrated: status & CALIBRATED != 0,
            interference,
        }
    }
}

/// Whether a 29-bit identifier is the compass message from the given source address
/// (spec p. 5).
pub fn is_compass(id: u32, address: u8) -> bool {
    let source = id & 0xFF;
    pgn(id) == COMPASS_PGN && source == u32::from(address)
}

/// The PGN of a 29-bit J1939 identifier (spec p. 5; the bit layout starts on p. 4).
fn pgn(id: u32) -> u32 {
    let page_and_format = (id >> 8) & 0x3_FF00; // EDP, DP, and PF, already in place
    let pf = (id >> 16) & 0xFF;
    let ps = (id >> 8) & 0xFF;
    if pf < 240 {
        page_and_format // PS is a destination address, not part of the PGN
    } else {
        page_and_format | ps
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pgn_includes_ps_only_for_broadcasts() {
        assert_eq!(pgn(0x0CFF_102A), 0xFF10);
        assert_eq!(pgn(0x0CF0_102A), 0xF010); // PF 240: the first broadcast
        assert_eq!(pgn(0x0CEF_102A), 0xEF00); // PF 239: PS is a destination
        assert_eq!(pgn(0x0FFF_102A), 0x3_FF10); // EDP and DP set
    }

    #[test]
    fn compass_is_matched_by_pgn_and_source_but_not_priority() {
        assert!(is_compass(0x0CFF_102A, 42));
        assert!(is_compass(0x18FF_102A, 42)); // another priority
        assert!(!is_compass(0x0CFF_102B, 42)); // another source
        assert!(!is_compass(0x0CFF_112A, 42)); // another PGN
        assert!(!is_compass(0x0DFF_102A, 42)); // another data page
    }

    /// The first compass frame of the base example (spec p. 8).
    #[test]
    fn spec_example() {
        let data = [0x3c, 0x8c, 0x90, 0x01, 0xfd, 0xff, 0xff, 0xff];
        assert_eq!(
            Reading::decode(&data, 1000),
            Reading {
                t_ms: 1000,
                heading_cdeg: Some(35900),
                rate_cdps: Some(400),
                calibrated: true,
                interference: false,
            }
        );
    }

    #[test]
    fn heading_limits() {
        let heading = |raw: u16| {
            let [lo, hi] = raw.to_le_bytes();
            Reading::decode(&[lo, hi, 0, 0, 1, 0, 0, 0], 0).heading_cdeg
        };
        assert_eq!(heading(35_999), Some(35_999));
        assert_eq!(heading(36_000), None); // error
        assert_eq!(heading(0xFFFF), None); // not available
    }

    #[test]
    fn rate_is_signed_and_can_be_unavailable() {
        let rate = |lo, hi| Reading::decode(&[0, 0, lo, hi, 1, 0, 0, 0], 0).rate_cdps;
        assert_eq!(rate(0x70, 0xFE), Some(-400));
        assert_eq!(rate(0xFF, 0x7F), None);
    }

    #[test]
    fn interference_makes_the_heading_unusable() {
        let reading = Reading::decode(&[0x64, 0, 0, 0, 0b11, 0, 0, 0], 0);
        assert!(reading.interference);
        assert_eq!(reading.heading_cdeg, None);
    }

    #[test]
    fn uncalibrated_heading_is_still_usable() {
        let reading = Reading::decode(&[0x64, 0, 0, 0, 0, 0, 0, 0], 0);
        assert!(!reading.calibrated);
        assert_eq!(reading.heading_cdeg, Some(100));
    }
}
