//! Decodes the 22-byte payload of a FIX message (spec p. 4). All integers are little-endian.

pub const MSG_ID: u8 = 0x01;

// Field ranges (spec p. 4).
const MAX_LAT: u32 = 900_000_000;
const MAX_LON: u32 = 1_800_000_000;
const MAX_FIX_TYPE: u8 = 4;
const SOG_NOT_AVAILABLE: u16 = 0xFFFF;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Fix {
    pub seq: u16,
    pub time_ms: u64,
    /// 1e-7 degrees.
    pub lat: i32,
    /// 1e-7 degrees.
    pub lon: i32,
    /// Speed over ground in cm/s, if available.
    pub sog_cmps: Option<u16>,
    pub fix_type: u8,
    pub sats: u8,
}

impl Fix {
    /// Returns `None` for a bad fix: the wrong size, or a field out of range (spec p. 4).
    pub fn decode(payload: &[u8]) -> Option<Self> {
        let (seq, rest) = payload.split_first_chunk()?;
        let (time_ms, rest) = rest.split_first_chunk()?;
        let (lat, rest) = rest.split_first_chunk()?;
        let (lon, rest) = rest.split_first_chunk()?;
        let (sog, rest) = rest.split_first_chunk()?;
        // Exactly 2 bytes must be left, so a payload that is not 22 bytes is rejected.
        let &[fix_type, sats] = rest else {
            return None;
        };

        let sog = u16::from_le_bytes(*sog);
        let fix = Self {
            seq: u16::from_le_bytes(*seq),
            time_ms: u64::from_le_bytes(*time_ms),
            lat: i32::from_le_bytes(*lat),
            lon: i32::from_le_bytes(*lon),
            sog_cmps: (sog != SOG_NOT_AVAILABLE).then_some(sog),
            fix_type,
            sats,
        };

        // `abs` would overflow on i32::MIN, which a bad payload can contain.
        let in_range = fix.time_ms < 1 << 63
            && fix.lat.unsigned_abs() <= MAX_LAT
            && fix.lon.unsigned_abs() <= MAX_LON
            && fix.fix_type <= MAX_FIX_TYPE;
        in_range.then_some(fix)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fix 1 from the spec's base example (spec p. 8).
    const FIX_1: [u8; 22] = [
        0x01, 0x00, // seq
        0xed, 0x03, 0, 0, 0, 0, 0, 0, // time_ms
        0x87, 0x79, 0xf4, 0x11, // lat
        0xcf, 0x2d, 0xba, 0xc5, // lon
        0x00, 0x02, // sog
        0x04, 0x0e, // fix_type, sats
    ];

    /// Fix 1 with some bytes replaced.
    fn decode_with(offset: usize, bytes: &[u8]) -> Option<Fix> {
        let mut payload = FIX_1;
        payload[offset..offset + bytes.len()].copy_from_slice(bytes);
        Fix::decode(&payload)
    }

    #[test]
    fn spec_example() {
        assert_eq!(
            Fix::decode(&FIX_1),
            Some(Fix {
                seq: 1,
                time_ms: 1005,
                lat: 301_234_567,
                lon: -977_654_321,
                sog_cmps: Some(512),
                fix_type: 4,
                sats: 14,
            })
        );
    }

    #[test]
    fn payload_must_be_exactly_22_bytes() {
        let mut long = [0; 23];
        long[..22].copy_from_slice(&FIX_1);
        assert_eq!(Fix::decode(&long), None);
        for len in 0..22 {
            assert_eq!(Fix::decode(&FIX_1[..len]), None);
        }
    }

    #[test]
    fn time_limit() {
        assert!(decode_with(2, &((1u64 << 63) - 1).to_le_bytes()).is_some());
        assert!(decode_with(2, &(1u64 << 63).to_le_bytes()).is_none());
    }

    #[test]
    fn position_limits() {
        for (offset, limit) in [(10, 900_000_000i32), (14, 1_800_000_000)] {
            assert!(decode_with(offset, &limit.to_le_bytes()).is_some());
            assert!(decode_with(offset, &(-limit).to_le_bytes()).is_some());
            assert!(decode_with(offset, &(limit + 1).to_le_bytes()).is_none());
            assert!(decode_with(offset, &(-limit - 1).to_le_bytes()).is_none());
            assert!(decode_with(offset, &i32::MIN.to_le_bytes()).is_none());
        }
    }

    #[test]
    fn fix_type_limit() {
        assert!(decode_with(20, &[0]).is_some());
        assert!(decode_with(20, &[5]).is_none());
    }

    #[test]
    fn speed_can_be_unavailable() {
        assert_eq!(decode_with(18, &[0xFF, 0xFF]).unwrap().sog_cmps, None);
        assert_eq!(
            decode_with(18, &[0xFE, 0xFF]).unwrap().sog_cmps,
            Some(65534)
        );
    }
}
