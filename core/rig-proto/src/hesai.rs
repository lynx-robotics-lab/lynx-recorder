//! Hesai Pandar40P UDP packet (SDK `udp_protocol_p40.h`, packed, little-endian).
use crate::ProtoError;
use chrono::NaiveDate;

pub const HESAI_LEN: usize = 1262;
pub const HESAI_LEN_SEQ: usize = 1266;
pub const RETURN_MODE_DUAL: u8 = 0x39;

const BLOCK_LEN: usize = 124;
const TAIL: usize = 10 * BLOCK_LEN;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HesaiBlock {
    /// Azimuth in 0.01 degrees.
    pub azimuth_cdeg: u16,
    /// Distance in 4 mm units.
    pub dist_raw: [u16; 40],
    pub refl: [u8; 40],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HesaiPacket {
    pub blocks: [HesaiBlock; 10],
    pub motor_rpm: u16,
    pub return_mode: u8,
    /// UTC epoch nanoseconds (packet UTC seconds + sensor microsecond field).
    pub sensor_ts_ns: u64,
    pub seq: Option<u32>,
}

fn u16le(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

fn u32le(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

pub fn parse_hesai(buf: &[u8]) -> Result<HesaiPacket, ProtoError> {
    if buf.len() != HESAI_LEN && buf.len() != HESAI_LEN_SEQ {
        return Err(ProtoError::WrongLength(buf.len()));
    }
    let blocks = std::array::from_fn(|i| {
        let o = i * BLOCK_LEN;
        let mut dist_raw = [0u16; 40];
        let mut refl = [0u8; 40];
        for c in 0..40 {
            dist_raw[c] = u16le(buf, o + 4 + c * 3);
            refl[c] = buf[o + 6 + c * 3];
        }
        HesaiBlock { azimuth_cdeg: u16le(buf, o + 2), dist_raw, refl }
    });
    if (0..10).any(|i| u16le(buf, i * BLOCK_LEN) != 0xFFEE) {
        return Err(ProtoError::BadMagic);
    }
    let motor_rpm = u16le(buf, TAIL + 8);
    let us = u32le(buf, TAIL + 10);
    let return_mode = buf[TAIL + 14];
    let u = &buf[TAIL + 16..TAIL + 22]; // [yy, mm, dd, HH, MM, SS]
    let year = 1900 + u[0] as i32 + if u[0] < 70 { 100 } else { 0 };
    let secs = NaiveDate::from_ymd_opt(year, u[1] as u32, u[2] as u32)
        .and_then(|d| d.and_hms_opt(u[3] as u32, u[4] as u32, u[5] as u32))
        .ok_or_else(|| ProtoError::BadCsv(format!("invalid UTC field {u:?}")))?
        .and_utc()
        .timestamp();
    let sensor_ts_ns = secs as u64 * 1_000_000_000 + us as u64 * 1_000;
    let seq = (buf.len() == HESAI_LEN_SEQ).then(|| u32le(buf, HESAI_LEN));
    Ok(HesaiPacket { blocks, motor_rpm, return_mode, sensor_ts_ns, seq })
}
