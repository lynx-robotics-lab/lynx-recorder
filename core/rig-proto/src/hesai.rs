//! Hesai Pandar40P UDP packet (SDK `udp_protocol_p40.h`, packed, little-endian).
use crate::ProtoError;
use crate::Point;
use chrono::NaiveDate;

pub const HESAI_LEN: usize = 1262;
pub const HESAI_LEN_SEQ: usize = 1266;
pub const RETURN_MODE_DUAL: u8 = 0x39;

/// Wire bytes at the start of every block (SDK `udp_p40_parser.h` checks `buffer[0]==0xFF && buffer[1]==0xEE`).
const BLOCK_MAGIC: [u8; 2] = [0xFF, 0xEE];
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
    if (0..10).any(|i| buf[i * BLOCK_LEN..i * BLOCK_LEN + 2] != BLOCK_MAGIC) {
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

/// Per-channel angle correction (SDK `Pandar40P_Angle Correction File.csv`).
#[derive(Debug, Clone, PartialEq)]
pub struct HesaiCorrection {
    pub elevation_deg: [f32; 40],
    pub azimuth_deg: [f32; 40],
}

impl HesaiCorrection {
    /// Header `Channel,Elevation,Azimuth` (SDK file) or `Laser id,Elevation,Azimuth` (lidar PTC
    /// response), trimmed and case-insensitive, then exactly 40 rows, channels 1..=40.
    pub fn from_csv(s: &str) -> Result<Self, ProtoError> {
        let bad = |m: String| ProtoError::BadCsv(m);
        let mut lines = s.lines().map(str::trim).filter(|l| !l.is_empty());
        let header = lines.next().map(|h| h.split(',').map(|f| f.trim().to_ascii_lowercase()).collect::<Vec<_>>());
        let ok = |first: &str| header.as_deref() == Some(&[first.into(), "elevation".into(), "azimuth".into()][..]);
        if !ok("channel") && !ok("laser id") {
            return Err(bad("missing header".into()));
        }
        let mut c = HesaiCorrection { elevation_deg: [0.0; 40], azimuth_deg: [0.0; 40] };
        let mut seen = 0u64;
        for line in lines {
            let f: Vec<&str> = line.split(',').map(str::trim).collect();
            let [ch, el, az] = f[..] else { return Err(bad(format!("bad row {line:?}"))) };
            let ch: usize = ch.parse().map_err(|_| bad(format!("bad channel in {line:?}")))?;
            if !(1..=40).contains(&ch) {
                return Err(bad(format!("channel {ch} out of range")));
            }
            let num = |v: &str| v.parse::<f32>().ok().filter(|x| x.is_finite()).ok_or_else(|| bad(format!("bad number in {line:?}")));
            if seen & (1 << ch) != 0 {
                return Err(bad(format!("duplicate channel {ch}")));
            }
            seen |= 1 << ch;
            c.elevation_deg[ch - 1] = num(el)?;
            c.azimuth_deg[ch - 1] = num(az)?;
        }
        if seen.count_ones() != 40 {
            return Err(bad(format!("expected 40 rows, got {}", seen.count_ones())));
        }
        Ok(c)
    }
}

/// Decode a packet into points (SDK `ComputeXYZI`, firetime correction off).
/// Appends to `out`; zero-distance returns are skipped.
pub fn decode_hesai(p: &HesaiPacket, c: &HesaiCorrection, out: &mut Vec<Point>) {
    let k = if p.return_mode == RETURN_MODE_DUAL { 2 } else { 1 };
    for (b, block) in p.blocks.iter().enumerate() {
        let offset_ns = -28580 - 55560 * ((9 - b as i64) / k);
        let t_ns = (p.sensor_ts_ns as i64 + offset_ns).max(0) as u64;
        for ch in 0..40 {
            if block.dist_raw[ch] == 0 {
                continue;
            }
            let d = block.dist_raw[ch] as f64 * 0.004;
            let az = (block.azimuth_cdeg as f64 / 100.0 + c.azimuth_deg[ch] as f64).to_radians();
            let el = (c.elevation_deg[ch] as f64).to_radians();
            out.push(Point {
                x: (d * el.cos() * az.sin()) as f32,
                y: (d * el.cos() * az.cos()) as f32,
                z: (d * el.sin()) as f32,
                intensity: block.refl[ch] as f32,
                t_ns,
                ring: ch as u16,
                tag: 0,
                source: 0,
            });
        }
    }
}
