use crate::{Point, ProtoError};

pub const LIVOX_DT_IMU: u8 = 0;
pub const LIVOX_DT_CART_HIGH: u8 = 1;
pub const LIVOX_DT_CART_LOW: u8 = 2;

const HEADER_LEN: usize = 36;
const IMU_LEN: usize = 24;

/// Parsed Livox Mid-360 UDP packet; `data` borrows the bytes after the 36-byte header.
#[derive(Debug, Clone, Copy)]
pub struct LivoxPacket<'a> {
    pub version: u8,
    pub dot_num: u16,
    pub udp_cnt: u16,
    pub frame_cnt: u8,
    pub data_type: u8,
    pub time_type: u8,
    pub time_interval_100ns: u16,
    pub sensor_ts_ns: u64,
    pub data: &'a [u8],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub t_ns: u64,
    pub gyro: [f32; 3],
    pub acc: [f32; 3],
}

/// Max |sensor - host| clock disagreement for a Livox packet to count as PTP-synced. The PC is the
/// PTP grandmaster, so host CLOCK_REALTIME is master time; 10 ms covers network and stack latency
/// (a truly synced Mid-360 reads about -1.2 ms, one in PTP holdover with a drifting clock -43 ms).
pub const LIVOX_SYNC_TOLERANCE_NS: u64 = 10_000_000;

/// Record sync code (0 unknown, 1 unsynced, 2 PTP) for a Livox packet: 2 only if `time_type == 1`
/// (the lidar claims PTP) AND its timestamp agrees with the host receive time within
/// [`LIVOX_SYNC_TOLERANCE_NS`]. A zero sensor timestamp is never synced.
pub fn livox_sync_code(time_type: u8, sensor_ts_ns: u64, host_rx_ns: u64) -> u8 {
    if time_type == 1 && sensor_ts_ns != 0 && sensor_ts_ns.abs_diff(host_rx_ns) <= LIVOX_SYNC_TOLERANCE_NS {
        2
    } else {
        1
    }
}

/// Bytes per point for a point data type, `None` for IMU/unknown.
fn stride(data_type: u8) -> Option<usize> {
    match data_type {
        LIVOX_DT_CART_HIGH => Some(14),
        LIVOX_DT_CART_LOW => Some(8),
        _ => None,
    }
}

fn u16_at(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

fn f32_at(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}

/// crc32 is not verified (control-path only).
pub fn parse_livox(buf: &[u8]) -> Result<LivoxPacket<'_>, ProtoError> {
    if buf.len() < HEADER_LEN {
        return Err(ProtoError::Truncated);
    }
    let p = LivoxPacket {
        version: buf[0],
        time_interval_100ns: u16_at(buf, 3),
        dot_num: u16_at(buf, 5),
        udp_cnt: u16_at(buf, 7),
        frame_cnt: buf[9],
        data_type: buf[10],
        time_type: buf[11],
        sensor_ts_ns: u64::from_le_bytes(buf[28..36].try_into().unwrap()),
        data: &buf[HEADER_LEN..],
    };
    if let Some(s) = stride(p.data_type) {
        // usize is >= 32 bits and dot_num <= u16::MAX, so this cannot overflow
        if p.data.len() < s * p.dot_num as usize {
            return Err(ProtoError::Truncated);
        }
    }
    Ok(p)
}

/// Appends decoded points (metres) to `out`; skips all-zero points. IMU/unknown types append nothing.
pub fn decode_livox_points(p: &LivoxPacket, out: &mut Vec<Point>) {
    let Some(s) = stride(p.data_type) else { return };
    if p.dot_num == 0 {
        return;
    }
    let dt = p.time_interval_100ns as u64 * 100 / p.dot_num as u64;
    for (i, d) in p.data.chunks_exact(s).take(p.dot_num as usize).enumerate() {
        let (xyz, scale) = if s == 14 {
            let c = |o: usize| i32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]);
            ([c(0), c(4), c(8)], 1e-3)
        } else {
            let c = |o: usize| i16::from_le_bytes([d[o], d[o + 1]]) as i32;
            ([c(0), c(2), c(4)], 1e-2)
        };
        if xyz == [0, 0, 0] {
            continue;
        }
        out.push(Point {
            x: xyz[0] as f32 * scale,
            y: xyz[1] as f32 * scale,
            z: xyz[2] as f32 * scale,
            intensity: d[s - 2] as f32,
            t_ns: p.sensor_ts_ns + i as u64 * dt,
            ring: 0,
            tag: d[s - 1],
            source: 1,
        });
    }
}

pub fn decode_livox_imu(p: &LivoxPacket) -> Option<ImuSample> {
    if p.data_type != LIVOX_DT_IMU || p.data.len() < IMU_LEN {
        return None;
    }
    let d = p.data;
    Some(ImuSample {
        t_ns: p.sensor_ts_ns,
        gyro: [f32_at(d, 0), f32_at(d, 4), f32_at(d, 8)],
        acc: [f32_at(d, 12), f32_at(d, 16), f32_at(d, 20)],
    })
}
