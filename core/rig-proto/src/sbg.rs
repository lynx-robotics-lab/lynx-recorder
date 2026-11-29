//! sbgECom binary protocol (SBG Ellipse): streaming framer + typed log decoders.
//! Layouts: docs/spikes/2026-11-29-sbgecom.md, verified on fixtures/sbg/ellipse_d_921600_60s.bin.
//! Everything is little-endian. Trailing fields are optional by length (firmware appends fields).

pub const MAX_PAYLOAD: usize = 4086;
const SYNC1: u8 = 0xFF;
const SYNC2: u8 = 0x5A;
const ETX: u8 = 0x33;
const OVERHEAD: usize = 9;

/// Class of all output logs on the Ellipse (SBG_ECOM_CLASS_LOG_ECOM_0).
pub const CLASS_LOG: u8 = 0;
pub mod id {
    pub const STATUS: u8 = 1;
    pub const UTC: u8 = 2;
    pub const EKF_EULER: u8 = 6;
    pub const EKF_QUAT: u8 = 7;
    pub const EKF_NAV: u8 = 8;
    pub const GPS1_VEL: u8 = 13;
    pub const GPS1_POS: u8 = 14;
    pub const GPS1_HDT: u8 = 15;
    pub const GPS1_RAW: u8 = 31;
    pub const IMU_SHORT: u8 = 44;
    pub const GPS1_SAT: u8 = 50;
}

/// CRC-16/KERMIT (poly 0x8408 reflected, init 0, no xorout). Check value of "123456789" is 0x2189.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0x8408 } else { crc >> 1 };
        }
    }
    crc
}

/// Build a standard frame (for tests and command channels).
pub fn encode_frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut v = vec![SYNC1, SYNC2, id, class];
    v.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    v.extend_from_slice(payload);
    let crc = crc16(&v[2..]);
    v.extend_from_slice(&crc.to_le_bytes());
    v.push(ETX);
    v
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub class: u8,
    pub id: u8,
    pub payload: Vec<u8>,
}

/// Streaming framer: feed arbitrary byte chunks, get complete CRC-valid frames back.
#[derive(Debug, Default)]
pub struct Framer {
    buf: Vec<u8>,
    pub crc_errors: u64,
    pub bad_etx: u64,
    /// Bytes discarded while hunting for a sync (garbage, plus the lead byte of each rejected frame).
    pub resync_bytes: u64,
}

impl Framer {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn push(&mut self, data: &[u8]) -> Vec<Frame> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        let mut pos = 0;
        loop {
            let b = &self.buf[pos..];
            let Some(i) = b.windows(2).position(|w| w == [SYNC1, SYNC2]) else {
                // No sync: drop everything except a trailing 0xFF that may be half a sync.
                let keep = usize::from(b.last() == Some(&SYNC1));
                let drop = b.len() - keep;
                self.resync_bytes += drop as u64;
                pos += drop;
                break;
            };
            self.resync_bytes += i as u64;
            pos += i;
            let b = &self.buf[pos..];
            if b.len() < 6 {
                break;
            }
            let len = u16::from_le_bytes([b[4], b[5]]) as usize;
            if len > MAX_PAYLOAD {
                self.resync_bytes += 1;
                pos += 1;
                continue;
            }
            if b.len() < len + OVERHEAD {
                break;
            }
            if b[len + 8] != ETX {
                self.bad_etx += 1;
                self.resync_bytes += 1;
                pos += 1;
                continue;
            }
            if crc16(&b[2..6 + len]) != u16::from_le_bytes([b[6 + len], b[7 + len]]) {
                self.crc_errors += 1;
                self.resync_bytes += 1;
                pos += 1;
                continue;
            }
            out.push(Frame { class: b[3], id: b[2], payload: b[6..6 + len].to_vec() });
            pos += len + OVERHEAD;
        }
        self.buf.drain(..pos);
        out
    }
}

/// Device TIME_STAMP (us since power-up, u32 at offset 0 of every log). 0 if the payload is shorter than 4 bytes.
pub fn time_stamp(payload: &[u8]) -> u32 {
    payload.first_chunk::<4>().map_or(0, |b| u32::from_le_bytes(*b))
}

/// Signed microseconds from `a` to `b`, correct across the 2^32 us (~71.6 min) wrap; valid for |delta| < 35.8 min.
pub fn us_delta(a: u32, b: u32) -> i64 {
    b.wrapping_sub(a) as i32 as i64
}

// ---- field readers (absolute offsets, None if out of range) ----
struct P<'a>(&'a [u8]);
impl P<'_> {
    fn a<const N: usize>(&self, o: usize) -> Option<[u8; N]> {
        self.0.get(o..o + N)?.try_into().ok()
    }
    fn u8(&self, o: usize) -> Option<u8> {
        self.0.get(o).copied()
    }
    fn i8(&self, o: usize) -> Option<i8> {
        self.u8(o).map(|v| v as i8)
    }
    fn u16(&self, o: usize) -> Option<u16> {
        self.a(o).map(u16::from_le_bytes)
    }
    fn i16(&self, o: usize) -> Option<i16> {
        self.a(o).map(i16::from_le_bytes)
    }
    fn u32(&self, o: usize) -> Option<u32> {
        self.a(o).map(u32::from_le_bytes)
    }
    fn i32(&self, o: usize) -> Option<i32> {
        self.a(o).map(i32::from_le_bytes)
    }
    fn f32(&self, o: usize) -> Option<f32> {
        self.a(o).map(f32::from_le_bytes)
    }
    fn f64(&self, o: usize) -> Option<f64> {
        self.a(o).map(f64::from_le_bytes)
    }
    fn f3(&self, o: usize) -> Option<[f32; 3]> {
        Some([self.f32(o)?, self.f32(o + 4)?, self.f32(o + 8)?])
    }
    /// u8 where 0xFF means "not available".
    fn u8na(&self, o: usize) -> Option<u8> {
        self.u8(o).filter(|&v| v != 0xFF)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Status {
    pub time_stamp: u32,
    /// bit0 main power, 1 imu power, 2 gps power, 3 settings, 4 temperature, 5 datalogger, 6 cpu.
    pub general_status: u16,
    pub com_status_2: u16,
    pub com_status: u32,
    /// bit0 GPS1_POS, 1 GPS1_VEL, 2 GPS1_HDT, 3 GPS1_UTC received (4-7 GPS2), 8 MAG, ...
    pub aiding_status: u32,
    pub up_time_s: Option<u32>,
    pub cpu_usage: Option<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Utc {
    pub time_stamp: u32,
    pub time_status: u16,
    pub has_clock_input: bool,
    /// 0 error, 1 free running, 2 steering, 3 valid.
    pub clock_state: u8,
    pub utc_accurate: bool,
    /// 0 invalid, 1 no leap sec, 2 initialized.
    pub utc_status: u8,
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub min: u8,
    pub sec: u8,
    pub nanos: i32,
    pub gps_tow_ms: u32,
}

impl Utc {
    /// Usable as a device-time to UTC anchor (spike 3.2).
    pub fn is_good_anchor(&self) -> bool {
        self.clock_state == 3 && self.utc_accurate && self.utc_status == 2
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ImuShort {
    pub time_stamp: u32,
    pub status: u16,
    /// m/s^2, body frame.
    pub accel: [f64; 3],
    /// rad/s, body frame.
    pub gyro: [f64; 3],
    pub temp_c: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EkfEuler {
    pub time_stamp: u32,
    /// rad
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    /// 1-sigma, rad
    pub roll_std: f32,
    pub pitch_std: f32,
    pub yaw_std: f32,
    /// Legacy SOLUTION_STATUS bitfield (spike 3.4b).
    pub solution_status: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EkfQuat {
    pub time_stamp: u32,
    /// w, x, y, z
    pub q: [f32; 4],
    pub roll_std: f32,
    pub pitch_std: f32,
    pub yaw_std: f32,
    pub solution_status: u32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EkfNav {
    pub time_stamp: u32,
    /// North, East, Down m/s
    pub vel: [f32; 3],
    pub vel_std: [f32; 3],
    pub lat: f64,
    pub lon: f64,
    /// m above MSL
    pub alt: f64,
    pub undulation: f32,
    /// lat, lon, alt 1-sigma, m
    pub pos_std: [f32; 3],
    pub solution_status: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixType {
    NoSolution,
    Unknown,
    Single,
    PsrDiff,
    Sbas,
    Omnistar,
    RtkFloat,
    RtkInt,
    PppFloat,
    PppInt,
    FixedLoc,
    Other(u8),
}

impl FixType {
    pub fn from_u8(v: u8) -> Self {
        use FixType::*;
        match v {
            0 => NoSolution,
            1 => Unknown,
            2 => Single,
            3 => PsrDiff,
            4 => Sbas,
            5 => Omnistar,
            6 => RtkFloat,
            7 => RtkInt,
            8 => PppFloat,
            9 => PppInt,
            10 => FixedLoc,
            o => Other(o),
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct GnssVel {
    pub time_stamp: u32,
    /// 0 SOL_COMPUTED, 1 INSUFFICIENT_OBS, 2 INTERNAL_ERROR, 3 HEIGHT_LIMIT.
    pub status: u8,
    pub fix_type: FixType,
    pub tow_ms: u32,
    /// North, East, Down m/s
    pub vel: [f32; 3],
    pub vel_std: [f32; 3],
    /// deg, true course over ground
    pub course: f32,
    pub course_std: f32,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GnssPos {
    pub time_stamp: u32,
    /// 0 SOL_COMPUTED, 1 INSUFFICIENT_OBS, 2 INTERNAL_ERROR, 3 HEIGHT_LIMIT.
    pub status: u8,
    pub fix_type: FixType,
    pub tow_ms: u32,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
    pub undulation: f32,
    /// lat, lon, alt 1-sigma, m
    pub pos_std: [f32; 3],
    pub num_sv_used: Option<u8>,
    pub base_station_id: Option<u16>,
    /// differential age, s
    pub diff_age_s: Option<f32>,
    pub num_sv_tracked: Option<u8>,
    pub status_ext: Option<u32>,
    /// 0 error, 1 unknown, 2 clean, 3 mitigated, 4 critical.
    pub interference: Option<u8>,
    /// 0 error, 1 unknown, 2 clean, 3 single, 4 multiple.
    pub spoofing: Option<u8>,
}

impl GnssPos {
    pub fn is_valid_fix(&self) -> bool {
        self.status == 0 && self.fix_type != FixType::NoSolution
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct GnssHdt {
    pub time_stamp: u32,
    pub status: u8,
    pub baseline_valid: bool,
    pub tow_ms: u32,
    /// deg, 0..360
    pub heading: f32,
    pub heading_acc: f32,
    /// deg, master to rover
    pub pitch: f32,
    pub pitch_acc: f32,
    /// m, antenna to antenna; trust only if `baseline_valid`.
    pub baseline: f32,
    /// secondary antenna
    pub num_sv_tracked: Option<u8>,
    pub num_sv_used: Option<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SatSignal {
    pub id: u8,
    /// 0 unknown, 1 searching, 2 tracking unknown, 3 tracking not used, 4 rejected, 5 tracking used.
    pub tracking: u8,
    /// 0 unknown, 1 healthy, 2 unhealthy.
    pub health: u8,
    /// Signal-to-noise (dB / dB-Hz, unit unspecified by SBG), only if the device flags it valid.
    pub snr: Option<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Satellite {
    pub id: u8,
    pub elevation: i8,
    pub azimuth: u16,
    /// 0 unk, 1 GPS, 2 GLO, 3 GAL, 4 BDS, 5 QZSS, 6 SBAS, 7 IRNSS, 8 L-band.
    pub constellation: u8,
    pub tracking: u8,
    pub health: u8,
    pub signals: Vec<SatSignal>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GnssSat {
    pub time_stamp: u32,
    pub sats: Vec<Satellite>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Log {
    Status(Status),
    Utc(Utc),
    ImuShort(ImuShort),
    EkfEuler(EkfEuler),
    EkfQuat(EkfQuat),
    EkfNav(EkfNav),
    GnssVel(GnssVel),
    GnssPos(GnssPos),
    GnssHdt(GnssHdt),
    GnssSat(GnssSat),
}

/// Decode a log frame. `None` for unknown class/id or a payload shorter than the mandatory part.
pub fn decode(class: u8, msg_id: u8, payload: &[u8]) -> Option<Log> {
    if class != CLASS_LOG {
        return None;
    }
    let p = P(payload);
    Some(match msg_id {
        id::STATUS => Log::Status(Status {
            time_stamp: p.u32(0)?,
            general_status: p.u16(4)?,
            com_status_2: p.u16(6)?,
            com_status: p.u32(8)?,
            aiding_status: p.u32(12)?,
            up_time_s: p.u32(22),
            cpu_usage: p.u8na(26),
        }),
        id::UTC => {
            let ts = p.u16(4)?;
            Log::Utc(Utc {
                time_stamp: p.u32(0)?,
                time_status: ts,
                has_clock_input: ts & 1 != 0,
                clock_state: ((ts >> 1) & 0xF) as u8,
                utc_accurate: ts & (1 << 5) != 0,
                utc_status: ((ts >> 6) & 0xF) as u8,
                year: p.u16(6)?,
                month: p.u8(8)?,
                day: p.u8(9)?,
                hour: p.u8(10)?,
                min: p.u8(11)?,
                sec: p.u8(12)?,
                nanos: p.i32(13)?,
                gps_tow_ms: p.u32(17)?,
            })
        }
        id::IMU_SHORT => {
            let status = p.u16(4)?;
            // Gyro scale depends on the high-range flag (status bit 10).
            let gdiv = if status & (1 << 10) != 0 { 12_304_174.0 } else { 67_108_864.0 };
            let a = |o| p.i32(o).map(|v| v as f64 / 1_048_576.0);
            let g = |o| p.i32(o).map(|v| v as f64 / gdiv);
            Log::ImuShort(ImuShort {
                time_stamp: p.u32(0)?,
                status,
                accel: [a(6)?, a(10)?, a(14)?],
                gyro: [g(18)?, g(22)?, g(26)?],
                temp_c: p.i16(30)? as f32 / 256.0,
            })
        }
        id::EKF_EULER => Log::EkfEuler(EkfEuler {
            time_stamp: p.u32(0)?,
            roll: p.f32(4)?,
            pitch: p.f32(8)?,
            yaw: p.f32(12)?,
            roll_std: p.f32(16)?,
            pitch_std: p.f32(20)?,
            yaw_std: p.f32(24)?,
            solution_status: p.u32(28)?,
        }),
        id::EKF_QUAT => Log::EkfQuat(EkfQuat {
            time_stamp: p.u32(0)?,
            q: [p.f32(4)?, p.f32(8)?, p.f32(12)?, p.f32(16)?],
            roll_std: p.f32(20)?,
            pitch_std: p.f32(24)?,
            yaw_std: p.f32(28)?,
            solution_status: p.u32(32)?,
        }),
        id::EKF_NAV => Log::EkfNav(EkfNav {
            time_stamp: p.u32(0)?,
            vel: p.f3(4)?,
            vel_std: p.f3(16)?,
            lat: p.f64(28)?,
            lon: p.f64(36)?,
            alt: p.f64(44)?,
            undulation: p.f32(52)?,
            pos_std: p.f3(56)?,
            solution_status: p.u32(68)?,
        }),
        id::GPS1_VEL => {
            let st = p.u32(4)?;
            Log::GnssVel(GnssVel {
                time_stamp: p.u32(0)?,
                status: (st & 0x3F) as u8,
                fix_type: FixType::from_u8(((st >> 6) & 0x3F) as u8),
                tow_ms: p.u32(8)?,
                vel: p.f3(12)?,
                vel_std: p.f3(24)?,
                course: p.f32(36)?,
                course_std: p.f32(40)?,
            })
        }
        id::GPS1_POS => {
            let st = p.u32(4)?;
            let ext = p.u32(58);
            Log::GnssPos(GnssPos {
                time_stamp: p.u32(0)?,
                status: (st & 0x3F) as u8,
                fix_type: FixType::from_u8(((st >> 6) & 0x3F) as u8),
                tow_ms: p.u32(8)?,
                lat: p.f64(12)?,
                lon: p.f64(20)?,
                alt: p.f64(28)?,
                undulation: p.f32(36)?,
                pos_std: p.f3(40)?,
                num_sv_used: p.u8na(52),
                base_station_id: p.u16(53).filter(|&v| v != 0xFFFF),
                diff_age_s: p.u16(55).filter(|&v| v != 0xFFFF).map(|v| v as f32 * 0.01),
                num_sv_tracked: p.u8na(57),
                status_ext: ext,
                interference: ext.map(|e| (e & 0xF) as u8),
                spoofing: ext.map(|e| ((e >> 4) & 0xF) as u8),
            })
        }
        id::GPS1_HDT => {
            let st = p.u16(4)?;
            Log::GnssHdt(GnssHdt {
                time_stamp: p.u32(0)?,
                status: (st & 0x3F) as u8,
                baseline_valid: st & (1 << 6) != 0,
                tow_ms: p.u32(6)?,
                heading: p.f32(10)?,
                heading_acc: p.f32(14)?,
                pitch: p.f32(18)?,
                pitch_acc: p.f32(22)?,
                baseline: p.f32(26)?,
                num_sv_tracked: p.u8na(30),
                num_sv_used: p.u8na(31),
            })
        }
        id::GPS1_SAT => {
            let n = p.u8(8)? as usize;
            let mut o = 9;
            let mut sats = Vec::with_capacity(n);
            for _ in 0..n {
                let flags = p.u16(o + 4)?;
                let nsig = p.u8(o + 6)? as usize;
                let mut sat = Satellite {
                    id: p.u8(o)?,
                    elevation: p.i8(o + 1)?,
                    azimuth: p.u16(o + 2)?,
                    constellation: ((flags >> 7) & 0xF) as u8,
                    tracking: (flags & 7) as u8,
                    health: ((flags >> 3) & 3) as u8,
                    signals: Vec::with_capacity(nsig),
                };
                o += 7;
                for _ in 0..nsig {
                    let f = p.u8(o + 1)?;
                    sat.signals.push(SatSignal {
                        id: p.u8(o)?,
                        tracking: f & 7,
                        health: (f >> 3) & 3,
                        snr: (f & (1 << 5) != 0).then(|| p.u8(o + 2)).flatten(),
                    });
                    o += 3;
                }
                sats.push(sat);
            }
            Log::GnssSat(GnssSat { time_stamp: p.u32(0)?, sats })
        }
        _ => return None,
    })
}
