//! SBG Ellipse-D over its FTDI USB-to-serial cable (sbgECom, docs/spikes/2026-11-29-sbgecom.md).
//!
//! Serial is opened with termios (raw 8N1, no flow control; no libudev). The port is `--sbg-port`, else
//! `/dev/lynx-sbg` when it exists (the udev name the helper's `serial pin sbg` makes: then nothing else is ever opened),
//! else the first FTDI/CP210x/CH340 `ttyUSB*` or `ttyACM*` (FTDI first, never one that another `/dev/lynx-*` names)
//! that shows CRC-valid sbgECom frames; the baud is probed, listening only: nothing is written to a port before
//! CRC-valid sbgECom frames were seen on it. Each frame is recorded
//! whole (sync to ETX, so the `.rpk` replays byte for byte) as one kind-4 record:
//! - `host_rx_ns`: CLOCK_REALTIME when the read that delivered it returned (frames of one read share it);
//! - `sensor_ts_ns`: the device TIME_STAMP (µs since power-up, u32) unwrapped into a 64-bit counter, ×1000;
//!   non-log frames (command ACKs) carry the last value;
//! - `sync` 1 (unsynced): the device clock is not tied to the host clock or UTC; fit device→host later.
//!
//! The driver never fails `start`: a missing SBG is a status ("not connected") and the thread keeps looking.
use crate::sensor::{send_blocking, ErrorLog, RawPacket, Sensor, SensorStatus, SyncState};
use anyhow::Result;
use crossbeam_channel::Sender;
use nix::sys::termios::{self, BaudRate, ControlFlags, FlushArg, SetArg, SpecialCharacterIndices};
use rig_proto::sbg::{self, decode, encode_frame, id, FixType, Framer, Log};
use rig_rec::{SensorMeta, KIND_SBG};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{ErrorKind, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Probe order: the rate this rig's unit is set to first, then the factory default, then the rest.
pub const BAUDS: [u32; 4] = [921_600, 115_200, 230_400, 460_800];
const PROBE: Duration = Duration::from_millis(600);
const MIN_FRAMES: usize = 3;
const USB_SERIAL: &str = "/sys/bus/usb-serial/devices";
const SYS_TTY: &str = "/sys/class/tty";
/// The stable name of the SBG's port (see `select_ports`).
pub const PINNED: &str = "lynx-sbg";
/// USB vendors whose serial adapters are probed when unpinned: FTDI, Silicon Labs CP210x, WCH CH340/CH341 (and any CDC ACM).
const PROBE_VENDORS: [&str; 3] = ["0403", "10c4", "1a86"];
const CLASS_CMD: u8 = 0x10;
const CMD_ACK: u8 = 0;
const CMD_OUTPUT_CONF: u8 = 30;
/// Outputs set on connect, RAM only (never saved): (log, divisor of the 200 Hz loop). IMU at 200 Hz for gyro
/// time-offset estimation, the EKF quaternion at 50 Hz for the orientation marker.
const OUTPUTS: [(u8, u16); 2] = [(id::IMU_SHORT, 1), (id::EKF_QUAT, 4)];
/// Below this the 200 Hz IMU does not fit the link (115200 baud is ~11.5 kB/s).
const MIN_CONFIG_BAUD: u32 = 460_800;
const ACK_WAIT: Duration = Duration::from_millis(500);
const ACK_TRIES: u32 = 3;
/// How long the stream is watched after an output change to see whether it took effect.
const VERIFY: Duration = Duration::from_millis(2500);
const CMD_API_GET: u8 = 48;
const STALE: Duration = Duration::from_secs(1);
/// Below this mean C/N0 (dB-Hz) the signals are called weak; open sky is 40–50.
const WEAK_CN0: f64 = 37.0;

fn now_ns() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64)
}

pub fn log_name(msg: u8) -> String {
    match msg {
        id::STATUS => "STATUS".into(),
        id::UTC => "UTC".into(),
        id::EKF_EULER => "EKF_EULER".into(),
        id::EKF_QUAT => "EKF_QUAT".into(),
        id::EKF_NAV => "EKF_NAV".into(),
        id::GPS1_VEL => "GPS1_VEL".into(),
        id::GPS1_POS => "GPS1_POS".into(),
        id::GPS1_HDT => "GPS1_HDT".into(),
        id::GPS1_RAW => "GPS1_RAW".into(),
        id::IMU_SHORT => "IMU_SHORT".into(),
        id::GPS1_SAT => "GPS1_SAT".into(),
        o => format!("ID_{o}"),
    }
}

pub fn fix_name(f: FixType) -> String {
    use FixType::*;
    match f {
        NoSolution => "NO_SOLUTION".into(),
        Unknown => "UNKNOWN".into(),
        Single => "SINGLE".into(),
        PsrDiff => "PSRDIFF".into(),
        Sbas => "SBAS".into(),
        Omnistar => "OMNISTAR".into(),
        RtkFloat => "RTK_FLOAT".into(),
        RtkInt => "RTK_INT".into(),
        PppFloat => "PPP_FLOAT".into(),
        PppInt => "PPP_INT".into(),
        FixedLoc => "FIXED".into(),
        Other(o) => format!("TYPE_{o}"),
    }
}

const CONSTELLATIONS: [&str; 9] = ["UNKNOWN", "GPS", "GLONASS", "GALILEO", "BEIDOU", "QZSS", "SBAS", "IRNSS", "L_BAND"];
const INTERFERENCE: [&str; 5] = ["ERROR", "UNKNOWN", "CLEAN", "MITIGATED", "CRITICAL"];
const SPOOFING: [&str; 5] = ["ERROR", "UNKNOWN", "CLEAN", "SINGLE", "MULTIPLE"];
const SOL_STATUS: [&str; 4] = ["SOL_COMPUTED", "INSUFFICIENT_OBS", "INTERNAL_ERROR", "HEIGHT_LIMIT"];
const CLOCK_STATE: [&str; 4] = ["ERROR", "FREE_RUNNING", "STEERING", "VALID"];
const UTC_STATUS: [&str; 3] = ["INVALID", "NO_LEAP_SEC", "INITIALIZED"];
/// STATUS GENERAL_STATUS bits 0..6.
const GENERAL_BITS: [&str; 7] = ["main_power", "imu_power", "gps_power", "settings", "temperature", "datalogger", "cpu"];
/// EKF legacy SOLUTION_STATUS bit 5.
const HEADING_VALID: u32 = 1 << 5;

fn name(table: &[&str], v: u8) -> String {
    table.get(v as usize).map_or_else(|| format!("CODE_{v}"), |s| s.to_string())
}

/// Logs known to start with TIME_STAMP. Not GPS1_RAW: its payload is the receiver's raw buffer (the fixture's
/// first 4 bytes read hundreds of seconds off the IMU clock).
pub fn has_time_stamp(f: &sbg::Frame) -> bool {
    use id::*;
    f.class == sbg::CLASS_LOG
        && f.payload.len() >= 4
        && [STATUS, UTC, EKF_EULER, EKF_QUAT, EKF_NAV, GPS1_VEL, GPS1_POS, GPS1_HDT, IMU_SHORT, GPS1_SAT].contains(&f.id)
}

/// Device TIME_STAMP (u32 µs, wraps every ~71.6 min) to a running 64-bit µs counter. Only later times advance it;
/// GNSS logs carry slightly older device times than the IMU, and get their own (earlier) value.
#[derive(Debug, Default)]
pub struct DevClock {
    last: Option<u32>,
    us: i64,
}

impl DevClock {
    pub fn stamp_us(&mut self, ts: u32) -> i64 {
        let Some(last) = self.last else {
            self.last = Some(ts);
            self.us = ts as i64;
            return self.us;
        };
        let d = sbg::us_delta(last, ts);
        if d > 0 {
            self.last = Some(ts);
            self.us += d;
            self.us
        } else {
            self.us + d
        }
    }

    pub fn now_us(&self) -> i64 {
        self.us
    }
}

/// The latest decoded logs plus the link counters: everything `health` and the status read.
#[derive(Debug, Default, Clone)]
pub struct SbgState {
    pub status: Option<sbg::Status>,
    pub utc: Option<sbg::Utc>,
    pub pos: Option<sbg::GnssPos>,
    pub hdt: Option<sbg::GnssHdt>,
    pub sat: Option<sbg::GnssSat>,
    pub euler: Option<sbg::EkfEuler>,
    pub quat: Option<sbg::EkfQuat>,
    pub nav: Option<sbg::EkfNav>,
    pub imu: Option<sbg::ImuShort>,
    pub connected: bool,
    pub crc_errors: u64,
    pub bad_etx: u64,
    pub resync_bytes: u64,
    /// FTDI `latency_timer`, ms (None when the adapter has none).
    pub latency_ms: Option<u32>,
    /// Why the output configuration did not apply, if it did not.
    pub config_note: Option<String>,
}

impl SbgState {
    pub fn update(&mut self, log: Log) {
        match log {
            Log::Status(v) => self.status = Some(v),
            Log::Utc(v) => self.utc = Some(v),
            Log::GnssPos(v) => self.pos = Some(v),
            Log::GnssHdt(v) => self.hdt = Some(v),
            // Empty lists interleave with full ones (fixture): an empty one does not hide a list under 5 s old.
            Log::GnssSat(v) if v.sats.is_empty() && self.sat.as_ref().is_some_and(|o| !o.sats.is_empty() && sbg::us_delta(o.time_stamp, v.time_stamp) < 5_000_000) => {}
            Log::GnssSat(v) => self.sat = Some(v),
            Log::EkfEuler(v) => self.euler = Some(v),
            Log::EkfQuat(v) => self.quat = Some(v),
            Log::EkfNav(v) => self.nav = Some(v),
            Log::ImuShort(v) => self.imu = Some(v),
            Log::GnssVel(_) => {}
        }
    }

    /// Mean C/N0 over signals the device flags valid and non-zero (a searching signal reads 0).
    pub fn cn0_mean(&self) -> Option<f64> {
        let v: Vec<f64> = self.sat.iter().flat_map(|s| &s.sats).flat_map(|s| &s.signals).filter_map(|g| g.snr).filter(|&n| n > 0).map(f64::from).collect();
        (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
    }

    /// Per constellation: satellites tracked (tracking ≥ 2) and used (5).
    pub fn constellations(&self) -> BTreeMap<String, (u32, u32)> {
        let mut m = BTreeMap::new();
        for s in self.sat.iter().flat_map(|s| &s.sats) {
            let e = m.entry(name(&CONSTELLATIONS, s.constellation)).or_insert((0, 0));
            e.0 += u32::from(s.tracking >= 2);
            e.1 += u32::from(s.tracking == 5);
        }
        m
    }

    pub fn heading_valid(&self) -> bool {
        self.hdt.as_ref().is_some_and(|h| h.status == 0) || self.euler.as_ref().is_some_and(|e| e.solution_status & HEADING_VALID != 0)
    }
}

/// Plain-English warnings from the state; empty when nothing is wrong (or nothing is known yet).
pub fn health(s: &SbgState) -> Vec<String> {
    let mut out = Vec::new();
    if !s.connected {
        out.push("SBG not connected: no sbgECom data on any USB serial port — check the USB cable and the SBG's power".into());
        return out;
    }
    if let Some(p) = &s.pos {
        let used = p.num_sv_used.unwrap_or(0);
        if !p.is_valid_fix() {
            let err = p.pos_std[0].max(p.pos_std[1]);
            // 9999 m means "unknown".
            let err = if err.is_finite() && err > 0.0 && err < 9000.0 { format!("; ~{err:.0} m error") } else { String::new() };
            out.push(format!("No GNSS fix: {used} satellites used (need ≥4 with good geometry{err}) — move antennas to open sky"));
        }
        let tracked = p.num_sv_tracked;
        if tracked == Some(0) {
            out.push("Primary antenna tracks 0 satellites — check primary antenna cable".into());
        } else if let (Some(n), Some(h)) = (tracked, &s.hdt) {
            if h.num_sv_tracked == Some(0) {
                out.push(format!("Secondary antenna tracks 0 satellites while primary tracks {n} — check secondary antenna cable"));
            }
        }
        match p.interference {
            Some(3) => out.push("GNSS interference MITIGATED: a jammer or strong RF source nearby (USB 3 cables and ports radiate in L1)".into()),
            Some(4) => out.push("GNSS interference CRITICAL: positions unreliable — find the RF source (USB 3 devices, radios)".into()),
            _ => {}
        }
        if let Some(v @ (3 | 4)) = p.spoofing {
            out.push(format!("GNSS spoofing detected ({})", name(&SPOOFING, v)));
        }
    }
    if let Some(h) = &s.hdt {
        if h.status != 0 {
            out.push(format!("Dual-antenna heading not solved ({})", name(&SOL_STATUS, h.status).to_lowercase().replace('_', " ")));
        }
    }
    if let Some(c) = s.cn0_mean().filter(|&c| c < WEAK_CN0) {
        out.push(format!("Weak signals: mean C/N0 {c:.0} dB-Hz (open sky is 40–50) — antenna obstructed, indoors, or cable loss"));
    }
    if let Some(ms) = s.latency_ms.filter(|&ms| ms > 1) {
        out.push(format!("Serial latency {ms} ms: USB delivers SBG frames up to {ms} ms late, so host timestamps jitter — Fix on the Sync screen sets 1 ms"));
    }
    if s.crc_errors + s.bad_etx > 0 {
        out.push(format!("CRC errors on the serial link ({} bad frames) — check cable/connector or USB interference", s.crc_errors + s.bad_etx));
    }
    if let Some(st) = &s.status {
        for (bit, what) in GENERAL_BITS.iter().enumerate() {
            if st.general_status & (1 << bit) == 0 && *what != "datalogger" {
                out.push(format!("Device {} not OK", what.replace("gps", "GNSS").replace("imu", "IMU").replace('_', " ")));
            }
        }
    }
    if let Some(n) = &s.config_note {
        out.push(n.clone());
    }
    out
}

/// Everything the status line carries under `"sbg"` besides the `SensorStatus` fields.
pub fn detail_json(s: &SbgState) -> Value {
    let pos = s.pos.as_ref();
    let hdt = s.hdt.as_ref();
    let baseline_valid = hdt.is_some_and(|h| h.baseline_valid);
    let utc = s.utc.as_ref().map(|u| {
        json!({"clock": name(&CLOCK_STATE, u.clock_state), "status": name(&UTC_STATUS, u.utc_status), "anchor_ok": u.is_good_anchor(),
               "time": format!("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z", u.year, u.month, u.day, u.hour, u.min, u.sec)})
    });
    json!({
        "crc_errors": s.crc_errors,
        "bad_etx": s.bad_etx,
        "resync_bytes": s.resync_bytes,
        "latency_timer_ms": s.latency_ms,
        "config_note": s.config_note,
        "gnss": {
            "fix": pos.map(|p| fix_name(p.fix_type)),
            "pos_status": pos.map(|p| name(&SOL_STATUS, p.status)),
            "sv_used": pos.and_then(|p| p.num_sv_used),
            "sv_tracked": pos.and_then(|p| p.num_sv_tracked),
            "secondary_tracked": hdt.and_then(|h| h.num_sv_tracked),
            "secondary_used": hdt.and_then(|h| h.num_sv_used),
            "pos_std_m": pos.map(|p| p.pos_std),
            "diff_age_s": pos.and_then(|p| p.diff_age_s),
            "interference": pos.and_then(|p| p.interference).map(|v| name(&INTERFERENCE, v)),
            "spoofing": pos.and_then(|p| p.spoofing).map(|v| name(&SPOOFING, v)),
            "heading_status": hdt.map(|h| name(&SOL_STATUS, h.status)),
            "heading_valid": hdt.is_some_and(|h| h.status == 0),
            "heading_deg": hdt.filter(|h| h.status == 0).map(|h| h.heading),
            "heading_acc_deg": hdt.filter(|h| h.status == 0).map(|h| h.heading_acc),
            "baseline_valid": baseline_valid,
            "baseline_m": hdt.filter(|_| baseline_valid).map(|h| h.baseline),
            "cn0_mean": s.cn0_mean(),
            "constellations": s.constellations().into_iter().map(|(k, (t, u))| (k, json!({"tracked": t, "used": u}))).collect::<serde_json::Map<_, _>>(),
        },
        "utc": utc,
        "device_status": s.status.as_ref().map(|st| GENERAL_BITS.iter().enumerate().map(|(i, n)| (n.to_string(), json!(st.general_status & (1 << i) != 0))).collect::<serde_json::Map<_, _>>()),
        "ekf": s.euler.as_ref().map(|e| json!({"roll": e.roll, "pitch": e.pitch, "yaw": e.yaw, "yaw_std": e.yaw_std, "mode": e.solution_status & 0xF,
                                               "heading_valid": e.solution_status & HEADING_VALID != 0})),
        "heading_referenced": s.heading_valid(),
        "imu": s.imu.as_ref().map(|i| json!({"accel": i.accel, "gyro": i.gyro, "temp_c": i.temp_c})),
        "health": health(s),
    })
}

// ---------------------------------------------------------------- serial and discovery

fn baud_rate(b: u32) -> Option<BaudRate> {
    Some(match b {
        115_200 => BaudRate::B115200,
        230_400 => BaudRate::B230400,
        460_800 => BaudRate::B460800,
        921_600 => BaudRate::B921600,
        _ => return None,
    })
}

/// Raw 8N1, no flow control, CLOCAL; reads return after 100 ms without data (VMIN 0, VTIME 1) so stop is noticed.
fn set_baud(f: &File, baud: u32) -> Result<()> {
    let mut t = termios::tcgetattr(f)?;
    termios::cfmakeraw(&mut t);
    t.control_flags &= !(ControlFlags::PARENB | ControlFlags::CSTOPB | ControlFlags::CSIZE | ControlFlags::CRTSCTS);
    t.control_flags |= ControlFlags::CS8 | ControlFlags::CLOCAL | ControlFlags::CREAD;
    t.input_flags &= !(termios::InputFlags::IXON | termios::InputFlags::IXOFF | termios::InputFlags::IXANY);
    t.control_chars[SpecialCharacterIndices::VMIN as usize] = 0;
    t.control_chars[SpecialCharacterIndices::VTIME as usize] = 1;
    termios::cfsetspeed(&mut t, baud_rate(baud).ok_or_else(|| anyhow::anyhow!("unsupported baud {baud}"))?)?;
    termios::tcsetattr(f, SetArg::TCSANOW, &t)?;
    termios::tcflush(f, FlushArg::TCIOFLUSH)?;
    Ok(())
}

fn open_port(path: &Path) -> Result<File> {
    let f = std::fs::OpenOptions::new().read(true).write(true).custom_flags(nix::libc::O_NOCTTY | nix::libc::O_NONBLOCK).open(path)?;
    // Blocking again: reads wait at most VTIME.
    let fl = nix::fcntl::OFlag::from_bits_truncate(nix::fcntl::fcntl(f.as_raw_fd(), nix::fcntl::F_GETFL)?);
    nix::fcntl::fcntl(f.as_raw_fd(), nix::fcntl::F_SETFL(fl & !nix::fcntl::OFlag::O_NONBLOCK))?;
    Ok(f)
}

/// Number of CRC-valid frames seen in `PROBE` at `baud`.
fn probe(f: &mut File, baud: u32) -> usize {
    if set_baud(f, baud).is_err() {
        return 0;
    }
    let (mut fr, mut buf, mut n) = (Framer::new(), [0u8; 4096], 0);
    let t = Instant::now();
    while t.elapsed() < PROBE && n < 20 {
        match f.read(&mut buf) {
            Ok(k) => n += fr.push(&buf[..k]).len(),
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(_) => break,
        }
    }
    n
}

/// The USB device above a tty (`ttyUSBn` sits one level deeper than `ttyACMn`): the nearest ancestor with an `idVendor`.
fn usb_dev(sys_tty: &Path, tty: &str) -> Option<PathBuf> {
    let p = std::fs::canonicalize(sys_tty.join(tty)).ok()?;
    p.ancestors().skip(1).take(8).find(|d| d.join("idVendor").is_file()).map(Path::to_path_buf)
}

fn sysfs(p: &Path) -> Option<String> {
    std::fs::read_to_string(p).ok().map(|s| s.trim().to_string()).filter(|s| !s.is_empty())
}

/// The device nodes to try, in order.
/// - `dev/lynx-sbg` exists: only it (pinned; no other port is looked at).
/// - else the FTDI/CP210x/CH340 `ttyUSB*` and all `ttyACM*` that have a node in `dev` and that no other `dev/lynx-*`
///   symlink points at (those belong to another sensor), FTDI first, each group in number order.
pub fn select_ports(dev: &Path, sys_tty: &Path) -> Vec<PathBuf> {
    let pinned = dev.join(PINNED);
    if pinned.exists() {
        return vec![pinned];
    }
    let taken: Vec<PathBuf> = std::fs::read_dir(dev)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.file_name().to_string_lossy().starts_with("lynx-") && e.path().is_symlink())
        .filter_map(|e| std::fs::canonicalize(e.path()).ok())
        .collect();
    let mut v: Vec<(bool, bool, u32, PathBuf)> = std::fs::read_dir(sys_tty)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let n = e.file_name().to_string_lossy().into_owned();
            let (acm, num) = match (n.strip_prefix("ttyUSB"), n.strip_prefix("ttyACM")) {
                (Some(k), _) => (false, k.parse().ok()?),
                (_, Some(k)) => (true, k.parse().ok()?),
                _ => return None,
            };
            let node = dev.join(&n);
            if taken.contains(&std::fs::canonicalize(&node).ok()?) {
                return None;
            }
            let vendor = usb_dev(sys_tty, &n).and_then(|d| sysfs(&d.join("idVendor")))?;
            if !acm && !PROBE_VENDORS.contains(&vendor.as_str()) {
                return None;
            }
            Some((vendor != "0403", acm, num, node))
        })
        .collect();
    v.sort();
    v.into_iter().map(|t| t.3).collect()
}

fn tty_name(port: &Path) -> Option<String> {
    let real = std::fs::canonicalize(port).ok()?;
    Some(real.file_name()?.to_string_lossy().into_owned())
}

pub fn latency_ms(tty: &str) -> Option<u32> {
    sysfs(&Path::new(USB_SERIAL).join(tty).join("latency_timer"))?.parse().ok()
}

/// The open port: path, baud and what sysfs says about the adapter.
struct Link {
    pinned: bool,
    file: File,
    port: String,
    tty: Option<String>,
    baud: u32,
    adapter: Value,
}

/// Finds the SBG: the given port, else the candidates in order; at each, the bauds in order (last good first).
fn connect(want: Option<&Path>, last_baud: Option<u32>) -> std::result::Result<Link, String> {
    let ports: Vec<PathBuf> = match want {
        Some(p) => vec![p.to_path_buf()],
        None => select_ports(Path::new("/dev"), Path::new(SYS_TTY)),
    };
    if ports.is_empty() {
        return Err("no USB serial port (ttyUSB*/ttyACM*) found".into());
    }
    let mut bauds: Vec<u32> = last_baud.into_iter().collect();
    bauds.extend(BAUDS.iter().filter(|b| Some(**b) != last_baud));
    let mut why = Vec::new();
    for p in &ports {
        let mut f = match open_port(p) {
            Ok(f) => f,
            Err(e) => {
                why.push(format!("{}: {e}", p.display()));
                continue;
            }
        };
        let orig = termios::tcgetattr(&f).ok();
        if let Some(&baud) = bauds.iter().find(|&&b| probe(&mut f, b) >= MIN_FRAMES) {
            let _ = termios::tcflush(&f, FlushArg::TCIFLUSH);
            let tty = tty_name(p);
            let dev = tty.as_deref().and_then(|t| usb_dev(Path::new(SYS_TTY), t));
            let attr = |k: &str| dev.as_ref().and_then(|d| sysfs(&d.join(k)));
            let adapter = json!({"vendor": attr("idVendor"), "product": attr("idProduct"), "manufacturer": attr("manufacturer"),
                                 "name": attr("product"), "serial": attr("serial")});
            let pinned = p.file_name().is_some_and(|n| n == PINNED);
            return Ok(Link { pinned, file: f, port: p.display().to_string(), tty, baud, adapter });
        }
        if let Some(t) = orig {
            let _ = termios::tcsetattr(&f, SetArg::TCSANOW, &t); // not an SBG: leave the port as found
        }
        why.push(format!("{}: no sbgECom frames at {}", p.display(), bauds.iter().map(|b| b.to_string()).collect::<Vec<_>>().join("/")));
    }
    Err(why.join("; "))
}

// ---------------------------------------------------------------- the driver

#[derive(Default)]
struct Shared {
    state: SbgState,
    port: Option<String>,
    /// The port is the stable `/dev/lynx-sbg` (pinned by serial number).
    pinned: bool,
    tty: Option<String>,
    baud: Option<u32>,
    adapter: Value,
    note: Option<String>,
    /// (log name, Hz wanted, streaming at that rate)
    config: Vec<(String, f64, bool)>,
    /// From `/api/v1/info` (serial, product, firmware), when the device answered.
    info: Option<Value>,
    counts: BTreeMap<u8, u64>,
    rates: BTreeMap<String, f64>,
    window: Option<Instant>,
}

pub struct Sbg {
    port: Option<PathBuf>,
    configure: bool,
    shared: Arc<Mutex<Shared>>,
    packets: Arc<AtomicU64>,
    last_rx_ns: Arc<AtomicU64>,
    stalled_ns: Arc<AtomicU64>,
    errors: Arc<ErrorLog>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Sbg {
    /// `port` None = auto. `configure`: set the 200 Hz IMU and 50 Hz quaternion outputs (RAM only) on connect.
    pub fn new(port: Option<PathBuf>, configure: bool) -> Self {
        Self {
            port,
            configure,
            shared: Arc::default(),
            packets: Arc::default(),
            last_rx_ns: Arc::default(),
            stalled_ns: Arc::default(),
            errors: Arc::default(),
            stop: Arc::default(),
            thread: None,
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn connected(&self) -> bool {
        let last = self.last_rx_ns.load(Relaxed);
        last != 0 && now_ns().saturating_sub(last) < STALE.as_nanos() as u64
    }
}

struct Worker {
    want: Option<PathBuf>,
    configure: bool,
    shared: Arc<Mutex<Shared>>,
    packets: Arc<AtomicU64>,
    last_rx_ns: Arc<AtomicU64>,
    stalled_ns: Arc<AtomicU64>,
    errors: Arc<ErrorLog>,
    stop: Arc<AtomicBool>,
    tx: Sender<RawPacket>,
}

impl Worker {
    fn lock(&self) -> std::sync::MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn connect(&self, last_baud: Option<u32>) -> Option<Link> {
        match connect(self.want.as_deref(), last_baud) {
            Ok(l) => {
                let mut s = self.lock();
                s.port = Some(l.port.clone());
                s.pinned = l.pinned;
                s.tty = l.tty.clone();
                s.baud = Some(l.baud);
                s.adapter = l.adapter.clone();
                s.note = None;
                Some(l)
            }
            Err(e) => {
                self.lock().note = Some(e);
                None
            }
        }
    }

    fn run(self, mut first: Option<Link>) {
        let mut last_baud = first.as_ref().map(|l| l.baud);
        while !self.stop.load(Relaxed) {
            let Some(link) = first.take().or_else(|| self.connect(last_baud)) else {
                for _ in 0..10 {
                    if self.stop.load(Relaxed) {
                        return;
                    }
                    std::thread::sleep(Duration::from_millis(100));
                }
                continue;
            };
            last_baud = Some(link.baud);
            if !self.stream(link) {
                return; // stopped, or the consumer is gone
            }
            let mut s = self.lock();
            s.state.connected = false;
            s.rates.clear();
        }
    }

    /// Reads until stop (false), the consumer is gone (false) or the port fails (true: reconnect).
    fn stream(&self, link: Link) -> bool {
        let dev = link.tty.as_ref().map(|t| Path::new("/dev").join(t));
        let mut r = Reader { link, framer: Framer::new(), clock: DevClock::default(), buf: vec![0u8; 8192], dev };
        {
            let mut s = self.lock();
            s.config.clear();
            s.state.config_note = None;
        }
        let mut setup = || -> Result<(), bool> {
            let info = self.ask(&mut r, &encode_frame(CLASS_CMD, CMD_API_GET, b"/api/v1/info\0\0"), |f| {
                let ok = f.class == CLASS_CMD && f.id == CMD_API_GET && f.payload.len() > 2 && f.payload[..2] == 200u16.to_le_bytes();
                ok.then(|| serde_json::from_slice::<Value>(f.payload[2..].strip_suffix(&[0]).unwrap_or(&f.payload[2..])).ok()).flatten()
            })?;
            self.lock().info = info.map(|i| json!({"serial": i["serialNumber"], "product": i["productCode"], "firmware": i["fmwVersion"], "gnss": i["gnss"]["hwCode"]}));
            let note = if !self.configure {
                None
            } else if r.link.baud < MIN_CONFIG_BAUD {
                Some(format!("Outputs not configured: {} baud is too slow for the 200 Hz IMU (needs ≥{MIN_CONFIG_BAUD}); the device's rates kept", r.link.baud))
            } else {
                self.configure(&mut r)?
            };
            self.lock().state.config_note = note;
            Ok(())
        };
        if let Err(reconnect) = setup() {
            return reconnect;
        }
        loop {
            if let Err(reconnect) = self.pump(&mut r) {
                return reconnect;
            }
        }
    }

    /// One read (at most VTIME): records and decodes what arrived and returns those frames.
    /// Err(true): the port failed (reconnect); Err(false): stopped or the consumer is gone.
    fn pump(&self, r: &mut Reader) -> Result<Vec<sbg::Frame>, bool> {
        if self.stop.load(Relaxed) {
            return Err(false);
        }
        let n = match r.link.file.read(&mut r.buf) {
            Ok(0) => {
                if r.dev.as_ref().is_some_and(|d| !d.exists()) {
                    self.errors.push(format!("{} unplugged", r.link.port));
                    return Err(true);
                }
                return Ok(vec![]);
            }
            Ok(n) => n,
            Err(e) if e.kind() == ErrorKind::Interrupted => return Ok(vec![]),
            Err(e) => {
                self.errors.push(format!("{} read: {e}", r.link.port));
                return Err(true);
            }
        };
        let host = now_ns();
        let frames = r.framer.push(&r.buf[..n]);
        let mut pkts = Vec::with_capacity(frames.len());
        let mut s = self.lock();
        for f in &frames {
            let ts = if has_time_stamp(f) { r.clock.stamp_us(sbg::time_stamp(&f.payload)) } else { r.clock.now_us() };
            pkts.push(RawPacket { host_rx_ns: host, sensor_ts_ns: ts.max(0) as u64 * 1000, sync: 1, kind: KIND_SBG, payload: encode_frame(f.class, f.id, &f.payload) });
            if f.class == sbg::CLASS_LOG {
                *s.counts.entry(f.id).or_default() += 1;
                if let Some(log) = decode(f.class, f.id, &f.payload) {
                    s.state.update(log);
                }
            }
        }
        s.state.connected = true;
        (s.state.crc_errors, s.state.bad_etx, s.state.resync_bytes) = (r.framer.crc_errors, r.framer.bad_etx, r.framer.resync_bytes);
        let t = *s.window.get_or_insert_with(Instant::now);
        if t.elapsed() >= Duration::from_secs(1) {
            let dt = t.elapsed().as_secs_f64();
            s.rates = std::mem::take(&mut s.counts).into_iter().map(|(k, c)| (log_name(k), (c as f64 / dt * 10.0).round() / 10.0)).collect();
            s.window = Some(Instant::now());
        }
        drop(s);
        if !pkts.is_empty() {
            self.last_rx_ns.store(host, Relaxed);
        }
        for p in pkts {
            if !send_blocking(&self.tx, p, &self.stop, &self.stalled_ns) {
                return Err(false);
            }
            self.packets.fetch_add(1, Relaxed);
        }
        Ok(frames)
    }

    /// Sends `cmd` and reads (recording everything) until `reply` matches a frame; ACK_TRIES tries of ACK_WAIT.
    fn ask<T>(&self, r: &mut Reader, cmd: &[u8], reply: impl Fn(&sbg::Frame) -> Option<T>) -> Result<Option<T>, bool> {
        for _ in 0..ACK_TRIES {
            if let Err(e) = r.link.file.write_all(cmd) {
                self.errors.push(format!("{} write: {e}", r.link.port));
                return Err(true);
            }
            let t = Instant::now();
            while t.elapsed() < ACK_WAIT {
                if let Some(v) = self.pump(r)?.iter().find_map(&reply) {
                    return Ok(Some(v));
                }
            }
        }
        Ok(None)
    }

    /// OUTPUTS in RAM, judged by the rate that actually streams afterwards, never by the ACK alone: firmware 3.x
    /// accepts and stores the setting but applies it only after a save and reboot, which this driver never does.
    /// A change that does not take effect is put back as it was. Returns the note for the status, None when all is well.
    fn configure(&self, r: &mut Reader) -> Result<Option<String>, bool> {
        let conf = |m: u8, mode: Option<u16>| {
            let mut p = vec![0u8, m, 0];
            p.extend(mode.map(u16::to_le_bytes).iter().flatten());
            encode_frame(CLASS_CMD, CMD_OUTPUT_CONF, &p)
        };
        let ack = |f: &sbg::Frame| {
            let p = &f.payload;
            (f.class == CLASS_CMD && f.id == CMD_ACK && p.len() == 4 && p[0] == CMD_OUTPUT_CONF && p[1] == CLASS_CMD).then(|| p[2] == 0 && p[3] == 0)
        };
        let mut outs = Vec::new(); // (log, previous mode, wanted mode)
        for (m, want) in OUTPUTS {
            let got = self.ask(r, &conf(m, None), |f| {
                let p = &f.payload;
                (f.class == CLASS_CMD && f.id == CMD_OUTPUT_CONF && p.len() >= 5 && p[1] == m).then(|| u16::from_le_bytes([p[3], p[4]]))
            })?;
            match got {
                None => return Ok(Some("The SBG did not answer the output-configuration query: kept the rates it streams".into())),
                Some(prev) => outs.push((m, prev, want)),
            }
        }
        let changed: Vec<_> = outs.iter().copied().filter(|&(_, prev, want)| prev != want).collect();
        // Set, then watch the rates. A stop in between still puts the RAM settings back (no ACK wait).
        let mut nacked = Vec::new();
        let mut counts: BTreeMap<u8, u32> = BTreeMap::new();
        let mut set_and_watch = || -> Result<(), bool> {
            for &(m, _, want) in &changed {
                if self.ask(r, &conf(m, Some(want)), ack)? != Some(true) {
                    nacked.push(log_name(m));
                }
            }
            let t = Instant::now();
            while nacked.is_empty() && t.elapsed() < VERIFY {
                for f in self.pump(r)? {
                    *counts.entry(f.id).or_default() += u32::from(f.class == sbg::CLASS_LOG);
                }
            }
            Ok(())
        };
        if let Err(reconnect) = set_and_watch() {
            if !reconnect {
                for &(m, prev, _) in &changed {
                    let _ = r.link.file.write_all(&conf(m, Some(prev)));
                }
                let _ = termios::tcdrain(&r.link.file);
            }
            return Err(reconnect);
        }
        let hz = |m: u8| counts.get(&m).copied().unwrap_or(0) as f64 / VERIFY.as_secs_f64();
        let applied = |m: u8, want: u16| nacked.is_empty() && hz(m) >= 0.75 * 200.0 / want as f64;
        for &(m, _, want) in &outs {
            self.lock().config.push((log_name(m), 200.0 / want as f64, applied(m, want)));
        }
        if outs.iter().all(|&(m, _, want)| applied(m, want)) {
            return Ok(None);
        }
        for &(m, prev, _) in &changed {
            self.ask(r, &conf(m, Some(prev)), ack)?; // put back as found (RAM), so a later save in sbgCenter keeps nothing of ours
        }
        Ok(Some(if !nacked.is_empty() {
            format!("Output configuration not acknowledged ({}): kept the rates the SBG streams", nacked.join(", "))
        } else if changed.is_empty() {
            format!(
                "IMU at {:.0} Hz, not 200: the 200 Hz output setting is pending in the SBG's RAM but not active (firmware applies it only \
                 after a save and reboot). A power cycle clears it; to keep 200 Hz, set IMU_SHORT 5 ms and EKF_QUAT 20 ms in sbgCenter and save",
                hz(id::IMU_SHORT)
            )
        } else {
            format!(
                "IMU at {:.0} Hz, not 200: the SBG accepted the faster outputs but its firmware applies them only after a settings save and reboot, \
                 which Lynx never does. Set IMU_SHORT 5 ms and EKF_QUAT 20 ms once in sbgCenter and save",
                hz(id::IMU_SHORT)
            )
        }))
    }
}

/// An open link and its parsing state.
struct Reader {
    link: Link,
    framer: Framer,
    clock: DevClock,
    buf: Vec<u8>,
    /// `/dev/ttyUSBn`: gone means unplugged.
    dev: Option<PathBuf>,
}

impl Sensor for Sbg {
    fn id(&self) -> &str {
        "sbg"
    }

    /// Looks for the SBG once here (so `meta` knows the port and baud), then reads on a thread that reconnects.
    /// Never fails: no SBG is a "not connected" status.
    fn start(&mut self, tx: Sender<RawPacket>) -> Result<()> {
        let w = Worker {
            want: self.port.clone(),
            configure: self.configure,
            shared: self.shared.clone(),
            packets: self.packets.clone(),
            last_rx_ns: self.last_rx_ns.clone(),
            stalled_ns: self.stalled_ns.clone(),
            errors: self.errors.clone(),
            stop: self.stop.clone(),
            tx,
        };
        let first = w.connect(None);
        self.thread = Some(std::thread::Builder::new().name("sbg".into()).spawn(move || w.run(first))?);
        Ok(())
    }

    fn stop(&mut self) {
        self.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            if t.join().is_err() {
                self.errors.push("sbg thread panicked");
            }
        }
    }

    fn status(&self) -> SensorStatus {
        let s = self.lock();
        SensorStatus {
            connected: self.connected(),
            packets: self.packets.load(Relaxed),
            malformed: s.state.crc_errors + s.state.bad_etx,
            lost: 0,
            loss_exact: false,
            sync: SyncState::Unsynced,
            last_rx_ns: self.last_rx_ns.load(Relaxed),
            rcvbuf_actual: 0,
            stalled_ns: self.stalled_ns.load(Relaxed),
            last_ptp: None,
            errors: self.errors.total(),
            recent_errors: self.errors.recent(),
            points_last_rx_ns: None,
            imu_last_rx_ns: None,
        }
    }

    fn meta(&self) -> SensorMeta {
        let s = self.lock();
        SensorMeta {
            id: "sbg".into(),
            model: "SBG Ellipse-D".into(),
            ip: s.port.clone().unwrap_or_default(),
            firmware: s.info.as_ref().and_then(|i| i["firmware"].as_str()).map(String::from),
            settings: json!({
                "port": s.port, "pinned": s.pinned, "baud": s.baud, "adapter": s.adapter,
                "latency_timer_ms": s.tty.as_deref().and_then(latency_ms),
                "device_serial": s.info.as_ref().map(|i| i["serial"].clone()),
                "device": s.info,
                "output_config": s.config.iter().map(|(n, hz, ok)| json!({"log": n, "hz": hz, "applied": ok})).collect::<Vec<_>>(),
                "config_note": s.state.config_note,
                "record": "one whole sbgECom frame (sync..ETX) per record",
                "sensor_ts": "device TIME_STAMP (us since power-up) unwrapped to 64 bit, x1000 ns; device clock, not synced",
                "sync_code": 1,
                "host_rx": "CLOCK_REALTIME at the serial read; frames of one read share it",
            }),
            streams: vec!["sbg".into()],
        }
    }

    fn detail(&self) -> Option<Value> {
        let connected = self.connected();
        let mut s = self.lock();
        s.state.connected = connected;
        s.state.latency_ms = s.tty.as_deref().and_then(latency_ms); // re-read: a Fix applies without a restart
        let mut d = detail_json(&s.state);
        let last = self.last_rx_ns.load(Relaxed);
        let o = d.as_object_mut().expect("object");
        o.insert("port".into(), json!(s.port));
        o.insert("pinned".into(), json!(s.pinned));
        o.insert("stable_path".into(), json!(s.port.as_ref().filter(|_| s.pinned)));
        o.insert("baud".into(), json!(s.baud));
        o.insert("adapter".into(), s.adapter.clone());
        o.insert("device".into(), json!(s.info));
        o.insert("note".into(), json!(s.note));
        o.insert("rates".into(), if connected { json!(s.rates) } else { json!({}) });
        o.insert("frame_age_s".into(), json!((last != 0).then(|| now_ns().saturating_sub(last) as f64 / 1e9)));
        o.insert("output_config".into(), json!(s.config.iter().map(|(n, hz, ok)| json!({"log": n, "hz": hz, "applied": ok})).collect::<Vec<_>>()));
        Some(d)
    }
}

impl Drop for Sbg {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CAP: &[u8] = include_bytes!("../../../fixtures/sbg/ellipse_d_921600_60s.bin");

    fn fixture_state() -> SbgState {
        let mut f = Framer::new();
        let mut s = SbgState { connected: true, ..Default::default() };
        for fr in f.push(CAP) {
            if let Some(l) = decode(fr.class, fr.id, &fr.payload) {
                s.update(l);
            }
        }
        s
    }

    #[test]
    fn health_of_the_indoor_fixture() {
        let mut s = fixture_state();
        let h = health(&s);
        assert!(h[0].starts_with("No GNSS fix: 5 satellites used (need ≥4 with good geometry; ~"), "{h:?}");
        assert!(h.iter().any(|w| w == "Dual-antenna heading not solved (insufficient obs)"), "{h:?}");
        assert!(h.iter().any(|w| w.starts_with("Weak signals: mean C/N0 ")), "{h:?}");
        assert!(!h.iter().any(|w| w.contains("antenna tracks 0") || w.contains("CRC") || w.contains("not OK") || w.contains("interference")), "{h:?}");
        // Link and device problems.
        s.latency_ms = Some(16);
        s.crc_errors = 2;
        s.status.as_mut().unwrap().general_status &= !(1 << 2);
        s.hdt.as_mut().unwrap().num_sv_tracked = Some(0);
        s.pos.as_mut().unwrap().interference = Some(4);
        let h = health(&s);
        for want in ["Serial latency 16 ms", "CRC errors on the serial link (2 bad frames)", "Device GNSS power not OK",
                     "Secondary antenna tracks 0 satellites while primary tracks 7", "GNSS interference CRITICAL"] {
            assert!(h.iter().any(|w| w.starts_with(want)), "{want}: {h:?}");
        }
        s.pos.as_mut().unwrap().num_sv_tracked = Some(0);
        assert!(health(&s).iter().any(|w| w.starts_with("Primary antenna tracks 0")));
        s.connected = false;
        assert_eq!(health(&s).len(), 1);
    }

    #[test]
    fn detail_of_the_fixture() {
        let d = detail_json(&fixture_state());
        let g = &d["gnss"];
        assert_eq!((g["fix"].as_str(), g["sv_used"].as_u64(), g["sv_tracked"].as_u64()), (Some("NO_SOLUTION"), Some(5), Some(7)));
        assert_eq!((g["secondary_tracked"].as_u64(), g["secondary_used"].as_u64()), (Some(12), Some(7)));
        assert_eq!((g["heading_valid"].as_bool(), g["baseline_m"].is_null()), (Some(false), true));
        assert_eq!((g["interference"].as_str(), g["spoofing"].as_str()), (Some("CLEAN"), Some("CLEAN")));
        let cn0 = g["cn0_mean"].as_f64().unwrap();
        assert!((20.0..45.0).contains(&cn0), "{cn0}");
        assert!(g["constellations"].as_object().unwrap().values().map(|v| v["tracked"].as_u64().unwrap()).sum::<u64>() >= 1);
        assert_eq!(d["device_status"]["gps_power"], true);
        assert!(d["ekf"]["roll"].is_f64() && d["imu"]["accel"].as_array().unwrap().len() == 3);
        assert_eq!(d["utc"]["clock"], "FREE_RUNNING");
    }

    #[test]
    fn dev_clock_unwraps_and_keeps_older_stamps_behind() {
        let mut c = DevClock::default();
        assert_eq!(c.stamp_us(u32::MAX - 10), (u32::MAX - 10) as i64);
        assert_eq!(c.stamp_us(5), u32::MAX as i64 + 6, "across the wrap");
        assert_eq!(c.stamp_us(u32::MAX - 100), u32::MAX as i64 - 100, "older (a GNSS log): its own earlier time");
        assert_eq!(c.now_us(), u32::MAX as i64 + 6, "and the counter does not move back");
        assert_eq!(c.stamp_us(1005), u32::MAX as i64 + 1006);
    }

    #[test]
    fn every_fixture_log_unwraps_near_the_imu_timeline() {
        // Every log with a TIME_STAMP starts with a TIME_STAMP within a second of the IMU's.
        let mut c = DevClock::default();
        let mut imu = 0;
        for fr in Framer::new().push(CAP).iter().filter(|f| has_time_stamp(f)) {
            let t = c.stamp_us(sbg::time_stamp(&fr.payload));
            if fr.id == id::IMU_SHORT {
                imu = t;
            } else if imu != 0 {
                assert!((t - imu).abs() < 1_000_000, "id {} at {t} vs imu {imu}", fr.id);
            }
        }
    }

    #[test]
    fn whole_frame_reencodes_byte_for_byte() {
        let frames = Framer::new().push(CAP);
        let bytes: Vec<u8> = frames.iter().flat_map(|f| encode_frame(f.class, f.id, &f.payload)).collect();
        assert_eq!(bytes, CAP);
    }
    /// A fake /dev and /sys/class/tty: `usb(tty, vendor)` makes the node and the sysfs entry (ttyUSB one level deeper).
    struct Fake(PathBuf);

    impl Fake {
        fn new(name: &str) -> Self {
            let root = std::env::temp_dir().join(format!("sbg-ports-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&root);
            for d in ["dev", "sys-tty", "devices"] {
                std::fs::create_dir_all(root.join(d)).unwrap();
            }
            Fake(root)
        }
        fn usb(&self, tty: &str, vendor: &str) {
            std::fs::write(self.0.join("dev").join(tty), "").unwrap();
            let usb = self.0.join("devices").join(format!("usb-{tty}"));
            let leaf = if tty.starts_with("ttyUSB") { usb.join("1-2:1.0").join(tty).join("tty").join(tty) } else { usb.join("1-2:1.0/tty").join(tty) };
            std::fs::create_dir_all(&leaf).unwrap();
            std::fs::write(usb.join("idVendor"), format!("{vendor}\n")).unwrap();
            std::os::unix::fs::symlink(&leaf, self.0.join("sys-tty").join(tty)).unwrap();
        }
        fn link(&self, name: &str, target: &str) {
            std::os::unix::fs::symlink(self.0.join("dev").join(target), self.0.join("dev").join(name)).unwrap();
        }
        fn select(&self) -> Vec<String> {
            select_ports(&self.0.join("dev"), &self.0.join("sys-tty")).iter().map(|p| p.file_name().unwrap().to_string_lossy().into_owned()).collect()
        }
    }

    impl Drop for Fake {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    #[test]
    fn pinned_name_is_the_only_port_tried() {
        let f = Fake::new("pinned");
        f.usb("ttyUSB0", "0403");
        f.usb("ttyUSB1", "0403");
        f.usb("ttyACM0", "1546");
        f.link("lynx-sbg", "ttyUSB1");
        assert_eq!(f.select(), ["lynx-sbg"]);
    }

    #[test]
    fn unpinned_probes_only_serial_chips_ftdi_first_and_skips_other_sensors() {
        let f = Fake::new("unpinned");
        f.usb("ttyUSB0", "067b"); // Prolific: not probed
        f.usb("ttyUSB1", "10c4"); // CP210x
        f.usb("ttyUSB2", "0403"); // FTDI: first
        f.usb("ttyUSB3", "0403"); // FTDI, but another sensor's
        f.usb("ttyUSB10", "1a86"); // CH340
        f.usb("ttyACM0", "1546"); // any ACM
        f.link("lynx-vectornav", "ttyUSB3");
        assert_eq!(f.select(), ["ttyUSB2", "ttyUSB1", "ttyUSB10", "ttyACM0"]);
    }

    #[test]
    fn unpinned_skips_ports_without_a_node_or_usb_parent() {
        let f = Fake::new("nonode");
        f.usb("ttyUSB0", "0403");
        std::fs::remove_file(f.0.join("dev/ttyUSB0")).unwrap(); // unplugged: sysfs entry lingers
        std::fs::create_dir_all(f.0.join("devices/ttyS0")).unwrap(); // not USB
        std::os::unix::fs::symlink(f.0.join("devices/ttyS0"), f.0.join("sys-tty/ttyUSB5")).unwrap();
        std::fs::write(f.0.join("dev/ttyUSB5"), "").unwrap();
        assert!(f.select().is_empty());
    }

    #[test]
    fn dangling_pinned_symlink_is_not_pinned() {
        let f = Fake::new("dangling");
        f.usb("ttyUSB0", "0403");
        std::os::unix::fs::symlink(f.0.join("dev/gone"), f.0.join("dev/lynx-sbg")).unwrap();
        assert_eq!(f.select(), ["ttyUSB0"]);
    }

}
