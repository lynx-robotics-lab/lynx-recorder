mod cgi;
mod ptc;

pub use cgi::HesaiCgi;
pub use ptc::{get_correction, get_correction_csv, PtcClient};

use crate::sensor::{send_blocking, ErrorLog, RawPacket, Sensor, SensorStatus, SyncState};
use crate::udp::{bind_udp, recv_stamped};
use anyhow::{bail, Result};
use crossbeam_channel::Sender;
use rig_proto::{parse_hesai, HesaiCorrection};
use rig_rec::{stream_by_kind, SensorMeta, KIND_HESAI};
use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::ErrorKind;
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

const RCVBUF: usize = 16 << 20;
const WINDOW: usize = 256;
const MIN_INTERVALS: usize = 8;
/// Sensor-time gaps beyond this are clock steps (e.g. free-run to PTP), not packet loss.
const MAX_GAP_NS: u64 = 1_000_000_000;
/// A seq this far or less behind the high-water mark is reordering; further back is a counter restart.
const REORDER_WINDOW: u32 = 64;
/// Max |offset| for the Hesai to count as PTP-locked. `ptp4l -S` (software timestamping) measured
/// live: median 1.9 µs, p99 47 µs, max 130 µs, so a tighter bound flaps; 1 ms still excludes a real loss of sync.
pub const HESAI_PTP_TOLERANCE_NS: i64 = 1_000_000;
const LOCK_HOLD_NS: u64 = 5_000_000_000;

/// Packet-loss accounting; pure so it can be tested without sockets.
#[derive(Default)]
pub struct LossCounter {
    pub lost: u64,
    /// True when counting from sequence numbers, false when estimated from timestamp gaps.
    pub exact: bool,
    last_seq: Option<u32>,
    last_ts: Option<u64>,
    intervals: VecDeque<u64>,
}

impl LossCounter {
    /// Exact loss from a 16-bit wrapping counter (Livox `udp_cnt`); same forward-step and reorder rules.
    pub fn observe_u16(&mut self, seq: u16) {
        self.exact = true;
        self.observe_seq(seq as u32, 0xFFFF);
    }

    /// `mask` is the counter's width (all ones); differences are taken modulo it.
    fn observe_seq(&mut self, s: u32, mask: u32) {
        let Some(last) = self.last_seq else {
            self.last_seq = Some(s);
            return;
        };
        let fwd = s.wrapping_sub(last) & mask;
        let back = last.wrapping_sub(s) & mask;
        if (1..=mask / 2).contains(&fwd) {
            self.lost += fwd as u64 - 1;
            self.last_seq = Some(s);
        } else if back > REORDER_WINDOW {
            // Far behind: the counter restarted (lidar reboot). Re-anchor without counting loss.
            self.last_seq = Some(s);
        } // else duplicate or reordered packet: ignore, keep the high-water mark.
    }

    pub fn observe(&mut self, seq: Option<u32>, sensor_ts_ns: u64) {
        self.exact = seq.is_some();
        if let Some(s) = seq {
            self.observe_seq(s, u32::MAX);
            return;
        }
        let Some(prev) = self.last_ts.replace(sensor_ts_ns) else { return };
        let gap = match sensor_ts_ns.checked_sub(prev) {
            Some(g) if g > 0 && g <= MAX_GAP_NS => g,
            _ => return,
        };
        if self.intervals.len() >= MIN_INTERVALS {
            // ponytail: sorts 256 u64 per packet (~µs); use a running/periodic median if it ever shows in a profile.
            let mut v: Vec<u64> = self.intervals.iter().copied().collect();
            v.sort_unstable();
            let med = v[v.len() / 2] as f64;
            if gap as f64 > 1.5 * med {
                self.lost += ((gap as f64 / med).round() as u64).saturating_sub(1);
            }
        }
        if self.intervals.len() == WINDOW {
            self.intervals.pop_front();
        }
        self.intervals.push_back(gap);
    }
}

/// `PtpLocked` once the CGI state is "Tracking" or "Locked" (case-insensitive prefix) with
/// |offset| <= [`HESAI_PTP_TOLERANCE_NS`] has held for 5 s. A state with no offset part counts as
/// good (the state decides, the offset is reported as unknown). Anything else, e.g. "Frozen", an
/// offset over the tolerance, or an unreachable CGI, downgrades at once.
///
/// [`PtpLockTracker::carried`] starts from a lock the previous rigd (the preview a recording follows) had already
/// held: the first good sample locks at once instead of after 5 s. Any bad or missing sample drops the carry.
#[derive(Default)]
pub struct PtpLockTracker {
    good_since: Option<u64>,
    carried: bool,
}

impl PtpLockTracker {
    pub fn carried(on: bool) -> Self {
        Self { good_since: None, carried: on }
    }

    /// `sample` is `ptp_status()`'s result, `None` if the CGI is unreachable; `t_ns` is any monotonic clock.
    pub fn update(&mut self, t_ns: u64, sample: Option<(&str, Option<i64>)>) -> SyncState {
        let Some((state, offset)) = sample else {
            self.good_since = None;
            self.carried = false;
            return SyncState::Unknown;
        };
        let s = state.to_ascii_lowercase();
        let state_ok = s.starts_with("tracking") || s.starts_with("locked");
        if state_ok && offset.is_none_or(|o| o.abs() <= HESAI_PTP_TOLERANCE_NS) {
            let since = *self.good_since.get_or_insert(t_ns);
            if self.carried || t_ns.saturating_sub(since) >= LOCK_HOLD_NS {
                return SyncState::PtpLocked { offset_ns: offset };
            }
        } else {
            self.good_since = None;
            self.carried = false;
        }
        SyncState::Unsynced
    }
}

struct Shared {
    stop: AtomicBool,
    packets: AtomicU64,
    malformed: AtomicU64,
    lost: AtomicU64,
    loss_exact: AtomicBool,
    last_rx_ns: AtomicU64,
    /// Monotonic time of the last datagram, ns since `epoch` + 1 (0 = none / stopped).
    last_rx_mono: AtomicU64,
    epoch: Instant,
    rcvbuf_actual: AtomicU64,
    stalled_ns: AtomicU64,
    sync: Mutex<SyncState>,
    /// Raw `(state, offset_ns)` of the last CGI poll; `None` if it failed or none ran yet.
    last_ptp: Mutex<Option<(String, Option<i64>)>>,
    errors: ErrorLog,
    firmware: Mutex<Option<String>>,
    settings: Mutex<Value>,
}

pub struct Hesai {
    ip: Ipv4Addr,
    data_port: u16,
    ptc_port: u16,
    cgi_base: String,
    sh: Arc<Shared>,
    threads: Vec<JoinHandle<()>>,
    carry_lock: bool,
}

impl Hesai {
    pub fn new(ip: Ipv4Addr, data_port: u16, ptc_port: u16, cgi_base: String) -> Self {
        let sh = Shared {
            stop: AtomicBool::new(false),
            packets: AtomicU64::new(0),
            malformed: AtomicU64::new(0),
            lost: AtomicU64::new(0),
            loss_exact: AtomicBool::new(false),
            last_rx_ns: AtomicU64::new(0),
            last_rx_mono: AtomicU64::new(0),
            epoch: Instant::now(),
            rcvbuf_actual: AtomicU64::new(0),
            stalled_ns: AtomicU64::new(0),
            sync: Mutex::new(SyncState::Unknown),
            last_ptp: Mutex::new(None),
            errors: ErrorLog::default(),
            firmware: Mutex::new(None),
            settings: Mutex::new(json!({})),
        };
        Self { ip, data_port, ptc_port, cgi_base, sh: Arc::new(sh), threads: Vec::new(), carry_lock: false }
    }

    /// The previous rigd saw the Hesai PTP-locked just before this one started (see [`PtpLockTracker::carried`]).
    pub fn with_carried_lock(mut self, on: bool) -> Self {
        self.carry_lock = on;
        self
    }

    /// Snapshot lidar config, device info and correction CSV for the session header. CGI failures are
    /// recorded in `settings["meta_errors"]`; a missing or unparseable correction is fatal (the recording
    /// would be undecodable).
    fn fetch_meta(&self) -> Result<()> {
        let cgi = HesaiCgi::new(self.cgi_base.clone());
        let mut settings = json!({});
        let mut errors: Vec<String> = Vec::new();
        match cgi.lidar_config() {
            Ok(v) => settings["lidar_config"] = v,
            Err(e) => errors.push(format!("lidar_config: {e:#}")),
        }
        match cgi.device_info() {
            Ok(v) => {
                *lock(&self.sh.firmware) = v["Body"]["FW_Ver"].as_str().map(str::to_string);
                settings["device_info"] = v;
            }
            Err(e) => errors.push(format!("device_info: {e:#}")),
        }
        let csv = PtcClient::connect(self.ip, self.ptc_port, Duration::from_secs(2))
            .and_then(|mut c| get_correction_csv(&mut c))
            .and_then(|csv| match HesaiCorrection::from_csv(&csv) {
                Ok(_) => Ok(csv),
                Err(e) => Err(anyhow::Error::new(e).context("correction does not parse")),
            });
        let result = match csv {
            Ok(csv) => {
                settings["correction_csv"] = Value::String(csv);
                Ok(())
            }
            Err(e) => {
                errors.push(format!("correction: {e:#}"));
                Err(e.context("cannot fetch Hesai angle correction over PTC"))
            }
        };
        settings["meta_errors"] = json!(errors);
        *lock(&self.sh.settings) = settings;
        result
    }
}

/// Poisoned locks only mean another thread panicked; the data is still fine to read.
pub(crate) fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Sensor for Hesai {
    fn id(&self) -> &str {
        "hesai"
    }

    fn start(&mut self, tx: Sender<RawPacket>) -> Result<()> {
        if !self.threads.is_empty() {
            bail!("hesai already started");
        }
        // Fetch first (fails fast), bind last, so the kernel buffer never fills while we are busy.
        self.fetch_meta()?;
        let (sock, actual) = bind_udp(self.data_port, RCVBUF)?;
        sock.set_read_timeout(Some(Duration::from_millis(200)))?;
        self.sh.rcvbuf_actual.store(actual as u64, Relaxed);
        if actual < RCVBUF {
            lock(&self.sh.settings)["rcvbuf_actual"] = json!(actual);
            self.sh.errors.push(format!("SO_RCVBUF is {actual} bytes (wanted {RCVBUF}); raise net.core.rmem_max"));
        }
        self.sh.stop.store(false, Relaxed);
        let sh = self.sh.clone();
        self.threads.push(std::thread::spawn(move || recv_loop(sock, tx, sh)));
        let (sh, cgi, carry) = (self.sh.clone(), HesaiCgi::new(self.cgi_base.clone()), self.carry_lock);
        self.threads.push(std::thread::spawn(move || poll_loop(cgi, sh, carry)));
        Ok(())
    }

    fn stop(&mut self) {
        self.sh.stop.store(true, Relaxed);
        for t in self.threads.drain(..) {
            if t.join().is_err() {
                self.sh.errors.push("worker thread panicked");
            }
        }
        self.sh.last_rx_mono.store(0, Relaxed);
    }

    fn status(&self) -> SensorStatus {
        let sh = &self.sh;
        let last_mono = sh.last_rx_mono.load(Relaxed);
        let age = (sh.epoch.elapsed().as_nanos() as u64).saturating_sub(last_mono.saturating_sub(1));
        SensorStatus {
            connected: last_mono != 0 && age < 2_000_000_000,
            packets: sh.packets.load(Relaxed),
            malformed: sh.malformed.load(Relaxed),
            lost: sh.lost.load(Relaxed),
            loss_exact: sh.loss_exact.load(Relaxed),
            sync: *lock(&sh.sync),
            last_rx_ns: sh.last_rx_ns.load(Relaxed),
            rcvbuf_actual: sh.rcvbuf_actual.load(Relaxed) as usize,
            stalled_ns: sh.stalled_ns.load(Relaxed),
            last_ptp: lock(&sh.last_ptp).clone(),
            errors: sh.errors.total(),
            recent_errors: sh.errors.recent(),
            points_last_rx_ns: None,
            imu_last_rx_ns: None,
        }
    }

    fn meta(&self) -> SensorMeta {
        SensorMeta {
            id: self.id().into(),
            model: "Pandar40P".into(),
            ip: self.ip.to_string(),
            firmware: lock(&self.sh.firmware).clone(),
            settings: lock(&self.sh.settings).clone(),
            streams: vec![stream_by_kind(KIND_HESAI).unwrap().name.into()],
        }
    }
}

impl Drop for Hesai {
    fn drop(&mut self) {
        self.stop();
    }
}

fn recv_loop(sock: std::net::UdpSocket, tx: Sender<RawPacket>, sh: Arc<Shared>) {
    let mut buf = vec![0u8; 2048];
    let mut loss = LossCounter::default();
    while !sh.stop.load(Relaxed) {
        let (n, host_rx_ns) = match recv_stamped(&sock, &mut buf) {
            Ok(x) => x,
            // Oversized datagram: the bytes are incomplete, so count it but do not record it.
            Err(e) if e.kind() == ErrorKind::InvalidData => {
                sh.malformed.fetch_add(1, Relaxed);
                touch(&sh);
                continue;
            }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
            Err(e) => {
                sh.errors.push(format!("recv: {e}"));
                std::thread::sleep(Duration::from_millis(100));
                continue;
            }
        };
        let payload = buf[..n].to_vec();
        let (sensor_ts_ns, sync) = match parse_hesai(&payload) {
            Ok(p) => {
                loss.observe(p.seq, p.sensor_ts_ns);
                sh.lost.store(loss.lost, Relaxed);
                sh.loss_exact.store(loss.exact, Relaxed);
                let sync = match *lock(&sh.sync) {
                    SyncState::Unknown => 0,
                    SyncState::Unsynced => 1,
                    SyncState::PtpLocked { .. } | SyncState::PtpSynced => 2,
                };
                (p.sensor_ts_ns, sync)
            }
            // The recorder keeps raw data, so malformed datagrams are still forwarded.
            Err(_) => {
                sh.malformed.fetch_add(1, Relaxed);
                (0, 0)
            }
        };
        sh.packets.fetch_add(1, Relaxed);
        sh.last_rx_ns.store(host_rx_ns, Relaxed);
        touch(&sh);
        let pkt = RawPacket { host_rx_ns, sensor_ts_ns, sync, kind: KIND_HESAI, payload };
        if !send_blocking(&tx, pkt, &sh.stop, &sh.stalled_ns) {
            return;
        }
    }
}

fn touch(sh: &Shared) {
    sh.last_rx_mono.store(sh.epoch.elapsed().as_nanos() as u64 + 1, Relaxed);
}

fn poll_loop(cgi: HesaiCgi, sh: Arc<Shared>, carry: bool) {
    let (t0, mut tracker) = (Instant::now(), PtpLockTracker::carried(carry));
    while !sh.stop.load(Relaxed) {
        let sample = cgi.ptp_status().ok();
        let st = tracker.update(t0.elapsed().as_nanos() as u64, sample.as_ref().map(|(s, o)| (s.as_str(), *o)));
        *lock(&sh.sync) = st;
        *lock(&sh.last_ptp) = sample;
        for _ in 0..10 {
            if sh.stop.load(Relaxed) {
                return;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }
}
