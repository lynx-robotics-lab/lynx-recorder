mod cgi;
mod ptc;

pub use cgi::HesaiCgi;
pub use ptc::{get_correction, get_correction_csv, PtcClient};

use crate::sensor::{RawPacket, Sensor, SensorStatus, SyncState};
use crate::udp::{bind_udp, recv_stamped};
use anyhow::{bail, Result};
use crossbeam_channel::{SendTimeoutError, Sender};
use rig_proto::parse_hesai;
use rig_rec::SensorMeta;
use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::ErrorKind;
use std::net::Ipv4Addr;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const RCVBUF: usize = 16 << 20;
const WINDOW: usize = 256;
const MIN_INTERVALS: usize = 8;
/// Sensor-time gaps beyond this are clock steps (e.g. free-run to PTP), not packet loss.
const MAX_GAP_NS: u64 = 1_000_000_000;
const LOCK_OFFSET_NS: i64 = 10_000;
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
    pub fn observe(&mut self, seq: Option<u32>, sensor_ts_ns: u64) {
        self.exact = seq.is_some();
        if let Some(s) = seq {
            if let Some(last) = self.last_seq.replace(s) {
                let missed = s.wrapping_sub(last).wrapping_sub(1);
                // "negative" distance = duplicate/reordered/restarted counter: not loss.
                if missed < 1 << 31 {
                    self.lost += missed as u64;
                }
            }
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

/// `PtpLocked` once state is "Tracking" with |offset| < 10 µs has held for 5 s.
#[derive(Default)]
pub struct PtpLockTracker {
    good_since: Option<u64>,
}

impl PtpLockTracker {
    /// `sample` is `ptp_status()`'s result, `None` if the CGI is unreachable; `t_ns` is any monotonic clock.
    pub fn update(&mut self, t_ns: u64, sample: Option<(&str, Option<i64>)>) -> SyncState {
        let Some((state, offset)) = sample else {
            self.good_since = None;
            return SyncState::Unknown;
        };
        match offset {
            Some(o) if state == "Tracking" && o.abs() < LOCK_OFFSET_NS => {
                let since = *self.good_since.get_or_insert(t_ns);
                if t_ns.saturating_sub(since) >= LOCK_HOLD_NS {
                    return SyncState::PtpLocked { offset_ns: o };
                }
            }
            _ => self.good_since = None,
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
    sync: Mutex<SyncState>,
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
            sync: Mutex::new(SyncState::Unknown),
            firmware: Mutex::new(None),
            settings: Mutex::new(json!({})),
        };
        Self { ip, data_port, ptc_port, cgi_base, sh: Arc::new(sh), threads: Vec::new() }
    }

    /// Best-effort snapshot of lidar config, device info and correction CSV for the session header.
    fn fetch_meta(&self) {
        let cgi = HesaiCgi::new(self.cgi_base.clone());
        let mut settings = json!({});
        match cgi.lidar_config() {
            Ok(v) => settings["lidar_config"] = v,
            Err(e) => eprintln!("hesai: lidar_config: {e:#}"),
        }
        match cgi.device_info() {
            Ok(v) => {
                *self.sh.firmware.lock().unwrap() = v["Body"]["FW_Ver"].as_str().map(str::to_string);
                settings["device_info"] = v;
            }
            Err(e) => eprintln!("hesai: device_info: {e:#}"),
        }
        match PtcClient::connect(self.ip, self.ptc_port, Duration::from_secs(2)).and_then(|mut c| get_correction_csv(&mut c)) {
            Ok(csv) => settings["correction_csv"] = Value::String(csv),
            Err(e) => eprintln!("hesai: correction: {e:#}"),
        }
        *self.sh.settings.lock().unwrap() = settings;
    }
}

impl Sensor for Hesai {
    fn id(&self) -> &str {
        "hesai"
    }

    fn start(&mut self, tx: Sender<RawPacket>) -> Result<()> {
        if !self.threads.is_empty() {
            bail!("hesai already started");
        }
        let (sock, _) = bind_udp(self.data_port, RCVBUF)?;
        sock.set_read_timeout(Some(Duration::from_millis(200)))?;
        self.sh.stop.store(false, Relaxed);
        self.fetch_meta();
        let sh = self.sh.clone();
        self.threads.push(std::thread::spawn(move || recv_loop(sock, tx, sh)));
        let (sh, cgi) = (self.sh.clone(), HesaiCgi::new(self.cgi_base.clone()));
        self.threads.push(std::thread::spawn(move || poll_loop(cgi, sh)));
        Ok(())
    }

    fn stop(&mut self) {
        self.sh.stop.store(true, Relaxed);
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }

    fn status(&self) -> SensorStatus {
        let sh = &self.sh;
        let (packets, last_rx_ns) = (sh.packets.load(Relaxed), sh.last_rx_ns.load(Relaxed));
        let now = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64);
        SensorStatus {
            connected: packets > 0 && now.saturating_sub(last_rx_ns) < 2_000_000_000,
            packets,
            malformed: sh.malformed.load(Relaxed),
            lost: sh.lost.load(Relaxed),
            loss_exact: sh.loss_exact.load(Relaxed),
            sync: *sh.sync.lock().unwrap(),
            last_rx_ns,
        }
    }

    fn meta(&self) -> SensorMeta {
        SensorMeta {
            id: self.id().into(),
            model: "Pandar40P".into(),
            ip: self.ip.to_string(),
            firmware: self.sh.firmware.lock().unwrap().clone(),
            settings: self.sh.settings.lock().unwrap().clone(),
            streams: vec!["hesai_point".into()],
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
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
            Err(e) => {
                eprintln!("hesai: recv: {e}");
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
                let sync = match *sh.sync.lock().unwrap() {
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
        let mut pkt = RawPacket { host_rx_ns, sensor_ts_ns, sync, kind: 0, payload };
        // Block on a full channel (never drop recorded data) but keep noticing `stop`.
        loop {
            match tx.send_timeout(pkt, Duration::from_millis(200)) {
                Ok(()) => break,
                Err(SendTimeoutError::Disconnected(_)) => return,
                Err(SendTimeoutError::Timeout(p)) if sh.stop.load(Relaxed) => return drop(p),
                Err(SendTimeoutError::Timeout(p)) => pkt = p,
            }
        }
    }
}

fn poll_loop(cgi: HesaiCgi, sh: Arc<Shared>) {
    let (t0, mut tracker) = (Instant::now(), PtpLockTracker::default());
    while !sh.stop.load(Relaxed) {
        let sample = cgi.ptp_status().ok();
        let st = tracker.update(t0.elapsed().as_nanos() as u64, sample.as_ref().map(|(s, o)| (s.as_str(), *o)));
        *sh.sync.lock().unwrap() = st;
        for _ in 0..10 {
            if sh.stop.load(Relaxed) {
                return;
            }
            std::thread::sleep(Duration::from_millis(100));
        }
    }
}
