//! Native Livox Mid-360 driver: control handshake over UDP, then point and IMU streams on two ports.
//! No Livox SDK; the handshake mirrors the frames Livox-SDK2 sent in golden.pcap.
mod ctrl;

pub use ctrl::{crc16, ctrl_frame, ctrl_frame_ex, kv_query, kv_set, parse_ctrl_frame, CtrlFrame};
pub use ctrl::{CMD_DISCOVER, CMD_QUERY, CMD_SET};

use crate::hesai::{lock, LossCounter};
use crate::sensor::{send_blocking, ErrorLog, RawPacket, Sensor, SensorStatus, SyncState};
use crate::udp::{bind_udp, recv_stamped};
use anyhow::{bail, Context, Result};
use crossbeam_channel::{Receiver, Sender};
use rig_proto::{livox_sync_code, parse_livox};
use rig_rec::{stream_by_kind, SensorMeta, KIND_LIVOX_IMU, KIND_LIVOX_POINTS};
use serde::Serialize;
use serde_json::{json, Value};
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const DISCOVERY_PORT: u16 = 56000;
const POINT_RCVBUF: usize = 16 << 20;
const IMU_RCVBUF: usize = 4 << 20;
/// Lidar-side ports the SDK announces for each stream (lidar source ports).
const LIDAR_POINT_PORT: u16 = 56300;
const LIDAR_IMU_PORT: u16 = 56400;
// Announced to mirror the SDK, but never bound: the lidar's state-info pushes to this port are ignored.
const STATE_HOST_PORT: u16 = 56201;
const LIDAR_STATE_PORT: u16 = 56200;
const ACK_RETRIES: u32 = 3;

const KEY_PCL_DATA_TYPE: u16 = 0x0000;
const KEY_PATTERN_MODE: u16 = 0x0001;
const KEY_STATE_HOST: u16 = 0x0005;
const KEY_POINT_HOST: u16 = 0x0006;
const KEY_IMU_HOST: u16 = 0x0007;
const KEY_INSTALL_ATTITUDE: u16 = 0x0012;
const KEY_WORK_MODE: u16 = 0x001A;
const KEY_IMU_EN: u16 = 0x001C;
const KEY_FW_TYPE: u16 = 0x8010;

pub struct Request {
    pub name: &'static str,
    pub cmd_id: u16,
    pub data: Vec<u8>,
}

/// Value of the three host-IP keys: host ip(4), host port u16, lidar port u16.
fn host_cfg(host_ip: Ipv4Addr, host_port: u16, lidar_port: u16) -> Vec<u8> {
    let mut v = host_ip.octets().to_vec();
    v.extend(host_port.to_le_bytes());
    v.extend(lidar_port.to_le_bytes());
    v
}

/// The requests Livox-SDK2 sent at startup (golden.pcap), in order. Note the SDK sends the three host-IP
/// configs in ONE set frame, and also selects data type 1 (Cartesian, 32-bit), pattern mode 0 (non-repetitive
/// scan) and a zero install attitude, which the decoder relies on.
pub fn setup_requests(host_ip: Ipv4Addr, point_port: u16, imu_port: u16) -> Vec<Request> {
    let set = |name, pairs: &[(u16, Vec<u8>)]| Request { name, cmd_id: CMD_SET, data: kv_set(pairs) };
    vec![
        Request { name: "query_fw_type", cmd_id: CMD_QUERY, data: kv_query(&[KEY_FW_TYPE]) },
        set(
            "host_ip_cfg",
            &[
                (KEY_STATE_HOST, host_cfg(host_ip, STATE_HOST_PORT, LIDAR_STATE_PORT)),
                (KEY_POINT_HOST, host_cfg(host_ip, point_port, LIDAR_POINT_PORT)),
                (KEY_IMU_HOST, host_cfg(host_ip, imu_port, LIDAR_IMU_PORT)),
            ],
        ),
        set("pcl_data_type", &[(KEY_PCL_DATA_TYPE, vec![1])]),
        set("pattern_mode", &[(KEY_PATTERN_MODE, vec![0])]),
        set("install_attitude", &[(KEY_INSTALL_ATTITUDE, vec![0; 24])]),
        set("work_mode_normal", &[(KEY_WORK_MODE, vec![1])]),
        set("imu_enable", &[(KEY_IMU_EN, vec![1])]),
    ]
}

/// What a lidar says about itself in a discovery reply.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct LivoxInfo {
    pub dev_type: u8,
    pub serial: String,
    pub ip: Ipv4Addr,
    pub cmd_port: u16,
}

/// Discovery request: a command-0 frame with no data (seq 2 in the capture).
pub fn discover_request(seq: u32) -> Vec<u8> {
    ctrl_frame(seq, CMD_DISCOVER, 0, &[])
}

/// Discovery ack data: ret_code u8, dev_type u8, sn[16] (NUL padded), lidar_ip[4], cmd_port u16.
pub fn parse_discovery_ack(buf: &[u8]) -> Result<LivoxInfo> {
    let f = parse_ctrl_frame(buf).map_err(|e| anyhow::anyhow!("discovery reply: {e}"))?;
    if f.cmd_id != CMD_DISCOVER || f.cmd_type != 1 || f.data.len() < 24 {
        bail!("not a discovery reply (cmd {:#x}, type {}, {} data bytes)", f.cmd_id, f.cmd_type, f.data.len());
    }
    let d = &f.data;
    let sn = &d[2..18];
    let end = sn.iter().position(|&b| b == 0).unwrap_or(sn.len());
    Ok(LivoxInfo {
        dev_type: d[1],
        serial: String::from_utf8_lossy(&sn[..end]).into_owned(),
        ip: Ipv4Addr::new(d[18], d[19], d[20], d[21]),
        cmd_port: u16::from_le_bytes([d[22], d[23]]),
    })
}

/// Directed broadcast address of the subnet `ip`/`mask`.
pub fn broadcast_addr(ip: Ipv4Addr, mask: Ipv4Addr) -> Ipv4Addr {
    Ipv4Addr::from(u32::from(ip) | !u32::from(mask))
}

/// Netmask of the local interface holding `ip`, if any.
fn netmask_of(ip: Ipv4Addr) -> Option<Ipv4Addr> {
    nix::ifaddrs::getifaddrs().ok()?.find_map(|ifa| {
        let addr = ifa.address.as_ref()?.as_sockaddr_in()?.ip();
        (addr == ip).then(|| ifa.netmask.as_ref()?.as_sockaddr_in().map(|m| m.ip())).flatten()
    })
}

/// Where a discovery request goes: the directed broadcast of `host_ip`'s subnet (so it leaves through
/// the rig interface, not whichever one holds the default route; /24 if the netmask can't be read),
/// plus a unicast copy to `livox_ip` when it is known.
pub fn discovery_destinations(host_ip: Ipv4Addr, livox_ip: Option<Ipv4Addr>) -> Vec<SocketAddrV4> {
    let mask = netmask_of(host_ip).unwrap_or(Ipv4Addr::new(255, 255, 255, 0));
    let mut d = vec![SocketAddrV4::new(broadcast_addr(host_ip, mask), DISCOVERY_PORT)];
    d.extend(livox_ip.map(|ip| SocketAddrV4::new(ip, DISCOVERY_PORT)));
    d
}

/// Send a discovery request from 0.0.0.0:56000 (the lidar answers by broadcast to port 56000) to
/// [`discovery_destinations`] and collect replies for `timeout`.
pub fn discover(host_ip: Ipv4Addr, livox_ip: Option<Ipv4Addr>, timeout: Duration) -> Result<Vec<(Ipv4Addr, LivoxInfo)>> {
    discover_on(DISCOVERY_PORT, &discovery_destinations(host_ip, livox_ip), timeout)
}

/// Fails only if the request could not be sent to any of `dests`.
pub fn discover_on(bind_port: u16, dests: &[SocketAddrV4], timeout: Duration) -> Result<Vec<(Ipv4Addr, LivoxInfo)>> {
    let sock = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, bind_port)).with_context(|| format!("bind udp {bind_port}"))?;
    sock.set_broadcast(true)?;
    let req = discover_request(2);
    let errs: Vec<String> = dests.iter().filter_map(|d| sock.send_to(&req, d).err().map(|e| format!("{d}: {e}"))).collect();
    if errs.len() == dests.len() {
        bail!("discovery request not sent: {}", if errs.is_empty() { "no destinations".into() } else { errs.join("; ") });
    }
    let (deadline, mut found) = (Instant::now() + timeout, Vec::<(Ipv4Addr, LivoxInfo)>::new());
    let mut buf = [0u8; 512];
    while let Some(left) = deadline.checked_duration_since(Instant::now()).filter(|d| !d.is_zero()) {
        sock.set_read_timeout(Some(left))?;
        match sock.recv_from(&mut buf) {
            Ok((n, SocketAddr::V4(from))) => {
                // Our own broadcast and unrelated traffic fail to parse as a reply; skip them.
                if let Ok(info) = parse_discovery_ack(&buf[..n]) {
                    if !found.iter().any(|(ip, _)| ip == from.ip()) {
                        found.push((*from.ip(), info));
                    }
                }
            }
            Ok(_) => {}
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => {}
            Err(e) => return Err(e.into()),
        }
    }
    Ok(found)
}

struct Shared {
    stop: AtomicBool,
    packets: AtomicU64,
    malformed: AtomicU64,
    /// Per stream: [points, imu].
    lost: [AtomicU64; 2],
    last_rx_ns: AtomicU64,
    /// Monotonic time of the last datagram, ns since `epoch` + 1 (0 = none / stopped).
    last_rx_mono: AtomicU64,
    epoch: Instant,
    rcvbuf_actual: AtomicU64,
    stalled_ns: AtomicU64,
    /// Debounced sync state (see [`SyncTrack`]): -1 before the first packet, else the record sync code 1/2.
    sync: AtomicI32,
    track: Mutex<SyncTrack>,
    errors: ErrorLog,
    events: Sender<Value>,
    settings: Mutex<Value>,
    info: Mutex<Option<LivoxInfo>>,
}

/// A new sync state must hold this long (host time, measured over packets) before it is reported.
const SYNC_HOLD_NS: u64 = 1_000_000_000;

/// Debounces the per-packet sync code so a clock offset sitting right at the tolerance does not flap
/// the status and `sync_change` events. Per-packet codes in the recording are not affected.
#[derive(Default)]
struct SyncTrack {
    /// Last reported sync code (1/2); `None` before the first packet.
    state: Option<u8>,
    /// A differing code seen since this host time, with no packet back in `state` in between.
    pending_since: Option<u64>,
}

impl SyncTrack {
    /// `Some(new_state)` when `code` becomes the reported state: at once for the first packet,
    /// otherwise after it has held for [`SYNC_HOLD_NS`].
    fn observe(&mut self, code: u8, host_rx_ns: u64) -> Option<u8> {
        if self.state == Some(code) {
            self.pending_since = None;
            return None;
        }
        let since = *self.pending_since.get_or_insert(host_rx_ns);
        if self.state.is_none() || host_rx_ns.saturating_sub(since) >= SYNC_HOLD_NS {
            self.state = Some(code);
            self.pending_since = None;
            return Some(code);
        }
        None
    }
}

pub struct Livox {
    lidar: SocketAddrV4,
    host_ip: Ipv4Addr,
    host_cmd_port: u16,
    point_port: u16,
    imu_port: u16,
    ack_timeout: Duration,
    sh: Arc<Shared>,
    events_rx: Receiver<Value>,
    threads: Vec<JoinHandle<()>>,
}

impl Livox {
    /// Defaults on a real rig: lidar cmd port 56100, host cmd port 56101, point 56301, IMU 56401.
    pub fn new(lidar_ip: Ipv4Addr, host_ip: Ipv4Addr, cmd_port_lidar: u16, host_cmd_port: u16, point_port: u16, imu_port: u16) -> Self {
        let (events, events_rx) = crossbeam_channel::unbounded();
        let sh = Shared {
            stop: AtomicBool::new(false),
            packets: AtomicU64::new(0),
            malformed: AtomicU64::new(0),
            lost: [AtomicU64::new(0), AtomicU64::new(0)],
            last_rx_ns: AtomicU64::new(0),
            last_rx_mono: AtomicU64::new(0),
            epoch: Instant::now(),
            rcvbuf_actual: AtomicU64::new(0),
            stalled_ns: AtomicU64::new(0),
            sync: AtomicI32::new(-1),
            track: Mutex::new(SyncTrack::default()),
            errors: ErrorLog::default(),
            events,
            settings: Mutex::new(json!({})),
            info: Mutex::new(None),
        };
        Self {
            lidar: SocketAddrV4::new(lidar_ip, cmd_port_lidar),
            host_ip,
            host_cmd_port,
            point_port,
            imu_port,
            ack_timeout: Duration::from_secs(1),
            sh: Arc::new(sh),
            events_rx,
            threads: Vec::new(),
        }
    }

    /// Per-attempt wait for an ack (default 1 s; each request gets 1 + 3 attempts).
    pub fn with_ack_timeout(mut self, t: Duration) -> Self {
        self.ack_timeout = t;
        self
    }

    /// Discovery result for this lidar (see [`discover`]); recorded in `meta().settings["discovery"]`.
    pub fn with_info(self, info: LivoxInfo) -> Self {
        *lock(&self.sh.info) = Some(info);
        self
    }

    /// `{"event":"sync_change",...}` whenever the debounced sync state (`ptp`/`unsynced`, from `time_type`
    /// and the sensor-vs-host clock offset) changes; the first packet reports the initial state.
    pub fn events(&self) -> Receiver<Value> {
        self.events_rx.clone()
    }

    /// Send every setup request and wait for its ack; returns the per-request results for `settings`.
    fn handshake(&self, sock: &UdpSocket) -> Result<Vec<Value>> {
        let mut results = Vec::new();
        for (i, req) in setup_requests(self.host_ip, self.point_port, self.imu_port).iter().enumerate() {
            let seq = i as u32 + 1;
            let ack = self.request(sock, seq, req)?;
            // Ack data starts with ret_code (0 = ok); for a set, then u16 error key; for a query, u16 key_num + kvs.
            let ret = ack.data.first().copied().context("empty ack")?;
            if ret != 0 {
                bail!("lidar rejected {} (ret_code {ret})", req.name);
            }
            let mut r = json!({"name": req.name, "ret_code": ret});
            if let Some(v) = (req.cmd_id == CMD_QUERY).then(|| ack_kv(&ack.data, KEY_FW_TYPE)).flatten() {
                r["fw_type"] = json!(v.first());
            }
            results.push(r);
        }
        Ok(results)
    }

    fn request(&self, sock: &UdpSocket, seq: u32, req: &Request) -> Result<CtrlFrame> {
        let frame = ctrl_frame(seq, req.cmd_id, 0, &req.data);
        let mut buf = [0u8; 2048];
        for _ in 0..=ACK_RETRIES {
            sock.send_to(&frame, self.lidar)?;
            let deadline = Instant::now() + self.ack_timeout;
            while let Some(left) = deadline.checked_duration_since(Instant::now()).filter(|d| !d.is_zero()) {
                sock.set_read_timeout(Some(left))?;
                match sock.recv_from(&mut buf) {
                    Ok((n, SocketAddr::V4(from))) if from == self.lidar => {
                        if let Ok(f) = parse_ctrl_frame(&buf[..n]) {
                            if f.cmd_type == 1 && f.seq == seq && f.cmd_id == req.cmd_id {
                                return Ok(f);
                            }
                        }
                    }
                    Ok(_) => {}
                    Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => {}
                    Err(e) => return Err(e.into()),
                }
            }
        }
        bail!("no ack from {} for {} after {} attempts", self.lidar, req.name, ACK_RETRIES + 1)
    }
}

impl Sensor for Livox {
    fn id(&self) -> &str {
        "livox"
    }

    fn start(&mut self, tx: Sender<RawPacket>) -> Result<()> {
        if !self.threads.is_empty() {
            bail!("livox already started");
        }
        // Data sockets first so nothing is lost once the lidar starts streaming; command socket last.
        let (points, pt_buf) = bind_udp(self.point_port, POINT_RCVBUF)?;
        let (imu, imu_buf) = bind_udp(self.imu_port, IMU_RCVBUF)?;
        let cmd = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, self.host_cmd_port)).with_context(|| format!("bind udp {}", self.host_cmd_port))?;
        let acks = self.handshake(&cmd)?;
        drop(cmd);
        for s in [&points, &imu] {
            s.set_read_timeout(Some(Duration::from_millis(200)))?;
        }
        let actual = pt_buf.min(imu_buf);
        self.sh.rcvbuf_actual.store(actual as u64, Relaxed);
        let mut settings = json!({ "acks": acks });
        if let Some(info) = &*lock(&self.sh.info) {
            settings["discovery"] = json!(info);
        }
        if let Some(fw) = acks_fw_type(&settings) {
            settings["fw_type"] = fw;
        }
        if pt_buf < POINT_RCVBUF || imu_buf < IMU_RCVBUF {
            settings["rcvbuf_actual"] = json!(actual);
            self.sh.errors.push(format!("SO_RCVBUF is {pt_buf}/{imu_buf} bytes (wanted {POINT_RCVBUF}/{IMU_RCVBUF}); raise net.core.rmem_max"));
        }
        *lock(&self.sh.settings) = settings;
        self.sh.stop.store(false, Relaxed);
        for (sock, kind) in [(points, KIND_LIVOX_POINTS), (imu, KIND_LIVOX_IMU)] {
            let (sh, tx) = (self.sh.clone(), tx.clone());
            self.threads.push(std::thread::spawn(move || recv_loop(sock, tx, sh, kind)));
        }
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
            lost: sh.lost.iter().map(|l| l.load(Relaxed)).sum(),
            loss_exact: true,
            sync: match sh.sync.load(Relaxed) {
                -1 => SyncState::Unknown,
                2 => SyncState::PtpSynced,
                _ => SyncState::Unsynced,
            },
            last_rx_ns: sh.last_rx_ns.load(Relaxed),
            rcvbuf_actual: sh.rcvbuf_actual.load(Relaxed) as usize,
            stalled_ns: sh.stalled_ns.load(Relaxed),
            last_ptp: None,
            errors: sh.errors.total(),
            recent_errors: sh.errors.recent(),
        }
    }

    fn meta(&self) -> SensorMeta {
        SensorMeta {
            id: self.id().into(),
            model: "Mid-360".into(),
            ip: self.lidar.ip().to_string(),
            firmware: None,
            settings: lock(&self.sh.settings).clone(),
            streams: [KIND_LIVOX_POINTS, KIND_LIVOX_IMU].map(|k| stream_by_kind(k).unwrap().name.to_string()).to_vec(),
        }
    }
}

impl Drop for Livox {
    fn drop(&mut self) {
        self.stop();
    }
}

/// Value of `key` in a query ack: ret_code u8, key_num u16, then (key u16, len u16, value)...
fn ack_kv(data: &[u8], key: u16) -> Option<&[u8]> {
    let mut rest = data.get(3..)?;
    for _ in 0..u16::from_le_bytes([data[1], data[2]]) {
        let len = u16::from_le_bytes([*rest.get(2)?, *rest.get(3)?]) as usize;
        let value = rest.get(4..4 + len)?;
        if u16::from_le_bytes([rest[0], rest[1]]) == key {
            return Some(value);
        }
        rest = &rest[4 + len..];
    }
    None
}

/// The `fw_type` the lidar reported in its query ack, if any.
fn acks_fw_type(settings: &Value) -> Option<Value> {
    settings["acks"].as_array()?.iter().find_map(|a| a.get("fw_type").cloned())
}

/// `kind` is `KIND_LIVOX_POINTS` or `KIND_LIVOX_IMU`.
fn recv_loop(sock: UdpSocket, tx: Sender<RawPacket>, sh: Arc<Shared>, kind: u8) {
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
        let (sensor_ts_ns, sync) = match parse_livox(&payload) {
            Ok(p) => {
                loss.observe_u16(p.udp_cnt);
                sh.lost[(kind == KIND_LIVOX_IMU) as usize].store(loss.lost, Relaxed);
                let sync = livox_sync_code(p.time_type, p.sensor_ts_ns, host_rx_ns);
                if let Some(new) = lock(&sh.track).observe(sync, host_rx_ns) {
                    sh.sync.store(new as i32, Relaxed);
                    let state = if new == 2 { "ptp" } else { "unsynced" };
                    let offset_ms = (p.sensor_ts_ns as i128 - host_rx_ns as i128) as f64 / 1e6;
                    let e = json!({"event": "sync_change", "sensor": "livox", "state": state, "time_type": p.time_type, "offset_ms": offset_ms, "host_rx_ns": host_rx_ns});
                    let _ = sh.events.send(e); // receiver gone only means nobody is listening
                }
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
        if !send_blocking(&tx, RawPacket { host_rx_ns, sensor_ts_ns, sync, kind, payload }, &sh.stop, &sh.stalled_ns) {
            return;
        }
    }
}

fn touch(sh: &Shared) {
    sh.last_rx_mono.store(sh.epoch.elapsed().as_nanos() as u64 + 1, Relaxed);
}
