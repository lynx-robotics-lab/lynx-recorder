//! `rigd record`: start sensors, write a session, report status, stop cleanly.
use crate::disk::free_bytes;
use crate::ports::busy_report;
use crate::replay::{now_ns, ReplaySensor};
use anyhow::{bail, Context, Result};
use chrono::Utc;
use crossbeam_channel::{bounded, unbounded, Receiver, RecvTimeoutError, Sender};
use rig_rec::{RecHeader, SensorMeta, SessionWriter};
use rig_sensors::livox::discover;
use rig_sensors::{Hesai, HesaiCgi, Livox, RawPacket, Sensor, SensorStatus, SyncState};
use rig_tools::convert::STREAMS;
use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::{self, Write};
use std::net::Ipv4Addr;
use std::panic::AssertUnwindSafe;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const EXIT_OK: i32 = 0;
pub const EXIT_OTHER: i32 = 1;
pub const EXIT_PORT_BUSY: i32 = 2;
pub const EXIT_DISK_FULL: i32 = 3;
pub const EXIT_SENSOR: i32 = 4;

const HESAI_PORT: u16 = 2368;
const HESAI_PTC_PORT: u16 = 9347;
const LIVOX_DISCOVERY_PORT: u16 = 56000;
const LIVOX_CMD_PORT: u16 = 56100;
const LIVOX_HOST_CMD_PORT: u16 = 56101;
const LIVOX_POINT_PORT: u16 = 56301;
const LIVOX_IMU_PORT: u16 = 56401;
const CHANNEL_CAP: usize = 65536;
const TICK: Duration = Duration::from_millis(50);
const DROPOUT_NS: u64 = 250_000_000;
const DISK_WARN_S: f64 = 1800.0;
const RATE_WINDOW: usize = 10;

#[derive(clap::Args, Debug)]
pub struct Opts {
    /// Folder that receives the session folder.
    #[arg(long)]
    pub root: PathBuf,
    /// Session name (folder suffix).
    #[arg(long)]
    pub name: String,
    /// Stop after this many seconds.
    #[arg(long)]
    pub duration: Option<u64>,
    #[arg(long, default_value = "192.168.1.201")]
    pub hesai_ip: Ipv4Addr,
    #[arg(long, default_value = "192.168.1.3")]
    pub livox_ip: Ipv4Addr,
    #[arg(long, default_value = "192.168.1.100")]
    pub host_ip: Ipv4Addr,
    #[arg(long)]
    pub no_hesai: bool,
    #[arg(long)]
    pub no_livox: bool,
    /// Do not set PTP clock, sync angle and UDP sequence on the Hesai.
    #[arg(long)]
    pub no_configure: bool,
    /// Stop as disk full at or below this many free bytes.
    #[arg(long, hide = true, default_value_t = 2_000_000_000)]
    pub min_free_bytes: u64,
    /// Test source: replay this pcap instead of the lidars (no port check, no configure).
    #[arg(long, hide = true)]
    pub replay_pcap: Option<PathBuf>,
    #[arg(long = "loop", hide = true)]
    pub replay_loop: bool,
    /// Replay datagrams per second, per sensor.
    #[arg(long = "rate", hide = true, default_value_t = 3600.0)]
    pub replay_rate: f64,
    /// Hesai correction CSV reported by the replayed sensor.
    #[arg(long, hide = true)]
    pub replay_correction: Option<PathBuf>,
}

pub fn run(o: Opts) -> i32 {
    match record(o) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("rigd: {e:#}");
            EXIT_OTHER
        }
    }
}

fn record(o: Opts) -> Result<i32> {
    if o.no_hesai && o.no_livox {
        bail!("--no-hesai and --no-livox: nothing to record");
    }
    let stop = Arc::new(AtomicBool::new(false));
    for sig in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        signal_hook::flag::register(sig, stop.clone())?;
    }

    let mut sensors: Vec<Box<dyn Sensor>> = Vec::new();
    let mut hesai_extra = json!({});
    let mut livox_events: Option<Receiver<Value>> = None;
    if let Some(pcap) = &o.replay_pcap {
        let corr = match &o.replay_correction {
            Some(p) => Some(std::fs::read_to_string(p).with_context(|| format!("read {p:?}"))?),
            None => None,
        };
        if !o.no_hesai {
            sensors.push(Box::new(ReplaySensor::new("hesai", pcap.clone(), o.replay_loop, o.replay_rate, corr)));
        }
        if !o.no_livox {
            sensors.push(Box::new(ReplaySensor::new("livox", pcap.clone(), o.replay_loop, o.replay_rate, None)));
        }
    } else {
        let mut ports = Vec::new();
        if !o.no_hesai {
            ports.push(HESAI_PORT);
        }
        if !o.no_livox {
            ports.extend([LIVOX_DISCOVERY_PORT, LIVOX_POINT_PORT, LIVOX_IMU_PORT, LIVOX_HOST_CMD_PORT]);
        }
        let busy = busy_report(&ports);
        if !busy.is_empty() {
            for l in busy {
                eprintln!("rigd: {l}");
            }
            return Ok(EXIT_PORT_BUSY);
        }
        if !o.no_hesai {
            let base = format!("http://{}", o.hesai_ip);
            if !o.no_configure {
                hesai_extra = configure_hesai(&HesaiCgi::new(base.clone()));
            }
            sensors.push(Box::new(Hesai::new(o.hesai_ip, HESAI_PORT, HESAI_PTC_PORT, base)));
        }
        if !o.no_livox {
            let found = match discover(Duration::from_secs(2)) {
                Ok(f) => f,
                Err(e) => {
                    eprintln!("rigd: livox discovery failed: {e:#}");
                    return Ok(EXIT_SENSOR);
                }
            };
            let Some((_, info)) = found.into_iter().find(|(ip, info)| *ip == o.livox_ip || info.ip == o.livox_ip) else {
                eprintln!("rigd: livox {} not found by discovery", o.livox_ip);
                return Ok(EXIT_SENSOR);
            };
            let l = Livox::new(o.livox_ip, o.host_ip, LIVOX_CMD_PORT, LIVOX_HOST_CMD_PORT, LIVOX_POINT_PORT, LIVOX_IMU_PORT).with_info(info);
            livox_events = Some(l.events());
            sensors.push(Box::new(l));
        }
    }

    if stop.load(Relaxed) {
        eprintln!("rigd: interrupted during setup; nothing started");
        return Ok(EXIT_OK);
    }
    // Start before creating the session: a failed start leaves no folder; packets wait in the channel.
    let (tx, rx) = bounded::<RawPacket>(CHANNEL_CAP);
    for s in sensors.iter_mut() {
        if let Err(e) = s.start(tx.clone()) {
            eprintln!("rigd: {} start failed: {e:#}", s.id());
            return Ok(EXIT_SENSOR); // dropping `sensors` stops the ones already started
        }
    }
    if stop.load(Relaxed) {
        eprintln!("rigd: interrupted during startup; nothing recorded");
        return Ok(EXIT_OK);
    }

    std::fs::create_dir_all(&o.root).with_context(|| format!("create {:?}", o.root))?;
    let mut w = SessionWriter::create(&o.root, &o.name, Utc::now()).with_context(|| format!("create session in {:?}", o.root))?;
    if let Err(e) = setup_session(&mut w, &sensors, &hesai_extra) {
        drop(sensors);
        w.session.notes = format!("setup failed: {e}");
        let reason = io_stop_reason(&e);
        eprintln!("rigd: session setup failed: {e}");
        let ok = finish(w, reason);
        return Ok(final_exit(reason, ok));
    }

    let bytes = Arc::new(AtomicU64::new(0));
    let (ev_tx, ev_rx) = unbounded::<Value>();
    let writer = {
        let bytes = bytes.clone();
        std::thread::spawn(move || writer_loop(w, rx, ev_rx, bytes))
    };
    // Status goes through a detached printer thread: a stdout nobody reads must never stall the control
    // loop (signals, duration, disk stop). Never joined; lines are dropped while it is stuck.
    let (status_tx, status_rx) = bounded::<String>(4);
    std::thread::spawn(move || {
        for l in status_rx {
            let _ = writeln!(io::stdout().lock(), "{l}"); // a closed stdout must not kill the recording
        }
    });
    let reason = main_loop(&o, &sensors, &stop, &writer, &tx, &ev_tx, &status_tx, livox_events.as_ref(), &bytes);
    drop(status_tx);

    // Stop order: sensors (join), forward their last events, close the channel, drain it in the writer, finish.
    for s in sensors.iter_mut() {
        s.stop();
    }
    if let Some(rx) = &livox_events {
        rx.try_iter().for_each(|e| drop(ev_tx.send(e)));
    }
    drop(tx);
    drop(ev_tx);
    let Ok((mut w, written)) = writer.join() else {
        eprintln!("rigd: writer thread panicked; session left unfinished (data up to the last flush is readable)");
        return Ok(EXIT_OTHER);
    };
    // Force the final flush here so a failure decides the stop reason (finish would write "user" regardless).
    let flushed = written.and_then(|_| w.tick(Instant::now() + Duration::from_secs(1)));
    let reason = match flushed {
        Ok(()) => reason,
        Err(e) => {
            eprintln!("rigd: write failed: {e}");
            w.session.notes = format!("write failed: {e}");
            io_stop_reason(&e)
        }
    };
    let ok = finish(w, reason);
    Ok(final_exit(reason, ok))
}

/// After a write error `finish` fails too (poisoned stream) but has still written `session.json`:
/// keep the reason's code; only a clean stop whose finish failed becomes `EXIT_OTHER`.
fn final_exit(reason: &str, finish_ok: bool) -> i32 {
    match exit_code(reason) {
        EXIT_OK if !finish_ok => EXIT_OTHER,
        c => c,
    }
}

fn io_stop_reason(e: &io::Error) -> &'static str {
    if e.raw_os_error() == Some(nix::libc::ENOSPC) {
        "disk_full"
    } else {
        "error"
    }
}

fn exit_code(reason: &str) -> i32 {
    match reason {
        "user" | "duration" => EXIT_OK,
        "disk_full" => EXIT_DISK_FULL,
        _ => EXIT_OTHER,
    }
}

/// `finish` always writes `session.json`; false if anything in it failed.
fn finish(w: SessionWriter, reason: &str) -> bool {
    match w.finish(reason, Utc::now()) {
        Ok(dir) => {
            eprintln!("rigd: session {} closed ({reason})", dir.display());
            true
        }
        Err(e) => {
            eprintln!("rigd: finishing session ({reason}) failed: {e}");
            false
        }
    }
}

/// Set PTP clock, sync angle 0 and UDP sequence numbers. Failures are recorded, never fatal.
fn configure_hesai(cgi: &HesaiCgi) -> Value {
    let mut out = json!({});
    let mut errors: Vec<String> = Vec::new();
    match cgi.lidar_config() {
        Ok(v) => out["config_before"] = v,
        Err(e) => errors.push(format!("config_before: {e:#}")),
    }
    let steps = [
        ("clock_source_ptp", cgi.set_clock_source_ptp()),
        ("sync_angle", cgi.set_sync_angle(true, 0)),
        ("udp_sequence", cgi.set_udp_sequence(true)),
    ];
    for (name, r) in steps {
        if let Err(e) = r {
            errors.push(format!("{name}: {e:#}"));
        }
    }
    match cgi.lidar_config() {
        Ok(v) => out["config_after"] = v,
        Err(e) => errors.push(format!("config_after: {e:#}")),
    }
    if !errors.is_empty() {
        eprintln!("rigd: hesai configure: {}", errors.join("; "));
    }
    out["configure_errors"] = json!(errors);
    out
}

/// Sensor metadata, side files and empty streams; then rewrites `session.json` so a crash keeps them.
fn setup_session(w: &mut SessionWriter, sensors: &[Box<dyn Sensor>], hesai_extra: &Value) -> io::Result<()> {
    w.session.app_version = env!("CARGO_PKG_VERSION").into();
    w.session.clock_source = "pc_ptp".into();
    for s in sensors {
        let m = session_meta(s.meta(), hesai_extra);
        if m.id == "hesai" {
            if let Some(csv) = m.settings["correction_csv"].as_str() {
                w.write_file("hesai_correction.dat", csv.as_bytes())?;
            }
            w.write_file("hesai_lidar_config.json", &serde_json::to_vec_pretty(&m.settings["lidar_config"])?)?;
        }
        for (name, kind, _) in STREAMS.iter().filter(|st| m.streams.iter().any(|n| n == st.0)) {
            w.stream(name, *kind)?;
        }
        w.session.sensors.push(m);
    }
    let cal = std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config/rigcapture/calibration.json"));
    match cal.and_then(|p| std::fs::read(p).ok()) {
        Some(bytes) => {
            w.write_file("calibration.json", &bytes)?;
            w.session.calibration = serde_json::from_slice(&bytes).ok();
            if w.session.calibration.is_none() {
                w.session.notes = "calibration.json copied but is not valid JSON".into();
            }
        }
        None => {
            w.write_file("calibration.json", b"null")?;
            w.session.calibration = None;
        }
    }
    w.write_session()
}

/// `meta()` as recorded in `session.json`: the Hesai gets the configure results merged in, and `streams`
/// names the `.rpk` streams rigd writes for the sensor (rig-sensors reports packet kinds such as
/// `hesai_point` / `livox_point`, which are not file names).
fn session_meta(mut m: SensorMeta, hesai_extra: &Value) -> SensorMeta {
    let kinds: &[u8] = if m.id == "hesai" {
        for (k, v) in hesai_extra.as_object().into_iter().flatten() {
            m.settings[k] = v.clone();
        }
        &[0]
    } else {
        &[1, 2]
    };
    m.streams = STREAMS.iter().filter(|s| kinds.contains(&s.1)).map(|s| s.0.to_string()).collect();
    m
}

/// Owns the session: writes every packet, forwards events, flushes every 500 ms. Returns on the first
/// write error (dropping `rx` unblocks the sensors) or once every sender is gone and the channel drained.
fn writer_loop(mut w: SessionWriter, rx: Receiver<RawPacket>, ev: Receiver<Value>, bytes: Arc<AtomicU64>) -> (SessionWriter, io::Result<()>) {
    // A panic still hands the writer back, so `finish` records stop_reason "error".
    let r = std::panic::catch_unwind(AssertUnwindSafe(|| -> io::Result<()> {
        loop {
            match rx.recv_timeout(TICK) {
                Ok(p) => {
                    let name = STREAMS.iter().find(|s| s.1 == p.kind).map_or_else(|| format!("kind{}", p.kind), |s| s.0.to_string());
                    let h = RecHeader { host_rx_ns: p.host_rx_ns, sensor_ts_ns: p.sensor_ts_ns, sync: p.sync, kind: p.kind, len: 0 };
                    w.stream(&name, p.kind)?.append(h, &p.payload)?;
                    bytes.fetch_add(20 + p.payload.len() as u64, Relaxed);
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            for e in ev.try_iter() {
                w.event(e)?;
            }
            w.tick(Instant::now())?;
        }
        for e in ev.try_iter() {
            w.event(e)?;
        }
        Ok(())
    }))
    .unwrap_or_else(|_| Err(io::Error::other("writer panicked")));
    (w, r)
}

/// Per-sensor outage detector over sampled `last_rx_ns`.
#[derive(Default)]
struct Dropout {
    /// `last_rx_ns` when the open dropout began.
    open: Option<u64>,
}

impl Dropout {
    /// `stalled`: the sensor was blocked on a full channel recently, so a quiet `last_rx_ns` is our backlog, not an outage.
    fn update(&mut self, sensor: &str, now_ns: u64, last_rx_ns: u64, stalled: bool) -> Option<Value> {
        match self.open {
            None if last_rx_ns != 0 && !stalled && now_ns.saturating_sub(last_rx_ns) > DROPOUT_NS => {
                self.open = Some(last_rx_ns);
                Some(json!({"event": "dropout_start", "sensor": sensor, "host_ns": last_rx_ns}))
            }
            // ponytail: gap is measured to the newest packet at the 50 ms sample, so it can read up to 50 ms long.
            Some(start) if last_rx_ns != start => {
                self.open = None;
                let gap_ms = last_rx_ns.saturating_sub(start) as f64 / 1e6;
                Some(json!({"event": "dropout_end", "sensor": sensor, "host_ns": last_rx_ns, "gap_ms": gap_ms}))
            }
            _ => None,
        }
    }

    /// At stop: an outage still open is closed with `"open": true` and its length so far.
    fn close(&mut self, sensor: &str, now_ns: u64) -> Option<Value> {
        let start = self.open.take()?;
        let gap_ms = now_ns.saturating_sub(start) as f64 / 1e6;
        Some(json!({"event": "dropout_end", "sensor": sensor, "host_ns": now_ns, "gap_ms": gap_ms, "open": true}))
    }
}

fn sync_name(s: &SyncState) -> &'static str {
    match s {
        SyncState::Unknown => "unknown",
        SyncState::Unsynced => "unsynced",
        SyncState::PtpLocked { .. } => "ptp_locked",
        SyncState::PtpSynced => "ptp_synced",
    }
}

/// Seconds until `free` reaches `min_free` at the rate seen across `hist` (oldest first); None if not writing.
fn eta_full_s(hist: &VecDeque<(Instant, u64)>, free: u64, min_free: u64) -> Option<f64> {
    let (&(t0, b0), &(t1, b1)) = (hist.front()?, hist.back()?);
    let rate = b1.saturating_sub(b0) as f64 / t1.duration_since(t0).as_secs_f64();
    (rate > 0.0 && rate.is_finite()).then(|| free.saturating_sub(min_free) as f64 / rate)
}

struct Track {
    dropout: Dropout,
    stalled_ns: u64,
    /// When `stalled_ns` last grew.
    stall_seen: Option<Instant>,
    /// `stalled_ns` at the previous status line.
    stalled_ns_at_status: u64,
    sync: Option<&'static str>,
}

/// Runs until a stop condition; returns the stop reason. Writer failure returns "error" (refined by the caller).
fn main_loop(
    o: &Opts,
    sensors: &[Box<dyn Sensor>],
    stop: &AtomicBool,
    writer: &JoinHandle<(SessionWriter, io::Result<()>)>,
    tx: &Sender<RawPacket>,
    ev: &Sender<Value>,
    status: &Sender<String>,
    livox_events: Option<&Receiver<Value>>,
    bytes: &AtomicU64,
) -> &'static str {
    let t0 = Instant::now();
    let mut next_sec = t0;
    let mut tracks: Vec<Track> =
        sensors.iter().map(|_| Track { dropout: Dropout::default(), stalled_ns: 0, stall_seen: None, stalled_ns_at_status: 0, sync: None }).collect();
    let mut hist: VecDeque<(Instant, u64)> = VecDeque::new();
    let mut disk_warned = false;
    let event = |v: Value| drop(ev.send(v)); // send fails only if the writer is gone, which ends the loop
    let reason = loop {
        if stop.load(Relaxed) {
            break "user";
        }
        if o.duration.is_some_and(|d| t0.elapsed() >= Duration::from_secs(d)) {
            break "duration";
        }
        if writer.is_finished() {
            break "error";
        }
        if let Some(rx) = livox_events {
            rx.try_iter().for_each(event);
        }
        let now = Instant::now();
        let now_ns = now_ns();
        let statuses: Vec<SensorStatus> = sensors.iter().map(|s| s.status()).collect();
        for ((s, st), tr) in sensors.iter().zip(&statuses).zip(&mut tracks) {
            if st.stalled_ns > tr.stalled_ns {
                tr.stall_seen = Some(now);
            }
            tr.stalled_ns = st.stalled_ns;
            // send_blocking reports stalls in up-to-200 ms chunks, so look back a full second; a nearly
            // full channel means the writer is behind and the sensor is about to block.
            let stalled = tr.stall_seen.is_some_and(|t| now.duration_since(t) < Duration::from_secs(1)) || tx.len() >= CHANNEL_CAP * 9 / 10;
            if let Some(e) = tr.dropout.update(s.id(), now_ns, st.last_rx_ns, stalled) {
                event(e);
            }
            if s.id() == "hesai" {
                let name = sync_name(&st.sync);
                if tr.sync != Some(name) {
                    tr.sync = Some(name);
                    event(json!({"event": "sync_change", "sensor": "hesai", "state": name, "host_ns": now_ns}));
                }
            }
        }

        if now >= next_sec {
            next_sec += Duration::from_secs(1);
            let free = free_bytes(&o.root);
            let b = bytes.load(Relaxed);
            hist.push_back((now, b));
            if hist.len() > RATE_WINDOW + 1 {
                hist.pop_front();
            }
            let eta = eta_full_s(&hist, free, o.min_free_bytes);
            let status_of = |id: &str| {
                sensors.iter().position(|s| s.id() == id).map_or(Value::Null, |i| serde_json::to_value(&statuses[i]).unwrap_or(Value::Null))
            };
            let backlog = tx.len() >= CHANNEL_CAP * 9 / 10;
            let stalled = statuses.iter().zip(&mut tracks).fold(backlog, |acc, (st, tr)| {
                let grew = st.stalled_ns > tr.stalled_ns_at_status;
                tr.stalled_ns_at_status = st.stalled_ns;
                acc | grew
            });
            let line = json!({
                "t": now_ns as f64 / 1e9,
                "hesai": status_of("hesai"),
                "livox": status_of("livox"),
                "bytes": b,
                "free_bytes": free,
                "eta_full_s": eta,
                "stalled": stalled,
            });
            let _ = status.try_send(line.to_string()); // full = printer stuck: drop the line
            for (s, st) in sensors.iter().zip(&statuses) {
                if let (true, SyncState::PtpLocked { offset_ns }) = (s.id() == "hesai", st.sync) {
                    event(json!({"event": "ptp_offset", "sensor": "hesai", "offset_ns": offset_ns, "host_ns": now_ns}));
                }
            }
            if free <= o.min_free_bytes {
                eprintln!("rigd: {free} bytes free (minimum {}): stopping", o.min_free_bytes);
                break "disk_full";
            }
            if let Some(eta) = eta.filter(|&e| e < DISK_WARN_S && !disk_warned) {
                disk_warned = true;
                eprintln!("rigd: disk full in about {:.0} min", eta / 60.0);
                event(json!({"event": "disk_warning", "free_bytes": free, "eta_full_s": eta, "host_ns": now_ns}));
            }
        }
        std::thread::sleep(TICK);
    };
    let now_ns = now_ns();
    for (s, tr) in sensors.iter().zip(&mut tracks) {
        if let Some(e) = tr.dropout.close(s.id(), now_ns) {
            event(e);
        }
    }
    reason
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;

    #[test]
    fn dropout_opens_after_250ms_and_closes_on_resume() {
        let mut d = Dropout::default();
        assert!(d.update("h", 1000 * MS, 0, false).is_none(), "no packets yet: no dropout");
        assert!(d.update("h", 1200 * MS, 1000 * MS, false).is_none());
        assert!(d.update("h", 1300 * MS, 1000 * MS, true).is_none(), "stalled: our backlog, not an outage");
        let e = d.update("h", 1300 * MS, 1000 * MS, false).unwrap();
        assert_eq!((e["event"].as_str(), e["host_ns"].as_u64()), (Some("dropout_start"), Some(1000 * MS)));
        assert!(d.update("h", 1900 * MS, 1000 * MS, false).is_none(), "start emitted once");
        let e = d.update("h", 2000 * MS, 1800 * MS, false).unwrap();
        assert_eq!((e["event"].as_str(), e["gap_ms"].as_f64()), (Some("dropout_end"), Some(800.0)));
        assert!(d.update("h", 2010 * MS, 2000 * MS, false).is_none());
        assert!(d.close("h", 2020 * MS).is_none(), "nothing open");
        d.update("h", 2300 * MS, 2000 * MS, false).unwrap();
        let e = d.close("h", 2500 * MS).unwrap();
        assert_eq!((e["event"].as_str(), e["open"].as_bool(), e["gap_ms"].as_f64()), (Some("dropout_end"), Some(true), Some(500.0)));
        assert!(d.close("h", 2600 * MS).is_none(), "closed once");
    }

    #[test]
    fn session_meta_uses_file_stream_names() {
        let live = |id: &str, streams: &[&str]| SensorMeta {
            id: id.into(),
            model: "m".into(),
            ip: "1.2.3.4".into(),
            firmware: None,
            settings: json!({"lidar_config": {"a": 1}}),
            streams: streams.iter().map(|s| s.to_string()).collect(),
        };
        let extra = json!({"config_before": 1, "configure_errors": []});
        let h = session_meta(live("hesai", &["hesai_point"]), &extra);
        assert_eq!(h.streams, ["hesai"]);
        assert_eq!((h.settings["config_before"].as_i64(), h.settings["lidar_config"]["a"].as_i64()), (Some(1), Some(1)));
        let l = session_meta(live("livox", &["livox_point", "livox_imu"]), &extra);
        assert_eq!(l.streams, ["livox_points", "livox_imu"]);
        assert!(l.settings.get("config_before").is_none(), "hesai configure results only on the hesai");
    }

    #[test]
    fn exit_code_survives_failed_finish() {
        assert_eq!(final_exit("disk_full", false), EXIT_DISK_FULL);
        assert_eq!(final_exit("disk_full", true), EXIT_DISK_FULL);
        assert_eq!(final_exit("error", false), EXIT_OTHER);
        assert_eq!(final_exit("user", true), EXIT_OK);
        assert_eq!(final_exit("duration", false), EXIT_OTHER);
    }

    #[test]
    fn eta_uses_window_rate() {
        let t = Instant::now();
        let mut h = VecDeque::new();
        assert_eq!(eta_full_s(&h, 10, 0), None);
        h.push_back((t, 0));
        h.push_back((t + Duration::from_secs(10), 1000));
        assert_eq!(eta_full_s(&h, 3000, 2000), Some(10.0));
        h.push_back((t + Duration::from_secs(11), 1000));
        h.pop_front();
        assert_eq!(eta_full_s(&h, 3000, 2000), None, "no writes in window");
    }
}
