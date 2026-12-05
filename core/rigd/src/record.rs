//! `rigd record` and `rigd preview`: start sensors, write a session (record only), report status,
//! feed the live tap, stop cleanly.
use crate::disk::free_bytes;
use crate::ports::busy_report;
use crate::replay::{now_ns, ReplaySensor};
use crate::status::{write_atomic, RunFiles};
use crate::tap::Tap;
use crate::zed::{self, ZedChild, ZedSpec};
use anyhow::{bail, Context, Result};
use chrono::Utc;
use crossbeam_channel::{bounded, unbounded, Receiver, RecvTimeoutError, Sender};
use rig_rec::{stream_by_kind, RecHeader, SensorMeta, SessionWriter, KIND_HESAI, KIND_LIVOX_IMU, KIND_LIVOX_POINTS};
use rig_sensors::livox::{discover, DISCOVERY_PORT};
use rig_sensors::{Hesai, HesaiCgi, Livox, RawPacket, Sbg, Sensor, SensorStatus, SyncState};
use serde_json::{json, Value};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::fmt::Display;
use std::io::{self, Write};
use std::net::{Ipv4Addr, UdpSocket};
use std::panic::AssertUnwindSafe;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

pub const EXIT_OK: i32 = 0;
pub const EXIT_OTHER: i32 = 1;
pub const EXIT_PORT_BUSY: i32 = 2;
pub const EXIT_DISK_FULL: i32 = 3;
pub const EXIT_SENSOR: i32 = 4;

const HESAI_PTC_PORT: u16 = 9347;
const LIVOX_CMD_PORT: u16 = 56100;
const LIVOX_HOST_CMD_PORT: u16 = 56101;
const CHANNEL_CAP: usize = 65536;
const TICK: Duration = Duration::from_millis(50);
const DROPOUT_NS: u64 = 250_000_000;
/// Extra time a sensor gets after the recording starts before "never received" counts as a dropout.
const FIRST_PACKET_GRACE_NS: u64 = 1_000_000_000;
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
    /// Stop as disk full at or below this many free bytes.
    #[arg(long, hide = true, default_value_t = 2_000_000_000)]
    pub min_free_bytes: u64,
    #[command(flatten)]
    pub live: Live,
}

/// Sensor, status and tap options shared by `record` and `preview`.
#[derive(clap::Args, Debug)]
pub struct Live {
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
    #[arg(long)]
    pub no_sbg: bool,
    /// Streams to record, comma separated (default all): hesai, livox_points, livox_imu, sbg, and
    /// zed_<serial>_imu / zed_<serial>_frame for a `--zed` camera. A sensor is opened if any of its streams is
    /// listed; the other streams of an opened lidar are not written (a ZED always writes both).
    #[arg(long, value_delimiter = ',', value_parser = parse_stream)]
    pub streams: Option<Vec<String>>,
    /// SBG serial port (default: /dev/lynx-sbg when it exists, else the first FTDI/CP210x/CH340 ttyUSB* or ttyACM* showing sbgECom frames, FTDI first; ports another /dev/lynx-* names are skipped).
    #[arg(long)]
    pub sbg_port: Option<PathBuf>,
    /// Set the SBG outputs on connect (IMU 200 Hz, EKF quaternion 50 Hz; RAM only, never saved). `--sbg-config false` keeps what it streams.
    #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
    pub sbg_config: bool,
    /// ZED camera to run, SERIAL:RESOLUTION:FPS (repeatable), e.g. 32957407:HD720:30: rigd supervises one `lynx-zed`
    /// process per camera; a recording gets its SVO2 and its zed_<serial>_imu / zed_<serial>_frame streams.
    #[arg(long = "zed", value_parser = zed::parse_spec)]
    pub zed: Vec<ZedSpec>,
    /// Interpreter that can `import pyzed` (default: $LYNX_ZED_PYTHON, else /usr/bin/python3).
    #[arg(long)]
    pub zed_python: Option<PathBuf>,
    /// Directory holding the `lynx_recorder` package, put on the child's PYTHONPATH (default: $LYNX_APP_DIR, else found
    /// from rigd's own location).
    #[arg(long)]
    pub zed_app_dir: Option<PathBuf>,
    /// Do not set PTP clock, sync angle and UDP sequence on the Hesai.
    #[arg(long)]
    pub no_configure: bool,
    /// The rigd this one follows (the preview before a recording) reported the Hesai PTP-locked: its lock counts as
    /// held from the first PTP status that agrees, instead of after 5 s of good statuses.
    #[arg(long)]
    pub hesai_was_locked: bool,
    /// Send every packet, lossy and non-blocking, as a datagram to this Unix socket (bound by the reader).
    #[arg(long)]
    pub tap: Option<PathBuf>,
    /// Write the status JSON here every second (atomically); removed at exit.
    #[arg(long)]
    pub status_file: Option<PathBuf>,
    /// Write rigd's pid here at start; removed at exit.
    #[arg(long)]
    pub pid_file: Option<PathBuf>,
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
    /// Test hook: seconds to wait before starting the replay sensors (holds the `starting` state).
    #[arg(long, hide = true, default_value_t = 0.0)]
    pub replay_start_delay: f64,
}

const SELECTABLE: [&str; 4] = ["hesai", "livox_points", "livox_imu", "sbg"];

fn parse_stream(s: &str) -> Result<String, String> {
    if SELECTABLE.contains(&s) || zed::stream_serial(s).is_some() {
        Ok(s.to_string())
    } else {
        Err(format!("unknown stream {s:?}; rigd can record: {}, zed_<serial>_imu, zed_<serial>_frame", SELECTABLE.join(", ")))
    }
}

impl Live {
    /// Is stream `name` selected (`--streams`, default all)?
    fn wants(&self, name: &str) -> bool {
        self.streams.as_ref().is_none_or(|l| l.iter().any(|n| n == name))
    }

    fn hesai_on(&self) -> bool {
        !self.no_hesai && self.wants("hesai")
    }

    fn livox_on(&self) -> bool {
        !self.no_livox && (self.wants("livox_points") || self.wants("livox_imu"))
    }

    /// Never with a replay source: tests must not open (and configure) a real SBG on this machine.
    fn sbg_on(&self) -> bool {
        !self.no_sbg && self.replay_pcap.is_none() && self.wants("sbg")
    }

    /// The `--zed` cameras with a selected stream.
    fn zeds_on(&self) -> Vec<ZedSpec> {
        self.zed.iter().filter(|z| self.wants(&format!("{}_imu", z.base())) || self.wants(&format!("{}_frame", z.base()))).cloned().collect()
    }
}

/// `rigd record`.
pub fn run(o: Opts) -> i32 {
    run_live(&o.live, Some(&o))
}

/// `rigd preview`: the sensors, status and tap of a recording, with no session and no disk writes
/// besides the status and pid files.
pub fn preview(l: Live) -> i32 {
    run_live(&l, None)
}

fn run_live(l: &Live, rec: Option<&Opts>) -> i32 {
    // First thing: a SIGINT from the UI right after launch must set the flag, never kill us before the first status.
    let stop = Arc::new(AtomicBool::new(false));
    for sig in [signal_hook::consts::SIGINT, signal_hook::consts::SIGTERM] {
        if let Err(e) = signal_hook::flag::register(sig, stop.clone()) {
            diag(format_args!("signal handler: {e}"));
            return EXIT_OTHER;
        }
    }
    let mut files = RunFiles::new(l.pid_file.clone(), l.status_file.clone(), if rec.is_some() { "record" } else { "preview" });
    let code = match record(l, rec, &files, stop) {
        Ok(code) => code,
        Err(e) => {
            diag(format_args!("{e:#}"));
            EXIT_OTHER
        }
    };
    if code != EXIT_OK {
        let recent = RECENT_DIAGS.lock().unwrap_or_else(|e| e.into_inner());
        files.fail(code, &recent.iter().cloned().collect::<Vec<_>>().join("; "));
    }
    drop(files); // removes our pid file, and our status file unless the run failed
    code
}

const RECENT_DIAG_LINES: usize = 8;
/// The latest diagnostics: the `error` of a failed status.
static RECENT_DIAGS: Mutex<VecDeque<String>> = Mutex::new(VecDeque::new());

/// Every rigd diagnostic goes here. A closed or broken stderr must never stop a recording, so write
/// errors are ignored (`eprintln!` would panic).
pub(crate) fn diag(msg: impl Display) {
    let msg = msg.to_string();
    let _ = writeln!(io::stderr().lock(), "rigd: {msg}");
    let mut r = RECENT_DIAGS.lock().unwrap_or_else(|e| e.into_inner());
    if r.len() == RECENT_DIAG_LINES {
        r.pop_front();
    }
    r.push_back(msg);
}

/// Record that sensor `id` is not running and why (status `skipped_sensors`, and the log).
fn skip(skipped: &mut Vec<(String, String)>, id: &str, why: impl Display) {
    let why = why.to_string();
    diag(format_args!("{id} skipped: {why}"));
    skipped.push((id.to_string(), why));
}

/// UDP port the data of record `kind` arrives on.
fn data_port(kind: u8) -> u16 {
    stream_by_kind(kind).and_then(|s| s.port).expect("known UDP kind")
}

/// `rec` None is preview: no session, nothing written but the status file.
fn record(o: &Live, rec: Option<&Opts>, files: &RunFiles, stop: Arc<AtomicBool>) -> Result<i32> {
    let zed_specs = o.zeds_on();
    if !o.hesai_on() && !o.livox_on() && !o.sbg_on() && zed_specs.is_empty() {
        bail!("no sensor to run (--no-hesai, --no-livox, --no-sbg, --zed and --streams leave nothing)");
    }
    let tap_dropped = Arc::new(AtomicU64::new(0));
    let tap = match &o.tap {
        Some(p) => Some(Tap::spawn(p.clone(), tap_dropped.clone()).context("tap socket")?),
        None => None,
    };

    let mut sensors: Vec<Box<dyn Sensor>> = Vec::new();
    let mut skipped: Vec<(String, String)> = Vec::new(); // (sensor id, why) for sensors that did not come up
    let mut hesai_extra = json!({});
    let mut livox_events: Option<Receiver<Value>> = None;
    if let Some(pcap) = &o.replay_pcap {
        let corr = match &o.replay_correction {
            Some(p) => Some(std::fs::read_to_string(p).with_context(|| format!("read {p:?}"))?),
            None => None,
        };
        if o.hesai_on() {
            sensors.push(Box::new(ReplaySensor::new("hesai", pcap.clone(), o.replay_loop, o.replay_rate, corr)));
        }
        if o.livox_on() {
            sensors.push(Box::new(ReplaySensor::new("livox", pcap.clone(), o.replay_loop, o.replay_rate, None)));
        }
        std::thread::sleep(Duration::from_secs_f64(o.replay_start_delay.max(0.0)));
    } else {
        // The Livox is told to stream to --host-ip: if no interface has it, nothing would ever arrive.
        if o.livox_on() {
            if let Err(e) = UdpSocket::bind((o.host_ip, 0)) {
                skip(&mut skipped, "livox", format_args!("--host-ip {} is not an address of this machine ({e}); add it to the rig interface or pass the right --host-ip", o.host_ip));
            }
        }
        let mut ports = Vec::new();
        if o.hesai_on() {
            ports.push(data_port(KIND_HESAI));
        }
        if o.livox_on() {
            ports.extend([DISCOVERY_PORT, data_port(KIND_LIVOX_POINTS), data_port(KIND_LIVOX_IMU), LIVOX_HOST_CMD_PORT]);
        }
        let busy = busy_report(&ports);
        if !busy.is_empty() {
            for l in busy {
                diag(l);
            }
            return Ok(EXIT_PORT_BUSY);
        }
        // One quick TCP probe of the PTC port first: a switched-off Hesai would otherwise cost ~20 s of CGI timeouts.
        if o.hesai_on() {
            let ptc = std::net::SocketAddr::from((o.hesai_ip, HESAI_PTC_PORT));
            if let Err(e) = std::net::TcpStream::connect_timeout(&ptc, Duration::from_millis(1500)) {
                skip(&mut skipped, "hesai", format_args!("hesai {} does not answer on PTC {HESAI_PTC_PORT} ({e}): switched off or unplugged?", o.hesai_ip));
            }
        }
        if o.hesai_on() && !skipped.iter().any(|(id, _)| id == "hesai") {
            let base = format!("http://{}", o.hesai_ip);
            if !o.no_configure {
                hesai_extra = configure_hesai(&HesaiCgi::new(base.clone()));
            }
            sensors.push(Box::new(Hesai::new(o.hesai_ip, data_port(KIND_HESAI), HESAI_PTC_PORT, base).with_carried_lock(o.hesai_was_locked)));
        }
        if o.livox_on() && !skipped.iter().any(|(id, _)| id == "livox") {
            match discover(o.host_ip, Some(o.livox_ip), Duration::from_secs(2)) {
                Err(e) => skip(&mut skipped, "livox", format_args!("livox discovery failed: {e:#}")),
                Ok(found) => match found.into_iter().find(|(ip, info)| *ip == o.livox_ip || info.ip == o.livox_ip) {
                    None => skip(&mut skipped, "livox", format_args!("livox {} not found by discovery", o.livox_ip)),
                    Some((_, info)) => {
                        let (points, imu) = (data_port(KIND_LIVOX_POINTS), data_port(KIND_LIVOX_IMU));
                        let l = Livox::new(o.livox_ip, o.host_ip, LIVOX_CMD_PORT, LIVOX_HOST_CMD_PORT, points, imu).with_info(info);
                        livox_events = Some(l.events());
                        sensors.push(Box::new(l));
                    }
                },
            }
        }
        if o.sbg_on() {
            // Fail-soft: no SBG is a "not connected" status, never a failed start.
            sensors.push(Box::new(Sbg::new(o.sbg_port.clone(), o.sbg_config)));
        }
    }

    // After the port check: a rigd refused for a busy port must not take over the running one's pid file.
    files.write_pid().with_context(|| format!("pid file {:?}", o.pid_file))?;
    if stop.load(Relaxed) {
        diag("interrupted during setup; nothing started");
        return Ok(EXIT_OK);
    }
    // Start before creating the session: a failed start leaves no folder; packets wait in the channel.
    let (tx, rx) = bounded::<RawPacket>(CHANNEL_CAP);
    // Fail-soft per sensor: one that does not answer (e.g. a lidar switched off) is skipped and reported, so the
    // others (SBG, cameras, the other lidar) still run. Only when nothing at all is left does rigd fail.
    let mut started_sensors = Vec::new();
    for mut s in sensors.drain(..) {
        match s.start(tx.clone()) {
            Ok(()) => started_sensors.push(s),
            Err(e) => skip(&mut skipped, &s.id().to_string(), format_args!("{} start failed: {e:#}", s.id())),
        }
    }
    let mut sensors = started_sensors;
    if !skipped.is_empty() {
        files.note("skipped_sensors", json!(skipped.iter().map(|(id, why)| json!({"sensor": id, "reason": why})).collect::<Vec<_>>()));
    }
    if sensors.is_empty() && zed_specs.is_empty() {
        diag("no sensor started");
        return Ok(EXIT_SENSOR);
    }
    if stop.load(Relaxed) {
        diag("interrupted during startup; nothing recorded");
        return Ok(EXIT_OK);
    }
    let hesai_correction = write_correction(files, &sensors);

    let started = Utc::now();
    let mut session = None;
    if let Some(r) = rec {
        std::fs::create_dir_all(&r.root).with_context(|| format!("create {:?}", r.root))?;
        let mut w = SessionWriter::create(&r.root, &r.name, started).with_context(|| format!("create session in {:?}", r.root))?;
        if let Err(e) = setup_session(&mut w, o, &sensors, &hesai_extra, &zed_specs) {
            drop(sensors);
            w.session.notes = format!("setup failed: {e}");
            let reason = io_stop_reason(&e);
            diag(format_args!("session setup failed: {e}"));
            files.note("stop_reason", json!(reason));
            let ok = finish(w, reason);
            return Ok(final_exit(reason, ok));
        }
        session = Some(w);
    }
    // The folder SessionWriter::create made (it has no accessor): `<root>/<UTC start>_<name>`.
    let session_dir = rec.map(|r| r.root.join(format!("{}_{}", started.format("%Y-%m-%d_%H-%M-%S"), r.name)));
    files.note("session_dir", json!(session_dir));
    // After the session folder exists (record mode writes into it). Dropping `zeds` on any early return stops them.
    let zeds = RefCell::new(start_zeds(o, &zed_specs, session_dir.as_deref()));
    let meta = json!({
        "pid": std::process::id(),
        "mode": if rec.is_some() { "record" } else { "preview" },
        "session_dir": session_dir,
        "started_utc": started.to_rfc3339_opts(chrono::SecondsFormat::Millis, true),
        "state": "running",
        "hesai_correction": hesai_correction,
        "skipped_sensors": skipped.iter().map(|(id, why)| json!({"sensor": id, "reason": why})).collect::<Vec<_>>(),
    });

    let bytes = Arc::new(AtomicU64::new(0));
    let tap_sndbuf = tap.as_ref().map(|t| t.sndbuf);
    let (ev_tx, ev_rx) = unbounded::<Value>();
    let writer = {
        let bytes = bytes.clone();
        let kinds: Vec<u8> = rig_rec::STREAMS.iter().filter(|s| o.wants(s.name)).map(|s| s.kind).collect();
        std::thread::spawn(move || writer_loop(session, rx, ev_rx, bytes, tap, kinds))
    };
    // Status goes through a detached printer thread: a stdout nobody reads must never stall the control
    // loop (signals, duration, disk stop). Never joined; lines are dropped while it is stuck.
    let (status_tx, status_rx) = bounded::<String>(4);
    std::thread::spawn(move || {
        for l in status_rx {
            let _ = writeln!(io::stdout().lock(), "{l}"); // a closed stdout must not kill the recording
        }
    });
    let ctx = Loop {
        o,
        files,
        rec,
        meta,
        tap_dropped: &tap_dropped,
        tap_sndbuf,
        sensors: &sensors,
        stop: &stop,
        writer: &writer,
        tx: &tx,
        ev: &ev_tx,
        status: &status_tx,
        livox_events: livox_events.as_ref(),
        bytes: &bytes,
        zeds: &zeds,
    };
    let reason = main_loop(&ctx);
    let mut stopping = ctx.meta;
    drop(status_tx);
    files.note("stop_reason", json!(reason));
    stopping["state"] = json!("stopping");
    stopping["stop_reason"] = json!(reason);
    files.write_status(&stopping.to_string());
    let mut zeds = zeds.into_inner();
    zed::stop_all(&mut zeds); // first: each closes its SVO while the lidars stop

    // Stop order: sensors (join), forward their last events, close the channel, drain it in the writer, finish.
    for s in sensors.iter_mut() {
        s.stop();
    }
    if let Some(rx) = &livox_events {
        rx.try_iter().for_each(|e| drop(ev_tx.send(e)));
    }
    drop(tx);
    drop(ev_tx);
    let Ok((w, written)) = writer.join() else {
        diag("writer thread panicked; session left unfinished (data up to the last flush is readable)");
        return Ok(EXIT_OTHER);
    };
    let Some(mut w) = w else {
        // Preview: nothing to finish.
        return Ok(match written {
            Ok(()) => exit_code(reason),
            Err(e) => {
                diag(format_args!("preview: {e}"));
                EXIT_OTHER
            }
        });
    };
    // The recording keeps its own loss figures: each sensor's counters after it stopped. Settings learnt after
    // the start (the SBG's port, device serial and output config) are refreshed too.
    for s in &sensors {
        if let Some(m) = w.session.sensors.iter_mut().find(|m| m.id == s.id()) {
            let fresh = s.meta();
            m.firmware = m.firmware.take().or(fresh.firmware);
            if m.ip.is_empty() {
                m.ip = fresh.ip;
            }
            for (k, v) in fresh.settings.as_object().into_iter().flatten() {
                m.settings[k] = v.clone();
            }
            m.settings["final_status"] = serde_json::to_value(s.status()).unwrap_or(Value::Null);
            if let Some(d) = s.detail() {
                m.settings["final_detail"] = d;
            }
        }
    }
    if let Some(dir) = &session_dir {
        for z in &zeds {
            let (streams, svos) = zed::collect_files(z, dir, |n, k| w.add_external_stream(n, k));
            let st = z.status();
            if let Some(m) = w.session.sensors.iter_mut().find(|m| m.id == z.spec.base()) {
                m.streams = streams;
                m.firmware = st["fw"].as_u64().map(|f| f.to_string()).or_else(|| st["fw"].as_str().map(str::to_string));
                if let Some(model) = st["model"].as_str() {
                    m.model = model.into();
                }
                m.settings["svo2"] = json!(svos.first());
                m.settings["svo2_parts"] = json!(svos);
                m.settings["final_status"] = st;
            }
        }
    }
    // Force the final flush here so a failure decides the stop reason (finish would write "user" regardless).
    let flushed = written.and_then(|_| w.tick(Instant::now() + Duration::from_secs(1)));
    let reason = match flushed {
        Ok(()) => reason,
        Err(e) => {
            diag(format_args!("write failed: {e}"));
            w.session.notes = format!("write failed: {e}");
            io_stop_reason(&e)
        }
    };
    files.note("stop_reason", json!(reason));
    let ok = finish(w, reason);
    Ok(final_exit(reason, ok))
}

/// The per-sensor `sensors` entry of a status line: what the Devices screen shows, from `meta()` (null = not known yet).
/// Codes are passed through as the sensor reports them; `spin_rpm` is only known for the code seen on a 10 Hz Pandar40P.
fn sensor_info(m: &SensorMeta) -> Value {
    let s = &m.settings;
    if m.id == "hesai" {
        let body = if s["config_after"]["Body"].is_object() { &s["config_after"]["Body"] } else { &s["lidar_config"]["Body"] };
        let spin = body["SpinSpeed"].clone();
        let spin_rpm = (spin.as_str() == Some("2")).then_some(600);
        json!({"model": m.model, "ip": m.ip, "firmware": m.firmware, "spin_code": spin, "spin_rpm": spin_rpm,
               "clock_source": body["ClockSource"], "return_mode": body["ReturnMode"]})
    } else if m.id == "sbg" {
        json!({"model": m.model, "port": s["port"], "baud": s["baud"], "firmware": m.firmware, "adapter_serial": s["adapter"]["serial"], "device_serial": s["device_serial"]})
    } else {
        json!({"model": m.model, "ip": m.ip, "serial": s["discovery"]["serial"], "fw_type": s["fw_type"]})
    }
}

/// With `--status-file`: the started Hesai's correction CSV to `hesai_correction.csv` beside it, for a
/// live viewer. Returns its path, None without a Hesai, a status file or a correction.
fn write_correction(files: &RunFiles, sensors: &[Box<dyn Sensor>]) -> Option<PathBuf> {
    let path = files.correction_path()?;
    let meta = sensors.iter().find(|s| s.id() == "hesai")?.meta();
    let csv = meta.settings["correction_csv"].as_str()?;
    match write_atomic(&path, csv.as_bytes()) {
        Ok(()) => Some(path),
        Err(e) => {
            diag(format_args!("hesai correction {path:?}: {e}"));
            None
        }
    }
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
            diag(format_args!("session {} closed ({reason})", dir.display()));
            true
        }
        Err(e) => {
            diag(format_args!("finishing session ({reason}) failed: {e}"));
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
        diag(format_args!("hesai configure: {}", errors.join("; ")));
    }
    out["configure_errors"] = json!(errors);
    out
}

/// The started `lynx-zed` children; none if no interpreter or app dir can be found for them (reported).
fn start_zeds(o: &Live, specs: &[ZedSpec], session_dir: Option<&std::path::Path>) -> Vec<ZedChild> {
    if specs.is_empty() {
        return vec![];
    }
    let python = o.zed_python.clone().or_else(|| std::env::var_os("LYNX_ZED_PYTHON").filter(|p| !p.is_empty()).map(PathBuf::from));
    let python = python.unwrap_or_else(|| "/usr/bin/python3".into());
    let app_dir = o.zed_app_dir.clone().or_else(zed::default_app_dir);
    if app_dir.is_none() {
        diag("lynx_recorder package not found for lynx-zed (pass --zed-app-dir or set LYNX_APP_DIR); trying the interpreter's own path");
    }
    specs.iter().map(|s| ZedChild::start(s.clone(), python.clone(), app_dir.clone(), session_dir.map(PathBuf::from))).collect()
}

/// Sensor metadata, side files and empty streams; then rewrites `session.json` so a crash keeps them.
/// A ZED is listed as a sensor `zed_<serial>` now; its streams and SVO2 are filled in when it stops.
fn setup_session(w: &mut SessionWriter, o: &Live, sensors: &[Box<dyn Sensor>], hesai_extra: &Value, zeds: &[ZedSpec]) -> io::Result<()> {
    w.session.app_version = env!("CARGO_PKG_VERSION").into();
    w.session.clock_source = "pc_ptp".into();
    for s in sensors {
        let mut m = with_configure_results(s.meta(), hesai_extra);
        m.streams.retain(|n| o.wants(n));
        if m.id == "hesai" {
            if let Some(csv) = m.settings["correction_csv"].as_str() {
                w.write_file("hesai_correction.dat", csv.as_bytes())?;
            }
            w.write_file("hesai_lidar_config.json", &serde_json::to_vec_pretty(&m.settings["lidar_config"])?)?;
        }
        for st in m.streams.iter().filter_map(|n| rig_rec::stream_by_name(n)) {
            w.stream(st.name, st.kind)?;
        }
        w.session.sensors.push(m);
    }
    for z in zeds {
        let b = z.base();
        w.session.sensors.push(SensorMeta {
            id: b.clone(),
            model: "ZED 2i".into(),
            ip: String::new(),
            firmware: None,
            settings: json!({"serial": z.serial, "resolution": z.resolution, "fps": z.fps, "svo2": format!("{b}.svo2"),
                             "clock": "host CLOCK_REALTIME (SDK-synthesised image and IMU timestamps)"}),
            streams: vec![format!("{b}_imu"), format!("{b}_frame")],
        });
    }
    let cal = calibration_path(std::env::var_os("XDG_CONFIG_HOME"), std::env::var_os("HOME"));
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

/// The app's `calibration.json`: `$XDG_CONFIG_HOME/lynx-recorder/` (when set and non-empty), else `$HOME/.config/lynx-recorder/`.
fn calibration_path(xdg: Option<std::ffi::OsString>, home: Option<std::ffi::OsString>) -> Option<PathBuf> {
    let base = match xdg.filter(|x| !x.is_empty()) {
        Some(x) => PathBuf::from(x),
        None => PathBuf::from(home?).join(".config"),
    };
    Some(base.join("lynx-recorder/calibration.json"))
}

/// `meta()` as recorded in `session.json`: the Hesai gets the configure results merged into `settings`.
fn with_configure_results(mut m: SensorMeta, hesai_extra: &Value) -> SensorMeta {
    if m.id == "hesai" {
        for (k, v) in hesai_extra.as_object().into_iter().flatten() {
            m.settings[k] = v.clone();
        }
    }
    m
}

/// Owns the session (none in preview): writes every packet of the selected `kinds`, then hands it to the tap, forwards events,
/// flushes every 500 ms. Returns on the first write error (dropping `rx` unblocks the sensors) or once
/// every sender is gone and the channel drained. Preview still drains `rx` and `ev`, so sensors never
/// block and events don't pile up.
fn writer_loop(
    mut w: Option<SessionWriter>,
    rx: Receiver<RawPacket>,
    ev: Receiver<Value>,
    bytes: Arc<AtomicU64>,
    tap: Option<Tap>,
    kinds: Vec<u8>,
) -> (Option<SessionWriter>, io::Result<()>) {
    // A panic still hands the writer back, so `finish` records stop_reason "error".
    let r = std::panic::catch_unwind(AssertUnwindSafe(|| -> io::Result<()> {
        loop {
            match rx.recv_timeout(TICK) {
                Ok(p) => {
                    if let Some(w) = w.as_mut().filter(|_| kinds.contains(&p.kind)) {
                        let name = stream_by_kind(p.kind).map_or_else(|| format!("kind{}", p.kind), |s| s.name.to_string());
                        let h = RecHeader { host_rx_ns: p.host_rx_ns, sensor_ts_ns: p.sensor_ts_ns, sync: p.sync, kind: p.kind, len: 0 };
                        w.stream(&name, p.kind)?.append(h, &p.payload)?;
                        bytes.fetch_add(20 + p.payload.len() as u64, Relaxed);
                    }
                    if let Some(t) = &tap {
                        t.send(p); // never waits
                    }
                }
                Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => break,
            }
            for e in ev.try_iter() {
                if let Some(w) = &mut w {
                    w.event(e)?;
                }
            }
            if let Some(w) = &mut w {
                w.tick(Instant::now())?;
            }
        }
        for e in ev.try_iter() {
            if let Some(w) = &mut w {
                w.event(e)?;
            }
        }
        Ok(())
    }))
    .unwrap_or_else(|_| Err(io::Error::other("writer panicked")));
    (w, r)
}

/// Per-sensor outage detector over sampled `last_rx_ns`.
struct Dropout {
    /// Recording start (host ns): the reference while the sensor has sent nothing yet.
    start_ns: u64,
    /// Reference time (last packet, or `start_ns`) when the open dropout began.
    open: Option<u64>,
}

impl Dropout {
    fn new(start_ns: u64) -> Self {
        Self { start_ns, open: None }
    }

    /// `last_rx_ns` 0 = nothing received yet: that counts as a dropout from the recording start once the
    /// first-packet grace has passed too, flagged `"never_received": true`.
    /// `stalled`: the sensor was blocked on a full channel recently, so a quiet `last_rx_ns` is our backlog, not an outage.
    fn update(&mut self, sensor: &str, now_ns: u64, last_rx_ns: u64, stalled: bool) -> Option<Value> {
        let never = last_rx_ns == 0;
        let (last, limit) = if never { (self.start_ns, DROPOUT_NS + FIRST_PACKET_GRACE_NS) } else { (last_rx_ns, DROPOUT_NS) };
        match self.open {
            None if !stalled && now_ns.saturating_sub(last) > limit => {
                self.open = Some(last);
                let mut e = json!({"event": "dropout_start", "sensor": sensor, "host_rx_ns": last});
                if never {
                    e["never_received"] = json!(true);
                }
                Some(e)
            }
            // ponytail: gap is measured to the newest packet at the 50 ms sample, so it can read up to 50 ms long.
            Some(start) if last != start => {
                self.open = None;
                let gap_ms = last.saturating_sub(start) as f64 / 1e6;
                Some(json!({"event": "dropout_end", "sensor": sensor, "host_rx_ns": last, "gap_ms": gap_ms}))
            }
            _ => None,
        }
    }

    /// At stop: an outage still open is closed with `"open": true` and its length so far.
    fn close(&mut self, sensor: &str, now_ns: u64) -> Option<Value> {
        let start = self.open.take()?;
        let gap_ms = now_ns.saturating_sub(start) as f64 / 1e6;
        Some(json!({"event": "dropout_end", "sensor": sensor, "host_rx_ns": now_ns, "gap_ms": gap_ms, "open": true}))
    }
}

/// 1 Hz `ptp_status` event from the sensor's last raw PTP reading, whatever the lock state. `state` and
/// `offset_ns` are null when there is no reading (CGI unreachable, not polled yet, or a replay source).
fn ptp_event(sensor: &str, st: &SensorStatus, now_ns: u64) -> Value {
    let (state, offset) = match &st.last_ptp {
        Some((s, o)) => (json!(s), json!(o)),
        None => (Value::Null, Value::Null),
    };
    json!({"event": "ptp_status", "sensor": sensor, "state": state, "offset_ns": offset, "host_rx_ns": now_ns})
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

/// What a dropout is detected on, with its latest receive time: each Livox stream on its own (so an
/// IMU-only outage is seen while points keep flowing), else the whole sensor.
fn rx_channels<'a>(id: &'a str, st: &SensorStatus) -> Vec<(&'a str, u64)> {
    let name = |k| stream_by_kind(k).expect("known kind").name;
    match (st.points_last_rx_ns, st.imu_last_rx_ns) {
        (Some(p), Some(i)) => vec![(name(KIND_LIVOX_POINTS), p), (name(KIND_LIVOX_IMU), i)],
        _ => vec![(id, st.last_rx_ns)],
    }
}

struct Track {
    /// One per [`rx_channels`] entry, same order.
    dropouts: Vec<Dropout>,
    stalled_ns: u64,
    /// When `stalled_ns` last grew.
    stall_seen: Option<Instant>,
    /// `stalled_ns` at the previous status line.
    stalled_ns_at_status: u64,
    sync: Option<&'static str>,
}

/// What the control loop works on.
struct Loop<'a> {
    o: &'a Live,
    files: &'a RunFiles,
    /// None in preview: no disk figures, no disk stop.
    rec: Option<&'a Opts>,
    /// `pid`, `mode`, `session_dir`, `started_utc`: merged into every status line.
    meta: Value,
    tap_dropped: &'a AtomicU64,
    /// The tap socket's granted `SO_SNDBUF` (None without `--tap`).
    tap_sndbuf: Option<usize>,
    sensors: &'a [Box<dyn Sensor>],
    stop: &'a AtomicBool,
    writer: &'a JoinHandle<(Option<SessionWriter>, io::Result<()>)>,
    tx: &'a Sender<RawPacket>,
    ev: &'a Sender<Value>,
    status: &'a Sender<String>,
    livox_events: Option<&'a Receiver<Value>>,
    bytes: &'a AtomicU64,
    zeds: &'a RefCell<Vec<ZedChild>>,
}

/// Runs until a stop condition; returns the stop reason. Writer failure returns "error" (refined by the caller).
fn main_loop(c: &Loop) -> &'static str {
    let Loop { o, files, rec, ref meta, tap_dropped, tap_sndbuf, sensors, stop, writer, tx, ev, status, livox_events, bytes, zeds } = *c;
    let t0 = Instant::now();
    let start_ns = now_ns();
    let mut next_sec = t0;
    let mut tracks: Vec<Track> = sensors
        .iter()
        .map(|s| Track {
            dropouts: rx_channels(s.id(), &s.status()).iter().map(|_| Dropout::new(start_ns)).collect(),
            stalled_ns: 0,
            stall_seen: None,
            stalled_ns_at_status: 0,
            sync: None,
        })
        .collect();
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
        zeds.borrow_mut().iter_mut().for_each(ZedChild::poll);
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
            for (d, (name, last_rx_ns)) in tr.dropouts.iter_mut().zip(rx_channels(s.id(), st)) {
                if let Some(e) = d.update(name, now_ns, last_rx_ns, stalled) {
                    event(e);
                }
            }
            if s.id() == "hesai" {
                let name = sync_name(&st.sync);
                if tr.sync != Some(name) {
                    tr.sync = Some(name);
                    event(json!({"event": "sync_change", "sensor": "hesai", "state": name, "host_rx_ns": now_ns}));
                }
            }
        }

        if now >= next_sec {
            next_sec += Duration::from_secs(1);
            let free = rec.map(|r| free_bytes(&r.root));
            let b = bytes.load(Relaxed);
            hist.push_back((now, b));
            if hist.len() > RATE_WINDOW + 1 {
                hist.pop_front();
            }
            let eta = rec.zip(free).and_then(|(r, free)| eta_full_s(&hist, free, r.min_free_bytes));
            let status_of = |id: &str| {
                let Some(i) = sensors.iter().position(|s| s.id() == id) else { return Value::Null };
                let mut v = serde_json::to_value(&statuses[i]).unwrap_or(Value::Null);
                if let (Some(o), Some(Value::Object(d))) = (v.as_object_mut(), sensors[i].detail()) {
                    o.extend(d);
                }
                v
            };
            let backlog = tx.len() >= CHANNEL_CAP * 9 / 10;
            let stalled = statuses.iter().zip(&mut tracks).fold(backlog, |acc, (st, tr)| {
                let grew = st.stalled_ns > tr.stalled_ns_at_status;
                tr.stalled_ns_at_status = st.stalled_ns;
                acc | grew
            });
            let mut line = json!({
                "t": now_ns as f64 / 1e9,
                "hesai": status_of("hesai"),
                "livox": status_of("livox"),
                "sbg": status_of("sbg"),
                "bytes": b,
                "free_bytes": free,
                "eta_full_s": eta,
                "stalled": stalled,
                "tap_dropped": tap_dropped.load(Relaxed),
                "tap_sndbuf": tap_sndbuf,
                "sensors": sensors.iter().map(|s| (s.id().to_string(), sensor_info(&s.meta()))).collect::<serde_json::Map<_, _>>(),
                "zed": zeds.borrow().iter().map(|z| (z.spec.serial.to_string(), z.status())).collect::<serde_json::Map<_, _>>(),
            });
            line.as_object_mut().expect("object").extend(meta.as_object().expect("object").clone());
            let line = line.to_string();
            // ponytail: written from this loop (a small file; no fsync), so it can't outlive the removal at exit.
            // A status file on a hung network mount would stall the loop; keep it on a local or runtime dir.
            files.write_status(&line);
            let _ = status.try_send(line); // full = printer stuck: drop the line
            for (s, st) in sensors.iter().zip(&statuses).filter(|(s, _)| s.id() == "hesai") {
                event(ptp_event(s.id(), st, now_ns));
            }
            if let (Some(r), Some(free)) = (rec, free) {
                if free <= r.min_free_bytes {
                    diag(format_args!("{free} bytes free (minimum {}): stopping", r.min_free_bytes));
                    break "disk_full";
                }
            }
            if let Some(eta) = eta.filter(|&e| e < DISK_WARN_S && !disk_warned) {
                disk_warned = true;
                diag(format_args!("disk full in about {:.0} min", eta / 60.0));
                event(json!({"event": "disk_warning", "free_bytes": free, "eta_full_s": eta, "host_rx_ns": now_ns}));
            }
        }
        std::thread::sleep(TICK);
    };
    let now_ns = now_ns();
    for (s, tr) in sensors.iter().zip(&mut tracks) {
        for (d, (name, _)) in tr.dropouts.iter_mut().zip(rx_channels(s.id(), &s.status())) {
            if let Some(e) = d.close(name, now_ns) {
                event(e);
            }
        }
    }
    reason
}

#[cfg(test)]
mod tests {
    #[test]
    fn sensor_info_reports_known_meta_and_null_for_the_rest() {
        let meta = |id: &str, settings| SensorMeta { id: id.into(), model: "m".into(), ip: "10.0.0.2".into(), firmware: Some("4.51".into()), settings, streams: vec![] };
        let h = sensor_info(&meta("hesai", json!({"lidar_config": {"Body": {"SpinSpeed": "2", "ClockSource": "1"}}, "correction_csv": "x"})));
        assert_eq!((&h["firmware"], &h["spin_rpm"], &h["spin_code"], &h["clock_source"]), (&json!("4.51"), &json!(600), &json!("2"), &json!("1")));
        assert!(h["return_mode"].is_null() && h.get("correction_csv").is_none(), "{h}");
        let l = sensor_info(&meta("livox", json!({"fw_type": 1, "discovery": {"serial": "SN1"}})));
        assert_eq!((&l["serial"], &l["fw_type"], &l["ip"]), (&json!("SN1"), &json!(1), &json!("10.0.0.2")));
        assert!(sensor_info(&meta("livox", json!({})))["serial"].is_null());
    }

    #[test]
    fn calibration_path_honours_xdg_config_home() {
        use std::ffi::OsString;
        let o = |s: &str| Some(OsString::from(s));
        assert_eq!(calibration_path(o("/x"), o("/h")), Some("/x/lynx-recorder/calibration.json".into()));
        assert_eq!(calibration_path(None, o("/h")), Some("/h/.config/lynx-recorder/calibration.json".into()));
        assert_eq!(calibration_path(o(""), o("/h")), Some("/h/.config/lynx-recorder/calibration.json".into()));
        assert_eq!(calibration_path(None, None), None);
    }

    use super::*;

    const MS: u64 = 1_000_000;

    #[test]
    fn dropout_opens_after_250ms_and_closes_on_resume() {
        let mut d = Dropout::new(900 * MS);
        assert!(d.update("h", 1000 * MS, 0, false).is_none(), "no packets yet, within the first-packet grace: no dropout");
        assert!(d.update("h", 1200 * MS, 1000 * MS, false).is_none());
        assert!(d.update("h", 1300 * MS, 1000 * MS, true).is_none(), "stalled: our backlog, not an outage");
        let e = d.update("h", 1300 * MS, 1000 * MS, false).unwrap();
        assert_eq!((e["event"].as_str(), e["host_rx_ns"].as_u64()), (Some("dropout_start"), Some(1000 * MS)));
        assert!(e.get("never_received").is_none());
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
    fn never_received_is_one_dropout_from_the_start() {
        let mut d = Dropout::new(1000 * MS);
        assert!(d.update("l", 2200 * MS, 0, false).is_none(), "within 250 ms + 1 s grace");
        assert!(d.update("l", 2300 * MS, 0, true).is_none(), "stalled");
        let e = d.update("l", 2300 * MS, 0, false).unwrap();
        assert_eq!(e, json!({"event": "dropout_start", "sensor": "l", "host_rx_ns": 1000 * MS, "never_received": true}));
        for t in 1..40 {
            assert!(d.update("l", 2300 * MS + t * 50 * MS, 0, false).is_none(), "opened once, no flapping");
        }
        let e = d.close("l", 5000 * MS).unwrap();
        assert_eq!((e["open"].as_bool(), e["gap_ms"].as_f64()), (Some(true), Some(4000.0)));
        // First packet after a never_received dropout closes it.
        let mut d = Dropout::new(1000 * MS);
        d.update("l", 2300 * MS, 0, false).unwrap();
        let e = d.update("l", 3000 * MS, 2900 * MS, false).unwrap();
        assert_eq!((e["event"].as_str(), e["gap_ms"].as_f64()), (Some("dropout_end"), Some(1900.0)));
    }

    fn status(sync: SyncState, last_ptp: Option<(&str, Option<i64>)>) -> SensorStatus {
        SensorStatus {
            connected: true,
            packets: 1,
            malformed: 0,
            lost: 0,
            loss_exact: false,
            sync,
            last_rx_ns: 1,
            rcvbuf_actual: 0,
            stalled_ns: 0,
            last_ptp: last_ptp.map(|(s, o)| (s.to_string(), o)),
            errors: 0,
            recent_errors: vec![],
            points_last_rx_ns: None,
            imu_last_rx_ns: None,
        }
    }

    #[test]
    fn ptp_status_logged_whatever_the_lock_state() {
        // Tracking with a 50 µs offset: not locked, the offset is still logged.
        let e = ptp_event("hesai", &status(SyncState::Unsynced, Some(("Tracking", Some(50_000)))), 7);
        assert_eq!(e, json!({"event": "ptp_status", "sensor": "hesai", "state": "Tracking", "offset_ns": 50_000, "host_rx_ns": 7}));
        let e = ptp_event("hesai", &status(SyncState::Unsynced, Some(("Listening", None))), 8);
        assert_eq!((e["state"].as_str(), e["offset_ns"].is_null()), (Some("Listening"), true));
        let e = ptp_event("hesai", &status(SyncState::Unknown, None), 9);
        assert!(e["state"].is_null() && e["offset_ns"].is_null() && e["host_rx_ns"] == 9);
    }

    #[test]
    fn configure_results_merged_into_hesai_only() {
        let live = |id: &str, streams: &[&str]| SensorMeta {
            id: id.into(),
            model: "m".into(),
            ip: "1.2.3.4".into(),
            firmware: None,
            settings: json!({"lidar_config": {"a": 1}}),
            streams: streams.iter().map(|s| s.to_string()).collect(),
        };
        let extra = json!({"config_before": 1, "configure_errors": []});
        let h = with_configure_results(live("hesai", &["hesai"]), &extra);
        assert_eq!(h.streams, ["hesai"]);
        assert_eq!((h.settings["config_before"].as_i64(), h.settings["lidar_config"]["a"].as_i64()), (Some(1), Some(1)));
        let l = with_configure_results(live("livox", &["livox_points", "livox_imu"]), &extra);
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
