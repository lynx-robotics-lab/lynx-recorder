//! Test source: replays a pcap as if it came off the wire (hidden `--replay-pcap`).
use anyhow::{ensure, Context, Result};
use crossbeam_channel::Sender;
use rig_rec::SensorMeta;
use rig_sensors::sensor::send_blocking;
use rig_sensors::{RawPacket, Sensor, SensorStatus, SyncState};
use rig_tools::convert::{parse_stamp, STREAMS};
use rig_tools::pcap::for_each_udp;
use serde_json::json;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

#[derive(Default)]
struct Shared {
    stop: AtomicBool,
    packets: AtomicU64,
    malformed: AtomicU64,
    last_rx_ns: AtomicU64,
    stalled_ns: AtomicU64,
}

pub struct ReplaySensor {
    id: &'static str,
    pcap: PathBuf,
    /// Indices into `STREAMS` this sensor owns (routed by destination port).
    streams: Vec<usize>,
    looping: bool,
    /// Datagrams per second for this sensor.
    rate: f64,
    correction_csv: Option<String>,
    sh: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl ReplaySensor {
    /// `id` "hesai" replays port 2368, "livox" ports 56301 and 56401.
    pub fn new(id: &'static str, pcap: PathBuf, looping: bool, rate: f64, correction_csv: Option<String>) -> Self {
        let streams = if id == "hesai" { vec![0] } else { vec![1, 2] };
        Self { id, pcap, streams, looping, rate, correction_csv, sh: Arc::default(), thread: None }
    }
}

pub fn now_ns() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64)
}

impl Sensor for ReplaySensor {
    fn id(&self) -> &str {
        self.id
    }

    fn start(&mut self, tx: Sender<RawPacket>) -> Result<()> {
        ensure!(self.thread.is_none(), "{} already started", self.id);
        ensure!(self.rate > 0.0 && self.rate.is_finite(), "--rate must be positive");
        std::fs::File::open(&self.pcap).with_context(|| format!("open {:?}", self.pcap))?;
        let (pcap, streams, looping, rate, sh) = (self.pcap.clone(), self.streams.clone(), self.looping, self.rate, self.sh.clone());
        self.thread = Some(std::thread::spawn(move || {
            let (t0, mut n, mut quit) = (Instant::now(), 0u64, false);
            loop {
                // for_each_udp can't break early: once stopping, the callback skips the rest of the file.
                let r = for_each_udp(&pcap, |d| {
                    let Some(i) = STREAMS.iter().position(|s| s.2 == d.dst_port).filter(|i| streams.contains(i)) else { return };
                    if quit || sh.stop.load(Relaxed) {
                        return;
                    }
                    if let Some(wait) = (t0 + Duration::from_secs_f64(n as f64 / rate)).checked_duration_since(Instant::now()) {
                        std::thread::sleep(wait);
                    }
                    n += 1;
                    let (sensor_ts_ns, sync) = parse_stamp(i, &d.payload).unwrap_or_else(|| {
                        sh.malformed.fetch_add(1, Relaxed);
                        (0, 0)
                    });
                    let host_rx_ns = now_ns();
                    sh.packets.fetch_add(1, Relaxed);
                    sh.last_rx_ns.store(host_rx_ns, Relaxed);
                    let pkt = RawPacket { host_rx_ns, sensor_ts_ns, sync, kind: STREAMS[i].1, payload: d.payload };
                    quit = !send_blocking(&tx, pkt, &sh.stop, &sh.stalled_ns);
                });
                if let Err(e) = r {
                    eprintln!("replay {:?}: {e}", pcap);
                    return;
                }
                if !looping || quit || sh.stop.load(Relaxed) {
                    return;
                }
            }
        }));
        Ok(())
    }

    fn stop(&mut self) {
        self.sh.stop.store(true, Relaxed);
        if let Some(t) = self.thread.take() {
            if t.join().is_err() {
                eprintln!("replay {}: thread panicked", self.id);
            }
        }
    }

    fn status(&self) -> SensorStatus {
        let last_rx_ns = self.sh.last_rx_ns.load(Relaxed);
        SensorStatus {
            connected: last_rx_ns != 0 && now_ns().saturating_sub(last_rx_ns) < 2_000_000_000,
            packets: self.sh.packets.load(Relaxed),
            malformed: self.sh.malformed.load(Relaxed),
            lost: 0,
            loss_exact: false,
            sync: SyncState::Unknown,
            last_rx_ns,
            rcvbuf_actual: 0,
            stalled_ns: self.sh.stalled_ns.load(Relaxed),
        }
    }

    fn meta(&self) -> SensorMeta {
        let mut settings = json!({ "replay_pcap": self.pcap, "loop": self.looping, "rate": self.rate });
        if let Some(c) = &self.correction_csv {
            settings["correction_csv"] = json!(c);
        }
        SensorMeta {
            id: self.id.into(),
            model: "replay".into(),
            ip: String::new(),
            firmware: None,
            settings,
            streams: self.streams.iter().map(|&i| STREAMS[i].0.to_string()).collect(),
        }
    }
}

impl Drop for ReplaySensor {
    fn drop(&mut self) {
        self.stop();
    }
}
