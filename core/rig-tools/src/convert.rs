//! pcap capture -> recording session.
use crate::pcap::{for_each_udp, PcapStats};
use chrono::{DateTime, Utc};
use rig_proto::{livox_sync_code, parse_hesai, parse_livox};
use rig_rec::{RecHeader, SessionWriter, KIND_HESAI, STREAMS};
use std::io;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// `(sensor_ts_ns, sync)` of a datagram of record `kind` captured at `host_rx_ns`, `None` if
/// undecodable. Hesai gets sync 0 (unknown): a capture cannot prove the lidar was PTP-locked. Livox
/// is synced only if its `time_type` says PTP and its clock agrees with the capture time (see
/// `livox_sync_code`). Shared with `rigd`'s pcap replay.
pub fn parse_stamp(kind: u8, payload: &[u8], host_rx_ns: u64) -> Option<(u64, u8)> {
    if kind == KIND_HESAI {
        parse_hesai(payload).ok().map(|p| (p.sensor_ts_ns, 0))
    } else {
        parse_livox(payload).ok().map(|p| (p.sensor_ts_ns, livox_sync_code(p.time_type, p.sensor_ts_ns, host_rx_ns)))
    }
}

/// Per-stream arrays are indexed like `rig_rec::STREAMS`; the three UDP streams come first there (serial ones have no pcap).
pub struct Summary {
    pub dir: PathBuf,
    pub packets: [u64; 3],
    /// Recorded raw but undecodable (sensor_ts 0, sync 0).
    pub malformed: [u64; 3],
    pub pcap: PcapStats,
}

struct State {
    w: SessionWriter,
    packets: [u64; 3],
    malformed: [u64; 3],
}

impl State {
    fn new(root: &Path, name: &str, now: DateTime<Utc>) -> io::Result<Self> {
        let mut w = SessionWriter::create(root, name, now)?;
        for st in STREAMS.iter().filter(|s| s.port.is_some()) {
            w.stream(st.name, st.kind)?;
        }
        Ok(Self { w, packets: [0; 3], malformed: [0; 3] })
    }

    fn record(&mut self, i: usize, host_rx_ns: u64, payload: &[u8]) -> io::Result<()> {
        let st = &STREAMS[i];
        let (name, kind) = (st.name, st.kind);
        let (sensor_ts_ns, sync) = parse_stamp(kind, payload, host_rx_ns).unwrap_or_else(|| {
            self.malformed[i] += 1;
            (0, 0)
        });
        let h = RecHeader { host_rx_ns, sensor_ts_ns, sync, kind, len: 0 };
        self.w.stream(name, kind)?.append(h, payload)?;
        self.packets[i] += 1;
        if self.packets.iter().sum::<u64>() % 10_000 == 0 {
            self.w.tick(Instant::now())?;
        }
        Ok(())
    }
}

pub fn convert(input: &Path, out_root: &Path, name: &str) -> io::Result<Summary> {
    std::fs::create_dir_all(out_root)?;
    let mut st: Option<State> = None;
    let mut err: Option<io::Error> = None; // first error; remaining datagrams are drained and dropped
    let mut last_ns = 0;
    let pcap = for_each_udp(input, |d| {
        if err.is_some() {
            return;
        }
        last_ns = d.ts_ns;
        let r = (|| {
            if st.is_none() {
                let now = DateTime::from_timestamp((d.ts_ns / 1_000_000_000) as i64, (d.ts_ns % 1_000_000_000) as u32)
                    .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "bad pcap timestamp"))?;
                st = Some(State::new(out_root, name, now)?);
            }
            match STREAMS.iter().position(|s| s.port == Some(d.dst_port)) {
                Some(i) => st.as_mut().unwrap().record(i, d.ts_ns, &d.payload),
                None => Ok(()),
            }
        })();
        err = r.err();
    })?;
    if let Some(e) = err {
        return Err(e);
    }
    let st = st.ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "pcap contains no UDP datagrams"))?;
    let end = DateTime::from_timestamp((last_ns / 1_000_000_000) as i64, (last_ns % 1_000_000_000) as u32).unwrap();
    let dir = st.w.finish("import", end)?;
    Ok(Summary { dir, packets: st.packets, malformed: st.malformed, pcap })
}
