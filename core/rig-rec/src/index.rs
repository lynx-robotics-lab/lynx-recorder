use crate::reader::StreamReader;
use rig_proto::{parse_hesai, HesaiFramer, LivoxFramer};
use std::fs;
use std::io;
use std::path::Path;

const ENTRY: usize = 32;
const IMU_EVERY: usize = 20; // 0.1 s at 200 Hz

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexEntry {
    pub frame_no: u64,
    pub offset: u64,
    pub sensor_ts_ns: u64,
    pub host_rx_ns: u64,
}

/// One entry per frame, at the record that starts it. The framers return `None` for the first
/// packet, so the first parseable record always gets frame 0. Unparseable records are skipped.
/// Kinds: 0 hesai, 1 livox points, 2 livox imu; anything else yields no entries.
pub fn build_index(stream: &StreamReader, kind: u8) -> Vec<IndexEntry> {
    let mut out = Vec::new();
    let mut hesai = HesaiFramer::new(0);
    let mut livox = LivoxFramer::new(100_000_000);
    for (i, (offset, h, payload)) in stream.iter().enumerate() {
        let frame_no = match kind {
            0 => match parse_hesai(payload) {
                Ok(p) => hesai.push(&p).map(|m| m.frame_no),
                Err(_) => continue,
            },
            1 => livox.push(h.sensor_ts_ns).map(|m| m.frame_no),
            2 => (i % IMU_EVERY == 0).then_some((i / IMU_EVERY) as u64),
            _ => return out,
        };
        let frame_no = frame_no.or_else(|| out.is_empty().then_some(0));
        if let Some(frame_no) = frame_no {
            out.push(IndexEntry { frame_no, offset, sensor_ts_ns: h.sensor_ts_ns, host_rx_ns: h.host_rx_ns });
        }
    }
    out
}

fn decode(b: &[u8]) -> Vec<IndexEntry> {
    let u = |c: &[u8], o: usize| u64::from_le_bytes(c[o..o + 8].try_into().unwrap());
    b.chunks_exact(ENTRY)
        .map(|c| IndexEntry { frame_no: u(c, 0), offset: u(c, 8), sensor_ts_ns: u(c, 16), host_rx_ns: u(c, 24) })
        .collect()
}

fn encode(idx: &[IndexEntry]) -> Vec<u8> {
    idx.iter()
        .flat_map(|e| [e.frame_no, e.offset, e.sensor_ts_ns, e.host_rx_ns])
        .flat_map(u64::to_le_bytes)
        .collect()
}

/// Loads `<stream>.idx`, rebuilding (and rewriting, best effort) it when missing or stale:
/// length not a multiple of 32, or last offset at or beyond the end of the last complete record.
pub fn load_or_build_index(stream_path: &Path, kind: u8) -> io::Result<Vec<IndexEntry>> {
    load_or_build_index_for(&StreamReader::open(stream_path)?, stream_path, kind, true)
}

/// Same, using an already-open reader so offsets match its snapshot. With `may_cache` false the
/// `.idx` is neither read nor written (live sessions: a partial index would look fresh later).
pub(crate) fn load_or_build_index_for(
    stream: &StreamReader,
    stream_path: &Path,
    kind: u8,
    may_cache: bool,
) -> io::Result<Vec<IndexEntry>> {
    if !may_cache {
        return Ok(build_index(stream, kind));
    }
    let idx_path = stream_path.with_extension("idx");
    if let Ok(b) = fs::read(&idx_path) {
        if b.len() % ENTRY == 0 {
            let idx = decode(&b);
            // An empty .idx is fine only for a stream with no records.
            let fresh = match idx.last() {
                Some(e) => e.offset < stream.data_end(),
                None => stream.iter().next().is_none(),
            };
            if fresh {
                return Ok(idx);
            }
        }
    }
    let idx = build_index(&stream, kind);
    let _ = fs::write(&idx_path, encode(&idx)); // read-only folder etc.: index is just a cache
    Ok(idx)
}
