use crate::reader::StreamReader;
use crate::streams::{KIND_HESAI, KIND_LIVOX_IMU, KIND_LIVOX_POINTS};
use rig_proto::{parse_hesai, HesaiFramer, LivoxFramer};
use std::fs::{self, File};
use std::io::{self, Write};
use std::path::Path;

const ENTRY: usize = 32;
const TRAILER: usize = 8;
const IMU_EVERY: usize = 20; // 0.1 s at 200 Hz

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexEntry {
    pub frame_no: u64,
    pub offset: u64,
    pub sensor_ts_ns: u64,
    pub host_rx_ns: u64,
}

/// One entry per frame, at the record that starts it. The framers return `None` for the first
/// packet, so the first parseable record always gets frame 0. Unparseable records (Hesai that fails
/// to parse, Livox points with `sensor_ts_ns` 0) are skipped. Unknown kinds yield no entries.
pub fn build_index(stream: &StreamReader, kind: u8) -> Vec<IndexEntry> {
    let mut out = Vec::new();
    let mut hesai = HesaiFramer::new(0);
    let mut livox = LivoxFramer::new(100_000_000);
    for (i, (offset, h, payload)) in stream.iter().enumerate() {
        let frame_no = match kind {
            KIND_HESAI => match parse_hesai(payload) {
                Ok(p) => hesai.push(&p).map(|m| m.frame_no),
                Err(_) => continue,
            },
            // Malformed on receive: recorded raw with sensor time 0, which would start bogus frames.
            KIND_LIVOX_POINTS if h.sensor_ts_ns == 0 => continue,
            KIND_LIVOX_POINTS => livox.push(h.sensor_ts_ns).map(|m| m.frame_no),
            KIND_LIVOX_IMU => (i % IMU_EVERY == 0).then_some((i / IMU_EVERY) as u64),
            _ => return out,
        };
        let frame_no = frame_no.or_else(|| out.is_empty().then_some(0));
        if let Some(frame_no) = frame_no {
            out.push(IndexEntry { frame_no, offset, sensor_ts_ns: h.sensor_ts_ns, host_rx_ns: h.host_rx_ns });
        }
    }
    out
}

/// `.idx` file: 32-byte entries, then an 8-byte trailer holding the stream's `data_end` when written.
fn decode(b: &[u8]) -> Option<(Vec<IndexEntry>, u64)> {
    if b.len() % ENTRY != TRAILER {
        return None; // torn, or written before the trailer existed: rebuild
    }
    let u = |c: &[u8], o: usize| u64::from_le_bytes(c[o..o + 8].try_into().unwrap());
    let (body, trailer) = b.split_at(b.len() - TRAILER);
    let idx = body
        .chunks_exact(ENTRY)
        .map(|c| IndexEntry { frame_no: u(c, 0), offset: u(c, 8), sensor_ts_ns: u(c, 16), host_rx_ns: u(c, 24) })
        .collect();
    Some((idx, u(trailer, 0)))
}

/// Entries and trailer `data_end` from `<stream>.idx`; `None` if missing, torn or pre-trailer.
pub(crate) fn read_cached_index(stream_path: &Path) -> Option<(Vec<IndexEntry>, u64)> {
    fs::read(stream_path.with_extension("idx")).ok().as_deref().and_then(decode)
}

fn encode(idx: &[IndexEntry], data_end: u64) -> Vec<u8> {
    idx.iter()
        .flat_map(|e| [e.frame_no, e.offset, e.sensor_ts_ns, e.host_rx_ns])
        .chain([data_end])
        .flat_map(u64::to_le_bytes)
        .collect()
}

/// tmp file in the same folder, fdatasync, rename: a reader never sees a half-written `.idx`.
fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = path.with_extension(format!("idx.tmp{}", std::process::id()));
    let r = File::create(&tmp).and_then(|mut f| {
        f.write_all(bytes)?;
        f.sync_data()
    });
    let r = r.and_then(|_| fs::rename(&tmp, path));
    if r.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    r
}

/// Loads `<stream>.idx`, rebuilding (and rewriting, best effort) it when missing or stale: wrong
/// length, or a trailer that does not match the stream's current `data_end`.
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
    if let Some((idx, end)) = fs::read(&idx_path).ok().as_deref().and_then(decode) {
        if end == stream.data_end() {
            return Ok(idx);
        }
    }
    let idx = build_index(stream, kind);
    let _ = write_atomic(&idx_path, &encode(&idx, stream.data_end())); // read-only folder etc.: index is just a cache
    Ok(idx)
}
