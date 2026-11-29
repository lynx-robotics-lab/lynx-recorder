use crate::index::{read_cached_index, load_or_build_index_for, IndexEntry};
use crate::record::{RecHeader, MAGIC};
use crate::session::Session;
use crate::streams::stream_by_name;
use memmap2::Mmap;
use rig_proto::HesaiCorrection;
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io;
use std::path::{Component, Path, PathBuf};

const HDR: usize = 20;
/// Angle correction rigd saves in every session with a Hesai.
pub const HESAI_CORRECTION_FILE: &str = "hesai_correction.dat";

fn invalid(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, msg.to_string())
}

/// Parses the record at `off`; `None` unless header and payload both end at or before `end`.
fn parse(data: &[u8], off: usize, end: usize) -> Option<(RecHeader, &[u8])> {
    let h = data.get(off..off.checked_add(HDR)?)?;
    let u64le = |o: usize| u64::from_le_bytes(h[o..o + 8].try_into().unwrap());
    let len = u16::from_le_bytes([h[18], h[19]]);
    let pay_end = off + HDR + len as usize;
    if pay_end > end {
        return None;
    }
    let hdr = RecHeader { host_rx_ns: u64le(0), sensor_ts_ns: u64le(8), sync: h[16], kind: h[17], len };
    Some((hdr, &data[off + HDR..pay_end]))
}

/// Read-only mmap of one `.rpk` file. A torn tail (crash mid-write) is ignored.
pub struct StreamReader {
    map: Mmap,
    /// Offset just past the last complete record.
    end: usize,
}

impl StreamReader {
    pub fn open(path: &Path) -> io::Result<Self> {
        Self::open_at(path, MAGIC.len() as u64)
    }

    /// Like `open`, but skips the scan of the first `data_end` bytes: the caller vouches that
    /// `data_end` is a record boundary (e.g. from an `.idx` trailer). Only MAGIC and
    /// `MAGIC.len() <= data_end <= file len` are checked; records after it are scanned as usual, so
    /// `data_end()` may come out larger.
    pub fn open_trusting(path: &Path, data_end: u64) -> io::Result<Self> {
        Self::open_at(path, data_end)
    }

    fn open_at(path: &Path, start: u64) -> io::Result<Self> {
        let f = File::open(path)?;
        if f.metadata()?.len() < MAGIC.len() as u64 {
            return Err(invalid("file shorter than magic"));
        }
        // SAFETY: read-only map; a concurrent writer only appends, and we never read past `end`
        // computed here. Truncation by another process while mapped is out of scope.
        let map = unsafe { Mmap::map(&f)? };
        if map.get(..MAGIC.len()) != Some(&MAGIC[..]) {
            return Err(invalid("bad magic"));
        }
        let mut end = usize::try_from(start).ok().filter(|&s| s >= MAGIC.len() && s <= map.len()).ok_or_else(|| invalid("data_end out of range"))?;
        while let Some((h, _)) = parse(&map, end, map.len()) {
            end += HDR + h.len as usize;
        }
        Ok(Self { map, end })
    }

    /// True if walking whole records from `from` (a record start) lands exactly on `to`.
    fn chain_reaches(&self, from: u64, to: u64) -> bool {
        let (Ok(mut off), Ok(to)) = (usize::try_from(from), usize::try_from(to)) else { return false };
        if off < MAGIC.len() {
            return false;
        }
        while off < to {
            match parse(&self.map, off, to) {
                Some((h, _)) => off += HDR + h.len as usize,
                None => return false,
            }
        }
        off == to
    }

    /// A stream with no records and no data, for unreadable (crash-truncated) files.
    fn empty() -> io::Result<Self> {
        Ok(Self { map: memmap2::MmapMut::map_anon(0)?.make_read_only()?, end: 0 })
    }

    /// Records in file order as `(offset, header, payload)`.
    pub fn iter(&self) -> impl Iterator<Item = (u64, RecHeader, &[u8])> + '_ {
        let mut off = MAGIC.len();
        std::iter::from_fn(move || {
            let (h, p) = parse(&self.map, off, self.end)?;
            let o = off;
            off += HDR + p.len();
            Some((o as u64, h, p))
        })
    }

    /// `offset` must be a record start (from `iter` or an index); other values give garbage or `None`.
    pub fn read_at(&self, offset: u64) -> Option<(RecHeader, &[u8])> {
        let off = usize::try_from(offset).ok().filter(|&o| o >= MAGIC.len())?;
        parse(&self.map, off, self.end)
    }

    /// Bytes after the last complete record.
    pub fn truncated_bytes(&self) -> u64 {
        self.map.len().saturating_sub(self.end) as u64
    }

    /// Offset just past the last complete record.
    pub fn data_end(&self) -> u64 {
        self.end as u64
    }
}

pub struct SessionReader {
    dir: PathBuf,
    session: Session,
    streams: BTreeMap<String, (StreamReader, Vec<IndexEntry>)>,
}

fn default_kind(name: &str) -> u8 {
    stream_by_name(name).map_or(u8::MAX, |s| s.kind) // unknown: no index entries
}

/// Hesai angle-correction CSV from `path`: plain CSV, or a raw PTC reply whose 8-byte header
/// (starting `0x47 0x74`) is stripped.
pub fn load_hesai_correction(path: &Path) -> io::Result<String> {
    let b = fs::read(path)?;
    let body = if b.starts_with(&[0x47, 0x74]) { &b[8.min(b.len())..] } else { &b[..] };
    String::from_utf8(body.to_vec()).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

fn plain(file: &str) -> bool {
    Path::new(file).components().count() == 1
        && matches!(Path::new(file).components().next(), Some(Component::Normal(_)))
}

impl SessionReader {
    pub fn open(dir: &Path) -> io::Result<Self> {
        let session: Session = serde_json::from_slice(&fs::read(dir.join("session.json"))?).map_err(io::Error::other)?;
        // (name, path, kind if known)
        let mut found: Vec<(String, PathBuf, Option<u8>)> = Vec::new();
        if session.streams.is_empty() {
            // Unfinished or crashed session: discover from files.
            for e in fs::read_dir(dir)? {
                let p = e?.path();
                if p.extension().is_some_and(|x| x == "rpk") {
                    if let Some(n) = p.file_stem().and_then(|s| s.to_str()) {
                        found.push((n.to_string(), p.clone(), None));
                    }
                }
            }
        } else {
            for (n, m) in &session.streams {
                if !plain(&m.file) {
                    return Err(invalid("invalid stream file name in session.json"));
                }
                found.push((n.clone(), dir.join(&m.file), Some(m.kind)));
            }
        }
        let mut streams = BTreeMap::new();
        for (name, path, kind) in found {
            // Closed session with a trailered .idx: skip the full header scan (7-14 s on 13 GB).
            // Trust the trailer only if nothing follows it and the last indexed frame's records chain
            // exactly onto it (so it is a record boundary); anything else takes the full scan below.
            let cached = if session.ended_utc.is_some() { read_cached_index(&path) } else { None };
            let fast = cached.and_then(|(idx, end)| {
                let r = StreamReader::open_trusting(&path, end).ok()?;
                (r.data_end() == end && r.chain_reaches(idx.last()?.offset, end)).then_some((r, idx))
            });
            if let Some(ri) = fast {
                streams.insert(name, ri);
                continue;
            }
            let r = match StreamReader::open(&path) {
                Ok(r) => r,
                // Discovered file cut short by a crash (e.g. 0 bytes): treat as empty.
                Err(e) if kind.is_none() && e.kind() == io::ErrorKind::InvalidData => StreamReader::empty()?,
                Err(e) => return Err(e),
            };
            let kind = kind
                .or_else(|| r.iter().next().map(|(_, h, _)| h.kind))
                .unwrap_or_else(|| default_kind(&name));
            // A live session's .idx would go stale as the recorder appends: only trust it once closed.
            let idx = load_or_build_index_for(&r, &path, kind, session.ended_utc.is_some())?;
            streams.insert(name, (r, idx));
        }
        Ok(Self { dir: dir.to_path_buf(), session, streams })
    }

    pub fn session(&self) -> &Session {
        &self.session
    }

    /// Every stream opened: the ones `session.json` lists, or for an unfinished session the `.rpk` files found.
    pub fn stream_names(&self) -> impl Iterator<Item = &str> {
        self.streams.keys().map(String::as_str)
    }

    pub fn stream(&self, name: &str) -> Option<&StreamReader> {
        self.streams.get(name).map(|(r, _)| r)
    }

    /// Frame index of a stream; empty for unknown names.
    pub fn frame_index(&self, name: &str) -> &[IndexEntry] {
        self.streams.get(name).map_or(&[], |(_, i)| i)
    }

    pub fn was_closed_cleanly(&self) -> bool {
        self.session.ended_utc.is_some()
    }

    /// The session's `hesai_correction.dat`, `None` if missing or unparseable.
    pub fn hesai_correction(&self) -> Option<HesaiCorrection> {
        let csv = load_hesai_correction(&self.dir.join(HESAI_CORRECTION_FILE)).ok()?;
        HesaiCorrection::from_csv(&csv).ok()
    }
}
