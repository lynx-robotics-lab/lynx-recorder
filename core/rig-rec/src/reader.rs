use crate::index::{load_or_build_index, IndexEntry};
use crate::record::{RecHeader, MAGIC};
use crate::session::Session;
use memmap2::Mmap;
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io;
use std::path::{Component, Path, PathBuf};

const HDR: usize = 20;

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
        let f = File::open(path)?;
        if f.metadata()?.len() < MAGIC.len() as u64 {
            return Err(invalid("file shorter than magic"));
        }
        // SAFETY: read-only map; a concurrent writer only appends, and we never read past `end`
        // computed here. Truncation by another process while mapped is out of scope.
        let map = unsafe { Mmap::map(&f)? };
        if &map[..MAGIC.len()] != MAGIC {
            return Err(invalid("bad magic"));
        }
        let mut end = MAGIC.len();
        while let Some((h, _)) = parse(&map, end, map.len()) {
            end += HDR + h.len as usize;
        }
        Ok(Self { map, end })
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
        (self.map.len() - self.end) as u64
    }

    /// Offset just past the last complete record.
    pub fn data_end(&self) -> u64 {
        self.end as u64
    }
}

pub struct SessionReader {
    session: Session,
    streams: BTreeMap<String, (StreamReader, Vec<IndexEntry>)>,
}

fn default_kind(name: &str) -> u8 {
    match name {
        "hesai" => 0,
        "livox_points" => 1,
        "livox_imu" => 2,
        _ => u8::MAX, // unknown: no index entries
    }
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
            let r = StreamReader::open(&path)?;
            let kind = kind
                .or_else(|| r.iter().next().map(|(_, h, _)| h.kind))
                .unwrap_or_else(|| default_kind(&name));
            let idx = load_or_build_index(&path, kind)?;
            streams.insert(name, (r, idx));
        }
        Ok(Self { session, streams })
    }

    pub fn session(&self) -> &Session {
        &self.session
    }

    pub fn stream(&self, name: &str) -> Option<&StreamReader> {
        self.streams.get(name).map(|(r, _)| r)
    }

    /// Empty for unknown names.
    pub fn index(&self, name: &str) -> &[IndexEntry] {
        self.streams.get(name).map_or(&[], |(_, i)| i)
    }

    pub fn was_closed_cleanly(&self) -> bool {
        self.session.ended_utc.is_some()
    }
}
