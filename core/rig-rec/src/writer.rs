use crate::record::StreamWriter;
use crate::session::{Session, StreamMeta};
use chrono::{DateTime, SecondsFormat, Utc};
use std::collections::BTreeMap;
use std::fs::{self, File, OpenOptions};
use std::io::{self, BufWriter, Write};
use std::path::{Component, Path, PathBuf};
use std::time::{Duration, Instant};

const FLUSH_EVERY: Duration = Duration::from_millis(500);

pub struct SessionWriter {
    dir: PathBuf,
    /// Metadata written to `session.json`; callers may fill `sensors`, `calibration`, `notes`.
    pub session: Session,
    streams: BTreeMap<String, (u8, StreamWriter)>,
    /// Streams another process wrote into the folder (see [`SessionWriter::add_external_stream`]).
    external: BTreeMap<String, StreamMeta>,
    events: BufWriter<File>,
    last_flush: Instant,
}

fn bad(msg: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, msg.to_string())
}

fn ts(t: DateTime<Utc>) -> String {
    t.to_rfc3339_opts(SecondsFormat::Millis, true)
}

/// Atomic: write tmp, fdatasync, rename.
fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = path.with_extension("json.tmp");
    let mut f = File::create(&tmp)?;
    f.write_all(bytes)?;
    f.sync_data()?;
    fs::rename(&tmp, path)
}

/// Plain relative path with no `..`, root or prefix components.
fn check_rel(rel: &str) -> io::Result<()> {
    let ok = !rel.is_empty() && Path::new(rel).components().all(|c| matches!(c, Component::Normal(_)));
    if ok { Ok(()) } else { Err(bad("invalid relative path")) }
}

impl SessionWriter {
    pub fn create(root: &Path, name: &str, now_utc: DateTime<Utc>) -> io::Result<Self> {
        check_rel(name)?;
        let dir = root.join(format!("{}_{}", now_utc.format("%Y-%m-%d_%H-%M-%S"), name));
        fs::create_dir(&dir)?; // fails if it exists: never overwrite a session
        let events = OpenOptions::new().write(true).create_new(true).open(dir.join("events.jsonl"))?;
        let session = Session {
            format: 1,
            app_version: env!("CARGO_PKG_VERSION").to_string(),
            name: name.to_string(),
            created_utc: ts(now_utc),
            ended_utc: None,
            stop_reason: None,
            clock_source: "pc_ptp".to_string(),
            sensors: Vec::new(),
            streams: BTreeMap::new(),
            calibration: None,
            notes: String::new(),
        };
        let w = Self {
            dir,
            session,
            streams: BTreeMap::new(),
            external: BTreeMap::new(),
            events: BufWriter::new(events),
            last_flush: Instant::now(),
        };
        w.write_session()?;
        Ok(w)
    }

    /// Rewrite `session.json` now (atomic), e.g. after filling `sensors` so a crashed session keeps them.
    pub fn write_session(&self) -> io::Result<()> {
        let json = serde_json::to_vec_pretty(&self.session).map_err(io::Error::other)?;
        write_atomic(&self.dir.join("session.json"), &json)
    }

    /// Opens `<name>.rpk`, or returns the stream if already open.
    pub fn stream(&mut self, name: &str, kind: u8) -> io::Result<&mut StreamWriter> {
        check_rel(name)?;
        if !self.streams.contains_key(name) {
            let sw = StreamWriter::create(&self.dir.join(format!("{name}.rpk")))?;
            self.streams.insert(name.to_string(), (kind, sw));
        }
        Ok(&mut self.streams.get_mut(name).unwrap().1)
    }

    /// Lists `<name>.rpk`, written by another process (a ZED capture) and closed by now, in `session.json` at
    /// [`SessionWriter::finish`]. Its records are counted now; fails if the file is missing or not a stream.
    pub fn add_external_stream(&mut self, name: &str, kind: u8) -> io::Result<()> {
        check_rel(name)?;
        let file = format!("{name}.rpk");
        let path = self.dir.join(&file);
        let packets = crate::StreamReader::open(&path)?.iter().count() as u64;
        let bytes = fs::metadata(&path)?.len();
        self.external.insert(name.to_string(), StreamMeta { file, kind, packets, bytes });
        Ok(())
    }

    pub fn event(&mut self, json: serde_json::Value) -> io::Result<()> {
        serde_json::to_writer(&mut self.events, &json).map_err(io::Error::other)?;
        self.events.write_all(b"\n")
    }

    pub fn write_file(&mut self, rel: &str, bytes: &[u8]) -> io::Result<()> {
        check_rel(rel)?;
        let p = self.dir.join(rel);
        if let Some(parent) = p.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::write(p, bytes)
    }

    /// Attempts every stream even after a failure; returns the first error.
    fn flush_all(&mut self) -> io::Result<()> {
        let mut first = Ok(());
        for (_, s) in self.streams.values_mut() {
            let r = s.flush_sync();
            first = first.and(r);
        }
        let r = self.events.flush().and_then(|_| self.events.get_ref().sync_data());
        first.and(r)
    }

    /// Flush everything if at least 500 ms have passed since the last flush.
    pub fn tick(&mut self, now: Instant) -> io::Result<()> {
        if now.saturating_duration_since(self.last_flush) >= FLUSH_EVERY {
            self.flush_all()?;
            self.last_flush = now;
        }
        Ok(())
    }

    pub fn finish(mut self, stop_reason: &str, now_utc: DateTime<Utc>) -> io::Result<PathBuf> {
        // Always write session.json (stop_reason matters most when the flush failed).
        let flushed = self.flush_all();
        self.session.streams = self
            .streams
            .iter()
            .map(|(n, (kind, s))| {
                let m = StreamMeta { file: format!("{n}.rpk"), kind: *kind, packets: s.packets(), bytes: s.bytes() };
                (n.clone(), m)
            })
            .collect();
        self.session.streams.extend(self.external.clone());
        self.session.ended_utc = Some(ts(now_utc));
        self.session.stop_reason = Some(stop_reason.to_string());
        let written = self.write_session();
        flushed.and(written).map(|_| self.dir)
    }
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    use super::*;
    use chrono::TimeZone;

    #[test]
    fn finish_writes_session_even_if_flush_fails() {
        let dir = tempfile::tempdir().unwrap();
        let t = Utc.with_ymd_and_hms(2026, 11, 25, 14, 30, 2).unwrap();
        let mut w = SessionWriter::create(dir.path(), "t", t).unwrap();
        let folder = dir.path().join("2026-11-25_14-30-02_t");
        // Real failure: /dev/full-backed stream; the buffered append succeeds, the flush gets ENOSPC.
        let mut bad = StreamWriter::full_for_test();
        let h = crate::RecHeader { host_rx_ns: 0, sensor_ts_ns: 0, sync: 0, kind: 0, len: 0 };
        bad.append(h, &[1]).unwrap();
        w.streams.insert("bad".into(), (0, bad));
        let e = w.finish("disk_full", t).unwrap_err();
        assert_eq!(e.raw_os_error(), Some(28));
        let j: serde_json::Value =
            serde_json::from_slice(&fs::read(folder.join("session.json")).unwrap()).unwrap();
        assert_eq!(j["stop_reason"], "disk_full");
        assert!(j["ended_utc"].is_string());
    }
}
