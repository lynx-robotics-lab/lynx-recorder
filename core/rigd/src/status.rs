//! `--pid-file` and `--status-file`: files rigd owns while it runs.
use serde_json::{json, Map, Value};
use std::cell::{Cell, RefCell};
use std::ffi::OsString;
use std::io;
use std::path::{Path, PathBuf};

/// `<path>.<pid>.tmp`: per process, so two rigds writing the same path never interleave a temp file.
fn tmp_of(p: &Path) -> PathBuf {
    let mut s = OsString::from(p.as_os_str());
    s.push(format!(".{}.tmp", std::process::id()));
    s.into()
}

/// Write the temp file in the same folder, then rename: a reader sees the old or the new file, never
/// a torn one. No fsync: the content is only meaningful while rigd runs, and an fsync on the recording
/// disk could stall the control loop.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = tmp_of(path);
    std::fs::write(&tmp, bytes).and_then(|()| std::fs::rename(&tmp, path)).inspect_err(|_| {
        let _ = std::fs::remove_file(&tmp);
    })
}

/// A live rigd other than us: `/proc/<pid>` exists and its command is rigd (not a reused pid).
fn other_rigd_alive(pid: u64) -> bool {
    pid != u64::from(std::process::id()) && std::fs::read_to_string(format!("/proc/{pid}/comm")).is_ok_and(|c| c.trim() == "rigd")
}

/// The pid and status files.
///
/// - The status file says `"state": "starting"` from creation until the main loop's first line
///   (`running`), then `stopping` once a stop begins. A failed run ([`RunFiles::fail`]) leaves it at
///   `failed` for the UI to read; any other exit removes it.
/// - If the status file already belongs to another live rigd, this one never touches it.
/// - Dropping removes each file only while it still names this process, so a second rigd that fails
///   to start or an old one finishing late never deletes the files of the rigd that is running.
///   Drop covers every return from `run` and a panic unwinding through it.
pub struct RunFiles {
    pid_file: Option<PathBuf>,
    status_file: Option<PathBuf>,
    mode: &'static str,
    failed: bool,
    warned: Cell<bool>,
    /// `session_dir`, `stop_reason`: kept in a `failed` status.
    info: RefCell<Map<String, Value>>,
}

impl RunFiles {
    /// Writes the `starting` status at once, unless another live rigd owns the status file.
    pub fn new(pid_file: Option<PathBuf>, status_file: Option<PathBuf>, mode: &'static str) -> Self {
        let owner = |p: &PathBuf| std::fs::read(p).ok().and_then(|b| serde_json::from_slice::<Value>(&b).ok()).and_then(|v| v["pid"].as_u64());
        let status_file = match status_file {
            Some(p) if owner(&p).is_some_and(other_rigd_alive) => {
                crate::record::diag(format_args!("status file {p:?} belongs to a running rigd; not writing it"));
                None
            }
            s => s,
        };
        let f = Self { pid_file, status_file, mode, failed: false, warned: Cell::new(false), info: RefCell::default() };
        f.write_status(&json!({"state": "starting", "pid": std::process::id(), "mode": mode}).to_string());
        f
    }

    pub fn write_pid(&self) -> io::Result<()> {
        match &self.pid_file {
            Some(p) => write_atomic(p, format!("{}\n", std::process::id()).as_bytes()),
            None => Ok(()),
        }
    }

    /// Writes the status file, if any. The first failure is reported; later ones are silent.
    pub fn write_status(&self, line: &str) {
        let Some(p) = &self.status_file else { return };
        if let Err(e) = write_atomic(p, line.as_bytes()) {
            if !self.warned.replace(true) {
                crate::record::diag(format_args!("status file {p:?}: {e} (further failures not reported)"));
            }
        }
    }

    /// Remembers `key` (`session_dir`, `stop_reason`) for a `failed` status.
    pub fn note(&self, key: &str, v: Value) {
        self.info.borrow_mut().insert(key.into(), v);
    }

    /// Absolute path of `hesai_correction.csv` next to the status file; None without a status file of ours.
    pub fn correction_path(&self) -> Option<PathBuf> {
        let p = self.status_file.as_ref()?;
        let dir = p.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
        Some(std::fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf()).join("hesai_correction.csv"))
    }

    /// The run failed with `exit_code`: the status file says so and is kept (the pid file still goes).
    /// `error` empty becomes `exit <code>`.
    pub fn fail(&mut self, exit_code: i32, error: &str) {
        let error = if error.is_empty() { format!("exit {exit_code}") } else { error.to_string() };
        let mut v = json!({"state": "failed", "pid": std::process::id(), "mode": self.mode, "exit_code": exit_code, "error": error});
        v.as_object_mut().expect("object").extend(self.info.borrow().clone());
        self.write_status(&v.to_string());
        self.failed = self.status_file.is_some();
    }
}

/// Removes `p` if its content names this process. ponytail: read then remove is not atomic; a rigd
/// that rewrites the file in between loses it until its next write (1 s for the status file). A lock
/// file would close that if two rigds ever share the paths on purpose.
fn remove_if_ours(p: &Path, is_ours: impl Fn(&str) -> bool) {
    if std::fs::read_to_string(p).is_ok_and(|s| is_ours(&s)) {
        let _ = std::fs::remove_file(p);
    }
}

impl Drop for RunFiles {
    fn drop(&mut self) {
        let pid = std::process::id();
        // Our own temp files are ours by name: a write cut short (e.g. ENOSPC before the rename).
        for p in self.pid_file.iter().chain(&self.status_file) {
            let _ = std::fs::remove_file(tmp_of(p));
        }
        if let Some(p) = &self.pid_file {
            remove_if_ours(p, |s| s.trim().parse() == Ok(pid));
        }
        if let Some(p) = self.status_file.as_ref().filter(|_| !self.failed) {
            remove_if_ours(p, |s| serde_json::from_str::<Value>(s).is_ok_and(|v| v["pid"] == pid));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn removes_only_files_naming_this_process() {
        let d = tempfile::tempdir().unwrap();
        let (pid, status) = (d.path().join("rigd.pid"), d.path().join("status.json"));
        let files = || RunFiles::new(Some(pid.clone()), Some(status.clone()), "record");
        let f = files();
        let v: Value = serde_json::from_slice(&std::fs::read(&status).unwrap()).unwrap();
        assert_eq!((v["state"].as_str(), v["mode"].as_str()), (Some("starting"), Some("record")));
        drop(f);
        assert!(!status.exists(), "a starting status of ours is removed");
        // Another rigd's files survive us.
        let f = files();
        std::fs::write(&pid, "1\n").unwrap();
        std::fs::write(&status, r#"{"pid":1}"#).unwrap();
        drop(f);
        assert!(pid.exists() && status.exists());
        // Ours go.
        let f = files();
        f.write_pid().unwrap();
        drop(f);
        assert!(!pid.exists() && !status.exists());
        // A failure keeps the status, at "failed", with what was noted; empty error becomes "exit N".
        let mut f = files();
        f.write_pid().unwrap();
        f.note("session_dir", json!("/s"));
        f.fail(3, "");
        drop(f);
        let v: Value = serde_json::from_slice(&std::fs::read(&status).unwrap()).unwrap();
        assert_eq!((v["state"].as_str(), v["exit_code"].as_i64(), v["error"].as_str()), (Some("failed"), Some(3), Some("exit 3")));
        assert_eq!(v["session_dir"], "/s");
        assert!(!pid.exists());
        let left: Vec<_> = std::fs::read_dir(d.path()).unwrap().map(|e| e.unwrap().file_name()).collect();
        assert_eq!(left, [OsString::from("status.json")], "no temp files left");
    }
}
