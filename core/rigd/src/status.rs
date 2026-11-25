//! `--pid-file` and `--status-file`: files rigd owns while it runs.
use serde_json::{json, Value};
use std::cell::Cell;
use std::ffi::OsString;
use std::io;
use std::path::{Path, PathBuf};

fn tmp_of(p: &Path) -> PathBuf {
    let mut s = OsString::from(p.as_os_str());
    s.push(".tmp");
    s.into()
}

/// Write `<path>.tmp` in the same folder, then rename: a reader sees the old or the new file, never a
/// torn one. No fsync: the content is only meaningful while rigd runs, and an fsync on the recording
/// disk could stall the control loop.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = tmp_of(path);
    std::fs::write(&tmp, bytes)?;
    std::fs::rename(&tmp, path)
}

/// The pid and status files.
///
/// - The status file says `"state": "starting"` from creation until the main loop's first line
///   (`running`). A failed run ([`RunFiles::fail`]) leaves it at `failed` for the UI to read.
/// - Dropping removes each file only while it still names this process, so a second rigd that fails
///   to start or an old one finishing late never deletes the files of the rigd that is running.
///   Drop covers every return from `run` and a panic unwinding through it.
pub struct RunFiles {
    pid_file: Option<PathBuf>,
    status_file: Option<PathBuf>,
    mode: &'static str,
    failed: bool,
    warned: Cell<bool>,
}

impl RunFiles {
    /// Writes the `starting` status at once.
    pub fn new(pid_file: Option<PathBuf>, status_file: Option<PathBuf>, mode: &'static str) -> Self {
        let f = Self { pid_file, status_file, mode, failed: false, warned: Cell::new(false) };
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

    /// `hesai_correction.csv` next to the status file; None without `--status-file`.
    pub fn correction_path(&self) -> Option<PathBuf> {
        self.status_file.as_ref().map(|p| p.with_file_name("hesai_correction.csv"))
    }

    /// The run failed with `exit_code`: the status file says so and is kept (the pid file still goes).
    pub fn fail(&mut self, exit_code: i32, error: &str) {
        let v = json!({"state": "failed", "pid": std::process::id(), "mode": self.mode, "exit_code": exit_code, "error": error});
        self.write_status(&v.to_string());
        self.failed = true;
    }
}

/// Removes `p` if its content names this process. ponytail: read then remove is not atomic; a rigd
/// that rewrites the file in between loses it until its next write (1 s for the status file). A lock
/// file would close that if two rigds ever share the paths on purpose.
fn remove_if_ours(p: &Path, is_ours: impl Fn(&str) -> bool) -> bool {
    let ours = std::fs::read_to_string(p).is_ok_and(|s| is_ours(&s));
    if ours {
        let _ = std::fs::remove_file(p);
    }
    ours
}

impl Drop for RunFiles {
    fn drop(&mut self) {
        let pid = std::process::id();
        if let Some(p) = &self.pid_file {
            remove_if_ours(p, |s| s.trim().parse() == Ok(pid));
        }
        if let Some(p) = self.status_file.as_ref().filter(|_| !self.failed) {
            if remove_if_ours(p, |s| serde_json::from_str::<Value>(s).is_ok_and(|v| v["pid"] == pid)) {
                let _ = std::fs::remove_file(tmp_of(p));
            }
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
        // A failure keeps the status, at "failed".
        let mut f = files();
        f.write_pid().unwrap();
        f.fail(2, "port busy");
        drop(f);
        let v: Value = serde_json::from_slice(&std::fs::read(&status).unwrap()).unwrap();
        assert_eq!((v["state"].as_str(), v["exit_code"].as_i64(), v["error"].as_str()), (Some("failed"), Some(2), Some("port busy")));
        assert!(!pid.exists());
    }
}
