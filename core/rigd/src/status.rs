//! `--pid-file` and `--status-file`: files rigd owns while it runs.
use serde_json::Value;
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

/// The pid and status files. Dropping removes each one only while it still names this process, so a
/// second rigd that fails to start (port busy) or an old one finishing late never deletes the files of
/// the rigd that is running. Drop covers every return from `run` and a panic unwinding through it.
pub struct RunFiles {
    pub pid_file: Option<PathBuf>,
    pub status_file: Option<PathBuf>,
}

impl RunFiles {
    pub fn write_pid(&self) -> io::Result<()> {
        match &self.pid_file {
            Some(p) => write_atomic(p, format!("{}\n", std::process::id()).as_bytes()),
            None => Ok(()),
        }
    }
}

fn ours(p: &Path, is_ours: impl Fn(&str) -> bool) {
    if std::fs::read_to_string(p).is_ok_and(|s| is_ours(&s)) {
        let _ = std::fs::remove_file(p);
    }
}

impl Drop for RunFiles {
    fn drop(&mut self) {
        let pid = std::process::id();
        if let Some(p) = &self.pid_file {
            ours(p, |s| s.trim().parse() == Ok(pid));
        }
        if let Some(p) = &self.status_file {
            let _ = std::fs::remove_file(tmp_of(p));
            ours(p, |s| serde_json::from_str::<Value>(s).is_ok_and(|v| v["pid"] == pid));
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
        let files = || RunFiles { pid_file: Some(pid.clone()), status_file: Some(status.clone()) };
        // Another rigd's files survive us.
        std::fs::write(&pid, "1\n").unwrap();
        std::fs::write(&status, r#"{"pid":1}"#).unwrap();
        drop(files());
        assert!(pid.exists() && status.exists());
        // Ours go.
        let f = files();
        f.write_pid().unwrap();
        write_atomic(&status, serde_json::json!({"pid": std::process::id()}).to_string().as_bytes()).unwrap();
        drop(f);
        assert!(!pid.exists() && !status.exists());
    }
}
