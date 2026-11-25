//! `--pid-file` and `--status-file`: files rigd owns while it runs.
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

/// Writes the pid file at once; removes it, the status file and their temp files when dropped, which
/// covers every return from `run` and a panic unwinding through it.
pub struct RunFiles(Vec<PathBuf>);

impl RunFiles {
    pub fn new(pid_file: Option<&Path>, status_file: Option<&Path>) -> io::Result<Self> {
        if let Some(p) = pid_file {
            write_atomic(p, format!("{}\n", std::process::id()).as_bytes())?;
        }
        Ok(Self(pid_file.into_iter().chain(status_file).map(Path::to_path_buf).collect()))
    }
}

impl Drop for RunFiles {
    fn drop(&mut self) {
        for p in &self.0 {
            let _ = std::fs::remove_file(tmp_of(p));
            let _ = std::fs::remove_file(p);
        }
    }
}
