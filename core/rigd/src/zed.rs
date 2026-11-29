//! `--zed SERIAL:RESOLUTION:FPS`: one `lynx-zed` child per camera (`app/lynx_recorder/zed/capture.py`, design.md §13).
//!
//! rigd spawns it, restarts it when it dies unexpectedly (2 s backoff, at most [`MAX_RESTARTS`]), stops it with SIGTERM
//! (SIGKILL after 5 s) and merges its status JSON into rigd's status under `zed`. Everything runs on the thread that
//! calls it (rigd's main thread): `PR_SET_PDEATHSIG` fires when the *spawning thread* exits, so a child spawned from a
//! short-lived thread would be killed with it.
//!
//! Record mode: the child writes `<name>.svo2`, `<name>_imu.rpk` and `<name>_frame.rpk` into the session folder. The
//! first run's name is `zed_<serial>`; a restart can't reuse it (the files exist), so restart n writes `zed_<serial>_r<n>`.
use crate::record::diag;
use nix::libc;
use serde_json::{json, Value};
use std::io;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

pub const RESTART_BACKOFF: Duration = Duration::from_secs(2);
pub const MAX_RESTARTS: u32 = 5;
pub const STOP_WAIT: Duration = Duration::from_secs(5);
/// A running child whose status is older than this is `stale`.
const STALE_NS: u64 = 2_000_000_000;
/// Opening a camera blocks for seconds without a status update: an `opening` child gets this long.
const OPEN_GRACE: Duration = Duration::from_secs(20);
pub const RESOLUTIONS: [&str; 4] = ["HD2K", "HD1080", "HD720", "VGA"];

#[derive(Clone, Debug)]
pub struct ZedSpec {
    pub serial: u64,
    pub resolution: String,
    pub fps: u32,
}

/// `SERIAL:RESOLUTION:FPS`. The resolution/fps pair itself is checked by lynx-zed against the camera's table.
pub fn parse_spec(s: &str) -> Result<ZedSpec, String> {
    let usage = || format!("{s:?}: expected SERIAL:RESOLUTION:FPS, e.g. 32957407:HD720:30");
    let [serial, res, fps] = s.split(':').collect::<Vec<_>>()[..] else { return Err(usage()) };
    let (Ok(serial), Ok(fps)) = (serial.parse(), fps.parse()) else { return Err(usage()) };
    if !RESOLUTIONS.contains(&res) {
        return Err(format!("{s:?}: resolution must be one of {}", RESOLUTIONS.join(", ")));
    }
    Ok(ZedSpec { serial, resolution: res.into(), fps })
}

/// `zed_<digits>_imu` / `zed_<digits>_frame`: the serial, else None.
pub fn stream_serial(name: &str) -> Option<u64> {
    let (serial, kind) = name.strip_prefix("zed_")?.rsplit_once('_')?;
    (matches!(kind, "imu" | "frame") && !serial.is_empty() && serial.bytes().all(|b| b.is_ascii_digit())).then(|| serial.parse().ok())?
}

impl ZedSpec {
    pub fn base(&self) -> String {
        format!("zed_{}", self.serial)
    }
}

/// Where lynx-zed writes its status (`shm.status_path`): the user's runtime dir, else /tmp.
pub fn status_path(serial: u64) -> PathBuf {
    let run = PathBuf::from(format!("/run/user/{}", unsafe { libc::getuid() }));
    (if run.is_dir() { run } else { PathBuf::from("/tmp") }).join(format!("lynx-zed-{serial}.json"))
}

/// The directory holding the `lynx_recorder` package: `$LYNX_APP_DIR`, else `app/` in a source tree above this binary,
/// else the site-packages of `<prefix>/venv` beside an installed `<prefix>/bin/rigd`.
pub fn default_app_dir() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("LYNX_APP_DIR").filter(|d| !d.is_empty()) {
        return Some(d.into());
    }
    let exe = std::env::current_exe().ok()?;
    for a in exe.ancestors() {
        if a.join("app/lynx_recorder/zed/capture.py").is_file() {
            return Some(a.join("app"));
        }
        if let Ok(rd) = std::fs::read_dir(a.join("venv/lib")) {
            for e in rd.flatten() {
                let sp = e.path().join("site-packages");
                if sp.join("lynx_recorder/zed/capture.py").is_file() {
                    return Some(sp);
                }
            }
        }
    }
    None
}

fn now_ns() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos() as u64)
}

pub struct ZedChild {
    pub spec: ZedSpec,
    python: PathBuf,
    app_dir: Option<PathBuf>,
    /// Record mode: the session folder.
    out: Option<PathBuf>,
    child: Option<Child>,
    /// pid of the latest child (alive or not): only its status file is trusted.
    last_pid: Option<u32>,
    started: Instant,
    spawns: u32,
    retry_at: Option<Instant>,
    last_exit: Option<String>,
    /// File stems of every run that started, in order.
    pub names: Vec<String>,
    gave_up: bool,
    stopped: bool,
}

impl ZedChild {
    /// Spawns the first run at once.
    pub fn start(spec: ZedSpec, python: PathBuf, app_dir: Option<PathBuf>, out: Option<PathBuf>) -> Self {
        let mut z = Self {
            spec,
            python,
            app_dir,
            out,
            child: None,
            last_pid: None,
            started: Instant::now(),
            spawns: 0,
            retry_at: None,
            last_exit: None,
            names: vec![],
            gave_up: false,
            stopped: false,
        };
        z.spawn();
        z
    }

    fn spawn(&mut self) {
        // Record mode: the first stem with no files yet (a run that failed before writing leaves its name free).
        let used = |n: &str| self.out.as_ref().is_some_and(|d| [".svo2", "_imu.rpk", "_frame.rpk"].iter().any(|f| d.join(format!("{n}{f}")).exists()));
        let name = (0..).map(|i| if i == 0 { self.spec.base() } else { format!("{}_r{i}", self.spec.base()) }).find(|n| !used(n)).expect("unbounded");
        self.spawns += 1;
        let mut c = Command::new(&self.python);
        c.args(["-m", "lynx_recorder.zed.capture", "--serial", &self.spec.serial.to_string(), "--resolution", &self.spec.resolution])
            .args(["--fps", &self.spec.fps.to_string(), "--name", &name]);
        if let Some(out) = &self.out {
            c.arg("--record").arg("--out").arg(out);
        }
        if let Some(d) = &self.app_dir {
            let mut pp = d.clone().into_os_string();
            if let Some(old) = std::env::var_os("PYTHONPATH").filter(|o| !o.is_empty()) {
                pp.push(":");
                pp.push(old);
            }
            c.env("PYTHONPATH", pp);
        }
        c.stdin(Stdio::null()).stdout(Stdio::null()); // stderr: rigd's own (the UI's rigd.log)
        let parent = std::process::id() as libc::pid_t;
        // SAFETY: only async-signal-safe calls between fork and exec.
        unsafe {
            c.pre_exec(move || {
                // rigd gone (even kill -9): the child gets SIGTERM and closes its SVO cleanly.
                if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM) != 0 {
                    return Err(io::Error::last_os_error());
                }
                if libc::getppid() != parent {
                    libc::_exit(1); // rigd died before the prctl took effect
                }
                libc::setpgid(0, 0); // own group: a Ctrl-C meant for rigd is not also sent here; rigd stops it in order
                Ok(())
            });
        }
        match c.spawn() {
            Ok(ch) => {
                self.last_pid = Some(ch.id());
                self.child = Some(ch);
                self.started = Instant::now();
                if !self.names.contains(&name) {
                    self.names.push(name);
                }
            }
            Err(e) => self.exited(format!("cannot start {:?}: {e}", self.python)),
        }
    }

    /// The run ended without being asked to: retry after the backoff, or give up.
    fn exited(&mut self, why: String) {
        diag(format_args!("lynx-zed {}: {why}", self.spec.serial));
        self.last_exit = Some(why);
        if self.spawns > MAX_RESTARTS {
            self.gave_up = true;
            diag(format_args!("lynx-zed {}: gave up after {MAX_RESTARTS} restarts", self.spec.serial));
        } else {
            self.retry_at = Some(Instant::now() + RESTART_BACKOFF);
        }
    }

    /// Called from the main loop: notices an exit, restarts when due.
    pub fn poll(&mut self) {
        if self.stopped {
            return;
        }
        if let Some(ch) = &mut self.child {
            if let Ok(Some(st)) = ch.try_wait() {
                self.child = None;
                let err = self.file().and_then(|f| f["error"].as_str().map(str::to_string));
                self.exited(format!("exited unexpectedly ({st}){}", err.map(|e| format!(": {e}")).unwrap_or_default()));
            }
        } else if self.retry_at.is_some_and(|t| Instant::now() >= t) {
            self.retry_at = None;
            self.spawn();
        }
    }

    /// The child's status file, if it belongs to our latest child.
    fn file(&self) -> Option<Value> {
        let v: Value = serde_json::from_slice(&std::fs::read(status_path(self.spec.serial)).ok()?).ok()?;
        (v["pid"].as_u64().is_some() && v["pid"].as_u64() == self.last_pid.map(u64::from)).then_some(v)
    }

    /// The `zed.<serial>` entry of rigd's status: lynx-zed's own status (fps, drops, IMU rate, temperature, ...),
    /// `state` 'stale' when it is not running but says so or has not updated for 2 s, plus the supervisor's view.
    pub fn status(&self) -> Value {
        let alive = self.child.is_some();
        let mut v = self.file().unwrap_or_else(|| json!({"state": if alive { "starting" } else { "failed" }}));
        let state = v["state"].as_str().unwrap_or("").to_string();
        let old = now_ns().saturating_sub(v["updated_ns"].as_u64().unwrap_or(0)) > STALE_NS;
        let stale = match state.as_str() {
            "running" => !alive || old,
            "opening" => !alive || (old && self.started.elapsed() > OPEN_GRACE),
            _ => false,
        };
        if stale {
            v["state"] = json!("stale");
        }
        v["supervisor"] = json!(if self.stopped {
            "stopped"
        } else if self.gave_up {
            "gave_up"
        } else if alive {
            "running"
        } else {
            "restarting"
        });
        v["restarts"] = json!(self.spawns.saturating_sub(1));
        v["last_exit"] = json!(self.last_exit);
        v["child_pid"] = json!(self.child.as_ref().map(Child::id));
        v["name"] = json!(self.names.last());
        v["resolution_requested"] = json!(self.spec.resolution);
        v["fps_requested"] = json!(self.spec.fps);
        v
    }
}

/// SIGTERM to every running child, wait up to [`STOP_WAIT`] for all of them, then SIGKILL the rest.
pub fn stop_all(zeds: &mut [ZedChild]) {
    for z in zeds.iter_mut() {
        z.stopped = true;
        if let Some(ch) = &z.child {
            unsafe { libc::kill(ch.id() as libc::pid_t, libc::SIGTERM) };
        }
    }
    let deadline = Instant::now() + STOP_WAIT;
    loop {
        let mut running = false;
        for z in zeds.iter_mut() {
            if let Some(ch) = &mut z.child {
                if matches!(ch.try_wait(), Ok(Some(_)) | Err(_)) {
                    z.child = None;
                } else {
                    running = true;
                }
            }
        }
        if !running {
            return;
        }
        if Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
    for z in zeds.iter_mut() {
        if let Some(mut ch) = z.child.take() {
            diag(format_args!("lynx-zed {} did not stop within {STOP_WAIT:?}: killed", z.spec.serial));
            let _ = ch.kill();
            let _ = ch.wait();
        }
    }
}

impl Drop for ZedChild {
    /// Early returns and panics: never leave a camera process behind.
    fn drop(&mut self) {
        if self.child.is_some() {
            stop_all(std::slice::from_mut(self));
        }
    }
}

/// Record mode, after [`stop_all`]: the session.json entries of one camera. Every run's `.rpk` that exists and opens
/// becomes a stream (`add` is `SessionWriter::add_external_stream`); returns (stream names, `.svo2` files present).
pub fn collect_files(z: &ZedChild, dir: &Path, mut add: impl FnMut(&str, u8) -> io::Result<()>) -> (Vec<String>, Vec<String>) {
    let (mut streams, mut svos) = (vec![], vec![]);
    for name in &z.names {
        for (suffix, kind) in [("imu", rig_rec::KIND_ZED_IMU), ("frame", rig_rec::KIND_ZED_FRAME)] {
            let s = format!("{name}_{suffix}");
            if dir.join(format!("{s}.rpk")).exists() {
                match add(&s, kind) {
                    Ok(()) => streams.push(s),
                    Err(e) => diag(format_args!("{s}.rpk not listed: {e}")),
                }
            }
        }
        let svo = format!("{name}.svo2");
        if dir.join(&svo).exists() {
            svos.push(svo);
        }
    }
    (streams, svos)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn specs_and_stream_names() {
        let z = parse_spec("32957407:HD720:30").unwrap();
        assert_eq!((z.serial, z.resolution.as_str(), z.fps, z.base()), (32957407, "HD720", 30, "zed_32957407".to_string()));
        for bad in ["", "1:HD720", "x:HD720:30", "1:HD4K:30", "1:HD720:30:1", "1:HD720:fast"] {
            assert!(parse_spec(bad).is_err(), "{bad}");
        }
        assert_eq!(stream_serial("zed_32957407_imu"), Some(32957407));
        assert_eq!(stream_serial("zed_1_frame"), Some(1));
        for bad in ["zed__imu", "zed_1_svo", "zed_x_imu", "zed_1", "hesai", "zed_1_r1_imu"] {
            assert_eq!(stream_serial(bad), None, "{bad}");
        }
    }
}
