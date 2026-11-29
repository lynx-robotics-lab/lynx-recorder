use rig_rec::SessionReader;
use rig_tools::pcap::{write_pcap, UdpDatagram};
use rigd::ports::port_owners;
use serde_json::Value;
use std::io::{BufRead, BufReader};
use std::net::{Ipv4Addr, UdpSocket};
use std::os::unix::net::UnixDatagram;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::mpsc::{channel, Receiver};
use std::time::{Duration, Instant};

const RIGD: &str = env!("CARGO_BIN_EXE_rigd");
const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../rig-proto/tests/data");
const CORRECTION: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../rig-proto/tests/data/p40_correction_ptc.csv");
const T0: u64 = 1_795_603_519_000_000_000;
const TIMEOUT: Duration = Duration::from_secs(60);

fn fixture(name: &str) -> Vec<u8> {
    std::fs::read(Path::new(DATA).join(name)).unwrap()
}

/// 200 Hesai, 100 Livox point and 20 IMU datagrams of real lidar data, interleaved, timestamps increasing.
fn mini_pcap(dir: &Path) -> PathBuf {
    mini_pcap_with(dir, true)
}

/// `livox` false: Hesai datagrams only, so a replayed Livox never sends anything.
fn mini_pcap_with(dir: &Path, livox: bool) -> PathBuf {
    let (h1, h2, pts, imu) =
        (fixture("hesai_real_1262.bin"), fixture("hesai_real_1266.bin"), fixture("livox_real_points.bin"), fixture("livox_real_imu.bin"));
    let mut v = Vec::new();
    let mut push = |port: u16, payload: &[u8]| {
        let ts_ns = T0 + v.len() as u64 * 100_000;
        let src = Ipv4Addr::new(192, 168, 1, if port == 2368 { 201 } else { 3 });
        v.push(UdpDatagram { ts_ns, src, src_port: 10000, dst_port: port, payload: payload.to_vec() });
    };
    for i in 0..200 {
        push(2368, if i % 2 == 0 { &h1 } else { &h2 });
        if !livox {
            continue;
        }
        if i % 2 == 0 {
            push(56301, &pts);
        }
        if i % 10 == 0 {
            push(56401, &imu);
        }
    }
    let p = dir.join("mini.pcap");
    write_pcap(&p, &v).unwrap();
    p
}

/// Kills and reaps the child on drop, so a failed assert never orphans a looping recorder.
struct Rigd {
    child: Child,
    lines: Receiver<String>,
}

impl Drop for Rigd {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Rigd {
    fn spawn(home: &Path, args: &[&str]) -> Self {
        Self::spawn_env(home, args, &[])
    }

    fn spawn_env(home: &Path, args: &[&str], env: &[(&str, &str)]) -> Self {
        let mut child = Command::new(RIGD)
            .args(args)
            .envs(env.iter().copied())
            .arg("--no-sbg") // never the SBG that may be on this PC's USB
            .env("HOME", home)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let (tx, lines) = channel();
        let out = child.stdout.take().unwrap();
        std::thread::spawn(move || {
            for l in BufReader::new(out).lines().map_while(Result::ok) {
                let _ = tx.send(l);
            }
        });
        Self { child, lines }
    }

    fn replay(tmp: &Path, extra: &[&str]) -> Self {
        let pcap = mini_pcap(tmp);
        let root = tmp.join("root");
        let mut args = vec!["record", "--root", root.to_str().unwrap(), "--name", "t", "--replay-pcap", pcap.to_str().unwrap()];
        args.extend(["--replay-correction", CORRECTION]);
        args.extend(extra);
        Self::spawn(tmp, &args)
    }

    /// Waits for a status line reporting written bytes; returns it.
    fn wait_for_data(&self) -> Value {
        let deadline = Instant::now() + TIMEOUT;
        while let Some(left) = deadline.checked_duration_since(Instant::now()) {
            let Ok(l) = self.lines.recv_timeout(left) else { break };
            let v: Value = serde_json::from_str(&l).unwrap_or_else(|e| panic!("status line {l:?}: {e}"));
            if v["bytes"].as_u64().unwrap_or(0) > 0 && v["hesai"]["packets"].as_u64().unwrap_or(0) > 0 {
                return v;
            }
        }
        panic!("no status line with data within {TIMEOUT:?}");
    }

    fn wait(&mut self) -> ExitStatus {
        self.wait_within(TIMEOUT)
    }

    fn wait_within(&mut self, limit: Duration) -> ExitStatus {
        let deadline = Instant::now() + limit;
        while Instant::now() < deadline {
            if let Some(s) = self.child.try_wait().unwrap() {
                return s;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        panic!("rigd did not exit within {limit:?}");
    }

    fn stderr(&mut self) -> String {
        let mut s = String::new();
        std::io::Read::read_to_string(self.child.stderr.as_mut().unwrap(), &mut s).unwrap();
        s
    }
}

fn session_dir(root: &Path) -> PathBuf {
    let dirs: Vec<PathBuf> = std::fs::read_dir(root).unwrap().map(|e| e.unwrap().path()).collect();
    assert_eq!(dirs.len(), 1, "expected one session folder in {root:?}: {dirs:?}");
    dirs[0].clone()
}

fn session_json(dir: &Path) -> Value {
    serde_json::from_slice(&std::fs::read(dir.join("session.json")).unwrap()).unwrap()
}

fn events(dir: &Path) -> Vec<Value> {
    std::fs::read_to_string(dir.join("events.jsonl")).unwrap().lines().map(|l| serde_json::from_str(l).unwrap()).collect()
}

fn sigterm(child: &Child) {
    assert!(Command::new("kill").args(["-TERM", &child.id().to_string()]).status().unwrap().success());
}

#[test]
fn port_owner_detected() {
    let s = UdpSocket::bind("0.0.0.0:0").unwrap();
    let port = s.local_addr().unwrap().port();
    let owners = port_owners(port);
    assert!(owners.iter().any(|(pid, _)| *pid == std::process::id()), "{owners:?}");
}

#[test]
fn refuses_busy_port() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path().join("root");
    // If something else already holds 2368 the port is still busy, but the holder is not us.
    let held = UdpSocket::bind("0.0.0.0:2368");
    let mut r = Rigd::spawn(tmp.path(), &["record", "--no-livox", "--root", root.to_str().unwrap(), "--name", "t"]);
    let status = r.wait();
    let err = r.stderr();
    assert_eq!(status.code(), Some(2), "stderr: {err}");
    if held.is_ok() {
        assert!(err.contains(&std::process::id().to_string()), "stderr does not name our pid: {err}");
    }
    assert!(!root.exists() || std::fs::read_dir(&root).unwrap().next().is_none(), "session folder created");
}

#[test]
fn disk_full_stops_cleanly() {
    let tmp = tempfile::tempdir().unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--min-free-bytes", &u64::MAX.to_string()]);
    let status = r.wait();
    assert_eq!(status.code(), Some(3), "stderr: {}", r.stderr());
    let j = session_json(&session_dir(&tmp.path().join("root")));
    assert_eq!(j["stop_reason"], "disk_full");
    assert!(j["ended_utc"].is_string());
}

#[test]
fn crash_keeps_data() {
    let tmp = tempfile::tempdir().unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop"]);
    r.wait_for_data();
    std::thread::sleep(Duration::from_secs(1)); // past at least one 500 ms flush
    r.child.kill().unwrap(); // SIGKILL
    r.child.wait().unwrap();
    let dir = session_dir(&tmp.path().join("root"));
    let s = SessionReader::open(&dir).unwrap();
    assert!(!s.was_closed_cleanly());
    assert!(s.stream("hesai").unwrap().iter().count() > 0);
    // Metadata was saved at start, before the crash.
    assert_eq!(s.session().sensors.len(), 2);
}

#[test]
fn clean_stop_on_sigterm() {
    let tmp = tempfile::tempdir().unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop"]);
    r.wait_for_data();
    std::thread::sleep(Duration::from_millis(500));
    let pid = r.child.id().to_string();
    assert!(Command::new("kill").args(["-TERM", &pid]).status().unwrap().success());
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let dir = session_dir(&tmp.path().join("root"));
    let s = SessionReader::open(&dir).unwrap();
    assert!(s.was_closed_cleanly());
    assert_eq!(s.session().stop_reason.as_deref(), Some("user"));
    assert_eq!(s.session().streams.len(), 3);
    for (name, m) in &s.session().streams {
        assert_eq!(m.packets, s.stream(name).unwrap().iter().count() as u64, "{name}");
        assert!(m.packets > 0, "{name}");
    }
    assert_eq!(std::fs::read(dir.join("hesai_correction.dat")).unwrap(), std::fs::read(CORRECTION).unwrap());
    let cal: Value = serde_json::from_slice(&std::fs::read(dir.join("calibration.json")).unwrap()).unwrap();
    assert!(cal.is_null());
    // One event schema: every line has an event name and host_rx_ns, never the old host_ns.
    let ev = events(&dir);
    for e in &ev {
        assert!(e["event"].is_string() && e["host_rx_ns"].is_u64() && e.get("host_ns").is_none(), "{e}");
    }
    // PTP reading logged every second whatever the lock state (a replay has none: null state).
    assert!(ev.iter().any(|e| e["event"] == "ptp_status" && e["sensor"] == "hesai" && e["state"].is_null()), "{ev:?}");
    // The recording keeps its own loss figures.
    for m in &s.session().sensors {
        let f = &m.settings["final_status"];
        assert!(f["packets"].as_u64().unwrap() > 0, "{}: {f}", m.id);
        for k in ["lost", "loss_exact", "malformed", "stalled_ns", "rcvbuf_actual", "sync", "recent_errors"] {
            assert!(f.get(k).is_some(), "{}: final_status lacks {k}: {f}", m.id);
        }
        assert!(f["sync"]["state"].is_string(), "{f}");
    }
    assert_eq!(s.session().sensors.iter().map(|m| m.streams.clone()).collect::<Vec<_>>(), [vec!["hesai"], vec!["livox_points", "livox_imu"]]);
}

/// `--streams` opens only the sensors with a listed stream and writes only the listed streams.
#[test]
fn streams_selection() {
    for (list, sensors, streams) in [
        ("hesai", vec!["hesai"], vec!["hesai"]),
        ("livox_points", vec!["livox"], vec!["livox_points"]),
        ("hesai,livox_imu", vec!["hesai", "livox"], vec!["hesai", "livox_imu"]),
    ] {
        let tmp = tempfile::tempdir().unwrap();
        let mut r = Rigd::replay(tmp.path(), &["--duration", "2", "--streams", list]);
        let status = r.wait();
        assert_eq!(status.code(), Some(0), "{list}: stderr: {}", r.stderr());
        let s = SessionReader::open(&session_dir(&tmp.path().join("root"))).unwrap();
        let ids: Vec<&str> = s.session().sensors.iter().map(|m| m.id.as_str()).collect();
        assert_eq!(ids, sensors, "{list}");
        let mut got: Vec<&str> = s.session().streams.keys().map(String::as_str).collect();
        got.sort();
        let mut want = streams.clone();
        want.sort();
        assert_eq!(got, want, "{list}");
        for n in &streams {
            assert!(s.stream(n).unwrap().iter().count() > 0, "{list}: {n} empty");
        }
    }
}

#[test]
fn unknown_stream_is_a_clear_error() {
    let tmp = tempfile::tempdir().unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--streams", "hesai,lidar2"]);
    let status = r.wait();
    let err = r.stderr();
    assert_eq!(status.code(), Some(1), "{err}");
    assert!(err.contains("unknown stream") && err.contains("lidar2") && err.contains("livox_imu"), "{err}");
    assert!(!tmp.path().join("root").exists());
}

#[test]
fn status_lines_are_json() {
    let tmp = tempfile::tempdir().unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--duration", "3"]);
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let lines: Vec<String> = std::iter::from_fn(|| r.lines.recv_timeout(TIMEOUT).ok()).collect();
    let parsed: Vec<Value> = lines.iter().filter_map(|l| serde_json::from_str(l).ok()).collect();
    assert!(!parsed.is_empty(), "no JSON status lines: {lines:?}");
    for k in ["t", "hesai", "livox", "bytes", "free_bytes", "eta_full_s", "stalled"] {
        assert!(parsed.iter().all(|v| v.get(k).is_some()), "missing {k}: {lines:?}");
    }
    // SyncState is always an object with a "state" tag.
    assert!(parsed.iter().all(|v| v["hesai"]["sync"]["state"].is_string() && v["livox"]["sync"]["state"].is_string()), "{lines:?}");
    let j = session_json(&session_dir(&tmp.path().join("root")));
    assert_eq!(j["stop_reason"], "duration");
}

#[test]
fn stdout_blocked_still_stops() {
    use std::io::Write;
    use std::os::fd::AsRawFd;
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap(tmp.path());
    let root = tmp.path().join("root");
    // A stdout pipe that is already full and never read: rigd's first status write blocks.
    let (reader, mut writer) = std::io::pipe().unwrap();
    let cap = nix::fcntl::fcntl(writer.as_raw_fd(), nix::fcntl::FcntlArg::F_GETPIPE_SZ).unwrap() as usize;
    for _ in 0..cap / 4096 {
        writer.write_all(&[b'x'; 4096]).unwrap();
    }
    let child = Command::new(RIGD)
        .args(["record", "--root", root.to_str().unwrap(), "--name", "t", "--loop"])
        .args(["--replay-pcap", pcap.to_str().unwrap(), "--replay-correction", CORRECTION])
        .env("HOME", tmp.path())
        .stdout(writer)
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let mut r = Rigd { child, lines: channel().1 };
    std::thread::sleep(Duration::from_secs(3));
    let pid = r.child.id().to_string();
    assert!(Command::new("kill").args(["-TERM", &pid]).status().unwrap().success());
    let status = r.wait_within(Duration::from_secs(5));
    drop(reader);
    assert_eq!(status.code(), Some(0));
    let j = session_json(&session_dir(&root));
    assert_eq!(j["stop_reason"], "user");
    let s = SessionReader::open(&session_dir(&root)).unwrap();
    assert!(s.stream("hesai").unwrap().iter().count() > 0, "recording kept going while stdout was blocked");
}

/// Manual: needs both lidars powered and the host at 192.168.1.100.
#[test]
#[ignore]
fn live_record_10s() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path().join("root");
    let mut r = Rigd::spawn(tmp.path(), &["record", "--root", root.to_str().unwrap(), "--name", "live", "--duration", "10"]);
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let s = SessionReader::open(&session_dir(&root)).unwrap();
    for n in ["hesai", "livox_points", "livox_imu"] {
        assert!(s.session().streams[n].packets > 0, "{n}");
    }
}

#[test]
fn stderr_closed_still_finishes() {
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap(tmp.path());
    let root = tmp.path().join("root");
    // stderr is a pipe whose read end is already closed: every diagnostic write gets EPIPE.
    let (reader, writer) = std::io::pipe().unwrap();
    drop(reader);
    let child = Command::new(RIGD)
        .args(["record", "--root", root.to_str().unwrap(), "--name", "t", "--loop"])
        .args(["--replay-pcap", pcap.to_str().unwrap(), "--replay-correction", CORRECTION])
        .args(["--min-free-bytes", &u64::MAX.to_string()])
        .env("HOME", tmp.path())
        .stdout(Stdio::null())
        .stderr(writer)
        .spawn()
        .unwrap();
    let mut r = Rigd { child, lines: channel().1 };
    let status = r.wait();
    assert_eq!(status.code(), Some(3));
    let j = session_json(&session_dir(&root));
    assert_eq!(j["stop_reason"], "disk_full");
    assert!(j["ended_utc"].is_string());
}

#[test]
fn stderr_reader_gone_during_run_still_finishes() {
    let tmp = tempfile::tempdir().unwrap();
    let free = rigd::disk::free_bytes(tmp.path());
    assert!(free > 3_000_000_000, "test needs > 3 GB free in the temp dir, have {free}");
    // 1 GB above the stop threshold: at the replay's ~5 MB/s that is minutes away, so the
    // 30-minute warning fires but the disk stop does not.
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--min-free-bytes", &(free - 1_000_000_000).to_string()]);
    r.wait_for_data();
    drop(r.child.stderr.take()); // reader closes mid-run
    let deadline = Instant::now() + TIMEOUT;
    loop {
        let l = r.lines.recv_timeout(deadline.saturating_duration_since(Instant::now())).expect("no status line with eta < 30 min");
        let v: Value = serde_json::from_str(&l).unwrap();
        if v["eta_full_s"].as_f64().is_some_and(|e| e < 1800.0) {
            break;
        }
    }
    std::thread::sleep(Duration::from_millis(500)); // the warning goes to the closed stderr right after that line
    sigterm(&r.child);
    let status = r.wait();
    assert_eq!(status.code(), Some(0));
    let dir = session_dir(&tmp.path().join("root"));
    let j = session_json(&dir);
    assert_eq!(j["stop_reason"], "user");
    assert!(j["ended_utc"].is_string());
    assert!(events(&dir).iter().any(|e| e["event"] == "disk_warning"), "no disk_warning event");
}

#[test]
fn never_receiving_sensor_logs_dropout() {
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap_with(tmp.path(), false);
    let root = tmp.path().join("root");
    let args = ["record", "--root", root.to_str().unwrap(), "--name", "t", "--duration", "3"];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--replay-pcap", pcap.to_str().unwrap(), "--replay-correction", CORRECTION]].concat());
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let all = events(&session_dir(&root));
    assert!(!all.iter().any(|e| e["event"].as_str().unwrap().starts_with("dropout") && e["sensor"] == "livox"), "Livox dropouts are per stream: {all:?}");
    // The Livox has two streams, each with its own dropout.
    for stream in ["livox_points", "livox_imu"] {
        let ev: Vec<&Value> = all.iter().filter(|e| e["sensor"] == stream).collect();
        let starts: Vec<&&Value> = ev.iter().filter(|e| e["event"] == "dropout_start").collect();
        assert_eq!(starts.len(), 1, "{stream}: {ev:?}");
        assert_eq!(starts[0]["never_received"], true);
        assert!(starts[0]["host_rx_ns"].as_u64().unwrap() > 0);
        let ends: Vec<&&Value> = ev.iter().filter(|e| e["event"] == "dropout_end").collect();
        assert_eq!(ends.len(), 1, "{stream}: {ev:?}");
        assert_eq!(ends[0]["open"], true);
    }
}

/// Livox points keep flowing while the IMU goes quiet: the IMU stream raises its own dropout.
#[test]
fn imu_only_dropout_raised() {
    let tmp = tempfile::tempdir().unwrap();
    let (pts, imu) = (fixture("livox_real_points.bin"), fixture("livox_real_imu.bin"));
    // 2 s of points at the replay rate below; IMU only in the first few ms. --loop makes it resume.
    let v: Vec<UdpDatagram> = (0..2000u64)
        .map(|i| {
            let (port, payload) = if i < 5 { (56401, &imu) } else { (56301, &pts) };
            UdpDatagram { ts_ns: T0 + i * 1_000_000, src: Ipv4Addr::new(192, 168, 1, 3), src_port: 10000, dst_port: port, payload: payload.clone() }
        })
        .collect();
    let pcap = tmp.path().join("imu_gap.pcap");
    write_pcap(&pcap, &v).unwrap();
    let root = tmp.path().join("root");
    let mut r = Rigd::spawn(
        tmp.path(),
        &["record", "--root", root.to_str().unwrap(), "--name", "t", "--duration", "3", "--no-hesai", "--loop", "--rate", "1000", "--replay-pcap", pcap.to_str().unwrap()],
    );
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let lines: Vec<Value> = std::iter::from_fn(|| r.lines.recv_timeout(TIMEOUT).ok()).map(|l| serde_json::from_str(&l).unwrap()).collect();
    let last = lines.last().expect("status lines");
    assert!(last["livox"]["points_last_rx_ns"].as_u64().unwrap() > 0 && last["livox"]["imu_last_rx_ns"].as_u64().unwrap() > 0, "{last}");
    let ev = events(&session_dir(&root));
    let imu_start = ev.iter().find(|e| e["event"] == "dropout_start" && e["sensor"] == "livox_imu").unwrap_or_else(|| panic!("no IMU dropout: {ev:?}"));
    assert!(imu_start.get("never_received").is_none(), "{imu_start}");
    assert!(!ev.iter().any(|e| e["event"] == "dropout_start" && e["sensor"] == "livox_points"), "points never stopped: {ev:?}");
}

/// Splits one tap datagram into records `(host_rx_ns, sensor_ts_ns, sync, kind, payload)`; panics on a torn record.
fn tap_records(d: &[u8]) -> Vec<(u64, u64, u8, u8, &[u8])> {
    let (mut v, mut off) = (Vec::new(), 0);
    while off < d.len() {
        let u64_at = |i: usize| u64::from_le_bytes(d[off + i..off + i + 8].try_into().unwrap());
        let len = u16::from_le_bytes([d[off + 18], d[off + 19]]) as usize;
        assert!(off + 20 + len <= d.len(), "torn record at {off} of {}", d.len());
        v.push((u64_at(0), u64_at(8), d[off + 16], d[off + 17], &d[off + 20..off + 20 + len]));
        off += 20 + len;
    }
    v
}

#[test]
fn tap_receives_packets() {
    let tmp = tempfile::tempdir().unwrap();
    let sock_path = tmp.path().join("tap.sock");
    let sock = UnixDatagram::bind(&sock_path).unwrap();
    sock.set_read_timeout(Some(TIMEOUT)).unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--tap", sock_path.to_str().unwrap()]);
    let (h1, h2) = (fixture("hesai_real_1262.bin"), fixture("hesai_real_1266.bin"));
    let mut buf = vec![0u8; 65536];
    let mut kinds = std::collections::BTreeSet::new();
    let mut records = 0;
    while records < 300 {
        let n = sock.recv(&mut buf).expect("tap datagram");
        let recs = tap_records(&buf[..n]);
        assert!(!recs.is_empty());
        for (host_rx_ns, _, sync, kind, pay) in recs {
            assert!(host_rx_ns > T0 && sync <= 2 && kind <= 2, "{host_rx_ns} {sync} {kind}");
            if kind == 0 {
                assert!(pay == &h1[..] || pay == &h2[..], "Hesai payload is the raw datagram");
            }
            kinds.insert(kind);
            records += 1;
        }
    }
    assert_eq!(kinds.into_iter().collect::<Vec<_>>(), [0, 1, 2]);
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    assert!(sock_path.exists(), "rigd never unlinks the tap path");
}

/// A fast source fills batches (up to 16 records, ~48 KB) and no record is lost or torn: host_rx_ns only
/// goes up per sensor, and the status reports the granted send buffer.
#[test]
fn tap_batches_records() {
    let tmp = tempfile::tempdir().unwrap();
    let sock_path = tmp.path().join("tap.sock");
    let sock = UnixDatagram::bind(&sock_path).unwrap();
    sock.set_read_timeout(Some(TIMEOUT)).unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--tap", sock_path.to_str().unwrap()]);
    let mut buf = vec![0u8; 65536];
    let (mut sizes, mut last) = (Vec::new(), std::collections::HashMap::new());
    for _ in 0..200 {
        let n = sock.recv(&mut buf).expect("tap datagram");
        assert!(n <= 48 * 1024 + 2048, "{n}");
        let recs = tap_records(&buf[..n]);
        assert!(recs.len() <= 16, "{}", recs.len());
        for (host_rx_ns, _, _, kind, _) in &recs {
            let prev = last.insert(*kind, *host_rx_ns).unwrap_or(0);
            assert!(*host_rx_ns >= prev, "kind {kind} went back in time");
        }
        sizes.push(recs.len());
    }
    assert!(sizes.iter().any(|&n| n > 1), "no datagram carried more than one record: {sizes:?}");
    let sndbuf = std::iter::from_fn(|| r.lines.recv_timeout(TIMEOUT).ok())
        .map(|l| serde_json::from_str::<Value>(&l).unwrap())
        .find_map(|v| v["tap_sndbuf"].as_u64())
        .expect("status reports tap_sndbuf");
    assert!(sndbuf >= 4096, "{sndbuf}");
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
}

/// The tap reader never reads: the tap drops and counts, the recording keeps every packet.
#[test]
fn tap_never_blocks_writer() {
    let tmp = tempfile::tempdir().unwrap();
    let sock_path = tmp.path().join("tap.sock");
    let _sock = UnixDatagram::bind(&sock_path).unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--duration", "3", "--tap", sock_path.to_str().unwrap()]);
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let lines: Vec<Value> = std::iter::from_fn(|| r.lines.recv_timeout(TIMEOUT).ok()).map(|l| serde_json::from_str(&l).unwrap()).collect();
    let dropped = lines.iter().filter_map(|v| v["tap_dropped"].as_u64()).max().unwrap_or(0);
    assert!(dropped > 0, "tap_dropped never grew: {lines:?}");
    let s = SessionReader::open(&session_dir(&tmp.path().join("root"))).unwrap();
    assert!(s.was_closed_cleanly());
    let count = |n: &str| s.stream(n).unwrap().iter().count() as u64;
    for (name, m) in &s.session().streams {
        assert_eq!(m.packets, count(name), "{name}");
    }
    // Every packet the sensors received was recorded.
    let received = |id: &str| s.session().sensors.iter().find(|m| m.id == id).unwrap().settings["final_status"]["packets"].as_u64().unwrap();
    assert_eq!(received("hesai"), count("hesai"));
    assert_eq!(received("livox"), count("livox_points") + count("livox_imu"));
    assert!(count("hesai") > 1000, "the replay ran at full rate: {}", count("hesai"));
}

/// Preview runs the sensors and the status, and writes nothing but the status file.
#[test]
fn preview_writes_no_session() {
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap(tmp.path());
    let status_file = tmp.path().join("status.json");
    let mut r = Rigd::spawn(
        tmp.path(),
        &["preview", "--duration", "2", "--loop", "--status-file", status_file.to_str().unwrap(), "--replay-pcap", pcap.to_str().unwrap()],
    );
    let status = r.wait();
    assert_eq!(status.code(), Some(0), "stderr: {}", r.stderr());
    let lines: Vec<Value> = std::iter::from_fn(|| r.lines.recv_timeout(TIMEOUT).ok()).map(|l| serde_json::from_str(&l).unwrap()).collect();
    assert!(!lines.is_empty());
    for v in &lines {
        assert_eq!((v["mode"].as_str(), v["bytes"].as_u64(), &v["session_dir"]), (Some("preview"), Some(0), &Value::Null), "{v}");
    }
    assert!(lines.last().unwrap()["hesai"]["packets"].as_u64().unwrap() > 0);
    let left: Vec<_> = std::fs::read_dir(tmp.path()).unwrap().map(|e| e.unwrap().file_name()).collect();
    assert_eq!(left, [std::ffi::OsString::from("mini.pcap")], "preview left files behind");
}

#[test]
fn status_file_written_and_removed() {
    let tmp = tempfile::tempdir().unwrap();
    let (status_file, pid_file) = (tmp.path().join("run/status.json"), tmp.path().join("run/rigd.pid"));
    std::fs::create_dir(tmp.path().join("run")).unwrap();
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--status-file", status_file.to_str().unwrap(), "--pid-file", pid_file.to_str().unwrap()]);
    let pid = r.child.id();
    r.wait_for_data();
    let deadline = Instant::now() + TIMEOUT;
    let v = loop {
        // Atomic rename: the file is either absent or complete JSON, never torn.
        if let Ok(b) = std::fs::read(&status_file) {
            let v: Value = serde_json::from_slice(&b).unwrap_or_else(|e| panic!("torn status file: {e}"));
            if v["bytes"].as_u64().unwrap_or(0) > 0 {
                break v;
            }
        }
        assert!(Instant::now() < deadline, "no status file with data");
        std::thread::sleep(Duration::from_millis(20));
    };
    assert_eq!(std::fs::read_to_string(&pid_file).unwrap().trim(), pid.to_string());
    assert_eq!((v["pid"].as_u64(), v["mode"].as_str()), (Some(pid as u64), Some("record")));
    assert!(v["started_utc"].is_string() && v["tap_dropped"].as_u64() == Some(0), "{v}");
    for k in ["t", "hesai", "livox", "bytes", "free_bytes", "eta_full_s", "stalled"] {
        assert!(v.get(k).is_some(), "status file lacks {k}: {v}");
    }
    assert_eq!(PathBuf::from(v["session_dir"].as_str().unwrap()), session_dir(&tmp.path().join("root")));
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0));
    // Only the correction file stays (the next run overwrites it; the status file points to it).
    let left: Vec<_> = std::fs::read_dir(tmp.path().join("run")).unwrap().map(|e| e.unwrap().file_name()).collect();
    assert_eq!(left, [std::ffi::OsString::from("hesai_correction.csv")], "left behind: {left:?}");
}

#[test]
fn bogus_host_ip_exits_4_before_discovery() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path().join("root");
    let t = Instant::now();
    let pid_file = tmp.path().join("rigd.pid");
    let args = ["record", "--no-hesai", "--host-ip", "10.255.255.1", "--root", root.to_str().unwrap(), "--name", "t", "--pid-file", pid_file.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &args);
    let status = r.wait_within(Duration::from_secs(5));
    let err = r.stderr();
    assert_eq!(status.code(), Some(4), "stderr: {err}");
    assert!(t.elapsed() < Duration::from_secs(2), "took {:?}: discovery ran", t.elapsed()); // discovery alone waits 2 s
    assert!(err.contains("10.255.255.1") && !err.contains("discovery"), "stderr: {err}");
    assert!(!root.exists(), "session folder created");
    assert!(!pid_file.exists(), "pid file written before the setup checks passed");
}

/// The pid file is written once setup passed, and removed when a sensor then fails to start.
#[test]
fn pid_file_removed_on_start_failure() {
    let tmp = tempfile::tempdir().unwrap();
    let pid_file = tmp.path().join("rigd.pid");
    let root = tmp.path().join("root");
    let args = ["record", "--root", root.to_str().unwrap(), "--name", "t", "--pid-file", pid_file.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--replay-pcap", "/nonexistent.pcap"]].concat());
    let status = r.wait();
    let err = r.stderr();
    assert_eq!(status.code(), Some(4), "stderr: {err}");
    assert!(err.contains("start failed"), "stderr: {err}");
    assert!(!pid_file.exists(), "pid file left behind");
}

fn read_status(p: &Path) -> Option<Value> {
    let b = std::fs::read(p).ok()?;
    Some(serde_json::from_slice(&b).unwrap_or_else(|e| panic!("torn status file: {e}")))
}

/// Polls the status file until `cond` holds; returns that status.
fn wait_status(p: &Path, cond: impl Fn(&Value) -> bool) -> Value {
    let deadline = Instant::now() + TIMEOUT;
    loop {
        if let Some(v) = read_status(p).filter(&cond) {
            return v;
        }
        assert!(Instant::now() < deadline, "status condition never met; last: {:?}", read_status(p));
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn status_file_reports_starting_then_running() {
    let tmp = tempfile::tempdir().unwrap();
    let status_file = tmp.path().join("status.json");
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--replay-start-delay", "1.5", "--status-file", status_file.to_str().unwrap()]);
    let pid = r.child.id() as u64;
    let v = wait_status(&status_file, |_| true);
    assert_eq!((v["state"].as_str(), v["pid"].as_u64(), v["mode"].as_str()), (Some("starting"), Some(pid), Some("record")), "{v}");
    let v = wait_status(&status_file, |v| v["state"] != "starting");
    assert_eq!((v["state"].as_str(), v["pid"].as_u64()), (Some("running"), Some(pid)), "{v}");
    assert!(v["hesai"].is_object() && v["session_dir"].is_string(), "{v}");
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    assert!(!status_file.exists(), "status file left after a clean exit");
}

/// Uses the hidden `--replay-correction`: the replayed Hesai reports that CSV as its `correction_csv`,
/// as the live driver does with the one fetched over PTC.
#[test]
fn preview_writes_hesai_correction_file() {
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap(tmp.path());
    std::fs::create_dir(tmp.path().join("run")).unwrap();
    let status_file = tmp.path().join("run/status.json");
    let args = ["preview", "--loop", "--status-file", status_file.to_str().unwrap(), "--replay-pcap", pcap.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--replay-correction", CORRECTION]].concat());
    let v = wait_status(&status_file, |v| v["state"] == "running");
    let path = PathBuf::from(v["hesai_correction"].as_str().unwrap_or_else(|| panic!("no hesai_correction: {v}")));
    assert!(path.is_absolute(), "{path:?}");
    assert_eq!(path, tmp.path().canonicalize().unwrap().join("run/hesai_correction.csv"));
    assert_eq!(std::fs::read(&path).unwrap(), std::fs::read(CORRECTION).unwrap());
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());

    // Without a Hesai the field is null.
    let args = ["preview", "--no-hesai", "--loop", "--status-file", status_file.to_str().unwrap(), "--replay-pcap", pcap.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--replay-correction", CORRECTION]].concat());
    let v = wait_status(&status_file, |v| v["state"] == "running");
    assert!(v.get("hesai_correction").is_some_and(Value::is_null), "{v}");
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
}

/// The status carries a compact `sensors` entry per running sensor (replay: model "replay", unknown fields null).
#[test]
fn status_carries_sensor_meta() {
    let tmp = tempfile::tempdir().unwrap();
    let pcap = mini_pcap(tmp.path());
    std::fs::create_dir(tmp.path().join("run")).unwrap();
    let status_file = tmp.path().join("run/status.json");
    let args = ["preview", "--loop", "--status-file", status_file.to_str().unwrap(), "--replay-pcap", pcap.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--replay-correction", CORRECTION]].concat());
    let v = wait_status(&status_file, |v| v["state"] == "running");
    let s = &v["sensors"];
    assert_eq!(s["hesai"]["model"], "replay", "{v}");
    assert_eq!(s["livox"]["model"], "replay", "{v}");
    assert!(s["hesai"]["firmware"].is_null() && s["hesai"]["spin_rpm"].is_null() && s["livox"]["serial"].is_null(), "{v}");
    assert!(s["hesai"].get("correction_csv").is_none(), "the status line must stay small: {v}");
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
}

#[test]
fn failed_start_leaves_failed_status() {
    let tmp = tempfile::tempdir().unwrap();
    let (status_file, pid_file) = (tmp.path().join("status.json"), tmp.path().join("rigd.pid"));
    let root = tmp.path().join("root");
    // If something else already holds 2368 the port is busy all the same.
    let _held = UdpSocket::bind("0.0.0.0:2368");
    let args = ["record", "--no-livox", "--root", root.to_str().unwrap(), "--name", "t", "--status-file", status_file.to_str().unwrap()];
    let mut r = Rigd::spawn(tmp.path(), &[&args[..], &["--pid-file", pid_file.to_str().unwrap()]].concat());
    let status = r.wait();
    let err = r.stderr();
    assert_eq!(status.code(), Some(2), "stderr: {err}");
    let v = read_status(&status_file).expect("failed status kept");
    assert_eq!((v["state"].as_str(), v["exit_code"].as_i64(), v["mode"].as_str()), (Some("failed"), Some(2), Some("record")), "{v}");
    assert!(v["error"].as_str().unwrap().contains("2368"), "{v}");
    assert_eq!(v["pid"].as_u64(), Some(r.child.id() as u64));
    assert!(!pid_file.exists(), "pid file left behind");
}

/// A disk-full stop after the session started: the failed status still says where the session is.
#[test]
fn failed_after_session_keeps_session_dir() {
    let tmp = tempfile::tempdir().unwrap();
    let status_file = tmp.path().join("status.json");
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--min-free-bytes", &u64::MAX.to_string(), "--status-file", status_file.to_str().unwrap()]);
    assert_eq!(r.wait().code(), Some(3), "stderr: {}", r.stderr());
    let v = read_status(&status_file).expect("failed status kept");
    assert_eq!((v["state"].as_str(), v["exit_code"].as_i64(), v["stop_reason"].as_str()), (Some("failed"), Some(3), Some("disk_full")), "{v}");
    assert_eq!(PathBuf::from(v["session_dir"].as_str().unwrap()), session_dir(&tmp.path().join("root")));
    assert!(!v["error"].as_str().unwrap().is_empty());
    let left: Vec<_> = std::fs::read_dir(tmp.path()).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).filter(|n| n.ends_with(".tmp")).collect();
    assert!(left.is_empty(), "temp files left: {left:?}");
}

/// The replay paces at 0.2 datagrams/s, so stopping joins a sensor thread asleep for up to 5 s: the
/// `stopping` state is visible that long.
#[test]
fn stopping_state_written() {
    let tmp = tempfile::tempdir().unwrap();
    let status_file = tmp.path().join("status.json");
    let mut r = Rigd::replay(tmp.path(), &["--loop", "--rate", "0.2", "--status-file", status_file.to_str().unwrap()]);
    wait_status(&status_file, |v| v["state"] == "running");
    sigterm(&r.child);
    let v = wait_status(&status_file, |v| v["state"] != "running");
    assert_eq!((v["state"].as_str(), v["stop_reason"].as_str()), (Some("stopping"), Some("user")), "{v}");
    assert_eq!(PathBuf::from(v["session_dir"].as_str().unwrap()), session_dir(&tmp.path().join("root")));
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    assert!(!status_file.exists(), "removed after a clean stop");
}

/// A second rigd on the same status file, refused for a busy port, leaves the live one's status alone.
#[test]
fn second_rigd_does_not_clobber_live_status() {
    let tmp = tempfile::tempdir().unwrap();
    let status_file = tmp.path().join("status.json");
    let mut a = Rigd::replay(tmp.path(), &["--loop", "--status-file", status_file.to_str().unwrap()]);
    let a_pid = a.child.id() as u64;
    wait_status(&status_file, |v| v["state"] == "running");
    let _held = UdpSocket::bind("0.0.0.0:2368"); // busy either way
    let root_b = tmp.path().join("root_b");
    let mut b = Rigd::spawn(tmp.path(), &["record", "--no-livox", "--root", root_b.to_str().unwrap(), "--name", "b", "--status-file", status_file.to_str().unwrap()]);
    assert_eq!(b.wait().code(), Some(2));
    assert!(b.stderr().contains("belongs to a running rigd"));
    let v = read_status(&status_file).expect("live status still there");
    assert_eq!((v["pid"].as_u64(), v["state"].as_str()), (Some(a_pid), Some("running")), "{v}");
    sigterm(&a.child);
    assert_eq!(a.wait().code(), Some(0), "stderr: {}", a.stderr());
    assert!(!status_file.exists());
}

// ---------------------------------------------------------------- ZED children (a fake lynx-zed, no camera)

/// Stands in for `python3 -m lynx_recorder.zed.capture`: writes its status where lynx-zed does (with its argv and
/// PYTHONPATH), copies `$FAKE_ZED_SRC/zed_{imu,frame}.rpk` into `--out` as `<name>_*.rpk` plus a `<name>.svo2` when
/// recording, exits 1 after `$FAKE_ZED_EXIT_AFTER` s, and 0 with state `stopped` on SIGTERM.
const FAKE_ZED: &str = r#"#!/usr/bin/env python3
import json, os, shutil, signal, sys, time
a = sys.argv[1:]
assert a[:2] == ['-m', 'lynx_recorder.zed.capture'], a
opt = lambda k: a[a.index(k) + 1] if k in a else None
serial, name, out = opt('--serial'), opt('--name'), opt('--out')
run = f'/run/user/{os.getuid()}'
path = os.path.join(run if os.path.isdir(run) else '/tmp', f'lynx-zed-{serial}.json')
stop = []
signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
def st(state):
    with open(path + '.tmp', 'w') as f:
        json.dump({'serial': int(serial), 'state': state, 'pid': os.getpid(), 'updated_ns': time.time_ns(), 'fps': 30.0,
                   'argv': a, 'pythonpath': os.environ.get('PYTHONPATH'), 'imu_quat_xyzw': [0, 0, 0, 1], 'error': None}, f)
    os.replace(path + '.tmp', path)
flag = os.environ.get('FAKE_ZED_FAIL_ONCE')
if flag and not os.path.exists(flag):  # first run: fails before writing anything, like a camera not found
    open(flag, 'w').close()
    st('failed')
    sys.exit(1)
if '--record' in a:
    for suf in ('_imu.rpk', '_frame.rpk'):
        shutil.copy(os.path.join(os.environ['FAKE_ZED_SRC'], 'zed' + suf), os.path.join(out, name + suf))
    open(os.path.join(out, name + '.svo2'), 'wb').write(b'svo')
die, t0 = float(os.environ.get('FAKE_ZED_EXIT_AFTER', '1e9')), time.monotonic()
while not stop:
    st('running')
    if time.monotonic() - t0 > die:
        st('failed')
        sys.exit(1)
    time.sleep(0.1)
st('stopped')
"#;

struct FakeZed {
    script: PathBuf,
    src: PathBuf,
    serial: u64,
}

impl FakeZed {
    /// The script and its source streams (3 IMU records, 2 frame records) in `dir`.
    fn new(dir: &Path, serial: u64) -> Self {
        use std::os::unix::fs::PermissionsExt;
        let script = dir.join("fake-lynx-zed");
        std::fs::write(&script, FAKE_ZED).unwrap();
        std::fs::set_permissions(&script, std::fs::Permissions::from_mode(0o755)).unwrap();
        let src = dir.join("zed_src");
        std::fs::create_dir(&src).unwrap();
        for (file, kind, n) in [("zed_imu.rpk", rig_rec::KIND_ZED_IMU, 3), ("zed_frame.rpk", rig_rec::KIND_ZED_FRAME, 2)] {
            let mut w = rig_rec::StreamWriter::create(&src.join(file)).unwrap();
            for i in 0..n {
                let h = rig_rec::RecHeader { host_rx_ns: T0 + i, sensor_ts_ns: T0 + i, sync: 0, kind, len: 0 };
                w.append(h, &[kind; 8]).unwrap();
            }
            w.flush_sync().unwrap();
        }
        let _ = std::fs::remove_file(rigd::zed::status_path(serial));
        Self { script, src, serial }
    }

    fn args(&self) -> Vec<String> {
        let s = self.serial;
        ["--streams", &format!("zed_{s}_imu,zed_{s}_frame"), "--zed", &format!("{s}:HD720:30"), "--zed-python", self.script.to_str().unwrap(), "--zed-app-dir", "/fake/app"]
            .map(String::from)
            .to_vec()
    }

    fn env(&self) -> [(&str, &str); 1] {
        [("FAKE_ZED_SRC", self.src.to_str().unwrap())]
    }

    fn status_file(&self) -> Value {
        serde_json::from_slice(&std::fs::read(rigd::zed::status_path(self.serial)).unwrap()).unwrap()
    }
}

impl Drop for FakeZed {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(rigd::zed::status_path(self.serial));
    }
}

/// The first status line `f` accepts.
fn wait_line(r: &Rigd, f: impl Fn(&Value) -> bool) -> Value {
    let deadline = Instant::now() + TIMEOUT;
    while let Some(left) = deadline.checked_duration_since(Instant::now()) {
        let Ok(l) = r.lines.recv_timeout(left) else { break };
        let v: Value = serde_json::from_str(&l).unwrap();
        if f(&v) {
            return v;
        }
    }
    panic!("no matching status line within {TIMEOUT:?}");
}

/// Record with a ZED: rigd runs lynx-zed with --record into the session folder, merges its status, stops it with
/// SIGTERM, and lists its streams (readable) and SVO2 in session.json.
#[test]
fn zed_child_recorded_into_session() {
    let tmp = tempfile::tempdir().unwrap();
    let fake = FakeZed::new(tmp.path(), 99_000_001);
    let root = tmp.path().join("root");
    let mut args = vec!["record", "--root", root.to_str().unwrap(), "--name", "t", "--no-hesai", "--no-livox"].iter().map(|s| s.to_string()).collect::<Vec<_>>();
    args.extend(fake.args());
    let mut r = Rigd::spawn_env(tmp.path(), &args.iter().map(String::as_str).collect::<Vec<_>>(), &fake.env());
    let v = wait_line(&r, |v| v["zed"]["99000001"]["state"] == "running");
    let z = &v["zed"]["99000001"];
    assert_eq!((z["supervisor"].as_str(), z["restarts"].as_u64(), z["name"].as_str()), (Some("running"), Some(0), Some("zed_99000001")), "{z}");
    assert_eq!(z["imu_quat_xyzw"], serde_json::json!([0, 0, 0, 1]));
    assert_eq!(z["pythonpath"].as_str().unwrap().split(':').next(), Some("/fake/app"));
    let argv: Vec<&str> = z["argv"].as_array().unwrap().iter().map(|a| a.as_str().unwrap()).collect();
    let dir = session_dir(&root);
    assert!(argv.windows(2).any(|w| w == ["--out", dir.to_str().unwrap()]) && argv.contains(&"--record"), "{argv:?}");
    sigterm(&r.child);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    assert_eq!(fake.status_file()["state"], "stopped", "the child got SIGTERM and stopped cleanly");
    let s = SessionReader::open(&dir).unwrap();
    for (name, kind, n) in [("zed_99000001_imu", 5, 3), ("zed_99000001_frame", 6, 2)] {
        let m = &s.session().streams[name];
        assert_eq!((m.kind, m.packets), (kind, n), "{name}");
        assert_eq!(s.stream(name).unwrap().iter().count(), n as usize);
    }
    let m = s.session().sensors.iter().find(|m| m.id == "zed_99000001").expect("zed sensor entry");
    assert_eq!(m.streams, ["zed_99000001_imu", "zed_99000001_frame"]);
    assert_eq!(m.settings["svo2"], "zed_99000001.svo2");
    assert!(dir.join("zed_99000001.svo2").exists());
}

/// A child that dies is restarted after the backoff; in record mode each run gets its own files, all listed.
#[test]
fn zed_child_restarted_with_new_segment() {
    let tmp = tempfile::tempdir().unwrap();
    let fake = FakeZed::new(tmp.path(), 99_000_002);
    let root = tmp.path().join("root");
    let mut args = vec!["record", "--root", root.to_str().unwrap(), "--name", "t", "--duration", "4"].iter().map(|s| s.to_string()).collect::<Vec<_>>();
    args.extend(fake.args());
    let mut env = fake.env().to_vec();
    env.push(("FAKE_ZED_EXIT_AFTER", "0.3"));
    let mut r = Rigd::spawn_env(tmp.path(), &args.iter().map(String::as_str).collect::<Vec<_>>(), &env);
    let v = wait_line(&r, |v| v["zed"]["99000002"]["restarts"].as_u64() >= Some(1));
    assert!(v["zed"]["99000002"]["last_exit"].as_str().unwrap().contains("exited unexpectedly"), "{v}");
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    let dir = session_dir(&root);
    let s = SessionReader::open(&dir).unwrap();
    for n in ["zed_99000002_imu", "zed_99000002_r1_imu", "zed_99000002_r1_frame"] {
        assert_eq!(s.stream(n).map(|r| r.iter().count() > 0), Some(true), "{n}: {:?}", s.session().streams.keys());
    }
    let m = s.session().sensors.iter().find(|m| m.id == "zed_99000002").unwrap();
    assert_eq!(m.settings["svo2_parts"][1], "zed_99000002_r1.svo2");
}

/// kill -9 rigd: its lynx-zed goes too (PR_SET_PDEATHSIG).
#[test]
fn zed_child_dies_with_rigd() {
    let tmp = tempfile::tempdir().unwrap();
    let fake = FakeZed::new(tmp.path(), 99_000_003);
    let mut args = vec!["preview".to_string()];
    args.extend(fake.args());
    let mut r = Rigd::spawn_env(tmp.path(), &args.iter().map(String::as_str).collect::<Vec<_>>(), &fake.env());
    let v = wait_line(&r, |v| v["zed"]["99000003"]["state"] == "running");
    let pid = v["zed"]["99000003"]["child_pid"].as_u64().unwrap();
    r.child.kill().unwrap();
    r.child.wait().unwrap();
    let gone = || std::fs::read_to_string(format!("/proc/{pid}/stat")).map_or(true, |s| s.rsplit(')').next().unwrap().trim_start().starts_with('Z'));
    let deadline = Instant::now() + Duration::from_secs(5);
    while !gone() && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(50));
    }
    assert!(gone(), "lynx-zed {pid} outlived rigd");
    assert_eq!(fake.status_file()["state"], "stopped", "it got SIGTERM, not SIGKILL");
}

#[test]
fn zed_stream_names_are_checked() {
    let tmp = tempfile::tempdir().unwrap();
    for bad in [&["--streams", "zed_x_imu"][..], &["--zed", "1:HD4K:30"]] {
        let mut args = vec!["preview"];
        args.extend(bad);
        let mut r = Rigd::spawn(tmp.path(), &args);
        assert_eq!(r.wait().code(), Some(1), "{bad:?}");
        assert!(r.stderr().contains("zed"), "{bad:?}");
    }
}

/// A run that failed before writing anything leaves the camera's plain file names to the restart.
#[test]
fn zed_restart_after_early_failure_keeps_base_name() {
    let tmp = tempfile::tempdir().unwrap();
    let fake = FakeZed::new(tmp.path(), 99_000_004);
    let root = tmp.path().join("root");
    let flag = tmp.path().join("failed_once");
    let mut args = vec!["record", "--root", root.to_str().unwrap(), "--name", "t", "--duration", "4"].iter().map(|s| s.to_string()).collect::<Vec<_>>();
    args.extend(fake.args());
    let mut env = fake.env().to_vec();
    env.push(("FAKE_ZED_FAIL_ONCE", flag.to_str().unwrap()));
    let mut r = Rigd::spawn_env(tmp.path(), &args.iter().map(String::as_str).collect::<Vec<_>>(), &env);
    assert_eq!(r.wait().code(), Some(0), "stderr: {}", r.stderr());
    assert!(flag.exists());
    let s = SessionReader::open(&session_dir(&root)).unwrap();
    let m = s.session().sensors.iter().find(|m| m.id == "zed_99000004").unwrap();
    assert_eq!(m.streams, ["zed_99000004_imu", "zed_99000004_frame"]);
    assert_eq!(m.settings["svo2"], "zed_99000004.svo2");
    assert_eq!(m.settings["final_status"]["restarts"], 1);
}

/// Lidars switched off must not stop the rest: an unreachable Hesai and Livox are skipped (reported in
/// `skipped_sensors`) and the camera still runs.
#[test]
fn unreachable_lidars_are_skipped_not_fatal() {
    let tmp = tempfile::tempdir().unwrap();
    let fake = FakeZed::new(tmp.path(), 99_000_009);
    // 127.0.0.1: nothing listens on the Hesai PTC port, and no Livox answers discovery.
    let mut args = ["preview", "--hesai-ip", "127.0.0.1", "--livox-ip", "127.0.0.2", "--host-ip", "127.0.0.1"].map(String::from).to_vec();
    args.extend(fake.args());
    let i = args.iter().position(|a| a == "--streams").unwrap() + 1;
    args[i] = format!("hesai,livox_points,{}", args[i]);
    let r = Rigd::spawn_env(tmp.path(), &args.iter().map(String::as_str).collect::<Vec<_>>(), &fake.env());
    let v = wait_line(&r, |v| v["state"] == "running" && v["zed"]["99000009"]["state"] == "running");
    let skipped: Vec<&str> = v["skipped_sensors"].as_array().unwrap().iter().map(|s| s["sensor"].as_str().unwrap()).collect();
    assert_eq!(skipped, ["hesai", "livox"], "{v}");
}
