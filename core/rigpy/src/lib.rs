//! Python bindings: session reading, frame decoding and live (tap) assembly. Arrays come out as
//! numpy; decoding runs with the GIL released.
use numpy::{IntoPyArray, PyArrayMethods, PyReadonlyArray2};
use pyo3::exceptions::{PyIOError, PyIndexError, PyKeyError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use rig_proto::{
    decode_hesai, decode_livox_imu, decode_livox_points, parse_hesai, parse_livox, HesaiCorrection, HesaiFramer,
    LivoxFramer, Point,
};
use rig_proto::sbg::{self, Log};
use rig_rec::{RecHeader, SessionReader, StreamReader, KIND_HESAI, KIND_LIVOX_IMU, KIND_LIVOX_POINTS, KIND_SBG, STREAMS};
use rig_proto::sbg::FixType;
use socket2::{Domain, SockAddr, Socket, Type};
use std::collections::VecDeque;
use std::io::ErrorKind;
use std::os::fd::OwnedFd;
use std::os::unix::net::UnixDatagram;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::Duration;

const HDR: usize = 20;
const LIVOX_PERIOD_NS: u64 = 100_000_000;

/// One frame's points as columns, built without the GIL.
#[derive(Default)]
struct Cols {
    xyz: Vec<f32>,
    intensity: Vec<f32>,
    t_ns: Vec<u64>,
    ring_or_tag: Vec<u16>,
    sync: Vec<u8>,
}

impl Cols {
    fn push(&mut self, pts: &[Point], sync: u8) {
        for p in pts {
            self.xyz.extend_from_slice(&[p.x, p.y, p.z]);
            self.intensity.push(p.intensity);
            self.t_ns.push(p.t_ns);
            self.ring_or_tag.push(if p.source == 0 { p.ring } else { p.tag as u16 });
            self.sync.push(sync);
        }
    }

    fn into_dict(self, py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
        let d = PyDict::new(py);
        let n = self.intensity.len();
        d.set_item("xyz", self.xyz.into_pyarray(py).reshape([n, 3])?)?;
        d.set_item("intensity", self.intensity.into_pyarray(py))?;
        d.set_item("t_ns", self.t_ns.into_pyarray(py))?;
        d.set_item("ring_or_tag", self.ring_or_tag.into_pyarray(py))?;
        d.set_item("sync", self.sync.into_pyarray(py))?;
        Ok(d)
    }
}

#[derive(Default)]
struct Imu {
    t_ns: Vec<u64>,
    host_ns: Vec<u64>,
    gyro: Vec<f32>,
    acc: Vec<f32>,
}

impl Imu {
    fn push(&mut self, pay: &[u8], host_ns: u64) {
        if let Some(s) = parse_livox(pay).ok().as_ref().and_then(decode_livox_imu) {
            self.t_ns.push(s.t_ns);
            self.host_ns.push(host_ns);
            self.gyro.extend_from_slice(&s.gyro);
            self.acc.extend_from_slice(&s.acc);
        }
    }

    fn into_dict(self, py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
        let d = PyDict::new(py);
        let n = self.t_ns.len();
        d.set_item("t_ns", self.t_ns.into_pyarray(py))?;
        d.set_item("host_ns", self.host_ns.into_pyarray(py))?;
        d.set_item("gyro", self.gyro.into_pyarray(py).reshape([n, 3])?)?;
        d.set_item("acc", self.acc.into_pyarray(py).reshape([n, 3])?)?;
        Ok(d)
    }
}

/// SBG IMU_SHORT and EKF_QUAT samples: rigd taps every sbgECom frame as a kind-4 record (the whole frame: sync, id,
/// class, len, payload, crc, etx), stamped with the unwrapped device time in `sensor_ts_ns`.
#[derive(Default)]
struct Sbg {
    imu_t: Vec<u64>,
    imu_host: Vec<u64>,
    gyro: Vec<f32>, // rad/s
    acc: Vec<f32>,  // m/s^2
    temp: Vec<f32>, // deg C
    q_t: Vec<u64>,
    q_host: Vec<u64>,
    q: Vec<f32>,     // w x y z, body (x fwd, y right, z down) -> NED
    q_std: Vec<f32>, // roll, pitch, yaw 1-sigma, rad
}

impl Sbg {
    fn push(&mut self, h: &RecHeader, frame: &[u8]) {
        let Some(len) = frame.get(4..6).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize) else { return };
        let Some(body) = frame.get(6..6 + len) else { return };
        match sbg::decode(frame[3], frame[2], body) {
            Some(Log::ImuShort(m)) => {
                self.imu_t.push(h.sensor_ts_ns);
                self.imu_host.push(h.host_rx_ns);
                self.gyro.extend(m.gyro.map(|v| v as f32));
                self.acc.extend(m.accel.map(|v| v as f32));
                self.temp.push(m.temp_c);
            }
            Some(Log::EkfQuat(m)) => {
                self.q_t.push(h.sensor_ts_ns);
                self.q_host.push(h.host_rx_ns);
                self.q.extend(m.q);
                self.q_std.extend([m.roll_std, m.pitch_std, m.yaw_std]);
            }
            _ => {}
        }
    }

    fn is_empty(&self) -> bool {
        self.imu_t.is_empty() && self.q_t.is_empty()
    }

    /// Appends `o`, then keeps only the newest `cap` samples of each kind.
    fn extend(&mut self, o: Sbg, cap: usize) {
        self.imu_t.extend(o.imu_t);
        self.imu_host.extend(o.imu_host);
        self.gyro.extend(o.gyro);
        self.acc.extend(o.acc);
        self.temp.extend(o.temp);
        self.q_t.extend(o.q_t);
        self.q_host.extend(o.q_host);
        self.q.extend(o.q);
        self.q_std.extend(o.q_std);
        let k = self.imu_t.len().saturating_sub(cap);
        if k > 0 {
            self.imu_t.drain(..k);
            self.imu_host.drain(..k);
            self.gyro.drain(..3 * k);
            self.acc.drain(..3 * k);
            self.temp.drain(..k);
        }
        let k = self.q_t.len().saturating_sub(cap);
        if k > 0 {
            self.q_t.drain(..k);
            self.q_host.drain(..k);
            self.q.drain(..4 * k);
            self.q_std.drain(..3 * k);
        }
    }

    /// `{"stream": "sbg_imu", t_ns, host_ns, gyro, acc, temp_c}` and `{"stream": "sbg_quat", t_ns, host_ns, q, std}`,
    /// each only when it has samples.
    fn append_dicts(self, py: Python<'_>, out: &Bound<'_, PyList>) -> PyResult<()> {
        let (n, m) = (self.imu_t.len(), self.q_t.len());
        if n > 0 {
            let d = PyDict::new(py);
            d.set_item("stream", "sbg_imu")?;
            d.set_item("t_ns", self.imu_t.into_pyarray(py))?;
            d.set_item("host_ns", self.imu_host.into_pyarray(py))?;
            d.set_item("gyro", self.gyro.into_pyarray(py).reshape([n, 3])?)?;
            d.set_item("acc", self.acc.into_pyarray(py).reshape([n, 3])?)?;
            d.set_item("temp_c", self.temp.into_pyarray(py))?;
            out.append(d)?;
        }
        if m > 0 {
            let d = PyDict::new(py);
            d.set_item("stream", "sbg_quat")?;
            d.set_item("t_ns", self.q_t.into_pyarray(py))?;
            d.set_item("host_ns", self.q_host.into_pyarray(py))?;
            d.set_item("q", self.q.into_pyarray(py).reshape([m, 4])?)?;
            d.set_item("std", self.q_std.into_pyarray(py).reshape([m, 3])?)?;
            out.append(d)?;
        }
        Ok(())
    }
}

/// SBG EKF_NAV (the INS solution) and GPS1_POS (the raw GNSS fix) samples from a recorded session.
#[derive(Default)]
struct Ins {
    nav_t: Vec<u64>,
    nav_host: Vec<u64>,
    nav_llh: Vec<f64>, // lat, lon (deg), alt (m above MSL)
    nav_vel: Vec<f32>, // north, east, down m/s
    nav_std: Vec<f32>, // lat, lon, alt 1-sigma m
    nav_status: Vec<u32>,
    gnss_t: Vec<u64>,
    gnss_host: Vec<u64>,
    gnss_llh: Vec<f64>,
    gnss_std: Vec<f32>,
    gnss_fix: Vec<u8>, // sbgECom fix type: 0 none, 2 single, 3 DGPS, 6 RTK float, 7 RTK fixed, ... (FixType::from_u8)
    gnss_sv: Vec<u8>,  // satellites used, 255 = not reported
}

impl Ins {
    fn push(&mut self, h: &RecHeader, frame: &[u8]) {
        let Some(len) = frame.get(4..6).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize) else { return };
        let Some(body) = frame.get(6..6 + len) else { return };
        match sbg::decode(frame[3], frame[2], body) {
            Some(Log::EkfNav(m)) => {
                self.nav_t.push(h.sensor_ts_ns);
                self.nav_host.push(h.host_rx_ns);
                self.nav_llh.extend([m.lat, m.lon, m.alt]);
                self.nav_vel.extend(m.vel);
                self.nav_std.extend(m.pos_std);
                self.nav_status.push(m.solution_status);
            }
            Some(Log::GnssPos(m)) => {
                self.gnss_t.push(h.sensor_ts_ns);
                self.gnss_host.push(h.host_rx_ns);
                self.gnss_llh.extend([m.lat, m.lon, m.alt]);
                self.gnss_std.extend(m.pos_std);
                self.gnss_fix.push(fix_code(m.fix_type));
                self.gnss_sv.push(m.num_sv_used.unwrap_or(255));
            }
            _ => {}
        }
    }

    /// `{"stream": "sbg_nav", t_ns, host_ns, llh, vel_ned, pos_std, status}` and
    /// `{"stream": "sbg_gnss", t_ns, host_ns, llh, pos_std, fix_type, num_sv}`, each only when it has samples.
    fn append_dicts(self, py: Python<'_>, out: &Bound<'_, PyList>) -> PyResult<()> {
        let (n, m) = (self.nav_t.len(), self.gnss_t.len());
        if n > 0 {
            let d = PyDict::new(py);
            d.set_item("stream", "sbg_nav")?;
            d.set_item("t_ns", self.nav_t.into_pyarray(py))?;
            d.set_item("host_ns", self.nav_host.into_pyarray(py))?;
            d.set_item("llh", self.nav_llh.into_pyarray(py).reshape([n, 3])?)?;
            d.set_item("vel_ned", self.nav_vel.into_pyarray(py).reshape([n, 3])?)?;
            d.set_item("pos_std", self.nav_std.into_pyarray(py).reshape([n, 3])?)?;
            d.set_item("status", self.nav_status.into_pyarray(py))?;
            out.append(d)?;
        }
        if m > 0 {
            let d = PyDict::new(py);
            d.set_item("stream", "sbg_gnss")?;
            d.set_item("t_ns", self.gnss_t.into_pyarray(py))?;
            d.set_item("host_ns", self.gnss_host.into_pyarray(py))?;
            d.set_item("llh", self.gnss_llh.into_pyarray(py).reshape([m, 3])?)?;
            d.set_item("pos_std", self.gnss_std.into_pyarray(py).reshape([m, 3])?)?;
            d.set_item("fix_type", self.gnss_fix.into_pyarray(py))?;
            d.set_item("num_sv", self.gnss_sv.into_pyarray(py))?;
            out.append(d)?;
        }
        Ok(())
    }
}

fn fix_code(f: FixType) -> u8 {
    use FixType::*;
    match f {
        NoSolution => 0,
        Unknown => 1,
        Single => 2,
        PsrDiff => 3,
        Sbas => 4,
        Omnistar => 5,
        RtkFloat => 6,
        RtkInt => 7,
        PppFloat => 8,
        PppInt => 9,
        FixedLoc => 10,
        Other(o) => o,
    }
}

/// Decodes one point record into `cols`. The one rule shared by `read_frame` and `LiveAssembler`:
/// unparseable Hesai and Livox records with sensor time 0 (skipped by the index) add nothing.
fn decode_record(h: &RecHeader, pay: &[u8], corr: Option<&HesaiCorrection>, tmp: &mut Vec<Point>, cols: &mut Cols) {
    tmp.clear();
    match h.kind {
        KIND_HESAI => {
            if let (Some(c), Ok(p)) = (corr, parse_hesai(pay)) {
                decode_hesai(&p, c, tmp);
            }
        }
        KIND_LIVOX_POINTS if h.sensor_ts_ns != 0 => {
            if let Ok(p) = parse_livox(pay) {
                decode_livox_points(&p, tmp);
            }
        }
        _ => {}
    }
    cols.push(tmp, h.sync);
}

fn json_loads<'py>(py: Python<'py>, s: &str) -> PyResult<Bound<'py, PyAny>> {
    py.import("json")?.call_method1("loads", (s,))
}

/// A recorded session (open or closed). Opening a closed session with its `.idx` files is fast.
#[pyclass(frozen)]
struct Session {
    rd: Arc<SessionReader>,
    corr: Option<Arc<HesaiCorrection>>,
    dir: PathBuf,
}

impl Session {
    fn check(&self, stream: &str) -> PyResult<()> {
        match self.rd.stream(stream) {
            Some(_) => Ok(()),
            None => Err(PyKeyError::new_err(format!("stream {stream:?} not in session"))),
        }
    }

    fn frame_cols(&self, stream: &str, i: usize) -> PyResult<Cols> {
        let r = self.rd.stream(stream).ok_or_else(|| PyKeyError::new_err(format!("stream {stream:?} not in session")))?;
        let idx = self.rd.frame_index(stream);
        let a = idx.get(i).ok_or_else(|| PyIndexError::new_err(format!("frame {i} out of range ({})", idx.len())))?.offset;
        let end = idx.get(i + 1).map_or(r.data_end(), |e| e.offset);
        let kind = r.read_at(a).map(|(h, _)| h.kind);
        match kind {
            Some(KIND_LIVOX_POINTS) => {}
            Some(KIND_HESAI) if self.corr.is_none() => {
                return Err(PyValueError::new_err("no usable hesai_correction.dat in session"))
            }
            Some(KIND_HESAI) => {}
            _ => return Err(PyValueError::new_err(format!("stream {stream:?} has no points"))),
        }
        let mut cols = Cols::default();
        let mut tmp = Vec::with_capacity(400);
        let mut off = a;
        while off < end {
            let Some((h, pay)) = r.read_at(off) else { break };
            off += (HDR + pay.len()) as u64;
            decode_record(&h, pay, self.corr.as_deref(), &mut tmp, &mut cols);
        }
        Ok(cols)
    }

    /// SBG samples with `t0 <= t_ns < t1`.
    // ponytail: the sbg stream has no frame index, so this scans it from the start (about 300 records/s of
    // recording, fine for one ingest pass); index it like livox_imu if Forge ever seeks into it often.
    fn sbg(&self, t0: u64, t1: u64) -> (Sbg, Ins) {
        let (mut a, mut b) = (Sbg::default(), Ins::default());
        let Some(r) = self.rd.stream("sbg") else { return (a, b) };
        let (mut off, end) = (rig_rec::MAGIC.len() as u64, r.data_end());
        while off < end {
            let Some((h, pay)) = r.read_at(off) else { break };
            off += (HDR + pay.len()) as u64;
            if h.kind == KIND_SBG && (t0..t1).contains(&h.sensor_ts_ns) {
                a.push(&h, pay);
                b.push(&h, pay);
            }
        }
        (a, b)
    }

    /// IMU samples with `t0 <= t_ns < t1`, located via the index (entries every 20 records).
    // ponytail: assumes sensor times rise through the file; a clock jump can hide samples near it.
    fn imu(&self, t0: u64, t1: u64) -> Imu {
        let mut out = Imu::default();
        let Some(r) = self.rd.stream("livox_imu") else { return out };
        let idx = self.rd.frame_index("livox_imu");
        let first = idx.partition_point(|e| e.sensor_ts_ns <= t0).saturating_sub(1);
        let last = idx.partition_point(|e| e.sensor_ts_ns < t1);
        let Some(start) = idx.get(first) else { return out };
        let end = idx.get(last).map_or(r.data_end(), |e| e.offset);
        let mut off = start.offset;
        while off < end {
            let Some((h, pay)) = r.read_at(off) else { break };
            off += (HDR + pay.len()) as u64;
            if h.kind == KIND_LIVOX_IMU && (t0..t1).contains(&h.sensor_ts_ns) {
                out.push(pay, h.host_rx_ns);
            }
        }
        out
    }
}

#[pymethods]
impl Session {
    #[new]
    fn new(py: Python<'_>, path: PathBuf) -> PyResult<Self> {
        py.detach(|| {
            let rd = SessionReader::open(&path)?;
            let corr = rd.hesai_correction().map(Arc::new);
            Ok::<_, std::io::Error>(Session { rd: Arc::new(rd), corr, dir: path })
        })
        .map_err(|e| PyIOError::new_err(e.to_string()))
    }

    /// Parsed `session.json`.
    #[getter]
    fn meta<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let s = std::fs::read_to_string(self.dir.join("session.json"))?;
        json_loads(py, &s)
    }

    /// Streams present: `rig_rec::STREAMS` order, then the per-camera ones (`zed_<serial>_imu`, ...) by name.
    #[getter]
    fn streams(&self) -> Vec<String> {
        let mut v: Vec<String> = STREAMS.iter().filter(|d| self.rd.stream(d.name).is_some()).map(|d| d.name.to_string()).collect();
        v.extend(self.rd.stream_names().filter(|n| rig_rec::stream_by_name(n).is_none()).map(str::to_string));
        v
    }

    #[getter]
    fn hesai_correction_ok(&self) -> bool {
        self.corr.is_some()
    }

    /// `session.json` `calibration` (the extrinsic at record time), or None.
    #[getter]
    fn calibration<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyAny>>> {
        match &self.rd.session().calibration {
            None | Some(serde_json::Value::Null) => Ok(None),
            Some(v) => json_loads(py, &v.to_string()).map(Some),
        }
    }

    fn frame_count(&self, stream: &str) -> PyResult<usize> {
        self.check(stream)?;
        Ok(self.rd.frame_index(stream).len())
    }

    /// Frame start times: the starting record's `sensor_ts_ns`, or its `host_rx_ns` when that is 0.
    fn frame_times<'py>(&self, py: Python<'py>, stream: &str) -> PyResult<Bound<'py, numpy::PyArray1<u64>>> {
        self.check(stream)?;
        let t: Vec<u64> = self
            .rd
            .frame_index(stream)
            .iter()
            .map(|e| if e.sensor_ts_ns == 0 { e.host_rx_ns } else { e.sensor_ts_ns })
            .collect();
        Ok(t.into_pyarray(py))
    }

    fn frame_host_times<'py>(&self, py: Python<'py>, stream: &str) -> PyResult<Bound<'py, numpy::PyArray1<u64>>> {
        self.check(stream)?;
        let t: Vec<u64> = self.rd.frame_index(stream).iter().map(|e| e.host_rx_ns).collect();
        Ok(t.into_pyarray(py))
    }

    /// Frame `i` of `hesai` or `livox_points`: `xyz` f32 (N,3), `intensity` f32, `t_ns` u64,
    /// `ring_or_tag` u16 (Hesai ring, Livox tag), `sync` u8 (its record's sync code).
    fn read_frame<'py>(&self, py: Python<'py>, stream: &str, i: usize) -> PyResult<Bound<'py, PyDict>> {
        py.detach(|| self.frame_cols(stream, i))?.into_dict(py)
    }

    /// Livox IMU samples with `t0_ns <= t_ns < t1_ns`: `t_ns` u64, `gyro` and `acc` f32 (N,3).
    fn read_imu<'py>(&self, py: Python<'py>, t0_ns: u64, t1_ns: u64) -> PyResult<Bound<'py, PyDict>> {
        py.detach(|| self.imu(t0_ns, t1_ns)).into_dict(py)
    }

    /// SBG samples with `t0_ns <= t_ns < t1_ns` (device time): a list of the dicts that have samples, out of
    /// `sbg_imu` (t_ns, host_ns, gyro, acc, temp_c), `sbg_quat` (q w x y z body -> NED, std), `sbg_nav` (EKF_NAV: llh,
    /// vel_ned, pos_std, status) and `sbg_gnss` (GPS1_POS: llh, pos_std, fix_type, num_sv). Empty without an sbg stream.
    fn read_sbg<'py>(&self, py: Python<'py>, t0_ns: u64, t1_ns: u64) -> PyResult<Bound<'py, PyList>> {
        let (a, b) = py.detach(|| self.sbg(t0_ns, t1_ns));
        let out = PyList::empty(py);
        a.append_dicts(py, &out)?;
        b.append_dicts(py, &out)?;
        Ok(out)
    }

    /// `events.jsonl` as a list of dicts; unparseable lines (a torn tail) are skipped.
    fn events<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let s = std::fs::read_to_string(self.dir.join("events.jsonl")).unwrap_or_default();
        let ok: Vec<&str> =
            s.lines().filter(|l| serde_json::from_str::<serde_json::Value>(l).is_ok()).collect();
        json_loads(py, &format!("[{}]", ok.join(",")))
    }
}

/// A point frame being assembled from live datagrams.
struct Acc {
    cols: Cols,
    start_ns: u64,
}

/// What one datagram produced: completed frames `(slot, frame)`, IMU samples, and how many records it held.
/// `err` is set when a record was cut short or malformed: it and everything after it were dropped.
#[derive(Default)]
struct Fed {
    frames: Vec<(usize, Acc)>,
    imu: Imu,
    sbg: Sbg,
    records: u64,
    err: Option<&'static str>,
}

/// Builds frames from tap datagrams with the same framing and decoding as a recorded session's index
/// and `Session.read_frame`. A datagram is one or more records, each a 20-byte header + payload.
struct Assembler {
    corr: Option<HesaiCorrection>,
    hesai: HesaiFramer,
    livox: LivoxFramer,
    acc: [Option<Acc>; 2], // hesai, livox_points
    tmp: Vec<Point>,
}

impl Assembler {
    fn new(corr: Option<HesaiCorrection>) -> Self {
        Self {
            corr,
            hesai: HesaiFramer::new(0),
            livox: LivoxFramer::new(LIVOX_PERIOD_NS),
            acc: [None, None],
            tmp: Vec::with_capacity(400),
        }
    }

    /// Feeds one datagram (one or more records back to back).
    fn feed(&mut self, d: &[u8]) -> Fed {
        let mut fed = Fed::default();
        let mut off = 0;
        while off < d.len() {
            let Some(h) = d.get(off..off + HDR) else {
                fed.err = Some("datagram shorter than header");
                break;
            };
            let u = |o: usize| u64::from_le_bytes(h[o..o + 8].try_into().unwrap());
            let len = u16::from_le_bytes([h[18], h[19]]);
            let h = RecHeader { host_rx_ns: u(0), sensor_ts_ns: u(8), sync: h[16], kind: h[17], len };
            let Some(pay) = d.get(off + HDR..off + HDR + len as usize) else {
                fed.err = Some("datagram shorter than its record length");
                break;
            };
            off += HDR + len as usize;
            fed.records += 1;
            if h.kind == KIND_LIVOX_IMU {
                fed.imu.push(pay, h.host_rx_ns);
            } else if h.kind == KIND_SBG {
                fed.sbg.push(&h, pay);
            } else if let Some(f) = self.record(&h, pay) {
                fed.frames.push(f);
            }
        }
        fed
    }

    /// Returns the finished frame (slot, frame) if this record starts a new one.
    fn record(&mut self, h: &RecHeader, pay: &[u8]) -> Option<(usize, Acc)> {
        let (slot, starts, start_ns) = match h.kind {
            KIND_HESAI if self.corr.is_some() => {
                let p = parse_hesai(pay).ok()?;
                (0, self.hesai.push(&p).is_some(), p.sensor_ts_ns)
            }
            KIND_LIVOX_POINTS if h.sensor_ts_ns != 0 => {
                let ts = h.sensor_ts_ns;
                (1, self.livox.push(ts).is_some(), ts / LIVOX_PERIOD_NS * LIVOX_PERIOD_NS)
            }
            _ => return None,
        };
        let done = if starts || self.acc[slot].is_none() {
            self.acc[slot].replace(Acc { cols: Cols::default(), start_ns })
        } else {
            None
        };
        let cur = self.acc[slot].as_mut().unwrap();
        decode_record(h, pay, self.corr.as_ref(), &mut self.tmp, &mut cur.cols);
        done.map(|a| (slot, a))
    }
}

const STREAM_OF_SLOT: [&str; 2] = ["hesai", "livox_points"];

fn frame_dict<'py>(py: Python<'py>, slot: usize, a: Acc) -> PyResult<Bound<'py, PyDict>> {
    let d = a.cols.into_dict(py)?;
    d.set_item("stream", STREAM_OF_SLOT[slot])?;
    d.set_item("start_ns", a.start_ns)?;
    Ok(d)
}

fn imu_dict<'py>(py: Python<'py>, imu: Imu) -> PyResult<Bound<'py, PyDict>> {
    let d = imu.into_dict(py)?;
    d.set_item("stream", "livox_imu")?;
    Ok(d)
}

fn parse_correction(csv: Option<&str>) -> PyResult<Option<HesaiCorrection>> {
    csv.map(HesaiCorrection::from_csv).transpose().map_err(|e| PyValueError::new_err(e.to_string()))
}

/// Builds frames from tap datagrams (one or more records each, 20-byte header + payload).
#[pyclass]
struct LiveAssembler(Assembler);

#[pymethods]
impl LiveAssembler {
    /// `correction_csv`: Hesai angle-correction CSV text; without it Hesai datagrams are ignored.
    #[new]
    #[pyo3(signature = (correction_csv=None))]
    fn new(correction_csv: Option<&str>) -> PyResult<Self> {
        Ok(Self(Assembler::new(parse_correction(correction_csv)?)))
    }

    /// Feeds one datagram. Returns completed frames (`stream`, `start_ns` plus the `read_frame`
    /// keys) and, for IMU, one `{"stream": "livox_imu", "t_ns", "host_ns", "gyro", "acc"}` per datagram, then the SBG's
    /// `sbg_imu` / `sbg_quat` dicts (see `Sbg::append_dicts`). A
    /// datagram whose first record is malformed raises ValueError; a malformed tail is dropped.
    fn push<'py>(&mut self, py: Python<'py>, datagram: &[u8]) -> PyResult<Bound<'py, PyList>> {
        let fed = py.detach(|| self.0.feed(datagram));
        if let Some(e) = fed.err.filter(|_| fed.records == 0) {
            return Err(PyValueError::new_err(e));
        }
        let out = PyList::empty(py);
        for (slot, a) in fed.frames {
            out.append(frame_dict(py, slot, a)?)?;
        }
        if !fed.imu.t_ns.is_empty() {
            out.append(imu_dict(py, fed.imu)?)?;
        }
        fed.sbg.append_dicts(py, &out)?;
        Ok(out)
    }
}

/// Newest frames kept per stream between `poll()`s; older ones count as `ui_skipped`.
const TAP_KEEP: usize = 3;
/// IMU samples kept between `poll()`s (200 Hz: about 80 s).
const IMU_RING: usize = 16_384;
const RCVBUF: usize = 8 << 20;

type ImuSample = (u64, u64, [f32; 3], [f32; 3]);

#[derive(Default)]
struct Out {
    frames: [VecDeque<Acc>; 2],
    imu: VecDeque<ImuSample>,
    sbg: Sbg,
}

#[derive(Default)]
struct Counters {
    packets: AtomicU64,
    records: AtomicU64,
    bytes: AtomicU64,
    ui_skipped: AtomicU64,
    recv_errors: AtomicU64,
}

struct TapShared {
    asm: Mutex<Assembler>,
    out: Mutex<Out>,
    n: Counters,
    stop: AtomicBool,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The tap's `recv` loop, with no GIL: datagram in, records split, frames assembled, newest kept.
fn drain(sock: UnixDatagram, sh: Arc<TapShared>) {
    let mut buf = vec![0u8; 1 << 17];
    while !sh.stop.load(Relaxed) {
        let n = match sock.recv(&mut buf) {
            Ok(n) => n,
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => continue,
            Err(_) => {
                sh.n.recv_errors.fetch_add(1, Relaxed);
                std::thread::sleep(Duration::from_millis(10));
                continue;
            }
        };
        let fed = lock(&sh.asm).feed(&buf[..n]);
        let c = &sh.n;
        c.packets.fetch_add(1, Relaxed);
        c.records.fetch_add(fed.records, Relaxed);
        c.bytes.fetch_add(n as u64, Relaxed);
        if fed.err.is_some() {
            c.recv_errors.fetch_add(1, Relaxed);
        }
        if fed.frames.is_empty() && fed.imu.t_ns.is_empty() && fed.sbg.is_empty() {
            continue;
        }
        let mut o = lock(&sh.out);
        for (slot, a) in fed.frames {
            let q = &mut o.frames[slot];
            if q.len() == TAP_KEEP {
                q.pop_front();
                c.ui_skipped.fetch_add(1, Relaxed);
            }
            q.push_back(a);
        }
        for (i, &t) in fed.imu.t_ns.iter().enumerate() {
            if o.imu.len() == IMU_RING {
                o.imu.pop_front();
            }
            o.imu.push_back((t, fed.imu.host_ns[i], fed.imu.gyro[3 * i..3 * i + 3].try_into().unwrap(), fed.imu.acc[3 * i..3 * i + 3].try_into().unwrap()));
        }
        o.sbg.extend(fed.sbg, IMU_RING);
    }
}

/// Binds the tap's Unix datagram socket and drains it on a Rust thread, so a busy Python (GIL) can
/// never make rigd's tap drop packets. `poll()` hands over what completed since the last call.
#[pyclass(frozen)]
struct TapReader {
    sh: Arc<TapShared>,
    path: PathBuf,
    th: Mutex<Option<JoinHandle<()>>>,
}

impl TapReader {
    fn shutdown(&self) {
        self.sh.stop.store(true, Relaxed);
        if let Some(t) = lock(&self.th).take() {
            let _ = t.join();
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

impl Drop for TapReader {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[pymethods]
impl TapReader {
    /// Binds `path` (it must not exist: the caller removes a stale one) and starts the thread.
    #[new]
    #[pyo3(signature = (path, correction_csv=None))]
    fn new(path: PathBuf, correction_csv: Option<&str>) -> PyResult<Self> {
        let corr = parse_correction(correction_csv)?;
        let s = Socket::new(Domain::UNIX, Type::DGRAM, None).map_err(PyIOError::new_err)?;
        let _ = s.set_recv_buffer_size(RCVBUF); // best effort: the kernel clamps it to rmem_max
        s.bind(&SockAddr::unix(&path).map_err(PyIOError::new_err)?).map_err(PyIOError::new_err)?;
        let sock = UnixDatagram::from(OwnedFd::from(s));
        sock.set_read_timeout(Some(Duration::from_millis(50))).map_err(PyIOError::new_err)?; // lets `close()` join
        let sh = Arc::new(TapShared {
            asm: Mutex::new(Assembler::new(corr)),
            out: Mutex::default(),
            n: Counters::default(),
            stop: AtomicBool::new(false),
        });
        let th = std::thread::Builder::new()
            .name("tap-reader".into())
            .spawn({
                let sh = sh.clone();
                move || drain(sock, sh)
            })
            .map_err(PyIOError::new_err)?;
        Ok(Self { sh, path, th: Mutex::new(Some(th)) })
    }

    /// Completed frames since the last call (oldest first, at most 3 per stream: `stream`,
    /// `start_ns` plus the `read_frame` keys), then one IMU dict (`stream` "livox_imu", `t_ns`,
    /// `host_ns`, `gyro`, `acc`) if any samples arrived, then `sbg_imu` / `sbg_quat` if any arrived (newest
    /// 16384 of each kept between polls).
    fn poll<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let (frames, samples, sbg) = py.detach(|| {
            let mut o = lock(&self.sh.out);
            (std::mem::take(&mut o.frames), std::mem::take(&mut o.imu), std::mem::take(&mut o.sbg))
        });
        let out = PyList::empty(py);
        for (slot, q) in frames.into_iter().enumerate() {
            for a in q {
                out.append(frame_dict(py, slot, a)?)?;
            }
        }
        if !samples.is_empty() {
            let mut imu = Imu::default();
            for (t, host, g, a) in samples {
                imu.t_ns.push(t);
                imu.host_ns.push(host);
                imu.gyro.extend_from_slice(&g);
                imu.acc.extend_from_slice(&a);
            }
            out.append(imu_dict(py, imu)?)?;
        }
        sbg.append_dicts(py, &out)?;
        Ok(out)
    }

    /// Swaps the Hesai correction (None: ignore Hesai) and restarts framing, e.g. for a new rigd run.
    /// Frames not yet polled are discarded.
    #[pyo3(signature = (correction_csv=None))]
    fn set_correction(&self, py: Python<'_>, correction_csv: Option<&str>) -> PyResult<()> {
        let corr = parse_correction(correction_csv)?;
        py.detach(|| {
            *lock(&self.sh.asm) = Assembler::new(corr);
            lock(&self.sh.out).frames = Default::default();
        });
        Ok(())
    }

    /// `{packets, records, bytes, ui_skipped, recv_errors}`. `packets` counts datagrams;
    /// `ui_skipped` frames that were replaced before `poll()` took them (not packet loss).
    fn stats<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let n = &self.sh.n;
        let d = PyDict::new(py);
        for (k, v) in [("packets", &n.packets), ("records", &n.records), ("bytes", &n.bytes), ("ui_skipped", &n.ui_skipped), ("recv_errors", &n.recv_errors)] {
            d.set_item(k, v.load(Relaxed))?;
        }
        Ok(d)
    }

    /// Stops the thread (joined), closes the socket and removes the socket file. Idempotent.
    fn close(&self, py: Python<'_>) {
        py.detach(|| self.shutdown());
    }
}

/// Appends records to a new `.rpk` file (fails if it exists), for streams written outside rigd
/// (the ZED capture process). `kind` is stamped on every record. Thread-safe; also a context manager.
#[pyclass(frozen)]
struct StreamWriter {
    w: Mutex<Option<rig_rec::StreamWriter>>,
    kind: u8,
    /// `(packets, bytes)` at close.
    last: Mutex<(u64, u64)>,
}

impl StreamWriter {
    fn with<R>(&self, f: impl FnOnce(&mut rig_rec::StreamWriter) -> std::io::Result<R>) -> PyResult<R> {
        let mut g = lock(&self.w);
        let w = g.as_mut().ok_or_else(|| PyValueError::new_err("stream writer is closed"))?;
        f(w).map_err(|e| PyIOError::new_err(e.to_string()))
    }
}

#[pymethods]
impl StreamWriter {
    #[new]
    fn new(py: Python<'_>, path: PathBuf, kind: u8) -> PyResult<Self> {
        let w = py.detach(|| rig_rec::StreamWriter::create(&path)).map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))?;
        Ok(Self { w: Mutex::new(Some(w)), kind, last: Mutex::new((0, 0)) })
    }

    /// Buffered; `flush()` makes it durable. Payload at most 65535 bytes.
    fn append(&self, host_rx_ns: u64, sensor_ts_ns: u64, sync: u8, payload: &[u8]) -> PyResult<()> {
        let h = RecHeader { host_rx_ns, sensor_ts_ns, sync, kind: self.kind, len: 0 };
        self.with(|w| w.append(h, payload)).map(|_| ())
    }

    /// Flush and fdatasync (GIL released).
    fn flush(&self, py: Python<'_>) -> PyResult<()> {
        py.detach(|| self.with(|w| w.flush_sync()))
    }

    /// Flush and close. Idempotent.
    fn close(&self, py: Python<'_>) -> PyResult<()> {
        py.detach(|| match lock(&self.w).take() {
            Some(mut w) => {
                *lock(&self.last) = (w.packets(), w.bytes());
                w.flush_sync().map_err(|e| PyIOError::new_err(e.to_string()))
            }
            None => Ok(()),
        })
    }

    #[getter]
    fn packets(&self) -> u64 {
        lock(&self.w).as_ref().map_or_else(|| lock(&self.last).0, |w| w.packets())
    }

    /// File size so far, buffered bytes included. Both counters keep their final values after `close`.
    #[getter]
    fn bytes(&self) -> u64 {
        lock(&self.w).as_ref().map_or_else(|| lock(&self.last).1, |w| w.bytes())
    }

    fn __enter__(slf: Py<Self>) -> Py<Self> {
        slf
    }

    fn __exit__(&self, py: Python<'_>, _t: Py<PyAny>, _v: Py<PyAny>, _tb: Py<PyAny>) -> PyResult<bool> {
        self.close(py)?;
        Ok(false)
    }
}

/// Every complete record of one `.rpk` file as `(host_rx_ns, sensor_ts_ns, sync, kind, payload)`.
#[pyfunction]
fn read_records<'py>(py: Python<'py>, path: PathBuf) -> PyResult<Bound<'py, PyList>> {
    let r = py.detach(|| StreamReader::open(&path)).map_err(|e| PyIOError::new_err(format!("{}: {e}", path.display())))?;
    let out = PyList::empty(py);
    for (_, h, p) in r.iter() {
        out.append((h.host_rx_ns, h.sensor_ts_ns, h.sync, h.kind, pyo3::types::PyBytes::new(py, p)))?;
    }
    Ok(out)
}

/// Livox points into the Hesai frame: `p @ R.T + t` with `R = Rz(yaw) Ry(pitch) Rx(roll)` (scipy
/// `from_euler('xyz', [roll, pitch, yaw])`, as `hesai_livox/fuse.py`). `xyz` is float32 (N,3);
/// `extrinsic` needs `roll`, `pitch`, `yaw` (rad) and `x`, `y`, `z` (m). Computed in f64.
#[pyfunction]
fn fuse_transform<'py>(
    py: Python<'py>,
    xyz: PyReadonlyArray2<'py, f32>,
    extrinsic: &Bound<'py, PyDict>,
) -> PyResult<Bound<'py, numpy::PyArray2<f32>>> {
    let get = |k: &str| -> PyResult<f64> {
        extrinsic.get_item(k)?.ok_or_else(|| PyKeyError::new_err(k.to_string()))?.extract()
    };
    let (roll, pitch, yaw) = (get("roll")?, get("pitch")?, get("yaw")?);
    let t = [get("x")?, get("y")?, get("z")?];
    let a = xyz.as_array();
    if a.ncols() != 3 {
        return Err(PyValueError::new_err("xyz must have shape (N, 3)"));
    }
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    let m = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ];
    let n = a.nrows();
    let out = py.detach(|| {
        let mut out = Vec::with_capacity(n * 3);
        for r in a.rows() {
            let p = [r[0] as f64, r[1] as f64, r[2] as f64];
            for (row, ti) in m.iter().zip(t) {
                out.push((row[0] * p[0] + row[1] * p[1] + row[2] * p[2] + ti) as f32);
            }
        }
        out
    });
    out.into_pyarray(py).reshape([n, 3])
}

#[pymodule]
fn rigpy(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Session>()?;
    m.add_class::<LiveAssembler>()?;
    m.add_class::<TapReader>()?;
    m.add_class::<StreamWriter>()?;
    m.add_function(wrap_pyfunction!(fuse_transform, m)?)?;
    m.add_function(wrap_pyfunction!(read_records, m)?)?;
    Ok(())
}
