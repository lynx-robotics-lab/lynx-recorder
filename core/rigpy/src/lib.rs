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
use rig_rec::{RecHeader, SessionReader, KIND_HESAI, KIND_LIVOX_IMU, KIND_LIVOX_POINTS, STREAMS};
use std::path::PathBuf;
use std::sync::Arc;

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
    gyro: Vec<f32>,
    acc: Vec<f32>,
}

impl Imu {
    fn push(&mut self, pay: &[u8]) {
        if let Some(s) = parse_livox(pay).ok().as_ref().and_then(decode_livox_imu) {
            self.t_ns.push(s.t_ns);
            self.gyro.extend_from_slice(&s.gyro);
            self.acc.extend_from_slice(&s.acc);
        }
    }

    fn into_dict(self, py: Python<'_>) -> PyResult<Bound<'_, PyDict>> {
        let d = PyDict::new(py);
        let n = self.t_ns.len();
        d.set_item("t_ns", self.t_ns.into_pyarray(py))?;
        d.set_item("gyro", self.gyro.into_pyarray(py).reshape([n, 3])?)?;
        d.set_item("acc", self.acc.into_pyarray(py).reshape([n, 3])?)?;
        Ok(d)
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
                out.push(pay);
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

    /// Streams present, in `rig_rec::STREAMS` order.
    #[getter]
    fn streams(&self) -> Vec<&'static str> {
        STREAMS.iter().filter(|d| self.rd.stream(d.name).is_some()).map(|d| d.name).collect()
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

/// Builds frames from tap datagrams (20-byte record header + payload) with the same framing and
/// decoding as a recorded session's index and `Session.read_frame`.
#[pyclass]
struct LiveAssembler {
    corr: Option<HesaiCorrection>,
    hesai: HesaiFramer,
    livox: LivoxFramer,
    acc: [Option<Acc>; 2], // hesai, livox_points
    tmp: Vec<Point>,
}

impl LiveAssembler {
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

#[pymethods]
impl LiveAssembler {
    /// `correction_csv`: Hesai angle-correction CSV text; without it Hesai datagrams are ignored.
    #[new]
    #[pyo3(signature = (correction_csv=None))]
    fn new(correction_csv: Option<&str>) -> PyResult<Self> {
        let corr = correction_csv
            .map(HesaiCorrection::from_csv)
            .transpose()
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Self {
            corr,
            hesai: HesaiFramer::new(0),
            livox: LivoxFramer::new(LIVOX_PERIOD_NS),
            acc: [None, None],
            tmp: Vec::with_capacity(400),
        })
    }

    /// Feeds one datagram. Returns completed frames (`stream`, `start_ns` plus the `read_frame`
    /// keys) and, for IMU, `{"stream": "livox_imu", "t_ns", "gyro", "acc"}`.
    fn push<'py>(&mut self, py: Python<'py>, datagram: &[u8]) -> PyResult<Bound<'py, PyList>> {
        let h = datagram.get(..HDR).ok_or_else(|| PyValueError::new_err("datagram shorter than header"))?;
        let u = |o: usize| u64::from_le_bytes(h[o..o + 8].try_into().unwrap());
        let len = u16::from_le_bytes([h[18], h[19]]);
        let h = RecHeader { host_rx_ns: u(0), sensor_ts_ns: u(8), sync: h[16], kind: h[17], len };
        let pay = datagram
            .get(HDR..HDR + len as usize)
            .ok_or_else(|| PyValueError::new_err("datagram shorter than its record length"))?;
        let out = PyList::empty(py);
        if h.kind == KIND_LIVOX_IMU {
            let mut imu = Imu::default();
            imu.push(pay);
            if !imu.t_ns.is_empty() {
                let d = imu.into_dict(py)?;
                d.set_item("stream", "livox_imu")?;
                out.append(d)?;
            }
        } else if let Some((slot, a)) = py.detach(|| self.record(&h, pay)) {
            let d = a.cols.into_dict(py)?;
            d.set_item("stream", ["hesai", "livox_points"][slot])?;
            d.set_item("start_ns", a.start_ns)?;
            out.append(d)?;
        }
        Ok(out)
    }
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
    m.add_function(wrap_pyfunction!(fuse_transform, m)?)?;
    Ok(())
}
