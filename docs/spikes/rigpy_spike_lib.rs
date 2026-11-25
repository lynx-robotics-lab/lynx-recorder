use numpy::{PyArray1, PyArray2, PyArrayMethods, ToPyArray};
use pyo3::prelude::*;
use pyo3::types::{PyBytes, PyDict};
use rig_proto::{decode_hesai, decode_livox_points, parse_hesai, parse_livox, HesaiCorrection, Point};
use rig_rec::{load_hesai_correction, SessionReader, HESAI_CORRECTION_FILE, KIND_HESAI, KIND_LIVOX_POINTS, STREAMS};
use std::path::Path;
use std::sync::Arc;

/// Columnar frame, owned by Rust, no GIL needed to build it.
struct Cols {
    xyz: Vec<f32>, // N*3
    intensity: Vec<f32>,
    t_ns: Vec<u64>,
    source: Vec<u8>,
}

fn cols(pts: &[Point]) -> Cols {
    let n = pts.len();
    let mut c = Cols { xyz: Vec::with_capacity(n * 3), intensity: Vec::with_capacity(n), t_ns: Vec::with_capacity(n), source: Vec::with_capacity(n) };
    for p in pts {
        c.xyz.extend_from_slice(&[p.x, p.y, p.z]);
        c.intensity.push(p.intensity);
        c.t_ns.push(p.t_ns);
        c.source.push(p.source);
    }
    c
}

fn synth(n: usize) -> Cols {
    let pts: Vec<Point> = (0..n)
        .map(|i| Point { x: i as f32, y: 2.0 * i as f32, z: 0.5, intensity: (i % 255) as f32, t_ns: 1_000_000_000 + i as u64 * 600, ring: 0, tag: 0, source: (i & 1) as u8 })
        .collect();
    cols(&pts)
}

/// (a) rust-numpy: one memcpy per column into new ndarray.
fn to_numpy<'py>(py: Python<'py>, c: &Cols) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    let n = c.intensity.len();
    d.set_item("xyz", c.xyz.to_pyarray(py).reshape([n, 3])?)?;
    d.set_item("intensity", c.intensity.to_pyarray(py))?;
    d.set_item("t_ns", c.t_ns.to_pyarray(py))?;
    d.set_item("source", c.source.to_pyarray(py))?;
    Ok(d)
}

/// (b) PyBytes per column (one memcpy each); Python does np.frombuffer(...).
fn to_bytes<'py>(py: Python<'py>, c: &Cols) -> PyResult<Bound<'py, PyDict>> {
    fn raw<T>(v: &[T]) -> &[u8] {
        // SAFETY: plain-old-data columns (f32/u64/u8), no padding
        unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, std::mem::size_of_val(v)) }
    }
    let d = PyDict::new(py);
    d.set_item("xyz", PyBytes::new(py, raw(&c.xyz)))?;
    d.set_item("intensity", PyBytes::new(py, raw(&c.intensity)))?;
    d.set_item("t_ns", PyBytes::new(py, raw(&c.t_ns)))?;
    d.set_item("source", PyBytes::new(py, raw(&c.source)))?;
    Ok(d)
}

fn emit<'py>(py: Python<'py>, c: &Cols, mode: &str) -> PyResult<Bound<'py, PyDict>> {
    match mode {
        "numpy" => to_numpy(py, c),
        "bytes" => to_bytes(py, c),
        m => Err(pyo3::exceptions::PyValueError::new_err(format!("mode {m}"))),
    }
}

#[pyclass]
struct Session {
    rd: Arc<SessionReader>,
    corr: Option<Arc<HesaiCorrection>>,
}

fn decode_frame(s: &Session, stream: &str, i: usize) -> Result<Cols, String> {
    let st = STREAMS.iter().find(|d| d.name == stream).ok_or("unknown stream")?;
    let reader = s.rd.stream(stream).ok_or("stream not in session")?;
    let idx = s.rd.frame_index(stream);
    let a = idx.get(i).ok_or("frame out of range")?.offset;
    let end = idx.get(i + 1).map_or(reader.data_end(), |e| e.offset);
    let mut pts: Vec<Point> = Vec::with_capacity(40_000);
    let mut off = a;
    while off < end {
        let (h, pay) = reader.read_at(off).ok_or("bad record")?;
        off += 20 + h.len as u64;
        match st.kind {
            KIND_HESAI => {
                let c = s.corr.as_ref().ok_or("no hesai_correction.dat")?;
                if let Ok(p) = parse_hesai(pay) {
                    decode_hesai(&p, c, &mut pts);
                }
            }
            KIND_LIVOX_POINTS => {
                if let Ok(p) = parse_livox(pay) {
                    decode_livox_points(&p, &mut pts);
                }
            }
            _ => return Err("stream has no points".into()),
        }
    }
    Ok(cols(&pts))
}

#[pymethods]
impl Session {
    fn streams(&self) -> Vec<String> {
        STREAMS.iter().filter(|d| self.rd.stream(d.name).is_some()).map(|d| d.name.to_string()).collect()
    }
    fn frame_count(&self, stream: &str) -> usize {
        self.rd.frame_index(stream).len()
    }
    /// release_gil=False is only to demonstrate the contrast.
    #[pyo3(signature = (stream, i, mode="numpy", release_gil=true))]
    fn read_frame<'py>(&self, py: Python<'py>, stream: &str, i: usize, mode: &str, release_gil: bool) -> PyResult<Bound<'py, PyDict>> {
        let c = if release_gil { py.detach(|| decode_frame(self, stream, i)) } else { decode_frame(self, stream, i) }
            .map_err(pyo3::exceptions::PyValueError::new_err)?;
        emit(py, &c, mode)
    }
    /// Decode frames [i0, i0+n) without building arrays; returns total points. For GIL test / timing.
    #[pyo3(signature = (stream, i0, n, release_gil=true))]
    fn decode_many(&self, py: Python<'_>, stream: &str, i0: usize, n: usize, release_gil: bool) -> PyResult<usize> {
        let f = || (i0..i0 + n).map(|i| decode_frame(self, stream, i).map(|c| c.intensity.len())).sum::<Result<usize, _>>();
        let r = if release_gil { py.detach(f) } else { f() };
        r.map_err(pyo3::exceptions::PyValueError::new_err)
    }
}

#[pyfunction]
fn open_session(py: Python<'_>, path: &str) -> PyResult<Session> {
    let p = Path::new(path);
    py.detach(|| -> Result<Session, String> {
        let rd = SessionReader::open(p).map_err(|e| e.to_string())?;
        let corr = load_hesai_correction(&p.join(HESAI_CORRECTION_FILE))
            .ok()
            .and_then(|s| HesaiCorrection::from_csv(&s).ok())
            .map(Arc::new);
        Ok(Session { rd: Arc::new(rd), corr })
    })
    .map_err(pyo3::exceptions::PyIOError::new_err)
}

/// Pure transfer benchmark: n synthetic points -> arrays. Rust-side build excluded (done before timing in Python via two calls).
#[pyfunction]
#[pyo3(signature = (n, mode="numpy"))]
fn synth_frame<'py>(py: Python<'py>, n: usize, mode: &str) -> PyResult<Bound<'py, PyDict>> {
    let c = synth(n);
    emit(py, &c, mode)
}

/// Time only the Rust->Python copy for n points (seconds), `reps` times, best of.
#[pyfunction]
fn bench_transfer(py: Python<'_>, n: usize, mode: &str, reps: usize) -> PyResult<f64> {
    let c = synth(n);
    let mut best = f64::MAX;
    for _ in 0..reps {
        let t = std::time::Instant::now();
        let d = emit(py, &c, mode)?;
        best = best.min(t.elapsed().as_secs_f64());
        drop(d);
    }
    Ok(best)
}

#[pyfunction]
fn _unused(_a: &Bound<'_, PyArray2<f32>>, _b: &Bound<'_, PyArray1<f32>>) {}

#[pymodule]
fn rigpy_spike(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Session>()?;
    m.add_function(wrap_pyfunction!(open_session, m)?)?;
    m.add_function(wrap_pyfunction!(synth_frame, m)?)?;
    m.add_function(wrap_pyfunction!(bench_transfer, m)?)?;
    Ok(())
}
