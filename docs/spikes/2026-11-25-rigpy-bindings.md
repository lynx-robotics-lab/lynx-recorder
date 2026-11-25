# Lynx Recorder: PyO3 / maturin spike report

Spike crate: `/tmp/lynx-spike-py/rigpy-spike/` (path deps on rig-proto, rig-rec; repo untouched).
Wheel: `/tmp/lynx-spike-py/dist/rigpy_spike-0.0.1-cp310-abi3-manylinux_2_34_x86_64.whl`
Versions: pyo3 0.30.1, numpy (rust-numpy) 0.30.0, maturin 1.16.0, rustc 1.96.1.
Scripts: bench_transfer.py, bench_open.py, bench_frames.py, cold_frames.py, bench_gil.py, smoke.py. Docker log: docker_out.txt.

## 1. One wheel, two Pythons: YES
One `cargo`/maturin build (`maturin build --release`) with pyo3 feature `abi3-py310` produced a single
`cp310-abi3` wheel. The same .whl file was installed and run unchanged on:
- Python 3.10.12 on this PC (numpy 2.2.6)
- Python 3.12.3 in `ubuntu:24.04` (system python3 + venv, numpy 2.5.5): open_session, frame_count, read_frame, benchmarks and GIL test all pass.
Wheel tag is manylinux_2_34 (needs glibc >= 2.34; Ubuntu 22.04 = 2.35, 24.04 = 2.39, fine).
No libpython link (extension-module), so nothing breaks on other minors.

## 2. Getting arrays out (164,000 points: xyz f32 x3, intensity f32, t_ns u64, source u8 = 4.1 MB)
| approach | works with abi3-py310 | Rust->Py copy (best of 30) | incl. Python-side view |
|---|---|---|---|
| (a) `numpy` crate (`to_pyarray`, `reshape`) | YES, compiles and runs on 3.10 and 3.12 | 0.14 ms (3.10), 0.12 ms (3.12) | 0.90 ms incl. synth build; arrays writeable |
| (b) `PyBytes` + `np.frombuffer` | YES | 0.14 ms / 0.12 ms | 0.75 ms; arrays READ-ONLY (need .copy() to mutate) |
| (c) buffer protocol (`PyBuffer`, `__getbuffer__`) | NO | n/a | n/a |
(c) confirmed: pyo3 0.30.1 `src/buffer.rs` is `#![cfg(any(not(Py_LIMITED_API), Py_3_11))]`; PyBuffer API
only entered the stable ABI in 3.11, so unavailable at abi3-py310.
Both (a) and (b) are one memcpy per column and are noise (~0.1 ms) next to decode (2 ms). Same speed.

Recommendation: (a) rust-numpy. Compiles under abi3 with no tweaks, gives writeable ndarrays directly,
shape handled in Rust (`xyz` as (N,3)), no Python-side glue. Fallback (b) is dependency-free if numpy-crate
ABI coupling to the installed numpy ever bites (rust-numpy talks to numpy's C-API via capsule at runtime;
it worked on numpy 2.2.6 and 2.5.5 here). Not tested: numpy 1.x at runtime.

## 3. Real data: /home/mt-labpc/LidarRecordings/2026-11-25_10-49-44_soak30 (13 GB)
Test used symlinked rpk files in `/tmp/lynx-spike-py/sess-real` so the `.idx` cache files land in /tmp, not the recording.
Frames: hesai 18002, livox_points 18002, livox_imu 18002 (30 min at 10 Hz).

open_session (SessionReader::open):
- cold (page cache dropped via fadvise, no .idx): 14.4 s (writes ~576 KB .idx per stream)
- with .idx present, repeated: 6.9 to 9.2 s. NOT fast even when "warm": 13 GB does not fit in RAM (14 GB total, ~5 GB cache), so it is disk-bound.
- CPU-only cost measured on a 147 MB truncated session (fully cached): 8 ms with .idx, 42 ms building the index.
  Extrapolated to 13 GB: ~0.7 s with .idx, ~3.6 s build. So the rest is I/O.
- Cause: `StreamReader::open` walks every record header to find the last complete record (`end`), touching every
  page of every .rpk, even when the .idx is valid. The .idx trailer already stores `data_end`, so open could trust
  it (verify with a cheap file-length/tail check) and skip the scan. This is the one real finding for the core.
  Recommendation: open sessions on a worker thread (GIL released, see 4) and show a progress state; or fix the scan.

read_frame (decode + build numpy arrays, uses the index offset range of frame i to i+1):
| stream | points/frame | warm | truly cold (cache dropped before each frame) |
|---|---|---|---|
| hesai (Pandar40P, correction from hesai_correction.dat via load_hesai_correction + HesaiCorrection::from_csv) | ~112,400 | 2.3 ms median (decode only 2.1 ms) | 3.2 ms median, max 172 ms (disk seek) |
| livox_points | ~15,700 | 0.08 ms | 0.12 ms |
~430 hesai frames/s decode on one core, far above the 10 Hz playback need.
Sanity: hesai t_ns ~1.7956e18 (UTC epoch), intensity max 255, livox xyz in metres, source=1.

## 4. GIL: YES
`py.detach(|| ...)` (pyo3 0.30 name for the old `allow_threads`) around decode. Test: worker thread decodes
200 hesai frames while the main thread tries to tick every 1 ms (stand-in for the Qt loop).
| | main-thread tick gap p50 / p99 / max |
|---|---|
| release_gil=False | 6.8 / 8.5 / 8.5 ms (py 3.10), 7.8 / 8.4 / 8.4 ms (py 3.12); ~66 ticks in 0.43 s |
| release_gil=True | 1.05 / 1.16 / 1.17 ms (3.10), 1.05 / 1.12 / 1.15 ms (3.12); ~400 ticks in 0.43 s |
Worker throughput unchanged (0.40 to 0.45 s). Only the final array build needs the GIL (~0.1 ms).
Qualifier: without release, gaps are bounded by the 5 ms switch interval only because each frame is short;
a long call like `open_session` or a multi-frame batch would freeze the UI completely, so release there too
(done in the spike: open_session and decode_many also use `py.detach`).

## Recommended settings
Cargo.toml:
```toml
[lib] name = "rigpy_spike"; crate-type = ["cdylib"]
[dependencies]
pyo3  = { version = "0.30", features = ["abi3-py310", "extension-module"] }
numpy = "0.30"          # no extra features needed for abi3
rig-proto/rig-rec = path deps
```
pyproject.toml:
```toml
[build-system] requires = ["maturin>=1.7,<2"]; build-backend = "maturin"
[project] requires-python = ">=3.10"; dependencies = ["numpy>=1.26"]
[tool.maturin] module-name = "rigpy_spike"; features = ["pyo3/extension-module"]
```
Build: `maturin build --release --out dist` (abi3 tag is inferred from the pyo3 feature). In the pyclass, hold
`Arc<SessionReader>`; it is Send+Sync (Mmap + Vec), so no `unsendable` needed and `detach` closures compile.
Decode into Rust-owned column Vecs inside `detach`, convert to numpy after re-acquiring the GIL.

## Blockers / caveats
- No blockers. Everything compiled first try.
- Session open is O(file size) due to the `StreamReader::open` end-scan (see 3); it is an I/O cost, not a binding problem.
- Docker container needed network for apt (python3-venv) and pip numpy; not a wheel issue.
- Not verified: numpy 1.x at runtime, aarch64/other glibc, Windows/macOS wheels, a real Qt event loop (simulated with a 1 ms ticker thread).
- Spike code is throwaway: `Cols` conversion double-copies (Point -> columns -> ndarray); production should
  decode straight into column buffers.
