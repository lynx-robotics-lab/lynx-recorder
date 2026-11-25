import math
import pathlib
import struct
import time

import numpy as np
import pytest

import rigpy

SOAK30 = pathlib.Path.home() / "LidarRecordings/2026-11-25_10-49-44_soak30"
FRAME_KEYS = {"xyz": (np.float32, 2), "intensity": (np.float32, 1), "t_ns": (np.uint64, 1),
              "ring_or_tag": (np.uint16, 1), "sync": (np.uint8, 1)}
START_NS = 1_795_608_000_000_000_000  # mini_session default start


def check_frame(f: dict):
    n = len(f["intensity"])
    for k, (dt, nd) in FRAME_KEYS.items():
        assert f[k].dtype == dt, k
        assert f[k].shape == ((n, 3) if nd == 2 else (n,)), k


def records(path: pathlib.Path):
    """Raw `.rpk` records as tap datagrams (20-byte header + payload)."""
    b = path.read_bytes()
    assert b[:8] == b"RIGPK001"
    off = 8
    while off + 20 <= len(b):
        (ln,) = struct.unpack_from("<H", b, off + 18)
        yield b[off:off + 20 + ln]
        off += 20 + ln


def idx_entries(path: pathlib.Path):
    a = np.frombuffer(path.read_bytes()[:-8], dtype="<u8").reshape(-1, 4)
    return a  # frame_no, offset, sensor_ts_ns, host_rx_ns


def test_session_api(mini_session):
    s = rigpy.Session(mini_session)
    assert s.meta["name"] == "mini" and s.meta["stop_reason"] == "import"
    assert s.streams == ["hesai", "livox_points", "livox_imu"]
    assert s.hesai_correction_ok is True
    assert s.calibration is None
    assert s.events() == []
    assert s.frame_count("hesai") == 31  # partial first frame, 29 full, partial last
    assert s.frame_count("livox_points") == 30
    for st in s.streams:
        e = idx_entries(mini_session / f"{st}.idx")  # written by open: counts match the index
        assert s.frame_count(st) == len(e)
        t = s.frame_times(st)
        assert t.dtype == np.uint64 and np.array_equal(t, e[:, 2])
        h = s.frame_host_times(st)
        assert h.dtype == np.uint64 and np.array_equal(h, e[:, 3])
    for st in ("hesai", "livox_points"):
        for i in range(s.frame_count(st)):
            f = s.read_frame(st, i)
            check_frame(f)
            assert len(f["intensity"]) > 0
    h = s.read_frame("hesai", 1)
    assert np.all(h["sync"] == 0) and h["ring_or_tag"].max() < 40  # imported Hesai: sync unknown
    lv = s.read_frame("livox_points", 1)
    assert np.all(lv["sync"] == 2)  # Livox clock agrees with capture time: PTP
    assert np.all((lv["t_ns"] >= START_NS + 100_000_000) & (lv["t_ns"] < START_NS + 201_000_000))
    with pytest.raises(IndexError):
        s.read_frame("hesai", 31)
    with pytest.raises(KeyError):
        s.frame_count("nope")
    with pytest.raises(ValueError):
        s.read_frame("livox_imu", 0)


def test_read_imu(mini_session, mini_session_gap):
    s = rigpy.Session(mini_session)
    imu = s.read_imu(START_NS + 1_000_000_000, START_NS + 1_500_000_000)
    assert imu["t_ns"].dtype == np.uint64 and imu["gyro"].dtype == np.float32 and imu["acc"].dtype == np.float32
    assert len(imu["t_ns"]) == 100  # 200 Hz, half-open range
    assert imu["gyro"].shape == (100, 3) and imu["acc"].shape == (100, 3)
    assert imu["t_ns"][0] == START_NS + 1_000_000_000 and imu["t_ns"][-1] == START_NS + 1_495_000_000
    assert np.allclose(np.linalg.norm(imu["acc"], axis=1), 1.0, atol=0.1)  # g units, at rest
    assert len(s.read_imu(0, 1)["t_ns"]) == 0
    assert s.read_imu(0, 1)["gyro"].shape == (0, 3)
    g = rigpy.Session(mini_session_gap)
    assert len(g.read_imu(START_NS + 600_000_000, START_NS + 2_400_000_000)["t_ns"]) == 0
    assert len(g.read_imu(START_NS, START_NS + 3_000_000_000)["t_ns"]) == 200


def test_gap_fixture(mini_session_gap):
    s = rigpy.Session(mini_session_gap)
    assert s.frame_count("hesai") == 31
    assert s.frame_count("livox_points") == 10
    t = (s.frame_times("livox_points") - START_NS) / 1e9
    assert np.diff(t).max() > 1.9


@pytest.mark.parametrize("which", ["mini_session", "mini_session_gap"])
def test_live_assembler_matches_read_frame(which, request):
    path = request.getfixturevalue(which)
    s = rigpy.Session(path)
    la = rigpy.LiveAssembler((path / "hesai_correction.dat").read_text())
    for st in ("hesai", "livox_points"):
        out = [f for d in records(path / f"{st}.rpk") for f in la.push(d)]
        assert len(out) == s.frame_count(st) - 1  # the last frame never completes live
        times = s.frame_times(st)
        for i, f in enumerate(out):
            assert f["stream"] == st
            ref = s.read_frame(st, i)
            for k in FRAME_KEYS:
                assert np.array_equal(f[k], ref[k]), (st, i, k)
            check_frame(f)
            if st == "livox_points":
                assert f["start_ns"] == times[i] // 100_000_000 * 100_000_000
            else:
                assert f["start_ns"] == times[i]
    imu = [x for d in records(path / "livox_imu.rpk") for x in la.push(d)]
    assert all(x["stream"] == "livox_imu" and x["gyro"].shape == (1, 3) for x in imu)
    t = np.concatenate([x["t_ns"] for x in imu])
    assert np.array_equal(t, s.read_imu(0, 2**64 - 1)["t_ns"])


def test_live_assembler_edge_cases():
    la = rigpy.LiveAssembler(None)
    with pytest.raises(ValueError):
        la.push(b"short")
    with pytest.raises(ValueError):
        la.push(bytes(18) + struct.pack("<H", 100) + b"x")  # len beyond datagram
    assert la.push(bytes(20)) == []  # Hesai, no correction: ignored
    with pytest.raises(ValueError):
        rigpy.LiveAssembler("not a csv")


def rot_xyz(roll, pitch, yaw):
    """scipy R.from_euler('xyz', [roll, pitch, yaw]).as_matrix(): Rz @ Ry @ Rx."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def test_fuse_transform():
    # Order matters: extrinsic x then z rotates +y to +z (the reverse order would give -x).
    e = {"roll": math.pi / 2, "pitch": 0.0, "yaw": math.pi / 2, "x": 0.0, "y": 0.0, "z": 0.0}
    out = rigpy.fuse_transform(np.array([[0, 1, 0]], dtype=np.float32), e)
    assert out.dtype == np.float32 and out.shape == (1, 3)
    assert np.allclose(out, [[0, 0, 1]], atol=1e-6)
    # hesai_livox/extrinsic.json, matrix from scipy R.from_euler('xyz', ...).as_matrix()
    e = {"x": -0.0013478170622784828, "y": -0.0025169468859759687, "z": 0.12205791185412769,
         "roll": 0.01043199862381572, "pitch": -0.0031802360564969767, "yaw": 1.3713855491857099, "rmse": 0.05}
    scipy_m = np.array([[0.19809081742929885, -0.980136705397328, 0.009595143722894469],
                        [0.9801785113860197, 0.19804852230169928, -0.005183496040244891],
                        [0.0031802306957340494, 0.010431756658595259, 0.9999405305245594]])
    assert np.allclose(rot_xyz(e["roll"], e["pitch"], e["yaw"]), scipy_m, atol=1e-12)
    p = np.random.default_rng(0).uniform(-50, 50, (10_000, 3)).astype(np.float32)
    ref = (p.astype(np.float64) @ scipy_m.T + [e["x"], e["y"], e["z"]]).astype(np.float32)
    assert np.allclose(rigpy.fuse_transform(p, e), ref, atol=1e-5)
    assert np.allclose(rigpy.fuse_transform(p[::2], e), ref[::2], atol=1e-5)  # non-contiguous input
    assert rigpy.fuse_transform(np.zeros((0, 3), np.float32), e).shape == (0, 3)
    with pytest.raises(ValueError):
        rigpy.fuse_transform(np.zeros((4, 2), np.float32), e)
    with pytest.raises(KeyError):
        rigpy.fuse_transform(p, {"x": 0})


@pytest.mark.skipif(not SOAK30.is_dir(), reason="soak30 recording absent")
def test_soak30_read_frame_fast():
    s = rigpy.Session(SOAK30)
    for st in ("hesai", "livox_points"):
        s.read_frame(st, 1000)  # warm
        best = min(_timed(s, st) for _ in range(5))
        assert best < 0.05, (st, best)


def _timed(s, st):
    t = time.perf_counter()
    f = s.read_frame(st, 1000)
    dt = time.perf_counter() - t
    assert len(f["intensity"]) > 0
    return dt
