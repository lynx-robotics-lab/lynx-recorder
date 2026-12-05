import heapq
import math
import os
import pathlib
import socket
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


def merged_records(path):
    """Every record of the session, in host-receive order across streams (what rigd's tap would send)."""
    key = lambda d: struct.unpack_from("<Q", d)[0]
    return list(heapq.merge(*(records(path / f"{st}.rpk") for st in ("hesai", "livox_points", "livox_imu")), key=key))


def test_live_assembler_batched_datagrams(mini_session):
    corr = (mini_session / "hesai_correction.dat").read_text()
    recs = merged_records(mini_session)
    one, batched = rigpy.LiveAssembler(corr), rigpy.LiveAssembler(corr)
    a = [f for r in recs for f in one.push(r)]
    b = [f for i in range(0, len(recs), 16) for f in batched.push(b"".join(recs[i:i + 16]))]
    frames = lambda out: [f for f in out if f["stream"] != "livox_imu"]
    assert len(frames(a)) == len(frames(b)) > 0
    for x, y in zip(frames(a), frames(b)):
        assert x["stream"] == y["stream"] and x["start_ns"] == y["start_ns"]
        assert all(np.array_equal(x[k], y[k]) for k in FRAME_KEYS)
    imu = lambda out: np.concatenate([f["t_ns"] for f in out if f["stream"] == "livox_imu"])
    assert np.array_equal(imu(a), imu(b))
    batched.push(recs[0] + b"xyz")  # a torn tail is dropped, not an error
    with pytest.raises(ValueError):
        batched.push(b"xyz")


class Feeder:
    """A TapReader bound in tmp_path, and a socket sending it batched datagrams."""

    def __init__(self, tmp_path, corr):
        self.path = str(tmp_path / "tap.sock")
        self.r = rigpy.TapReader(self.path, corr)
        self.tx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.sent = 0

    def send(self, recs, per=16):
        for i in range(0, len(recs), per):
            self.tx.sendto(b"".join(recs[i:i + per]), self.path)
            self.sent += 1

    def wait(self):
        end = time.monotonic() + 20
        while self.r.stats()["packets"] < self.sent:
            assert time.monotonic() < end, (self.r.stats(), self.sent)
            time.sleep(0.001)


def tap_threads():
    names = (open(f"/proc/self/task/{t}/comm").read().strip() for t in os.listdir("/proc/self/task"))
    return sum(n == "tap-reader" for n in names)


@pytest.mark.parametrize("which", ["mini_session", "mini_session_gap"])
def test_tap_reader_reproduces_read_frame(which, request, tmp_path):
    path = request.getfixturevalue(which)
    s = rigpy.Session(path)
    f = Feeder(tmp_path, (path / "hesai_correction.dat").read_text())
    recs = merged_records(path)
    got = {"hesai": [], "livox_points": []}
    imu = []
    for i in range(0, len(recs), 64):  # a poll every 4 datagrams: well inside the 3 frames kept
        f.send(recs[i:i + 64])
        f.wait()
        for x in f.r.poll():
            (imu if x["stream"] == "livox_imu" else got[x["stream"]]).append(x)
    st = f.r.stats()
    assert st["records"] == len(recs) and st["packets"] == f.sent and st["recv_errors"] == 0 and st["ui_skipped"] == 0
    assert st["bytes"] == sum(map(len, recs))
    for stream, out in got.items():
        assert len(out) == s.frame_count(stream) - 1  # the last frame never completes live
        times = s.frame_times(stream)
        for i, fr in enumerate(out):
            ref = s.read_frame(stream, i)
            for k in FRAME_KEYS:
                assert np.array_equal(fr[k], ref[k]), (stream, i, k)
            check_frame(fr)
            assert fr["start_ns"] == (times[i] // 100_000_000 * 100_000_000 if stream == "livox_points" else times[i])
    t = np.concatenate([x["t_ns"] for x in imu])
    assert np.array_equal(t, s.read_imu(0, 2**64 - 1)["t_ns"])
    assert all(x["gyro"].shape == (len(x["t_ns"]), 3) for x in imu)
    f.r.close()


def test_tap_reader_slow_consumer_skips_frames_not_records(mini_session, tmp_path):
    corr = (mini_session / "hesai_correction.dat").read_text()
    recs = merged_records(mini_session)
    ref = rigpy.LiveAssembler(corr)
    completed = [x for r in recs for x in ref.push(r) if x["stream"] != "livox_imu"]
    f = Feeder(tmp_path, corr)
    f.send(recs)
    f.wait()  # nobody polled during the whole session
    out = f.r.poll()
    frames = [x for x in out if x["stream"] != "livox_imu"]
    assert sorted(x["stream"] for x in frames) == ["hesai"] * 3 + ["livox_points"] * 3
    st = f.r.stats()
    assert st["ui_skipped"] == len(completed) - 6 > 0
    assert st["records"] == len(recs) and st["recv_errors"] == 0  # a slow UI loses no packets
    for stream in ("hesai", "livox_points"):  # the newest ones survive, oldest first
        mine = [x for x in frames if x["stream"] == stream]
        want = [x for x in completed if x["stream"] == stream][-3:]
        assert [x["start_ns"] for x in mine] == [x["start_ns"] for x in want]
    assert out[-1]["stream"] == "livox_imu" and len(out[-1]["t_ns"]) == sum(1 for r in recs if r[17] == 2)
    assert f.r.poll() == []  # taken
    f.r.close()


def test_tap_reader_close_joins_and_unbinds(tmp_path):
    before = tap_threads()
    r = rigpy.TapReader(str(tmp_path / "t.sock"), None)
    assert tap_threads() == before + 1 and os.path.exists(tmp_path / "t.sock")
    with pytest.raises(OSError):  # the address is taken
        rigpy.TapReader(str(tmp_path / "t.sock"), None)
    t = time.monotonic()
    r.close()
    assert time.monotonic() - t < 1 and tap_threads() == before
    assert not os.path.exists(tmp_path / "t.sock")
    r.close()  # idempotent
    assert r.poll() == [] and r.stats()["packets"] == 0
    r2 = rigpy.TapReader(str(tmp_path / "t.sock"), None)
    del r2  # dropping it also stops the thread
    assert tap_threads() == before


def test_tap_reader_bad_input(tmp_path):
    with pytest.raises(ValueError):
        rigpy.TapReader(str(tmp_path / "a.sock"), "not a csv")
    f = Feeder(tmp_path, None)
    f.tx.sendto(b"short", f.path)
    f.sent += 1
    f.wait()
    assert f.r.stats()["recv_errors"] == 1 and f.r.poll() == []
    f.r.set_correction(None)
    with pytest.raises(ValueError):
        f.r.set_correction("not a csv")
    f.r.close()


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


def sbg_record(host, ts_us, msg_id, payload):
    """A tap record as rigd sends it: kind 4, sensor_ts = unwrapped SBG µs * 1000, the whole sbgECom frame (CRC not checked)."""
    frame = bytes([0xFF, 0x5A, msg_id, 0]) + struct.pack("<H", len(payload)) + payload + b"\0\0\x33"
    return struct.pack("<QQBBH", host, ts_us * 1000, 1, 4, len(frame)) + frame


def test_tap_decodes_sbg_imu_and_quaternion(tmp_path):
    imu = struct.pack("<IH3i3ih", 5, 0, *(round(v * 1048576) for v in (0.5, -0.25, -9.75)),
                      *(round(v * 67108864) for v in (0.125, -0.5, 1.0)), round(31.5 * 256))
    quat = struct.pack("<I4f3fI", 5, 1, 0, 0, 0, 0.01, 0.02, 0.5, 0)
    recs = [sbg_record(100 + i, 1_000 + 5_000 * i, 44, imu) for i in range(3)] + [sbg_record(200, 2_000, 7, quat),
            sbg_record(201, 3_000, 2, b"\0" * 4)]  # UTC (too short anyway): ignored
    out = rigpy.LiveAssembler(None).push(b"".join(recs))
    assert [x["stream"] for x in out] == ["sbg_imu", "sbg_quat"]
    i, q = out
    assert i["t_ns"].tolist() == [1_000_000, 6_000_000, 11_000_000] and i["host_ns"].tolist() == [100, 101, 102]
    assert np.allclose(i["acc"], [[0.5, -0.25, -9.75]] * 3) and np.allclose(i["gyro"], [[0.125, -0.5, 1.0]] * 3)
    assert np.allclose(i["temp_c"], 31.5)
    assert q["t_ns"].tolist() == [2_000_000] and np.allclose(q["q"], [[1, 0, 0, 0]]) and np.allclose(q["std"], [[0.01, 0.02, 0.5]])
    f = Feeder(tmp_path, None)  # the reader thread keeps them for poll(), with the Livox IMU's host times
    f.send(recs, per=2)
    f.wait()
    got = {x["stream"]: x for x in f.r.poll()}
    assert set(got) == {"sbg_imu", "sbg_quat"} and len(got["sbg_imu"]["t_ns"]) == 3
    assert f.r.poll() == []
    f.r.close()


def test_read_sbg_from_a_recorded_session(mini_session, tmp_path):
    """Session.read_sbg decodes the recorded sbg stream: IMU, quaternion, EKF_NAV (INS) and GPS1_POS (GNSS fix)."""
    import json
    import shutil
    d = tmp_path / "with_sbg"
    shutil.copytree(mini_session, d)
    imu = struct.pack("<IH3i3ih", 5, 0, *(round(v * 1048576) for v in (0.5, -0.25, -9.75)),
                      *(round(v * 67108864) for v in (0.125, -0.5, 1.0)), round(31.5 * 256))
    quat = struct.pack("<I4f3fI", 5, 1, 0, 0, 0, 0.01, 0.02, 0.5, 0)
    nav = struct.pack("<I3f3fddd f3fI", 5, 1.0, 2.0, -0.5, 0.1, 0.1, 0.2, 23.81, 90.41, 12.5, -48.0, 0.02, 0.03, 0.05, 7)
    gnss = struct.pack("<IIIddd f3f BHHB I", 5, 7 << 6, 1000, 23.8100001, 90.4100002, 12.6, -48.0, 0.01, 0.01, 0.02,
                       17, 0xFFFF, 0xFFFF, 21, 0)
    recs = [sbg_record(10, 1_000 + 5_000 * i, 44, imu) for i in range(4)] + [
        sbg_record(20, 2_000, 7, quat), sbg_record(21, 3_000, 8, nav), sbg_record(22, 4_000, 14, gnss),
        sbg_record(23, 9_000_000, 8, nav)]  # outside the window asked below
    blob = b"RIGPK001" + b"".join(recs)
    (d / "sbg.rpk").write_bytes(blob)
    (d / "sbg.idx").unlink(missing_ok=True)
    meta = json.loads((d / "session.json").read_text())
    meta["streams"]["sbg"] = {"file": "sbg.rpk", "kind": 4, "packets": len(recs), "bytes": len(blob)}
    (d / "session.json").write_text(json.dumps(meta))
    got = {x["stream"]: x for x in rigpy.Session(d).read_sbg(0, 1_000_000_000)}
    assert set(got) == {"sbg_imu", "sbg_quat", "sbg_nav", "sbg_gnss"}
    assert got["sbg_imu"]["t_ns"].tolist() == [1_000_000, 6_000_000, 11_000_000, 16_000_000]
    assert np.allclose(got["sbg_imu"]["acc"], [[0.5, -0.25, -9.75]] * 4)
    n = got["sbg_nav"]
    assert n["t_ns"].tolist() == [3_000_000] and n["llh"].dtype == np.float64
    assert np.allclose(n["llh"], [[23.81, 90.41, 12.5]]) and np.allclose(n["vel_ned"], [[1.0, 2.0, -0.5]])
    assert np.allclose(n["pos_std"], [[0.02, 0.03, 0.05]]) and n["status"].tolist() == [7]
    g = got["sbg_gnss"]
    assert np.allclose(g["llh"], [[23.8100001, 90.4100002, 12.6]], atol=1e-9) and g["fix_type"].tolist() == [7]
    assert g["num_sv"].tolist() == [17]
    assert rigpy.Session(mini_session).read_sbg(0, 2**63) == []  # no sbg stream: nothing
