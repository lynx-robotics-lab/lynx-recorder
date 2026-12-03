"""Scene (depth) calibration on a ray-cast room: floor, walls, a lander-sized box and a crate, seen by a ZED depth map
and a 360° lidar at a known T; the solver must find T from its heading search, and refuse a floor-only scene."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from lynx_recorder.calib import scene as S
from lynx_recorder.calib.camlidar_flow import apply_T

W, H = 640, 360
K = np.array([[320., 0, 320], [0, 320, 180], [0, 0, 1]])
FLOOR = 0.5  # camera frame: y down, so the floor is the plane y = 0.5


def cast(o, d, boxes, walls=True):
    """Distance along unit rays `d` from `o` to the nearest surface (inf if none). Camera frame."""
    t = np.full(len(d), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        planes = [(1, FLOOR)] + ([(0, -4.0), (0, 4.0), (2, 4.0), (2, -3.0)] if walls else [])
        for ax, c in planes:
            s = (c - o[ax]) / d[:, ax]
            t = np.where((s > 0) & (s < t), s, t)
        for lo, hi in boxes:
            a, b = (np.asarray(lo) - o) / d, (np.asarray(hi) - o) / d
            t0, t1 = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            hit = (t1 >= t0) & (t0 > 0)
            t = np.where(hit & (t0 < t), t0, t)
    return t


BOXES = [((-0.4, -0.1, 2.2), (0.4, FLOOR, 2.9)),  # the lander, 2.4 m ahead
         ((0.9, 0.1, 1.6), (1.3, FLOOR, 2.0)),  # a crate to the right
         ((-1.8, -0.5, 3.0), (-1.2, FLOOR, 3.4))]  # a cabinet to the left


def render_depth(boxes, walls=True):
    v, u = np.mgrid[0:H, 0:W]
    d = np.column_stack([(u.ravel() - K[0, 2]) / K[0, 0], (v.ravel() - K[1, 2]) / K[1, 1], np.ones(u.size)])
    n = np.linalg.norm(d, axis=1)
    t = cast(np.zeros(3), d / n[:, None], boxes, walls)
    return (t / n).reshape(H, W).astype(np.float32)  # z = range / |ray| for a z=1 ray


def lidar_scan(T, boxes, walls=True, rng=None):
    """Points of a 360° scan from the lidar at T (lidar -> camera), in the lidar frame, with 1 cm noise."""
    az, el = np.meshgrid(np.radians(np.arange(0, 360, 0.2)), np.radians(np.arange(-16, 30, 0.33)))
    dl = np.column_stack([np.cos(el.ravel()) * np.cos(az.ravel()), np.cos(el.ravel()) * np.sin(az.ravel()), np.sin(el.ravel())])
    dc = dl @ T[:3, :3].T
    t = cast(T[:3, 3], dc, boxes, walls)
    ok = np.isfinite(t) & (t < 8)
    p = dl[ok] * t[ok, None]
    return p + (rng or np.random.default_rng(0)).normal(0, 0.01, p.shape)


def true_T():
    T = S.prior(52)  # between two 15° starts
    T[:3, :3] = T[:3, :3] @ Rotation.from_euler('xy', [2.0, -1.5], degrees=True).as_matrix()
    T[:3, 3] += [0.02, -0.03, 0.04]
    return T


def test_recovers_T_from_a_room_scene():
    T = true_T()
    img = np.zeros((H, W, 3), np.uint8)
    v = S.make_view([render_depth(BOXES)], img, K, lidar_scan(T, BOXES))
    res = S.solve([v], T_lh=np.eye(4))
    err_deg = np.degrees(np.linalg.norm(Rotation.from_matrix(res['T'][:3, :3] @ T[:3, :3].T).as_rotvec()))
    assert err_deg < 0.3 and np.linalg.norm(res['T'][:3, 3] - T[:3, 3]) < 0.01, (err_deg, res['T'][:3, 3] - T[:3, 3])
    assert res['good'] >= S.MIN_GOOD and res['agree'] >= 2 and res['prior_cm'] < 6
    assert abs(res['livox_x_deg'] - (-52)) < 1  # lidar x was turned 52° to the camera's left
    assert abs(res['hesai_0_deg'] - (-52 - 90)) < 1 and res['boards'] == [None]  # T_lh = I: the Hesai's 0° (its y) is 90° left of x


def test_camera_at_floor_level_with_only_the_lander(monkeypatch):
    """The rig on the floor: the ZED (2 cm up) hardly sees the floor, so the lander's front face is the biggest plane in
    its depth; it must still count (only the lidar's level floor is left out of the score)."""
    monkeypatch.setattr(__import__(__name__), 'FLOOR', 0.02)
    f = 0.02
    lander = [((-0.5, f - 0.9, 2.2), (0.5, f - 0.25, 2.8))] + [((x, f - 0.25, z), (x + 0.1, f, z + 0.1))
                                                               for x in (-0.45, 0.35) for z in (2.1, 2.6)]
    T = true_T()
    d = render_depth(lander, walls=False) + np.random.default_rng(1).normal(0, 0.01, (H, W)).astype(np.float32)
    res = S.solve([S.make_view([d], np.zeros((H, W, 3), np.uint8), K, lidar_scan(T, lander, walls=False))])
    err_deg = np.degrees(np.linalg.norm(Rotation.from_matrix(res['T'][:3, :3] @ T[:3, :3].T).as_rotvec()))
    assert err_deg < 1.0 and np.linalg.norm(res['T'][:3, 3] - T[:3, 3]) < 0.025 and res['agree'] >= 3, (err_deg, res['T'][:3, 3] - T[:3, 3])


def test_floor_only_scene_is_refused():
    T = true_T()
    v = S.make_view([render_depth([], walls=False)], np.zeros((H, W, 3), np.uint8), K, lidar_scan(T, [], walls=False))
    with pytest.raises(ValueError, match='off the floor'):
        S.solve([v])


def test_clean_depth_drops_edges_and_range():
    d = np.full((20, 20), 2.0, np.float32)
    d[:, 10:] = 3.0  # a step: both sides of it go, 2 px wide each way
    d[0, 0] = 9.0
    c = S.clean_depth([d, d + 0.001, d - 0.001])
    assert np.isnan(c[5, 7:13]).all() and np.isfinite(c[5, :6]).all() and np.isfinite(c[5, 14:]).all()
    assert np.isnan(c[0, 0]) and abs(c[5, 2] - 2.0) < 1e-6


def test_scene_page_capture_solve_accept(qapp, xdg, monkeypatch, tmp_path):
    import time

    from lynx_recorder import calibration
    from lynx_recorder.calib import camlidar_flow as F, scene_page as P
    from lynx_recorder.calib import screen as SC
    from lynx_recorder.main_window import MainWindow
    from lynx_recorder.settings import Settings

    s = Settings()
    s.cameras = [{'serial': 32957407, 'resolution': 'HD720', 'fps': 15, 'enabled': True}]
    T = true_T()
    depth, img = render_depth(BOXES), np.zeros((H, W, 3), np.uint8)
    intr = {'fx': K[0, 0], 'fy': K[1, 1], 'cx': K[0, 2], 'cy': K[1, 2], 'width': W, 'height': H}
    seq = iter(range(2, 10**6, 2))
    monkeypatch.setattr(P, 'zed_status', lambda serial: {'depth': 'on', 'depth_mode': 'NEURAL_PLUS'})
    monkeypatch.setattr(F, 'zed_intrinsics', lambda serial: intr)
    monkeypatch.setattr(F, 'full_res', lambda serial, on: None)  # never the real /dev/shm flags
    monkeypatch.setattr(P.shm, 'latest', lambda serial: (img, 0, next(seq)))
    asked = []
    monkeypatch.setattr(P.shm, 'want_snapshot', asked.append)
    monkeypatch.setattr(P.shm, 'snap_flag', lambda serial: '/nonexistent/flag')  # lynx-zed answered at once
    monkeypatch.setattr(P.shm, 'read', lambda path, depth=False, dm=depth: (img, depth_noise(dm), 0, next(seq)))
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path))
    win = MainWindow(s)
    scr = win.findChildren(SC.CalibScreen)[0]
    page = scr.scene_page
    win.show()
    win.go(2)
    scr.mode.group.button(2).click()
    assert scr.pages.currentIndex() == 2 and not page.solve_b.isEnabled()
    page.st.acc.add(time.monotonic(), lidar_scan(T, BOXES))
    page.capture()
    end = time.monotonic() + 60
    while (page.st.snap or page.busy or page.st.job) and time.monotonic() < end:
        page.poll()
        qapp.processEvents()
        time.sleep(0.02)
        if not (page.st.snap or page.busy) and page.st.views and page.st.job is None and page.st.result is None:
            page.solve()
    assert len(asked) == P.SNAPS and len(page.st.views) == 1, page.st.msg
    saved = list((tmp_path / 'lynx-recorder' / 'scene').glob('32957407-*.npz'))
    assert len(saved) == 1 and np.load(saved[0])['lidar'].dtype == np.float32
    assert page.st.result is not None, page.st.msg
    assert np.linalg.norm(page.st.result['T'][:3, 3] - T[:3, 3]) < 0.01 and 'LIVOX → CAMERA' in page.res_l.text()
    page.accept()
    e = calibration.cameras()['32957407']
    assert e['method'] == 'scene_depth' and e['lidar_frame'] == 'livox' and np.allclose(e['T_cam_lidar'], page.T(), atol=1e-6)
    win.close()


def depth_noise(d, rng=np.random.default_rng(3)):
    return d + rng.normal(0, 0.005, d.shape).astype(np.float32)
