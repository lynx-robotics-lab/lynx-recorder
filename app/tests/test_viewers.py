"""Live viewers: camera grid and strip layout, depth to points, the Cameras cell's depth switch (off by default), the
splitter's saved state, and the IMU viewer's history and time-offset estimate."""
import math
import os

import numpy as np
import pytest

from lynx_recorder.live import cameras as C
from lynx_recorder.live import imu as I
from lynx_recorder.live.camera import strip_rects
from lynx_recorder.settings import Settings
from lynx_recorder.zed import depth as D
from lynx_recorder.zed import shm


def test_strip_tiles_fit_and_keep_16_9():
    for orient, W, H in (('right', 360, 900), ('bottom', 1200, 240)):
        for n in (1, 2, 3, 4):
            rects = strip_rects(n, W, H, orient)
            assert len(rects) == n
            for x, y, w, h in rects:
                assert x >= 0 and y >= 0 and x + w <= W and y + h <= H and abs(w / h - 16 / 9) < 0.02
    assert strip_rects(4, 360, 900, 'right')[0][2] == 360  # four 16:9 tiles of 360 px fit in 900 px
    assert strip_rects(4, 360, 600, 'right')[0][3] < 150  # they shrink to fit


def test_depth_points_of_a_plane():
    K = np.array([[100.0, 0, 50], [0, 100.0, 40], [0, 0, 1]])
    depth = np.full((80, 100), 2.0, np.float32)
    depth[0, 0], depth[0, 1], depth[0, 2] = np.nan, np.inf, 0  # no depth there
    bgr = np.zeros((80, 100, 3), np.uint8)
    bgr[30, 60] = (10, 20, 30)
    xyz, rgb = D.cloud(depth, bgr, K)
    frames, _ = C.cloud_frames([1], 1, {}, {}, imu=False)
    xyz = C.apply(frames[1][0], xyz)
    assert len(xyz) == 80 * 100 - 3 and xyz.dtype == np.float32 and rgb.dtype == np.uint8
    assert np.allclose(xyz[:, 0], 2.0)  # 2 m in front of the camera is x = 2 in the viewport (x forward, y left, z up)
    i = 30 * 100 + 60 - 3  # pixel (u 60, v 30): 0.2 m right and 0.2 m up of the optical axis
    assert np.allclose(xyz[i], (2.0, -0.2, 0.2)) and tuple(rgb[i]) == (30, 20, 10)  # BGR -> RGB


def _T(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def _rot(axis, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    i, j = [k for k in range(3) if k != axis]
    R = np.eye(3)
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


def test_cameras_fuse_through_their_lidar_calibrations():
    """A point seen by two calibrated cameras lands on one spot in the cloud; an uncalibrated camera goes beside; the lidar
    goes through the active camera's calibration."""
    T = {1: _T(_rot(1, 10), (0.1, -0.2, 0.05)), 2: _T(_rot(1, -35) @ _rot(0, 5), (-0.3, 0.1, 0.2))}  # T_cam_lidar
    p_lidar = np.array([[2.0, 0.5, 0.3]])
    seen = {s: C.apply(T[s], p_lidar) for s in T}  # the point in each camera's frame
    frames, M_lidar = C.cloud_frames([1, 2, 3], 1, T, {}, imu=False)
    a, b = C.apply(frames[1][0], seen[1]), C.apply(frames[2][0], seen[2])
    assert frames[1][1] and frames[2][1] and np.allclose(a, b, atol=1e-6)
    assert np.allclose(C.apply(M_lidar, p_lidar), a, atol=1e-6)
    M3, fused = frames[3]
    assert not fused and np.allclose(M3[:3, 3], (0, -C.BESIDE_M, 0))  # to the right of the active camera
    frames, M_lidar = C.cloud_frames([1, 2], 2, {1: T[1]}, {}, imu=False)  # active camera not calibrated: nothing fused
    assert M_lidar is None and not frames[1][1] and frames[2][1]


def test_imu_orientation_levels_by_roll_and_pitch_only():
    from lynx_recorder.orient import quat_from_euler
    # a camera nose down 30 deg, rolled 10, yawed 70: its IMU quaternion in lynx-zed's camera frame (inverse of zed_quat)
    w, bx, by, bz = quat_from_euler(math.radians(10), math.radians(-30), math.radians(70))
    R = C.level_R((-by, -bz, bx, w))
    fwd = R @ np.array([1.0, 0, 0])
    assert math.isclose(fwd[2], -0.5, abs_tol=1e-9)  # straight ahead of it is 30 deg below the horizon
    assert abs(fwd[1]) < 1e-9  # no yaw: forward stays in the x-z plane
    M = C.cloud_frames([1], 1, {}, {1: (-by, -bz, bx, w)}, imu=True)[0][1][0]
    ax, rgb = C.axes_points(M)
    assert len(ax) == len(rgb) == 120 and np.allclose(ax[0], 0)


def test_depth_colour_scale_and_invalid_pixels():
    d = np.linspace(1, 5, 100, dtype=np.float32).reshape(10, 10)
    d[0, 0] = np.nan
    lo, hi = C.depth_range(d)
    assert 1 <= lo < 1.2 and 4.8 < hi <= 5
    img = C.colorize(d, lo, hi)
    assert img.shape == (10, 10, 3) and not img[0, 0].any() and img[5, 5].any()
    assert C.depth_range(np.full((4, 4), np.nan)) == (0.3, 10.0)


def test_depth_defaults_off_and_follows_the_switch(qapp, xdg, tmp_path, monkeypatch):
    """First run: every camera shows LEFT with no depth and asks for nothing. DEPTH keeps the flag fresh, off removes it,
    and the choice is saved per camera. ONE shows the active camera, ALL every camera in compact rows."""
    monkeypatch.setattr(shm, 'depth_flag', lambda s: str(tmp_path / f'{s}.depth'))
    monkeypatch.setattr(shm, 'view_flag', lambda s: str(tmp_path / f'{s}.view'))
    s = Settings()
    assert s.view_mode(1234) == 'image' and s.cam_view(1234) == ('left', 'depth')
    cams = [{'serial': 1234, 'resolution': 'HD720', 'fps': 30, 'enabled': True},
            {'serial': 5678, 'resolution': 'HD1080', 'fps': 15, 'enabled': True}]
    modes = []
    ws = C.CamerasWorkspace(s, lambda *a: modes.append(a))
    ws.sync(cams)
    cell = ws.cells[1234]
    assert ws.active == 1234 and not cell.depth_on and cell.isVisibleTo(ws) and not ws.cells[5678].isVisibleTo(ws)
    ws.on_status({'1234': {'state': 'running', 'fps': 30.0, 'dropped': 0, 'depth': 'off'}})
    assert not os.path.exists(tmp_path / '1234.depth') and not shm.depth_wanted(1234) and not os.path.exists(tmp_path / '1234.view')
    cell.dbtn.click()
    assert shm.depth_wanted(1234) and Settings().view_mode(1234) == 'depth'
    ws.on_status({'1234': {'state': 'running', 'depth': 'paused'}})
    assert cell.depth.note == 'DEPTH PAUSED WHILE RECORDING'
    cell.set_view('sbs')
    assert shm.view_request(1234) == ('sbs', 'depth') and Settings().cam_view(1234) == ('sbs', 'depth')
    assert cell.image.source == shm.view_path(1234)
    cell.dbtn.click()
    assert not os.path.exists(tmp_path / '1234.depth') and Settings().view_mode(1234) == 'image'
    # the chooser and the pickers act on the active camera; ALL shows both, compact
    ws.set_active(5678)
    assert ws.cells[5678].isVisibleTo(ws) and not cell.isVisibleTo(ws) and ws.res.currentText() == 'HD1080'
    ws.res.setCurrentText('HD720')
    ws.mode_changed(True)
    assert modes == [(5678, 'HD720', 15)]
    ws.set_recording(True)
    assert not ws.res.isEnabled()
    ws.layout_t.group.button(1).click()
    assert Settings().cams_ws['layout'] == 'all' and cell.isVisibleTo(ws) and ws.cam_ticks.isVisibleTo(ws)
    assert C.header_text(cams[0], {'state': 'running', 'fps': 29.97, 'dropped': 2, 'temperature_c': {'imu': 36.4}, 'link_mbps': 5000.0}) \
        == '30.0 FPS  ·  2 DROPPED  ·  36.4 °C  ·  USB 3  ·  HD720 @ 30'
    assert C.header_text(cams[0], None) == 'NOT RUNNING  ·  HD720 @ 30'


def test_split_and_viewer_are_saved_and_restored(qapp, xdg):
    from PySide6.QtCore import Qt

    from lynx_recorder.live.screen import LiveScreen
    from lynx_recorder.main_window import MainWindow

    s = Settings()
    s.cameras = [{'serial': 4321, 'resolution': 'HD720', 'fps': 30, 'enabled': True}]
    w = MainWindow(s)
    w.resize(1400, 900)
    w.show()
    qapp.processEvents()
    lv = w.findChildren(LiveScreen)[0]
    assert lv.orient == 'right' and lv.split.orientation() == Qt.Horizontal and lv.strip_box.isVisible()
    lv.set_orient('bottom')
    lv.split.setSizes([400, 300])
    lv.save_split()
    lv.set_viewer(2)
    saved = Settings().live_split
    assert saved['orient'] == 'bottom' and saved['sizes'] == lv.split.sizes() and Settings().live_viewer == 2
    w.close()
    w2 = MainWindow(Settings())
    w2.resize(1400, 900)
    w2.show()
    qapp.processEvents()
    lv2 = w2.findChildren(LiveScreen)[0]
    assert lv2.pages.currentIndex() == 2 and lv2.split.orientation() == Qt.Vertical
    lv2.set_viewer(0)  # the divider goes on when the lidar page first shows
    qapp.processEvents()
    assert lv2.split.sizes() == saved['sizes']
    w2.close()


def smooth_gyro(t_s, seed=0):
    """A rotating rig: a few sines per axis (rad/s)."""
    rng = np.random.default_rng(seed)
    f, ph = rng.uniform(0.2, 2.0, (3, 4)), rng.uniform(0, 6, (3, 4))
    return np.stack([np.sin(2 * np.pi * f[k] * t_s[:, None] + ph[k]).sum(1) for k in range(3)], 1)


def test_time_offset_estimate_finds_the_lag_and_asks_for_motion():
    t = np.arange(0, 30, 1 / 200)
    t0 = 1_800_000_000_000_000_000
    ta = t0 + (t * 1e9).astype(np.int64)
    a = smooth_gyro(t)
    b = smooth_gyro(t - 0.025)  # b(t) = a(t - 25 ms): b runs late, its lag is -25 ms
    still = np.random.default_rng(1).normal(0, 0.002, a.shape)
    res = I.estimate_offsets({'livox': (ta, a), 'zed:1': (ta, b), 'sbg': (ta, still)}, 'livox')
    lag, corr = res['zed:1']
    assert abs(lag + 25) < 1 and corr > 0.9
    assert res['sbg'].startswith('Move the rig')
    pulses = lambda ts: np.stack([sum(np.exp(-((ts - c) / 0.4) ** 2) for c in (4, 11, 17, 24)) * 2] * 3, 1)  # four turns of the rig
    far = I.estimate_offsets({'livox': (ta, pulses(t)), 'zed:1': (ta, pulses(t - 0.35))}, 'livox')  # beyond the +-200 ms search
    assert far['zed:1'].startswith('offset beyond')


def test_project_lidar_draws_points_on_the_tile(qapp, monkeypatch, tmp_path):
    """PROJECT LIDAR: points in the Livox frame go through T_cam_lidar and the scaled intrinsics onto the image."""
    from lynx_recorder.calib.engine import to_T
    from lynx_recorder.live.camera import CameraStrip
    from lynx_recorder.live.screen import lidar_in_livox

    serial = 99000088
    monkeypatch.setattr(shm, 'shm_path', lambda s: str(tmp_path / f'img-{s}'))
    w = shm.ShmWriter(shm.shm_path(serial), 160 * 90 * 3)
    w.publish(np.zeros((90, 160, 3), np.uint8), 1)
    T = np.array([[0, -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])  # Livox (x fwd, y left, z up) -> camera
    strip = CameraStrip()
    strip.T = {serial: T}
    strip.set_cameras([serial])
    assert strip.toggles[serial].isEnabled()
    tile = strip.tiles[serial]
    tile.set_status({'state': 'running', 'intrinsics': {'fx': 400.0, 'fy': 400.0, 'cx': 320.0, 'cy': 180.0, 'width': 640, 'height': 360}})
    tile.set_projection(np.array([[3.0, 0, 0], [5.0, 1.0, 0.5]], np.float32), T)  # straight ahead: the image centre
    tile.poll()
    img = tile.img
    assert img.pixelColor(80, 45).value() > 0 and img.pixelColor(5, 5).value() == 0
    w.publish(np.zeros((90, 160, 3), np.uint8), 2)
    tile.seq = None
    tile.set_projection(np.array([[-3.0, 0, 0], [3.0, 50.0, 0]], np.float32), T)  # behind and far off to the side: nothing to draw
    tile.poll()
    assert tile.img.pixelColor(80, 45).value() == 0
    w.close()
    ext = {'x': 1.0, 'y': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}  # Livox -> Hesai: +1 m in x
    hes = np.array([[2.0, 0, 0]], np.float32)
    layers = [('hes', hes, None, None), ('liv', hes + [1, 0, 0], None, None)]
    assert np.allclose(lidar_in_livox(layers, ext), [[1, 0, 0], [2, 0, 0]])  # both layers back in the Livox frame
    assert np.allclose(lidar_in_livox(layers, None), [[3, 0, 0]])  # uncalibrated: the raw Livox layer only
    assert np.allclose(to_T(ext)[:3, 3], [1, 0, 0])
    strip.maximise(serial)  # double-click: the tile takes the whole strip, again to restore
    assert strip.solo == serial
    strip.tiles[serial].doubleClicked.emit()
    assert strip.solo is None


def test_depth_hover_reads_metres(qapp):
    from PySide6.QtCore import QPointF
    from PySide6.QtGui import QMouseEvent
    from PySide6.QtCore import QEvent, Qt

    v = C.DepthView()
    v.resize(400, 251)
    d = np.full((90, 160), 2.5, np.float32)
    d[:, :80] = np.nan
    v.set_depth(d)
    r = v._rect()
    for x, want in ((r.x() + r.width() * 0.75, 2.5), (r.x() + r.width() * 0.25, None)):
        e = QMouseEvent(QEvent.MouseMove, QPointF(x, r.center().y()), QPointF(x, r.center().y()), Qt.NoButton, Qt.NoButton, Qt.NoModifier)
        v.mouseMoveEvent(e)
        assert (v.hover[1] == want) if want else np.isnan(v.hover[1])
    v.grab()  # paints the legend and the readout without error


def test_host_times_map_a_device_clock_to_the_host():
    rng = np.random.default_rng(2)
    dev = np.arange(0, 10_000_000_000, 5_000_000, dtype=np.int64)  # 10 s at 200 Hz, device clock from boot
    host = dev + 1_800_000_000_000_000_000 + rng.exponential(2e6, len(dev)).astype(np.int64) + 300_000
    got = I.host_times({'t': dev, 'host': host})
    assert np.abs(got - (dev + 1_800_000_000_000_000_000 + 300_000)).max() < 200_000
    assert np.array_equal(I.host_times({'t': dev}), dev)  # a ZED stamps host time already


def test_history_keeps_the_newest_window_and_restarts_with_the_clock():
    h = I.History()
    for k in range(80):  # 80 s at 10 Hz, in 1 s chunks
        t = (k * 1_000_000_000 + np.arange(10) * 100_000_000).astype(np.int64)
        h.add('livox', t=t, host=t, gyro=np.zeros((10, 3)), acc=np.zeros((10, 3)))
    d = h.get('livox')
    assert (d['t'][-1] - d['t'][0]) / 1e9 <= I.KEEP_S and len(h.get('livox', 10)['t']) == 101
    h.add('livox', t=np.array([5]), host=np.array([5]), gyro=np.zeros((1, 3)), acc=np.zeros((1, 3)))
    assert h.get('livox')['t'].tolist() == [5] and h.live('livox') and not h.live('sbg')
    samples = [{'stream': 'sbg_imu', 't_ns': np.array([1, 2]), 'host_ns': np.array([3, 4]), 'gyro': np.zeros((2, 3)),
                'acc': np.ones((2, 3)), 'temp_c': np.array([30.0, 30.5])},
               {'stream': 'livox_imu', 't_ns': np.array([10]), 'host_ns': np.array([11]), 'gyro': np.zeros((1, 3)), 'acc': np.ones((1, 3))}]
    h.add_tap(samples)
    assert h.get('sbg')['temp'].shape == (2, 1) and math.isclose(h.get('livox')['acc'][-1, 0], I.G)  # Livox g -> m/s^2
    assert I.altitude_m(1013.25) == 0 and 100 < I.altitude_m(1000) < 120


def test_compare_traces_break_at_gaps():
    t = np.concatenate([np.arange(0, 1, 0.01), np.arange(2, 3, 0.01)])
    g = I.on_grid(np.arange(-0.5, 3.5, 0.005), t, np.ones_like(t))
    grid = np.arange(-0.5, 3.5, 0.005)
    assert np.isnan(g[(grid > 1.05) & (grid < 1.95)]).all() and np.isnan(g[grid < 0]).all() and np.isnan(g[grid > 3]).all()
    assert (g[(grid > 0.1) & (grid < 0.9)] == 1).all() and (g[(grid > 2.1) & (grid < 2.9)] == 1).all()


def test_zed_points_join_the_lidar_view_through_the_calibrations(qapp, xdg, monkeypatch):
    """A wall 2 m in front of a camera whose calibration puts it 0.3 m ahead of the Livox, the Livox 0.1 m above the
    Hesai: the wall lands at x = 2.3 m (Livox and Hesai x forward), z ~ 0.1 m, in the image's colours."""
    from lynx_recorder.calib import camlidar_flow as CF
    from lynx_recorder.live import screen as LS
    from lynx_recorder.main_window import MainWindow

    T = np.eye(4)
    T[:3, :3] = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]  # Livox x forward, y left, z up -> camera x right, y down, z forward
    T[:3, 3] = -T[:3, :3] @ [0.3, 0, 0]  # the camera 0.3 m ahead of the Livox
    ext = {'x': 0, 'y': 0, 'z': 0.1, 'roll': 0, 'pitch': 0, 'yaw': 0}
    intr = {'fx': 300.0, 'fy': 300.0, 'cx': 320.0, 'cy': 180.0, 'width': 640, 'height': 360}
    depth = np.full((360, 640), 2.0, np.float32)
    depth[:10] = 15.0  # beyond ZED_MAX_M: left out
    bgr = np.zeros((360, 640, 3), np.uint8)
    bgr[..., 2] = 200  # red in BGR
    xyz, rgb = LS.zed_points(T, ext, depth, bgr, intr)
    assert np.allclose(xyz[:, 0], 2.3, atol=1e-5)  # z: 0.1 m up, minus the median row's (v 184, cy 180) 4 px * 2 m / fy
    assert np.isclose(np.median(xyz[:, 2]), 0.1 - 4 * 2.0 / 300, atol=1e-5)
    assert (rgb == [200, 0, 0]).all() and len(xyz) == (350 // 2) * (640 // 2)

    s = Settings()
    s.cameras = [{'serial': 4321, 'resolution': 'HD720', 'fps': 30, 'enabled': True}]
    monkeypatch.setattr(LS, 'saved_T', lambda serial: T)
    monkeypatch.setattr(LS, 'zed_intrinsics', lambda serial: intr)
    seq = iter(range(2, 10**6, 2))
    monkeypatch.setattr(LS.shm, 'latest_depth', lambda serial: (bgr, depth, 0, next(seq)))
    flags = []
    monkeypatch.setattr(C.shm, 'want_depth', lambda serial, on, params=None: flags.append(on))
    w = MainWindow(s)
    lv = w.findChildren(LS.LiveScreen)[0]
    lv.tap.extrinsic = ext
    monkeypatch.setattr(lv, 'refresh_view', lambda: None)  # with rigd not running it would clear the view
    assert lv.zed3d.isEnabled() and not lv.zed3d.isChecked()
    lv.zed3d.setChecked(True)
    assert Settings().live_zed_cloud and lv.cams_ws.cells[4321].depth_on and flags[-1] is True
    hes = np.zeros((5, 3), np.float32)
    f = {'layers': [('hes', hes, None, None)], 'packed': None, 'uncalibrated': False, 'imu': None, 'imu_t': 0,
         'hz': {'hes': 10.0, 'liv': 10.0, 'imu': 200.0}, 't_ns': 0, 'no_correction': False}
    lv.on_frame(f)
    names = [n for n, *_ in lv.view.layers]
    assert names == ['hes', 'zed'] and len(lv.view.data) == 5 + len(xyz)
    lv.zed3d.setChecked(False)
    lv.on_frame(f)
    assert [n for n, *_ in lv.view.layers] == ['hes']
    w.close()
