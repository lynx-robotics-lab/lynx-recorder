"""Depth controls (no hardware): settings per camera, presets, the Init/Runtime parameters lynx-zed gets, valid %, the
measure tool's geometry, PLY and snapshots, lynx-zed's re-open rules, and the Cameras cell's panel."""
import json
import math
import os
from types import SimpleNamespace as N

import cv2
import numpy as np
import pytest

from lynx_recorder.live import cameras as C
from lynx_recorder.settings import Settings
from lynx_recorder.zed import capture as cap
from lynx_recorder.zed import depth as D
from lynx_recorder.zed import shm

K = np.array([[100.0, 0, 50], [0, 100.0, 40], [0, 0, 1]])
INTR = {'fx': 200.0, 'fy': 200.0, 'cx': 100.0, 'cy': 80.0, 'width': 200, 'height': 160}  # K at half size


def test_settings_default_per_camera_and_survive_garbage(qapp, xdg):
    s = Settings()
    assert s.depth_settings(1) == D.DEFAULTS and D.DEFAULTS['mode'] == 'NEURAL_LIGHT' and not D.DEFAULTS['fill']
    s.set_depth_settings(1, {**D.DEFAULTS, 'mode': 'NEURAL', 'confidence': 70, 'fill': True})
    assert Settings().depth_settings(1)['mode'] == 'NEURAL' and Settings().depth_settings(1)['fill']
    assert Settings().depth_settings(2) == D.DEFAULTS  # per serial
    bad = D.normalize({'mode': 'BOGUS', 'confidence': 150, 'texture_confidence': 'x', 'fill': 'yes', 'min_m': 5, 'max_m': 2,
                       'stabilization': -3, 'cmap_min': 4, 'cmap_max': 1, 'extra': 1})
    assert bad['mode'] == 'NEURAL_LIGHT' and bad['confidence'] == 100 and bad['texture_confidence'] == 100
    assert bad['fill'] is False and bad['max_m'] == 0 and bad['stabilization'] == 0
    assert bad['cmap_max'] > bad['cmap_min'] and 'extra' not in bad
    s.q.setValue('zed/depth', '{not json')
    assert Settings().depth_settings(1) == D.DEFAULTS


def test_presets_map_to_parameters():
    s = D.preset('fast', D.DEFAULTS)
    assert (s['mode'], s['confidence'], s['fill']) == ('NEURAL_LIGHT', 95, False) and D.matches('fast', s)
    s = D.preset('balanced', s)
    assert (s['mode'], s['confidence'], s['fill']) == ('NEURAL', 95, False) and not D.matches('fast', s)
    s = D.preset('dense', {**D.DEFAULTS, 'cmap_min': 4.0})
    assert (s['mode'], s['confidence'], s['fill'], s['cmap_min']) == ('NEURAL_PLUS', 100, True, 4.0)  # UI settings kept
    assert D.matches('dense', s) and D.matches('fast', D.DEFAULTS)  # Fast is the defaults: lit on first open


def test_init_and_runtime_parameters_for_lynx_zed():
    s = {**D.DEFAULTS, 'mode': 'NEURAL_PLUS', 'min_m': 0.5, 'max_m': 12, 'stabilization': 0, 'confidence': 80,
         'texture_confidence': 90, 'fill': True, 'cmap_auto': False}
    assert D.init_params(s) == {'depth_mode': 'NEURAL_PLUS', 'depth_minimum_distance': 500.0, 'depth_maximum_distance': 12000.0,
                                'depth_stabilization': 0}
    assert D.runtime_params(s) == {'confidence_threshold': 80, 'texture_confidence_threshold': 90, 'enable_fill_mode': True}
    assert D.init_params(D.DEFAULTS)['depth_minimum_distance'] == -1 and D.init_params({})['depth_maximum_distance'] == -1
    assert set(D.capture_params(s)) == set(D.INIT_KEYS + D.RUNTIME_KEYS)  # UI-only settings stay in the UI
    obj = N()
    cap.sl = N(DEPTH_MODE=N(NEURAL_PLUS='enum'))
    try:
        cap.apply_params(obj, D.init_params(s))
    finally:
        cap.sl = None
    assert obj.depth_mode == 'enum' and obj.depth_minimum_distance == 500.0


def test_heartbeat_carries_the_settings(monkeypatch, tmp_path):
    monkeypatch.setattr(shm, 'depth_flag', lambda s: str(tmp_path / f'{s}.depth'))
    assert shm.depth_request(1) is None
    shm.want_depth(1, True, {'mode': 'NEURAL', 'confidence': 60})
    assert shm.depth_request(1) == {'mode': 'NEURAL', 'confidence': 60} and shm.depth_wanted(1)
    shm.want_depth(1, True)
    assert shm.depth_request(1) == {}
    (tmp_path / '1.depth').write_text('garbage')
    assert shm.depth_request(1) == {}  # wanted, with the defaults
    assert shm.depth_request(1, now=os.stat(tmp_path / '1.depth').st_mtime + shm.DEPTH_FRESH_S + 1) is None
    shm.want_depth(1, False)
    assert shm.depth_request(1) is None and not list(tmp_path.iterdir())


def test_valid_fraction_and_median():
    d = np.full((10, 10), 2.0, np.float32)
    d[0, :4] = (np.nan, np.inf, 0, -1)
    d[1, :2] = (1.0, 3.0)
    v, med = D.stats(d)
    assert v == pytest.approx(0.96) and med == 2.0
    assert D.stats(np.full((3, 3), np.nan, np.float32)) == (0.0, None)


def test_measure_two_pixels_give_the_3d_distance():
    depth = np.full((80, 100), 2.0, np.float32)  # a wall 2 m in front
    a = D.pick(depth, 50 / 100, 40 / 80, K)  # the principal point
    b = D.pick(depth, 80 / 100, 40 / 80, K)  # 30 px right: x = 30 * 2 / 100 = 0.6 m
    assert np.allclose(a, (0, 0, 2)) and np.allclose(b, (0.6, 0, 2)) and D.distance(a, b) == pytest.approx(0.6)
    depth[40, 80] = np.nan  # one hole under the click: the patch median still answers
    assert np.allclose(D.pick(depth, 0.8, 0.5, K), (0.6, 0, 2))
    depth[:, :] = np.nan
    assert D.pick(depth, 0.5, 0.5, K) is None
    p, q = (0.0, 0.0, 2.0), (0.3, 0.4, 2.0)
    assert C.measure_text([(0, 0, p)]) == '2.00 M  ·  X +0.00  Y +0.00  Z 2.00'
    assert C.measure_text([(0, 0, p), (1, 1, q)]) == 'DISTANCE 0.500 M'
    assert C.measure_text([(0, 0, None)]) == 'NO DEPTH HERE' and C.measure_text([]) is None


def test_ply_round_trip(tmp_path):
    rng = np.random.default_rng(0)
    xyz = rng.normal(size=(500, 3)).astype(np.float32)
    rgb = rng.integers(0, 256, (500, 3), dtype=np.uint8)
    D.write_ply(tmp_path / 'c.ply', xyz, rgb)
    head = (tmp_path / 'c.ply').read_bytes()[:200]
    assert head.startswith(b'ply\nformat binary_little_endian 1.0\n') and b'element vertex 500' in head
    x2, c2 = D.read_ply(tmp_path / 'c.ply')
    assert np.array_equal(x2, xyz) and np.array_equal(c2, rgb)


def test_snapshot_files(tmp_path):
    depth = np.full((160, 200), 1.5, np.float32)
    depth[0, 0] = np.nan
    depth[0, 1] = 70.0  # beyond a uint16 in mm: clipped
    bgr = np.zeros((160, 200, 3), np.uint8)
    bgr[80, 100] = (10, 20, 30)
    ply = C.write_snapshot(tmp_path, 7, 'ply', bgr, depth, INTR, {'mode': 'NEURAL'}, 123, now=0)
    xyz, rgb = D.read_ply(ply[0])
    assert len(xyz) == 200 * 160 - 1 and np.allclose(xyz[(80 * 200 + 100) - 1], (0, 0, 1.5)) and tuple(rgb[(80 * 200 + 100) - 1]) == (30, 20, 10)
    meta = json.load(open(ply[-1]))
    assert meta['width'] == 200 and meta['settings'] == {'mode': 'NEURAL'} and meta['image_ts_ns'] == 123
    out = C.write_snapshot(tmp_path, 7, 'depth', bgr, depth, INTR, {}, 1, now=3600)
    png = cv2.imread(out[0], cv2.IMREAD_UNCHANGED)
    assert png.dtype == np.uint16 and png[0, 0] == 0 and png[0, 1] == 65535 and png[5, 5] == 1500
    assert np.array_equal(np.load(out[1]), depth, equal_nan=True)
    assert all(os.path.basename(p).startswith('7_') for p in ply + out)


def test_cloud_shading_and_voxel_downsample():
    depth = np.full((80, 100), 2.0, np.float32)
    bgr = np.zeros((80, 100, 3), np.uint8)
    xyz, rgb = D.cloud(depth, bgr, K)
    assert np.array_equal(C.shade(xyz[:, 2], rgb, False, (0, 1)), rgb)
    near = C.shade(xyz[:, 2], rgb, True, (2.0, 5.0))
    assert np.array_equal(near[0], C.TURBO[0])  # 2 m at the near end of the scale
    vx, vc = C.voxel(xyz, rgb, 0.05)  # a 2 x 1.6 m patch at 2 cm spacing -> one point per 5 cm cell
    assert len(vc) == len(vx) and 39 * 31 <= len(vx) <= 41 * 33
    assert len(np.unique(np.floor(vx / 0.05), axis=0)) == len(vx)


def fake_capture(monkeypatch, tmp_path, record=False):
    monkeypatch.setattr(shm, 'status_path', lambda s: str(tmp_path / f'{s}.json'))
    monkeypatch.setattr(shm, 'depth_flag', lambda s: str(tmp_path / f'{s}.depth'))
    c = cap.Capture(N(serial=5, resolution='HD720', fps=30, record=record, exposure_cap_ms=8.0, preview_width=960))
    opened = []
    c.switch_depth = lambda dinit: (opened.append(dinit), setattr(c, 'dinit', dinit), setattr(c, 'depth_on', dinit is not None))
    return c, opened


def test_lynx_zed_reopens_only_for_init_settings(monkeypatch, tmp_path):
    c, opened = fake_capture(monkeypatch, tmp_path)
    monkeypatch.setattr(cap, 'model_ready', lambda mode: True)
    assert not c.update_depth(None) and opened == []  # not asked, not on
    s = {**D.DEFAULTS, 'mode': 'NEURAL'}
    assert c.update_depth(s) and opened == [D.init_params(s)]
    assert not c.update_depth({**s, 'confidence': 40, 'fill': True})  # live settings: no re-open
    assert c.rt_depth == {'confidence_threshold': 40, 'texture_confidence_threshold': 100, 'enable_fill_mode': True}
    assert c.update_depth({**s, 'max_m': 8}) and opened[-1]['depth_maximum_distance'] == 8000
    c.err_init = D.init_params({**s, 'mode': 'NEURAL_PLUS'})  # that one failed to open: not retried
    assert not c.update_depth({**s, 'mode': 'NEURAL_PLUS'})
    assert c.update_depth(None) and opened[-1] is None and c.err_init is None  # off clears the failure
    assert c.depth_state() == 'off'


def test_lynx_zed_never_reopens_while_recording(monkeypatch, tmp_path):
    c, opened = fake_capture(monkeypatch, tmp_path, record=True)
    monkeypatch.setattr(cap, 'model_ready', lambda mode: True)
    shm.want_depth(5, True, {})
    assert not c.update_depth({**D.DEFAULTS, 'mode': 'NEURAL'}) and opened == []
    assert c.depth_state() == 'paused'


def test_lynx_zed_prepares_a_model_first(monkeypatch, tmp_path):
    """A NEURAL model not yet optimised for this GPU: optimised in a side thread ('preparing') while the camera keeps
    running without depth; the switch happens once it is ready, and a failure is not retried."""
    import threading
    c, opened = fake_capture(monkeypatch, tmp_path)
    ready, go = {'v': False}, threading.Event()
    monkeypatch.setattr(cap, 'model_ready', lambda mode: ready['v'])

    def optimise(model, gpu):
        go.wait(5)
        return 'SUCCESS'
    monkeypatch.setattr(cap, 'sl', N(AI_MODELS=N(NEURAL_PLUS_DEPTH='m'), ERROR_CODE=N(SUCCESS='SUCCESS'), optimize_ai_model=optimise))
    s = {**D.DEFAULTS, 'mode': 'NEURAL_PLUS'}
    shm.want_depth(5, True, s)
    assert not c.update_depth(s) and opened == [] and c.depth_state() == 'preparing'
    assert json.load(open(tmp_path / '5.json'))['depth'] == 'preparing'
    assert not c.update_depth(s) and opened == []  # still preparing: no second thread, no switch
    ready['v'] = True
    go.set()
    c.prep.join(5)
    assert c.update_depth(s) and opened == [D.init_params(s)] and c.depth_state() == 'on'
    # asked for another model while depth is on: 'preparing' wins over 'on', and depth off is still followed
    other = {**s, 'mode': 'NEURAL'}
    ready['v'], go = False, threading.Event()
    monkeypatch.setattr(cap.sl, 'AI_MODELS', N(NEURAL_DEPTH='m', NEURAL_PLUS_DEPTH='m'))
    assert not c.update_depth(other) and c.depth_state() == 'preparing' and c.depth_on
    assert c.update_depth(None) and opened[-1] is None and c.depth_state() == 'preparing'
    go.set()
    c.prep.join(5)
    shm.want_depth(5, False)
    assert c.depth_state() == 'off'
    shm.want_depth(5, True, s)
    ready['v'], go = False, threading.Event()
    go.set()
    monkeypatch.setattr(cap.sl, 'optimize_ai_model', lambda m, g: 'NO_GPU')
    assert not c.update_depth(s)
    c.prep.join(5)
    assert c.depth_state() == 'error' and 'NO_GPU' in c.depth_err and not c.update_depth(s)


def test_cell_status_texts():
    st = {'state': 'running', 'depth': 'starting', 'depth_target': 'NEURAL_PLUS', 'depth_switch_ns': 1_000_000_000}
    assert C.depth_note(st, now_ns=3_400_000_000) == 'OPENING CAMERA WITH NEURAL PLUS DEPTH…  2 S'
    assert C.depth_note({**st, 'depth': 'preparing'}).startswith('PREPARING NEURAL PLUS MODEL…')
    assert C.depth_note({**st, 'depth': 'paused'}) == 'DEPTH PAUSED WHILE RECORDING' and C.depth_note(None) == 'CAMERA NOT RUNNING'
    ok = {'depth_fps': 15.0, 'depth_hz_target': 15, 'fps': 29.9, 'fps_target': 30}
    assert C.heavy_text(ok) is None
    assert C.heavy_text({**ok, 'depth_fps': 6.0}).startswith('DEPTH TOO HEAVY') and C.heavy_text({**ok, 'fps': 24.0})
    line = C.depth_stats_text({**ok, 'depth_latency_ms': 34.2, 'depth_mode': 'NEURAL_LIGHT'}, (0.634, 2.41), 812)
    assert line == 'VALID 63 %  ·  MEDIAN 2.41 M  ·  15.0 FPS  ·  34 MS LATENCY  ·  GPU 812 MB  ·  NEURAL LIGHT'


def test_cell_panel_sends_settings_and_measures(qapp, xdg, tmp_path, monkeypatch):
    monkeypatch.setattr(shm, 'depth_flag', lambda s: str(tmp_path / f'{s}.depth'))
    monkeypatch.setattr(shm, 'depth_path', lambda s: str(tmp_path / f'{s}-depth'))
    s = Settings()
    monkeypatch.setattr(shm, 'view_flag', lambda s: str(tmp_path / f'{s}.view'))
    monkeypatch.setattr(shm, 'measure_path', lambda s: str(tmp_path / f'{s}-measure'))
    s.set_view_mode(1234, 'depth')
    cell = C.CameraCell({'serial': 1234, 'resolution': 'HD720', 'fps': 30, 'enabled': True}, s)
    assert not cell.panel.isVisible() and cell.ds == D.DEFAULTS
    cell.heartbeat()
    assert shm.depth_request(1234) == D.capture_params(D.DEFAULTS)
    cell.panel.presets.group.button(2).click()  # DENSE
    assert shm.depth_request(1234)['fill'] and Settings().depth_settings(1234)['mode'] == 'NEURAL_PLUS'
    assert cell.panel.presets.group.button(2).isChecked() and cell.panel.fill.isChecked()
    cell.panel.conf.setValue(40)
    assert shm.depth_request(1234)['confidence'] == 40 and not cell.panel.presets.group.button(2).isChecked()
    cell.reset_depth()
    assert Settings().depth_settings(1234) == D.DEFAULTS and cell.panel.conf.value() == 95
    # a depth frame arrives; measure two points 0.6 m apart on a wall 2 m away (K at the frame's size: INTR is 2x)
    w = shm.ShmWriter(shm.depth_path(1234), 100 * 80 * 7)
    w.publish(np.zeros((80, 100, 3), np.uint8), 1, depth=np.full((80, 100), 2.0, np.float32))
    cell.set_status({'state': 'running', 'depth': 'on', 'intrinsics': {**INTR, 'cx': 100.0, 'cy': 80.0}})
    cell.poll()
    assert cell.live == (1.0, 2.0)
    cell.panel.measure.click()
    cell.measure_click(0.5, 0.5)
    assert cell.depth.mark_text.startswith('2.00 M')
    cell.measure_click(0.8, 0.5)
    assert cell.image.mark_text == 'DISTANCE 0.600 M' and len(cell.depth.marks) == 2
    cell.measure_click(0.1, 0.1)  # a third click starts over
    assert len(cell.marks) == 1
    cell.panel.measure.click()
    assert cell.marks == [] and cell.depth.mark_text is None
    # CONFIDENCE: the SDK's image of the grab replaces the coloured depth; asking for it is a heartbeat
    cell.set_measure_kind('confidence')
    assert shm.view_request(1234) == ('left', 'confidence')
    mw = shm.ShmWriter(shm.measure_path(1234), 100 * 80 * 3)
    mw.publish(np.full((80, 100, 3), 200, np.uint8), 2)
    w.publish(np.zeros((80, 100, 3), np.uint8), 2, depth=np.full((80, 100), 2.0, np.float32))
    cell.poll()
    assert cell.depth.alt is not None and cell.depth.alt_caption.startswith('CONFIDENCE')
    cell.set_depth(False)  # no depth: nothing extra asked for, the pane empties
    assert shm.view_request(1234) == ('left', 'depth') and not shm.depth_wanted(1234) and cell.depth.alt is None
    w.close()
    mw.close()
