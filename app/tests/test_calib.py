"""Calibrate engine (recovers a known transform) and screen (builds, accepts, collects live frames, reads a segment)."""
import json
import time
from pathlib import Path

import numpy as np
import pytest
import rigpy
from PySide6.QtWidgets import QApplication

from lynx_recorder.calib import engine, screen as S
from lynx_recorder.main_window import MainWindow
from lynx_recorder.replay.player import Index
from lynx_recorder.settings import Settings


def wait_until(cond, timeout=60.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        QApplication.processEvents()
        time.sleep(0.01)


SOAK30 = Path('~/LidarRecordings/2026-11-25_10-49-44_soak30').expanduser()


def room(n=60_000, seed=0):
    """An asymmetric room (4 walls, a box and a low table, with tops) around the origin. The fixture's synthetic Hesai
    frame is a rotationally symmetric ring-and-wall scene, in which yaw cannot be observed at all."""
    r = np.random.default_rng(seed)
    # (axis-aligned rectangle) = (x0, x1, y0, y1, z0, z1), one of its extents zero
    rects = [(6, 6, -3, 5, -1, 2), (-4, -4, -3, 5, -1, 2), (-4, 6, 5, 5, -1, 2), (-4, 6, -3, -3, -1, 2),
             (1.5, 2.3, 1.0, 1.4, 0.2, 0.2), (1.5, 1.5, 1.0, 1.4, -1, 0.2), (1.5, 2.3, 1.0, 1.0, -1, 0.2),
             (2.0, 2.6, -2.0, -1.1, 0.6, 0.6), (2.0, 2.0, -2.0, -1.1, -1, 0.6), (2.0, 2.6, -1.1, -1.1, -1, 0.6)]
    pick = [rects[i] for i in r.integers(0, len(rects), n)]
    lo, hi = np.array([[a[0], a[2], a[4]] for a in pick]), np.array([[a[1], a[3], a[5]] for a in pick])
    return lo + (hi - lo) * r.random((n, 3))


@pytest.fixture(params=['room', 'soak30'])
def scene(request):
    if request.param == 'room':
        return room()
    if not SOAK30.exists():
        pytest.skip('soak30 not on this machine')
    return rigpy.Session(str(SOAK30)).read_frame('hesai', 100)['xyz'].astype(np.float64)


def test_engine_recovers_known_transform(scene):
    """The scene is the Hesai side; the Livox side is another noisy subset of it, seen from a frame rotated 30 deg in
    yaw and 10 cm in z."""
    rng = np.random.default_rng(1)
    truth = dict(x=0.0, y=0.0, z=0.1, roll=0.0, pitch=0.0, yaw=np.radians(30))
    inv = np.linalg.inv(engine.to_T(truth))
    sub = scene[rng.random(len(scene)) < 0.6]
    liv = engine.apply(inv, sub) + rng.normal(0, 0.01, sub.shape)
    hes = scene + rng.normal(0, 0.01, scene.shape)
    seen = []
    r = engine.register(hes, liv, None, lambda f, m: seen.append(f))
    assert abs(np.degrees(r['yaw']) - 30) < 0.5 and abs(r['z'] - 0.1) < 0.02
    assert abs(r['x']) < 0.02 and abs(r['y']) < 0.02
    assert r['fitness'] > 0.5 and r['agree'] >= 1 and r['starts'] >= 1 and seen == sorted(seen) and seen[-1] < 1


@pytest.fixture
def hesai_frame():
    return room()


def test_job_runs_in_another_process_and_reports_errors(hesai_frame):
    j = engine.Job(np.zeros((10, 3)), np.zeros((10, 3)))
    ev = []
    wait_until(lambda: ev.extend(j.poll()) or j.finished, 60)
    assert ev[-1][0] == 'error' and 'too few points' in ev[-1][1]
    noisy = hesai_frame + np.random.default_rng(2).normal(0, 0.01, hesai_frame.shape)
    j = engine.Job(noisy, noisy)  # identical clouds: the identity is a perfect answer
    ev = []
    wait_until(lambda: ev.extend(j.poll()) or j.finished, 120)
    assert ev[-1][0] == 'done' and ev[-1][1]['fitness'] > 0.9 and any(e[0] == 'progress' for e in ev)
    j = engine.Job(noisy, noisy)
    j.cancel()
    assert j.finished and not j.p.is_alive()


def build(qapp, xdg):
    win = MainWindow(Settings())
    win.go(2)
    return win, win.findChildren(S.CalibScreen)[0]


def test_screen_builds_in_both_modes_and_keeps_state(qapp, xdg):
    win, scr = build(qapp, xdg)
    assert scr.run_btn.text().strip() == 'Run calibration' and not scr.accept_b.isEnabled()
    assert scr.status.text() == '' and scr.hist.count() == 1  # "no calibration yet"
    for mode in ('Black', 'White'):
        win.build(mode)
        assert win.grab().width() > 0
    assert win.findChildren(S.CalibScreen)[0].st is scr.st
    win.close()


def fake_run(cand):
    pts = np.random.default_rng(0).random((200, 3)) * 5
    from scipy.spatial import cKDTree
    return {'hesai': pts, 'livox': pts, 'agree': 5, 'starts': 5, 'seconds': 3.0, 'from_init': 'yaw0', 'current_fitness': 0.1,
            **cand}, cKDTree(pts)


def test_accept_writes_calibration_and_history(qapp, xdg):
    win, scr = build(qapp, xdg)
    cand = dict(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0)
    scr.st.run, scr.st.tree = fake_run(cand)
    scr.st.cand = dict(cand)
    scr.st.source, scr.st.name = S.REPLAY, 'demo'
    scr.refresh()
    assert scr.accept_b.isEnabled() and scr.big.text() == '100.0 %'
    scr.spins['z'].setValue(0.13)  # fine-tune: the candidate follows (degrees to radians for angles), and is what gets saved
    scr.spins['yaw'].setValue(10.0)
    assert abs(scr.st.cand['z'] - 0.13) < 1e-9 and abs(scr.st.cand['yaw'] - np.radians(10)) < 1e-9 and scr.st.tuned
    assert scr.big.text() != '100.0 %'  # the overlay moved
    scr.accept_b.click()
    saved = json.loads((xdg / 'lynx-recorder' / 'calibration.json').read_text())
    assert saved['z'] == 0.13 and abs(saved['yaw'] - np.radians(10)) < 1e-9 and saved['metrics']['source'] == 'replay demo'
    assert 'fine-tuned' in saved['note'] and saved['metrics']['starts_agree'] == 5
    hist = list((xdg / 'lynx-recorder' / 'calibrations').glob('*.json'))
    assert len(hist) == 1 and json.loads(hist[0].read_text()) == saved
    assert not list((xdg / 'lynx-recorder').rglob('*.tmp'))
    assert win.tap.extrinsic['z'] == 0.13 and scr.st.run is None and not scr.accept_b.isEnabled()
    assert scr.hist.count() == 1
    scr.st.run, scr.st.tree = fake_run(cand)
    scr.st.cand = dict(cand)
    scr.refresh()
    scr.reject_b.click()
    assert scr.st.run is None and json.loads((xdg / 'lynx-recorder' / 'calibration.json').read_text()) == saved
    win.close()


def test_live_frames_are_collected_with_the_extrinsic_undone(qapp, xdg, hesai_frame, monkeypatch):
    win, scr = build(qapp, xdg)
    started = []
    monkeypatch.setattr(scr, 'start', lambda h, l: started.append((h, l)))
    win.tap.extrinsic = dict(x=0.0, y=0.0, z=0.1, roll=0.0, pitch=0.0, yaw=np.radians(30))
    scr.set_source(S.LIVE)
    scr.run_btn.click()
    assert scr.st.collect is not None
    raw = hesai_frame[:500]
    fused = engine.apply(engine.to_T(win.tap.extrinsic), raw)
    for i in range(S.N_LIVOX):
        hes = hesai_frame[i:i + 500]
        scr.on_frame({'layers': [('hes', hes, None, None), ('liv', fused + i, None, None)]})
        scr.on_frame({'layers': [('hes', hes, None, None), ('liv', fused + i, None, None)]})  # same objects again: not counted twice
    assert scr.st.collect is None and len(started) == 1
    hes, liv = started[0]
    assert len(hes) == S.N_HESAI * 500 and len(liv) == S.N_LIVOX * 500
    assert np.allclose(liv[:500], raw, atol=1e-6)  # the fused points were mapped back to the raw Livox frame
    win.tap.source = 1  # Hesai only: refuses, with a reason
    scr.run_btn.click()
    assert scr.st.collect is None and 'FUSED' in scr.status.text()
    win.close()


def test_segment_read_and_run_on_a_session(qapp, xdg, mini_session):
    ix = Index(mini_session)
    hes, liv = S.read_segment(ix, ix.t0)
    assert hes.shape[1] == liv.shape[1] == 3 and len(hes) > 1000 and len(liv) > 1000
    with pytest.raises(ValueError, match='frames in this segment'):
        S.read_segment(ix, ix.t1 + 10**10)
    win, scr = build(qapp, xdg)
    win.replay_player.open(str(mini_session))
    wait_until(lambda: scr.ix is not None)
    assert scr.st.seg == scr.ix.t0 and scr.timeline.span == (scr.ix.t0, scr.ix.t0 + S.SEG_NS)
    scr.pick(scr.ix.t1 + 10**12)  # clipped into the recording
    assert scr.ix.t0 <= scr.st.seg <= scr.ix.t1
    scr.pick(scr.ix.t0)
    scr.run_btn.click()
    assert scr.run_btn.text().strip() == 'Cancel'
    scr.run_btn.click()  # cancel
    assert not scr.busy() and scr.status.text() == 'Cancelled'
    win.close()
