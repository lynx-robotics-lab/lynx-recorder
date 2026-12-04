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
    assert ev[-1][0] == 'error' and 'Too few points in the band both lidars see' in ev[-1][1]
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


def test_viewports_stay_flat_whatever_the_shared_display_mode(qapp, xdg):
    from dataclasses import replace
    from lynx_recorder.pointstyle import PointStyle
    from lynx_recorder.viewport import PointViewport
    st = Settings()
    st.point_style = replace(PointStyle(), transformer='height').to_dict()  # the Live / Replay choice
    win, scr = build(qapp, xdg)
    z = lambda v: np.column_stack([np.zeros(2), np.zeros(2), [v, v + 3]]).astype(np.float32)
    for v in (scr.cur_view, scr.cand_view):
        v.show()
        v.set_layers([('hes', z(0), None, None), ('liv', z(1), None, None)])
        assert v.style.transformer == 'flat' and not v.gear.isVisible()
        c = v.data['c'][:, :3].tolist()
        assert c[0] == c[1] == list(v.colors['hes']) and c[2] == c[3] == list(v.colors['liv']) and c[0] != c[2]
        v.set_style(replace(v.style, transformer='intensity'))  # nothing can switch it away
        assert v.style.transformer == 'flat'
    assert Settings().point_style['transformer'] == 'height'  # and the shared mode is left alone
    other = PointViewport(settings=Settings())
    assert other.style.transformer == 'height'  # Live and Replay viewports still follow it
    other.deleteLater()
    win.close()


def fake_run(cand):
    pts = np.random.default_rng(0).random((200, 3)) * 5
    from scipy.spatial import cKDTree
    return {'hesai': pts, 'livox': pts, 'agree': 5, 'starts': 5, 'seconds': 3.0, 'from_init': 'yaw0', 'current_fitness': 0.1,
            **cand}, cKDTree(pts)


def test_accept_writes_calibration_and_history(qapp, xdg):
    win, scr = build(qapp, xdg)
    cand = dict(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0)
    cand['x'] = 0.123456789  # full precision survives a fine-tune of another value
    scr.st.run, scr.st.tree = fake_run(cand)
    scr.st.cand = dict(cand)
    scr.st.source, scr.st.name = S.REPLAY, 'demo'
    scr.refresh()
    assert scr.accept_b.isEnabled() and scr.big.text().endswith(' %')
    scr.spins['z'].setValue(0.13)  # fine-tune: the candidate follows (degrees to radians for angles), and is what gets saved
    scr.spins['yaw'].setValue(10.0)
    assert abs(scr.st.cand['z'] - 0.13) < 1e-9 and abs(scr.st.cand['yaw'] - np.radians(10)) < 1e-9 and scr.st.tuned
    before = scr.big.text()
    scr.spins['y'].setValue(0.3)
    assert scr.big.text() != before  # the overlay follows
    scr.spins['y'].setValue(0.0)
    assert scr.st.cand['x'] == 0.123456789
    scr.accept_b.click()
    saved = json.loads((xdg / 'lynx-recorder' / 'calibration.json').read_text())
    assert saved['z'] == 0.13 and abs(saved['yaw'] - np.radians(10)) < 1e-9 and saved['metrics']['source'] == 'replay demo'
    assert 'fine-tuned' in saved['note'] and saved['metrics']['starts_agree'] == 5
    assert saved['metrics']['from_init'] == 'fine-tune' and saved['x'] == 0.123456789
    hist = list((xdg / 'lynx-recorder' / 'calibrations').glob('*.json'))
    assert len(hist) == 1 and json.loads(hist[0].read_text()) == saved
    assert not list((xdg / 'lynx-recorder').rglob('*.tmp'))
    assert win.tap.extrinsic['z'] == 0.13 and scr.st.run is None and not scr.accept_b.isEnabled()
    assert scr.hist.count() == 1
    assert scr.st.msg[1] == 'ok'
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


def test_history_marks_the_active_entry_and_imports_say_so(qapp, xdg, tmp_path, monkeypatch):
    from lynx_recorder import calibration
    src = tmp_path / 'extrinsic.json'
    src.write_text(json.dumps(dict(x=0, y=0, z=0.1, roll=0, pitch=0, yaw=1.0, fitness_10cm=0.48)))
    monkeypatch.setattr(calibration, 'HESAI_LIVOX', src)
    imported = calibration.load_latest()
    assert imported['metrics']['source'] == 'imported'
    time.sleep(0.01)
    newer = calibration.save_new(dict(x=0, y=0, z=0.2, roll=0, pitch=0, yaw=1.1), {'source': 'live', 'fitness_10cm': 0.6})
    (xdg / 'lynx-recorder' / 'calibration.json').write_text(json.dumps(imported))  # the imported one is the active content again
    win, scr = build(qapp, xdg)
    rows = [scr.hist.itemAt(i).widget().layout().itemAt(2).widget().text() for i in range(scr.hist.count())]
    assert sorted(rows) == ['60.0 %', 'IMPORTED · hesai_livox   ACTIVE']
    win.close()


def test_save_failure_is_shown_and_active_file_is_written_first(qapp, xdg, monkeypatch):
    from lynx_recorder import calibration
    win, scr = build(qapp, xdg)
    cand = dict(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0)
    scr.st.run, scr.st.tree = fake_run(cand)
    scr.st.cand = dict(cand)
    scr.refresh()
    real = calibration._write
    def fail_history(path, obj):
        if path.parent.name == 'calibrations':
            raise OSError('disk full')
        real(path, obj)
    monkeypatch.setattr(calibration, '_write', fail_history)
    scr.accept_b.click()
    assert 'disk full' in scr.status.text() and scr.st.run is not None  # retryable
    assert json.loads((xdg / 'lynx-recorder' / 'calibration.json').read_text())['z'] == 0.0  # written before the history
    win.close()


def test_close_cancels_the_worker_and_rebuild_clears_reading(qapp, xdg, hesai_frame):
    win, scr = build(qapp, xdg)
    scr.st.reading = True
    win.build('White')
    assert win.findChildren(S.CalibScreen)[0].st.reading is False
    scr = win.findChildren(S.CalibScreen)[0]
    scr.start(hesai_frame, hesai_frame)
    job = scr.st.job
    win.close()
    assert job.finished and not job.p.is_alive()
