"""Replay screen: library, player (open, step, seek, play), timeline dropouts, calibration store and fallback."""
import json
import shutil
import threading
import time

import numpy as np
import pytest
import rigpy
from PySide6.QtCore import QPoint, Qt
from PySide6.QtGui import QColor
from PySide6.QtTest import QTest

from lynx_recorder import calibration, main_window as main_window_mod, theme
from lynx_recorder.main_window import MainWindow
from lynx_recorder.replay import library, player as P
from lynx_recorder.settings import Settings

EXTR = {'x': 0.1, 'y': -0.2, 'z': 0.3, 'roll': 0.01, 'pitch': -0.02, 'yaw': 1.37}


def wait_until(qapp, cond, timeout=10.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        qapp.processEvents()
        time.sleep(0.002)


@pytest.fixture
def win(qapp, xdg, mini_session):
    s = Settings()
    s.recordings_root = str(mini_session.parent)
    w = MainWindow(s)
    w.go(1)
    yield w
    w.replay_player.play(False)
    w.replay_player.pool.waitForDone()
    w.close()


def screen(w):
    return w.stack.widget(1)


def open_session(qapp, w, path):
    pl = w.replay_player
    pl.open(path)
    wait_until(qapp, lambda: pl.ix is not None and pl.ix.path == path and pl.shown is not None)
    return pl


def shown_h(pl):
    return pl.last['h']


def step(qapp, pl, d, mode):
    pl.step(d, mode)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    return pl.shown


# ---------------------------------------------------------------- library
def test_library_lists_fixture(qapp, win, mini_session):
    r = library.describe(mini_session)
    assert (r['name'], r['badge'], r['streams']) == ('mini', ('IMPORTED', 'fg3'), ['HESAI', 'LIVOX', 'IMU'])
    assert r['duration'] == '00:02' and r['size'] == '4 MB'
    lib = screen(win).library
    wait_until(qapp, lambda: lib.list.count() > 0)
    assert [x['path'] for x in lib.rows] == [str(mini_session)]
    lib.search.setText('nothing-like-it')
    assert lib.list.item(0).isHidden()
    lib.search.setText('MIN')
    assert not lib.list.item(0).isHidden()


def test_sync_badge():
    def meta(*states, ended='2026-11-25T10:00:00Z'):
        return {'ended_utc': ended, 'sensors': [{'settings': {'final_status': {'sync': {'state': s}}}} for s in states]}
    assert library.sync_badge(meta('ptp_locked', 'ptp_synced')) == ('PTP', 'ok')
    assert library.sync_badge(meta('unsynced', 'ptp_synced'))[0] == 'PARTIAL SYNC'  # live1
    assert library.sync_badge(meta('unsynced'))[0] == 'NO SYNC'
    assert library.sync_badge(meta())[0] == 'NO SYNC'
    assert library.sync_badge(meta('ptp_synced', ended=None))[0] == 'UNFINISHED'
    assert library.sync_badge({'stop_reason': 'import'})[0] == 'IMPORTED'
    # an SBG that never sent a packet (not plugged in) does not make a synced lidar recording PARTIAL (6Th_floor_s1)
    synced = meta('ptp_locked', 'ptp_synced')
    synced['sensors'][0]['settings']['final_status']['packets'] = 2_600_000
    sbg = {'settings': {'final_status': {'sync': {'state': 'unsynced'}, 'packets': 0}}}
    assert library.sync_badge({**synced, 'sensors': synced['sensors'] + [sbg]}) == ('PTP', 'ok')
    sbg['settings']['final_status']['packets'] = 5  # one that did record and ended unsynced still counts
    assert library.sync_badge({**synced, 'sensors': synced['sensors'] + [sbg]})[0] == 'PARTIAL SYNC'


def test_library_opens_in_worker(qapp, win, mini_session, monkeypatch):
    seen = []
    real = P.Index
    monkeypatch.setattr(P, 'Index', lambda path: (seen.append(threading.current_thread()), time.sleep(0.2), real(path))[2])
    lib, pl = screen(win).library, win.replay_player
    wait_until(qapp, lambda: lib.list.count() > 0)
    lib.list.itemClicked.emit(lib.list.item(0))
    assert pl.busy and not lib.list.isEnabled() and lib.busy_lbl.text() == 'OPENING…'  # returned before the open finished
    wait_until(qapp, lambda: pl.ix is not None)
    assert seen and seen[0] is not threading.main_thread()
    assert not pl.busy and lib.list.isEnabled() and lib.busy_lbl.text() == ''
    wait_until(qapp, lambda: pl.shown is not None)
    assert lib.marked() == 0


# ---------------------------------------------------------------- player
def test_open_and_step(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    s = rigpy.Session(mini_session)
    assert pl.ix.n == s.frame_count('hesai') == 31 and shown_h(pl) == 0
    assert step(qapp, pl, +1, P.FUSED)[0] == 1
    assert step(qapp, pl, +1, P.HESAI)[0] == 2
    assert step(qapp, pl, -1, P.FUSED)[0] == 1
    h, l0, l1 = pl.shown
    assert l1 - l0 == 1  # one Livox frame per fused frame on this fixture
    assert step(qapp, pl, +1, P.LIVOX) == (2, l1, l1 + 1)
    assert step(qapp, pl, -1, P.LIVOX) == (1, l0, l0 + 1)
    pl.last_frame()
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert shown_h(pl) == 30
    assert step(qapp, pl, +1, P.FUSED)[0] == 30  # clamped
    pl.first()
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert shown_h(pl) == 0
    f = pl.last
    assert {name for name, *_ in f['layers']} == {'hes', 'liv'} and len(f['packed']) == sum(len(x) for _, x, _, _ in f['layers'])
    assert f['imu'] is not None and len(f['imu']['t_ns']) > 0
    sc = screen(win)
    assert sc.view.readout[0] == '1' and sc.view.readout[1].startswith('FRAME / 31')
    assert sc.view.readout[1].endswith('UTC · UNSYNCED')  # imported Hesai records carry sync 0: no PTP claim


def test_livox_step_crosses_gap(qapp, win, mini_session_gap):
    pl = open_session(qapp, win, mini_session_gap)
    h = 0
    while pl.shown[2] > pl.shown[1] or h == 0:  # fused-step to the first frame without Livox (the gap)
        h = step(qapp, pl, +1, P.FUSED)[0]
    assert h <= 7
    nxt = step(qapp, pl, +1, P.LIVOX)
    assert nxt[0] >= 24 and nxt[2] - nxt[1] == 1  # one Livox step jumps over the 2 s gap


def test_seek(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    ix = pl.ix
    pl.seek_host(int(ix.master_host[17]) + 1)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert shown_h(pl) == 17
    tl = screen(win).timeline
    tl.resize(1000, tl.height())
    QTest.mouseClick(tl, Qt.LeftButton, pos=QPoint(tl.width() - 20, 30))  # far right = end
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert shown_h(pl) == 30


def test_play_8x_advances(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    seen = []
    pl.frameShown.connect(lambda f: seen.append(f['h']))
    screen(win).transport.speed.group.button(6).click()
    assert P.SPEEDS[pl.speed_i] == 8.0
    t0 = time.monotonic()
    screen(win).transport.play.click()
    assert pl.playing
    wait_until(qapp, lambda: not pl.playing)
    dt = time.monotonic() - t0
    span = (pl.ix.tm[-1] - pl.ix.tm[0]) / 1e9
    assert shown_h(pl) == 30 and seen == sorted(seen) and len(seen) > 5
    assert span / 8 * 0.8 < dt < span / 8 + 2  # paced by sensor time, not as fast as decode


# ---------------------------------------------------------------- timeline
def test_timeline_shows_gap(qapp, win, mini_session_gap):
    pl = open_session(qapp, win, mini_session_gap)
    (a, b), = pl.ix.dropouts['livox_points']
    assert abs((b - a) / 1e9 - 2.0) < 0.05
    assert pl.ix.dropouts['hesai'] == []
    tl = screen(win).timeline
    tl.resize(1200, tl.height())
    img = tl.grab().toImage()
    x = int(tl.x((a + b) / 2))
    assert img.pixelColor(x, 32) == QColor(theme.T['warn'])  # the LIVOX lane at the gap
    assert img.pixelColor(x, 16) != QColor(theme.T['warn'])  # Hesai has no gap
    # the IMU strip leaves the gap empty (no trace bridging it) and says so while the playhead is inside it
    t_gap = pl.ix.t0 + 1_500_000_000
    pl.seek_host(t_gap)
    wait_until(qapp, lambda: pl.shown == pl.wanted and pl.last['t_host'] <= t_gap)
    strip = screen(win).imu
    strip.repaint()
    img = strip.grab().toImage()
    c = pl.last['imu_t']
    start = int(pl.ix.ti[0])  # the IMU's first frame starts with the session

    def col(t):  # x of Livox sensor time t
        return int(70 + (t - (c - P.IMU_HALF_NS)) / (2 * P.IMU_HALF_NS) * (strip.width() - 86))

    def near(x, y, colors, tol=20):  # 20: an axis colour, not the fg4 text
        px = img.pixelColor(x, y)
        return any(max(abs(px.red() - k.red()), abs(px.green() - k.green()), abs(px.blue() - k.blue())) < tol
                   for k in map(QColor, colors))

    def trace_at(x):
        return any(near(x, y, theme.T['axes']) for y in range(strip.height()))
    assert trace_at(col(start + 200_000_000))  # control: data before the gap is drawn
    inside = [x for x in range(col(start + 600_000_000), col(start + 2_400_000_000)) if abs(x - col(c)) > 3]
    assert not any(trace_at(x) for x in inside)
    mid = strip.height() // 2
    assert any(near(x, y, [theme.T['fg4']], 8) for x in range(col(c) + 12, col(c) + 120) for y in range(mid - 6, mid + 6))


def test_timeline_dropout_and_ptp_from_events(tmp_path, mini_session):
    d = tmp_path / mini_session.name
    shutil.copytree(mini_session, d)
    t = rigpy.Session(d).frame_host_times('hesai').astype(np.int64)
    ev = [{'event': 'ptp_status', 'host_rx_ns': int(t[0]), 'sensor': 'hesai', 'state': None, 'offset_ns': None},
          {'event': 'ptp_status', 'host_rx_ns': int(t[10]), 'sensor': 'hesai', 'state': 'Tracking', 'offset_ns': 12},
          {'event': 'dropout_start', 'host_rx_ns': int(t[12]), 'sensor': 'hesai'},
          {'event': 'dropout_end', 'host_rx_ns': int(t[16]), 'sensor': 'hesai', 'gap_ms': 400},
          {'event': 'dropout_start', 'host_rx_ns': int(t[25]), 'sensor': 'livox'}]  # still open at the end
    (d / 'events.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in ev))
    ix = P.Index(d)
    assert ix.dropouts['hesai'] == [(int(t[12]), int(t[16]))]
    assert ix.dropouts['livox_points'] == ix.dropouts['livox_imu'] == [(int(t[25]), ix.t1)]
    assert [(a, ok) for a, _, ok in ix.ptp] == [(int(t[0]), False), (int(t[10]), True)] and ix.ptp[-1][1] == ix.t1


def test_ptp_claim_follows_ptp_status():
    spans = [(0, 10, False), (10, 20, True)]
    assert not P.ptp_ok(spans, 5) and P.ptp_ok(spans, 15)
    assert P.ptp_ok([], 5) and P.ptp_ok(spans, 25)  # no event covers it: the record codes stand


def test_zero_frame_guards(qapp, win):
    pl = win.replay_player

    class Empty:
        n = 0
    pl.ix = Empty()
    pl.first(), pl.last_frame(), pl.step(+1), pl.seek_host(5), pl.play(True)  # none may raise
    assert not pl.playing
    pl.ix = None


# ---------------------------------------------------------------- calibration
def test_fusion_without_calibration(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    assert rigpy.Session(mini_session).calibration is None
    f = pl.last
    assert f['uncalibrated'] and screen(win).view.tag[1] == 'UNCALIBRATED'
    raw = np.concatenate([rigpy.Session(mini_session).read_frame('livox_points', j)['xyz'] for j in range(*f['key'][1:])])
    liv = dict((n, x) for n, x, _, _ in f['layers'])['liv']
    np.testing.assert_array_equal(liv, raw)  # identity
    screen(win).transport.cal.group.button(P.LATEST).click()  # no calibration.json, nothing to import
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert pl.last['uncalibrated']
    calibration.save_new(EXTR, {'fitness_10cm': 0.5})
    pl.set_calibration(P.LATEST)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    f = pl.last
    assert not f['uncalibrated'] and screen(win).view.tag is None
    liv = dict((n, x) for n, x, _, _ in f['layers'])['liv']
    np.testing.assert_allclose(liv, rigpy.fuse_transform(raw, EXTR), atol=1e-5)


def test_calibration_store(xdg, tmp_path, monkeypatch):
    assert calibration.load_latest() is None and calibration.history() == []
    src = tmp_path / 'extrinsic.json'
    src.write_text(json.dumps({**EXTR, 'fitness_10cm': 0.48, 'rmse': 0.05}))
    monkeypatch.setattr(calibration, 'HESAI_LIVOX', src)
    first = calibration.load_latest()  # first run: imported
    assert {k: first[k] for k in calibration.KEYS} == EXTR and first['note'] == 'imported from hesai_livox'
    m = first['metrics']
    assert (m['source'], m['fitness_ref'], m['rmse_ref']) == ('imported', 0.48, 0.05) and m['file_mtime'].endswith('Z')
    time.sleep(0.002)
    new = calibration.save_new({**EXTR, 'yaw': 1.4}, {'rmse': 0.04})
    cfg = xdg / 'lynx-recorder'
    assert json.loads((cfg / 'calibration.json').read_text()) == new == calibration.load_latest()
    assert [h['yaw'] for h in calibration.history()] == [1.4, 1.37]
    assert not list(cfg.rglob('*.tmp'))
    (cfg / 'calibration.json').write_text('{"x": 1}')  # damaged: treated as uncalibrated, never a crash
    assert calibration.load_latest() is None
    assert calibration.valid({**EXTR, 'yaw': None}) is None and calibration.valid(None) is None


# ---------------------------------------------------------------- theme rebuild
def test_rebuild_keeps_session(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    step(qapp, pl, +1, P.FUSED)
    step(qapp, pl, +1, P.FUSED)
    win.set_theme('White')
    sc = screen(win)
    wait_until(qapp, lambda: pl.shown == pl.wanted and sc.view.readout[0] == '3')
    assert sc.timeline.ix is pl.ix and len(sc.view.data) > 0
    sc.view.set_color('liv', '#00839e')  # legend colour change rebuilds the window from inside the view's signal
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    sc = screen(win)
    assert step(qapp, pl, +1, P.FUSED)[0] == 3
    wait_until(qapp, lambda: sc.view.readout[0] == '4')
    i = len(pl.last['layers'][0][1])
    assert tuple(sc.view.data['c'][i, :3]) == (0x00, 0x83, 0x9e)  # Livox points packed in the new colour


# ---------------------------------------------------------------- review round 1
def test_failed_open_clears_session_and_names_folder(qapp, win, mini_session, tmp_path, monkeypatch):
    root = tmp_path / 'root'
    good, bad = root / '2026-11-25_12-00-00_good', root / '2026-11-25_12-00-01_bad'
    shutil.copytree(mini_session, good)
    shutil.copytree(mini_session, bad)
    (bad / 'livox_points.rpk').unlink()
    monkeypatch.setattr(main_window_mod.QFileDialog, 'getExistingDirectory', lambda *a: str(root))
    win.pick_root()  # the settings menu's folder change rescans the Replay list
    sc, pl = screen(win), win.replay_player
    lib = sc.library
    wait_until(qapp, lambda: lib.list.count() == 2)
    row = {r['path']: i for i, r in enumerate(lib.rows)}
    lib.list.itemClicked.emit(lib.list.item(row[str(good)]))
    wait_until(qapp, lambda: pl.ix is not None and pl.shown is not None)
    step(qapp, pl, +1, P.FUSED)
    lib.list.itemClicked.emit(lib.list.item(row[str(good)]))  # the open recording: ignored, place kept
    assert not pl.busy and pl.shown[0] == 1
    lib.list.itemClicked.emit(lib.list.item(row[str(bad)]))
    wait_until(qapp, lambda: not pl.busy)
    assert pl.ix is None and pl.last is None and lib.marked() == -1  # nothing loaded, nothing marked
    assert sc.view.tag == ('COULD NOT OPEN', bad.name, 'warn') and sc.view.readout[2] == 'warn'
    assert len(sc.view.data) == 0 and sc.timeline.ix is None
    assert not sc.transport.next.isEnabled() and not sc.transport.play.isEnabled()
    pl.step(+1), pl.play(True)
    assert pl.wanted is None and not pl.playing and sc.view.tag[0] == 'COULD NOT OPEN'
    win.set_theme('White')  # a rebuild keeps the error
    assert screen(win).view.tag == ('COULD NOT OPEN', bad.name, 'warn')
    lib = screen(win).library
    wait_until(qapp, lambda: lib.list.count() == 2)
    lib.list.itemClicked.emit(lib.list.item(row[str(good)]))
    wait_until(qapp, lambda: pl.ix is not None and pl.shown is not None)
    assert pl.error is None and screen(win).transport.next.isEnabled() and lib.marked() == row[str(good)]


def test_no_correction_is_said_and_clock_not_utc(qapp, win, mini_session, tmp_path):
    d = tmp_path / mini_session.name
    shutil.copytree(mini_session, d)
    (d / 'hesai_correction.dat').unlink()
    pl = open_session(qapp, win, d)
    assert not pl.ix.hesai and pl.ix.no_correction and pl.ix.n == 30  # Livox is the master
    sc = screen(win)
    sc.view.sourceChanged.emit(P.HESAI)
    wait_until(qapp, lambda: pl.shown == pl.wanted and pl.last['layers'] == [])
    assert sc.view.tag == ('HESAI', 'NO CORRECTION FILE', 'warn')
    assert sc.view.readout[1].endswith('UTC · PTP')  # this Livox's codes are 2: it agrees with the host within 10 ms
    sc.view.sourceChanged.emit(P.FUSED)


def test_uncalibrated_only_with_livox_points(qapp, win, mini_session_gap):
    pl = open_session(qapp, win, mini_session_gap)
    while pl.shown[2] > pl.shown[1]:
        step(qapp, pl, +1, P.FUSED)
    assert not pl.last['uncalibrated'] and screen(win).view.tag is None


def test_prefetch_follows_step_mode(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    pl.step_mode = P.LIVOX
    k = step(qapp, pl, +1, P.LIVOX)
    nk = pl.next_key(k, +1, P.LIVOX)
    wait_until(qapp, lambda: (pl.gen, nk) in pl.cache)
    assert nk != pl.ix.key(k[0] + 1) or nk[2] - nk[1] == 1


def test_error_frame_keeps_time(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    f = P.error_frame(pl.ix.key(5), pl.ix, ValueError('x'))
    assert f['t_ns'] == pl.ix.tm[5] and f['t_host'] == pl.ix.master_host[5] and f['clock'] == 'UTC · UNSYNCED'


def test_shortcuts(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    win.show()
    win.activateWindow()
    assert QTest.qWaitForWindowActive(win)
    sc = screen(win)
    QTest.keyClick(sc, Qt.Key_Right)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert pl.shown[0] == 1
    QTest.keyClick(sc, Qt.Key_End)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    assert pl.shown[0] == 30
    QTest.keyClick(sc, Qt.Key_Home)
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    sc.library.search.setFocus()
    QTest.keyClick(sc.library.search, Qt.Key_Space)  # typed into the search box, not play
    assert sc.library.search.text() == ' ' and not pl.playing
    sc.library.search.clear()
    sc.transport.play.setFocus()
    QTest.keyClick(sc.transport.play, Qt.Key_Space)
    qapp.processEvents()
    assert pl.playing  # toggled once, not twice
    pl.play(False)
    win.go(0)
    QTest.keyClick(win, Qt.Key_Right)  # another tab: no step
    qapp.processEvents()
    assert pl.wanted[0] == 0


def test_describe_survives_bad_fields(tmp_path, mini_session):
    shutil.copytree(mini_session, tmp_path / 'good')
    for name, patch in (('date', {'created_utc': 'yesterday'}), ('bytes', {'streams': {'hesai': {'bytes': 'lots'}}}),
                        ('list', None)):
        d = tmp_path / name
        d.mkdir()
        meta = json.loads((mini_session / 'session.json').read_text())
        (d / 'session.json').write_text(json.dumps([] if patch is None else {**meta, **patch}))
    nm = tmp_path / 'numname'
    nm.mkdir()
    (nm / 'session.json').write_text(json.dumps({**json.loads((mini_session / 'session.json').read_text()), 'name': 7}))
    rows = {r['name']: r['badge'][0] for r in library.scan(tmp_path)}
    assert rows == {'7': 'IMPORTED', 'mini': 'IMPORTED', 'date': 'DAMAGED', 'list': 'DAMAGED', 'bytes': 'DAMAGED'}


def test_calibration_rejects_bad_values(xdg, tmp_path, monkeypatch):
    for bad in (float('nan'), float('inf'), 10 ** 400):
        assert calibration.valid({**EXTR, 'yaw': bad}) is None
    src = tmp_path / 'extrinsic.json'
    monkeypatch.setattr(calibration, 'HESAI_LIVOX', src)
    src.write_text('{not json')
    assert calibration.load_latest() is None
    src.write_text(json.dumps(EXTR))
    monkeypatch.setattr(calibration, 'save_new', lambda *a: (_ for _ in ()).throw(PermissionError('read-only')))
    assert calibration.load_latest() is None  # unwritable config: uncalibrated, not a crash


# ---------------------------------------------------------------- review round 2
def test_unsynced_livox_pairs_by_host_time(qapp, win, mini_session, mini_session_boot, tmp_path):
    ref = P.Index(mini_session)
    pl = open_session(qapp, win, mini_session_boot)
    ix = pl.ix
    assert ref.aligned and not ix.aligned  # Livox counts from boot: its sensor time can't pair with Hesai's UTC
    np.testing.assert_array_equal(ix.lo, ref.lo)  # host time pairs exactly as sensor time does when synced
    np.testing.assert_array_equal(ix.hi, ref.hi)
    pl.go(ix.key(10))
    wait_until(qapp, lambda: pl.shown == pl.wanted)
    f = pl.last
    assert 'liv' in dict((n, x) for n, x, _, _ in f['layers'])
    assert len(f['imu']['t_ns']) == 600 and f['imu']['t_ns'][0] < f['imu_t'] < f['imu']['t_ns'][-1]
    assert screen(win).view.tag == ('LIVOX · PAIRED BY RECEIVE TIME', 'CLOCKS NOT ALIGNED · UNCALIBRATED', 'warn')
    assert pl.next_key(f['key'], +1, P.LIVOX) == (11, 11, 12)  # Livox step snaps to the right Hesai frame
    d = tmp_path / mini_session_boot.name
    shutil.copytree(mini_session_boot, d)
    (d / 'hesai_correction.dat').unlink()
    pl = open_session(qapp, win, d)
    assert pl.ix.aligned and pl.last['clock'] == 'SENSOR CLOCK'  # Livox master: its boot time claims nothing


def test_ptp_band_from_ptp_status():
    ev = [{'event': 'ptp_status', 'host_rx_ns': 0, 'sensor': 'hesai', 'state': 'Tracking', 'offset_ns': 2_000_000},
          {'event': 'ptp_status', 'host_rx_ns': 2, 'sensor': 'hesai', 'state': 'Tracking', 'offset_ns': -900_000},
          {'event': 'sync_change', 'host_rx_ns': 3, 'sensor': 'livox', 'state': 'ptp'},
          {'event': 'ptp_status', 'host_rx_ns': 5, 'sensor': 'hesai', 'state': 'Frozen', 'offset_ns': 5},
          {'event': 'ptp_status', 'host_rx_ns': 6, 'sensor': 'hesai', 'state': 'LOCKED', 'offset_ns': None}]
    assert P.ptp_band(ev, 9) == ([(0, 2, False), (2, 5, True), (5, 6, False), (6, 9, True)], True)
    sc = [{'event': 'sync_change', 'host_rx_ns': 0, 'sensor': 'hesai', 'state': 'unsynced'},
          {'event': 'sync_change', 'host_rx_ns': 5, 'sensor': 'hesai', 'state': 'ptp_locked'}]
    assert P.ptp_band(sc, 9) == ([(0, 5, False), (5, 9, True)], False)  # sessions without ptp_status


def test_timeline_empty_imu_stream(qapp, win):
    class Ix:
        t0, t1, ptp = 0, 10 ** 9, []
        host = {'hesai': np.arange(0, 10 ** 9, 10 ** 8), 'livox_imu': np.empty(0, np.int64)}
        dropouts = {}
    tl = screen(win).timeline
    tl.set_index(Ix())
    assert tl.occupied()['livox_imu'] == []
    tl.grab()
    tl.set_index(None)


def test_submit_reports_base_exceptions(qapp):
    from PySide6.QtCore import QObject, QThreadPool, Signal

    class Panic(BaseException):  # what pyo3's PanicException derives from
        pass

    class Box(QObject):
        sig = Signal(object)
    box, got = Box(), []
    box.sig.connect(got.append)

    def boom():
        raise Panic('core panicked')
    P.submit(QThreadPool.globalInstance(), box.sig, 't', boom)
    wait_until(qapp, lambda: got)
    assert got[0][0] == 't' and isinstance(got[0][1], RuntimeError) and 'core panicked' in str(got[0][1])


def test_leaving_replay_pauses(qapp, win, mini_session):
    pl = open_session(qapp, win, mini_session)
    win.show()
    pl.set_speed(0)
    pl.play(True)
    assert pl.playing
    win.set_theme('White')  # a rebuild (theme, legend colour) keeps playing
    assert pl.playing
    win.go(0)
    assert not pl.playing
    win.go(1)


def test_picked_root_survives_rebuild(qapp, win, mini_session, tmp_path):
    screen(win).library.rescan(str(tmp_path))
    win.set_theme('White')
    assert screen(win).library.root == str(tmp_path)


def test_livox_source_says_no_data_in_gap(qapp, win, mini_session_gap):
    pl = open_session(qapp, win, mini_session_gap)
    sc = screen(win)
    sc.view.sourceChanged.emit(P.LIVOX)
    pl.go(pl.ix.key(15))
    wait_until(qapp, lambda: pl.shown == pl.wanted and pl.shown == pl.ix.key(15))
    assert pl.last['layers'] == [] and sc.view.tag == ('LIVOX', 'NO DATA IN THIS FRAME', 'fg3')
    sc.view.sourceChanged.emit(P.FUSED)


# ---------------------------------------------------------------- review round 3
def soak_like(tmp_path, mini_session):
    """Copy of the fixture with soak30's pattern: Hesai `sync_change` says unsynced while `ptp_status` is Locked
    within 1 ms (pre-fix lock rule), and Hesai record codes all 2."""
    d = tmp_path / mini_session.name
    shutil.copytree(mini_session, d)
    t = rigpy.Session(d).frame_host_times('hesai').astype(np.int64)
    ev = [{'event': 'ptp_status', 'host_rx_ns': int(t[0]) - 1, 'sensor': 'hesai', 'state': 'Locked', 'offset_ns': 130_000},
          {'event': 'sync_change', 'host_rx_ns': int(t[0]) - 1, 'sensor': 'hesai', 'state': 'ptp_locked'},
          {'event': 'sync_change', 'host_rx_ns': int(t[10]), 'sensor': 'hesai', 'state': 'unsynced'},
          {'event': 'ptp_status', 'host_rx_ns': int(t[10]), 'sensor': 'hesai', 'state': 'Locked', 'offset_ns': -800_000},
          {'event': 'sync_change', 'host_rx_ns': int(t[20]), 'sensor': 'hesai', 'state': 'ptp_locked'}]
    (d / 'events.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in ev))
    return d, t


def test_band_and_clock_follow_ptp_status_not_prefix_sync_change(qapp, win, mini_session, tmp_path):
    d, t = soak_like(tmp_path, mini_session)
    ix = P.Index(d)
    assert ix.ptp_status and all(ok for _, _, ok in ix.ptp)  # green throughout, despite the unsynced sync_change
    pl = open_session(qapp, win, d)
    pl.go(pl.ix.key(15))  # inside the false unlock; the fixture's codes are 0, so only the band can say PTP
    wait_until(qapp, lambda: pl.shown == pl.wanted == pl.ix.key(15))
    assert pl.last['clock'] == 'UTC · PTP' and screen(win).view.readout[1].endswith('UTC · PTP')
    assert library.describe(d)['badge'][0] == 'IMPORTED'


def test_livox_source_skips_hesai_read_when_band_decides(mini_session, tmp_path):
    d, _ = soak_like(tmp_path, mini_session)
    ix = P.Index(d)
    real, read = ix.session, []

    class Spy:
        def __getattr__(self, k):
            return getattr(real, k)

        def read_frame(self, stream, i):
            read.append(stream)
            return real.read_frame(stream, i)
    ix.session = Spy()
    f = P.decode(ix, ix.key(5), None, P.LIVOX, {})
    assert read and 'hesai' not in read and f['clock'] == 'UTC · PTP'


@pytest.mark.parametrize('jump_s', [3600, -3600])
def test_play_survives_master_clock_jump(qapp, win, mini_session, jump_s):
    pl = open_session(qapp, win, mini_session)
    pl.ix.tm = pl.ix.tm.copy()
    pl.ix.tm[15:] += jump_s * 10 ** 9  # the master clock steps (e.g. Hesai locks mid-recording)
    seen = []
    pl.frameShown.connect(lambda f: seen.append(f['h']))
    pl.set_speed(P.SPEEDS.index(8.0))
    pl.play(True)
    wait_until(qapp, lambda: not pl.playing, timeout=8)
    assert shown_h(pl) == 30 and seen == sorted(seen) and len(seen) > 5  # paced, in order, to the end


def test_livox_source_says_not_recorded(qapp, win, mini_session, tmp_path):
    d = tmp_path / mini_session.name
    shutil.copytree(mini_session, d)
    meta = json.loads((d / 'session.json').read_text())
    del meta['streams']['livox_points']
    (d / 'session.json').write_text(json.dumps(meta))
    for f in d.glob('livox_points.*'):
        f.unlink()
    pl = open_session(qapp, win, d)
    assert 'livox_points' not in pl.ix.streams
    sc = screen(win)
    sc.view.sourceChanged.emit(P.LIVOX)
    wait_until(qapp, lambda: pl.shown == pl.wanted and pl.last['layers'] == [])
    assert sc.view.tag == ('LIVOX', 'NOT RECORDED', 'fg3')
    sc.view.sourceChanged.emit(P.FUSED)


def test_library_dates_in_utc_and_ptp_gaps(tmp_path, mini_session):
    from datetime import datetime, timezone
    d = tmp_path / 's'
    shutil.copytree(mini_session, d)
    meta = json.loads((d / 'session.json').read_text())
    meta.update(created_utc='2026-11-25T23:30:00Z', ended_utc='2026-11-25T23:40:00Z', stop_reason='user',
                sensors=[{'settings': {'final_status': {'sync': {'state': 'ptp_locked'}}}}])
    (d / 'session.json').write_text(json.dumps(meta))
    now = datetime(2026, 11, 26, 1, 0, tzinfo=timezone.utc).astimezone()  # local zone, whatever it is
    assert library.describe(d, now)['date'] == 'YESTERDAY 23:30 UTC'
    assert library.describe(d)['badge'][0] == 'PTP'  # no events
    st = lambda t, s: {'event': 'ptp_status', 'host_rx_ns': t, 'sensor': 'hesai', 'state': s, 'offset_ns': 10}
    (d / 'events.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in (st(1, None), st(2, 'Locked'))) + '{"cut')
    assert library.describe(d)['badge'][0] == 'PTP'  # unknown before the first lock is not a gap
    (d / 'events.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in (st(1, 'Locked'), st(2, 'Frozen'), st(3, 'Locked'))))
    assert library.describe(d)['badge'] == ('PTP (GAPS)', 'warn')


def test_open_marker_ignores_arrow_keys_and_rescans_on_show(qapp, win, mini_session, tmp_path, monkeypatch):
    root = tmp_path / 'root'
    for n in ('a', 'b'):
        shutil.copytree(mini_session, root / n)
    lib = screen(win).library
    lib.rescan(str(root))
    wait_until(qapp, lambda: lib.list.count() == 2)
    pl = open_session(qapp, win, root / 'a')
    a = [r['path'] for r in lib.rows].index(str(root / 'a'))
    assert lib.marked() == a
    lib.list.setFocus()
    QTest.keyClick(lib.list, Qt.Key_Down)
    QTest.keyClick(lib.list, Qt.Key_Up)
    QTest.mouseClick(lib.list.viewport(), Qt.LeftButton, pos=lib.list.visualItemRect(lib.list.item(1 - a)).center())
    assert lib.marked() == a  # the marker moves only once the other recording is open
    wait_until(qapp, lambda: pl.ix.path == root / ('b' if a == 0 else 'a') or lib.marked() != a)
    wait_until(qapp, lambda: lib.marked() == 1 - a)
    shutil.copytree(mini_session, root / 'c')  # a recording finished while another tab was up
    win.go(0)
    win.go(1)
    wait_until(qapp, lambda: lib.list.count() == 3)
