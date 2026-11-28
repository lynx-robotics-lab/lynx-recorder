"""Live & Record: rigd process control, reattach, the tap and the screen, driven by rigd's hidden --replay-pcap (no lidars)."""
import os
import shlex
import signal
import time

import pytest
import rigpy

from lynx_recorder.live import screen as S
from lynx_recorder.live.rigd_client import RigdClient, alive, safe_name
from lynx_recorder.main_window import MainWindow
from lynx_recorder.replay import library
from lynx_recorder.settings import Settings


def wait_until(qapp, cond, timeout=15.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        qapp.processEvents()
        time.sleep(0.005)


def rigd_pids(marker):
    """Pids of rigd processes whose command line mentions `marker` (this test's runtime dir)."""
    out = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                if marker.encode() in open(f'/proc/{d}/cmdline', 'rb').read() and alive(int(d)):
                    out.append(int(d))
            except OSError:
                pass
    return out


@pytest.fixture
def replay(xdg, mini_session_files, monkeypatch):
    """Every rigd this test starts replays the mini pcap (looping, about real time); all are killed afterwards."""
    def use(*extra, loop=True, rate=600):
        args = ['--replay-pcap', mini_session_files['pcap'], '--replay-correction',
                mini_session_files['session'] / 'hesai_correction.dat', '--rate', rate, *(['--loop'] if loop else []), *extra]
        monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', shlex.join(str(a) for a in args))
    use()
    use.rt = xdg.parent / 'run'
    yield use
    for pid in rigd_pids(str(use.rt)):
        os.kill(pid, signal.SIGKILL)
    time.sleep(0.1)


@pytest.fixture
def win(qapp, xdg, replay):
    w = MainWindow(Settings())
    yield w
    w.rigd.stop_sync(5)
    w.close()


def live(w):
    return w.findChildren(S.LiveScreen)[0]


def test_safe_name():
    assert safe_name(' parking lot/run#1 ') == 'parking_lot_run_1' and safe_name('  ') == 'session' and safe_name('a-b_c') == 'a-b_c'


def test_preview_shows_frames(qapp, win):
    win.rigd.start('preview')
    scr = live(win)
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    names = lambda: {n for n, *_ in scr.view.layers}
    wait_until(qapp, lambda: names() == {'hes', 'liv'} and scr.last['imu'] is not None)
    assert len(scr.view.data) > 1000 and scr.last['hz']['imu'] > 50
    assert 'LIVE' in win.status.text() or 'SENSORS' in win.status.text()
    wait_until(qapp, lambda: scr.h_tag.text() == '● LIVE')  # status is 1 Hz
    assert scr.rec.isEnabled() and scr.sync_warn.isVisibleTo(scr)  # replay is never PTP: the warning shows, Record still works
    assert scr.sync_warn.text() == S.UNSYNCED_WARNING
    win.rigd.stop(False)
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'idle')
    wait_until(qapp, lambda: not scr.view.layers)  # a stopped preview must not leave stale points on screen


def test_record_creates_session_then_returns_to_preview(qapp, win):
    ended = []
    win.rigd.ended.connect(ended.append)
    scr = live(win)
    scr.name.setText('my run')
    scr.rec.click()
    wait_until(qapp, lambda: win.rigd.view()['mode'] == 'record' and win.rigd.view()['state'] == 'running')
    wait_until(qapp, lambda: (win.rigd.view()['raw'].get('bytes') or 0) > 0)
    assert scr.rec.text().strip() == 'Stop recording' and 'my_run' in scr.path.text()
    assert win.status.text().startswith('● RECORDING')
    scr.rec.click()  # stop: finalises, then back to preview
    wait_until(qapp, lambda: ended and win.rigd.view()['mode'] == 'preview' and win.rigd.view()['state'] == 'running')
    s = rigpy.Session(ended[0])
    assert 'hesai' in s.streams and s.frame_count('hesai') > 0 and ended[0].endswith('_my_run')
    rows = library.scan(win.settings.recordings_root)  # and it is in the Replay library
    assert [r['path'] for r in rows] == [ended[0]] and rows[0]['badge'][0] != 'DAMAGED'


def test_reattach_after_ui_crash(qapp, xdg, replay):
    a = RigdClient(Settings(), interval=100)
    a.start('record', 'crash')
    wait_until(qapp, lambda: a.view()['state'] == 'running' and (a.view()['raw'].get('bytes') or 0) > 0)
    pid, session = a.pid, a.view()['session_dir']
    a.close()
    del a  # the UI dies; rigd, detached, keeps recording
    assert alive(pid)
    b = RigdClient(Settings(), interval=100)
    assert b.pid == pid and b.mode == 'record'
    v = b.view()
    assert v['state'] == 'running' and v['session_dir'] == session
    t0 = v['raw']['bytes']
    wait_until(qapp, lambda: b.view()['raw']['bytes'] > t0)  # live status again, not a snapshot
    ended = []
    b.ended.connect(ended.append)
    b.stop(False)
    wait_until(qapp, lambda: b.view()['state'] == 'idle')
    assert ended == [session] and not alive(pid)
    assert rigpy.Session(session).frame_count('hesai') > 0
    b.close()


def test_reattach_through_window_shows_elapsed(qapp, xdg, replay):
    a = RigdClient(Settings(), interval=100)
    a.start('record', 'again')
    wait_until(qapp, lambda: a.view()['state'] == 'running')
    a.close()
    w = MainWindow(Settings())
    try:
        assert w.rigd.view()['mode'] == 'record'
        scr = live(w)
        assert scr.rec.text().strip() == 'Stop recording' and not scr.name.isEnabled()
        wait_until(qapp, lambda: scr.elapsed.text() != '00:00:00' or time.sleep(0.1))
    finally:
        w.rigd.stop_sync(5)
        w.close()


def test_live_dropout_shown(qapp, win, replay):
    replay(loop=False, rate=1500)  # the replay ends after about 1 s and then goes silent, like a lidar that was unplugged
    win.rigd.start('preview')
    scr = live(win)
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    wait_until(qapp, lambda: scr.hl['hesai'][0] == 'red', 20)
    assert 'NO DATA FOR' in scr.hl['hesai'][1] and scr.h_tag.text().startswith('NO DATA FOR')
    assert scr.view.tag[2] == 'rec' and 'DROPOUT' in win.status.text()
    qapp.processEvents()
    assert scr.grab().width() > 0  # and the UI still paints


def test_exit_codes_map_to_messages(qapp, xdg, tmp_path, monkeypatch):
    fake = tmp_path / 'fake_rigd'
    for code, want in ((2, 'port busy: udp 2368 held by pid 7'), (3, 'disk full'), (4, 'sensor not found')):
        fake.write_text(f'#!/bin/sh\necho "udp 2368 held by pid 7" >&2\nexit {code}\n')
        fake.chmod(0o755)
        monkeypatch.setenv('LYNX_RIGD', str(fake))
        monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', '')
        c = RigdClient(Settings(), interval=50)
        c.start('preview')
        wait_until(qapp, lambda: c.view()['state'] == 'failed')
        assert c.view()['message'] == want
        c.close()


def test_failed_status_file_gives_the_error(qapp, xdg, replay, monkeypatch):
    replay('--replay-start-delay', '0')
    monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', '--replay-pcap /nonexistent.pcap')  # the replay sensor cannot open it: exit 4
    c = RigdClient(Settings(), interval=50)
    c.start('preview')
    wait_until(qapp, lambda: c.view()['state'] == 'failed')
    assert c.view()['message'] == 'sensor not found' and 'nonexistent' in c.view()['detail']
    c.close()


def test_start_record_stops_preview_first(qapp, win):
    win.rigd.start('preview')
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    first = win.rigd.pid
    win.rigd.start('record', 'x')
    assert win.rigd.view()['state'] == 'stopping'  # async: the GUI is not blocked on the old rigd
    wait_until(qapp, lambda: win.rigd.view()['mode'] == 'record' and win.rigd.view()['state'] == 'running')
    assert win.rigd.pid != first and not alive(first)


@pytest.mark.parametrize('choice', ['keep', 'stop', 'cancel'])
def test_quit_while_recording_asks(qapp, xdg, replay, monkeypatch, choice):
    w = MainWindow(Settings())
    w.rigd.start('record', 'quit')
    wait_until(qapp, lambda: w.rigd.view()['state'] == 'running')
    pid = w.rigd.pid
    monkeypatch.setattr(w, 'ask_quit', lambda: choice)
    assert w.close() == (choice != 'cancel')
    time.sleep(0.2)
    assert alive(pid) == (choice != 'stop')  # keep: still recording in the background; stop: finalised
    if choice == 'cancel':
        w.rigd.stop_sync(5)
        w.close()
    elif alive(pid):
        os.kill(pid, signal.SIGINT)


def test_tap_replaces_stale_socket_but_not_a_live_one(qapp, xdg):
    from lynx_recorder.live.tap import Tap

    stale = Tap()
    stale.start()
    assert stale.error is None
    stale.stop_ev.set()  # a crashed UI leaves the file behind
    stale.thread.join()
    stale.sock.close()
    fresh = Tap()
    fresh.start()
    assert fresh.error is None and fresh.path.exists()
    other = Tap()
    other.start()  # `fresh` is alive and bound: do not steal its socket
    assert 'in use' in other.error
    fresh.stop()
    stale.stop()


def test_health_and_growth():
    t = 1000.0
    s = lambda **k: {'connected': True, 'last_rx_ns': int(t * 1e9), 'points_last_rx_ns': int(t * 1e9), 'imu_last_rx_ns': int(t * 1e9),
                     'packets': 100, 'stalled_ns': 0, 'lost': 0, 'loss_exact': False, **k}
    raw = {'t': t, 'pid': 1, 'hesai': s(), 'livox': s(), 'tap_dropped': 0}
    none = S.growth(raw, None)
    assert S.health(raw, none, t + 0.5) == {'hesai': ('ok', '● LIVE'), 'livox': ('ok', '● LIVE')}
    old = dict(raw['hesai'], last_rx_ns=int((t - 3) * 1e9))
    h = S.health({**raw, 'hesai': old}, none, t)
    assert h['hesai'] == ('red', 'NO DATA FOR 3 S') and h['livox'][0] == 'ok'
    imu = S.health({**raw, 'livox': s(imu_last_rx_ns=int((t - 3) * 1e9))}, none, t)['livox']
    assert imu[0] == 'red' and imu[1].startswith('IMU NO DATA')  # an IMU-only outage names the stream
    # a status that has itself stopped updating is measured against the wall clock
    assert S.health(raw, none, t + 10)['hesai'][0] == 'red'
    assert S.health({**raw, 'livox': s(last_rx_ns=0, points_last_rx_ns=0, imu_last_rx_ns=0)}, none, t)['livox'][0] == 'wait'
    assert S.health({'t': t, 'hesai': None, 'livox': s()}, none, t)['hesai'] == ('off', '—')
    nxt = {**raw, 't': t + 1, 'hesai': s(packets=3700, stalled_ns=5), 'tap_dropped': 4}
    g = S.growth(nxt, raw)
    assert g['tap'] and g['stalled']['hesai'] and not g['stalled']['livox'] and g['pps']['hesai'] == 3600
    assert S.health(nxt, g, t + 1)['hesai'][1].startswith('STALLED')
    assert not S.growth({**nxt, 'pid': 2}, raw)['tap']  # a new rigd run is not "growth"
