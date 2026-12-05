"""Live & Record: rigd process control, reattach, the tap and the screen, driven by rigd's hidden --replay-pcap (no lidars)."""
import os
import shlex
import socket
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
    # the lidar view is off while recording (no points drawn); Show and Hide switch it either way while it runs
    assert scr.lidar_paused and scr.show_lidar.isVisibleTo(scr) and not scr.hide_lidar.isVisibleTo(scr) and scr.view.n == 0
    scr.show_lidar.click()
    assert not scr.lidar_paused and not scr.show_lidar.isVisibleTo(scr) and scr.hide_lidar.isVisibleTo(scr)
    scr.hide_lidar.click()
    assert scr.lidar_paused and scr.show_lidar.isVisibleTo(scr) and not scr.hide_lidar.isVisibleTo(scr)
    scr.rec.click()  # stop: finalises, then back to preview
    wait_until(qapp, lambda: ended and win.rigd.view()['mode'] == 'preview' and win.rigd.view()['state'] == 'running')
    assert not scr.lidar_paused and not scr.show_lidar.isVisibleTo(scr) and not scr.hide_lidar.isVisibleTo(scr)  # back on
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
    dead = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    dead.bind(str(stale.path))  # a crashed UI leaves its socket file behind
    dead.close()
    assert stale.path.exists()
    fresh = Tap()
    fresh.start()
    assert fresh.error is None and fresh.path.exists()
    other = Tap()
    other.start()  # `fresh` is alive and bound: do not steal its socket
    assert 'in use' in other.error
    fresh.stop()
    assert not fresh.path.exists()  # closing unbinds
    assert other.reader is None
    other.stop()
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


def test_adopts_starting_rigd_despite_stale_pid_file(qapp, xdg, replay):
    import subprocess

    rt = replay.rt / 'lynx-recorder'
    replay('--replay-start-delay', '3')  # rigd writes `starting`, then waits before its pid file
    c = RigdClient(Settings())
    cmd = c.command('preview')
    c.close()
    (rt / 'rigd.pid').write_text('999999\n')  # a dead pid left by a crash
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    try:
        wait_until(qapp, lambda: (rt / 'status.json').exists())
        b = RigdClient(Settings())
        assert b.pid == p.pid and b.view()['state'] == 'starting'
        b.close()
    finally:
        p.send_signal(signal.SIGINT)
        p.wait(10)


def test_second_record_is_ignored_and_log_appends(qapp, win):
    win.rigd.start('record', 'one')
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    pid = win.rigd.pid
    win.rigd.start('record', 'two')
    assert win.rigd.pid == pid and win.rigd.pending is None and win.rigd.view()['state'] == 'running'
    win.rigd.stop(False)
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'idle')
    win.rigd.start('preview')
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    assert win.rigd.log.read_text().count('=== rigd launch') == 2  # appended, one separator per launch


def test_extra_args_only_under_testing_flag(xdg, monkeypatch):
    monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', '--replay-pcap /x.pcap')
    c = RigdClient(Settings())
    assert '--replay-pcap' in c.command('preview')
    monkeypatch.delenv('LYNX_TESTING')
    assert '--replay-pcap' not in c.command('preview')
    c.close()


def test_stuck_rigd_reads_not_responding(qapp, win, monkeypatch):
    from lynx_recorder.live import rigd_client

    monkeypatch.setattr(rigd_client, 'RESPONSE_S', 1.5)
    win.rigd.start('preview')
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    pid = win.rigd.pid
    os.kill(pid, signal.SIGSTOP)  # alive, but its status file stops being rewritten
    try:
        wait_until(qapp, lambda: win.rigd.view()['message'] == 'rigd not responding', 10)
        assert 'NOT RESPONDING' in live(win).alert.text().upper() and 'NOT RESPONDING' in win.status.text()
    finally:
        os.kill(pid, signal.SIGCONT)
    wait_until(qapp, lambda: win.rigd.view()['message'] == '')


def test_autostart_setting_and_menu(qapp, xdg):
    s = Settings()
    assert s.autostart_preview is True
    s.autostart_preview = False
    assert Settings().autostart_preview is False


def test_instance_lock(qapp, xdg):
    from lynx_recorder.__main__ import instance_lock

    first = instance_lock()
    assert first is not None and instance_lock() is None  # a second app finds the lock held
    first.unlock()
    assert instance_lock() is not None


def test_tap_error_reaches_the_alert(qapp, xdg, replay):
    w = MainWindow(Settings())
    try:
        w.tap.error = 'live view unavailable: x'
        w.rigd.changed.emit(w.rigd.view())
        assert 'LIVE VIEW UNAVAILABLE' in live(w).alert.text().upper()
    finally:
        w.close()


def test_our_own_stop_killed_by_sigint_is_clean_and_keeps_the_pending_launch(qapp, xdg, tmp_path, monkeypatch):
    fake = tmp_path / 'fake_rigd'
    fake.write_text('#!/bin/sh\nexec sleep 30\n')  # no handler: SIGINT kills it, as when it arrives before rigd's handler is up
    fake.chmod(0o755)
    monkeypatch.setenv('LYNX_RIGD', str(fake))
    monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', '')
    c = RigdClient(Settings(), interval=50)
    try:
        c.start('preview')
        c.start('record', 'x')  # preview is stopped, then record starts
        wait_until(qapp, lambda: c.mode == 'record' and c.pid is not None and c.stop_t is None)
        assert c.view()['message'] == '' and c.view()['state'] != 'failed'
        c.stop(False)
        wait_until(qapp, lambda: c.view()['state'] == 'idle')
        assert c.view()['message'] == ''
    finally:
        c.close()
        if c.proc:
            c.proc.kill()


def test_footer_says_estimated_loss_and_live_card_follows_the_ips(qapp, win):
    scr = live(win)
    scr.last = {'hz': {'hes': 10.0, 'liv': 10.0, 'imu': 200.0}}
    hs = {'lost': 3, 'loss_exact': False}
    raw = {'hesai': hs, 'livox': {'lost': 0, 'loss_exact': True}}
    v = {'state': 'running', 'mode': 'preview', 'raw': raw, 'message': '', 'detail': '', 'pid': 1, 'session_dir': None}
    scr.header(v)
    assert win.rates.text().endswith('3 PACKETS LOST (ESTIMATED)')
    hs['loss_exact'] = True
    scr.header(v)
    assert win.rates.text().endswith('3 PACKETS LOST')
    win.settings.hesai_ip, win.settings.livox_ip = '10.9.9.2', '10.9.9.3'
    scr.on_view(win.rigd.view())
    assert '10.9.9.2' in scr.h_addr.text() and '10.9.9.3' in scr.l_addr.text()


def test_long_save_path_is_elided_in_the_middle_with_a_tooltip(qapp, win):
    scr = live(win)
    scr.path.set_full('Saved to ~/' + 'very_long_folder/' * 12 + '2026-11-26_session')
    scr.path.resize(240, 20)
    assert '…' in scr.path.text() and scr.path.text().startswith('Saved to') and scr.path.text().endswith('session')
    assert scr.path.toolTip() == scr.path.full
    scr.path.set_full('Saved to ~/x')
    assert scr.path.text() == 'Saved to ~/x' and scr.path.toolTip() == ''


def test_skipping_tag_follows_rigd_tap_dropped_only(qapp, win):
    scr = live(win)
    raw = {'pid': 1, 'hesai': None, 'livox': None, 'tap_dropped': 5}
    v = {'state': 'running', 'mode': 'preview', 'raw': raw, 'message': '', 'detail': '', 'pid': 1, 'session_dir': None}
    scr.v = v
    scr.hl = {'hesai': ('ok', ''), 'livox': ('ok', '')}
    scr.grew = S.growth(raw, None)
    scr.refresh_view()
    assert scr.view.tag is None
    scr.grew = S.growth({**raw, 'tap_dropped': 9}, raw)  # rigd dropped packets into the preview
    scr.refresh_view()
    assert scr.view.tag and scr.view.tag[1] == 'PREVIEW SKIPPING FRAMES'
    scr.grew = S.growth(raw, raw)
    scr.refresh_view()
    assert scr.view.tag is None
    assert not hasattr(win.tap, 'lost')  # frames the UI skips on its own are not shown as loss


def test_streams_args():
    from lynx_recorder.live.rigd_client import streams_args

    assert streams_args(['livox_imu', 'hesai']) == ['--streams', 'hesai,livox_imu']  # rigd's order
    assert streams_args(['livox_points', 'sbg', 'zed']) == ['--streams', 'livox_points,sbg']  # unknown names dropped
    assert streams_args(['hesai', 'livox_points', 'livox_imu']) == ['--streams', 'hesai,livox_points,livox_imu']
    cams = [{'serial': 7, 'resolution': 'HD720', 'fps': 30, 'enabled': True}, {'serial': 8, 'resolution': 'VGA', 'fps': 60, 'enabled': False}]
    a = streams_args(['zed_7_frame', 'hesai', 'zed_7_imu', 'zed_8_imu', 'zed_9_imu'], cams)
    assert a[:4] == ['--streams', 'hesai,zed_7_frame,zed_7_imu', '--zed', '7:HD720:30']  # disabled / unconfigured cameras dropped
    assert a[4] == '--zed-python' and a[6] == '--zed-app-dir' and os.path.isfile(os.path.join(a[7], 'lynx_recorder/zed/capture.py'))
    assert streams_args(['hesai'], cams) == ['--streams', 'hesai']  # a camera with no stream selected does not run
    assert streams_args(['zed_8_imu'], cams) == ['--streams', 'hesai,livox_points,livox_imu,sbg']  # never an empty --streams


def test_streams_panel_persists_and_reaches_rigd(qapp, win):
    lv = live(win)
    assert win.settings.streams == ['hesai', 'livox_points', 'livox_imu', 'sbg']  # default: all
    lv.stream_boxes['livox_imu'].setChecked(False)
    lv.stream_boxes['sbg'].setChecked(False)
    assert win.settings.streams == ['hesai', 'livox_points']
    cmd = win.rigd.command('record', 'x')
    assert cmd[cmd.index('--streams') + 1] == 'hesai,livox_points'
    for n in ('hesai', 'livox_points'):  # the last stream can't be unticked
        lv.stream_boxes[n].setChecked(False)
    assert win.settings.streams == ['livox_points'] and lv.stream_boxes['livox_points'].isChecked()
    win.rigd.start('record', 'streams')
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'running')
    assert not any(b.isEnabled() for b in lv.stream_boxes.values())  # locked while recording
    assert win.settings.streams == ['livox_points']
    win.rigd.stop(False)
    wait_until(qapp, lambda: win.rigd.view()['state'] == 'idle')
    assert all(b.isEnabled() for n, b in lv.stream_boxes.items() if n != 'sbg')
    assert lv.stream_boxes['sbg'].isEnabled() == S.sbg_detected({})  # only with a USB serial port to look on


def test_zed_camera_on_the_record_screen(qapp, win):
    """An enabled camera gets a stream box (its two streams, and --zed for rigd) and an image view fed from shared memory."""
    import numpy as np

    from lynx_recorder.live.camera import CameraView, overlay
    from lynx_recorder.zed import shm

    serial = 99000077
    win.settings.cameras = [{'serial': serial, 'resolution': 'VGA', 'fps': 60, 'enabled': True}]
    lv = live(win)
    lv.sync_cameras()
    box = lv.zed_boxes[serial]
    assert not box.isChecked() and list(lv.strip.tiles) == [serial] and list(lv.cams_ws.cells) == [serial]
    box.setChecked(True)
    assert f'zed_{serial}_imu' in win.settings.streams
    cmd = win.rigd.command('preview')
    assert cmd[cmd.index('--zed') + 1] == f'{serial}:VGA:60' and f'zed_{serial}_frame' in cmd[cmd.index('--streams') + 1]
    for n in ('hesai', 'livox_points', 'livox_imu', 'sbg'):  # the camera alone is a valid selection
        lv.stream_boxes[n].setChecked(False)
    assert win.settings.streams == [f'zed_{serial}_frame', f'zed_{serial}_imu']
    box.setChecked(False)
    assert box.isChecked(), 'the last stream cannot be unticked'

    view = CameraView(serial)
    w = shm.ShmWriter(shm.shm_path(serial), 64 * 36 * 3)
    try:
        img = np.zeros((36, 64, 3), np.uint8)
        img[..., 2] = 255  # BGR: red
        w.publish(img, 1)
        view.poll()
        assert view.img is None  # not running: no image, never a stale one
        view.set_status({'state': 'running', 'fps': 59.9, 'dropped': 1})
        view.poll()
        assert view.img.width() == 64 and view.img.pixelColor(3, 3).red() == 255 and view.img.pixelColor(3, 3).blue() == 0
        view.resize(320, 180)
        assert view.grab().width() == 320
        view.set_status({'state': 'failed', 'error': 'camera not found'})
        assert view.img is None
    finally:
        w.close()
    assert overlay(serial, {'state': 'running', 'fps': 59.94, 'dropped': 3}) == (f'ZED 2I  {serial}', '59.9 FPS  ·  3 DROPPED', True)
    assert overlay(serial, {'state': 'running', 'fps': 15, 'dropped': 0, 'latency_ms': {'min': 61.2, 'mean': 63.4, 'max': 66.3}})[1] == \
        '15.0 FPS  ·  63 MS LATENCY  ·  0 DROPPED'
    assert overlay(serial, None)[1:] == ('NOT RUNNING', False)
    assert overlay(serial, {'state': 'stale', 'error': None, 'last_exit': 'exited unexpectedly'})[1] == 'STALE: exited unexpectedly'


def test_record_after_a_locked_preview_carries_the_hesai_lock(qapp, xdg, monkeypatch):
    """Record restarts rigd; a Hesai the preview reported locked is handed over (--hesai-was-locked), else not."""
    for state, want in (('ptp_locked', True), ('unsynced', False)):
        c = RigdClient(Settings())
        c.pid, c.mode = 4242, 'preview'
        monkeypatch.setattr(c, '_signal_stop', lambda: None)
        monkeypatch.setattr(c, 'view', lambda st=state: {'raw': {'hesai': {'sync': {'state': st}}}})
        c.start('record', 'run')
        assert c.pending == ('record', 'run') and ('--hesai-was-locked' in c.command('record', 'run')) == want
        assert '--hesai-was-locked' not in c.command('preview')
        c.pid = None
        c.close()


def test_camera_view_off_while_recording_with_show_and_hide(qapp):
    from lynx_recorder.live.camera import CameraView
    v = CameraView(32957407)
    v.resize(320, 180)
    v.show()
    assert not v.show_b.isVisible() and not v.hide_b.isVisible()  # no buttons outside a recording
    v.set_recording(True)
    assert v.paused and v.img is None and v.show_b.isVisible() and not v.hide_b.isVisible()
    v.poll()  # reads nothing while off
    v.grab()  # paints "off while recording" without an image
    v.show_b.click()
    assert not v.paused and not v.show_b.isVisible() and v.hide_b.isVisible()
    v.hide_b.click()
    assert v.paused and v.show_b.isVisible() and not v.hide_b.isVisible()
    v.set_recording(False)
    assert not v.paused and not v.show_b.isVisible() and not v.hide_b.isVisible()
    v.close()


def test_record_leaves_out_an_sbg_that_is_not_plugged_in(qapp, xdg, monkeypatch):
    """What the Streams boxes show is what is recorded: a selected SBG with no port to be on is not opened (no empty
    sbg stream and no unsynced sensor in the session); one that is plugged in is."""
    from lynx_recorder.live import rigd_client as R
    s = Settings()
    s.streams = ['hesai', 'livox_points', 'livox_imu', 'sbg']
    for raw, ports, want in (({}, [], False), ({}, ['ttyUSB0'], True), ({'sbg': {'connected': True}}, [], True)):
        monkeypatch.setattr(R.glob, 'glob', lambda pat, ports=ports: ports)
        c = RigdClient(s)
        c.pid, c.mode = 4242, 'preview'
        monkeypatch.setattr(c, '_signal_stop', lambda: None)
        monkeypatch.setattr(c, 'view', lambda raw=raw: {'raw': raw})
        c.start('record', 'run')
        streams = c.command('record', 'run')
        streams = streams[streams.index('--streams') + 1].split(',')
        assert ('sbg' in streams) == want and 'hesai' in streams, (raw, ports, streams)
        assert 'sbg' in c.command('preview')[c.command('preview').index('--streams') + 1]  # the preview still looks for it
        c.pid = None
        c.close()
