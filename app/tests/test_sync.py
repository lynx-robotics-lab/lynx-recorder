"""Sync screen and system checks: pure functions on sample command output; the screen with no lidars and no rigd."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from types import SimpleNamespace

from PySide6.QtWidgets import QApplication

from lynx_recorder import system_checks as sc
from lynx_recorder.main_window import MainWindow
from lynx_recorder.settings import Settings
from lynx_recorder.sync import screen as S
from lynx_recorder.system import usb

IP_JSON = json.dumps([
    {'ifname': 'lo', 'flags': ['LOOPBACK', 'UP'], 'addr_info': [{'family': 'inet', 'local': '127.0.0.1', 'prefixlen': 8}]},
    {'ifname': 'enp5s0', 'flags': ['BROADCAST', 'UP'], 'addr_info': [
        {'family': 'inet', 'local': '172.19.23.5', 'prefixlen': 24}, {'family': 'inet', 'local': '192.168.1.100', 'prefixlen': 24},
        {'family': 'inet6', 'local': 'fe80::1', 'prefixlen': 64}]},
])
NO_ADDR = json.dumps([{'ifname': 'eth9', 'flags': ['BROADCAST', 'UP'], 'addr_info': []}])


def wait_until(cond, timeout=15.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        QApplication.processEvents()
        time.sleep(0.005)


def test_address_check():
    c = sc.check_address(IP_JSON, '192.168.1.100', 'enp5s0')
    assert c.ok and c.text == 'Rig address 192.168.1.100/24 on enp5s0' and c.cmd is None
    assert sc.addresses('not json') == [] and len(sc.addresses(IP_JSON)) == 3
    nic = sc.guess_nic(NO_ADDR, '192.168.1.100')
    c = sc.check_address(NO_ADDR, '192.168.1.100', nic)
    assert not c.ok and c.cmd == 'sudo ip addr add 192.168.1.100/24 dev eth9'
    assert sc.guess_nic(IP_JSON, '192.168.1.100') == 'enp5s0' and sc.guess_nic('', '1.2.3.4', 'ptpnic') == 'ptpnic'
    assert sc.guess_nic('', '1.2.3.4') == 'enp5s0'


def test_ptp_check():
    procs = sc.parse_pgrep('378043 ptp4l -i enp5s0 -m -S\n11 pgrep -a ptp4l\n')
    assert procs == [{'pid': 378043, 'nic': 'enp5s0', 'software': True}]
    assert sc.check_ptp(procs, True, 'enp5s0').text == 'PTP running (started by the app)'
    out = sc.check_ptp(procs, False, 'enp5s0')
    assert out.ok and out.text == 'PTP running (started outside the app)'
    c = sc.check_ptp(sc.parse_pgrep(''), False, 'enp5s0')
    assert not c.ok and c.text == 'PTP not running' and c.cmd == 'sudo ptp4l -i enp5s0 -m -S'
    assert sc.parse_pgrep('5 /usr/sbin/ptp4l -i eth0')[0]['software'] is False


def test_sndbuf_check():
    ok = sc.check_sndbuf(4 << 20, 8 << 20)
    assert ok == sc.Check(True, 'Tap send buffer 8 MB')  # wmem_max 4 MB: the kernel grants double
    low = sc.check_sndbuf(212992, None)
    assert not low.ok and low.cmd == 'sudo sysctl -w net.core.wmem_max=4194304' and low.fix == ('sysctl', 'wmem', '4194304')
    assert sc.check_sndbuf(134217728, None).text == 'Tap send buffer limit 128 MB'
    stale = sc.check_sndbuf(4 << 20, 425984)  # rigd started before wmem_max was raised
    assert not stale.ok and stale.fix == low.fix and 'wants 4 MB' in stale.text
    assert sc.check_sndbuf(4 << 20, 4 << 20).ok and not sc.check_sndbuf(4 << 20, (4 << 20) - 1).ok
    assert sc.check_sndbuf(2 << 20, None).ok and not sc.check_sndbuf((2 << 20) - 1, None).ok
    assert not sc.check_sndbuf(None, None).ok


def test_rcvbuf_check():
    assert sc.check_rcvbuf(134217728, 33554432) == sc.Check(True, 'Receive buffer 32 MB')  # the real value rigd got
    assert sc.check_rcvbuf(134217728, None).text == 'Receive buffer limit 128 MB'
    low = sc.check_rcvbuf(212992, None)
    assert not low.ok and low.cmd == 'sudo sysctl -w net.core.rmem_max=134217728'
    assert not sc.check_rcvbuf(134217728, 425984).ok  # rigd was clamped (started before rmem_max was raised)
    assert not sc.check_rcvbuf(None, None).ok
    assert sc.check_rcvbuf(8 << 20, None).ok and not sc.check_rcvbuf((8 << 20) - 1, None).ok  # Linux doubles the request: half is enough


def test_lidar_checks():
    assert sc.livox_reachable({'connected': True}, lambda: 1 / 0) is True  # rigd hears it: no ping
    assert sc.livox_reachable(None, lambda: False) is False and sc.livox_reachable({}, lambda: True) is True
    c = sc.check_lidar('Hesai', '192.168.1.201', False, 'curl -m 1 -I http://192.168.1.201/')
    assert not c.ok and c.text == 'Hesai 192.168.1.201 not reachable' and c.cmd.startswith('curl')
    assert sc.check_lidar('Livox', '192.168.1.3', True, 'x') == sc.Check(True, 'Livox 192.168.1.3 reachable', None)


def test_pmc_role_and_subtitle():
    assert sc.parse_pmc_role('sending: GET PORT_DATA_SET\n\tportState            MASTER\n') == 'master'
    assert sc.parse_pmc_role('\tportState SLAVE') == 'slave' and sc.parse_pmc_role('sending: GET PORT_DATA_SET\n') is None
    ptp = {'running': True, 'nic': 'enp5s0', 'software': True, 'role': None}
    assert 'GRANDMASTER' not in S.subtitle(ptp) and 'role unknown' in S.subtitle(ptp)
    assert S.subtitle({**ptp, 'role': 'slave'}).count('GRANDMASTER') == 0
    assert S.subtitle({**ptp, 'role': 'master'}).startswith('PTP GRANDMASTER') and S.subtitle({**ptp, 'running': False}) == 'PTP NOT RUNNING'


def test_http_reachable_ignores_proxy_env(monkeypatch):
    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()

        def log_message(self, *a):
            pass
    srv = HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    monkeypatch.setenv('http_proxy', 'http://127.0.0.1:9')  # a dead proxy must not matter
    assert sc.http_reachable(f'127.0.0.1:{srv.server_port}')
    srv.shutdown()
    srv.server_close()


def test_http_reachable():
    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_error(404)

        def log_message(self, *a):
            pass
    srv = HTTPServer(('127.0.0.1', 0), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    assert sc.http_reachable(f'127.0.0.1:{srv.server_port}')  # an error status still means the sensor answers
    srv.shutdown()
    srv.server_close()
    t = time.monotonic()
    assert not sc.http_reachable(f'127.0.0.1:{srv.server_port}', 0.5) and time.monotonic() - t < 2  # refused, quickly


def test_probe_with_nothing_running(monkeypatch):
    monkeypatch.setattr(sc, 'sh', lambda cmd, timeout=2.0: IP_JSON if cmd[0] == 'ip' else '')
    monkeypatch.setattr(sc, 'http_reachable', lambda ip, timeout=1.0: False)
    monkeypatch.setattr(sc, 'ping', lambda ip: False)
    monkeypatch.setattr(sc, 'read_rmem_max', lambda path=None: 134217728)
    monkeypatch.setattr(sc, 'read_wmem_max', lambda path=None: 4 << 20)
    monkeypatch.setattr(sc, 'usb_scan', lambda: usb.Scan([], []))
    r = sc.probe(SimpleNamespace(nic='', host_ip='192.168.1.100', hesai_ip='192.168.1.201', livox_ip='192.168.1.3'), {})
    ok = [c.ok for c in r['checks']]
    assert ok == [True, False, True, True, False, False] and r['ptp']['running'] is False
    assert r['checks'][1].cmd == 'sudo ptp4l -i enp5s0 -m -S'


def test_frame_skew():
    ms = 1_000_000
    hes = [i * 100 * ms for i in range(120)]  # 12 s at 10 Hz
    liv = [t + 3 * ms for t in hes]
    assert S.frame_skew_ns(hes, liv) == 3 * ms
    liv_old = [t + 3 * ms for t in hes[:5]]  # Livox stopped: the last 10 s have no match within half a frame
    assert S.frame_skew_ns(hes, liv_old) is None
    assert S.frame_skew_ns(hes, [t + 10**12 for t in hes]) is None  # an unsynced Livox (boot time) never matches
    assert S.frame_skew_ns([], liv) is None and S.frame_skew_ns(hes, []) is None
    mixed = [t + (5 if i % 10 < 7 else 1) * ms for i, t in enumerate(hes)]
    assert S.frame_skew_ns(hes, mixed) == 5 * ms  # a median, not a mean
    assert S.frame_skew_ns(hes, [hes[0] - 400 * ms] + [hes[-1] + ms]) == ms  # nearest one, either side, only the last 10 s count


def build(qapp, xdg, monkeypatch, ip_json='[]'):
    monkeypatch.setattr(sc, 'sh', lambda cmd, timeout=2.0: ip_json if cmd[0] == 'ip' else '')
    monkeypatch.setattr(sc, 'http_reachable', lambda ip, timeout=1.0: False)
    monkeypatch.setattr(sc, 'ping', lambda ip: False)
    monkeypatch.setattr(sc, 'read_rmem_max', lambda path=None: 134217728)
    monkeypatch.setattr(sc, 'read_wmem_max', lambda path=None: 4 << 20)
    monkeypatch.setattr(sc, 'usb_scan', lambda: usb.Scan([], []))  # this PC's real serial ports must not add checks
    win = MainWindow(Settings())
    win.go(3)
    return win, win.findChildren(S.SyncScreen)[0]


def test_screen_builds_with_no_rigd_and_no_ptp(qapp, xdg, monkeypatch):
    win, scr = build(qapp, xdg, monkeypatch)
    assert win.rigd.view()['state'] == 'idle'
    wait_until(lambda: scr.res is not None)
    assert scr.sub.text() == 'PTP NOT RUNNING'
    assert scr.h_val.text() == '—' and scr.l_val.text() == '—' and scr.s_val.text() == '—'
    assert 'NOT RUNNING' in scr.h_cap.text()
    texts = [w.text() for w in scr.checks.parentWidget().findChildren(S.QLabel)]
    assert 'PTP not running' in texts and 'sudo ptp4l -i enp5s0 -m -S' in texts
    copy = [b for b in scr.findChildren(S.QPushButton) if b.text() == 'Copy']
    assert len(copy) == 4  # address, ptp, hesai and livox fail; the buffers are fine
    for b in win.findChildren(S.QPushButton):
        if b.text() == 'Copy':
            b.click()
            break
    assert QApplication.clipboard().text()
    for mode in ('Black', 'White'):
        win.build(mode)
        assert win.grab().width() > 0
    win.close()


def test_screen_shows_ptp_when_running(qapp, xdg, monkeypatch):
    monkeypatch.setattr(sc, 'ptp_role', lambda: 'master')
    monkeypatch.setattr(sc, 'sh', lambda cmd, timeout=2.0: IP_JSON if cmd[0] == 'ip' else
                        '378043 ptp4l -i enp5s0 -m -S\n' if cmd[0] == 'pgrep' else '')
    monkeypatch.setattr(sc, 'http_reachable', lambda ip, timeout=1.0: True)
    monkeypatch.setattr(sc, 'ping', lambda ip: True)
    win = MainWindow(Settings())
    win.go(3)
    scr = win.findChildren(S.SyncScreen)[0]
    wait_until(lambda: scr.res is not None)
    assert scr.sub.text() == 'PTP GRANDMASTER' and scr.sub_detail.text() == 'THIS PC   ·   UTC   ·   ptp4l ON enp5s0, SOFTWARE TIMESTAMPS'
    assert 'started outside the app' in ' '.join(w.text() for w in scr.findChildren(S.QLabel))
    win.close()


def test_skew_and_status_from_the_live_pipeline(qapp, xdg, mini_session_files, monkeypatch):
    """rigd replaying the mini pcap: the screen's skew comes from the tap's frames, the offset trace from status."""
    import os
    import shlex
    import signal
    args = ['--replay-pcap', mini_session_files['pcap'], '--replay-correction', mini_session_files['session'] / 'hesai_correction.dat',
            '--rate', 600, '--loop']
    monkeypatch.setenv('LYNX_RIGD_EXTRA_ARGS', shlex.join(str(a) for a in args))
    win, scr = build(qapp, xdg, monkeypatch)
    try:
        win.rigd.start('preview')
        wait_until(lambda: S.frame_skew_ns(scr.hist.hes, scr.hist.liv) is not None)
        assert scr.s_val.text() == '—' and 'NEEDS SYNC' in scr.s_cap.text()  # the replay's Hesai/Livox sync is unknown: no skew
        v = win.rigd.view()
        locked = {'hesai': {'sync': {'state': 'ptp_locked', 'offset_ns': 100}}, 'livox': {'sync': {'state': 'ptp_synced'}}}
        scr.on_view({**v, 'raw': {**v['raw'], **locked}})  # both locked / synced
        assert 0 <= float(scr.s_val.text().split()[0]) < 50 and 'MEDIAN' in scr.s_cap.text()
        scr.on_view({**v, 'raw': {**v['raw'], **locked, 'livox': {'sync': {'state': 'unsynced'}}}})  # Livox on its own clock
        assert scr.s_val.text() == '—' and 'NEEDS SYNC' in scr.s_cap.text()
        scr.on_view({**v, 'pid': v['pid'] + 1})  # another rigd run: the old frame times are dropped
        assert not scr.hist.hes and not scr.hist.liv
        scr.sample()
        win.build('White')  # a rebuild keeps the history on the window
        assert win.findChildren(S.SyncScreen)[0].hist is scr.hist
    finally:
        pid = win.rigd.pid
        win.rigd.stop_sync(5)
        if pid:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        win.close()


def test_serial_latency_check_and_fix():
    port = lambda ms: usb.SerialPort('ttyUSB0', '1-2', 'ftdi_sio', ms)
    assert sc.check_serial_latency(usb.Scan([], [port(None)])) == []  # not FTDI-style: no check
    assert sc.check_serial_latency(usb.Scan([], [port(1)]))[0].ok
    c = sc.check_serial_latency(usb.Scan([], [port(16)]))[0]
    assert not c.ok and c.text.startswith('Serial latency 16 ms on ttyUSB0') and c.fix == ('usb', 'latency', 'ttyUSB0', '1')
