"""PTP lifecycle and the Fix buttons, against a fake helper script (pkexec and the real helper are never used)."""
import json
import stat
import time

import pytest
from PySide6.QtWidgets import QApplication, QPushButton

from lynx_recorder import system_checks as sc
from lynx_recorder.main_window import MainWindow
from lynx_recorder.settings import Settings
from lynx_recorder.sync import screen as S
from lynx_recorder.system import helper

FAKE = """#!/usr/bin/env python3
import json, os, sys
a = sys.argv[1:]
open(os.environ['FAKE_LOG'], 'a').write(' '.join(a) + '\\n')
if a[:2] == ['ptp', 'status']:
    print(json.dumps({{'ok': True, 'action': 'ptp status', 'detail': json.load(open(os.environ['FAKE_STATUS']))}}))
elif os.environ.get('FAKE_FAIL'):
    print(json.dumps({{'ok': False, 'action': ' '.join(a[:2]), 'detail': 'boom'}}))
    sys.exit(1)
else:
    print(json.dumps({{'ok': True, 'action': ' '.join(a[:2]), 'detail': 'ok'}}))
"""


class Fake:
    def __init__(self, tmp, monkeypatch):
        self.log, self.stat = tmp / 'calls.log', tmp / 'status.json'
        exe = tmp / 'fake-helper'
        exe.write_text(FAKE.format())
        exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
        self.log.write_text('')
        self.status()
        for k, v in (('LYNX_HELPER', exe), ('FAKE_LOG', self.log), ('FAKE_STATUS', self.stat)):
            monkeypatch.setenv(k, str(v))

    def status(self, active=False, outside=False, role='unknown'):
        self.stat.write_text(json.dumps({'active': active, 'outside': outside, 'role': role}))

    def calls(self, skip_status=False):
        c = self.log.read_text().splitlines()
        return [x for x in c if not (skip_status and x.startswith('ptp status'))]


@pytest.fixture
def fake(tmp_path, monkeypatch):
    return Fake(tmp_path, monkeypatch)


def wait_until(cond, timeout=15.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        QApplication.processEvents()
        time.sleep(0.005)


def window(qapp, xdg, keep=False):
    s = Settings()
    s.nic, s.keep_ptp = 'enpT', keep
    win = MainWindow(s)
    wait_until(lambda: not helper._live)  # the open-time calls are done
    return win


def test_start_on_open_and_stop_on_close(qapp, xdg, fake):
    win = window(qapp, xdg)
    assert fake.calls() == ['ptp status enpT', 'ptp start enpT'] and win.ptp.started and not win.ptp.outside
    win.close()
    assert fake.calls()[-1] == 'ptp stop enpT' and not helper._live


@pytest.mark.parametrize('active,outside', [(True, False), (False, True), (True, True)])
def test_no_start_when_running_and_no_stop(qapp, xdg, fake, active, outside):
    fake.status(active=active, outside=outside)
    win = window(qapp, xdg)
    assert fake.calls() == ['ptp status enpT'] and not win.ptp.started and win.ptp.outside == outside
    win.close()
    assert fake.calls() == ['ptp status enpT']  # never stops what it did not start


def test_keep_ptp_setting_skips_stop(qapp, xdg, fake):
    win = window(qapp, xdg, keep=True)
    assert win.ptp.started
    win.close()
    assert fake.calls() == ['ptp status enpT', 'ptp start enpT']


@pytest.mark.parametrize('choice,stops', [('keep', False), ('stop', True)])
def test_background_recording_keeps_ptp(qapp, xdg, fake, monkeypatch, choice, stops):
    win = window(qapp, xdg)
    v = win.rigd.view()
    monkeypatch.setattr(win.rigd, 'view', lambda: {**v, 'mode': 'record'})
    monkeypatch.setattr(win, 'ask_quit', lambda: choice)
    monkeypatch.setattr(win.rigd, 'stop_sync', lambda *a: None)
    win.close()
    assert (fake.calls()[-1] == 'ptp stop enpT') is stops


def test_cancelled_close_keeps_ptp_running(qapp, xdg, fake, monkeypatch):
    win = window(qapp, xdg)
    v = win.rigd.view()
    monkeypatch.setattr(win.rigd, 'view', lambda: {**v, 'mode': 'record'})
    monkeypatch.setattr(win, 'ask_quit', lambda: 'cancel')
    assert not win.close()
    assert fake.calls() == ['ptp status enpT', 'ptp start enpT'] and win.ptp.started
    monkeypatch.setattr(win, 'ask_quit', lambda: 'keep')
    win.close()


def test_nic_from_setting_then_file_then_host_ip(xdg, monkeypatch, tmp_path):
    ip = json.dumps([{'ifname': 'eth7', 'flags': ['UP'], 'addr_info': [{'family': 'inet', 'local': '192.168.1.100', 'prefixlen': 24}]}])
    s = Settings()
    assert sc.rig_nic(s, ip) == 'eth7'
    f = tmp_path / 'rig-nic'
    f.write_text('enp5s0\n')
    monkeypatch.setattr(sc, 'RIG_NIC_FILE', str(f))
    assert sc.rig_nic(s, ip) == 'enp5s0'
    s.nic = 'wired0'
    assert sc.rig_nic(s, ip) == 'wired0'


def test_subtitle_role_from_the_helper(qapp, xdg, fake, monkeypatch):
    monkeypatch.setattr(sc, 'sh', lambda cmd, timeout=2.0: '378043 ptp4l -i enpT -m -S\n' if cmd[0] == 'pgrep' else '[]')
    monkeypatch.setattr(sc, 'http_reachable', lambda ip, timeout=1.0: False)
    monkeypatch.setattr(sc, 'ping', lambda ip: False)
    fake.status(active=True, role='SLAVE')
    win = window(qapp, xdg)
    scr = win.findChildren(S.SyncScreen)[0]
    wait_until(lambda: scr.res is not None)
    scr.show_role()
    assert 'GRANDMASTER' not in scr.sub.text()
    fake.status(active=True, role='MASTER')
    win.ptp.role = 'MASTER'
    scr.show_role()
    assert scr.sub.text().startswith('PTP GRANDMASTER')
    win.close()


def failing_checks(monkeypatch):
    monkeypatch.setattr(sc, 'sh', lambda cmd, timeout=2.0: '[]')
    monkeypatch.setattr(sc, 'http_reachable', lambda ip, timeout=1.0: False)
    monkeypatch.setattr(sc, 'ping', lambda ip: False)
    monkeypatch.setattr(sc, 'read_rmem_max', lambda path=None: 212992)
    monkeypatch.setattr(sc, 'read_wmem_max', lambda path=None: 212992)
    n = []
    real = sc.probe
    monkeypatch.setattr(sc, 'probe', lambda *a: n.append(1) or real(*a))
    return n


def test_fix_buttons_call_the_helper_and_recheck(qapp, xdg, fake, monkeypatch):
    probes = failing_checks(monkeypatch)
    fake.status(active=True)  # open-time: nothing to start
    win = window(qapp, xdg)
    win.go(3)
    scr = win.findChildren(S.SyncScreen)[0]
    wait_until(lambda: scr.res is not None and not scr.busy)

    def buttons():  # the live rows only (replaced rows wait for deleteLater)
        return [b for i in range(scr.checks.count()) for b in scr.checks.itemAt(i).widget().findChildren(QPushButton) if b.text() == 'Fix']
    assert len(buttons()) == 4  # address, ptp, receive and tap send buffer (the lidars have no fix)
    want = ['net ensure enpT 192.168.1.100/24', 'ptp start enpT', 'sysctl rmem 134217728', 'sysctl wmem 4194304']
    for i, w in enumerate(want):
        n = len(probes)
        buttons()[i].click()  # (the faked checks keep failing, so every Fix stays)
        assert scr.hist.fixing and any(not b.isEnabled() for b in scr.findChildren(QPushButton, 'fixing'))  # the spinner button
        wait_until(lambda: w in fake.calls(skip_status=True) and not scr.hist.fixing)
        wait_until(lambda: len(probes) > n and not scr.busy)  # the checks ran again
        assert fake.calls(skip_status=True)[-1] == w
        assert len(buttons()) == 4  # the (faked) checks still fail: every button is back
    assert win.ptp.started  # the ptp Fix started it, so closing stops it
    win.close()
    assert fake.calls()[-1] == 'ptp stop enpT'


def test_fix_failure_is_shown(qapp, xdg, fake, monkeypatch):
    failing_checks(monkeypatch)
    fake.status(active=True)
    monkeypatch.setenv('FAKE_FAIL', '1')
    win = window(qapp, xdg)
    win.go(3)
    scr = win.findChildren(S.SyncScreen)[0]
    wait_until(lambda: scr.res is not None and not scr.busy)
    next(b for b in scr.findChildren(QPushButton) if b.text() == 'Fix').click()
    wait_until(lambda: scr.hist.fix_err)
    assert 'Fix failed: boom' in ' '.join(w.text() for w in scr.findChildren(S.QLabel))
    win.close()


def test_helper_missing_keeps_copy_and_says_how_to_install(qapp, xdg, monkeypatch):
    failing_checks(monkeypatch)  # no fake helper: LYNX_HELPER is unset
    assert not helper.installed()
    got = []
    helper.run(['ptp', 'status', 'x'], got.append)
    assert got == [{'ok': False, 'missing': True, 'detail': helper.NOT_INSTALLED}]
    win = window(qapp, xdg)
    win.go(3)
    scr = win.findChildren(S.SyncScreen)[0]
    wait_until(lambda: scr.res is not None)
    live = [scr.checks.itemAt(i).widget() for i in range(scr.checks.count())]  # (replaced rows wait for deleteLater)
    assert not [b for w in live for b in w.findChildren(QPushButton) if b.text() == 'Fix']
    assert len([b for w in live for b in w.findChildren(QPushButton) if b.text() == 'Copy']) == 6  # address, ptp, rcvbuf, sndbuf, both lidars
    texts = [lab.text() for w in live for lab in w.findChildren(S.QLabel)]
    assert texts.count(helper.NOT_INSTALLED) == 4  # the four with a helper fix
    win.close()



def test_denied_pkexec_stops_background_role_polls(monkeypatch):
    """A pkexec 126/127 (not yet in the group: no re-login since install) must not re-prompt every few seconds."""
    from lynx_recorder.system import helper
    calls = []
    monkeypatch.setattr(helper, 'installed', lambda: True)
    monkeypatch.setattr(helper, 'run', lambda args, done=None: calls.append(args))
    monkeypatch.setattr(helper, 'denied', True)
    p = helper.Ptp.__new__(helper.Ptp)
    p._asking = False
    p.refresh_role(lambda: None)
    assert calls == []
