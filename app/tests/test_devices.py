"""Devices screen: IP validation, settings round-trip, tiles with and without rigd, the configure dialog."""

import pytest
from PySide6.QtWidgets import QDialog, QLabel, QPushButton

from lynx_recorder.devices import screen as D
from lynx_recorder.main_window import MainWindow
from lynx_recorder.settings import Settings


def test_ip_validation():
    assert D.valid_ip(' 192.168.1.201 ') == '192.168.1.201'
    for bad in ('', '1.2.3', '1.2.3.4.5', '256.1.1.1', 'a.b.c.d', '::1', '1.2.3.4/24', '01.2.3.4'):
        assert D.valid_ip(bad) is None, bad
    assert D.check_ips('192.168.1.201', '192.168.1.3', '192.168.1.100') == (('192.168.1.201', '192.168.1.3', '192.168.1.100'), None)
    assert 'Livox' in D.check_ips('192.168.1.201', 'x', '192.168.1.100')[1]
    assert 'differ' in D.check_ips('192.168.1.3', '192.168.1.3', '192.168.1.100')[1]


def view(state='idle', mode=None, raw=None, session_dir=None, pid=None):
    return {'state': state, 'mode': mode, 'raw': raw or {}, 'message': '', 'detail': '', 'pid': pid, 'session_dir': session_dir}


def texts(tile):
    return [l.text() for l in tile.findChildren(QLabel)]


def build(qapp, xdg):
    win = MainWindow(Settings())
    return win, win.stack.widget(4)


def test_idle_shows_configured_ips_and_not_connected(qapp, xdg):
    win, scr = build(qapp, xdg)
    s = Settings()
    s.hesai_ip, s.livox_ip, s.host_ip = '10.0.0.2', '10.0.0.3', '10.0.0.1'
    win.settings = scr.settings = s
    scr.on_view(view())
    h, l = (texts(scr.tiles[k]) for k in ('hesai', 'livox'))
    assert 'NOT CONNECTED' in h and '10.0.0.2' in h and 'UDP 2368' in h and 'PTC 9347' in h
    assert 'NOT CONNECTED' in l and '10.0.0.3' in l and '10.0.0.1' in l and 'UDP 56301' in l and 'UDP 56401' in l
    assert h.count('—') == 3 and l.count('—') == 2  # spin, firmware, clock / serial, fw type: nothing known, nothing invented
    add = next(b for b in scr.findChildren(QPushButton) if 'Add sensor' in b.text())
    assert not add.isEnabled() and add.toolTip() == 'More sensor types come in later builds'
    for mode in ('Black', 'White'):
        win.build(mode)
        assert win.grab().width() > 0
    win.close()


def test_tiles_show_rigd_sensor_meta_in_preview_and_record(qapp, xdg):
    win, scr = build(qapp, xdg)
    raw = {'hesai': {'connected': True}, 'livox': {'connected': False},
           'sensors': {'hesai': {'firmware': '4.51', 'spin_code': '2', 'spin_rpm': 600, 'clock_source': '1', 'return_mode': None},
                       'livox': {'serial': '47MDN6D0030771', 'fw_type': 1}}}
    for mode in ('preview', 'record'):
        scr.on_view(view('running', mode, raw, None, 7))
        h, l = (texts(scr.tiles[k]) for k in ('hesai', 'livox'))
        assert '● CONNECTED' in h and '4.51' in h and '600 RPM' in h and 'PTP' in h and 'RETURN' not in h
        assert 'NO DATA' in l and '47MDN6D0030771' in l and '1' in l
    raw['sensors']['hesai'].update(spin_rpm=None, spin_code='3', return_mode='Last')
    scr.on_view(view('running', 'preview', raw, None, 7))
    assert 'CODE 3' in texts(scr.tiles['hesai']) and 'Last' in texts(scr.tiles['hesai'])
    scr.on_view(view())  # nothing running: no value is kept from before
    assert 'NOT CONNECTED' in texts(scr.tiles['hesai']) and '4.51' not in texts(scr.tiles['hesai'])
    win.close()


def test_tile_rebuilds_rows_only_when_they_change(qapp, xdg):
    win, scr = build(qapp, xdg)
    t = scr.tiles['hesai']
    t.set_rows('NO DATA', False, (('A', '1'),))
    first = t.findChildren(QLabel)
    t.set_rows('● CONNECTED', True, [('A', '1')])
    assert t.findChildren(QLabel) == first and t.status.text() == '● CONNECTED'
    t.set_rows('● CONNECTED', True, [('A', '2')])
    assert t.findChildren(QLabel) != first
    win.close()


def test_save_round_trips_and_restarts_only_a_preview(qapp, xdg, monkeypatch):
    win, scr = build(qapp, xdg)
    calls = []
    monkeypatch.setattr(scr.rigd, 'restart_preview', lambda: calls.append(1))
    ips = ('10.1.1.2', '10.1.1.3', '10.1.1.1')
    monkeypatch.setattr(scr.rigd, 'view', lambda: view('running', 'record', pid=5))
    scr.save(ips, restart=True)
    assert not calls  # a recording is never restarted
    assert (Settings().hesai_ip, Settings().livox_ip, Settings().host_ip) == ips  # a fresh Settings reads it back from disk
    assert win.ips_pending_pid == 5 and 'RESTARTS' in scr.pending.text()
    monkeypatch.setattr(scr.rigd, 'view', lambda: view('running', 'preview', pid=6))
    scr.save(ips, restart=True)
    assert calls == [1]
    monkeypatch.setattr(scr.rigd, 'view', lambda: view())
    scr.on_view(view())
    assert scr.pending.text() == ''
    assert 'ip' in str(texts(scr.tiles['hesai'])).lower() and '10.1.1.2' in texts(scr.tiles['hesai'])
    win.close()


def test_dialog(qapp, xdg):
    s = Settings()
    d = D.IpDialog(None, s, can_restart=False)
    assert not hasattr(d, 'now') and d.edits['hesai'].text() == '192.168.1.201'
    assert d.save.isEnabled() and d.values()[0] == ('192.168.1.201', '192.168.1.3', '192.168.1.100')
    d.edits['livox'].setText('999.1.1.1')
    assert not d.save.isEnabled() and 'Livox' in d.err.text()
    d.edits['livox'].setText('192.168.1.4')
    assert d.save.isEnabled() and d.err.text() == ''
    assert any(D.NOTE in l.text() for l in d.findChildren(QLabel)) and any(D.APPLY in l.text() for l in d.findChildren(QLabel))
    d = D.IpDialog(None, s, can_restart=True)
    assert d.now.text() == 'Restart preview now' and d.now.isEnabled()
    d.edits['host'].setText('nope')
    assert not d.now.isEnabled()
    d.edits['host'].setText('192.168.1.100')
    d.now.click()
    assert d.restart and d.result() == QDialog.Accepted


@pytest.mark.parametrize('sid', ['hesai', 'livox'])
def test_configure_button_opens_dialog_on_its_sensor(qapp, xdg, monkeypatch, sid):
    """Regression: QPushButton.clicked(bool) used to land in the lambda's `sid=sid` default and crash the dialog."""
    import sys

    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication

    errors, seen = [], []
    monkeypatch.setattr(sys, 'excepthook', lambda *a: errors.append(a))
    win, scr = build(qapp, xdg)

    def close_dialog():
        d = QApplication.activeModalWidget()
        seen.append((type(d), d.focusWidget() is d.edits[sid]))
        d.reject()
    QTimer.singleShot(0, close_dialog)
    next(b for b in scr.tiles[sid].findChildren(QPushButton) if b.text() == 'Configure').click()
    assert errors == [] and seen == [(D.IpDialog, True)]
    win.close()


def test_sbg_tile_from_rigd_status(qapp, xdg):
    win, scr = build(qapp, xdg)
    scr.on_view(view())
    t = texts(scr.tiles['sbg'])
    assert 'NOT CONNECTED' in t and 'AUTO' in t and not scr.tiles['sbg'].notes.isVisibleTo(scr.tiles['sbg'])
    sbg = {'connected': True, 'port': '/dev/ttyUSB0', 'baud': 921600, 'crc_errors': 0, 'bad_etx': 0, 'latency_timer_ms': 16,
           'rates': {'IMU_SHORT': 10.0},
           'gnss': {'fix': 'NO_SOLUTION', 'sv_used': 0, 'sv_tracked': 8, 'secondary_used': 6, 'secondary_tracked': 14,
                    'heading_status': 'INSUFFICIENT_OBS', 'heading_valid': False, 'cn0_mean': None},
           'health': ['No GNSS fix: 0 satellites used', 'Serial latency 16 ms']}
    scr.on_view(view('running', 'preview', {'sbg': sbg}, None, 7))
    t = texts(scr.tiles['sbg'])
    for want in ('● CONNECTED', '/dev/ttyUSB0', '921600', 'NO FIX', '0 / 8', '6 / 14', 'NOT SOLVED', '—', '0 ERRORS  ·  16 MS LATENCY', '10 HZ'):
        assert want in t, want
    assert scr.tiles['sbg'].notes.text() == '▲  No GNSS fix: 0 satellites used\n▲  Serial latency 16 ms'
    sbg['gnss'].update(heading_valid=True, heading_deg=91.25, heading_acc_deg=0.4, baseline_m=1.02)
    scr.on_view(view('running', 'preview', {'sbg': sbg}, None, 8))
    assert '91.2° ±0.4  ·  1.02 M' in texts(scr.tiles['sbg'])
    win.close()
