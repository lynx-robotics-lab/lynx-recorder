"""Devices screen: one tile per sensor (configured IPs, ports, and what rigd reports), IP configuration dialog.

The IPs are the ones rigd gets at its next start (`RigdClient.command`), so the tiles always show the *configured*
values; connection state and what each sensor reports (firmware, spin, clock, Livox serial and fw_type) come from rigd's
status line (`sensors`), in preview and recording alike; unknown values read `—`, never a guess.
"""
import ipaddress

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QDialog, QFrame, QGridLayout, QLineEdit, QPushButton, QWidget

from ..theme import T
from ..widgets import H, L, V, panel

NOTE = 'Livox install attitude is reset to zero on connect; mounting offsets live in calibration.'
APPLY = 'Changed addresses apply the next time rigd starts.'
# ClockSource code -> label. Only the code seen on this rig is mapped; others show as codes, never guessed.
CLOCK = {'1': 'PTP'}
LATER = (('Stereo / depth camera', 'CAMERA  ·  LATER BUILD', (('TIMING', 'HOST-STAMPED'), ('E.G.', 'ZED, REALSENSE'))),)
FIX = {'NO_SOLUTION': 'NO FIX', 'SINGLE': '3D FIX', 'PSRDIFF': 'DGNSS', 'RTK_FLOAT': 'RTK FLOAT', 'RTK_INT': 'RTK FIXED'}


def valid_ip(s):
    """The IPv4 address in `s` (surrounding spaces ignored), or None."""
    try:
        return str(ipaddress.IPv4Address(s.strip()))
    except ValueError:
        return None


def check_ips(hesai, livox, host):
    """(normalised (hesai, livox, host), None) or (None, the first problem in words)."""
    out = []
    for name, s in (('Hesai', hesai), ('Livox', livox), ('Host', host)):
        ip = valid_ip(s)
        if ip is None:
            return None, f'{name} address is not a valid IPv4 address'
        out.append(ip)
    if len(set(out)) < 3:
        return None, 'Hesai, Livox and Host addresses must all differ'
    return tuple(out), None


def dash(v, fmt='{}'):
    return '—' if v is None else fmt.format(v)


def sbg_rows(st):
    """Rows and health warnings of the SBG tile from rigd's `sbg` status (None: not running). Nothing known reads `—`."""
    st = st or {}
    g = st.get('gnss') or {}
    fix = g.get('fix')
    heading = (f"{g['heading_deg']:.1f}° ±{g.get('heading_acc_deg') or 0:.1f}" if g.get('heading_valid') and g.get('heading_deg') is not None
               else 'NOT SOLVED' if g.get('heading_status') else '—')
    if g.get('baseline_m') is not None:
        heading += f"  ·  {g['baseline_m']:.2f} M"
    errs = None if 'crc_errors' not in st else (st.get('crc_errors') or 0) + (st.get('bad_etx') or 0)
    lat = st.get('latency_timer_ms')
    link = '—' if errs is None else f"{errs} ERRORS" + ('' if lat is None else f"  ·  {lat} MS LATENCY")
    imu = (st.get('rates') or {}).get('IMU_SHORT')
    rows = [('PORT', st.get('port') or 'AUTO'), ('BAUD', dash(st.get('baud'))),
            ('FIX', '—' if fix is None else FIX.get(fix, fix.replace('_', ' '))),
            ('SATS USED / TRACKED', f"{dash(g.get('sv_used'))} / {dash(g.get('sv_tracked'))}"),
            ('2ND ANTENNA', f"{dash(g.get('secondary_used'))} / {dash(g.get('secondary_tracked'))}"),
            ('HEADING', heading), ('MEAN C/N0', dash(g.get('cn0_mean'), '{:.0f} DB-HZ')),
            ('LINK', link), ('IMU', dash(imu, '{:.0f} HZ'))]
    return rows, list(st.get('health') or [])


def tile_info(sid, view, settings):
    """(status text, is connected, [(label, value)]) for sensor `sid` ('hesai', 'livox' or 'sbg')."""
    raw = view['raw'] or {}
    st = raw.get(sid) if view['state'] == 'running' else None
    status = '● CONNECTED' if st and st.get('connected') else 'NO DATA' if st else 'NOT CONNECTED'
    m = (raw.get('sensors') or {}).get(sid) or {} if st else {}
    if sid == 'sbg':
        return status, status.startswith('●'), sbg_rows(st)[0]
    if sid == 'hesai':
        spin, clock = m.get('spin_code'), m.get('clock_source')
        rpm = m.get('spin_rpm')
        rows = [('IP', settings.hesai_ip), ('DATA', 'UDP 2368'), ('CONTROL', 'PTC 9347'),
                ('SPIN', f'{rpm} RPM' if rpm else '—' if spin is None else f'CODE {spin}'), ('FIRMWARE', m.get('firmware') or '—'),
                ('CLOCK', '—' if clock is None else CLOCK.get(str(clock), f'CODE {clock}'))]
        if m.get('return_mode') is not None:
            rows.append(('RETURN', str(m['return_mode'])))
    else:
        fw = m.get('fw_type')
        rows = [('IP', settings.livox_ip), ('HOST', settings.host_ip), ('POINTS', 'UDP 56301'), ('IMU', 'UDP 56401'),
                ('SERIAL', m.get('serial') or '—'), ('FW TYPE', '—' if fw is None else str(fw))]
    return status, status.startswith('●'), rows


class IpDialog(QDialog):
    """Edits the three rig addresses; Save is enabled only for a valid, distinct set. `restart` is set when the user
    chose to restart the preview (offered only while a preview runs, never during a recording)."""

    def __init__(self, parent, settings, can_restart, focus='hesai'):
        super().__init__(parent)
        self.setObjectName('root')
        self.setWindowTitle('Configure sensors')
        self.setMinimumWidth(460)
        self.restart = False
        self.edits = {k: QLineEdit(v) for k, v in (('hesai', settings.hesai_ip), ('livox', settings.livox_ip), ('host', settings.host_ip))}
        self.err = L('', 'meta', color=T['warn'])
        self.save = QPushButton('Save')
        self.save.setObjectName('primary')
        self.save.clicked.connect(self.accept)
        cancel = QPushButton('Cancel')
        cancel.setObjectName('outline')
        cancel.clicked.connect(self.reject)
        btns = [None, cancel, self.save]
        if can_restart:
            self.now = QPushButton('Restart preview now')
            self.now.setObjectName('outline')
            self.now.clicked.connect(self.restart_now)
            btns.append(self.now)
        grid = QGridLayout()
        for i, (k, label) in enumerate((('hesai', 'Hesai Pandar40P IP'), ('livox', 'Livox Mid-360 IP'), ('host', 'Host IP (this PC)'))):
            grid.addWidget(L(label, 'meta'), i, 0)
            grid.addWidget(self.edits[k], i, 1)
            self.edits[k].textChanged.connect(self.check)
        grid.setColumnStretch(1, 1)
        self.setLayout(V(L('Sensor addresses', 'h'), grid, self.err, L(NOTE, 'body', wrap=True), L(APPLY, 'body', wrap=True), H(*btns),
                         spacing=12, margins=(24, 22, 24, 20)))
        self.edits[focus].setFocus()
        self.check()

    def values(self):
        return check_ips(*(self.edits[k].text() for k in ('hesai', 'livox', 'host')))

    def check(self):
        ips, err = self.values()
        self.err.setText(err or '')
        for b in (self.save, getattr(self, 'now', None)):
            if b:
                b.setEnabled(ips is not None)

    def restart_now(self):
        self.restart = True
        self.accept()


class DevicesScreen(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win, self.rigd, self.settings = win, win.rigd, win.settings
        self.tiles = {}
        grid = QGridLayout()
        grid.setSpacing(1)
        for i, (sid, name, sub) in enumerate((('hesai', 'Hesai Pandar40P', 'LIDAR  ·  BUILT-IN DRIVER'),
                                              ('livox', 'Livox Mid-360', 'LIDAR + IMU  ·  BUILT-IN DRIVER'))):
            self.tiles[sid] = t = Tile(name, sub, lambda _checked=False, sid=sid: self.configure(sid))  # clicked(bool) must not land in sid
            grid.addWidget(t, 0, i)
        self.tiles['sbg'] = t = Tile('SBG Ellipse-D', 'DGNSS / INS  ·  BUILT-IN DRIVER', None)  # port and baud are found by rigd
        t.findChild(QPushButton).hide()  # nothing to configure: rigd finds the port and baud
        grid.addWidget(t, 1, 0)
        for i, (name, sub, kvs) in enumerate(LATER, 3):
            t = Tile(name, sub, None)
            t.set_rows('NOT AVAILABLE', False, kvs)
            t.setEnabled(False)
            grid.addWidget(t, i // 2, i % 2)
        add = QPushButton('  Add sensor')
        add.setObjectName('primary')
        add.setEnabled(False)
        add.setToolTip('More sensor types come in later builds')
        self.pending = L('', 'status', color=T['warn'])
        self.setLayout(H(panel(V(H(L('Sensors on this rig', 'h'), self.pending, None, add), grid, None, spacing=16), None, (24, 22, 24, 22)),
                         spacing=0, margins=(0, 0, 0, 0)))
        self.rigd.changed.connect(self.on_view)
        self.on_view(self.rigd.view())

    def on_view(self, v):
        for sid, t in self.tiles.items():
            t.set_rows(*tile_info(sid, v, self.settings))
        self.tiles['sbg'].set_notes(sbg_rows(v['raw'].get('sbg') if v['state'] == 'running' else None)[1])
        stale = v['pid'] is not None and v['pid'] == getattr(self.win, 'ips_pending_pid', None)
        self.pending.setText('NEW ADDRESSES APPLY WHEN RIGD RESTARTS' if stale else '')

    def configure(self, sid='hesai'):
        v = self.rigd.view()
        d = IpDialog(self, self.settings, v['mode'] == 'preview' and v['state'] == 'running', sid)
        if d.exec() == QDialog.Accepted:
            self.save(d.values()[0], d.restart)

    def save(self, ips, restart=False):
        """Store the addresses; with `restart`, bounce a running preview so they apply now."""
        s, v = self.settings, self.rigd.view()
        if ips != (s.hesai_ip, s.livox_ip, s.host_ip):
            s.hesai_ip, s.livox_ip, s.host_ip = ips
            self.win.ips_pending_pid = v['pid']
        if restart and v['mode'] == 'preview' and v['state'] == 'running':  # never a recording
            self.rigd.restart_preview()
        self.on_view(self.rigd.view())


class Tile(QFrame):
    def __init__(self, name, sub, on_configure):
        super().__init__()
        self.setObjectName('tile')
        self.setMinimumHeight(230)
        self.shown = None
        self.status = L('', 'meta')
        self.rows = V(spacing=6)
        cfg = QPushButton('Configure')
        cfg.setObjectName('outline')
        if on_configure:
            cfg.clicked.connect(on_configure)
        self.notes = L('', 'meta', wrap=True, color=T['warn'])  # health warnings, one per line
        self.notes.setTextFormat(Qt.PlainText)
        self.notes.hide()
        v = V(H(L(name, 'h'), None, self.status), L(sub, 'meta'), spacing=6, margins=(20, 18, 20, 18))
        v.addSpacing(10)
        v.addLayout(self.rows)
        v.addSpacing(4)
        v.addWidget(self.notes)
        v.addStretch(1)
        v.addLayout(H(None, cfg))
        self.setLayout(v)

    def set_notes(self, lines):
        self.notes.setText('\n'.join(f'▲  {s}' for s in lines))
        self.notes.setVisible(bool(lines))

    def set_rows(self, status, live, kvs):
        self.status.setText(status)
        self.status.setObjectName('status' if live else 'meta')
        self.status.setStyle(self.status.style())  # re-polish: the role (and so its colour) changed
        kvs = tuple(kvs)
        if kvs == self.shown:  # status arrives every 500 ms: rebuild the rows only when they changed
            return
        self.shown = kvs
        while self.rows.count():
            it = self.rows.takeAt(0)
            lay = it.layout()
            for w in [lay.itemAt(i).widget() for i in range(lay.count())]:
                if w:
                    w.setParent(None)  # off the tile now: deleteLater alone leaves it painted until the event loop runs
                    w.deleteLater()
            lay.deleteLater()
        for k, val in kvs:
            self.rows.addLayout(H(L(k, 'meta'), None, L(val, 'metaw')))
