"""Devices screen: one tile per sensor (configured IPs, ports, and what rigd reports), IP configuration dialog.

The IPs are the ones rigd gets at its next start (`RigdClient.command`), so the tiles always show the *configured*
values; connection state and what each sensor reports (firmware, spin, clock, Livox serial and fw_type) come from rigd's
status line (`sensors`), in preview and recording alike; unknown values read `—`, never a guess.

ZED 2i tiles: one per camera found on USB, listed by the SDK, configured, or run by rigd. Finding them runs the SDK's
device list through the system python (`zed.probe`, 1-2 s) on a worker thread, at the first show and on Refresh; while a
camera is open (rigd's preview) the SDK does not list it, so USB (`system.usb`), the settings and rigd's `zed` status
fill in. Live figures come from rigd's `zed` status.
"""
import ipaddress
import json
import sys
import threading

from PySide6.QtCore import QObject, QProcess, Qt, Signal
from PySide6.QtWidgets import QCheckBox, QComboBox, QDialog, QFrame, QGridLayout, QLineEdit, QMessageBox, QPushButton, QScrollArea, QWidget

from ..settings import app_dir, zed_streams
from ..system import helper, usb
from ..theme import T
from ..widgets import H, L, V, panel
from ..zed import probe
from ..zed.capture import zed_video_in_use

NOTE = 'Livox install attitude is reset to zero on connect; mounting offsets live in calibration.'
APPLY = 'Changed addresses apply the next time rigd starts.'
# ClockSource code -> label. Only the code seen on this rig is mapped; others show as codes, never guessed.
CLOCK = {'1': 'PTP'}
NO_SDK = 'ZED SDK not installed — install the ZED SDK for Ubuntu 22.04/24.04 from stereolabs.com'
DEFAULT_MODE = ('HD720', 30)
ZED_STATE = {'running': '● STREAMING', 'opening': 'OPENING', 'starting': 'STARTING', 'stale': 'NOT RESPONDING', 'failed': 'FAILED',
             'stopped': 'STOPPED'}
SBG_APPLY = ("This writes the SBG's flash: IMU output 200 Hz, quaternion 50 Hz. The SBG then reboots (about 10 s).\n\n"
             'A running preview is stopped during it and restarted after.')
SBG_DEFAULT = ('/dev/ttyUSB0', 921600)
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


NOT_PINNED = 'Not pinned: pin it so other serial devices are never probed'


def sbg_pin_target(st):
    """(tty, USB serial) of the connected, not yet pinned SBG that can be pinned, else None."""
    st = st or {}
    tty = (st.get('port') or '').rpartition('/')[2]
    serial = (st.get('adapter') or {}).get('serial')
    if st.get('connected') and not st.get('pinned') and serial and helper.SERIAL_TTY.fullmatch(tty):
        return tty, serial
    return None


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
    port = st.get('port') or 'AUTO'
    if st.get('pinned'):
        port += f" (pinned to {(st.get('adapter') or {}).get('serial') or '?'})"
    rows = [('PORT', port), ('BAUD', dash(st.get('baud'))),
            ('FIX', '—' if fix is None else FIX.get(fix, fix.replace('_', ' '))),
            ('SATS USED / TRACKED', f"{dash(g.get('sv_used'))} / {dash(g.get('sv_tracked'))}"),
            ('2ND ANTENNA', f"{dash(g.get('secondary_used'))} / {dash(g.get('secondary_tracked'))}"),
            ('HEADING', heading), ('MEAN C/N0', dash(g.get('cn0_mean'), '{:.0f} DB-HZ')),
            ('LINK', link), ('IMU', dash(imu, '{:.0f} HZ'))]
    return rows, list(st.get('health') or []) + ([NOT_PINNED] if st.get('connected') and not st.get('pinned') else [])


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


def scan_cameras():
    """{'sdk': pyzed found, 'cameras': SDK device list, 'usb': usb.Scan, 'error': str or None}. Slow: off the UI thread."""
    out = {'sdk': False, 'cameras': [], 'usb': usb.Scan([], []), 'error': None}
    try:
        out['usb'] = usb.scan()
        py = probe.find_python()
        out['sdk'] = py is not None
        # The SDK's device list makes an open camera drop frames (2 per scan, measured): not while one streams.
        out['cameras'] = (probe.list_cameras(py) or []) if py and not zed_video_in_use() else []
    except Exception as e:  # noqa: BLE001 - shown on the tile, the rest of the app keeps working
        out['error'] = f'{type(e).__name__}: {e}'
    return out


def zed_serials(scan, view, settings):
    """Every camera to show a tile for, as ints in a stable order: configured first, then found."""
    found = [c['serial'] for c in settings.cameras]
    found += [int(c['serial']) for c in (scan or {}).get('cameras') or [] if int(c['serial']) > 0]  # an open camera lists as S/N 0
    found += [int(usb.unit_serial(u)) for u in usb.zed_units(((scan or {}).get('usb') or usb.Scan([], [])).devices) if usb.unit_serial(u).isdigit()]
    found += [int(s) for s in ((view['raw'] or {}).get('zed') or {}) if str(s).isdigit()] if view['state'] == 'running' else []
    return list(dict.fromkeys(found))


def store_zed(s, rigd, serial, resolution, fps, enabled=True):
    """Store camera `serial` in settings `s`; enabling it selects its streams. A running preview restarts to apply it
    (never a recording). The Devices tile's dialog and the Cameras viewer's pickers both land here."""
    was = s.camera(serial)
    cams = [c for c in s.cameras if c['serial'] != serial] + [{'serial': serial, 'resolution': resolution, 'fps': fps, 'enabled': enabled}]
    s.cameras = sorted(cams, key=lambda c: c['serial'])
    names = [n for n in s.streams if n not in zed_streams(serial)]
    if enabled:
        names += zed_streams(serial)
    s.streams = names
    if was != s.camera(serial) and rigd.view()['mode'] == 'preview':
        rigd.restart_preview()


def zed_tile_info(serial, scan, view, settings):
    """(status, is live, [(label, value)], [warnings]) of the tile of camera `serial`. `scan` None: not scanned yet."""
    scan = scan or {}
    st = ((view['raw'] or {}).get('zed') or {}).get(str(serial)) if view['state'] == 'running' else None
    cam = settings.camera(serial)
    mode = (cam['resolution'], cam['fps']) if cam else DEFAULT_MODE
    sdk = next((c for c in scan.get('cameras') or [] if int(c['serial']) == serial), None)
    devs = (scan.get('usb') or usb.Scan([], [])).devices
    unit = next((u for u in usb.zed_units(devs) if usb.unit_serial(u) == str(serial)), None)
    notes = []
    if st:
        status = ZED_STATE.get(st.get('state'), str(st.get('state')).upper())
        if st.get('error') or st.get('last_exit'):
            notes.append(str(st.get('error') or st.get('last_exit')))
    elif unit or sdk:
        status = 'CONNECTED' if not cam or not cam['enabled'] else 'CONNECTED  ·  NOT RUNNING'
    else:
        status = 'SEARCHING…' if not scan else 'NOT CONNECTED'
    speed = max((d.speed or 0 for d in unit), default=0) if unit else st.get('link_mbps') if st else None
    link = '—' if not speed else f'USB 3  ·  {speed / 1000:g} GB/S' if speed >= usb.USB3_SPEED else f'USB 2  ·  {speed:g} MB/S'
    model = (st or {}).get('model') or (sdk or {}).get('model', '').replace('MODEL.', '').replace('ZED2i', 'ZED 2i') or '—'
    rows = [('MODEL / FIRMWARE', f"{model}  /  {dash((st or {}).get('fw'))}"), ('LINK', link)]
    if unit:
        ctrl = unit[0].controller
        mine = {d.path for d in unit}
        shared = [d for d in usb.neighbours(devs, unit[0]) if d.path not in mine and d.dev_class != '09'
                  and not any(d.path.startswith(m + '/') or m.startswith(d.path + '/') for m in mine)]
        names = list(dict.fromkeys(d.product_name or f'{d.vendor}:{d.product}' for d in shared))
        names = ', '.join(names[:2]) + (f'  +{len(names) - 2}' if len(names) > 2 else '')
        modes = {str(c['serial']): (c['resolution'], c['fps']) for c in settings.cameras if c['enabled']}
        modes.setdefault(str(serial), mode)
        load = usb.controller_load(devs, modes).get(ctrl, 0.0)
        rows += [('CONTROLLER / LOAD', f'{ctrl or "—"}  /  {load:.0f} OF ~{usb.USB3_BUDGET_MBPS:.0f} MB/S'),
                 ('SHARED WITH', names or 'NOTHING')]
        notes += [w for w in usb.warnings(scan['usb'], modes) if str(serial) in w]
    rows.append(('MODE', f'{mode[0]} @ {mode[1]} FPS' + ('' if cam and cam['enabled'] else '  ·  NOT ENABLED')))
    if st and st.get('state') == 'running':
        temp = (st.get('temperature_c') or {}).get('imu')
        exp = st.get('exposure_us')
        rows += [('FPS / DROPPED', f"{st.get('fps') or 0:.1f}  /  {st.get('dropped') or 0}"),
                 ('IMU / TEMP', f"{st.get('imu_hz') or 0:.0f} HZ  /  {dash(temp, '{:.1f} °C')}"),
                 ('EXPOSURE', '—' if exp is None else f"{exp / 1000:.1f} MS  ·  GAIN {dash(st.get('gain'))}")]
    if scan and not scan.get('sdk'):
        notes.insert(0, NO_SDK)
    if scan.get('error'):
        notes.append(f"camera scan failed: {scan['error']}")
    return status, bool(st and st.get('state') == 'running'), rows, notes


class ZedDialog(QDialog):
    """Resolution and fps (only the ZED 2i's supported pairs) and whether the camera runs with rigd."""

    def __init__(self, parent, serial, cam):
        super().__init__(parent)
        self.setObjectName('root')
        self.setWindowTitle(f'Configure ZED 2i {serial}')
        self.setMinimumWidth(420)
        cam = cam or {'resolution': DEFAULT_MODE[0], 'fps': DEFAULT_MODE[1], 'enabled': True}
        self.res, self.fps = QComboBox(), QComboBox()
        self.res.addItems(list(usb.ZED2I_MODES))
        self.res.currentTextChanged.connect(self.fill_fps)
        self.res.setCurrentText(cam['resolution'])
        self.fill_fps(cam['resolution'], cam['fps'])
        self.enabled = QCheckBox('Run this camera (preview and recording)')
        self.enabled.setChecked(cam['enabled'])
        self.budget = L('', 'meta')
        for w in (self.res, self.fps):
            w.currentTextChanged.connect(self.show_budget)
        save, cancel = QPushButton('Save'), QPushButton('Cancel')
        save.setObjectName('primary')
        cancel.setObjectName('outline')
        save.clicked.connect(self.accept)
        cancel.clicked.connect(self.reject)
        grid = QGridLayout()
        for i, (label, w) in enumerate((('Resolution', self.res), ('Frame rate (fps)', self.fps))):
            grid.addWidget(L(label, 'meta'), i, 0)
            grid.addWidget(w, i, 1)
        grid.setColumnStretch(1, 1)
        self.setLayout(V(L(f'ZED 2i  {serial}', 'h'), grid, self.budget, self.enabled,
                         L('A running preview restarts to apply it; a recording is never touched.', 'body', wrap=True),
                         H(None, cancel, save), spacing=12, margins=(24, 22, 24, 20)))
        self.show_budget()

    def fill_fps(self, res, want=None):
        cur = want or (int(self.fps.currentText()) if self.fps.currentText() else None)
        allowed = usb.ZED2I_MODES[res][2]
        self.fps.blockSignals(True)
        self.fps.clear()
        self.fps.addItems([str(f) for f in allowed])
        self.fps.setCurrentText(str(cur if cur in allowed else 30 if 30 in allowed else allowed[-1]))
        self.fps.blockSignals(False)

    def show_budget(self, *_):
        r, f = self.values()[:2]
        w, h, _ = usb.ZED2I_MODES[r]
        self.budget.setText(f'NEEDS ABOUT {usb.zed_budget_mbps(w, h, f):.0f} MB/S OF ~{usb.USB3_BUDGET_MBPS:.0f} MB/S PER USB 3 CONTROLLER')

    def values(self):
        return self.res.currentText(), int(self.fps.currentText()), self.enabled.isChecked()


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


def sbg_apply_command(port, baud):
    """(program, args) of the one-time SBG save (`sbg_config`), run with this app's python."""
    return sys.executable, ['-m', 'lynx_recorder.sbg_config', port, str(baud)]


def sbg_result(out):
    """The line to show from `sbg_config`'s output (its last JSON line), or what went wrong."""
    for line in reversed(out.strip().splitlines()):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if isinstance(r, dict):
            return ('SAVED  ·  ' if r.get('ok') else 'FAILED  ·  ') + str(r.get('detail') or '')
    return 'FAILED  ·  ' + (out.strip().splitlines() or ['no output'])[-1]


class SbgSave(QObject):
    """The one-time SBG save (sbg_config: IMU 200 Hz / quaternion 50 Hz to flash). rigd holds the port, so a preview is
    stopped first (and rigd held off) and restarted after; never during a recording. Owned by the window, child of the
    RigdClient, so rebuilding the Devices screen mid-save neither kills it nor leaves rigd held."""

    def __init__(self, rigd):
        super().__init__(rigd)
        self.rigd, self.port, self.job, self.resume, self.msg, self.proc = rigd, SBG_DEFAULT, None, False, '', None
        rigd.changed.connect(self.on_view)

    def on_view(self, v):
        sbg = v['raw'].get('sbg') if v['state'] == 'running' else None
        if sbg and sbg.get('port') and sbg.get('baud'):
            self.port = (sbg['port'], int(sbg['baud']))
        if self.job == 'waiting' and v['pid'] is None:  # rigd has let go of the port
            self.run()

    def start(self):
        v = self.rigd.view()
        self.resume = v['pid'] is not None and v['mode'] == 'preview'
        self.job, self.msg = 'waiting', 'SAVING TO DEVICE…'
        self.rigd.hold = 'the SBG settings are being saved (about 20 s)'  # before the stop: nothing may grab the port meanwhile
        if v['pid'] is not None:
            self.rigd.stop(False)  # on_view runs the save once rigd is gone
        self.rigd.changed.emit(self.rigd.view())

    def run(self):
        self.job = 'running'
        self.proc = p = QProcess(self)
        p.setWorkingDirectory(app_dir())
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.finished.connect(lambda *_: self.done(sbg_result(bytes(p.readAll()).decode(errors='replace'))))
        p.errorOccurred.connect(lambda e: e == QProcess.FailedToStart and self.done(f'FAILED  ·  cannot start: {p.errorString()}'))
        p.start(*sbg_apply_command(*self.port))

    def done(self, msg):
        self.job, self.msg, self.proc = None, msg, None
        self.rigd.hold = ''
        if self.resume:
            self.resume = False
            self.rigd.start('preview')
        self.rigd.changed.emit(self.rigd.view())


class _Scanned(QObject):
    done = Signal(dict)  # emitted from the worker thread: delivered queued on the UI thread


class DevicesScreen(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win, self.rigd, self.settings = win, win.rigd, win.settings
        self.tiles, self.zed_tiles, self.scan, self.scanning = {}, {}, None, False
        self.scanned = _Scanned(self)
        self.scanned.done.connect(self.on_scan)
        self.grid = grid = QGridLayout()
        grid.setSpacing(1)
        for i, (sid, name, sub) in enumerate((('hesai', 'Hesai Pandar40P', 'LIDAR  ·  BUILT-IN DRIVER'),
                                              ('livox', 'Livox Mid-360', 'LIDAR + IMU  ·  BUILT-IN DRIVER'))):
            self.tiles[sid] = t = Tile(name, sub, lambda _checked=False, sid=sid: self.configure(sid))  # clicked(bool) must not land in sid
            grid.addWidget(t, 0, i)
        self.tiles['sbg'] = t = Tile('SBG Ellipse-D', 'DGNSS / INS  ·  BUILT-IN DRIVER', None)  # port and baud are found by rigd
        self.sbg_btn = t.findChild(QPushButton)  # nothing to configure (rigd finds the port and baud): one-time rate save instead
        self.sbg_btn.setText('Apply && save to device')
        self.sbg_btn.clicked.connect(self.apply_sbg)
        self.pin_btn = QPushButton('Pin this device')
        self.pin_btn.setObjectName('outline')
        self.pin_btn.setToolTip('Gives this adapter the stable name /dev/lynx-sbg (by its USB serial number), so nothing else is ever probed')
        self.pin_btn.clicked.connect(self.pin_sbg)
        t.buttons.insertWidget(1, self.pin_btn)
        self.pin_msg, self.pinning, self.pinned_serial = '', False, None
        self.sbg = win.sbg_save = getattr(win, 'sbg_save', None) or SbgSave(win.rigd)  # outlives a theme rebuild of this screen
        grid.addWidget(t, 1, 0)
        self.refresh = QPushButton('Refresh cameras')
        self.refresh.setObjectName('outline')
        self.refresh.clicked.connect(self.start_scan)
        add = QPushButton('  Add sensor')
        add.setObjectName('primary')
        add.setEnabled(False)
        add.setToolTip('More sensor types come in later builds')
        self.pending = L('', 'status', color=T['warn'])
        tiles = QWidget()  # scrolls: a second camera adds a row of tiles
        tiles.setLayout(V(grid, None, spacing=0, margins=(0, 0, 0, 0)))
        scroll = QScrollArea()
        scroll.setWidget(tiles)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setStyleSheet('QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }')
        self.setLayout(H(panel(V(H(L('Sensors on this rig', 'h'), self.pending, None, self.refresh, add), scroll, spacing=16), None, (24, 22, 24, 22)),
                         spacing=0, margins=(0, 0, 0, 0)))
        self.rigd.changed.connect(self.on_view)
        self.on_view(self.rigd.view())

    def showEvent(self, e):
        if self.scan is None:
            self.start_scan()
        super().showEvent(e)

    def start_scan(self):
        """Look for cameras on a worker thread (the SDK's device list takes 1-2 s)."""
        if self.scanning:
            return
        self.scanning = True
        self.refresh.setEnabled(False)
        self.refresh.setText('Searching…')
        threading.Thread(target=lambda: self.scanned.done.emit(scan_cameras()), daemon=True).start()

    def on_scan(self, result):
        self.scan, self.scanning = result, False
        self.refresh.setEnabled(True)
        self.refresh.setText('Refresh cameras')
        self.on_view(self.rigd.view())

    def zed_layout(self, serials):
        """One tile per camera from grid cell (1, 1) on; a single placeholder tile when there is none."""
        keys = serials or [None]
        if list(self.zed_tiles) == keys:
            return
        for t in self.zed_tiles.values():
            self.grid.removeWidget(t)
            t.setParent(None)
            t.deleteLater()
        self.zed_tiles = {}
        for i, serial in enumerate(keys, 3):
            sub = 'STEREO CAMERA + IMU  ·  LYNX-ZED PROCESS' if serial is None else f'S/N {serial}  ·  STEREO CAMERA + IMU'
            t = Tile('ZED 2i', sub, None if serial is None else
                     lambda _checked=False, s=serial: self.configure_zed(s))
            if serial is None:
                t.findChild(QPushButton).hide()
            self.zed_tiles[serial] = t
            self.grid.addWidget(t, i // 2, i % 2)

    def on_view(self, v):
        for sid, t in self.tiles.items():
            t.set_rows(*tile_info(sid, v, self.settings))
        serials = zed_serials(self.scan, v, self.settings)
        self.zed_layout(serials)
        for serial, t in self.zed_tiles.items():
            if serial is None:
                notes = [NO_SDK] if self.scan and not self.scan['sdk'] else []
                t.set_rows('SEARCHING…' if self.scan is None else 'NONE FOUND', False,
                           (('CONNECT', 'A USB 3 PORT, THE SUPPLIED CABLE'), ('THEN', 'REFRESH CAMERAS')))
            else:
                status, live, rows, notes = zed_tile_info(serial, self.scan, v, self.settings)
                t.set_rows(status, live, rows)
            t.set_notes(notes)
        sb = self.sbg
        st = v['raw'].get('sbg') if v['state'] == 'running' else None
        notes = sbg_rows(st)[1]
        if self.pinned_serial:  # pinned just now: rigd uses the stable name from its next start
            notes = [n for n in notes if n != NOT_PINNED]
        self.tiles['sbg'].set_notes(notes + [m for m in (sb.msg, self.pin_msg) if m])
        self.pin_btn.setVisible(sbg_pin_target(st) is not None and not self.pinned_serial)
        self.pin_btn.setEnabled(not self.pinning)
        self.sbg_btn.setEnabled(sb.job is None and v['mode'] != 'record')
        self.sbg_btn.setText('Saving…' if sb.job else 'Apply && save to device')
        stale = v['pid'] is not None and v['pid'] == getattr(self.win, 'ips_pending_pid', None)
        self.pending.setText('NEW ADDRESSES APPLY WHEN RIGD RESTARTS' if stale else '')

    def confirm_sbg(self):
        return QMessageBox.question(self, 'Apply & save to SBG', SBG_APPLY) == QMessageBox.Yes

    def pin_sbg(self):
        """Pin the connected SBG's adapter to /dev/lynx-sbg (root helper, by USB serial number)."""
        v = self.rigd.view()
        target = sbg_pin_target(v['raw'].get('sbg') if v['state'] == 'running' else None)
        if target is None or self.pinning:
            return
        tty, serial = target
        self.pinning, self.pin_msg = True, 'PINNING…'
        helper.serial_pin('sbg', tty, lambda r: self.pinned(r, serial))
        self.on_view(v)

    def pinned(self, r, serial):
        self.pinning = False
        if r.get('ok'):
            self.pinned_serial = serial
            self.pin_msg = f'PINNED  ·  {serial} is /dev/lynx-sbg; used from the next rigd start'
        else:
            self.pin_msg = 'PIN FAILED  ·  ' + str(r.get('detail') or 'helper failed')
        try:
            self.on_view(self.rigd.view())
        except RuntimeError:  # the screen was rebuilt (theme change) while the helper ran
            pass

    def apply_sbg(self):
        if self.sbg.job is None and self.rigd.view()['mode'] != 'record' and self.confirm_sbg():
            self.sbg.start()

    def configure(self, sid='hesai'):
        v = self.rigd.view()
        d = IpDialog(self, self.settings, v['mode'] == 'preview' and v['state'] == 'running', sid)
        if d.exec() == QDialog.Accepted:
            self.save(d.values()[0], d.restart)

    def configure_zed(self, serial):
        d = ZedDialog(self, serial, self.settings.camera(serial))
        if d.exec() == QDialog.Accepted:
            self.save_zed(serial, *d.values())

    def save_zed(self, serial, resolution, fps, enabled):
        store_zed(self.settings, self.rigd, serial, resolution, fps, enabled)
        self.on_view(self.rigd.view())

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
        self.notes = L('', 'note', wrap=True, color=T['warn'])  # health warnings, one per line
        self.notes.setTextFormat(Qt.PlainText)
        self.notes.hide()
        v = V(H(L(name, 'h'), None, self.status), L(sub, 'meta'), spacing=6, margins=(20, 18, 20, 18))
        v.addSpacing(10)
        v.addLayout(self.rows)
        v.addSpacing(4)
        v.addWidget(self.notes)
        v.addStretch(1)
        self.buttons = H(None, cfg)
        v.addLayout(self.buttons)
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
