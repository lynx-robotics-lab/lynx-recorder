"""Live & Record screen (docs/ui-spec/preview2.py page_live): the viewers on the left, sensor cards, the recording panel and
data quality on the right. All numbers come from rigd's status or from frames the tap actually delivered.

Viewers (design.md section 13, Live viewers): LIDAR + CAMERAS (the point viewport and a camera strip in a splitter, the
IMU strip under them), CAMERAS (`cameras.py`) and IMU (`imu.py`).

ZED POINTS IN 3D (the strip's header) adds each calibrated camera's newest depth preview (`shm.latest_depth`, <= 640 px)
to the lidar view as a 'zed' layer in the image's colours: camera -> Livox through its T_cam_lidar, then -> Hesai through
the lidar extrinsic, as the tap fuses the Livox. Ticking it turns DEPTH on for those cameras; depth older than
ZED_STALE_S (lynx-zed pauses it while recording) is left out."""
import glob
import time
from html import escape as esc
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PySide6.QtCore import QEvent, QSize, QUrl
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (QCheckBox, QFrame, QHBoxLayout, QLabel, QLineEdit, QPushButton, QScrollArea, QSplitter,
                               QStackedWidget, QVBoxLayout, QWidget)

from .. import calibration
from ..calib.camlidar_flow import K_of, saved_T, zed_intrinsics
from ..calib.engine import apply, to_T
from ..icons import icon
from ..replay.imu_strip import ImuStrip
from ..replay.player import HESAI
from ..replay.screen import timecode
from ..theme import T
from ..viewport import VERTEX, PointViewport, pack
from ..zed import depth as D, shm
from ..widgets import ElidedLabel, H, L, V, div, panel, toggles
from ..settings import zed_streams
from .camera import TILE_BTN, CameraStrip
from ..devices.screen import store_zed
from .cameras import CamerasWorkspace
from .imu import ImuWorkspace
from .quality import QualityPanel
from .rigd_client import safe_name
from .tap import IMU_WINDOW_NS

DROPOUT_S = 1.0  # no data for longer than this is a dropout (rigd's own event threshold is 250 ms)
STALE_STATUS_S = 3.0  # a status older than this is not "now": the gap is measured to the wall clock instead
STREAM_ROWS = (('hesai', 'Hesai points'), ('livox_points', 'Livox points'), ('livox_imu', 'Livox IMU'), ('sbg', 'SBG Ellipse-D'))
USB_SERIAL = '/sys/bus/usb-serial/devices'  # rigd looks for the SBG on these ttyUSB ports
UNSYNCED_WARNING = 'Lidars are not synced yet; this recording\'s timestamps will be marked unsynced.'
VIEWERS = ('LIDAR + CAMERAS', 'CAMERAS', 'IMU')
STRIP = {'right': 360, 'bottom': 240}  # default strip size (px) beside / under the lidar view
MAX_PROJECTED = 80_000
ZED_MAX_M = 10.0  # ZED points shown up to this depth (stereo error grows with z^2)
ZED_STEP = 2  # every 2nd pixel of the <= 640 px depth preview: ~50 k points a camera
ZED_STALE_S = 1.0


def zed_points(T_cam_lidar, ext, depth, bgr, intr):
    """(xyz float32 in the lidar view's frame, rgb uint8) of a depth map: camera -> Livox (inv T_cam_lidar) -> Hesai
    (the extrinsic, None = the Livox frame, as the tap leaves it uncalibrated); depth beyond ZED_MAX_M left out."""
    xyz, rgb = D.cloud(depth, bgr, K_of(intr, (depth.shape[1], depth.shape[0])), ZED_STEP)
    keep = xyz[:, 2] < ZED_MAX_M
    M = (to_T(ext) if ext is not None else np.eye(4)) @ np.linalg.inv(T_cam_lidar)
    return apply(M, xyz[keep]).astype(np.float32), rgb[keep]


def lidar_in_livox(layers, ext):
    """The tap's points in the Livox frame (what T_cam_lidar maps from): with an extrinsic every layer is in the Hesai frame,
    so it is undone; without one only the Livox layer (raw) is."""
    if ext is None:
        return next((np.asarray(xyz) for n, xyz, _, _ in layers if n == 'liv'), np.empty((0, 3), np.float32))
    pts = np.concatenate([xyz for _, xyz, _, _ in layers]) if layers else np.empty((0, 3), np.float32)
    T = np.linalg.inv(to_T(ext))
    return pts @ T[:3, :3].T + T[:3, 3]


# ---------------------------------------------------------------- pure helpers (tested directly)
def growth(raw, prev):
    """What grew between two consecutive status samples: `tap_dropped`, each sensor's `stalled_ns`, packets per second."""
    out = {'tap': False, 'stalled': {}, 'pps': {}}
    if not prev or not raw or raw.get('pid') != prev.get('pid'):
        return out
    out['tap'] = (raw.get('tap_dropped') or 0) > (prev.get('tap_dropped') or 0)
    dt = (raw.get('t') or 0) - (prev.get('t') or 0)
    for k in ('hesai', 'livox'):
        a, b = raw.get(k), prev.get(k)
        if a and b:
            out['stalled'][k] = a.get('stalled_ns', 0) > b.get('stalled_ns', 0)
            if dt > 0:
                out['pps'][k] = max(0, a.get('packets', 0) - b.get('packets', 0)) / dt
    return out


def health(raw, grew, now):
    """{'hesai'|'livox': (level, text)} with level 'off' (not running), 'ok', 'wait' or 'red'.

    A dropout is no data for more than DROPOUT_S, measured at the status sample's own time (the wall clock when the
    sample is itself stale, i.e. rigd stopped updating). Livox checks points and IMU separately.
    """
    t = raw.get('t') or 0
    ref = t if 0 <= now - t < STALE_STATUS_S else now
    out = {}
    for k, streams in (('hesai', (('', 'last_rx_ns'),)), ('livox', (('POINTS ', 'points_last_rx_ns'), ('IMU ', 'imu_last_rx_ns')))):
        s = raw.get(k)
        if not s:
            out[k] = ('off', '—')
            continue
        gaps = [(name, ref - s[f] / 1e9 if s.get(f) else None) for name, f in streams]
        worst = max((g for _, g in gaps if g is not None), default=None)
        if worst is not None and worst > DROPOUT_S:
            name = next(n for n, g in gaps if g == worst)
            out[k] = ('red', f'{name}NO DATA FOR {worst:.0f} S')
        elif grew['stalled'].get(k):
            out[k] = ('red', 'STALLED · WRITER BLOCKED')
        elif any(g is None for _, g in gaps):
            out[k] = ('wait', 'WAITING FOR DATA')
        else:
            out[k] = ('ok', '● LIVE')
    return out


def hesai_sync(s):
    """(text, offset in µs or None, locked) from the Hesai status: the CGI offset rigd reports, nothing computed here."""
    st = (s.get('sync') or {}).get('state')
    off = (s.get('sync') or {}).get('offset_ns')
    if off is None and s.get('last_ptp'):
        off = s['last_ptp'][1]
    text = {'ptp_locked': 'PTP LOCKED', 'unsynced': 'UNSYNCED'}.get(st, 'SYNC UNKNOWN')
    return text, None if off is None else off / 1000, st == 'ptp_locked'


def livox_sync(s):
    """(text, synced): the Livox's sync *state* only; it has no offset we can measure."""
    st = (s.get('sync') or {}).get('state')
    return {'ptp_synced': 'SYNCED', 'ptp_locked': 'SYNCED', 'unsynced': 'UNSYNCED'}.get(st, 'UNKNOWN'), st in ('ptp_synced', 'ptp_locked')


def all_synced(raw):
    """Every running lidar is locked / synced (false with none running)."""
    h, l = raw.get('hesai'), raw.get('livox')
    return bool(h or l) and (not h or hesai_sync(h)[2]) and (not l or livox_sync(l)[1])


def sbg_detected(raw):
    """A USB serial port the SBG could be on is plugged in, or rigd already reads the SBG."""
    return bool((raw.get('sbg') or {}).get('connected') or glob.glob(USB_SERIAL + '/ttyUSB*'))


def hms(seconds):
    s = max(0, int(seconds))
    return f'{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}'


def elapsed(raw, now=None):
    try:
        t0 = datetime.fromisoformat(raw['started_utc'].replace('Z', '+00:00')).timestamp()
    except (KeyError, ValueError, AttributeError):
        return 0
    return (now or time.time()) - t0


def human_bytes(n):
    return f'{n / 1e9:.1f} GB' if n >= 1e9 else f'{n / 1e6:.0f} MB'


def eta_text(s):
    return None if s is None else f'~{s / 3600:.0f} H LEFT' if s >= 3600 else f'~{max(1, s / 60):.0f} MIN LEFT'


def tilde(p):
    p = str(p)
    home = str(Path.home())
    return '~' + p[len(home):] if p == home or p.startswith(home + '/') else p


def ro(caption, big='num', color=None):
    """(layout, value label, caption label): a big mono number over a small caption, both updatable."""
    val, cap = L('—', big, color=color), L(caption, 'meta')
    return V(val, cap, spacing=2), val, cap


def tint(lab, token):
    lab.setStyleSheet(f"color: {T[token]};" if token else '')


def badge(lab, token):
    """The header's readiness badge in a status colour (ok / warn / rec), neutral for None."""
    c = T[token] if token else T['fg3']
    lab.setStyleSheet(f"color: {c}; border: 1px solid {T[token] if token else T['edge']};")


# rigd's messages, said for the person at the rig: (short, what to do). The full detail goes under it.
TROUBLE = {'port busy': ('Sensor ports in use by another program', 'Close it (an old ROS driver?) and start the preview again.'),
           'disk full': ('Recordings disk full', 'Free some space, or pick another recordings folder in Settings.'),
           'sensor not found': ('Sensor not found', 'Check its power and cable, then the Sync tab.'),
           'rigd not responding': ('Recorder not responding', 'Wait a few seconds; if it stays, stop and start the preview.'),
           'rigd stopped unexpectedly': ('Recorder stopped unexpectedly', 'Start the preview again; the log says why it stopped.')}


def trouble(msg):
    """(short, next step) for rigd's `msg`."""
    base = msg.split(':')[0]
    if base in TROUBLE:
        return TROUBLE[base]
    if base.startswith(('rigd failed', 'cannot start rigd')):
        return 'Recorder failed to start', 'The Sync tab checks the network and sensors; the log has the details.'
    if base.startswith('rigd is slow to stop'):
        return 'Recorder is slow to stop', 'It is still writing; wait before unplugging anything.'
    return msg[:1].upper() + msg[1:], ''


class LiveScreen(QWidget):
    def __init__(self, win):
        super().__init__()
        self.win, self.rigd, self.tap, self.settings = win, win.rigd, win.tap, win.settings
        self.v, self.prev, self.grew, self.last = self.rigd.view(), None, growth({}, None), None
        self.layers_uncal = False
        self.view = PointViewport(sources=['Fused', 'Hesai', 'Livox'], source=self.tap.source, settings=self.settings, decay=True)
        self.view.colorChanged.connect(win.set_sensor_color)
        self.view.sourceChanged.connect(lambda i: setattr(self.tap, 'source', i))
        self.imu = ImuStrip(back_ns=IMU_WINDOW_NS, fwd_ns=0)
        self.tap.colors, self.tap.style = dict(self.view.colors), self.view.style
        self.view.styleChanged.connect(lambda st: setattr(self.tap, 'style', st))  # the tap's worker packs the next frames with it
        self.tap.extrinsic = calibration.load_latest()

        self.zed_boxes, self.zed_shown = {}, None
        self.strip = CameraStrip()  # one live image per enabled ZED, beside (or under) the point cloud
        self.strip.projectionChanged.connect(self.project)
        split = self.settings.live_split
        self.orient = split.get('orient') if split.get('orient') in STRIP else 'right'
        self.strip_btns = toggles(['RIGHT', 'BOTTOM'], list(STRIP).index(self.orient), lambda i: self.set_orient(list(STRIP)[i]))
        self.strip_box = QWidget()
        self.zed3d = QCheckBox('ZED POINTS IN 3D')
        self.zed3d.setToolTip('Add the calibrated cameras\' depth points to the lidar view, in their colours (turns their DEPTH on)')
        self.zed3d.setChecked(self.settings.live_zed_cloud)
        self.zed3d.toggled.connect(self.set_zed3d)
        self.zed_cache = {}  # serial -> (seq, monotonic time it last changed, xyz, rgb)
        sv = V(H(L('CAMERAS', 'meta'), None, self.zed3d, self.strip_btns, margins=(8, 0, 0, 0)), self.strip, spacing=4,
               margins=(0, 0, 0, 0))
        sv.setStretch(1, 1)  # the tiles get the height, not the header
        self.strip_box.setLayout(sv)
        self.split = QSplitter(Qt.Horizontal if self.orient == 'right' else Qt.Vertical)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(5)
        self.split.addWidget(self.view)
        self.split.addWidget(self.strip_box)
        self.split.setStretchFactor(0, 1)
        self.strip.set_orient(self.orient)
        self.split.splitterMoved.connect(self.save_split)
        lidar = QWidget()
        lidar.setLayout(V(self.split, self.imu, spacing=1, margins=(18, 6, 18, 18)))
        self.cams_ws = CamerasWorkspace(self.settings, self.set_zed_mode)
        self.imu_ws = ImuWorkspace(self.settings)
        self.pages = QStackedWidget()
        for w in (lidar, self.cams_ws, self.imu_ws):
            self.pages.addWidget(w)
        self.pages.setCurrentIndex(self.settings.live_viewer)
        self.viewers = toggles(list(VIEWERS), self.settings.live_viewer, self.set_viewer)
        left = QWidget()
        left.setLayout(V(H(self.viewers, margins=(18, 12, 18, 0)), self.pages, spacing=6, margins=(0, 0, 0, 0)))
        self.split_sized = False
        self.split.installEventFilter(self)
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        h.addWidget(left, 1)
        h.addWidget(div(True))
        self.quality = QualityPanel()
        col = QWidget()
        top, pinned = self.right()
        col.setLayout(V(top, div(), self.quality, spacing=18, margins=(0, 0, 14, 0)))
        scroll = QScrollArea()  # with the quality panel the column is taller than most screens: it scrolls
        scroll.setWidget(col)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setStyleSheet('QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }')
        h.addWidget(panel(V(scroll, div(), pinned, spacing=0, margins=(0, 0, 0, 0)), 360, (20, 18, 6, 18)))

        # while recording the lidar view and the camera images are off (the recording gets the CPU); each comes back on a click
        self.recording, self.lidar_paused = False, False
        self.show_lidar = QPushButton('Show lidar view', self.view)
        self.show_lidar.setObjectName('outline')
        self.show_lidar.setToolTip('The lidar view is off while recording; this turns it back on')
        self.show_lidar.clicked.connect(lambda: self.pause_lidar(False))
        self.show_lidar.hide()
        self.hide_lidar = QPushButton('HIDE VIEW', self.view)
        self.hide_lidar.setObjectName('mt')
        self.hide_lidar.setToolTip('Turn the lidar view off again (the recording is not affected)')
        self.hide_lidar.setStyleSheet(TILE_BTN)
        self.hide_lidar.clicked.connect(lambda: self.pause_lidar(True))
        self.hide_lidar.hide()
        self.view.installEventFilter(self)

        self.rigd.changed.connect(self.on_view)
        self.tap.frame.connect(self.on_frame)
        self.sync_cameras()
        self.on_view(self.v)

    def showEvent(self, e):
        self.sync_cameras()  # cameras are configured on the Devices screen
        super().showEvent(e)

    def eventFilter(self, obj, e):
        """The saved divider goes on once the splitter is shown with its real size (on a hidden page Qt would rescale it)."""
        if obj is self.view and e.type() == QEvent.Resize:
            self.place_show_lidar()
        if obj is self.split and e.type() in (QEvent.Resize, QEvent.Show) and not self.split_sized and self.split.isVisible():
            self.split_sized = True
            sizes = self.settings.live_split.get('sizes')
            ok = isinstance(sizes, list) and len(sizes) == 2 and all(isinstance(x, int) and x > 0 for x in sizes)
            self.default_split(sizes[1] if ok else None)
        return False

    # ---------------------------------------------------------------- views off while recording
    def set_recording_views(self, rec):
        """A recording starting turns the lidar view and every camera image off; it ending turns them back on."""
        if rec == self.recording:
            return
        self.recording = rec
        self.pause_lidar(rec)
        for v in self.strip.tiles.values():
            v.set_recording(rec)

    def pause_lidar(self, on):
        self.lidar_paused = on
        if on:
            self.view.set_layers([], np.empty(0, VERTEX))
        self.show_lidar.setVisible(on)
        self.hide_lidar.setVisible(self.recording and not on)
        self.place_show_lidar()

    def place_show_lidar(self):
        for b in (self.show_lidar, self.hide_lidar):
            b.adjustSize()
        self.show_lidar.move((self.view.width() - self.show_lidar.width()) // 2, (self.view.height() - self.show_lidar.height()) // 2)
        self.hide_lidar.move(self.view.width() - self.hide_lidar.width() - 12, 12)

    # ---------------------------------------------------------------- viewers
    def set_viewer(self, i):
        self.viewers.group.button(i).setChecked(True)
        self.pages.setCurrentIndex(i)
        self.settings.live_viewer = i

    def default_split(self, strip=None):
        """The strip `strip` px wide (high), default STRIP; the lidar view takes the rest, and later any resize."""
        total = sum(self.split.sizes()) or (self.split.width() if self.orient == 'right' else self.split.height())
        strip = strip or STRIP[self.orient]
        self.split.setSizes([max(1, total - strip), strip])

    def set_orient(self, orient):
        """Camera strip to the right of the lidar view or under it; the divider goes back to its default."""
        self.orient = orient
        self.split.setOrientation(Qt.Horizontal if orient == 'right' else Qt.Vertical)
        self.strip.set_orient(orient)
        self.default_split()
        self.save_split()

    def save_split(self, *_):
        self.settings.live_split = {'orient': self.orient, 'sizes': self.split.sizes()}

    def set_zed3d(self, on):
        self.settings.live_zed_cloud = on
        if on:
            for s, T in self.strip.T.items():
                cell = self.cams_ws.cells.get(s)
                if T is not None and cell is not None and not cell.depth_on:
                    cell.set_depth(True)

    def zed_layers(self):
        """('zed', xyz, None, rgb) per calibrated camera with fresh depth (cached per depth frame)."""
        out, now = [], time.monotonic()
        for s, T in self.strip.T.items():
            r = shm.latest_depth(s) if T is not None else None
            if r is None:
                continue
            bgr, depth, _, seq = r
            c = self.zed_cache.get(s)
            if c is None or c[0] != seq:
                intr = zed_intrinsics(s)
                if not intr:
                    continue
                c = self.zed_cache[s] = (seq, now, *zed_points(T, self.tap.extrinsic, depth, bgr, intr))
            if now - c[1] <= ZED_STALE_S:
                out.append(('zed', c[2], None, c[3]))
        return out

    def project(self):
        """PROJECT LIDAR toggled: the newest points go on at the next frame; tiles toggled off stop now."""
        on = set(self.strip.projected())
        for s, v in self.strip.tiles.items():
            if s not in on:
                v.set_projection(None, None)

    def set_zed_mode(self, serial, resolution, fps):
        """The Cameras viewer's resolution / fps pickers: stored as the Devices tile does; the preview restarts."""
        cam = self.settings.camera(serial)
        store_zed(self.settings, self.rigd, serial, resolution, fps, cam['enabled'] if cam else True)
        self.sync_cameras()

    def sync_cameras(self):
        """Stream boxes and image views for the enabled cameras in the settings (rebuilt only when that set changes)."""
        cams = [c for c in self.settings.cameras if c['enabled']]
        self.strip.T = {c['serial']: saved_T(c['serial']) for c in cams}  # re-read on every show: a new calibration applies
        self.zed_cache = {}
        self.zed3d.setEnabled(any(T is not None for T in self.strip.T.values()))
        shown = tuple((c['serial'], c['resolution'], c['fps'], self.strip.T[c['serial']] is not None) for c in cams)
        if shown == self.zed_shown:
            return
        self.zed_shown = shown
        lay = self.zed_rows
        while lay.count():
            it = lay.takeAt(0)
            sub = it.layout()
            for w in [it.widget()] + ([sub.itemAt(i).widget() for i in range(sub.count())] if sub else []):
                if w:
                    w.setParent(None)
                    w.deleteLater()
        self.zed_boxes = {}
        selected = set(self.settings.streams)
        for c in cams:
            box = self.zed_boxes[c['serial']] = QCheckBox(f"ZED 2i {c['serial']}")
            box.setChecked(bool(set(zed_streams(c['serial'])) & selected))
            box.toggled.connect(self.streams_changed)
            self.zed_rows.addLayout(H(box, None, L(f"{c['resolution']} @ {c['fps']} FPS", 'meta')))
        if not cams:
            box = QCheckBox('ZED 2i')
            box.setEnabled(False)
            self.zed_rows.addLayout(H(box, None, L('CONFIGURE IN DEVICES', 'meta')))
        self.strip.set_cameras([c['serial'] for c in cams])
        for v in self.strip.tiles.values():
            v.set_recording(getattr(self, 'recording', False))
        self.strip_box.setVisible(bool(cams))
        self.cams_ws.sync(cams)
        self.imu_ws.sync(cams)

    # ---------------------------------------------------------------- layout
    def right(self):
        s = self.settings
        self.sensors_btn = QPushButton('Start preview')
        self.sensors_btn.setObjectName('outline')
        self.sensors_btn.clicked.connect(self.toggle_preview)
        self.alert = L('', 'note', wrap=True)
        self.alert.setOpenExternalLinks(True)
        self.alert.hide()

        self.h_tag = L('—', 'meta')
        (a, self.h_hz, _), (b, self.h_pps, _), (c, self.h_off, self.h_off_cap) = ro('HZ'), ro('PKT/S'), ro('PTP OFFSET')
        self.h_state, self.h_lost = L('', 'meta'), L('', 'meta')
        self.h_addr, self.l_addr = L('', 'meta'), L('', 'meta')  # set in on_view: the addresses change in Devices
        hesai = V(H(L('Hesai Pandar40P', 'h'), None, self.h_tag), self.h_addr, spacing=3)
        hesai.addSpacing(10)
        hesai.addLayout(H(a, None, b, c, spacing=18))
        hesai.addLayout(H(self.h_state, None, self.h_lost))

        self.l_tag = L('—', 'meta')
        (a, self.l_hz, _), (b, self.l_imu, _), (c, self.l_sync, _) = ro('HZ'), ro('IMU HZ'), ro('SYNC')
        self.l_lost = L('', 'meta')
        livox = V(H(L('Livox Mid-360', 'h'), None, self.l_tag), self.l_addr, spacing=3)
        livox.addSpacing(10)
        livox.addLayout(H(a, None, b, c, spacing=18))
        livox.addLayout(H(self.l_lost, None))

        self.name = QLineEdit(getattr(self.win, 'live_name', 'session'))
        self.name.setPlaceholderText('session name')
        self.name.textChanged.connect(self.name_changed)
        self.path = ElidedLabel('meta')
        streams = V(L('Streams', 'meta'), spacing=6)
        self.stream_boxes = {}
        for name, label in STREAM_ROWS:
            box = self.stream_boxes[name] = QCheckBox(label)
            box.setChecked(name in self.settings.streams)
            box.toggled.connect(self.streams_changed)
            if name == 'sbg':
                self.sbg_note = L('', 'meta')
                streams.addLayout(H(box, None, self.sbg_note))
            else:
                streams.addWidget(box)
        self.zed_rows = QVBoxLayout()  # one box per enabled ZED (sync_cameras)
        self.zed_rows.setContentsMargins(0, 0, 0, 0)
        self.zed_rows.setSpacing(6)
        streams.addLayout(self.zed_rows)
        self.sync_warn = L(UNSYNCED_WARNING, 'note', wrap=True, color=T['warn'])
        self.rec = QPushButton('  Record')
        self.rec.setObjectName('rec')
        self.rec.setIconSize(QSize(18, 18))
        self.rec.clicked.connect(self.toggle_record)
        (a, self.elapsed, _), (b, self.size, self.eta) = ro('ELAPSED'), ro('NOT RECORDING')
        recording = V(L('Recording', 'h'), self.path, self.name, streams, spacing=10)
        pinned = V(self.sync_warn, self.rec, H(a, None, b), spacing=10, margins=(0, 14, 14, 0))  # always on screen
        return V(self.sensors_btn, self.alert, hesai, div(), livox, div(), recording, spacing=18), pinned

    # ---------------------------------------------------------------- actions
    def name_changed(self, text):
        self.win.live_name = text
        self.refresh_path()

    def refresh_path(self):
        if self.v['mode'] == 'record' and self.v['session_dir']:
            self.path.set_full(f"Saving to {tilde(self.v['session_dir'])}")
        else:
            stamp = datetime.now(timezone.utc).strftime('%Y-%m-%d_%H-%M-%S')
            self.path.set_full(f"Saved to {tilde(Path(self.settings.recordings_root) / f'{stamp}_{safe_name(self.name.text())}')}")

    def streams_changed(self):
        names = [n for n, b in self.stream_boxes.items() if b.isChecked()]
        names += [n for serial, b in self.zed_boxes.items() if b.isChecked() for n in zed_streams(serial)]
        if not names:  # rigd needs a stream: the last one can't be unticked
            self.sender().setChecked(True)
            return
        self.settings.streams = names
        self.rigd.restart_preview()  # a running preview picks the selection up (a recording is never touched)

    def toggle_preview(self):
        if self.v['mode'] == 'preview':
            self.rigd.stop(False)
        else:
            self.rigd.start('preview')

    def toggle_record(self):
        if self.v['mode'] == 'record':
            self.rigd.stop()
        else:
            self.rigd.start('record', self.name.text())

    # ---------------------------------------------------------------- state
    def on_view(self, v):
        """rigd's status (every 500 ms and on every action)."""
        self.v, raw = v, v['raw']
        if raw.get('t') and (not self.prev or raw['t'] != self.prev.get('t')):  # a new 1 Hz sample
            self.grew, self.prev = growth(raw, self.prev), raw
            self.quality.on_status(raw, self.last['hz'] if self.last else None)
        elif not raw:
            self.prev, self.grew = None, growth({}, None)
            self.quality.on_status({})
        self.hl = health(raw, self.grew, time.time())
        state, mode = v['state'], v['mode']
        rec = mode == 'record'
        self.cams_ws.set_recording(rec)
        self.set_recording_views(rec and state == 'running')
        busy = state in ('starting', 'stopping')
        run = state == 'running'

        # sensor cards
        self.h_addr.setText(f'{self.settings.hesai_ip}   ·   UDP 2368')
        self.l_addr.setText(f'{self.settings.livox_ip}   ·   POINTS + IMU')
        for k, tag in (('hesai', self.h_tag), ('livox', self.l_tag)):
            lvl, text = self.hl[k]
            tag.setText(text if run else '—')
            tint(tag, {'red': 'rec', 'ok': 'ok', 'wait': 'warn'}.get(lvl) if run else None)
        pps = self.grew['pps']
        hs, ls = raw.get('hesai'), raw.get('livox')
        self.h_pps.setText(f"{pps['hesai']:.0f}" if 'hesai' in pps else '—')
        if hs:
            text, off, locked = hesai_sync(hs)
            self.h_state.setText(text)
            tint(self.h_state, 'ok' if locked else 'warn')
            self.h_off.setText('—' if off is None else f'{off:+.2f}')
            self.h_off_cap.setText('µS PTP' if off is not None else 'PTP OFFSET')
            self.h_lost.setText(f"LOST {hs['lost']:,} ({'EXACT' if hs.get('loss_exact') else 'ESTIMATED'})")
        else:
            self.h_state.setText('')
            self.h_off.setText('—')
            self.h_lost.setText('')
        if ls:
            text, synced = livox_sync(ls)
            self.l_sync.setText(text)
            self.l_sync.setStyleSheet(f"font-size: 18px; color: {T['ok' if synced else 'warn']};")
            self.l_lost.setText(f"LOST {ls['lost']:,} ({'EXACT' if ls.get('loss_exact') else 'ESTIMATED'})")
        else:
            self.l_sync.setText('—')
            self.l_sync.setStyleSheet('')
            self.l_lost.setText('')
        if not run:
            self.h_pps.setText('—')

        # recording panel
        self.name.setEnabled(not rec and not busy)
        for b in list(self.stream_boxes.values()) + list(self.zed_boxes.values()):
            b.setEnabled(not rec and not busy)
        zed = raw.get('zed') or {} if run else {}
        for serial, view in self.strip.tiles.items():
            view.set_status(zed.get(str(serial)))
        self.cams_ws.on_status(zed)
        self.imu_ws.on_status(raw if run else {})
        sbg = sbg_detected(raw)
        self.stream_boxes['sbg'].setEnabled(not rec and not busy and sbg)
        self.sbg_note.setText('' if sbg else 'NO USB SERIAL PORT')
        lidar = {'hesai', 'livox_points', 'livox_imu'} & set(self.settings.streams)
        unsynced = not rec and bool(lidar) and not all_synced(raw)
        state_ = 'stop' if rec else 'unsynced' if unsynced else 'ready'  # the button says what a click records
        dot = {'stop': T['rec'], 'unsynced': T['warn'], 'ready': '#ffffff'}[state_]
        self.rec.setIcon(icon('circle-dot', dot, 18, fill=dot))
        self.rec.setText({'stop': '  Stop recording', 'unsynced': '  Record (unsynced)', 'ready': '  Record'}[state_])
        self.rec.setToolTip(('Stop the recording' if rec else 'Start recording') + '  (Ctrl+R)')
        self.rec.setProperty('state', state_)
        self.rec.setStyle(self.rec.style())  # re-polish: the state property changed
        self.rec.setEnabled(not busy)
        self.sync_warn.setVisible(unsynced)
        self.elapsed.setText(hms(elapsed(raw)) if rec and run else '00:00:00')
        if rec and run:
            self.size.setText(human_bytes(raw.get('bytes') or 0))
            self.eta.setText(eta_text(raw.get('eta_full_s')) or 'WRITTEN')
        else:
            self.size.setText('—')
            self.eta.setText('NOT RECORDING')
        self.refresh_path()

        # top of the column: start / stop preview, and why rigd failed
        self.sensors_btn.setVisible(not rec)
        self.sensors_btn.setEnabled(not busy)
        self.sensors_btn.setText('Stop sensors' if mode == 'preview' else 'Start preview')
        msg = v['message'] or self.tap.error or ''
        self.alert.setVisible(bool(msg))
        if v['message']:
            short, step = trouble(v['message'])
            detail = v.get('detail') or ''
            log = getattr(self.rigd, 'log', None)
            self.alert.setText(f"<b>{esc(short)}.</b> {esc(step)}" + (f"<br><span style='color:{T['fg3']}'>{esc(detail[:300])}</span>" if detail else '')
                               + (f"<br><a href='{QUrl.fromLocalFile(str(log)).toString()}' style='color:{T['fg']}'>Open the log</a>" if log else ''))
        else:
            self.alert.setText(esc(msg[:1].upper() + msg[1:]))
        tint(self.alert, 'rec')

        self.header(v)
        self.refresh_view()

    def header(self, v):
        """Window header status and footer rates."""
        w, state, raw = self.win, v['state'], v['raw']
        red = [t for lvl, t in self.hl.values() if lvl == 'red']
        if state == 'failed' or (v['message'] and state == 'running'):
            text, col = trouble(v['message'])[0].upper(), 'rec'
        elif state == 'idle':
            text, col = 'NO SENSORS RUNNING', None
        elif state != 'running':
            text, col = 'STARTING SENSORS…' if state == 'starting' else 'STOPPING…', None
        elif v['mode'] == 'record':
            text, col = (f'● RECORDING · {hms(elapsed(raw))}' + ('  ·  DATA DROPOUT' if red else '')
                         + ('' if all_synced(raw) else '  ·  UNSYNCED'), 'rec')
        else:
            n = (sum(1 for lvl, _ in self.hl.values() if lvl != 'off') + bool((raw.get('sbg') or {}).get('connected'))
                 + sum(1 for z in (raw.get('zed') or {}).values() if z.get('state') == 'running'))
            synced = all_synced(raw)
            text = ('PREVIEW  ·  DATA DROPOUT' if red else f'{n} SENSORS LIVE  ·  PTP LOCKED  ·  READY TO RECORD' if synced
                    else f'{n} SENSORS LIVE  ·  NOT SYNCED')
            col = 'rec' if red else 'ok' if synced else 'warn'
        if getattr(w, 'status', None):
            w.status.setText(text)
            badge(w.status, col)
        if getattr(w, 'rates', None):
            hz = self.last['hz'] if self.last else {}
            lost = sum((raw.get(k) or {}).get('lost', 0) for k in ('hesai', 'livox'))
            est = ' (ESTIMATED)' if any(s and not s.get('loss_exact') for s in (raw.get('hesai'), raw.get('livox'))) else ''
            f = lambda k: f"{hz[k]:.1f}" if k in hz and v['state'] == 'running' else '—'
            w.rates.setText(f"HESAI {f('hes')} HZ   |   LIVOX {f('liv')} HZ   |   IMU {hz.get('imu', 0):.0f} HZ   |   "
                            f"{lost:,} PACKETS LOST{est}" if hz and v['state'] == 'running' else
                            'HESAI — HZ   |   LIVOX — HZ   |   IMU — HZ   |   — PACKETS LOST')

    def refresh_view(self):
        """The viewport's tag and readout, from rigd's state and the newest frame."""
        v, raw, view = self.v, self.v['raw'], self.view
        if v['state'] != 'running':
            view.set_readout('—', {'starting': 'STARTING SENSORS', 'stopping': 'STOPPING', 'failed': 'SENSORS NOT RUNNING'}
                             .get(v['state'], 'NO SENSORS RUNNING'), 'warn' if v['state'] == 'failed' else 'fg3')
            view.tag = None
            if self.last is not None:
                self.last = None
                view.set_layers([], np.empty(0, VERTEX))
                self.imu.set_data(None, 0)
            return
        skip = self.grew['tap']  # rigd's tap_dropped grew: real packet loss into the preview
        reds = [(k, t) for k, (lvl, t) in self.hl.items() if lvl == 'red']
        no_corr = raw.get('hesai') and self.last and self.last['no_correction'] and self.tap.source != 2
        if reds:
            view.set_tag(' · '.join(k.upper() for k, _ in reds), reds[0][1], 'rec')
        elif no_corr:
            view.set_tag('HESAI', 'NO CORRECTION FILE', 'warn')
        elif self.layers_uncal and self.tap.source != HESAI:
            view.set_tag('FUSION', 'UNCALIBRATED', 'warn')
        elif skip:
            view.set_tag('LIVE VIEW', 'PREVIEW SKIPPING FRAMES', 'fg3')
        else:
            view.tag = None
        hs = raw.get('hesai')
        sync = hesai_sync(hs)[0] if hs else ''
        view.set_readout(timecode(self.last['t_ns']) if self.last and self.last['t_ns'] else '—',
                         'LAST FRAME  ·  NO DATA' if reds else f'UTC · {sync}' if hs else 'NO HESAI',
                         'ok' if sync == 'PTP LOCKED' and not reds else 'fg3')

    def on_frame(self, f):
        """A fused frame from the tap (at most 10 Hz)."""
        self.last = f
        if f['layers'] is not None and not self.lidar_paused:
            layers, packed = f['layers'], f['packed']
            zl = self.zed_layers() if self.zed3d.isChecked() and self.zed3d.isEnabled() else []
            if zl:
                layers = layers + zl
                packed = None if packed is None else np.concatenate([packed, pack(zl, self.view.colors)])
            self.view.set_layers(layers, packed, time.monotonic())
            self.layers_uncal = f['uncalibrated']
        self.imu.set_data(f['imu'], f['imu_t'])
        self.quality.on_imu(f['imu'])
        self.imu_ws.on_frame(f)
        if f['layers'] is not None and self.cams_ws.wants_lidar():
            self.cams_ws.on_lidar(lidar_in_livox(f['layers'], self.tap.extrinsic))
        on = [s for s in self.strip.projected() if not self.strip.tiles[s].paused]
        if on and f['layers'] is not None:
            pts = lidar_in_livox(f['layers'], self.tap.extrinsic)
            if len(pts) > MAX_PROJECTED:
                pts = pts[:: len(pts) // MAX_PROJECTED + 1]
            for s in on:
                self.strip.tiles[s].set_projection(pts, self.strip.T[s])
        hz = f['hz']
        if self.v['state'] == 'running':
            self.h_hz.setText(f"{hz['hes']:.1f}")
            self.l_hz.setText(f"{hz['liv']:.1f}")
            self.l_imu.setText(f"{hz['imu']:.0f}")
        else:
            for lab in (self.h_hz, self.l_hz, self.l_imu):
                lab.setText('—')
        self.refresh_view()
        self.header(self.v)
