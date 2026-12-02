"""The Live tab's Cameras viewer: one cell per enabled ZED in an automatic grid, each with a mode like ZED Depth Viewer's,
IMAGE | DEPTH | POINT CLOUD | SIDE BY SIDE (image, depth and cloud in a resizable row).

Depth is off by default and costs nothing until a camera is switched to a depth mode: then the cell keeps lynx-zed's
depth flag fresh (`shm.want_depth`, a heartbeat on rigd's status tick, carrying the camera's depth settings) and lynx-zed
re-opens the camera with depth; back to IMAGE removes the flag. The mode and the DEPTH SETTINGS panel (depth_panel.py)
are saved per camera. While recording lynx-zed keeps depth paused (it would cost frames) and the cell says so. The depth
map and the image of the same grab come from `shm.latest_depth` (<= 640 px); the cloud is that depth through the scaled
factory intrinsics, in the viewport's frame (x forward, y left, z up). Snapshots use one full-resolution frame
(`shm.want_snapshot`) and go to <recordings>/snapshots/<serial>_<time>.*.
"""
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QLinearGradient, QPainter
from PySide6.QtWidgets import QFrame, QGridLayout, QPushButton, QSizePolicy, QSplitter, QWidget

from ..calib.camlidar_flow import K_of
from ..fonts import MONO
from ..theme import T
from ..viewport import PointViewport
from ..widgets import ElidedLabel, H, L, V, toggles
from ..zed import depth as D
from ..zed import shm
from .camera import CameraView, draw_marks
from .depth_panel import DepthPanel

MODES = (('image', 'IMAGE'), ('depth', 'DEPTH'), ('cloud', 'POINT CLOUD'), ('sbs', 'SIDE BY SIDE'))
SHOWS = {'image': (1, 0, 0), 'depth': (0, 1, 0), 'cloud': (0, 0, 1), 'sbs': (1, 1, 1)}  # image, depth, cloud panes
MAX_POINTS = 200_000
DEPTH_POLL_MS = 66
DEPTH_TEXT = {'off': 'DEPTH OFF', 'starting': 'STARTING DEPTH…', 'paused': 'DEPTH PAUSED WHILE RECORDING',
              'error': 'DEPTH UNAVAILABLE', 'preparing': 'PREPARING DEPTH MODEL…'}
SNAP_TIMEOUT_S = 5.0
GPU_POLL_S = 5.0
HEAVY_AFTER_S = 4.0  # a mode's rates settle this long after it opened before the cell judges them


def grid_shape(n):
    """(rows, cols) for n cameras: 1 large, 2 side by side, 3-4 as 2x2, more in a ceil(sqrt(n)) square-ish grid."""
    if n <= 0:
        return 0, 0
    cols = 2 if n == 2 else math.ceil(math.sqrt(n))
    return math.ceil(n / cols), cols


def depth_points(depth, bgr, K, max_points=MAX_POINTS, step=1):
    """(xyz float32 (N,3) in the viewport frame (x forward, y left, z up), rgb uint8 (N,3)) from a depth map in metres and the
    image of the same size; every `step`-th pixel each way, more skipped evenly to stay under `max_points`, invalid depths
    (NaN, inf, <= 0) dropped."""
    h, w = depth.shape
    xyz, rgb = D.cloud(depth, bgr, K, max(step, math.ceil(math.sqrt(h * w / max_points))))
    return xyz[:, [2, 0, 1]] * np.float32((1, -1, -1)), rgb  # camera (x right, y down, z forward) -> viewport


def cloud_colours(xyz, rgb, by, rng):
    """Point colours for the cloud: the image's (`by` 'rgb'), or turbo over depth (viewport x, over `rng`) or height
    (viewport z, over its 2nd-98th percentile)."""
    if by == 'rgb' or not len(xyz):
        return rgb
    k = xyz[:, 0] if by == 'depth' else xyz[:, 2]
    lo, hi = rng if by == 'depth' else np.percentile(k, (2, 98))
    return TURBO[np.clip((k - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)]


def measure_text(marks):
    """The measure tool's readout for its points [(nx, ny, xyz camera frame or None)]: one point's depth and XYZ, or the
    3D distance between two."""
    if not marks:
        return None
    if any(m[2] is None for m in marks):
        return 'NO DEPTH HERE' if len(marks) == 1 else 'NO DEPTH AT ONE POINT'
    if len(marks) == 1:
        x, y, z = marks[0][2]
        return f'{z:.2f} M  ·  X {x:+.2f}  Y {y:+.2f}  Z {z:.2f}'
    return f'DISTANCE {D.distance(marks[0][2], marks[1][2]):.3f} M'


def write_snapshot(folder, serial, kind, bgr, depth, intr, settings, ts_ns, now=None):
    """Write a full-resolution snapshot: kind 'ply' -> <serial>_<time>.ply (camera frame, image colours); 'depth' ->
    _depth.png (uint16 mm) and _depth.npy (float32 m). Always a .json beside it with the intrinsics, settings and image
    time. Returns the paths written."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    stem = folder / f"{serial}_{time.strftime('%Y%m%d-%H%M%S', time.localtime(now))}"
    h, w = depth.shape
    K = K_of(intr, (w, h))
    out = []
    if kind == 'ply':
        xyz, rgb = D.cloud(depth, bgr, K)
        D.write_ply(f'{stem}.ply', xyz, rgb)
        out.append(f'{stem}.ply')
    else:
        cv2.imwrite(f'{stem}_depth.png', D.depth_png_mm(depth))
        np.save(f'{stem}_depth.npy', depth.astype(np.float32))
        out += [f'{stem}_depth.png', f'{stem}_depth.npy']
    meta = {'serial': serial, 'image_ts_ns': ts_ns, 'width': w, 'height': h, 'K': K.tolist(), 'settings': settings,
            'frame': 'ZED left rectified: x right, y down, z forward, metres', 'files': [os.path.basename(p) for p in out]}
    with open(f'{stem}.json', 'w') as f:
        json.dump(meta, f, indent=1)
    return out + [f'{stem}.json']


class GpuMem:
    """GPU memory per process (MiB) from nvidia-smi, refreshed in a thread at most every GPU_POLL_S; {} without it."""

    def __init__(self):
        self.by_pid, self.t, self.busy = {}, -GPU_POLL_S, False

    def poll(self):
        if self.busy or time.monotonic() - self.t < GPU_POLL_S:
            return
        self.busy, self.t = True, time.monotonic()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            out = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,used_memory', '--format=csv,noheader,nounits'],
                                 capture_output=True, text=True, timeout=3).stdout
            self.by_pid = {int(p): int(m) for p, m in (l.split(',') for l in out.splitlines() if l.count(',') == 1)}
        except (OSError, ValueError, subprocess.SubprocessError):
            self.by_pid = {}
        finally:
            self.busy = False


GPU = GpuMem()


def depth_range(depth):
    """(near, far) metres for the colour scale: the 2nd and 98th percentile of the valid depths, at least 0.5 m apart."""
    d = depth[np.isfinite(depth) & (depth > 0)]
    if not len(d):
        return 0.3, 10.0
    lo, hi = np.percentile(d[:: max(1, len(d) // 20000)], (2, 98))
    return float(lo), float(max(hi, lo + 0.5))


def colorize(depth, lo, hi):
    """Turbo-coloured BGR image of `depth` over [lo, hi] (near = blue), invalid pixels black."""
    k = np.clip((np.nan_to_num(depth, nan=0, posinf=0, neginf=0) - lo) / (hi - lo), 0, 1)
    img = cv2.applyColorMap((k * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[~(np.isfinite(depth) & (depth > 0))] = 0
    return img


TURBO = cv2.applyColorMap(np.arange(256, dtype=np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)[:, ::-1]


class DepthView(QWidget):
    """A depth map in turbo with its range legend; hovering shows the depth under the cursor. `note` is shown when empty.
    `clicked`, `marks` and `mark_text`: the measure tool, as on CameraView."""
    clicked = Signal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.depth = self.img = None
        self.rng, self.note, self.hover = (0.3, 10.0), 'DEPTH OFF', None
        self.marks, self.mark_text = [], None
        self.setMouseTracking(True)
        self.setMinimumSize(160, 100)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_depth(self, depth, fixed=None):
        """Show `depth` (None: the note) coloured over `fixed` (near, far) m, or an automatic range."""
        self.depth = depth
        if depth is None:
            self.img = None
        elif fixed:
            self.rng = fixed
        else:
            lo, hi = depth_range(depth)
            a = 0.2  # the scale eases towards the new range: no flicker from frame to frame
            self.rng = (self.rng[0] + a * (lo - self.rng[0]), self.rng[1] + a * (hi - self.rng[1])) if self.img is not None else (lo, hi)
        if depth is not None:
            c = colorize(depth, *self.rng)
            self.img = QImage(c.data, c.shape[1], c.shape[0], c.shape[1] * 3, QImage.Format_BGR888).copy()
        self.update()

    def _rect(self):
        if self.img is None:
            return None
        s = min(self.width() / self.img.width(), (self.height() - 26) / self.img.height())
        w, h = self.img.width() * s, self.img.height() * s
        return QRectF((self.width() - w) / 2, (self.height() - 26 - h) / 2, w, h)

    def mousePressEvent(self, e):
        r = self._rect()
        if e.button() == Qt.LeftButton and r is not None and r.contains(e.position()):
            self.clicked.emit((e.position().x() - r.x()) / r.width(), (e.position().y() - r.y()) / r.height())

    def mouseMoveEvent(self, e):
        r = self._rect()
        self.hover = None
        if r is not None and r.contains(e.position()):
            h, w = self.depth.shape
            u = int((e.position().x() - r.x()) / r.width() * w)
            v = int((e.position().y() - r.y()) / r.height() * h)
            self.hover = (e.position(), float(self.depth[min(v, h - 1), min(u, w - 1)]))
        self.update()

    def leaveEvent(self, e):
        self.hover = None
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(T['void']))
        p.setFont(QFont(MONO, 8))
        r = self._rect()
        if r is None:
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(self.rect()).adjusted(12, 0, -12, 0), Qt.AlignCenter | Qt.TextWordWrap, self.note)
            p.end()
            return
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        p.drawImage(r, self.img)
        draw_marks(p, r, self.marks, self.mark_text)
        W, Hh = self.width(), self.height()
        lo, hi = self.rng
        g = QLinearGradient(60, 0, W - 60, 0)
        for i in range(0, 256, 32):
            g.setColorAt(i / 255, QColor(*TURBO[i]))
        g.setColorAt(1, QColor(*TURBO[255]))
        p.fillRect(QRectF(60, Hh - 18, W - 120, 8), g)
        p.setPen(QColor(T['fg3']))
        p.drawText(QRectF(4, Hh - 22, 52, 16), Qt.AlignRight | Qt.AlignVCenter, f'{lo:.1f} m')
        p.drawText(QRectF(W - 56, Hh - 22, 52, 16), Qt.AlignLeft | Qt.AlignVCenter, f'{hi:.1f} m')
        if self.hover:
            pos, d = self.hover
            text = f'{d:.2f} m' if math.isfinite(d) and d > 0 else 'NO DEPTH'
            tw = p.fontMetrics().horizontalAdvance(text) + 10
            x = min(pos.x() + 12, W - tw - 2)
            p.fillRect(QRectF(x, pos.y() - 8, tw, 16), QColor(0, 0, 0, 180))
            p.setPen(QColor('#ffffff'))
            p.drawText(QRectF(x, pos.y() - 8, tw, 16), Qt.AlignCenter, text)
        p.end()


def cloud_view():
    v = PointViewport(legend=False, counts=True, controls=False, flat_only=True)
    v.setMinimumSize(160, 100)
    v.set_view_state({'yaw': math.pi, 'pitch': 0.35, 'dist': 6.0, 'center': np.array([3.0, 0.0, 0.0])})  # behind the camera
    return v


def header_text(cam, st):
    """The cell's meta line: what rigd's status says (fps, drops, temperature, link), then the mode asked for. The label
    elides the middle when narrow, so fps, drops and the mode stay."""
    mode = f"{cam['resolution']} @ {cam['fps']}"
    if not (st and st.get('state') == 'running'):
        return f"{(st or {}).get('state', 'not running').upper()}  ·  {mode}"
    temp = (st.get('temperature_c') or {}).get('imu')
    link = st.get('link_mbps')
    parts = [f"{st.get('fps') or 0:.1f} FPS", f"{st.get('dropped') or 0} DROPPED"]
    parts += [f'{temp:.1f} °C'] if temp is not None else []
    parts += [('USB 3' if link >= 5000 else f'USB {link:g} MB/S') if link else 'LINK ?', mode]
    return '  ·  '.join(parts)


def depth_stats_text(st, live, gpu_mb):
    """The cell's depth line: valid % and median of the newest depth map (`live`: (valid fraction, median m or None)),
    then lynx-zed's depth rate (fps) and latency, the process's GPU memory and the mode that runs."""
    parts = []
    if live:
        parts += [f'VALID {live[0] * 100:.0f} %', f'MEDIAN {live[1]:.2f} M' if live[1] else 'MEDIAN —']
    parts.append(f"{st.get('depth_fps') or 0:.1f} FPS")
    if st.get('depth_latency_ms') is not None:
        parts.append(f"{st['depth_latency_ms']:.0f} MS")
    if gpu_mb:
        parts.append(f'GPU {gpu_mb} MB')
    if st.get('depth_mode'):
        parts.append(D.MODE_LABELS.get(st['depth_mode'], st['depth_mode']))
    return '  ·  '.join(parts)


def heavy_text(st):
    """A warning when depth costs more than this PC gives: depth below half its target rate, or the camera below 90 % of
    its fps. None when fine."""
    dt, ft = st.get('depth_hz_target') or 15, st.get('fps_target') or 30
    dfps, fps = st.get('depth_fps') or 0, st.get('fps') or 0
    if dfps < 0.5 * dt or fps < 0.9 * ft:
        return (f'DEPTH TOO HEAVY FOR THIS PC: depth {dfps:.1f} of {dt} fps, camera {fps:.1f} of {ft} fps. '
                'Pick a lighter mode or show depth on fewer cameras')
    return None


def depth_note(st, now_ns=None):
    """What the depth pane says while it has no depth map, from the camera's status."""
    if not st or st.get('state') != 'running':
        return 'CAMERA NOT RUNNING'
    state = st.get('depth', 'off')
    since = st.get('depth_switch_ns')
    secs = f'  {((now_ns or time.time_ns()) - since) / 1e9:.0f} S' if since else ''
    mode = D.MODE_LABELS.get(st.get('depth_target') or '', st.get('depth_target') or '')
    if state == 'starting' and mode:
        return f'OPENING CAMERA WITH {mode} DEPTH…{secs}'
    if state == 'preparing':
        return f'PREPARING {mode} MODEL…{secs}\nfirst use on this GPU: the SDK optimises it, a few minutes'
    if state == 'error' and st.get('depth_error'):
        return f"DEPTH UNAVAILABLE\n{st['depth_error']}"
    return DEPTH_TEXT.get(state, 'WAITING FOR DEPTH…')


class CameraCell(QFrame):
    def __init__(self, cam, settings):
        super().__init__()
        self.setObjectName('tile')
        self.cam, self.settings, self.serial = cam, settings, cam['serial']
        self.st, self.seq, self.cloud = None, None, None
        self.mode = settings.view_mode(self.serial)
        self.ds = settings.depth_settings(self.serial)
        self.frame = None  # newest (bgr, depth) from lynx-zed's depth preview
        self.live = None  # (valid fraction, median m) of that depth map
        self.seen = {}  # preset -> valid fraction last seen with it
        self.on_since = None  # when depth last came on (rates settle first)
        self.measuring, self.marks = False, []
        self.snap = None  # (kind, monotonic start) while a snapshot is asked for
        self.meta = ElidedLabel('meta')  # never forces the cell wider than its grid column
        self.dstats = ElidedLabel('metaw')
        self.heavy = L('', 'meta', wrap=True, color=T['warn'])
        names = [m for m, _ in MODES]
        self.modes = toggles([t for _, t in MODES], names.index(self.mode), self.set_mode)
        self.gear = QPushButton('DEPTH SETTINGS')
        self.gear.setObjectName('mt')
        self.gear.setCheckable(True)
        self.gear.setToolTip('Depth mode, confidence, fill, range, colour, point cloud, measure and snapshots for this camera')
        self.gear.clicked.connect(lambda _=False: self.toggle_panel())
        self.image = CameraView(self.serial)
        self.depth = DepthView()
        for v in (self.image, self.depth):
            v.clicked.connect(self.measure_click)
        self.split = QSplitter(Qt.Horizontal)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(3)
        self.split.addWidget(self.image)
        self.split.addWidget(self.depth)
        self.panel = DepthPanel(self)  # floats over the right of the panes (placed in resizeEvent): no width forced on the grid
        self.panel.setParent(self)
        self.panel.hide()
        self.panel.sync(self.ds)
        self.panel.set_valid(self.seen)
        self.panel.set_depth_live(False)
        head = V(H(L(f'ZED 2i  {self.serial}', 'h'), None, self.modes, self.gear, spacing=14), self.meta, self.dstats, self.heavy,
                 spacing=2)  # meta: the cell's full width
        v = V(head, self.split, spacing=8, margins=(10, 8, 10, 10))
        v.setStretch(1, 1)
        self.setLayout(v)
        self.timer = QTimer(self, interval=DEPTH_POLL_MS, timeout=self.poll)
        self.snap_timer = QTimer(self, interval=100, timeout=self.snap_poll)
        self.apply_mode()

    # ---------------------------------------------------------------- view mode
    def set_mode(self, i):
        self.modes.group.button(i).setChecked(True)
        self.mode = MODES[i][0]
        self.settings.set_view_mode(self.serial, self.mode)
        self.apply_mode()
        self.heartbeat()

    def uses_depth(self):
        return self.mode != 'image'

    def apply_mode(self):
        img, dep, cloud = SHOWS[self.mode]
        if cloud and self.cloud is None:  # a GL context only for cells that show a cloud
            self.cloud = cloud_view()
            self.cloud.set_point_size(self.ds['point_size'])
            self.split.addWidget(self.cloud)
        self.image.setVisible(bool(img))
        self.depth.setVisible(bool(dep))
        if self.cloud:
            self.cloud.setVisible(bool(cloud))
        if self.mode == 'sbs':
            self.split.setSizes([1000] * 3)
        if not self.uses_depth():
            self.depth.set_depth(None)
            self.seq = self.frame = self.live = None
        self.dstats.setVisible(self.uses_depth())
        self.heavy.setVisible(False)
        (self.timer.start if self.uses_depth() and self.isVisible() else self.timer.stop)()

    def heartbeat(self):
        """Keep lynx-zed's depth flag fresh, with this camera's settings, while it shows depth; remove it otherwise (rigd's
        status tick, and at once after an edit)."""
        shm.want_depth(self.serial, self.uses_depth(), D.capture_params(self.ds))

    # ---------------------------------------------------------------- settings panel
    def toggle_panel(self):
        self.panel.setVisible(not self.panel.isVisible())
        self.gear.setChecked(self.panel.isVisible())
        self.place_panel()

    def place_panel(self):
        g = self.split.geometry()
        w = min(DepthPanel.WIDTH, g.width())
        self.panel.setGeometry(g.right() + 1 - w, g.top(), w, g.height())
        self.panel.raise_()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self.place_panel()

    def edit(self, **kw):
        self.set_settings({**self.ds, **kw})

    def apply_preset(self, name):
        self.set_settings(D.preset(name, self.ds))

    def reset_depth(self):
        self.set_settings(dict(D.DEFAULTS))

    def set_settings(self, s):
        """Save `s` for this camera, show it, redraw with it and send it to lynx-zed now."""
        self.ds = D.normalize(s)
        self.settings.set_depth_settings(self.serial, self.ds)
        self.panel.sync(self.ds)
        if self.cloud:
            self.cloud.set_point_size(self.ds['point_size'])
        self.seq = None  # redraw the newest frame with the new colours
        if self.uses_depth():
            self.heartbeat()
            self.poll()

    # ---------------------------------------------------------------- measure tool
    def set_measure(self, on):
        self.measuring = on
        for v in (self.image, self.depth):
            v.setCursor(Qt.CrossCursor if on else Qt.ArrowCursor)
        if not on:
            self.clear_measure()

    def clear_measure(self):
        self.marks = []
        self.show_marks()

    def measure_click(self, nx, ny):
        """A click on the image or depth pane while measuring: the point's XYZ from the newest depth map (a third click
        starts over)."""
        if not self.measuring:
            return
        if len(self.marks) == 2:
            self.marks = []
        xyz, intr = None, (self.st or {}).get('intrinsics')
        if self.frame is not None and intr:
            d = self.frame[1]
            xyz = D.pick(d, nx, ny, K_of(intr, (d.shape[1], d.shape[0])))
        self.marks.append((nx, ny, xyz))
        self.show_marks()

    def show_marks(self):
        text = measure_text(self.marks) if self.marks else ('CLICK A POINT' if self.measuring else None)
        for v in (self.image, self.depth):
            v.marks, v.mark_text = [(m[0], m[1]) for m in self.marks], text
            v.update()

    # ---------------------------------------------------------------- snapshots
    def save_snapshot(self, kind):
        if (self.st or {}).get('depth') != 'on' or self.snap:
            return
        self.snap = (kind, time.monotonic())
        shm.want_snapshot(self.serial)
        self.panel.saved.setText('SAVING…')
        self.snap_timer.start()

    def snap_poll(self):
        kind, t0 = self.snap
        if os.path.exists(shm.snap_flag(self.serial)):
            if time.monotonic() - t0 < SNAP_TIMEOUT_S:
                return
            try:
                os.unlink(shm.snap_flag(self.serial))
            except FileNotFoundError:
                pass
            self.panel.saved.setText('NOT SAVED: the camera did not send a full-resolution frame (is depth on?)')
        else:
            r = shm.read(shm.snap_path(self.serial), depth=True)
            intr = (self.st or {}).get('intrinsics')
            if r is None or not intr:
                self.panel.saved.setText('NOT SAVED: no snapshot frame')
            else:
                bgr, depth, ts, _ = r
                try:
                    paths = write_snapshot(Path(self.settings.recordings_root) / 'snapshots', self.serial, kind, bgr, depth,
                                           intr, D.capture_params(self.ds), ts)
                    self.panel.saved.setText(f'SAVED {depth.shape[1]}x{depth.shape[0]} to {os.path.dirname(paths[0])}/\n'
                                             + '\n'.join(os.path.basename(p) for p in paths))
                except OSError as e:
                    self.panel.saved.setText(f'NOT SAVED: {e}')
        self.snap = None
        self.snap_timer.stop()

    # ---------------------------------------------------------------- status and frames
    def set_status(self, st):
        self.st = st
        self.image.set_status(st)
        self.meta.set_full(header_text(self.cam, st))
        running = (st or {}).get('state') == 'running'
        state = (st or {}).get('depth', 'off') if running else None
        self.depth.note = depth_note(st)
        self.depth.setToolTip(st.get('depth_error') or '' if state == 'error' else '')
        if state != 'on':
            self.on_since = None
            self.frame = self.live = None
            if self.depth.img is not None:
                self.depth.set_depth(None)  # never a frozen depth map as live
                if self.cloud:
                    self.cloud.set_layers([])
        elif self.on_since is None:
            self.on_since = time.monotonic()
        self.panel.set_depth_live(state == 'on')
        on = state == 'on'
        self.dstats.set_full(depth_stats_text(st, self.live, GPU.by_pid.get((st or {}).get('pid'))) if on else '')
        warn = heavy_text(st) if on and time.monotonic() - self.on_since > HEAVY_AFTER_S else None
        self.heavy.setText(warn or '')
        self.heavy.setVisible(bool(warn) and self.uses_depth())
        if on and self.live and st.get('depth_settings') == D.init_params(self.ds):  # the applied settings, not a pending switch
            for name in D.PRESETS:
                if D.matches(name, self.ds):
                    self.seen[name] = self.live[0]
            self.panel.set_valid(self.seen)
        self.depth.update()

    def showEvent(self, e):
        (self.timer.start if self.uses_depth() else self.timer.stop)()
        super().showEvent(e)

    def hideEvent(self, e):
        self.timer.stop()
        super().hideEvent(e)

    def poll(self):
        if (self.st or {}).get('depth') != 'on':
            return
        r = shm.latest_depth(self.serial)
        if r is None or r[3] == self.seq:
            return
        bgr, depth, _, self.seq = r
        self.frame = (bgr, depth)
        self.live = D.stats(depth)
        s = self.ds
        fixed = None if s['cmap_auto'] else (s['cmap_min'], s['cmap_max'])
        if self.depth.isVisible():
            self.depth.set_depth(depth, fixed)
        intr = self.st.get('intrinsics')
        if self.cloud and self.cloud.isVisible() and intr:
            xyz, rgb = depth_points(depth, bgr, K_of(intr, (depth.shape[1], depth.shape[0])), step=s['density'])
            rng = fixed or (self.depth.rng if self.depth.img is not None else depth_range(depth))
            self.cloud.set_layers([('cam', xyz, None, cloud_colours(xyz, rgb, s['cloud_colour'], rng))])


class CamerasWorkspace(QWidget):
    """Cells for the enabled cameras in `grid_shape`; `sync` rebuilds them when the configured set changes."""

    def __init__(self, settings):
        super().__init__()
        self.settings, self.cells, self.shown = settings, {}, None
        self.grid = QGridLayout(self)
        self.grid.setContentsMargins(18, 12, 18, 18)
        self.grid.setSpacing(8)
        self.empty = L('No cameras enabled. Add a ZED 2i on the Devices tab.', 'meta')
        self.empty.setAlignment(Qt.AlignCenter)
        self.grid.addWidget(self.empty, 0, 0)

    def sync(self, cams):
        shown = tuple((c['serial'], c['resolution'], c['fps']) for c in cams)
        if shown == self.shown:
            return
        self.shown = shown
        for c in self.cells.values():
            c.setParent(None)
            c.deleteLater()
        self.cells = {}
        rows, cols = grid_shape(len(cams))
        for i, c in enumerate(cams):
            cell = self.cells[c['serial']] = CameraCell(c, self.settings)
            self.grid.addWidget(cell, i // cols, i % cols)
        for r in range(self.grid.rowCount()):  # rows and columns left from a larger set take no space
            self.grid.setRowStretch(r, int(r < max(rows, 1)))
        for c in range(self.grid.columnCount()):
            self.grid.setColumnStretch(c, int(c < max(cols, 1)))
        self.empty.setVisible(not cams)

    def on_status(self, zed):
        """rigd's `zed` status ({serial: entry}, {} when rigd is not running)."""
        if any(c.uses_depth() for c in self.cells.values()):
            GPU.poll()
        for serial, cell in self.cells.items():
            cell.set_status(zed.get(str(serial)))
            cell.heartbeat()
