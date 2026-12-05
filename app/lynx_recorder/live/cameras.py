"""The Live tab's Cameras viewer, laid out like ZED Depth Viewer and made for any number of cameras.

Top bar: ONE (the chosen camera) or ALL (every enabled camera, one row each), the camera chooser (ID: the active camera,
the one DEPTH SETTINGS, the resolution / fps pickers and CONFIDENCE 95 act on; click a row in ALL to make it active),
resolution and fps (stored like the Devices tile and applied by restarting the preview, never while recording).
Left: per camera a VIEW pane (LEFT, RIGHT, LEFT + RIGHT) and a MEASURE pane (DEPTH, CONFIDENCE, NORMALS), stacked for ONE,
side by side in a row for ALL. Right: one point cloud of the shown cameras with ZED Depth Viewer's tickboxes (DEPTH
SHADING, LIDAR VIEW, IMU ORIENTATION, CONFIDENCE 95, VOXEL DOWNSAMPLE), per-camera tickboxes in ALL, and the point size.

Depth is off by default and costs nothing until a camera's DEPTH is switched on: then the camera keeps lynx-zed's depth flag
fresh (`shm.want_depth`, a heartbeat on rigd's status tick, carrying its depth settings) and lynx-zed re-opens it with
depth; off removes the flag. RIGHT, LEFT + RIGHT, CONFIDENCE and NORMALS are asked for the same way (`shm.want_view`) and
cost nothing otherwise. While recording lynx-zed keeps depth paused (it would cost frames) and the camera says so. The
depth map and the image of the same grab come from `shm.latest_depth` (<= 640 px).

The cloud is drawn in the active camera's frame (viewport axes: x forward, y left, z up), levelled by its IMU roll and
pitch when IMU ORIENTATION is on (yaw is left out: the ZED's is not referenced). Other cameras are fused into it through
their camera-lidar calibrations (T_active_lidar @ inv(T_cam_lidar)); an uncalibrated one is placed beside it, levelled by
its own IMU, and the cloud says so. LIDAR VIEW adds the lidar points through the active camera's calibration. Each camera's
axes are drawn at its origin (red forward, green left, blue up). Snapshots use one full-resolution frame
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
from PySide6.QtCore import QEvent, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QLinearGradient, QPainter
from PySide6.QtWidgets import (QBoxLayout, QCheckBox, QComboBox, QFrame, QPushButton, QScrollArea, QSizePolicy, QSplitter,
                               QVBoxLayout, QWidget)

from ..calib.camlidar_flow import K_of, saved_T
from ..fonts import MONO
from ..orient import euler, quat_from_tilt, quat_to_R
from ..system.usb import ZED2I_MODES
from ..theme import T
from ..viewport import PointViewport
from ..widgets import ElidedLabel, H, L, V, toggles
from ..zed import depth as D
from ..zed import shm
from .camera import CameraView, draw_marks
from .depth_panel import DepthPanel
from .quality import zed_quat

VIEWS = (('left', 'LEFT'), ('right', 'RIGHT'), ('sbs', 'LEFT + RIGHT'))  # shm.VIEWS
MEASURES = (('depth', 'DEPTH'), ('confidence', 'CONFIDENCE'), ('normals', 'NORMALS'))  # shm.MEASURES
MEASURE_CAPTION = {'confidence': 'CONFIDENCE  ·  BRIGHT = CONFIDENT', 'normals': 'SURFACE NORMALS'}
MAX_POINTS = 200_000  # the whole cloud, shared by the cameras in it
VOXEL_M = 0.05
BESIDE_M = 3.0  # an uncalibrated camera's cloud sits this far to the right of the previous one
AXIS_M = 0.4
DEPTH_POLL_MS = 66
DEPTH_TEXT = {'off': 'DEPTH OFF: switch DEPTH on above', 'starting': 'STARTING DEPTH…', 'paused': 'DEPTH PAUSED WHILE RECORDING',
              'error': 'DEPTH UNAVAILABLE', 'preparing': 'PREPARING DEPTH MODEL…'}
SNAP_TIMEOUT_S = 5.0
GPU_POLL_S = 5.0
HEAVY_AFTER_S = 4.0  # a mode's rates settle this long after it opened before the cell judges them


CAM_TO_VIEW = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # camera (x right, y down, z forward) -> viewport


def level_R(quat_xyzw):
    """Viewport-frame rotation levelling a camera by its IMU roll and pitch (lynx-zed's `imu_quat_xyzw`); yaw left out."""
    roll, pitch, _ = euler(quat_to_R(zed_quat(quat_xyzw)))
    return quat_to_R(quat_from_tilt(roll, pitch))


def _h(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def cloud_frames(serials, active, T, quat, imu):
    """Where each camera's points go in the cloud: ({serial: (M 4x4 camera frame -> cloud, fused)}, lidar M or None).
    The cloud is the active camera's viewport frame, levelled by its IMU when `imu`. A camera with a T_cam_lidar (`T`) is
    fused when the active one has one too; any other is `fused` False, placed BESIDE_M further right each, levelled by its
    own IMU. `quat`: serial -> imu_quat_xyzw or None. The lidar (Livox frame) needs the active camera's T."""
    lev = lambda s: level_R(quat[s]) if imu and quat.get(s) is not None else np.eye(3)
    base = _h(lev(active) @ CAM_TO_VIEW)
    Ta, out, k = T.get(active), {}, 0
    for s in serials:
        if s == active:
            out[s] = (base, True)
        elif Ta is not None and T.get(s) is not None:
            out[s] = (base @ Ta @ np.linalg.inv(T[s]), True)
        else:
            k += 1
            out[s] = (_h(lev(s) @ CAM_TO_VIEW, (0, -k * BESIDE_M, 0)), False)
    return out, (None if Ta is None else base @ Ta)


def apply(M, xyz):
    return (xyz @ M[:3, :3].T + M[:3, 3]).astype(np.float32)


def axes_points(M, n=40, length=AXIS_M):
    """(xyz, rgb) of a camera's forward / left / up axes (red, green, blue) at its origin, M as from cloud_frames."""
    t = np.linspace(0, length, n)[:, None]
    body = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # forward, left, up in the camera frame
    xyz = np.vstack([t * b for b in body])
    rgb = np.repeat(np.array([[235, 64, 52], [60, 200, 90], [70, 130, 245]], np.uint8), n, axis=0)
    return apply(M, xyz), rgb


def voxel(xyz, rgb, size=VOXEL_M):
    """One point (the first) per `size` cube."""
    if not len(xyz):
        return xyz, rgb
    k = np.floor(xyz / size).astype(np.int64)
    k -= k.min(0)
    span = k.max(0) + 1
    _, i = np.unique((k[:, 0] * span[1] + k[:, 1]) * span[2] + k[:, 2], return_index=True)
    return xyz[i], rgb[i]


def shade(z, rgb, on, rng):
    """Point colours: the image's, or with DEPTH SHADING turbo over the camera depth `z` across `rng` (near = blue)."""
    if not on or not len(z):
        return rgb
    lo, hi = rng
    return TURBO[np.clip((z - lo) / max(hi - lo, 1e-6) * 255, 0, 255).astype(np.uint8)]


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
    `set_alt(bgr, caption)` shows another image of the same grab (confidence, normals) in its place, the hover still
    reading the depth. `clicked`, `marks` and `mark_text`: the measure tool, as on CameraView."""
    clicked = Signal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.depth = self.img = self.alt = None
        self.alt_caption = ''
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

    def set_alt(self, bgr, caption=''):
        """Show `bgr` (uint8, the depth map's size) instead of the coloured depth; None goes back to the depth."""
        self.alt = None if bgr is None else QImage(bgr.data, bgr.shape[1], bgr.shape[0], bgr.shape[1] * 3,
                                                   QImage.Format_BGR888).copy()
        self.alt_caption = caption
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
        e.ignore()  # the camera's row sees the click too (it makes the camera active)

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
        p.drawImage(r, self.alt if self.alt is not None else self.img)
        draw_marks(p, r, self.marks, self.mark_text)
        W, Hh = self.width(), self.height()
        if self.alt is not None:
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(0, Hh - 22, W, 16), Qt.AlignCenter, self.alt_caption)
            self._hover(p, W)
            p.end()
            return
        lo, hi = self.rng
        g = QLinearGradient(60, 0, W - 60, 0)
        for i in range(0, 256, 32):
            g.setColorAt(i / 255, QColor(*TURBO[i]))
        g.setColorAt(1, QColor(*TURBO[255]))
        p.fillRect(QRectF(60, Hh - 18, W - 120, 8), g)
        p.setPen(QColor(T['fg3']))
        p.drawText(QRectF(4, Hh - 22, 52, 16), Qt.AlignRight | Qt.AlignVCenter, f'{lo:.1f} m')
        p.drawText(QRectF(W - 56, Hh - 22, 52, 16), Qt.AlignLeft | Qt.AlignVCenter, f'{hi:.1f} m')
        self._hover(p, W)
        p.end()

    def _hover(self, p, W):
        if self.hover:
            pos, d = self.hover
            text = f'{d:.2f} m' if math.isfinite(d) and d > 0 else 'NO DEPTH'
            tw = p.fontMetrics().horizontalAdvance(text) + 10
            x = min(pos.x() + 12, W - tw - 2)
            p.fillRect(QRectF(x, pos.y() - 8, tw, 16), QColor(0, 0, 0, 180))
            p.setPen(QColor('#ffffff'))
            p.drawText(QRectF(x, pos.y() - 8, tw, 16), Qt.AlignCenter, text)


def header_text(cam, st):
    """The cell's meta line: what rigd's status says (fps, drops, temperature, link), then the mode asked for. The label
    elides the middle when narrow, so fps, drops and the mode stay."""
    mode = f"{cam['resolution']} @ {cam['fps']}"
    if not (st and st.get('state') == 'running'):
        return f"{(st or {}).get('state', 'not running').upper()}  ·  {mode}"
    temp = (st.get('temperature_c') or {}).get('imu')
    link = st.get('link_mbps')
    lat = (st.get('latency_ms') or {}).get('mean')  # image timestamp -> host, mean over lynx-zed's last second
    parts = [f"{st.get('fps') or 0:.1f} FPS"] + ([f'{lat:.0f} MS LATENCY'] if lat is not None else []) + [f"{st.get('dropped') or 0} DROPPED"]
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
        parts.append(f"{st['depth_latency_ms']:.0f} MS LATENCY")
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


def combo(items, current, cb, tip=''):
    c = QComboBox()
    for k, t in items:
        c.addItem(t, k)
    c.setCurrentIndex(max(0, [k for k, _ in items].index(current)) if current in [k for k, _ in items] else 0)
    c.setToolTip(tip)
    c.activated.connect(lambda i: cb(c.itemData(i)))
    return c


class CameraCell(QFrame):
    """One camera: its header (name, DEPTH switch, status and depth lines), the VIEW pane and the MEASURE pane, stacked
    (`set_compact(False)`) or side by side (True). Owns the camera's depth settings, DEPTH SETTINGS panel (placed by the
    workspace), measure tool and snapshots; `poll` reads its newest depth frame into `frame` for the shared cloud."""

    def __init__(self, cam, settings, on_activate=None):
        super().__init__()
        self.setObjectName('tile')
        self.cam, self.settings, self.serial = cam, settings, cam['serial']
        self.on_activate = on_activate or (lambda s, panel=False: None)
        self.st, self.seq, self.mseq = None, None, None
        self.depth_on = settings.view_mode(self.serial) != 'image'
        self.view, self.measure = settings.cam_view(self.serial)
        self.ds = settings.depth_settings(self.serial)
        self.frame = None  # newest (bgr, depth) from lynx-zed's depth preview
        self.fresh = False  # a frame the cloud has not drawn yet
        self.live = None  # (valid fraction, median m) of that depth map
        self.seen = {}  # preset -> valid fraction last seen with it
        self.on_since = None  # when depth last came on (rates settle first)
        self.measuring, self.marks = False, []
        self.snap = None  # (kind, monotonic start) while a snapshot is asked for
        self.title = L(f'ZED 2i  {self.serial}', 'h')
        self.dbtn = QPushButton('DEPTH')
        self.dbtn.setObjectName('mt')
        self.dbtn.setCheckable(True)
        self.dbtn.setChecked(self.depth_on)
        self.dbtn.setToolTip('Compute depth for this camera (re-opens it, about 2 s of preview; costs GPU)')
        self.dbtn.toggled.connect(self.set_depth)
        self.meta = ElidedLabel('meta')  # never forces the cell wider than its column
        self.dstats = ElidedLabel('metaw')
        self.heavy = L('', 'meta', wrap=True, color=T['warn'])
        self.vpick = combo(VIEWS, self.view, self.set_view, 'Left image, right image, or both side by side')
        self.mpick = combo(MEASURES, self.measure, self.set_measure_kind,
                           'Depth map, the SDK\'s confidence (bright = confident) or surface normals; needs DEPTH')
        self.image = CameraView(self.serial)
        self.depth = DepthView()
        for v in (self.image, self.depth):
            v.clicked.connect(self.measure_click)
        self.panel = DepthPanel(self)  # floats over the cloud (placed by the workspace)
        self.panel.hide()
        self.panel.title.setText(f'DEPTH SETTINGS  ·  {self.serial}')
        self.panel.sync(self.ds)
        self.panel.set_valid(self.seen)
        self.panel.set_depth_live(False)
        pane = lambda name, pick, view: V(H(L(name, 'meta'), pick, None, spacing=8), view, spacing=4)
        self.body = QVBoxLayout()  # direction switched by set_compact
        self.body.setSpacing(10)
        self.body.addLayout(pane('VIEW', self.vpick, self.image), 1)
        self.body.addLayout(pane('MEASURE', self.mpick, self.depth), 1)
        head = V(H(self.title, self.dbtn, None, spacing=12), self.meta, self.dstats, self.heavy, spacing=2)
        v = V(head, self.body, spacing=8, margins=(10, 8, 10, 10))
        v.setStretch(1, 1)
        self.setLayout(v)
        self.snap_timer = QTimer(self, interval=100, timeout=self.snap_poll)
        self.apply_view()

    def set_compact(self, on):
        """ALL: VIEW and MEASURE side by side (one row per camera); ONE: stacked, as ZED Depth Viewer."""
        self.body.setDirection(QBoxLayout.LeftToRight if on else QBoxLayout.TopToBottom)

    def set_active(self, on):
        self.setProperty('active', on)
        self.title.setStyleSheet(f"color: {T['acc_ink']};" if on else '')

    def mousePressEvent(self, e):
        self.on_activate(self.serial)
        super().mousePressEvent(e)

    # ---------------------------------------------------------------- depth, view and measure choice
    def uses_depth(self):
        return self.depth_on

    def set_depth(self, on):
        self.depth_on = on
        self.settings.set_view_mode(self.serial, 'depth' if on else 'image')
        self.apply_view()
        self.heartbeat()

    def set_view(self, view):
        self.view = view
        self.settings.set_cam_view(self.serial, self.view, self.measure)
        self.apply_view()
        self.heartbeat()

    def set_measure_kind(self, measure):
        self.measure = measure
        self.settings.set_cam_view(self.serial, self.view, self.measure)
        self.mseq = None
        self.depth.set_alt(None)
        self.apply_view()
        self.heartbeat()

    def apply_view(self):
        src = None if self.view == 'left' else shm.view_path(self.serial)
        if src != self.image.source:
            self.image.source, self.image.seq, self.image.img = src, None, None  # never the other view's last image
        for pick, k, items in ((self.vpick, self.view, VIEWS), (self.mpick, self.measure, MEASURES)):
            pick.setCurrentIndex([n for n, _ in items].index(k))
        if not self.depth_on:
            self.depth.set_depth(None)
            self.depth.set_alt(None)
            self.seq = self.mseq = self.frame = self.live = None
            self.fresh = True  # the cloud drops this camera
        self.dbtn.setChecked(self.depth_on)
        self.mpick.setEnabled(self.depth_on)
        self.dstats.setVisible(self.depth_on)
        self.heavy.setVisible(False)

    def heartbeat(self):
        """Keep lynx-zed's flags fresh while this camera shows depth or more than LEFT + DEPTH, remove them otherwise (rigd's
        status tick, and at once after an edit)."""
        shm.want_depth(self.serial, self.depth_on, D.capture_params(self.ds))
        shm.want_view(self.serial, self.view, self.measure if self.depth_on else 'depth')

    # ---------------------------------------------------------------- settings panel
    def toggle_panel(self):
        self.panel.setVisible(not self.panel.isVisible())
        self.on_activate(self.serial, panel=True)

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
        self.seq = None  # redraw the newest frame with the new colours
        if self.depth_on:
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
        """A click on the left image or the measure pane while measuring: the point's XYZ from the newest depth map (a third
        click starts over)."""
        if not self.measuring or (self.view != 'left' and self.sender() is self.image):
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
            on_left = v is self.depth or self.view == 'left'
            v.marks, v.mark_text = ([(m[0], m[1]) for m in self.marks] if on_left else []), text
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
        self.depth.note = depth_note(st) if self.depth_on else 'DEPTH OFF: switch DEPTH on above'
        self.depth.setToolTip(st.get('depth_error') or '' if state == 'error' else '')
        if state != 'on':
            self.on_since = None
            if self.frame is not None or self.depth.img is not None:
                self.frame = self.live = None
                self.fresh = True  # never a frozen depth map or cloud as live
                self.depth.set_depth(None)
                self.depth.set_alt(None)
        elif self.on_since is None:
            self.on_since = time.monotonic()
        self.panel.set_depth_live(state == 'on')
        on = state == 'on'
        self.dstats.set_full(depth_stats_text(st, self.live, GPU.by_pid.get((st or {}).get('pid'))) if on else '')
        warn = heavy_text(st) if on and time.monotonic() - self.on_since > HEAVY_AFTER_S else None
        self.heavy.setText(warn or '')
        self.heavy.setVisible(bool(warn) and self.depth_on)
        if on and self.live and st.get('depth_settings') == D.init_params(self.ds):  # the applied settings, not a pending switch
            for name in D.PRESETS:
                if D.matches(name, self.ds):
                    self.seen[name] = self.live[0]
            self.panel.set_valid(self.seen)
        self.depth.update()

    def poll(self):
        """Read the newest depth frame (and confidence / normals image); True when there was a new one."""
        if (self.st or {}).get('depth') != 'on':
            return False
        if self.measure != 'depth':
            m = shm.read(shm.measure_path(self.serial))
            if m is not None and m[2] != self.mseq:
                self.mseq = m[2]
                self.depth.set_alt(m[0], MEASURE_CAPTION[self.measure])
        r = shm.latest_depth(self.serial)
        if r is None or r[3] == self.seq:
            return False
        bgr, depth, _, self.seq = r
        self.frame, self.fresh = (bgr, depth), True
        self.live = D.stats(depth)
        s = self.ds
        self.depth.set_depth(depth, None if s['cmap_auto'] else (s['cmap_min'], s['cmap_max']))
        return True


class CamerasWorkspace(QWidget):
    """The viewer: top bar, the camera rows (left, scrolling when many) and the shared cloud (right) in a splitter.
    `sync(cams)` follows the enabled cameras; `on_status(zed)` rigd's per-camera status; `on_lidar(pts)` the newest lidar
    points (Livox frame) while LIDAR VIEW is on; `set_recording(on)` locks the resolution pickers. `on_mode(serial,
    resolution, fps)`: the owner stores a camera's new mode and restarts the preview."""

    def __init__(self, settings, on_mode=None):
        super().__init__()
        self.settings, self.on_mode, self.cells, self.order = settings, on_mode, {}, []
        self.opt, self.T, self.lidar, self.dirty, self.recording = settings.cams_ws, {}, None, False, False
        self.layout_t = toggles(['ONE', 'ALL'], 0 if self.opt['layout'] == 'one' else 1, self.set_layout)
        self.layout_t.setToolTip('ONE: the chosen camera, as ZED Depth Viewer. ALL: every camera, one row each, one cloud')
        self.pick = QComboBox()
        self.pick.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self.pick.setToolTip('The active camera: DEPTH SETTINGS, the mode and CONFIDENCE 95 act on it; the cloud is in its frame')
        self.pick.activated.connect(lambda i: self.set_active(self.pick.itemData(i)))
        self.res, self.fps = QComboBox(), QComboBox()
        self.res.addItems(list(ZED2I_MODES))
        self.res.activated.connect(lambda _: self.mode_changed(True))
        self.fps.activated.connect(lambda _: self.mode_changed(False))
        for w in (self.res, self.fps):
            w.setToolTip('Resolution and frame rate of the active camera (restarts the preview; not while recording)')
        self.sn = L('', 'meta')
        self.gear = QPushButton('DEPTH SETTINGS')
        self.gear.setObjectName('mt')
        self.gear.setCheckable(True)
        self.gear.setToolTip('Depth mode, confidence, fill, range, colour, measure and snapshots of the active camera')
        self.gear.clicked.connect(lambda _=False: self.cells[self.active].toggle_panel() if self.active in self.cells else None)
        bar = H(self.layout_t, L('ID', 'meta'), self.pick, self.res, self.fps, self.sn, None, self.gear, spacing=10)

        self.rows = QWidget()
        self.rows_v = QVBoxLayout(self.rows)
        self.rows_v.setContentsMargins(0, 0, 0, 0)
        self.rows_v.setSpacing(8)
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setWidget(self.rows)
        self.scroll.setMinimumWidth(320)
        self.cloud = PointViewport(legend=False, counts=True, controls=False, flat_only=True)
        self.cloud.setMinimumSize(240, 200)
        self.cloud.set_view_state({'yaw': math.pi, 'pitch': 0.3, 'dist': 3.5, 'center': np.array([1.5, 0.0, 0.0])})  # behind the camera
        self.cloud.set_point_size(self.opt['point_size'])
        self.cloud.installEventFilter(self)
        self.boxes = QWidget(self.cloud)  # ZED Depth Viewer's tickboxes, over the cloud's top-left corner
        bv = QVBoxLayout(self.boxes)
        bv.setContentsMargins(14, 10, 0, 0)
        bv.setSpacing(4)
        bv.addWidget(L('POINT CLOUD', 'meta'))
        tips = {'shading': 'Colour the points by depth (turbo, near = blue) instead of the image',
                'lidar': 'Add the lidar points, through the active camera\'s camera-lidar calibration',
                'imu': 'Level the cloud by the camera\'s IMU roll and pitch; axes show each camera (red forward, green left, '
                       'blue up)',
                'conf': 'Confidence threshold 95 (drops the least certain pixels) instead of 100 (keeps all) on the shown '
                        'cameras',
                'voxel': f'One point per {VOXEL_M * 100:.0f} cm cube: lighter, evenly spread'}
        self.ticks = {}
        for k, t in (('shading', 'DEPTH SHADING'), ('lidar', 'LIDAR VIEW'), ('imu', 'IMU ORIENTATION'),
                     ('conf', 'CONFIDENCE 95'), ('voxel', 'VOXEL DOWNSAMPLE')):
            b = self.ticks[k] = QCheckBox(t)
            b.setToolTip(tips[k])
            if k != 'conf':
                b.setChecked(bool(self.opt[k]))
            b.toggled.connect(lambda on, k=k: self.tick_changed(k, on))
            bv.addWidget(b)
        self.cam_ticks = QWidget()  # ALL: which cameras the cloud shows
        self.cam_ticks_v = QVBoxLayout(self.cam_ticks)
        self.cam_ticks_v.setContentsMargins(0, 6, 0, 0)
        self.cam_ticks_v.setSpacing(4)
        bv.addWidget(self.cam_ticks)
        self.note = L('', 'meta', wrap=True, color=T['warn'])
        bv.addWidget(self.note)
        self.boxes.setAttribute(Qt.WA_TranslucentBackground)
        self.zoom = QWidget(self.cloud)  # point size, bottom-left as ZED Depth Viewer's
        self.zoom.setAttribute(Qt.WA_TranslucentBackground)
        minus, plus = QPushButton('−'), QPushButton('+')
        self.size_l = L('', 'metaw')
        for b, d in ((minus, -0.5), (plus, 0.5)):
            b.setObjectName('mt')
            b.setToolTip('Point size')
            b.clicked.connect(lambda _=False, d=d: self.set_point_size(self.opt['point_size'] + d))
        self.zoom.setLayout(H(minus, self.size_l, plus, spacing=6, margins=(14, 0, 0, 12)))
        self.size_l.setText(f"{self.opt['point_size']:.1f}")

        self.split = QSplitter(Qt.Horizontal)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(3)
        self.split.addWidget(self.scroll)
        self.split.addWidget(self.cloud)
        self.split.setStretchFactor(1, 1)
        if len(self.opt['split']) == 2:
            self.split.setSizes(self.opt['split'])
        self.split.splitterMoved.connect(lambda *_: self.save(split=self.split.sizes()))
        self.empty = L('No cameras enabled. Add a ZED 2i on the Devices tab.', 'note')
        self.empty.setAlignment(Qt.AlignCenter)
        v = V(bar, self.split, self.empty, spacing=10, margins=(18, 12, 18, 18))
        v.setStretch(1, 1)
        self.setLayout(v)
        self.active, self.bar_mode = None, None
        self.timer = QTimer(self, interval=DEPTH_POLL_MS, timeout=self.tick)
        self.sync([])

    # ---------------------------------------------------------------- options
    def save(self, **kw):
        self.opt.update(kw)
        self.settings.cams_ws = self.opt

    def set_point_size(self, px):
        px = min(10.0, max(1.0, px))
        self.save(point_size=px)
        self.cloud.set_point_size(px)
        self.size_l.setText(f'{px:.1f}')

    def tick_changed(self, k, on):
        if k == 'conf':  # a depth setting of the shown cameras, not a view option
            for c in self.shown_cells():
                c.edit(confidence=95 if on else 100)
            return
        self.save(**{k: on})
        if k == 'lidar' and not on:
            self.lidar = None
        self.dirty = True
        self.draw_cloud()

    def set_layout(self, i):
        self.save(layout=('one', 'all')[i])
        self.arrange()

    def set_active(self, serial, panel=False):
        """Make `serial` the active camera (a click on its row, the chooser, its DEPTH SETTINGS)."""
        if serial not in self.cells:
            return
        was, self.active = self.active, serial
        self.save(active=serial)
        if panel:  # one panel at a time: the active camera's
            on = self.cells[serial].panel.isVisible()
            for s, c in self.cells.items():
                c.panel.setVisible(on and s == serial)
        elif was != serial:
            for c in self.cells.values():
                c.panel.hide()
        if was != serial and self.opt['layout'] == 'one':
            self.arrange()
        self.refresh_bar()
        self.dirty = True

    def mode_changed(self, res_changed):
        cam = self.cells[self.active].cam if self.active in self.cells else None
        if not cam or not self.on_mode:
            return
        res = self.res.currentText()
        if res_changed:
            self.fill_fps(res, cam['fps'])
        fps = int(self.fps.currentText())
        if (res, fps) != (cam['resolution'], cam['fps']):
            self.on_mode(self.active, res, fps)

    def fill_fps(self, res, want):
        allowed = ZED2I_MODES[res][2]
        self.fps.clear()
        self.fps.addItems([str(f) for f in allowed])
        self.fps.setCurrentText(str(want if want in allowed else 30 if 30 in allowed else allowed[-1]))

    def set_recording(self, on):
        if on != getattr(self, 'recording', False):  # a recording turns the images off; it ending turns them back on
            for c in self.cells.values():
                c.image.set_recording(on)
        self.recording = on
        self.refresh_bar()

    # ---------------------------------------------------------------- cameras
    def shown_cells(self):
        if self.opt['layout'] == 'all':
            return [self.cells[s] for s in self.order]
        return [self.cells[self.active]] if self.active in self.cells else []

    def sync(self, cams):
        """Rows for the enabled cameras: rebuilt when the set changes; a new mode only updates the row's camera."""
        serials = [c['serial'] for c in cams]
        if serials != self.order:
            for c in self.cells.values():
                c.panel.setParent(None)
                c.panel.deleteLater()
                c.setParent(None)
                c.deleteLater()
            self.cells, self.order = {}, serials
            for c in cams:
                cell = self.cells[c['serial']] = CameraCell(c, self.settings, self.set_active)
                cell.image.set_recording(self.recording)
                cell.panel.setParent(self)
                cell.panel.hide()
                self.rows_v.addWidget(cell, 1)
            while self.cam_ticks_v.count():
                w = self.cam_ticks_v.takeAt(0).widget()
                w.setParent(None)
                w.deleteLater()
            for s in serials:
                b = QCheckBox(f'ZED {s}')
                b.setChecked(s not in self.opt['hidden'])
                b.setToolTip('Show this camera in the cloud')
                b.toggled.connect(lambda on, s=s: self.hide_camera(s, not on))
                self.cam_ticks_v.addWidget(b)
            self.active = self.opt['active'] if self.opt['active'] in self.cells else (serials[0] if serials else None)
            self.pick.clear()
            for s in serials:
                self.pick.addItem(f'ZED 2i  ·  {s}', s)
        for c in cams:
            self.cells[c['serial']].cam = c
        self.T = {s: saved_T(s) for s in serials}  # re-read on every sync: a new calibration applies
        self.empty.setVisible(not cams)
        self.split.setVisible(bool(cams))
        self.arrange()

    def hide_camera(self, s, hidden):
        self.save(hidden=sorted(set(self.opt['hidden']) - {s} | ({s} if hidden else set())))
        self.dirty = True
        self.draw_cloud()

    def arrange(self):
        """Show the active camera's row (ONE) or every row (ALL), compact in ALL."""
        all_ = self.opt['layout'] == 'all'
        for s, c in self.cells.items():
            c.setVisible(all_ or s == self.active)
            c.set_compact(all_ and len(self.cells) > 1)
            c.set_active(all_ and s == self.active and len(self.cells) > 1)
        self.cam_ticks.setVisible(all_ and len(self.cells) > 1)
        self.refresh_bar()
        self.dirty = True
        self.draw_cloud()

    def refresh_bar(self):
        cam = self.cells[self.active].cam if self.active in self.cells else None
        i = self.pick.findData(self.active)
        if i >= 0:
            self.pick.setCurrentIndex(i)
        for i in range(self.pick.count()):
            s = self.pick.itemData(i)
            text = f'ZED 2i  ·  {s}' + ('  ·  DEPTH' if s in self.cells and self.cells[s].depth_on else '')
            if self.pick.itemText(i) != text:
                self.pick.setItemText(i, text)
        mode = cam and (self.active, cam['resolution'], cam['fps'])
        if cam and mode != self.bar_mode:  # only on a change: refilling would close an open list on every status tick
            self.bar_mode = mode
            self.res.setCurrentText(cam['resolution'])
            self.fill_fps(cam['resolution'], cam['fps'])
        for w in (self.res, self.fps):
            w.setEnabled(bool(cam) and self.on_mode is not None and not self.recording)
        self.sn.setText(f'SN  {self.active}' if self.active is not None else '')
        panel = self.active in self.cells and self.cells[self.active].panel.isVisible()
        self.gear.setChecked(panel)
        cal = self.T.get(self.active) is not None
        self.ticks['lidar'].setEnabled(cal)
        if not cal:
            self.ticks['lidar'].setToolTip('Needs this camera\'s camera-lidar calibration (Calibrate tab)')
        shown = self.shown_cells()
        conf = self.ticks['conf']
        conf.blockSignals(True)
        conf.setChecked(bool(shown) and all(c.ds['confidence'] == 95 for c in shown))
        conf.blockSignals(False)
        self.place_panel()

    # ---------------------------------------------------------------- layout of the floating parts
    def eventFilter(self, obj, e):
        if obj is self.cloud and e.type() == QEvent.Resize:
            self.boxes.adjustSize()
            self.boxes.setFixedWidth(min(300, self.cloud.width()))
            self.zoom.adjustSize()
            self.zoom.move(0, self.cloud.height() - self.zoom.height() - 22)  # above the viewport's point-count line
            self.place_panel()
        return False

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self.place_panel()

    def place_panel(self):
        c = self.cells.get(self.active)
        if not c or not c.panel.isVisible():
            return
        g = self.split.geometry()
        w = min(DepthPanel.WIDTH, g.width())
        c.panel.setGeometry(g.right() + 1 - w, g.top(), w, g.height())
        c.panel.raise_()

    # ---------------------------------------------------------------- data
    def showEvent(self, e):
        self.timer.start()
        super().showEvent(e)
        if len(self.opt['split']) != 2:  # first show: images 40 %, cloud 60 % until the divider is moved
            w = max(self.split.width(), 1000)
            self.split.setSizes([w * 2 // 5, w - w * 2 // 5])

    def hideEvent(self, e):
        self.timer.stop()
        super().hideEvent(e)

    def on_status(self, zed):
        """rigd's `zed` status ({serial: entry}, {} when rigd is not running)."""
        if any(c.depth_on for c in self.cells.values()):
            GPU.poll()
        for serial, cell in self.cells.items():
            cell.set_status(zed.get(str(serial)))
            cell.heartbeat()
        self.refresh_bar()

    def wants_lidar(self):
        return self.isVisible() and self.opt['lidar'] and self.T.get(self.active) is not None

    def on_lidar(self, pts):
        self.lidar, self.dirty = pts, True

    def tick(self):
        for c in self.shown_cells():
            c.poll()
        self.draw_cloud()

    def draw_cloud(self):
        cells = [c for c in self.shown_cells() if c.serial not in self.opt['hidden'] or self.opt['layout'] == 'one']
        if not (self.dirty or any(c.fresh for c in cells)) or not self.cloud.isVisible():
            return
        self.dirty = False
        quat = {c.serial: (c.st or {}).get('imu_quat_xyzw') for c in self.cells.values()}
        frames, M_lidar = cloud_frames([c.serial for c in cells], self.active, self.T, quat, self.opt['imu'])
        with_depth = [c for c in cells if c.frame is not None and (c.st or {}).get('intrinsics')]
        budget = MAX_POINTS // max(1, len(with_depth))
        layers, beside = [], []
        for c in cells:
            M, fused = frames[c.serial]
            if not fused:
                beside.append(str(c.serial))
            c.fresh = False
            ax, ac = axes_points(M)  # in the camera's layer: the count line reads 'ZED <serial> n'
            if c not in with_depth:
                layers.append((f'ZED {c.serial}', ax, None, ac))
                continue
            bgr, depth = c.frame
            h, w = depth.shape
            xyz, rgb = D.cloud(depth, bgr, K_of(c.st['intrinsics'], (w, h)), max(1, math.ceil(math.sqrt(h * w / budget))))
            rng = c.depth.rng if c.depth.img is not None else depth_range(depth)
            rgb = shade(xyz[:, 2], rgb, self.opt['shading'], rng)
            xyz = apply(M, xyz)
            if self.opt['voxel']:
                xyz, rgb = voxel(xyz, rgb)
            layers.append((f'ZED {c.serial}', np.vstack([xyz, ax]), None, np.ascontiguousarray(np.vstack([rgb, ac]))))
        if self.opt['lidar'] and M_lidar is not None and self.lidar is not None and len(self.lidar):
            layers.append(('liv', apply(M_lidar, np.asarray(self.lidar, float)), None, None))
        self.cloud.set_layers(layers)
        notes = []
        if not with_depth:
            notes.append('NO DEPTH: switch DEPTH on for a camera')
        if beside:
            notes.append(f"NOT CALIBRATED TO THE LIDAR: {', '.join(beside)} placed beside, not fused")
        self.note.setText('\n'.join(notes))
        self.boxes.adjustSize()
