"""The Live tab's Cameras viewer: one cell per enabled ZED in an automatic grid, each with a mode like ZED Depth Viewer's,
IMAGE | DEPTH | POINT CLOUD | SIDE BY SIDE (image, depth and cloud in a resizable row).

Depth is off by default and costs nothing until a camera is switched to a depth mode: then the cell keeps lynx-zed's
depth flag fresh (`shm.want_depth`, a heartbeat on rigd's status tick) and lynx-zed re-opens the camera with depth;
back to IMAGE removes the flag. The mode is saved per camera. While recording lynx-zed keeps depth paused (it would cost
frames) and the cell says so. The depth map and the image of the same grab come from `shm.latest_depth` (<= 640 px);
the cloud is that depth through the scaled factory intrinsics, in the viewport's frame (x forward, y left, z up).
"""
import math

import cv2
import numpy as np
from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QLinearGradient, QPainter
from PySide6.QtWidgets import QFrame, QGridLayout, QSizePolicy, QSplitter, QWidget

from ..calib.camlidar_flow import K_of
from ..fonts import MONO
from ..theme import T
from ..viewport import PointViewport
from ..widgets import ElidedLabel, H, L, V, toggles
from ..zed import shm
from .camera import CameraView

MODES = (('image', 'IMAGE'), ('depth', 'DEPTH'), ('cloud', 'POINT CLOUD'), ('sbs', 'SIDE BY SIDE'))
SHOWS = {'image': (1, 0, 0), 'depth': (0, 1, 0), 'cloud': (0, 0, 1), 'sbs': (1, 1, 1)}  # image, depth, cloud panes
MAX_POINTS = 200_000
DEPTH_POLL_MS = 66
DEPTH_TEXT = {'off': 'DEPTH OFF', 'starting': 'STARTING DEPTH…', 'paused': 'DEPTH PAUSED WHILE RECORDING',
              'error': 'DEPTH UNAVAILABLE'}


def grid_shape(n):
    """(rows, cols) for n cameras: 1 large, 2 side by side, 3-4 as 2x2, more in a ceil(sqrt(n)) square-ish grid."""
    if n <= 0:
        return 0, 0
    cols = 2 if n == 2 else math.ceil(math.sqrt(n))
    return math.ceil(n / cols), cols


def depth_points(depth, bgr, K, max_points=MAX_POINTS):
    """(xyz float32 (N,3) in the viewport frame (x forward, y left, z up), rgb uint8 (N,3)) from a depth map in metres and the
    image of the same size; pixels are skipped evenly to stay under `max_points`, invalid depths (NaN, inf, <= 0) dropped."""
    h, w = depth.shape
    step = max(1, math.ceil(math.sqrt(h * w / max_points)))
    z = depth[::step, ::step]
    v, u = np.mgrid[0:h:step, 0:w:step]
    ok = np.isfinite(z) & (z > 0)
    z, u, v = z[ok], u[ok], v[ok]
    x = (u - K[0, 2]) * z / K[0, 0]
    y = (v - K[1, 2]) * z / K[1, 1]
    xyz = np.column_stack([z, -x, -y]).astype(np.float32)  # camera (x right, y down, z forward) -> viewport
    rgb = bgr[::step, ::step][ok][:, ::-1]
    return xyz, np.ascontiguousarray(rgb)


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
    """A depth map in turbo with its range legend; hovering shows the depth under the cursor. `note` is shown when empty."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.depth = self.img = None
        self.rng, self.note, self.hover = (0.3, 10.0), 'DEPTH OFF', None
        self.setMouseTracking(True)
        self.setMinimumSize(160, 100)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_depth(self, depth):
        self.depth = depth
        if depth is None:
            self.img = None
        else:
            lo, hi = depth_range(depth)
            a = 0.2  # the scale eases towards the new range: no flicker from frame to frame
            self.rng = (self.rng[0] + a * (lo - self.rng[0]), self.rng[1] + a * (hi - self.rng[1])) if self.img is not None else (lo, hi)
            c = colorize(depth, *self.rng)
            self.img = QImage(c.data, c.shape[1], c.shape[0], c.shape[1] * 3, QImage.Format_BGR888).copy()
        self.update()

    def _rect(self):
        if self.img is None:
            return None
        s = min(self.width() / self.img.width(), (self.height() - 26) / self.img.height())
        w, h = self.img.width() * s, self.img.height() * s
        return QRectF((self.width() - w) / 2, (self.height() - 26 - h) / 2, w, h)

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
            p.drawText(self.rect(), Qt.AlignCenter, self.note)
            p.end()
            return
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        p.drawImage(r, self.img)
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


class CameraCell(QFrame):
    def __init__(self, cam, settings):
        super().__init__()
        self.setObjectName('tile')
        self.cam, self.settings, self.serial = cam, settings, cam['serial']
        self.st, self.seq, self.cloud = None, None, None
        self.mode = settings.view_mode(self.serial)
        self.meta = ElidedLabel('meta')  # never forces the cell wider than its grid column
        names = [m for m, _ in MODES]
        self.modes = toggles([t for _, t in MODES], names.index(self.mode), self.set_mode)
        self.image = CameraView(self.serial)
        self.depth = DepthView()
        self.split = QSplitter(Qt.Horizontal)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(3)
        self.split.addWidget(self.image)
        self.split.addWidget(self.depth)
        head = H(V(L(f'ZED 2i  {self.serial}', 'h'), self.meta, spacing=2), self.modes, spacing=14)
        head.setStretch(0, 1)  # the name and meta line take the width the mode toggles leave
        v = V(head, self.split, spacing=8, margins=(10, 8, 10, 10))
        v.setStretch(1, 1)
        self.setLayout(v)
        self.timer = QTimer(self, interval=DEPTH_POLL_MS, timeout=self.poll)
        self.apply_mode()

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
            self.split.addWidget(self.cloud)
        self.image.setVisible(bool(img))
        self.depth.setVisible(bool(dep))
        if self.cloud:
            self.cloud.setVisible(bool(cloud))
        if self.mode == 'sbs':
            self.split.setSizes([1000] * 3)
        if not self.uses_depth():
            self.depth.set_depth(None)
            self.seq = None
        (self.timer.start if self.uses_depth() and self.isVisible() else self.timer.stop)()

    def heartbeat(self):
        """Keep lynx-zed's depth flag fresh while this camera shows depth; remove it otherwise (rigd's status tick)."""
        shm.want_depth(self.serial, self.uses_depth())

    def set_status(self, st):
        self.st = st
        self.image.set_status(st)
        self.meta.set_full(header_text(self.cam, st))
        state = (st or {}).get('depth', 'off') if (st or {}).get('state') == 'running' else None
        self.depth.note = 'CAMERA NOT RUNNING' if state is None else DEPTH_TEXT.get(state, 'WAITING FOR DEPTH…')
        if state == 'error' and st.get('depth_error'):
            self.depth.setToolTip(st['depth_error'])
        if state != 'on' and self.depth.img is not None:
            self.depth.set_depth(None)  # never a frozen depth map as live
            if self.cloud:
                self.cloud.set_layers([])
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
        if self.depth.isVisible():
            self.depth.set_depth(depth)
        intr = self.st.get('intrinsics')
        if self.cloud and self.cloud.isVisible() and intr:
            xyz, rgb = depth_points(depth, bgr, K_of(intr, (depth.shape[1], depth.shape[0])))
            self.cloud.set_layers([('cam', xyz, None, rgb)])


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
        for serial, cell in self.cells.items():
            cell.set_status(zed.get(str(serial)))
            cell.heartbeat()
