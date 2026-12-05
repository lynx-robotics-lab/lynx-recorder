"""A ZED camera's live image: the left image lynx-zed publishes in shared memory (`zed/shm.py`), polled at ~15 Hz while
visible, with rigd's view of the camera (fps, drops, state) drawn over it, and optionally the lidar points projected on it.
`CameraStrip` is the Live tab's column (or row) of them beside the lidar view."""
from PySide6.QtCore import QPointF, QRect, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import QPushButton, QSizePolicy, QWidget

from ..calib.camlidar_flow import K_of
from ..calib.camlidar_flow import overlay as project_points
from ..fonts import MONO
from ..theme import MODES, T
from ..zed import shm

POLL_MS = 66  # ~15 Hz: plenty for aiming a camera, and a 960x540 copy is ~1.5 MB


def overlay(serial, st):
    """(top line, bottom line, is it live) from the camera's entry in rigd's `zed` status (None: rigd not running it)."""
    top = f'ZED 2I  {serial}'
    if not st:
        return top, 'NOT RUNNING', False
    state = st.get('state')
    if state == 'running':
        lat = (st.get('latency_ms') or {}).get('mean')  # lynx-zed: host receive - image timestamp, mean over its last second
        return top, f"{st.get('fps') or 0:.1f} FPS  ·  " + (f'{lat:.0f} MS LATENCY  ·  ' if lat is not None else '') + \
            f"{st.get('dropped') or 0} DROPPED", True
    if state in ('opening', 'starting'):
        return top, 'OPENING CAMERA…', False
    err = st.get('error') or st.get('last_exit')
    return top, f"{(state or 'unknown').upper()}{': ' + err if err else ''}", False


def draw_marks(p, box, marks, text):
    """The measure tool on an image drawn in `box`: numbered points at normalised positions `marks`, a line between two,
    and the readout `text` in the box's top-right corner."""
    if not marks and not text:
        return
    p.save()
    p.setRenderHint(QPainter.Antialiasing)
    acc = QColor(MODES['Black']['acc_ink'])
    pts = [QPointF(box.left() + nx * box.width(), box.top() + ny * box.height()) for nx, ny in marks]
    if len(pts) == 2:
        p.setPen(QPen(acc, 1.5, Qt.DashLine))
        p.drawLine(pts[0], pts[1])
    p.setFont(QFont(MONO, 8))
    for i, q in enumerate(pts):
        p.setPen(QPen(QColor(0, 0, 0), 3))
        p.setBrush(Qt.NoBrush)
        p.drawEllipse(q, 5, 5)
        p.setPen(QPen(acc, 1.5))
        p.drawEllipse(q, 5, 5)
        p.drawLine(q - QPointF(9, 0), q + QPointF(9, 0))
        p.drawLine(q - QPointF(0, 9), q + QPointF(0, 9))
        p.drawText(q + QPointF(7, -7), str(i + 1))
    if text:
        w = p.fontMetrics().horizontalAdvance(text) + 14
        r = QRectF(box.right() - w - 4, box.top() + 4, w, 16)
        p.fillRect(r, QColor(0, 0, 0, 190))
        p.setPen(acc)
        p.drawText(r, Qt.AlignCenter, text)
    p.restore()


PAUSED_TEXT = 'OFF WHILE RECORDING'
TILE_BTN = ("QPushButton#mt { background: rgba(0, 0, 0, 150); padding: 2px 6px; margin: 0; color: #c2c2c2; }"
            "QPushButton#mt:hover { color: #ffffff; }")


class CameraView(QWidget):
    doubleClicked = Signal()
    clicked = Signal(float, float)  # a left click on the image, normalised (0..1) image position (the measure tool)

    def __init__(self, serial, parent=None):
        super().__init__(parent)
        self.serial, self.st, self.img, self.seq = serial, None, None, None
        self.source = None  # another shared-memory image to show (the Cameras viewer's RIGHT / LEFT + RIGHT); None: left
        self.proj = None  # (lidar points (N,3) in the Livox frame, T_cam_lidar 4x4): drawn on the image, range-coloured
        self.marks, self.mark_text = [], None  # the measure tool's points (normalised) and readout
        self.paused = self.recording = False  # while recording the image is off (nothing read or drawn) until Show
        self.show_b, self.hide_b = QPushButton('Show camera', self), QPushButton('HIDE VIEW', self)
        self.show_b.setObjectName('outline')
        self.show_b.setToolTip('The camera image is off while recording; this turns it on')
        self.hide_b.setObjectName('mt')
        self.hide_b.setToolTip('Turn this camera image off again (the recording is not affected)')
        self.hide_b.setStyleSheet(TILE_BTN)
        self.show_b.clicked.connect(lambda: self.set_paused(False))
        self.hide_b.clicked.connect(lambda: self.set_paused(True))
        for b in (self.show_b, self.hide_b):
            b.adjustSize()
            b.hide()
        self.setMinimumSize(200, 130)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.timer = QTimer(self, interval=POLL_MS, timeout=self.poll)

    def heightForWidth(self, w):
        return round(w * 9 / 16)

    def hasHeightForWidth(self):
        return True

    def showEvent(self, e):
        self.timer.start()
        super().showEvent(e)

    def hideEvent(self, e):
        self.timer.stop()
        super().hideEvent(e)

    def mouseDoubleClickEvent(self, e):
        self.doubleClicked.emit()

    def set_recording(self, on):
        """A recording starting turns the image off (Show / Hide switch it while it runs); it ending turns it back on."""
        self.recording = on
        self.set_paused(on)

    def set_paused(self, on):
        self.paused = on
        if on:
            self.img = self.seq = None
        self.show_b.setVisible(on)
        self.hide_b.setVisible(self.recording and not on)
        self._place()
        self.update()

    def _place(self):
        self.show_b.move((self.width() - self.show_b.width()) // 2, (self.height() - self.show_b.height()) // 2 + 14)
        self.hide_b.move(self.width() - self.hide_b.width() - 4, self.height() - self.hide_b.height() - 4)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._place()

    def mousePressEvent(self, e):
        box = self.box()
        if e.button() == Qt.LeftButton and self.img is not None and box.contains(e.position()):
            self.clicked.emit((e.position().x() - box.x()) / box.width(), (e.position().y() - box.y()) / box.height())
        super().mousePressEvent(e)

    def box(self):
        """Where the image is drawn (16:9 until one arrives: the overlay lines sit on its corners)."""
        W, H = self.width(), self.height()
        iw, ih = (self.img.width(), self.img.height()) if self.img is not None else (16, 9)
        s = min(W / iw, H / ih)
        return QRectF((W - iw * s) / 2, (H - ih * s) / 2, iw * s, ih * s)

    def set_projection(self, pts, T):
        """Project `pts` (Livox frame) with `T` onto the next images; None stops."""
        self.proj = None if pts is None else (pts, T)

    def set_status(self, st):
        """The camera's entry in rigd's `zed` status, or None."""
        self.st = st
        if not st or st.get('state') != 'running':
            self.img = self.seq = None  # never show a frozen last image as live
        self.update()

    def poll(self):
        if self.paused or not self.st or self.st.get('state') != 'running':
            return
        r = shm.read(self.source) if self.source else shm.latest(self.serial)
        if r is None or r[2] == self.seq:
            return
        a, _, self.seq = r
        h, w, c = a.shape
        if c != 3:
            return
        intr = self.st.get('intrinsics')
        if self.proj is not None and intr:
            a = project_points(a, self.proj[0], self.proj[1], K_of(intr, (w, h)), radius=1 if w < 800 else 2)
        self.img = QImage(a.data, w, h, w * 3, QImage.Format_BGR888).copy()  # copy: `a` is freed after this call
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(T['void']))
        box = self.box()
        if self.img is not None:
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(box, self.img)
            draw_marks(p, box, self.marks, self.mark_text)
        if self.paused:
            p.setFont(QFont(MONO, 9))
            p.setPen(QColor(MODES['Black']['fg2']))
            p.drawText(box.adjusted(0, 0, 0, -40), Qt.AlignCenter, PAUSED_TEXT)
        top, bottom, live = overlay(self.serial, self.st)
        p.setFont(QFont(MONO, 8))
        for y, text, col in ((box.top() + 4, top, 'fg2'), (box.bottom() - 18, bottom, 'ok' if live else 'warn' if self.st else 'fg3')):
            r = p.fontMetrics().boundingRect(text)
            p.fillRect(QRectF(box.left() + 4, y, r.width() + 10, 14), QColor(0, 0, 0, 150))
            p.setPen(QColor(MODES['Black'][col]))  # on a dark box over the image: the dark mode's inks in either mode
            p.drawText(QRectF(box.left() + 9, y, r.width() + 4, 14), Qt.AlignLeft | Qt.AlignVCenter, text)
        p.end()


class CameraStrip(QWidget):
    """One tile per camera, stacked top to bottom ('right' of the lidar view) or left to right ('bottom'), each as large as
    the strip allows at 16:9. Double-click a tile to give it the whole strip (again to restore). Each tile has a
    PROJECT LIDAR toggle, enabled when calibration.json has that camera's T_cam_lidar."""
    projectionChanged = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.orient, self.tiles, self.toggles, self.solo = 'right', {}, {}, None
        self.T = {}  # serial -> T_cam_lidar (4x4) or None, set by the owner from calibration.json
        self.setMinimumSize(160, 100)

    def set_cameras(self, serials):
        """Tiles for `serials` (in order); PROJECT LIDAR is enabled for those with a T_cam_lidar in `self.T`."""
        for w in list(self.tiles.values()):
            w.setParent(None)
            w.deleteLater()
        self.tiles, self.toggles, self.solo = {}, {}, None
        for s in serials:
            v = self.tiles[s] = CameraView(s, self)
            v.doubleClicked.connect(lambda s=s: self.maximise(s))
            b = self.toggles[s] = QPushButton('PROJECT LIDAR', v)
            b.setObjectName('mt')
            b.setCheckable(True)
            cal = self.T.get(s) is not None
            b.setEnabled(cal)
            b.setToolTip('Overlay the lidar points on the image, coloured by range' if cal
                         else 'Calibrate camera \u2194 lidar first (Calibrate tab)')
            b.setStyleSheet("QPushButton#mt { background: rgba(0, 0, 0, 150); padding: 2px 6px; margin: 0; color: #c2c2c2; }"
                            "QPushButton#mt:checked { color: #ffffff; } QPushButton#mt:disabled { color: #898989; }")
            b.toggled.connect(self.projectionChanged)
            b.adjustSize()
            v.show()
        self._layout()

    def projected(self):
        """Serials whose PROJECT LIDAR toggle is on."""
        return [s for s, b in self.toggles.items() if b.isChecked()]

    def set_orient(self, orient):
        self.orient = orient
        self._layout()

    def maximise(self, serial):
        self.solo = None if self.solo == serial else serial
        self._layout()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._layout()

    def _layout(self):
        shown = [s for s in self.tiles if self.solo in (None, s)]
        for s, v in self.tiles.items():
            v.setVisible(s in shown)
        if not shown:
            return
        for (x, y, w, h), s in zip(strip_rects(len(shown), self.width(), self.height(), self.orient), shown):
            v = self.tiles[s]
            v.setGeometry(QRect(x, y, w, h))
            b = self.toggles[s]
            b.move(w - b.width() - 4, 4)


def strip_rects(n, W, H, orient, gap=1):
    """(x, y, w, h) of `n` 16:9 tiles: stacked down a W-wide column ('right') or along a H-tall row ('bottom'), each as large as
    fits, centred in the other direction."""
    if orient == 'right':
        w = min(W, int((H - gap * (n - 1)) / n * 16 / 9)) if n else W
        h = round(w * 9 / 16)
        x = (W - w) // 2
        return [(x, i * (h + gap), w, h) for i in range(n)]
    h = min(H, int((W - gap * (n - 1)) / n * 9 / 16)) if n else H
    w = round(h * 16 / 9)
    y = (H - h) // 2
    return [(i * (w + gap), y, w, h) for i in range(n)]
