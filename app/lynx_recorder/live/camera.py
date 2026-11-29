"""A ZED camera's live image on the Record screen: the left image lynx-zed publishes in shared memory (`zed/shm.py`), polled
at ~15 Hz while visible, with rigd's view of the camera (fps, drops, state) drawn over it."""
from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter
from PySide6.QtWidgets import QSizePolicy, QWidget

from ..fonts import MONO
from ..theme import T
from ..zed import shm

POLL_MS = 66  # ~15 Hz: plenty for aiming a camera, and a 960x540 copy is ~1.5 MB


def overlay(serial, st):
    """(top line, bottom line, is it live) from the camera's entry in rigd's `zed` status (None: rigd not running it)."""
    top = f'ZED 2I  {serial}'
    if not st:
        return top, 'NOT RUNNING', False
    state = st.get('state')
    if state == 'running':
        return top, f"{st.get('fps') or 0:.1f} FPS  ·  {st.get('dropped') or 0} DROPPED", True
    if state in ('opening', 'starting'):
        return top, 'OPENING CAMERA…', False
    err = st.get('error') or st.get('last_exit')
    return top, f"{(state or 'unknown').upper()}{': ' + err if err else ''}", False


class CameraView(QWidget):
    def __init__(self, serial, parent=None):
        super().__init__(parent)
        self.serial, self.st, self.img, self.seq = serial, None, None, None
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

    def set_status(self, st):
        """The camera's entry in rigd's `zed` status, or None."""
        self.st = st
        if not st or st.get('state') != 'running':
            self.img = self.seq = None  # never show a frozen last image as live
        self.update()

    def poll(self):
        if not self.st or self.st.get('state') != 'running':
            return
        r = shm.latest(self.serial)
        if r is None or r[2] == self.seq:
            return
        a, _, self.seq = r
        h, w, c = a.shape
        if c != 3:
            return
        self.img = QImage(a.data, w, h, w * 3, QImage.Format_BGR888).copy()  # copy: `a` is freed after this call
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(T['void']))
        W, H = self.width(), self.height()
        if self.img is not None:
            s = min(W / self.img.width(), H / self.img.height())
            w, h = self.img.width() * s, self.img.height() * s
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(QRectF((W - w) / 2, (H - h) / 2, w, h), self.img)
        top, bottom, live = overlay(self.serial, self.st)
        p.setFont(QFont(MONO, 8))
        for y, text, col in ((4, top, 'fg2'), (H - 18, bottom, 'acc_ink' if live else 'warn' if self.st else 'fg3')):
            r = p.fontMetrics().boundingRect(text)
            p.fillRect(QRectF(4, y, r.width() + 10, 14), QColor(0, 0, 0, 150))
            p.setPen(QColor(T[col]))
            p.drawText(QRectF(9, y, r.width() + 4, 14), Qt.AlignLeft | Qt.AlignVCenter, text)
        p.end()
