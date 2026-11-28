"""Gyro and accel traces around the playhead (±5 s), on void. Drawn with drawPolyline (widgets.polyline)."""
import numpy as np
from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget

from ..fonts import MONO
from ..theme import T
from ..widgets import polyline
from .player import GAP_NS, IMU_HALF_NS

ROWS = (('GYRO', 'gyro', 0.25), ('ACCEL', 'acc', 0.15))  # (label, key, units per 40 % of the half height) as in preview2


class ImuStrip(QWidget):
    """`back_ns` / `fwd_ns`: the window before and after `center` (the playhead). Live uses 10 s back, none forward."""

    def __init__(self, h=80, back_ns=IMU_HALF_NS, fwd_ns=IMU_HALF_NS):
        super().__init__()
        self.setFixedHeight(h)
        self.back, self.fwd = back_ns, fwd_ns
        self.imu, self.center = None, 0

    def set_data(self, imu, center_ns):
        self.imu, self.center = imu, center_ns
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, Hh = self.width(), self.height()
        p.fillRect(self.rect(), QColor(T['void']))
        half = Hh / 2
        imu = self.imu if self.imu is not None and len(self.imu['t_ns']) > 1 else None
        nodata = imu is None
        if imu is not None:
            t = imu['t_ns'].astype(np.int64)
            xs = 70 + (t - (self.center - self.back)) / (self.back + self.fwd) * (W - 86)
            runs = np.split(np.arange(len(t)), np.flatnonzero(np.diff(t) > GAP_NS) + 1)  # never bridge a dropout
            i = int(np.searchsorted(t, self.center))  # playhead between samples further apart than a dropout?
            nodata = (self.center - t[i - 1] if i else 0) + (t[i] - self.center if i < len(t) else 0) > GAP_NS
        for k, (name, key, s) in enumerate(ROWS):
            mid = k * half + half / 2
            p.setPen(QPen(QColor(T['line']), 1))
            p.drawLine(70, int(mid), W - 16, int(mid))
            p.setFont(QFont(MONO, 8))
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(14, mid - 8, 50, 16), Qt.AlignLeft | Qt.AlignVCenter, name)
            if imu is None:
                continue
            blk = imu[key] - (np.median(imu[key], 0) if key == 'acc' else 0)  # accel around its rest value (gravity)
            p.setClipRect(QRectF(70, k * half, W - 86, half))
            for j in range(3):
                p.setPen(QPen(QColor(T['axes'][j]), 1.1))
                for r in runs:
                    polyline(p, xs[r], mid - blk[r, j] / s * half * 0.4)
            p.setClipping(False)
        if not self.center:  # nothing open
            p.end()
            return
        x = 70 + self.back / (self.back + self.fwd) * (W - 86)
        if nodata:
            p.setPen(QColor(T['fg4']))
            p.drawText(QRectF(x + 12, 0, W, Hh), Qt.AlignLeft | Qt.AlignVCenter, 'NO IMU DATA HERE')
        p.setPen(QPen(QColor(T['acc_line']), 1))
        p.drawLine(int(x), 0, int(x), Hh)
        p.end()
