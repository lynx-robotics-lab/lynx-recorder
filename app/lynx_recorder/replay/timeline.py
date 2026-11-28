"""Replay timeline on void: a hairline lane per stream with frame ticks, dropout blocks, the Hesai PTP band and the
playhead. The axis is host time, because events (dropouts, `ptp_status`) are stamped with `host_rx_ns`. The band comes
from Hesai `ptp_status` (Tracking/Locked within 1 ms), or from `sync_change` in sessions without it."""
import numpy as np
from PySide6.QtCore import QLineF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QFontMetrics, QPainter, QPen
from PySide6.QtWidgets import QWidget

from ..fonts import MONO
from ..theme import T
from .library import _clock
from .player import FRAME_NS, GAP_NS

ROWS = (('HESAI', 'hesai', 'hes'), ('LIVOX', 'livox_points', 'liv'), ('LIVOX IMU', 'livox_imu', None))
PTP_OK = {'Black': '#7ff2c0', 'White': '#1a8f5a'}  # the Mint / Green point swatches; amber is the theme's warn
X0, RIGHT, TICK_PX = 120, 20, 3


class Timeline(QWidget):
    seekRequested = Signal(object)  # host ns (int64: too big for Signal(int))

    def __init__(self):
        super().__init__()
        self.setFixedHeight(96)
        self.ix, self.playhead, self._bins = None, None, (None, None)
        self.span = None  # (start, end) host ns of a picked segment, drawn as a band (the Calibrate screen's)

    def set_index(self, ix):
        self.ix, self.playhead, self._bins = ix, None, (None, None)
        self.span = None
        self.update()

    def set_playhead(self, t_ns):
        self.playhead = t_ns
        self.update()

    def x(self, t):
        span = self.width() - RIGHT - X0
        return X0 + (t - self.ix.t0) / max(1, self.ix.t1 - self.ix.t0) * span

    def occupied(self):
        """{lane: x of each TICK_PX bin holding at least one frame}: long sessions downsample to one tick per bin."""
        key = (id(self.ix), self.width())
        if self._bins[0] != key:
            span = self.width() - RIGHT - X0
            nb = max(1, span // TICK_PX)
            out = {}
            for lane, t in self.ix.host.items():
                if lane == 'livox_imu':  # a line per run of data, split where the index has a gap
                    if not len(t):
                        out[lane] = []
                        continue
                    br = np.flatnonzero(np.diff(t) > GAP_NS)
                    out[lane] = [(self.x(t[a]), self.x(t[b] + FRAME_NS)) for a, b in zip(np.r_[0, br + 1], np.r_[br, len(t) - 1])]
                    continue
                c = np.histogram(t, nb, (self.ix.t0, self.ix.t1))[0]
                out[lane] = X0 + (np.flatnonzero(c) + 0.5) * span / nb
            self._bins = (key, out)
        return self._bins[1]

    def paintEvent(self, e):
        p = QPainter(self)
        W, Hh = self.width(), self.height()
        x1 = W - RIGHT
        p.fillRect(self.rect(), QColor(T['void']))
        font = QFont(MONO, 8)
        p.setFont(font)
        fm = QFontMetrics(font)
        ys = [16 + 16 * i for i in range(len(ROWS))]
        yb = ys[-1] + 16  # PTP band row
        for (name, _, _), y in zip(ROWS + (('HESAI PTP', None, None),), ys + [yb]):
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(20, y - 7, 96, 14), Qt.AlignLeft | Qt.AlignVCenter, name)
            p.setPen(QPen(QColor(T['line']), 1))
            p.drawLine(X0, y, x1, y)
        if not self.ix:
            p.end()
            return
        ph = self.x(self.playhead) if self.playhead is not None else X0
        if self.span:
            a = QColor(T['acc_fill'])
            a.setAlpha(70)
            xa, xb = self.x(self.span[0]), self.x(self.span[1])
            p.fillRect(QRectF(xa, 6, max(2.0, xb - xa), Hh - 28), a)
        occ = self.occupied()
        for (_, lane, key), y in zip(ROWS, ys):
            xs = occ.get(lane)
            if xs is None or not len(xs):
                continue
            done, todo = QColor(*T[key]) if key else QColor(T['fg3']), QColor(T['edge'])
            if key:  # frame ticks
                played = xs <= ph
                for sel, col in ((played, done), (~played, todo)):
                    p.setPen(QPen(col, 1))
                    p.drawLines([QLineF(x, y - 3, x, y + 3) for x in xs[sel]])
            else:  # IMU: runs of data, played part in colour
                for a, b in xs:
                    for lo, hi, col in ((a, min(b, ph), done), (max(a, ph), b, todo)):
                        if hi > lo:
                            p.setPen(QPen(col, 1))
                            p.drawLine(QLineF(lo, y, hi, y))
        for a, b, ok in self.ix.ptp:
            p.fillRect(QRectF(self.x(a), yb - 2, max(1.0, self.x(b) - self.x(a)), 4),
                       QColor(PTP_OK[T['mode']] if ok else T['warn']))
        warn = QColor(T['warn'])
        for (_, lane, _), y in zip(ROWS, ys):
            free = 0  # labels never overlap each other
            for a, b in self.ix.dropouts.get(lane, ()):
                xa, xb = self.x(a), max(self.x(a) + 3, self.x(b))
                p.fillRect(QRectF(xa, y - 6, xb - xa, 12), warn)
                text = f'GAP {(b - a) / 1e9:.1f} S'
                if xa >= free and xb + 6 + fm.horizontalAdvance(text) <= x1:
                    r = QRectF(xb + 4, y - 7, fm.horizontalAdvance(text) + 4, 14)
                    p.fillRect(r, QColor(T['void']))
                    p.setPen(warn)
                    p.drawText(r, Qt.AlignCenter, text)
                    free = r.right() + 8
        p.setPen(QPen(QColor(T['acc_line']), 1.5))
        p.drawLine(QLineF(ph, 4, ph, yb + 4))
        p.fillRect(QRectF(ph - 4, yb + 2, 8, 8), QColor(T['acc_fill']))
        p.setPen(QColor(T['fg4']))
        dur = (self.ix.t1 - self.ix.t0) / 1e9
        for i in range(5):
            x = X0 + i / 4 * (x1 - X0)
            p.drawText(QRectF(x - 30, Hh - 14, 60, 12), Qt.AlignCenter, _clock(i / 4 * dur) if dur >= 20 else f'{i / 4 * dur:.1f} S')
        p.end()

    def mousePressEvent(self, e):
        if self.ix and e.buttons() & Qt.LeftButton:
            f = min(1.0, max(0.0, (e.position().x() - X0) / max(1, self.width() - RIGHT - X0)))
            self.seekRequested.emit(int(self.ix.t0 + f * (self.ix.t1 - self.ix.t0)))

    mouseMoveEvent = mousePressEvent
