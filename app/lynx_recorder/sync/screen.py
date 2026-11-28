"""Sync screen: PTP clock, Hesai offset and Livox sync state, frame skew from the live tap, system checks, offset trace.

Numbers come from rigd's status (Hesai offset, sync states, `rcvbuf_actual`) or from frames the live tap already
delivers (frame skew); there is no second tap. The checks run in a worker with short timeouts (the lidars may be off).
"""
import time
from collections import deque
from datetime import datetime, timezone

import numpy as np
from PySide6.QtCore import QRectF, Qt, QThreadPool, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QApplication, QGridLayout, QLabel, QPushButton, QWidget

from .. import system_checks
from ..fonts import MONO
from ..icons import icon
from ..live.screen import hesai_sync, livox_sync, tint
from ..replay.player import submit
from ..theme import T
from ..widgets import H, V, div, L, panel, polyline, readout, toggles

TRACE_S = 300  # the offset trace shows the last 5 minutes
SKEW_WINDOW_NS = 10_000_000_000
SKEW_MAX_NS = 50_000_000  # half a frame: a farther Livox frame is not the match (an unsynced Livox stamps boot time)
CHECK_EVERY_MS = 5000


def frame_skew_ns(hes, liv, window_ns=SKEW_WINDOW_NS, max_ns=SKEW_MAX_NS):
    """Median |Hesai frame start - nearest Livox frame start| over the Hesai frames of the last `window_ns`
    (sensor times in ns), ignoring pairs farther apart than `max_ns`. None when nothing matches."""
    if not len(hes) or not len(liv):
        return None
    h, l = np.asarray(hes, np.int64), np.sort(np.asarray(liv, np.int64))
    h = h[h >= h.max() - window_ns]
    i = np.clip(np.searchsorted(l, h), 1, len(l) - 1) if len(l) > 1 else np.zeros(len(h), int)
    near = np.minimum(np.abs(h - l[np.maximum(i - 1, 0)]), np.abs(h - l[i]))
    near = near[near <= max_ns]
    return float(np.median(near)) if len(near) else None


def timecode(now=None):
    return (now or datetime.now(timezone.utc)).strftime('%H:%M:%S.%f')[:-3]


def subtitle(ptp):
    """Under the big clock; `ptp` is probe()['ptp'] or None before the first probe."""
    if ptp is None:
        return 'CHECKING PTP…'
    if not ptp['running']:
        return 'PTP NOT RUNNING'
    if ptp.get('role') != 'master':  # never claim a role pmc did not report
        return f"ptp4l running (role unknown)   ·   ptp4l ON {ptp['nic']}"
    return f"PTP GRANDMASTER   ·   THIS PC   ·   UTC   ·   ptp4l ON {ptp['nic']}" + (', SOFTWARE TIMESTAMPS' if ptp['software'] else '')


class History:
    """Kept on the window, so a theme rebuild keeps the trace and the skew window."""

    def __init__(self):
        self.trace = deque()  # (monotonic s, Hesai offset in µs)
        self.hes, self.liv = deque(maxlen=200), deque(maxlen=200)  # frame start times, sensor ns (~20 s)
        self.res = None  # the last probe() result
        self.pid = None  # the rigd run the frame times belong to


class OffsetTrace(QWidget):
    """Hesai offset to the master over the last 5 min, on void."""

    def __init__(self, trace):
        super().__init__()
        self.setMinimumHeight(110)
        self.trace = trace

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, Hh, m = self.width(), self.height(), 64
        p.fillRect(self.rect(), QColor(T['void']))
        p.setFont(QFont(MONO, 8))
        now = time.monotonic()
        pts = [(t, v) for t, v in self.trace if now - t <= TRACE_S]
        top = max(2, int(np.ceil(max((abs(v) for _, v in pts), default=0))))  # grid at -top, 0, +top (µs)
        for v in (-top, 0, top):
            y = Hh / 2 - v * (Hh - 30) / (2.5 * top)
            p.setPen(QPen(QColor(T['line']), 1))
            p.drawLine(m, int(y), W - 16, int(y))
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(10, y - 8, m - 18, 16), Qt.AlignRight | Qt.AlignVCenter, f'{v:+d} µs')
        if len(pts) > 1:
            xs = m + (W - 16 - m) * (1 - (now - np.array([t for t, _ in pts])) / TRACE_S)
            ys = Hh / 2 - np.array([v for _, v in pts]) * (Hh - 30) / (2.5 * top)
            p.setPen(QPen(QColor(*T['hes']), 1.2))
            polyline(p, xs, ys)
        p.end()


class SyncScreen(QWidget):
    probed = Signal(object)  # (tag, probe result or exception), queued from the worker to the GUI thread

    def __init__(self, win):
        super().__init__()
        self.win, self.rigd, self.tap, self.settings = win, win.rigd, win.tap, win.settings
        if not hasattr(win, 'sync_hist'):
            win.sync_hist = History()
        self.hist = win.sync_hist
        self.pool, self.busy = QThreadPool(self), False
        self.pool.setMaxThreadCount(1)
        self.probed.connect(self.on_probed)

        self.clock, self.sub = L('—', 'numXL'), L('', 'status')
        self.h_val, self.h_cap = L('—', 'numL', color=T['fg4']), L('HESAI OFFSET', 'meta')
        self.l_val, self.l_cap = L('—', 'numL', color=T['fg4']), L('LIVOX SYNC STATE', 'meta')
        self.s_val, self.s_cap = L('—', 'numL', color=T['fg4']), L('FRAME SKEW', 'meta')
        reads = H(V(self.h_val, self.h_cap, spacing=2), None, V(self.l_val, self.l_cap, spacing=2), None,
                  V(self.s_val, self.s_cap, spacing=2), None, readout('—', 'GPS  ·  NOT INSTALLED', 'numL', T['fg4']))
        self.checks = QGridLayout()
        self.checks.setHorizontalSpacing(30)
        self.checks.setVerticalSpacing(10)
        trace = V(H(L('Hesai offset to master, last 5 min', 'h'), None, L(f'<span style="color:rgb{T["hes"]}">■</span> HESAI', 'meta')),
                  OffsetTrace(self.hist.trace), spacing=10)
        self.trace = trace.itemAt(1).widget()
        master = V(L('Master clock', 'h'), toggles(['THIS PC', 'GPS + PPS  (LATER BUILD)'], 0, disabled=(1,)), spacing=8)
        col = V(V(self.clock, self.sub, spacing=4), div(), H(master, None), reads, div(), V(L('System', 'h'), self.checks, spacing=10),
                div(), trace, None, spacing=24)
        h = H(panel(col, None, (36, 30, 36, 24)), spacing=0, margins=(0, 0, 0, 0))
        self.setLayout(h)

        self.rigd.changed.connect(self.on_view)
        self.tap.frame.connect(self.on_frame)
        self.sec = QTimer(self, interval=1000, timeout=self.sample)
        self.sec.start()
        self.fast = QTimer(self, interval=100, timeout=self.tick)
        self.fast.start()
        self.slow = QTimer(self, interval=CHECK_EVERY_MS, timeout=self.refresh)
        self.slow.start()
        self.on_view(self.rigd.view())
        self.tick()
        self.show_result(self.hist.res)
        self.refresh()

    # ---------------------------------------------------------------- live data
    def on_view(self, v):
        self.v = v
        raw = v['raw']
        if v['pid'] != self.hist.pid:  # another rigd run: its frame times are not comparable with the old ones
            self.hist.pid = v['pid']
            self.hist.hes.clear()
            self.hist.liv.clear()
        hs, ls = raw.get('hesai'), raw.get('livox')
        if hs:
            text, off, locked = hesai_sync(hs)
            self.h_val.setText('—' if off is None else f'{off:+.2f} µs')
            tint(self.h_val, ('acc_ink' if locked else 'warn') if off is not None else 'fg4')
            self.h_cap.setText(f'HESAI OFFSET  ·  {text}')
        else:
            self.h_val.setText('—')
            tint(self.h_val, 'fg4')
            self.h_cap.setText('HESAI OFFSET  ·  NOT RUNNING')
        if ls:
            text, synced = livox_sync(ls)
            self.l_val.setText(text)
            tint(self.l_val, 'acc_ink' if synced else 'warn')
        else:
            self.l_val.setText('—')
            tint(self.l_val, 'fg4')
        self.l_cap.setText('LIVOX SYNC STATE' + ('' if ls else '  ·  NOT RUNNING'))
        self.update_skew()

    def on_frame(self, f):
        self.hist.hes.extend(f['starts']['hes'])
        self.hist.liv.extend(f['starts']['liv'])
        self.update_skew()

    def update_skew(self):
        v = self.v
        raw = v['raw']
        # an unsynced Livox stamps its own clock: a match modulo 100 ms would be an accident, so no number then
        synced = v['state'] == 'running' and hesai_sync(raw.get('hesai') or {})[2] and livox_sync(raw.get('livox') or {})[1]
        s = frame_skew_ns(self.hist.hes, self.hist.liv) if synced else None
        self.s_val.setText('—' if s is None else f'{s / 1e6:.1f} ms')
        tint(self.s_val, None if s is not None else 'fg4')
        self.s_cap.setText('FRAME SKEW  ·  MEDIAN OF 10 S' if s is not None else 'FRAME SKEW  ·  NEEDS SYNC' if not synced else 'FRAME SKEW  ·  NO MATCHING FRAMES')

    def sample(self):
        """1 Hz: a point on the Hesai offset trace (nothing when rigd gives no offset)."""
        hs = self.rigd.view()['raw'].get('hesai')
        off = hesai_sync(hs)[1] if hs else None
        now = time.monotonic()
        if off is not None:
            self.hist.trace.append((now, off))
        while self.hist.trace and now - self.hist.trace[0][0] > TRACE_S:
            self.hist.trace.popleft()
        if self.isVisible():
            self.trace.update()

    def tick(self):
        if self.isVisible() or not self.clock.text()[:1].isdigit():
            self.clock.setText(timecode())

    # ---------------------------------------------------------------- system checks (worker)
    def refresh(self):
        """Run the checks off the GUI thread (they may wait on a lidar that is off); one at a time."""
        if self.busy or not (self.isVisible() or self.hist.res is None):
            return
        self.busy = True
        submit(self.pool, self.probed, None, system_checks.probe, self.settings, self.rigd.view()['raw'])

    def showEvent(self, e):
        super().showEvent(e)
        self.refresh()

    def on_probed(self, msg):
        self.busy = False
        if not isinstance(msg[1], Exception):
            self.show_result(msg[1])

    @property
    def res(self):
        return self.hist.res

    def show_result(self, r):
        self.hist.res = r
        self.sub.setText(subtitle(r and r['ptp']))
        if r is None:
            return
        while self.checks.count():
            it = self.checks.takeAt(0)
            if it.widget():
                it.widget().deleteLater()
        for i, c in enumerate(r['checks']):
            self.checks.addWidget(self.row(c), i // 2, i % 2, Qt.AlignTop)
        self.checks.setColumnStretch(0, 1)
        self.checks.setColumnStretch(1, 1)

    def row(self, c):
        w = QWidget()
        ic = QLabel()
        ic.setPixmap(icon('check' if c.ok else 'x', T['acc_ink'] if c.ok else T['warn'], 14).pixmap(14, 14))
        top = H(ic, L(c.text, 'body'), spacing=8)
        top.addStretch(1)
        v = V(top, spacing=6, margins=(0, 0, 0, 0))
        if c.cmd:
            cmd = L(c.cmd, 'metaw')
            cmd.setTextInteractionFlags(Qt.TextSelectableByMouse)
            b = QPushButton('Copy')
            b.clicked.connect(lambda _=False, t=c.cmd: QApplication.clipboard().setText(t))
            v.addLayout(H(L('RUN', 'meta'), cmd, b, None, spacing=10, margins=(22, 0, 0, 0)))
        w.setLayout(v)
        return w
