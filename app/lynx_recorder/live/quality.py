"""Data quality for the Record screen: a 60 s sparkline per stream for rate, drops and sync, and an orientation marker per IMU.

Fed by what the live screen already has: rigd's 1 Hz status sample (`on_status`, with the tap's frame and IMU rates) and the
tap's Livox IMU samples (`on_imu`). The SBG row and marker come from rigd's `sbg` status (IMU rate, link errors, satellites
used, mean C/N0, EKF Euler angles). The ZED markers are greyed until their driver exists.
"""
import time
from collections import deque

import numpy as np
from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QGridLayout, QWidget

from ..orient import OrientationMarker, quat_from_euler, quat_from_tilt, tilt_from_accel
from ..theme import T
from ..widgets import L, V, polyline

WINDOW_S = 60
TILT_S = 0.25  # the Livox accel (in g) is averaged over this long before the tilt is taken
MIN_G = 0.1  # a mean smaller than this is not a gravity reading
SYNCED = ('ptp_locked', 'ptp_synced')
# (key, title, tap rate key, rigd sensor key, has its own drop count: the Livox's one counter is shown on its points)
STREAMS = (('hesai', 'HESAI POINTS', 'hes', 'hesai', True), ('livox_points', 'LIVOX POINTS', 'liv', 'livox', True),
           ('livox_imu', 'LIVOX IMU', 'imu', 'livox', False))
METRICS = (('rate', 'RATE HZ'), ('drops', 'DROPS /S'), ('sync', 'SYNC'))
SBG_METRICS = (('rate', 'IMU HZ'), ('drops', 'LINK ERR /S'), ('sats', 'SATS USED'), ('cn0', 'C/N0 DB-HZ'))
GOOD_SATS, GOOD_CN0 = 4, 37  # below these the sparkline turns warn: no fix possible / weak signals (rigd's own thresholds)
MARKERS = (('livox', 'LIVOX', False), ('sbg', 'SBG', True), ('zed1', 'ZED 1', True), ('zed2', 'ZED 2', True))
MARKER_TIPS = {'livox': 'Livox Mid-360: accelerometer tilt, no heading', 'sbg': 'SBG Ellipse-D: EKF orientation',
               'zed1': 'ZED 2i 1: SDK fused orientation', 'zed2': 'ZED 2i 2: SDK fused orientation'}


class Spark(QWidget):
    """The last WINDOW_S seconds of (time, value) as a polyline on void. `kind` picks the scale and colour."""

    def __init__(self, kind):
        super().__init__()
        self.kind, self.pts = kind, deque()
        self.setFixedHeight(20)
        self.setMinimumWidth(90)

    def push(self, v, now=None):
        now = time.monotonic() if now is None else now
        self.pts.append((now, float(v)))
        while self.pts and now - self.pts[0][0] > WINDOW_S:
            self.pts.popleft()
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, Hh = self.width(), self.height()
        p.fillRect(self.rect(), QColor(T['void']))
        p.setPen(QPen(QColor(T['line']), 1))
        p.drawLine(0, Hh - 1, W, Hh - 1)
        if len(self.pts) > 1:
            now = time.monotonic()
            t, v = (np.array(a) for a in zip(*self.pts))
            hi = {'sync': 1.0, 'drops': max(1.0, v.max()), 'cn0': 55.0}.get(self.kind, max(1.0, v.max() * 1.25))
            last = v[-1]
            col = {'rate': 'acc_ink', 'drops': 'rec' if last > 0 else 'fg3', 'sync': 'acc_ink' if last > 0 else 'warn',
                   'sats': 'acc_ink' if last >= GOOD_SATS else 'warn', 'cn0': 'acc_ink' if last >= GOOD_CN0 else 'warn'}[self.kind]
            p.setPen(QPen(QColor(T[col]), 1.3))
            polyline(p, 2 + np.clip(1 - (now - t) / WINDOW_S, 0, 1) * (W - 4), Hh - 3 - v / hi * (Hh - 7))
        p.end()


class QualityPanel(QWidget):
    def __init__(self):
        super().__init__()
        self.prev, self.rows, self.markers = None, {}, {}
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(3)
        grid.setColumnStretch(2, 1)
        r = 0
        for key, title, metrics in [(k, t, METRICS) for k, t, *_ in STREAMS] + [('sbg', 'SBG ELLIPSE-D', SBG_METRICS)]:
            grid.addWidget(L(title, 'metaw'), r, 0, 1, 3)
            grid.setRowMinimumHeight(r, 22)
            r += 1
            for m, label in metrics:
                val, spark = L('—', 'meta'), Spark(m)
                val.setMinimumWidth(48)
                val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                for c, w in enumerate((L(label, 'meta'), val, spark)):
                    grid.addWidget(w, r, c)
                self.rows[key, m] = val, spark
                r += 1
        imus = QGridLayout()
        imus.setContentsMargins(0, 0, 0, 0)
        imus.setSpacing(0)
        for i, (key, label, referenced) in enumerate(MARKERS):
            mk = self.markers[key] = OrientationMarker(label, yaw_referenced=referenced)
            mk.setToolTip(MARKER_TIPS[key])
            imus.addWidget(mk, i // 2, i % 2)
        v = V(L('Data quality', 'h'), spacing=6, margins=(0, 0, 0, 0))
        v.addLayout(grid)
        v.addSpacing(8)
        v.addWidget(L('IMUs', 'h'))
        v.addLayout(imus)
        v.addStretch(1)
        self.setLayout(v)

    def on_status(self, raw, hz=None, now=None):
        """A new rigd status sample (an empty dict when rigd is not running) and the tap's rates `hz` ({'hes', 'liv', 'imu'})."""
        prev, self.prev = self.prev, raw
        same = bool(raw and prev and raw.get('pid') == prev.get('pid'))
        dt = (raw.get('t') or 0) - (prev.get('t') or 0) if same else 0
        for key, _, hz_key, sensor, drops in STREAMS:
            s = (raw or {}).get(sensor)
            vals = {'rate': hz.get(hz_key) if s and hz else None}
            if drops and s and same and dt > 0 and prev.get(sensor):
                vals['drops'] = max(0, s.get('lost', 0) - prev[sensor].get('lost', 0)) / dt
            state = (s.get('sync') or {}).get('state') if s else None
            if state:
                vals['sync'] = float(state in SYNCED)
            self._show(key, METRICS, vals, now)
        self._sbg(raw or {}, prev if same else None, dt, now)

    def _show(self, key, metrics, vals, now):
        for m, _ in metrics:
            val, spark = self.rows[key, m]
            v = vals.get(m)
            if v is None:
                val.setText('—')
                continue
            spark.push(v, now)
            val.setText({'rate': f'{v:.1f}', 'drops': f'{v:.0f}', 'sync': 'YES' if v else 'NO', 'sats': f'{v:.0f}', 'cn0': f'{v:.0f}'}[m])

    def _sbg(self, raw, prev, dt, now):
        """The SBG row and marker. The marker's yaw is referenced only while the INS reports a valid heading (dual-antenna
        or EKF); rigd's Euler angles are NED (yaw clockwise), the marker's yaw is counter-clockwise."""
        s = raw.get('sbg') if (raw.get('sbg') or {}).get('connected') else None
        vals, mk = {}, self.markers['sbg']
        if s:
            g = s.get('gnss') or {}
            vals = {'rate': (s.get('rates') or {}).get('IMU_SHORT'), 'sats': g.get('sv_used'), 'cn0': g.get('cn0_mean')}
            err = lambda d: (d.get('crc_errors') or 0) + (d.get('bad_etx') or 0)
            if prev and prev.get('sbg') and dt > 0:
                vals['drops'] = max(0, err(s) - err(prev['sbg'])) / dt
        self._show('sbg', SBG_METRICS, vals, now)
        e = (s or {}).get('ekf')
        if not e or any(e.get(k) is None for k in ('roll', 'pitch', 'yaw')):
            return mk.set_quat(None)
        mk.yaw_referenced = bool(s.get('heading_referenced'))
        mk.set_quat(quat_from_euler(e['roll'], e['pitch'], -e['yaw']))

    def on_imu(self, imu):
        """The tap's Livox IMU window ({'t_ns', 'acc' in g, ...}) or None: the marker shows the tilt of the newest samples."""
        mk = self.markers['livox']
        if imu is None or not len(imu['t_ns']):
            return mk.set_quat(None)
        t = np.asarray(imu['t_ns']).astype(np.int64)
        a = np.asarray(imu['acc'], float)[t >= t[-1] - int(TILT_S * 1e9)].mean(0)
        if np.linalg.norm(a) >= MIN_G:
            mk.set_quat(quat_from_tilt(*tilt_from_accel(a)))
