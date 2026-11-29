"""Data quality for the Record screen: a 60 s sparkline per stream for rate, drops and sync, and an orientation marker per IMU.

Fed by what the live screen already has: rigd's 1 Hz status sample (`on_status`, with the tap's frame and IMU rates) and the
tap's Livox IMU samples (`on_imu`). The SBG row and marker come from rigd's `sbg` status (IMU rate, link errors, satellites
used, mean C/N0, EKF Euler angles). Up to two ZED rows and markers come from rigd's `zed` status (lynx-zed's fps, drop count,
IMU rate and IMU orientation quaternion), cameras in serial order; a slot with no camera is hidden (row) or greyed (marker).
"""
import math
import time
from collections import deque

import numpy as np
from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QGridLayout, QWidget

from ..orient import OrientationMarker, RelYaw, euler, quat_from_euler, quat_from_tilt, quat_to_R, tilt_from_accel, yaw_text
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
ZED_METRICS = (('rate', 'FPS'), ('drops', 'DROPS /S'), ('imu', 'IMU HZ'))
ZED_SLOTS = ('zed1', 'zed2')
MARKERS = (('livox', 'LIVOX', False), ('sbg', 'SBG', True), ('zed1', 'ZED 1', False), ('zed2', 'ZED 2', False))
MARKER_TIPS = {'livox': 'Livox Mid-360: accelerometer tilt, no heading', 'sbg': 'SBG Ellipse-D: EKF orientation',
               'zed1': 'ZED 2i 1: SDK IMU orientation, heading not referenced', 'zed2': 'ZED 2i 2: SDK IMU orientation, heading not referenced'}
EKF_MODES = ('UNINITIALIZED', 'VERTICAL_GYRO', 'AHRS', 'NAV_VELOCITY', 'NAV_POSITION')  # sbg.ekf.mode
YAW_NOTE = 'Yaw is clockwise-positive (compass sense).'
MAG_GOOD = ('GOOD', 'OK')  # ZED magnetometer heading states that are shown as the heading


def zed_quat(xyzw):
    """lynx-zed's IMU quaternion (x, y, z, w) in the camera frame (x right, y down, z forward) as the marker's (w, x, y, z) in
    its body frame (x forward, y left, z up): the frames differ by the fixed rotation C (body = C cam), and C q C^-1 is q
    with its vector part rotated by C: (w, z, -x, -y)."""
    x, y, z, w = xyzw
    return (w, z, -x, -y)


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
            hi = {'sync': 1.0, 'drops': max(1.0, v.max()), 'cn0': 55.0}.get(self.kind, max(1.0, v.max() * 1.25))  # rate, imu, sats
            last = v[-1]
            col = {'rate': 'acc_ink', 'imu': 'acc_ink', 'drops': 'rec' if last > 0 else 'fg3', 'sync': 'acc_ink' if last > 0 else 'warn',
                   'sats': 'acc_ink' if last >= GOOD_SATS else 'warn', 'cn0': 'acc_ink' if last >= GOOD_CN0 else 'warn'}[self.kind]
            p.setPen(QPen(QColor(T[col]), 1.3))
            polyline(p, 2 + np.clip(1 - (now - t) / WINDOW_S, 0, 1) * (W - 4), Hh - 3 - v / hi * (Hh - 7))
        p.end()


class QualityPanel(QWidget):
    def __init__(self):
        super().__init__()
        self.prev, self.rows, self.markers, self.zed_titles, self.zed_serials = None, {}, {}, {}, {}
        self.livox_yaw = RelYaw()  # relative yaw of the Livox marker, restarted with each rigd run
        grid = QGridLayout()
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(3)
        grid.setColumnStretch(2, 1)
        r = 0
        zeds = [(k, f'ZED {i + 1}', ZED_METRICS) for i, k in enumerate(ZED_SLOTS)]
        for key, title, metrics in [(k, t, METRICS) for k, t, *_ in STREAMS] + [('sbg', 'SBG ELLIPSE-D', SBG_METRICS)] + zeds:
            head = L(title, 'metaw')
            head.setMinimumHeight(22)
            grid.addWidget(head, r, 0, 1, 3)
            if key in ZED_SLOTS:
                self.zed_titles[key] = head
                head.hide()
            r += 1
            for m, label in metrics:
                val, spark = L('—', 'meta'), Spark(m)
                val.setMinimumWidth(48)
                val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
                for c, w in enumerate((L(label, 'meta'), val, spark)):
                    grid.addWidget(w, r, c)
                self.rows[key, m] = val, spark
                if key in ZED_SLOTS:
                    self.zed_titles[key, m] = lab = grid.itemAtPosition(r, 0).widget()
                    for w in (lab, val, spark):
                        w.hide()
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
        if not same:
            self.livox_yaw.reset()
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
        self._zeds(raw or {}, prev if same else None, dt, now)

    def _zeds(self, raw, prev, dt, now):
        """Camera i (serial order) in slot zed<i+1>: fps, drops per second (lynx-zed's `dropped` count), IMU rate, marker."""
        zed = raw.get('zed') or {}
        serials = sorted(zed, key=lambda s: int(s) if str(s).isdigit() else 0)
        for i, key in enumerate(ZED_SLOTS):
            serial = serials[i] if i < len(serials) else None
            st = zed.get(serial) or {}
            shown = serial is not None
            if self.zed_serials.get(key) != serial:
                self.zed_serials[key] = serial
                self.zed_titles[key].setText(f'ZED 2I  {serial}' if shown else '')
                for m, _ in ZED_METRICS:
                    self.rows[key, m][1].pts.clear()
            for w in [self.zed_titles[key]] + [x for m, _ in ZED_METRICS for x in (self.zed_titles[key, m], *self.rows[key, m])]:
                w.setVisible(shown)
            running = st.get('state') == 'running'
            vals = {'rate': st.get('fps'), 'imu': st.get('imu_hz')} if running else {}
            before = ((prev or {}).get('zed') or {}).get(serial) or {}
            if running and dt > 0 and before.get('dropped') is not None:
                vals['drops'] = max(0, (st.get('dropped') or 0) - before['dropped']) / dt
            self._show(key, ZED_METRICS, vals, now)
            q = st.get('imu_quat_xyzw') if running else None
            self._zed_marker(self.markers[key], zed_quat(q) if q and len(q) == 4 else None, st.get('mag') or {})

    @staticmethod
    def _zed_marker(mk, q, mag):
        """Heading axis solid and rotated to the magnetic heading while the SDK calls it GOOD or OK; else the SDK IMU's yaw,
        relative to where the camera was opened (it drifts), with the magnetometer's state beside it."""
        if q is None:
            return mk.set_quat(None)
        roll, pitch, yaw = euler(quat_to_R(q))
        state, hd = mag.get('state'), mag.get('heading_deg')
        field = mag.get('field_uT')
        tip = [f"ZED 2i {mk.label[4:]}: SDK IMU orientation. {YAW_NOTE}"]
        if state in MAG_GOOD and hd is not None:
            acc = mag.get('accuracy_deg')
            mk.yaw_referenced = True
            mk.set_quat(quat_from_euler(roll, pitch, -math.radians(hd)))
            mk.set_yaw(yaw_text('MAG', hd, state=state), ' '.join(tip + [f"Magnetic heading {hd:.1f}° ({state}"
                       + (f", ±{acc:.1f}°" if acc is not None else '') + ')' + (f", field {field} uT" if field else '') + '.']))
            return
        mk.yaw_referenced = False
        mk.set_quat(q)
        why = {'NOT_CALIBRATED': 'magnetometer not calibrated: calibrate it in ZED Sensor Viewer',
               'MAG_NOT_AVAILABLE': 'no magnetometer data', 'NOT_GOOD': 'magnetic heading not good (interference?)'}
        mk.set_yaw(yaw_text('REL', -math.degrees(yaw), state=state or 'NO DATA'),
                   ' '.join(tip + ['Yaw relative to where the camera was opened, drifts; the heading axis is dashed.',
                                   (why.get(state, f'magnetometer state {state}') if state else 'no magnetometer state yet') + '.']))

    def _show(self, key, metrics, vals, now):
        for m, _ in metrics:
            val, spark = self.rows[key, m]
            v = vals.get(m)
            if v is None:
                val.setText('—')
                continue
            spark.push(v, now)
            val.setText({'rate': f'{v:.1f}', 'imu': f'{v:.0f}', 'drops': f'{v:.0f}', 'sync': 'YES' if v else 'NO', 'sats': f'{v:.0f}', 'cn0': f'{v:.0f}'}[m])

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
        self._sbg_marker(mk, (s or {}).get('ekf'), s)

    @staticmethod
    def _sbg_marker(mk, e, s):
        """Marker from EKF Euler angles `e` (rad, NED; rigd's `sbg.ekf` or the tap's quaternion) and rigd's `sbg` status `s`."""
        if not e or any(e.get(k) is None for k in ('roll', 'pitch', 'yaw')):
            return mk.set_quat(None)
        valid = bool(e.get('heading_valid', (s or {}).get('heading_referenced')))
        mk.yaw_referenced = valid
        mk.set_quat(quat_from_euler(e['roll'], e['pitch'], -e['yaw']))
        std = e.get('yaw_std')
        mode = e.get('mode')
        name = EKF_MODES[mode] if isinstance(mode, int) and 0 <= mode < len(EKF_MODES) else '?'
        mk.set_yaw(yaw_text('SBG', math.degrees(e['yaw']), None if std is None else math.degrees(std), valid),
                   f"SBG Ellipse-D: EKF orientation, mode {name}. {YAW_NOTE} "
                   + ('Heading valid (true north).' if valid else 'No heading aid: yaw is relative to start with an uncertainty of up to ±180°.'))

    def on_imu(self, imu):
        """The tap's Livox IMU window ({'t_ns', 'acc' in g, ...}) or None: the marker shows the tilt of the newest samples."""
        livox_marker(self.markers['livox'], imu, self.livox_yaw)


def sbg_euler(q_ned, std=None):
    """`sbg.ekf`-style Euler dict (roll, pitch, yaw in rad, NED, yaw_std) from an EKF_QUAT quaternion (w, x, y, z)."""
    R = quat_to_R(q_ned)
    roll, pitch, yaw = math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))), math.atan2(R[1, 0], R[0, 0])
    return {'roll': roll, 'pitch': pitch, 'yaw': yaw, 'yaw_std': None if std is None else float(std[2])}


def livox_marker(mk, imu, rel):
    """Marker for the Livox: accelerometer tilt of the newest samples of `imu` ({'t_ns', 'gyro', 'acc' in g}) and the
    relative yaw integrated by `rel` (a RelYaw), or greyed when there is none."""
    if imu is None or not len(imu['t_ns']):
        rel.reset()
        return mk.set_quat(None)
    t = np.asarray(imu['t_ns']).astype(np.int64)
    a = np.asarray(imu['acc'], float)[t >= t[-1] - int(TILT_S * 1e9)].mean(0)
    yaw = rel.update(t, imu['gyro'], imu['acc'])
    mk.set_yaw(yaw_text('REL', -math.degrees(yaw)), f'Livox Mid-360: accelerometer tilt. Yaw is the gyro integrated about the vertical '
               f'since the preview started, drifts, no heading. {YAW_NOTE}')
    if np.linalg.norm(a) >= MIN_G:
        mk.set_quat(quat_from_euler(*tilt_from_accel(a), yaw))
