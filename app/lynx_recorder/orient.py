"""3D orientation marker for an IMU: a small body box with RGB axes drawn from a quaternion (w, x, y, z).

Body frame: x forward, y left, z up. Roll is positive right side down, pitch positive nose up, yaw counter-clockwise from
above. The yaw line always shows a number with its source and accuracy (`yaw_text`, clockwise-positive like a compass
heading). A heading that is not referenced to north (relative yaw, or an EKF with no heading aid) draws the heading axis dashed.
"""
import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QWidget

from .fonts import MONO
from .theme import T
from .widgets import polyline

AXIS_COLORS = ('#ff5a4f', '#5ad17a', '#5a9bff')  # x, y, z
HALF = np.array([0.9, 0.55, 0.3])  # body box half extents (x, y, z)
CORNERS = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * HALF
EDGES = [(i, j) for i in range(8) for j in range(i + 1, 8) if bin(i ^ j).count('1') == 1]
TOP = (1, 3, 7, 5)  # corners with z = +, in loop order


def _view():
    """World -> screen (right, down, depth) for a camera behind, to the right of and above the origin, looking at it."""
    f = -np.array([-0.6, -0.7, 0.5])
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.array([r, -u, f])


VIEW = _view()


def quat_to_R(q):
    """Rotation matrix (body -> world) of quaternion (w, x, y, z); normalised first, identity for a zero quaternion."""
    q = np.asarray(q, float)
    n = np.linalg.norm(q)
    if n == 0:
        return np.eye(3)
    w, x, y, z = q / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def project(R, view=VIEW):
    """`view @ R`: column k is where body axis k lands on screen (right, down, depth). Orthonormal, so a point p of the
    body is drawn at `(project(R) @ p)[:2]`."""
    return view @ np.asarray(R, float)


def euler(R):
    """(roll, pitch, yaw) in radians of a body -> world rotation R = Rz(yaw) Ry(-pitch) Rx(roll)."""
    return math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, R[2, 0]))), math.atan2(R[1, 0], R[0, 0])


def tilt_from_accel(a):
    """(roll, pitch) in radians from a static accelerometer reading (any unit; +z up when level). Gravity only: no yaw."""
    ax, ay, az = a
    return math.atan2(ay, az), math.atan2(ax, math.hypot(ay, az))


def quat_from_tilt(roll, pitch):
    """Quaternion (w, x, y, z) for `roll` and `pitch` with yaw 0: the inverse of `tilt_from_accel`."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(-pitch / 2), math.sin(-pitch / 2)
    return (cp * cr, cp * sr, sp * cr, -sp * sr)  # Ry(-pitch) * Rx(roll)


def quat_from_euler(roll, pitch, yaw):
    """Quaternion (w, x, y, z) of Rz(yaw) Ry(-pitch) Rx(roll), this module's convention (yaw counter-clockwise from above)."""
    w, x, y, z = quat_from_tilt(roll, pitch)
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    return (c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w)


def _deg(v):
    return f'{v:.0f}' if v >= 10 else f'{v:.1f}'


def yaw_text(source, yaw, acc=None, state=None):
    """One short yaw line, `yaw` in degrees clockwise (compass sense). `source` and `state`:
    'SBG' with state True (valid heading) / False (EKF without a heading aid), `acc` the 1-sigma in degrees;
    'MAG' (a magnetic heading) with the SDK's heading state; 'REL' (relative to where it started, drifts), with an optional
    magnetometer state that is not usable ('NOT_CALIBRATED' ...)."""
    yaw = round(yaw, 1) + 0.0  # no "-0.0°"
    if source == 'SBG':
        a = '' if acc is None else f' ±{_deg(acc)}°'
        return f'Y {yaw:+.1f}°{a} ' + ('TRUE' if state else 'EKF')
    if source == 'MAG':
        return f'MAG {yaw % 360:.1f}° {state}'
    return f'REL {yaw:+.1f}°' + (f' mag {MAG_SHORT.get(state, state)}' if state else '')


MAG_SHORT = {'NOT_CALIBRATED': 'NO CAL', 'MAG_NOT_AVAILABLE': 'NONE', 'NOT_GOOD': 'POOR'}


class RelYaw:
    """Relative yaw (radians, counter-clockwise) from a gyro and an accelerometer: the gyro's component along the up
    direction (the mean accelerometer reading of each batch, +z up when still) is integrated. Starts at 0, drifts."""

    GAP_NS = 500_000_000  # a pause longer than this between samples is not integrated
    MIN_G = 0.1

    def __init__(self):
        self.reset()

    def reset(self):
        self.yaw, self.t = 0.0, None

    def update(self, t_ns, gyro, acc):
        """Feed samples ((N,), (N,3) rad/s, (N,3) any unit); samples at or before the last one seen are ignored."""
        t, gyro, acc = np.asarray(t_ns, np.int64), np.asarray(gyro, float), np.asarray(acc, float)
        if self.t is not None and len(t) and t[-1] < self.t:
            self.reset()  # time went backwards: a new run
        if self.t is not None:
            keep = t > self.t
            t, gyro, acc = t[keep], gyro[keep], acc[keep]
        if not len(t):
            return self.yaw
        a = acc.mean(0)
        n = np.linalg.norm(a)
        if n >= self.MIN_G:
            dt = np.diff(np.concatenate([[t[0] if self.t is None else self.t], t]))
            dt = np.where(dt > self.GAP_NS, 0, dt) * 1e-9
            self.yaw += float((gyro @ (a / n)) @ dt)
        self.t = int(t[-1])
        return self.yaw


class OrientationMarker(QWidget):
    """Body box and axes on the left; label, roll and pitch on the right; the yaw line (`set_yaw`) under both.
    `set_quat(None)` greys it out. `box` is the side of the square the box and axes are drawn in."""

    def __init__(self, label, yaw_referenced=True, parent=None, box=86):
        super().__init__(parent)
        self.label, self.yaw_referenced, self.q, self.yaw_line = label, yaw_referenced, None, None
        self.BOX = box
        self.setFixedSize(box + 78, box + 6)

    def set_quat(self, q):
        self.q = None if q is None else tuple(q)
        self.update()

    def set_yaw(self, line, tip=None):
        """The yaw line shown under the box and the marker's tooltip (details: source, accuracy, convention)."""
        self.yaw_line = line
        if tip:
            self.setToolTip(tip)
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        on = self.q is not None
        R = quat_to_R(self.q if on else (1, 0, 0, 0))
        M = project(R)
        s, c = self.BOX / 2.7, np.full(2, self.BOX / 2)
        scr = lambda pts: c + (np.atleast_2d(pts) @ M.T)[:, :2] * s
        pts = scr(CORNERS)
        if (M @ [0, 0, 1])[2] < 0:  # the top face, tinted, only when we look at it from above
            top = QColor(T['acc_fill'] if on else T['fg4'])
            top.setAlpha(60)
            p.setPen(Qt.NoPen)
            p.setBrush(top)
            p.drawPolygon(QPolygonF([QPointF(*pts[i]) for i in TOP]))
        p.setPen(QPen(QColor(T['fg3'] if on else T['fg4']), 1))
        for i, j in EDGES:
            polyline(p, pts[[i, j], 0], pts[[i, j], 1])
        for k, col in enumerate(AXIS_COLORS):
            tip = scr(np.eye(3)[k] * HALF[k] * 1.5)[0]
            pen = QPen(QColor(col if on else T['fg4']), 1.8)
            if k == 0 and not self.yaw_referenced:
                pen.setStyle(Qt.DashLine)  # the heading is not referenced to anything
            p.setPen(pen)
            polyline(p, [c[0], tip[0]], [c[1], tip[1]])
        x, w = self.BOX + 4, self.width() - self.BOX - 4
        p.setFont(QFont(MONO, 8))
        p.setPen(QColor(T['fg2'] if on else T['fg4']))
        p.drawText(QRectF(x, 6, w, 14), Qt.AlignLeft | Qt.AlignVCenter, self.label)
        p.setPen(QColor(T['fg3'] if on else T['fg4']))
        if on:
            roll, pitch, yaw = euler(R)
            lines = [f'R  {math.degrees(roll):+.1f}°', f'P  {math.degrees(pitch):+.1f}°']
            yaw_line = self.yaw_line or f'Y {-math.degrees(yaw):+.1f}°'
        else:
            lines, yaw_line = ['NO DATA'], ''  # 'NOT CONNECTED' does not fit beside the box
        for k, text in enumerate(lines):
            p.drawText(QRectF(x, 24 + k * 14, w, 14), Qt.AlignLeft | Qt.AlignVCenter, text)
        p.drawText(QRectF(4, self.BOX - 10, self.width() - 4, 14), Qt.AlignLeft | Qt.AlignVCenter, yaw_line)
        p.end()
