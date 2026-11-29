"""3D orientation marker for an IMU: a small body box with RGB axes drawn from a quaternion (w, x, y, z).

Body frame: x forward, y left, z up. Roll is positive right side down, pitch positive nose up, yaw counter-clockwise from
above. A 6-axis IMU (the Livox) has no heading reference: its marker draws the heading axis dashed and shows yaw as "—".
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


class OrientationMarker(QWidget):
    """Body box and axes on the left; label and roll / pitch / yaw on the right. `set_quat(None)` greys it out."""

    def __init__(self, label, yaw_referenced=True, parent=None):
        super().__init__(parent)
        self.label, self.yaw_referenced, self.q = label, yaw_referenced, None
        self.setFixedSize(150, 86)

    def set_quat(self, q):
        self.q = None if q is None else tuple(q)
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        on = self.q is not None
        R = quat_to_R(self.q if on else (1, 0, 0, 0))
        M = project(R)
        s, c = self.height() / 2.7, np.full(2, self.height() / 2)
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
        x, w = self.height() + 4, self.width() - self.height() - 4
        p.setFont(QFont(MONO, 8))
        p.setPen(QColor(T['fg2'] if on else T['fg4']))
        p.drawText(QRectF(x, 6, w, 14), Qt.AlignLeft | Qt.AlignVCenter, self.label)
        p.setPen(QColor(T['fg3'] if on else T['fg4']))
        if on:
            roll, pitch, yaw = euler(R)
            lines = [f'R  {math.degrees(roll):+.1f}°', f'P  {math.degrees(pitch):+.1f}°',
                     f'Y  {math.degrees(yaw):+.1f}°' if self.yaw_referenced else 'Y  —']
        else:
            lines = ['NO DATA']  # 'NOT CONNECTED' does not fit beside the box
        for k, text in enumerate(lines):
            p.drawText(QRectF(x, 24 + k * 14, w, 14), Qt.AlignLeft | Qt.AlignVCenter, text)
        p.end()
