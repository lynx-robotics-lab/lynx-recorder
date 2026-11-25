#!/usr/bin/env python3
"""THROWAWAY UI/UX preview v2: ZED-tools design language (flat black, edge-to-edge viewports, single lime accent,
outline icons, monospace telemetry). Static data, no sensors, no recording.
Run:  venv/bin/python preview2.py               (interactive; Black/White switch top-right)
      venv/bin/python preview2.py --shots DIR    (render screens to PNG, offscreen)"""
import math, os, sys
import numpy as np
from PySide6.QtCore import Qt, QRectF, QPointF, QSize, QByteArray, QPoint
from PySide6.QtGui import QImage, QPainter, QColor, QPen, QFont, QFontDatabase, QPolygonF, QIcon, QPixmap, QLinearGradient
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (QApplication, QMainWindow, QWidget, QHBoxLayout, QVBoxLayout, QGridLayout, QLabel,
                               QPushButton, QStackedWidget, QFrame, QLineEdit, QButtonGroup, QListWidget,
                               QListWidgetItem, QSizePolicy, QMenu, QColorDialog)

HERE = os.path.dirname(os.path.abspath(__file__))
D = np.load(os.path.join(HERE, 'data.npz'))
HES, LIV, IMU = D['hesai'], D['livox'], D['imu']

MODES = {
    'Black': dict(void='#000000', chrome='#191919', raised='#2d2d2d', line='#2d2d2d', edge='#4a4a4a',
                  fg='#ffffff', fg2='#c2c2c2', fg3='#898989', fg4='#5e5e5e',
                  acc_fill='#c6aaff', acc_ink='#c6aaff', acc_line='#c6aaff', on_acc='#000000',
                  rec='#ff3b30', warn='#ffb020', hes=(236, 236, 236), liv=(198, 170, 255), grid=(34, 34, 34),
                  axes=('#ffffff', '#c6aaff', '#7a7a7a')),
    'White': dict(void='#ffffff', chrome='#efefef', raised='#e2e2e2', line='#dadada', edge='#b8b8b8',
                  fg='#000000', fg2='#333333', fg3='#6b6b6b', fg4='#9a9a9a',
                  acc_fill='#c6aaff', acc_ink='#7c5cff', acc_line='#7c5cff', on_acc='#000000',
                  rec='#e0241b', warn='#b86e00', hes=(24, 24, 24), liv=(124, 92, 255), grid=(232, 232, 232),
                  axes=('#000000', '#7c5cff', '#9a9a9a')),
}
ACC = os.environ.get('ACCENT')  # preview-only override: 'fill,ink_on_white'
if ACC:
    _f, _i = ACC.split(',')
    MODES['Black'].update(acc_fill=_f, acc_ink=_f, acc_line=_f, liv=tuple(int(_f[k:k + 2], 16) for k in (1, 3, 5)), axes=('#ffffff', _f, '#7a7a7a'))
    MODES['White'].update(acc_fill=_f, acc_ink=_i, liv=tuple(int(_i[k:k + 2], 16) for k in (1, 3, 5)), axes=('#000000', _i, '#9a9a9a'))
T = dict(MODES['Black'])
DEFAULT_PTS = {m: {'hes': MODES[m]['hes'], 'liv': MODES[m]['liv']} for m in MODES}
# point-colour swatches per mode (each readable on that mode's viewport background)
SWATCHES = {'Black': [('White', '#ececec'), ('Silver', '#8f8f8f'), ('Lavender', '#c6aaff'), ('Ice', '#7fe3ff'),
                      ('Mint', '#7ff2c0'), ('Sand', '#ffd08a'), ('Coral', '#ff8f7a'), ('Rose', '#ff9ad5')],
            'White': [('Black', '#181818'), ('Graphite', '#6b6b6b'), ('Violet', '#7c5cff'), ('Teal', '#00839e'),
                      ('Green', '#1a8f5a'), ('Ochre', '#a86b00'), ('Brick', '#c2412d'), ('Magenta', '#c2338f')]}
MAIN = None
SANS, MONO = 'Geist', 'Geist Mono'
ICONS = os.path.join(HERE, 'icons')


def icon(name, color=None, size=18, fill=None):
    svg = open(os.path.join(ICONS, name + '.svg')).read().replace('currentColor', color or T['acc_ink'])
    if fill: svg = svg.replace('fill="none"', f'fill="{fill}"', 1)
    r = QSvgRenderer(QByteArray(svg.encode())); pm = QPixmap(size * 2, size * 2); pm.fill(Qt.transparent)
    p = QPainter(pm); r.render(p); p.end(); pm.setDevicePixelRatio(2)
    return QIcon(pm)


def qss():
    t = T
    return f"""
* {{ font-family: '{SANS}'; font-size: 13px; color: {t['fg']}; }}
#root, #chrome {{ background: {t['chrome']}; }}
#header {{ background: {t['void']}; }}
#footer {{ background: {t['void']}; }}
#tabs {{ background: {t['chrome']}; border-bottom: 1px solid {t['line']}; }}
QPushButton#tab {{ background: transparent; border: none; border-bottom: 2px solid transparent; color: {t['fg3']};
                  padding: 11px 2px 9px 2px; margin-right: 22px; font-size: 13px; font-weight: 500; }}
QPushButton#tab:hover {{ color: {t['fg']}; }}
QPushButton#tab:checked {{ color: {t['fg']}; border-bottom: 2px solid {t['acc_line']}; }}
QLabel#word {{ font-size: 19px; font-weight: 600; letter-spacing: -0.3px; }}
QLabel#status {{ font-family: '{MONO}'; font-size: 11px; color: {t['acc_ink']}; letter-spacing: 1.2px; }}
QLabel#meta {{ font-family: '{MONO}'; font-size: 11px; color: {t['fg3']}; letter-spacing: .6px; }}
QLabel#metaw {{ font-family: '{MONO}'; font-size: 11px; color: {t['fg2']}; letter-spacing: .6px; }}
QLabel#h {{ font-size: 14px; font-weight: 600; }}
QLabel#body {{ color: {t['fg2']}; }}
QLabel#num {{ font-family: '{MONO}'; font-size: 24px; }}
QLabel#numL {{ font-family: '{MONO}'; font-size: 44px; letter-spacing: -1px; }}
QLabel#numXL {{ font-family: '{MONO}'; font-size: 76px; letter-spacing: -3px; }}
QFrame#div {{ background: {t['line']}; max-height: 1px; min-height: 1px; }}
QFrame#vdiv {{ background: {t['line']}; max-width: 1px; min-width: 1px; }}
QFrame#tile {{ background: {t['void']}; border: 1px solid {t['line']}; }}
QPushButton {{ background: transparent; border: 1px solid {t['edge']}; border-radius: 3px; padding: 7px 14px; font-weight: 500; }}
QPushButton:hover {{ border-color: {t['fg2']}; }}
QPushButton:disabled {{ color: {t['fg4']}; border-color: {t['line']}; }}
QPushButton#primary {{ background: {t['acc_fill']}; color: {t['on_acc']}; border: 1px solid {t['acc_fill']}; font-weight: 600; }}
QPushButton#rec {{ background: {t['void']}; border: 1px solid {t['edge']}; border-radius: 3px; padding: 13px; font-size: 14px; font-weight: 600; }}
QPushButton#rec:hover {{ border-color: {t['rec']}; }}
QPushButton#ib {{ background: transparent; border: none; padding: 3px; }}
QPushButton#mt {{ background: transparent; border: none; border-bottom: 1px solid transparent; border-radius: 0; color: {t['fg3']};
                 font-family: '{MONO}'; font-size: 11px; letter-spacing: 1px; padding: 3px 0; margin-right: 14px; }}
QPushButton#mt:hover {{ color: {t['fg']}; }}
QPushButton#mt:checked {{ color: {t['fg']}; border-bottom: 1px solid {t['acc_line']}; }}
QPushButton#mt:disabled {{ color: {t['fg4']}; }}
QLineEdit {{ background: {t['void']}; border: 1px solid {t['edge']}; border-radius: 3px; padding: 7px 10px; }}
QLineEdit:focus {{ border-color: {t['acc_line']}; }}
QListWidget {{ background: transparent; border: none; outline: none; }}
QListWidget::item {{ border-left: 2px solid transparent; }}
QListWidget::item:selected {{ background: {t['raised']}; border-left: 2px solid {t['acc_line']}; }}
QListWidget::item:hover:!selected {{ background: {t['raised']}; }}
QPushButton#legend {{ background: transparent; border: none; border-radius: 2px; padding: 3px 8px 3px 6px; text-align: left;
                     font-family: '{MONO}'; font-size: 11px; letter-spacing: .6px; color: {t['fg2']}; }}
QPushButton#legend:hover {{ color: {t['fg']}; background: {t['raised']}; }}
QMenu {{ background: {t['chrome']}; border: 1px solid {t['edge']}; padding: 6px 0; }}
QMenu::item {{ padding: 6px 26px 6px 10px; color: {t['fg']}; }}
QMenu::item:selected {{ background: {t['raised']}; }}
QMenu::item:disabled {{ color: {t['fg3']}; font-family: '{MONO}'; font-size: 11px; }}
QMenu::separator {{ height: 1px; background: {t['line']}; margin: 5px 0; }}
QMenu::icon {{ padding-left: 6px; }}
QScrollBar:vertical {{ background: transparent; width: 6px; }} QScrollBar::handle:vertical {{ background: {t['edge']}; }}
"""


# ---------------------------------------------------------------- tiny layout helpers
def L(text, obj=None, wrap=False, color=None):
    l = QLabel(text); l.setTextFormat(Qt.RichText)
    if obj: l.setObjectName(obj)
    if wrap: l.setWordWrap(True)
    if color: l.setStyleSheet(f'color:{color}')
    return l


def add(target, item, *a):
    target.addLayout(item, *a) if isinstance(item, (QHBoxLayout, QVBoxLayout, QGridLayout)) else target.addWidget(item, *a)


def H(*items, spacing=8, margins=None):
    h = QHBoxLayout(); h.setSpacing(spacing)
    if margins is not None: h.setContentsMargins(*margins)
    for it in items: h.addStretch(1) if it is None else add(h, it)
    return h


def V(*items, spacing=8, margins=None):
    v = QVBoxLayout(); v.setSpacing(spacing)
    if margins is not None: v.setContentsMargins(*margins)
    for it in items: v.addStretch(1) if it is None else add(v, it)
    return v


def div(vertical=False):
    f = QFrame(); f.setObjectName('vdiv' if vertical else 'div'); return f


def toggles(names, checked=0, cb=None, disabled=()):
    w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(0); g = QButtonGroup(w)
    for i, n in enumerate(names):
        b = QPushButton(n); b.setObjectName('mt'); b.setCheckable(True); b.setChecked(i == checked); b.setEnabled(i not in disabled)
        g.addButton(b, i); h.addWidget(b)
    h.addStretch(1)
    if cb: g.idClicked.connect(cb)
    return w


def ibtn(name, tip='', size=18, color=None):
    b = QPushButton(); b.setObjectName('ib'); b.setIcon(icon(name, color, size)); b.setIconSize(QSize(size, size)); b.setToolTip(tip)
    return b


def panel(widget_or_layout, width=None, margins=(20, 18, 20, 18)):
    w = QWidget(); w.setObjectName('chrome'); v = QVBoxLayout(w); v.setContentsMargins(*margins); v.setSpacing(0); add(v, widget_or_layout)
    if width: w.setFixedWidth(width)
    return w


def readout(value, label, big='num', color=None):
    return V(L(value, big, color=color), L(label, 'meta'), spacing=2)


def polyline(p, xs, ys):
    p.drawPolyline(QPolygonF([QPointF(x, y) for x, y in zip(np.asarray(xs, float).tolist(), np.asarray(ys, float).tolist())]))


def swatch(hexc, size=10):
    pm = QPixmap(size * 2, size * 2); pm.fill(QColor(hexc)); pm.setDevicePixelRatio(2); return QIcon(pm)


def color_menu(anchor, key, name):
    m = QMenu(anchor)
    m.addAction(f'{name} points').setEnabled(False)
    cur = '#%02x%02x%02x' % tuple(T[key])
    for n, c in SWATCHES[MAIN.mode]:
        a = m.addAction(swatch(c), n + ('      ✓' if c.lower() == cur else ''))
        a.triggered.connect(lambda _=False, c=c: MAIN.set_sensor_color(key, c))
    m.addSeparator()
    is_custom = cur not in [c.lower() for _, c in SWATCHES[MAIN.mode]]
    m.addAction('Custom colour…' + ('      ✓' if is_custom else '')).triggered.connect(lambda: custom_color(anchor, key, name))
    m.addAction('Reset to default').triggered.connect(lambda: MAIN.set_sensor_color(key, None))
    return m


def custom_color(anchor, key, name):
    c = QColorDialog.getColor(QColor(*T[key]), anchor.window(), f'{name} point colour')
    if c.isValid(): MAIN.set_sensor_color(key, c.name())


class Legend(QWidget):
    """Clickable per-sensor legend over the viewport: click a sensor to change its point colour."""
    SENSORS = (('hes', 'Hesai Pandar40P'), ('liv', 'Livox Mid-360'))

    def __init__(self, parent):
        super().__init__(parent); v = QVBoxLayout(self); v.setContentsMargins(8, 0, 0, 0); v.setSpacing(0); self.btns = {}
        for key, name in self.SENSORS:
            b = QPushButton(f' {name.upper()}   ▾'); b.setObjectName('legend'); b.setIcon(swatch('#%02x%02x%02x' % tuple(T[key])))
            b.setIconSize(QSize(9, 9)); b.setToolTip(f'Change {name} point colour'); b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(lambda _=False, b=b, key=key, name=name: self.open(b, key, name)); v.addWidget(b); self.btns[key] = b
        self.adjustSize()

    def open(self, b, key, name):
        m = color_menu(b, key, name); m.exec(b.mapToGlobal(QPoint(0, 0)) - QPoint(0, m.sizeHint().height()))


# ---------------------------------------------------------------- viewport: pure black, square, HUD in mono
class Viewport(QWidget):
    def __init__(self, top=False, layers=None, hud=('tc',), tag=None):
        super().__init__(); self.setMinimumSize(360, 240); self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.source, self.cmode, self.layers, self.hud, self.tag = 0, 0, layers, hud, tag
        self.yaw, self.pitch, self.dist = (math.radians(-90), math.radians(89.5), 23) if top else (math.radians(-118), math.radians(30), 22)
        self.center = np.array([-2.6, 4.2, -0.4]); self._drag = None
        self.legend = Legend(self) if 'count' in hud else None

    def resizeEvent(self, e):
        if self.legend: self.legend.move(6, self.height() - 30 - self.legend.height())

    def set_source(self, s): self.source = s; self.update()
    def set_cmode(self, c): self.cmode = c; self.update()

    def parts(self):
        if self.layers is not None: return [(p, T[k]) for p, k in self.layers]
        return ([(HES, T['hes'])] if self.source in (0, 1) else []) + ([(LIV, T['liv'])] if self.source in (0, 2) else [])

    def render(self, w, h):
        img = np.empty((h, w, 4), np.uint8); img[..., 3] = 255; img[..., :3] = QColor(T['void']).getRgb()[:3]
        cy, sy, cp, sp = math.cos(self.yaw), math.sin(self.yaw), math.cos(self.pitch), math.sin(self.pitch)
        fwd = np.array([cp * cy, cp * sy, sp]); right = np.array([-sy, cy, 0.0]); up = np.cross(right, fwd)
        eye = self.center - fwd * self.dist; f = 1.0 * h

        def proj(P):
            q = P - eye; z = q @ fwd; m = z > 0.3
            return (q @ right)[m] / z[m] * f + w / 2, -(q @ up)[m] / z[m] * f + h / 2, m
        t = np.linspace(0, 2 * np.pi, 720)
        for r in (5, 10, 15, 20, 25):
            x, y, _ = proj(np.column_stack([r * np.cos(t), r * np.sin(t), np.full_like(t, -1.6)]))
            k = (x >= 0) & (x < w) & (y >= 0) & (y < h); img[y[k].astype(int), x[k].astype(int), :3] = T['grid']
        for pts, col in self.parts():
            x, y, m = proj(pts[:, :3]); k = (x >= 0) & (x < w - 1) & (y >= 0) & (y < h - 1)
            xi, yi, sel = x[k].astype(int), y[k].astype(int), pts[m][k]
            if self.cmode == 0: c = np.broadcast_to(np.array(col, np.uint8), (len(xi), 3))
            else:
                v = np.clip(sel[:, 3] / 100.0, 0, 1) if self.cmode == 1 else np.clip((sel[:, 2] + 1.6) / 4.0, 0, 1)
                lo, hi = np.array(T['grid']) * 0 + (np.array([70, 70, 70]) if T['void'] == '#000000' else np.array([190, 190, 190])), np.array(T['liv'])
                c = (lo * (1 - v[:, None]) + hi * v[:, None]).astype(np.uint8)
            img[yi, xi, :3] = c; img[yi, xi + 1, :3] = c
        return QImage(img.data, w, h, 4 * w, QImage.Format_RGBA8888).copy()

    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.TextAntialiasing); W, Hh = self.width(), self.height()
        p.drawImage(0, 0, self.render(W, Hh))
        mono = lambda s, wt=QFont.Normal: QFont(MONO, s, wt)
        g = QLinearGradient(0, 0, 0, 96); c0 = QColor(T['void']); c0.setAlpha(235); c1 = QColor(T['void']); c1.setAlpha(0)
        g.setColorAt(0, c0); g.setColorAt(1, c1); p.fillRect(QRectF(0, 0, W, 96), g)  # keeps HUD text legible over points
        if self.tag:
            p.setFont(mono(9)); p.setPen(QColor(T['fg3'])); p.drawText(16, 24, self.tag[0])
            p.setFont(mono(22)); p.setPen(QColor(T[self.tag[2]] if len(self.tag) > 2 else T['fg'])); p.drawText(16, 54, self.tag[1])
        if 'tc' in self.hud:
            p.setFont(mono(28)); p.setPen(QColor(T['fg'])); p.drawText(QRectF(0, Hh - 64, W - 18, 40), Qt.AlignRight, '14:32:43.100')
            p.setFont(mono(8)); p.setPen(QColor(T['acc_ink'])); p.drawText(QRectF(0, Hh - 24, W - 20, 14), Qt.AlignRight, 'PTP  ·  UTC  ·  LOCKED')
        if 'frame' in self.hud:
            p.setFont(mono(28)); p.setPen(QColor(T['fg'])); p.drawText(QRectF(0, Hh - 64, W - 18, 40), Qt.AlignRight, '1630')
            p.setFont(mono(8)); p.setPen(QColor(T['fg3'])); p.drawText(QRectF(0, Hh - 24, W - 20, 14), Qt.AlignRight, 'FRAME  /  7610   ·   02:43.000')
        if 'count' in self.hud:
            n = sum(len(a) for a, _ in self.parts()); p.setFont(mono(8)); p.setPen(QColor(T['fg3']))
            p.drawText(16, Hh - 16, f'{n:,} PTS   ·   HESAI {len(HES):,}   ·   LIVOX {len(LIV):,}')
        p.end()

    def mousePressEvent(self, e): self._drag = e.position()
    def mouseMoveEvent(self, e):
        if self._drag is None: return
        d = e.position() - self._drag; self._drag = e.position()
        self.yaw -= d.x() * 0.008; self.pitch = max(-1.5, min(1.565, self.pitch + d.y() * 0.008)); self.update()
    def mouseReleaseEvent(self, e): self._drag = None
    def wheelEvent(self, e): self.dist = max(3, min(80, self.dist * (0.9 if e.angleDelta().y() > 0 else 1.1))); self.update()


def overlay_controls(view):
    """Mono text toggles sitting on top of the viewport, top-left."""
    w = QWidget(view); w.setAttribute(Qt.WA_TranslucentBackground)
    v = QVBoxLayout(w); v.setContentsMargins(16, 12, 0, 0); v.setSpacing(4)
    v.addWidget(toggles(['FUSED', 'HESAI', 'LIVOX'], 0, view.set_source)); v.addWidget(toggles(['SENSOR', 'INTENSITY', 'HEIGHT'], 0, view.set_cmode))
    w.resize(360, 64)
    return w


# ---------------------------------------------------------------- plots on void
class ImuStrip(QWidget):
    def __init__(self, cursor=None, h=96):
        super().__init__(); self.setFixedHeight(h); self.cursor = cursor
    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing); W, Hh = self.width(), self.height()
        p.fillRect(self.rect(), QColor(T['void'])); t = IMU[:, 0] - IMU[0, 0]; xs = 70 + t / t[-1] * (W - 86); half = Hh / 2
        for k, (lo, name, s) in enumerate(((1, 'GYRO', 0.25), (4, 'ACCEL', 0.15))):
            mid = k * half + half / 2; blk = IMU[:, lo:lo + 3] - (np.median(IMU[:, lo:lo + 3], 0) if lo == 4 else 0)
            p.setPen(QPen(QColor(T['line']), 1)); p.drawLine(70, int(mid), W - 16, int(mid))
            p.setFont(QFont(MONO, 8)); p.setPen(QColor(T['fg3'])); p.drawText(QRectF(14, mid - 8, 50, 16), Qt.AlignLeft | Qt.AlignVCenter, name)
            for j in range(3): p.setPen(QPen(QColor(T['axes'][j]), 1.1)); polyline(p, xs[::2], (mid - blk[:, j] / s * half * 0.4)[::2])
        if self.cursor is not None:
            x = 70 + self.cursor * (W - 86); p.setPen(QPen(QColor(T['acc_line']), 1)); p.drawLine(int(x), 0, int(x), Hh)
        p.end()


class OffsetTrace(QWidget):
    def __init__(self):
        super().__init__(); self.setMinimumHeight(150)
        rng = np.random.default_rng(3); h = np.cumsum(rng.normal(0, .25, 400)) * .3
        self.h = h - np.convolve(h, np.ones(25) / 25, 'same'); self.l = rng.normal(0, .3, 400)
    def paintEvent(self, e):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing); W, Hh = self.width(), self.height(); m = 64
        p.fillRect(self.rect(), QColor(T['void'])); p.setFont(QFont(MONO, 8))
        for v in (-2, 0, 2):
            y = Hh / 2 - v * (Hh - 30) / 5; p.setPen(QPen(QColor(T['line']), 1)); p.drawLine(m, int(y), W - 16, int(y))
            p.setPen(QColor(T['fg3'])); p.drawText(QRectF(10, y - 8, m - 18, 16), Qt.AlignRight | Qt.AlignVCenter, f'{v:+d} µs')
        for arr, key in ((self.h, 'hes'), (self.l, 'liv')):
            p.setPen(QPen(QColor(*T[key]), 1.2)); polyline(p, np.linspace(m, W - 16, len(arr)), Hh / 2 - arr * (Hh - 30) / 5)
        p.end()


class Lanes(QWidget):
    """Replay timeline on void: one hairline lane per stream with frame ticks, dropout block, bookmark, playhead."""
    def __init__(self):
        super().__init__(); self.setFixedHeight(84); self.pos = 0.214
    def paintEvent(self, e):
        p = QPainter(self); W, Hh = self.width(), self.height(); x0, x1 = 120, W - 20; span = x1 - x0
        p.fillRect(self.rect(), QColor(T['void'])); p.setFont(QFont(MONO, 8))
        for i, (name, key) in enumerate((('HESAI', 'hes'), ('LIVOX', 'liv'), ('LIVOX IMU', None))):
            y = 18 + i * 18; col = QColor(*T[key]) if key else QColor(T['fg3'])
            p.setPen(QColor(T['fg3'])); p.drawText(QRectF(20, y - 7, 96, 14), Qt.AlignLeft | Qt.AlignVCenter, name)
            p.setPen(QPen(QColor(T['line']), 1)); p.drawLine(x0, y, x1, y)
            p.setPen(QPen(col, 1))
            if key:
                for x in np.arange(x0, x0 + span * self.pos, 4.0): p.drawLine(int(x), y - 3, int(x), y + 3)
            else: p.drawLine(x0, y, int(x0 + span * self.pos), y)
        gx = x0 + 0.63 * span; p.fillRect(QRectF(gx, 10, 6, 52), QColor(T['warn']))
        p.setPen(QColor(T['warn'])); p.drawText(int(gx) + 10, 70, 'GAP 0.4 S')
        bx = x0 + 0.41 * span; p.setPen(Qt.NoPen); p.setBrush(QColor(T['acc_ink'])); p.drawPolygon([QPointF(bx - 4, 2), QPointF(bx + 4, 2), QPointF(bx, 8)])
        x = x0 + self.pos * span; p.setPen(QPen(QColor(T['acc_line']), 1.5)); p.drawLine(int(x), 4, int(x), 62)
        p.fillRect(QRectF(x - 4, 60, 8, 8), QColor(T['acc_fill']))
        p.setPen(QColor(T['fg4']))
        for i in range(0, 13, 3): p.drawText(QRectF(x0 + i / 12 * span - 30, Hh - 14, 60, 12), Qt.AlignCenter, f'{i:02d}:00')
        p.end()
    def mousePressEvent(self, e): self.pos = min(1, max(0, (e.position().x() - 120) / (self.width() - 140))); self.update()
    mouseMoveEvent = mousePressEvent


# ---------------------------------------------------------------- pages
def viewport_frame(view, below=None, margins=(18, 18, 18, 18)):
    w = QWidget(); v = QVBoxLayout(w); v.setContentsMargins(*margins); v.setSpacing(1); v.addWidget(view, 1)
    if below is not None: add(v, below)
    return w


def page_live():
    view = Viewport(hud=('tc', 'count')); overlay_controls(view)
    left = viewport_frame(view, ImuStrip())

    def sensor(name, ip, rate, rows):
        r = V(H(L(name, 'h'), None, L('● LIVE', 'status')), L(ip, 'meta'), spacing=3)
        r.addSpacing(10); r.addLayout(H(readout(rate[0], rate[1]), None, *[readout(a, b) for a, b in rows], spacing=18))
        return r
    name = QLineEdit('parking_lot_run')
    rec = QPushButton('  Record'); rec.setObjectName('rec'); rec.setIcon(icon('circle-dot', T['rec'], 18, fill=T['rec'])); rec.setIconSize(QSize(18, 18))
    streams = V(*[H(QLabel(), L(n, 'body'), None, L(s, 'meta')) for n, s in (('Hesai raw packets', '4.5 MB/s'), ('Livox points', '2.9 MB/s'), ('Livox IMU', '0.02 MB/s'))], spacing=6)
    for i in range(streams.count()):
        it = streams.itemAt(i).layout().itemAt(0).widget(); it.setPixmap(icon('check', T['acc_ink'], 14).pixmap(14, 14))
    col = V(
        sensor('Hesai Pandar40P', '192.168.1.201   ·   600 RPM   ·   DUAL RETURN', ('10.0', 'HZ'), (('3600', 'PKT/S'), ('+0.18', 'µS PTP'))),
        div(),
        sensor('Livox Mid-360', '192.168.1.3   ·   POINTS + IMU', ('10.0', 'HZ'), (('200', 'IMU HZ'), ('−0.40', 'µS PTP'))),
        div(),
        V(L('Recording', 'h'), L('Saved to ~/LidarRecordings/2026-11-25_14-30-02_parking_lot_run', 'meta', wrap=True), name, streams, rec,
          H(readout('00:00:00', 'ELAPSED'), None, readout('412 GB', '~22 H LEFT')), spacing=10),
        None, spacing=22)
    w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(0)
    h.addWidget(left, 1); h.addWidget(div(True)); h.addWidget(panel(col, 360))
    return w


def page_replay():
    lib = QListWidget()
    for n, d, sync in (('parking_lot_run', 'TODAY 14:30   ·   12:41   ·   3.9 GB', ('PTP', 'acc_ink')), ('lab_static_calib', 'TODAY 11:02   ·   02:10   ·   0.7 GB', ('PTP', 'acc_ink')),
                       ('corridor_loop_2', 'YESTERDAY 17:45   ·   08:03   ·   2.4 GB', ('PTP', 'acc_ink')), ('corridor_loop_1', 'YESTERDAY 17:31   ·   07:58   ·   2.4 GB', ('NO SYNC', 'warn'))):
        it = QListWidgetItem(); wd = QWidget(); v = V(H(L(n, 'h'), None, L(sync[0], 'meta', color=T[sync[1]])), L(d, 'meta'), spacing=4, margins=(16, 12, 14, 12))
        wd.setLayout(v); it.setSizeHint(QSize(280, 62)); lib.addItem(it); lib.setItemWidget(it, wd)
    lib.setCurrentRow(0)
    search = QLineEdit(); search.setPlaceholderText('Search recordings')
    libcol = V(H(L('Recordings', 'h'), None, ibtn('folder', 'Open folder')), search, lib, spacing=12)

    view = Viewport(hud=('frame', 'count')); overlay_controls(view)
    play = QPushButton(); play.setObjectName('primary'); play.setIcon(icon('play', T['on_acc'], 16, fill=T['on_acc'])); play.setIconSize(QSize(16, 16)); play.setFixedSize(44, 34)
    transport = H(ibtn('skip-back'), ibtn('step-back'), play, ibtn('step-forward'), ibtn('skip-forward'), spacing=10)
    bar = QWidget(); bar.setObjectName('footer')
    bh = H(transport, QWidget(), L('STEP', 'meta'), toggles(['FUSED', 'HESAI', 'LIVOX']), L('SPEED', 'meta'), toggles(['0.1×', '0.25×', '0.5×', '1×', '2×', '4×', '8×'], 3),
           None, L('CALIBRATION', 'meta'), toggles(['AS RECORDED', 'LATEST']), ibtn('download', 'Export'), spacing=14, margins=(20, 10, 20, 12))
    bar.setLayout(bh)
    center = viewport_frame(view, V(Lanes(), bar, ImuStrip(cursor=0.214, h=80), spacing=1))
    w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(0)
    h.addWidget(panel(libcol, 320, (14, 18, 14, 18))); h.addWidget(div(True)); h.addWidget(center, 1)
    return w


def page_calib():
    a = math.radians(6.6); Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    before = LIV.copy(); before[:, :3] = before[:, :3] @ Rz.T
    cur = Viewport(top=True, layers=[(HES, 'hes'), (before, 'liv')], hud=(), tag=('CURRENT', '9.5 %'))
    cand = Viewport(top=True, layers=[(HES, 'hes'), (LIV, 'liv')], hud=(), tag=('CANDIDATE', '48.2 %', 'acc_ink'))
    views = QWidget(); vh = QHBoxLayout(views); vh.setContentsMargins(18, 18, 18, 8); vh.setSpacing(1); vh.addWidget(cur); vh.addWidget(cand)
    left = QWidget(); lv = QVBoxLayout(left); lv.setContentsMargins(0, 0, 0, 14); lv.setSpacing(0); lv.addWidget(views, 1)
    lv.addWidget(L('Top-down view of the band both lidars see. Percent = Livox points within 10 cm of a Hesai surface.', 'meta'), 0, Qt.AlignLeft)
    lv.itemAt(1).widget().setContentsMargins(18, 0, 0, 0)
    run = QPushButton('  Run calibration'); run.setIcon(icon('scan-line', T['acc_ink'], 16)); run.setIconSize(QSize(16, 16))
    acc = QPushButton('Accept'); acc.setObjectName('primary')
    col = V(
        V(L('Self-calibration', 'h'), L('Hold the rig and scene still for about 5 seconds, then run. Nothing changes until you accept.', 'body', wrap=True), H(run, None), spacing=10),
        div(),
        V(L('48.2 %', 'numL', color=T['acc_ink']), L('LIVOX POINTS WITHIN 10 CM  ·  WAS 9.5 %', 'meta'), spacing=2),
        H(readout('5.0', 'CM RMSE'), None, readout('5 / 5', 'STARTS AGREE'), None, readout('12 S', 'RUN TIME')),
        div(),
        V(L('Livox → Hesai', 'h'), H(L('XYZ', 'meta'), None, L('−0.001   −0.003   +0.122 m', 'metaw')), H(L('RPY', 'meta'), None, L('+0.60°   −0.18°   +78.57°', 'metaw')),
          H(L('CHANGE', 'meta'), None, L('YAW −6.6°   Z +2 CM', 'metaw', color=T['acc_ink'])), spacing=8),
        H(acc, QPushButton('Reject'), None, QPushButton('Fine-tune')),
        div(),
        V(L('History', 'h'), *[H(L(d, 'metaw'), None, L(s, 'meta', color=c)) for d, s, c in
                               (('TODAY 11:07', '48.2 %   ACTIVE', T['acc_ink']), ('TODAY 10:46', '9.5 %', T['fg3']), ('TODAY 10:45', 'FIRST ESTIMATE', T['fg3']))], spacing=8),
        None, spacing=20)
    w = QWidget(); h = QHBoxLayout(w); h.setContentsMargins(0, 0, 0, 0); h.setSpacing(0)
    h.addWidget(left, 1); h.addWidget(div(True)); h.addWidget(panel(col, 380))
    return w


def page_sync():
    clock = V(L('14:32:43.100', 'numXL'), L('PTP GRANDMASTER   ·   THIS PC   ·   UTC   ·   ptp4l ON enp5s0, SOFTWARE TIMESTAMPS', 'status'), spacing=4)
    master = V(L('Master clock', 'h'), toggles(['THIS PC', 'GPS + PPS  (LATER BUILD)'], 0, disabled=(1,)), spacing=8)
    reads = H(readout('+0.18 µs', 'HESAI OFFSET  ·  LOCKED', 'numL', T['acc_ink']), None, readout('−0.40 µs', 'LIVOX OFFSET  ·  SYNCED', 'numL', T['acc_ink']), None,
              readout('0.3 ms', 'FRAME SKEW  ·  SYNC ANGLE 0°', 'numL'), None, readout('—', 'GPS  ·  NOT INSTALLED', 'numL', T['fg4']))
    checks = QGridLayout(); checks.setHorizontalSpacing(30); checks.setVerticalSpacing(10)
    for i, (ok, t) in enumerate(((True, 'Rig address 192.168.1.100/24 on enp5s0'), (True, 'Receive buffer 128 MB'), (True, 'ptp4l starts at boot'), (False, 'Hesai firetime file missing'))):
        lab = QLabel(); lab.setPixmap(icon('check' if ok else 'x', T['acc_ink'] if ok else T['warn'], 14).pixmap(14, 14))
        r = H(lab, L(t, 'body'), spacing=8)
        if not ok: r.addWidget(QPushButton('Fix'))
        r.addStretch(1); checks.addLayout(r, i // 2, i % 2)
    trace = V(H(L('Offset to master, last 5 min', 'h'), None, L(f'<span style="color:rgb{T["hes"]}">■</span> HESAI&nbsp;&nbsp;&nbsp;<span style="color:rgb{T["liv"]}">■</span> LIVOX', 'meta')), OffsetTrace(), spacing=10)
    col = V(clock, div(), H(master, None), reads, div(), V(L('System', 'h'), checks, spacing=10), div(), trace, None, spacing=24)
    return panel(col, None, (36, 30, 36, 24))


def page_devices():
    grid = QGridLayout(); grid.setSpacing(1)
    devs = (('Hesai Pandar40P', 'LIDAR  ·  BUILT-IN DRIVER', True, (('IP', '192.168.1.201'), ('DATA', 'UDP 2368'), ('CONTROL', 'PTC 9347'), ('SPIN', '600 RPM'))),
            ('Livox Mid-360', 'LIDAR + IMU  ·  BUILT-IN DRIVER', True, (('IP', '192.168.1.3'), ('HOST', '192.168.1.100'), ('POINTS', 'UDP 56301'), ('IMU', 'UDP 56401'))),
            ('GPS + PPS', 'TIME + POSITION  ·  LATER BUILD', False, (('LINK', 'SERIAL / USB'), ('PPS', 'GPIO / DCD'))),
            ('Stereo / depth camera', 'CAMERA  ·  LATER BUILD', False, (('TIMING', 'HOST-STAMPED'), ('E.G.', 'ZED, REALSENSE'))))
    for i, (n, sub, live, kvs) in enumerate(devs):
        t = QFrame(); t.setObjectName('tile')
        v = V(H(L(n, 'h'), None, L('● CONNECTED' if live else 'NOT AVAILABLE', 'status' if live else 'meta')), L(sub, 'meta'), spacing=6, margins=(20, 18, 20, 18))
        v.addSpacing(10)
        for k, val in kvs: v.addLayout(H(L(k, 'meta'), None, L(val, 'metaw')))
        v.addStretch(1); v.addLayout(H(None, QPushButton('Configure')))
        t.setLayout(v); t.setEnabled(live); t.setMinimumHeight(230); grid.addWidget(t, i // 2, i % 2)
    addb = QPushButton('  Add sensor'); addb.setObjectName('primary')
    col = V(H(L('Sensors on this rig', 'h'), None, addb), grid, None, spacing=16)
    return panel(col, None, (24, 22, 24, 22))


TABS = [('Live', page_live), ('Replay', page_replay), ('Calibrate', page_calib), ('Sync', page_sync), ('Devices', page_devices)]


class Main(QMainWindow):
    def __init__(self, app):
        super().__init__(); self.app = app; self.setWindowTitle('Lynx Recorder — UI preview v2 (throwaway)'); self.resize(1600, 960); self.cur = 0
        self.build('Black')

    def build(self, mode):
        T.clear(); T.update(MODES[mode]); self.mode = mode; self.app.setStyleSheet(qss())
        root = QWidget(); root.setObjectName('root'); self.setCentralWidget(root)
        outer = QVBoxLayout(root); outer.setContentsMargins(0, 0, 0, 0); outer.setSpacing(0)
        hd = QWidget(); hd.setObjectName('header'); hd.setFixedHeight(56)
        mark = QLabel(); pm = QPixmap(14, 14); pm.fill(QColor(T['acc_fill'])); mark.setPixmap(pm)
        modes = QWidget(); mh = QHBoxLayout(modes); mh.setContentsMargins(0, 0, 0, 0); mh.setSpacing(2)
        for m, ic in (('Black', 'moon'), ('White', 'sun')):
            b = ibtn(ic, f'{m} mode', 18, T['acc_ink'] if m == mode else T['fg4']); b.clicked.connect(lambda _=False, m=m: self.build(m)); mh.addWidget(b)
        hd.setLayout(H(mark, L('Lynx Recorder', 'word'), QWidget(), L('2 SENSORS LIVE   ·   PTP LOCKED   ·   READY TO RECORD', 'status'), None,
                       L('412 GB FREE', 'meta'), QWidget(), modes, ibtn('settings', 'Settings', 18), spacing=12, margins=(20, 0, 18, 0)))
        outer.addWidget(hd)
        tabs = QWidget(); tabs.setObjectName('tabs'); th = QHBoxLayout(tabs); th.setContentsMargins(20, 0, 20, 0); th.setSpacing(0)
        self.stack = QStackedWidget(); self.group = QButtonGroup(self)
        for i, (n, fn) in enumerate(TABS):
            b = QPushButton(n); b.setObjectName('tab'); b.setCheckable(True); self.group.addButton(b, i); th.addWidget(b); self.stack.addWidget(fn())
        th.addStretch(1); outer.addWidget(tabs); outer.addWidget(self.stack, 1)
        ft = QWidget(); ft.setObjectName('footer'); ft.setFixedHeight(40)
        ft.setLayout(H(ibtn('folder', 'Open recording', 16), ibtn('radio', 'Sensors', 16), ibtn('circle-dot', 'Record', 16), QWidget(),
                       L('HESAI 10.0 HZ   |   LIVOX 10.0 HZ   |   IMU 200 HZ   |   0 PACKETS LOST', 'meta'), None, L('UI PREVIEW   ·   V0.1', 'meta'),
                       spacing=12, margins=(18, 0, 20, 0)))
        outer.addWidget(ft)
        self.group.idClicked.connect(self.go); self.go(self.cur)

    def go(self, i):
        self.cur = i; self.group.button(i).setChecked(True); self.stack.setCurrentIndex(i)

    def set_sensor_color(self, key, hexc):
        MODES[self.mode][key] = DEFAULT_PTS[self.mode][key] if hexc is None else tuple(int(hexc[k:k + 2], 16) for k in (1, 3, 5))
        self.build(self.mode)


if __name__ == '__main__':
    shots = sys.argv[sys.argv.index('--shots') + 1] if '--shots' in sys.argv else None
    if shots: os.environ['QT_QPA_PLATFORM'] = 'offscreen'
    app = QApplication(sys.argv)
    for f in os.listdir(os.path.join(HERE, 'fonts2')): QFontDatabase.addApplicationFont(os.path.join(HERE, 'fonts2', f))
    m = Main(app); MAIN = m
    if shots:
        os.makedirs(shots, exist_ok=True); m.show()
        jobs = [('Black', i) for i in range(5)] + [('White', 0), ('White', 1), ('White', 3)]
        if os.environ.get('ONLY_LIVE'): jobs = [('Black', 0), ('White', 0)]
        jobs = [(md, i, None) for md, i in jobs] + [('Black', 0, 'menu'), ('Black', 0, 'custom'), ('White', 0, 'menu')]
        for mode, i, extra in jobs:
            if m.mode != mode: m.build(mode)
            if extra == 'custom': m.set_sensor_color('hes', '#ffd08a'); m.set_sensor_color('liv', '#7fe3ff')
            m.go(i); app.processEvents(); app.processEvents()
            pm = m.grab()
            if extra == 'menu':
                b = m.stack.widget(0).findChildren(QPushButton, 'legend')[1]; menu = color_menu(b, 'liv', 'Livox Mid-360')
                menu.popup(QPoint(0, 0)); app.processEvents(); mp = menu.grab(); menu.close()
                q = QPainter(pm); q.drawPixmap(b.mapTo(m, QPoint(0, 0)) - QPoint(0, mp.height()), mp); q.end()
            fn = os.path.join(shots, f'{mode.lower()}_{i + 1}_{TABS[i][0].lower()}' + (f'_{extra}' if extra else '') + '.png'); pm.save(fn); print(fn)
            if extra == 'custom': m.set_sensor_color('hes', None); m.set_sensor_color('liv', None)
        sys.exit(0)
    m.show(); sys.exit(app.exec())
