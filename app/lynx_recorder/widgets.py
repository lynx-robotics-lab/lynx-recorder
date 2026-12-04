"""Tiny layout helpers shared by every screen (from docs/ui-spec/preview2.py)."""
import numpy as np
from PySide6.QtCore import QPointF, QSize, Qt
from PySide6.QtGui import QPolygonF
from PySide6.QtWidgets import QButtonGroup, QFrame, QGridLayout, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget

from .icons import icon
from .theme import T

_LAYOUTS = (QHBoxLayout, QVBoxLayout, QGridLayout)


def L(text, obj=None, wrap=False, color=None):
    """Rich-text label with a stylesheet role (`h`, `meta`, `status`, `num`, ...)."""
    lab = QLabel(text)
    lab.setTextFormat(Qt.RichText)
    if obj:
        lab.setObjectName(obj)
    if wrap:
        lab.setWordWrap(True)
    if color:
        lab.setStyleSheet(f'color:{color}')
    return lab


def steps(*items):
    """A numbered how-to: one short line per step, numbers in the muted ink (body text, wraps)."""
    rows = ''.join(f"<p style='margin:0 0 6px 0'><span style='color:{T['fg3']}'>{i}&nbsp;&nbsp;</span>{t}</p>"
                   for i, t in enumerate(items, 1))
    return L(rows, 'body', wrap=True)


class ElidedLabel(QLabel):
    """Single-line label that shows `full` cut in the middle to fit (the whole text in a tooltip when it was cut)."""

    def __init__(self, obj=None):
        super().__init__()
        self.full = ''
        if obj:
            self.setObjectName(obj)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)  # never asks for the text's width

    def set_full(self, text):
        self.full = text
        self._fit()

    def _fit(self):
        shown = self.fontMetrics().elidedText(self.full, Qt.ElideMiddle, max(0, self.width()))
        self.setText(shown)
        self.setToolTip(self.full if shown != self.full else '')

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self._fit()


def add(target, item, *a):
    if isinstance(item, _LAYOUTS):
        target.addLayout(item, *a)
    else:
        target.addWidget(item, *a)


def _box(box, items, spacing, margins):
    box.setSpacing(spacing)
    if margins is not None:
        box.setContentsMargins(*margins)
    for it in items:
        if it is None:
            box.addStretch(1)
        else:
            add(box, it)
    return box


def H(*items, spacing=8, margins=None):
    """Horizontal layout; `None` items become stretches."""
    return _box(QHBoxLayout(), items, spacing, margins)


def V(*items, spacing=8, margins=None):
    """Vertical layout; `None` items become stretches."""
    return _box(QVBoxLayout(), items, spacing, margins)


def div(vertical=False):
    f = QFrame()
    f.setObjectName('vdiv' if vertical else 'div')
    return f


def toggles(names, checked=0, cb=None, disabled=()):
    """Row of exclusive mono text toggles; `cb(index)` on click. The QButtonGroup is `w.group`."""
    w = QWidget()
    h = QHBoxLayout(w)
    h.setContentsMargins(0, 0, 0, 0)
    h.setSpacing(0)
    w.group = QButtonGroup(w)
    for i, n in enumerate(names):
        b = QPushButton(n)
        b.setObjectName('mt')
        b.setCheckable(True)
        b.setChecked(i == checked)
        b.setEnabled(i not in disabled)
        w.group.addButton(b, i)
        h.addWidget(b)
    h.addStretch(1)
    if cb:
        w.group.idClicked.connect(cb)
    return w


def ibtn(name, tip='', size=18, color=None):
    """Borderless icon button."""
    b = QPushButton()
    b.setObjectName('ib')
    b.setIcon(icon(name, color, size))
    b.setIconSize(QSize(size, size))
    b.setToolTip(tip)
    return b


def fbtn(name, text, tip, color=None):
    """Footer button: icon plus short mono label (role `fb`)."""
    b = QPushButton(' ' + text)
    b.setObjectName('fb')
    b.setIcon(icon(name, color or T['fg3'], 14))
    b.setIconSize(QSize(14, 14))
    b.setToolTip(tip)
    b.setCursor(Qt.PointingHandCursor)
    return b


def scrolled(widget_or_layout, right=14):
    """A borderless vertical scroll area around `widget_or_layout` (for side columns taller than a laptop screen)."""
    from PySide6.QtWidgets import QScrollArea
    inner = QWidget()
    lay = QVBoxLayout(inner)
    lay.setContentsMargins(0, 0, right, 0)
    lay.setSpacing(0)
    add(lay, widget_or_layout)
    sa = QScrollArea()
    sa.setWidget(inner)
    sa.setWidgetResizable(True)
    sa.setFrameShape(QFrame.NoFrame)
    sa.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
    sa.setStyleSheet('QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }')
    return sa


def panel(widget_or_layout, width=None, margins=(20, 18, 20, 18)):
    """Chrome-coloured side/fill panel."""
    w = QWidget()
    w.setObjectName('chrome')
    v = QVBoxLayout(w)
    v.setContentsMargins(*margins)
    v.setSpacing(0)
    add(v, widget_or_layout)
    if width:
        w.setFixedWidth(width)
    return w


def readout(value, label, big='num', color=None):
    """Big mono number over a small mono caption."""
    return V(L(value, big, color=color), L(label, 'meta'), spacing=2)


def polyline(p, xs, ys):
    """Draw a polyline through (xs, ys) with one QPolygonF (never QPainterPath.lineTo loops)."""
    xs, ys = np.asarray(xs, float).tolist(), np.asarray(ys, float).tolist()
    p.drawPolyline(QPolygonF([QPointF(x, y) for x, y in zip(xs, ys)]))


class ThemeSwitch(QPushButton):
    """One sun/moon toggle for the colour mode: a pill track with a knob that carries the current mode's icon
    (moon right = Black, sun left = White). A click asks for the other mode via `on_toggle(mode)`."""

    def __init__(self, mode, on_toggle):
        super().__init__()
        self.mode = mode
        self.setObjectName('themeswitch')
        self.setFixedSize(46, 24)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip(f"{'Black' if mode == 'Black' else 'White'} mode — click for {'White' if mode == 'Black' else 'Black'}")
        self.setAccessibleName('Colour mode')
        self.clicked.connect(lambda: on_toggle('White' if self.mode == 'Black' else 'Black'))

    def paintEvent(self, _e):
        from PySide6.QtCore import QRectF
        from PySide6.QtGui import QColor, QPainter, QPen
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        dark = self.mode == 'Black'
        p.setPen(QPen(QColor(T['edge']), 1))
        p.setBrush(QColor(T['chrome']))
        p.drawRoundedRect(r, r.height() / 2, r.height() / 2)
        # the other mode's icon, faint, on the free side
        d = r.height() - 6
        knob = QRectF(r.right() - d - 3 if dark else r.left() + 3, r.top() + 3, d, d)
        free = QRectF(r.left() + 5 if dark else r.right() - 5 - 12, r.center().y() - 6, 12, 12)
        p.drawPixmap(free.toRect(), icon('sun' if dark else 'moon', T['fg4'], 12).pixmap(12, 12))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(T['acc_ink']))
        p.drawEllipse(knob)
        s = int(d) - 6
        p.drawPixmap(int(knob.center().x() - s / 2), int(knob.center().y() - s / 2),
                     icon('moon' if dark else 'sun', T['void'], s).pixmap(s, s))
        p.end()
