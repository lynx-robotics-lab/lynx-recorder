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
