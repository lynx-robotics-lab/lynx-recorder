"""The viewport's "Display" popover: rviz2 PointCloud2 options (colour transformer, gradient, range, size, decay)."""
from dataclasses import replace

from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QColorDialog, QDoubleSpinBox, QFrame, QGridLayout, QPushButton, QWidget

from .icons import swatch
from .pointstyle import AXES, GRADIENTS, TRANSFORMERS
from .theme import to_hex
from .widgets import H, L, ibtn, toggles


def gear_button(on_click, parent=None):
    """The small icon on the viewport toolbar row that opens the popover."""
    b = ibtn('sliders-horizontal', 'Display: point colour, range, size and decay', 15)
    b.setParent(parent)
    b.setCursor(Qt.PointingHandCursor)
    b.clicked.connect(lambda _=False: on_click())
    return b


def flag(text, tip, cb):
    b = QPushButton(text)
    b.setObjectName('mt')
    b.setCheckable(True)
    b.setToolTip(tip)
    b.clicked.connect(lambda on: cb(on))
    return b


def spin(lo, hi, step, suffix, cb, decimals=1):
    sp = QDoubleSpinBox()
    sp.setRange(lo, hi)
    sp.setSingleStep(step)
    sp.setDecimals(decimals)
    sp.setSuffix(suffix)
    sp.setObjectName('pspin')  # theme.qss hides its buttons (the Qt NoButtons style leaves the edit 1 px wide under QSS)
    sp.setKeyboardTracking(False)
    sp.valueChanged.connect(cb)
    return sp


class DisplayPanel(QFrame):
    """Edits a `PointStyle`; every change calls `apply(new_style)`. `sync(style)` shows a style without calling back.

    Flat colour is per sensor and lives in the legend (bottom-left of the viewport); everything else is shared by
    all viewports.
    """

    def __init__(self, parent, style, decay, apply):
        super().__init__(parent, Qt.Popup)
        self.setObjectName('pop')
        self.style, self.apply = style, apply
        g = self.grid = QGridLayout(self)
        g.setContentsMargins(16, 14, 16, 14)
        g.setHorizontalSpacing(14)
        g.setVerticalSpacing(10)
        self.rows = {}

        def row(key, label, *widgets):
            i = len(self.rows)
            lab = L(label, 'meta')
            g.addWidget(lab, i, 0, Qt.AlignTop | Qt.AlignLeft)
            box = QWidget()
            h = H(*widgets, None, spacing=10, margins=(0, 0, 0, 0))
            box.setLayout(h)
            g.addWidget(box, i, 1)
            self.rows[key] = (lab, box)

        self.by = toggles([t.upper() for t in TRANSFORMERS], 0, lambda i: self.set(transformer=TRANSFORMERS[i]))
        self.by.setToolTip('What colours the points: the sensor colour, intensity, one axis, or height (Z)')
        self.axis = toggles(list(AXES), 2, lambda i: self.set(axis=i))
        self.grad = toggles(['RAINBOW', 'MIN / MAX'], 0, lambda i: self.set(gradient=GRADIENTS[i]))
        self.inv = flag('INVERT', 'Swap the ends of the gradient', lambda on: self.set(invert=on))
        self.cmin, self.cmax = QPushButton(), QPushButton()
        for b, field in ((self.cmin, 'c_min'), (self.cmax, 'c_max')):
            b.setObjectName('legend')
            b.setIconSize(QSize(12, 12))
            b.setToolTip('Pick the colour')
            b.clicked.connect(lambda _=False, f=field: self.pick(f))
        self.auto = flag('AUTO', 'Use the lowest and highest value in the cloud', lambda on: self.set(auto=on))
        self.lo, self.hi = (spin(-10000, 10000, 1, '', lambda v, e=e: self.bound(e, v), 2) for e in (0, 1))
        self.size = spin(1, 20, 0.5, ' px', lambda v: self.set(size=v))
        self.decay = spin(0, 30, 0.5, ' s', lambda v: self.set(decay=v))
        for sp in (self.lo, self.hi, self.size, self.decay):
            sp.setFixedWidth(78)
        row('flat', 'COLOUR', L('One colour per sensor: click its name, bottom-left of the view.', 'body', wrap=True))
        row('tr', 'COLOUR BY', self.by)
        row('axis', 'AXIS', self.axis)
        row('grad', 'GRADIENT', self.grad, self.inv)
        row('mm', 'MIN / MAX', self.cmin, self.cmax)
        row('range', 'RANGE', self.auto, self.lo, self.hi)
        row('size', 'POINT SIZE', self.size)
        if decay:
            row('decay', 'DECAY TIME', self.decay)
        g.setColumnStretch(1, 1)
        self.sync(style)

    def set(self, **kw):
        self.apply(replace(self.style, **kw))

    def bound(self, end, v):
        """Edit the manual bound of the channel in use (intensity, or axis / height)."""
        s = self.style
        f = 'i_range' if s.transformer == 'intensity' else 'a_range'
        r = list(getattr(s, f))
        r[end] = v
        self.set(**{f: tuple(r)})

    def pick(self, field):
        self.hide()  # a Qt.Popup would swallow the dialog's clicks
        c = QColorDialog.getColor(QColor(*getattr(self.style, field)), self.window(), 'Gradient colour')
        if c.isValid():
            self.set(**{field: (c.red(), c.green(), c.blue())})

    def sync(self, s):
        """Show `s`: set every control without echoing a change, hide the rows that do not apply."""
        self.style = s
        flat = s.transformer == 'flat'
        for w in (self.by, self.axis, self.grad, self.inv, self.cmin, self.cmax, self.auto, self.lo, self.hi, self.size, self.decay):
            w.blockSignals(True)
        self.by.group.button(TRANSFORMERS.index(s.transformer)).setChecked(True)
        self.axis.group.button(s.axis).setChecked(True)
        self.grad.group.button(GRADIENTS.index(s.gradient)).setChecked(True)
        self.inv.setChecked(s.invert)
        self.cmin.setIcon(swatch(to_hex(s.c_min), 12))
        self.cmax.setIcon(swatch(to_hex(s.c_max), 12))
        self.auto.setChecked(s.auto)
        self.lo.setValue(s.i_range[0] if s.transformer == 'intensity' else s.a_range[0])
        self.hi.setValue(s.i_range[1] if s.transformer == 'intensity' else s.a_range[1])
        self.lo.setEnabled(not s.auto)
        self.hi.setEnabled(not s.auto)
        self.size.setValue(s.size)
        self.decay.setValue(s.decay)
        for w in (self.by, self.axis, self.grad, self.inv, self.cmin, self.cmax, self.auto, self.lo, self.hi, self.size, self.decay):
            w.blockSignals(False)
        show = {'flat': flat, 'tr': True, 'axis': s.transformer == 'axis', 'grad': not flat,
                'mm': not flat and s.gradient == 'minmax', 'range': not flat, 'size': True, 'decay': True}
        for k, (lab, box) in self.rows.items():
            lab.setVisible(show[k])
            box.setVisible(show[k])
        self.adjustSize()
