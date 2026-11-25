"""Clickable per-sensor legend that sits over a viewport: click a sensor to change its point colour."""
from PySide6.QtCore import QPoint, QSize, Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import QColorDialog, QMenu, QPushButton, QVBoxLayout, QWidget

from .icons import swatch
from .theme import SWATCHES, T, to_hex

# (key, display name, short HUD label)
SENSORS = (('hes', 'Hesai Pandar40P', 'HESAI'), ('liv', 'Livox Mid-360', 'LIVOX'))


class Legend(QWidget):
    """One button per sensor showing its colour. `colorChanged(key, '#rrggbb' or None)`; None = reset to default."""
    colorChanged = Signal(str, object)

    def __init__(self, parent=None, colors=None, sensors=SENSORS):
        super().__init__(parent)
        self.colors = {k: tuple(T[k]) for k, *_ in sensors} if colors is None else dict(colors)
        v = QVBoxLayout(self)
        v.setContentsMargins(8, 0, 0, 0)
        v.setSpacing(0)
        self.btns = {}
        for key, name, _ in sensors:
            b = QPushButton(f' {name.upper()}   ▾')
            b.setObjectName('legend')
            b.setIconSize(QSize(9, 9))
            b.setToolTip(f'Change {name} point colour')
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(lambda _=False, b=b, key=key, name=name: self.open(b, key, name))
            v.addWidget(b)
            self.btns[key] = b
            self.set_color(key, self.colors[key])
        self.adjustSize()

    def set_color(self, key, rgb):
        self.colors[key] = tuple(rgb)
        self.btns[key].setIcon(swatch(to_hex(rgb)))

    def menu(self, key, name):
        """The colour menu for `key`: mode swatches (current one ticked), custom colour, reset."""
        m = QMenu(self.btns[key])
        m.addAction(f'{name} points').setEnabled(False)
        cur = to_hex(self.colors[key])
        sw = SWATCHES[T['mode']]
        for n, c in sw:
            m.addAction(swatch(c), n + ('      ✓' if c.lower() == cur else '')).triggered.connect(
                lambda _=False, c=c: self.colorChanged.emit(key, c))
        m.addSeparator()
        custom = cur not in [c.lower() for _, c in sw]
        m.addAction('Custom colour…' + ('      ✓' if custom else '')).triggered.connect(lambda: self.custom(key, name))
        m.addAction('Reset to default').triggered.connect(lambda: self.colorChanged.emit(key, None))
        return m

    def custom(self, key, name):
        c = QColorDialog.getColor(QColor(*self.colors[key]), self.window(), f'{name} point colour')
        if c.isValid():
            self.colorChanged.emit(key, c.name())

    def open(self, b, key, name):
        m = self.menu(key, name)
        # a pick can rebuild the window and delete this legend (and the menu) inside exec(): never touch m afterwards
        m.setAttribute(Qt.WA_DeleteOnClose)
        m.exec(b.mapToGlobal(QPoint(0, 0)) - QPoint(0, m.sizeHint().height()))
