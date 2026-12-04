"""Transport bar (as in preview2): first / prev / play / next / last, step mode, speed, calibration.

On a narrow window (a 1366 px laptop) the calibration choice drops to a second row instead of widening the window."""
from PySide6.QtCore import QSize, Qt
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QHBoxLayout, QPushButton, QWidget

from ..icons import icon
from ..theme import T
from ..widgets import H, L, V, ibtn, toggles
from .player import SPEEDS


def _speed(s):
    return f'{s:g}×'


def _dim(b, name, size, fill=None):
    """Give `b` an fg4 icon when disabled (Qt's own disabled tint lightens it on Black)."""
    ic = b.icon()
    ic.addPixmap(icon(name, T['fg4'], size, fill=fill and T['fg4']).pixmap(QSize(size, size), 2.0), QIcon.Disabled)
    b.setIcon(ic)


class Transport(QWidget):
    def __init__(self, step=0, speed=3, cal=0):
        super().__init__()
        self.setObjectName('footer')
        self.first, self.prev = ibtn('skip-back', 'First frame'), ibtn('step-back', 'Previous frame')
        self.next, self.last = ibtn('step-forward', 'Next frame'), ibtn('skip-forward', 'Last frame')
        for b, name in ((self.first, 'skip-back'), (self.prev, 'step-back'), (self.next, 'step-forward'),
                        (self.last, 'skip-forward')):
            _dim(b, name, 18)
        self.play = QPushButton()
        self.play.setObjectName('primary')
        self.play.setIconSize(QSize(16, 16))
        self.play.setFixedSize(44, 34)
        self.set_playing(False)
        self.step = toggles(['FUSED', 'HESAI', 'LIVOX'], step)
        self.speed = toggles([_speed(s) for s in SPEEDS], speed)
        self.cal = toggles(['AS RECORDED', 'LATEST'], cal)
        self.calbox = QWidget()
        self.calbox.setLayout(H(L('CALIBRATION', 'meta'), self.cal, spacing=14, margins=(0, 0, 0, 0)))
        self.row1 = H(H(self.first, self.prev, self.play, self.next, self.last, spacing=10), QWidget(),
                      L('STEP', 'meta'), self.step, L('SPEED', 'meta'), self.speed, None, self.calbox, spacing=14)
        self.row2 = QHBoxLayout()  # empty (no height) until the calibration choice moves here
        self.row2.setContentsMargins(0, 0, 0, 0)
        self.setLayout(V(self.row1, self.row2, spacing=8, margins=(20, 10, 20, 12)))
        self.setMinimumWidth(self.row1.minimumSize().width() - self.calbox.minimumSizeHint().width() - 14 + 40)

    def resizeEvent(self, e):
        """Calibration in the first row when it fits, else in the second."""
        super().resizeEvent(e)
        wide = self.row1.indexOf(self.calbox) >= 0
        need = self.minimumWidth() + 14 + self.calbox.minimumSizeHint().width()
        if wide and self.width() < need:
            self.row1.removeWidget(self.calbox)
            self.row2.addWidget(self.calbox, 0, Qt.AlignLeft)
        elif not wide and self.width() >= need:
            self.row2.removeWidget(self.calbox)
            self.row1.addWidget(self.calbox)

    def set_playing(self, on):
        name = 'pause' if on else 'play'
        self.play.setIcon(icon(name, T['on_acc'], 16, fill=T['on_acc']))
        _dim(self.play, name, 16, fill=True)
        self.play.setToolTip('Pause' if on else 'Play')

    def set_active(self, on):
        """Frame buttons work only with a recording open."""
        for b in (self.first, self.prev, self.play, self.next, self.last):
            b.setEnabled(on)
