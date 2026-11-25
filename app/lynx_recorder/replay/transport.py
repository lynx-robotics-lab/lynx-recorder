"""Transport bar (as in preview2): first / prev / play / next / last, step mode, speed, calibration, export."""
from PySide6.QtCore import QSize
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QPushButton, QWidget

from ..icons import icon
from ..theme import T
from ..widgets import H, L, ibtn, toggles
from .player import SPEEDS


def _speed(s):
    return f'{s:g}×'


class Transport(QWidget):
    def __init__(self, step=0, speed=3, cal=0):
        super().__init__()
        self.setObjectName('footer')
        self.first, self.prev = ibtn('skip-back', 'First frame'), ibtn('step-back', 'Previous frame')
        self.next, self.last = ibtn('step-forward', 'Next frame'), ibtn('skip-forward', 'Last frame')
        self.play = QPushButton()
        self.play.setObjectName('primary')
        self.play.setIconSize(QSize(16, 16))
        self.play.setFixedSize(44, 34)
        self.set_playing(False)
        self.step = toggles(['FUSED', 'HESAI', 'LIVOX'], step)
        self.speed = toggles([_speed(s) for s in SPEEDS], speed)
        self.cal = toggles(['AS RECORDED', 'LATEST'], cal)
        self.export = ibtn('download', 'Export comes in a later build', color=T['fg4'])
        ic = self.export.icon()
        ic.addPixmap(ic.pixmap(QSize(18, 18), 2.0), QIcon.Disabled)  # keep fg4; Qt's own disabled tint lightens it on Black
        self.export.setIcon(ic)
        self.export.setEnabled(False)
        self.setLayout(H(H(self.first, self.prev, self.play, self.next, self.last, spacing=10), QWidget(),
                         L('STEP', 'meta'), self.step, L('SPEED', 'meta'), self.speed, None,
                         L('CALIBRATION', 'meta'), self.cal, self.export, spacing=14, margins=(20, 10, 20, 12)))

    def set_playing(self, on):
        name = 'pause' if on else 'play'
        self.play.setIcon(icon(name, T['on_acc'], 16, fill=T['on_acc']))
        self.play.setToolTip('Pause' if on else 'Play')
