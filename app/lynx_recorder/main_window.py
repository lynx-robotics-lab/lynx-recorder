"""Main window: header, text tabs, screen stack, footer. Rebuilt from scratch on theme change."""
import shutil
from pathlib import Path

from PySide6.QtGui import QColor, QPixmap
from PySide6.QtWidgets import (QApplication, QButtonGroup, QFileDialog, QHBoxLayout, QLabel, QMainWindow, QMenu,
                               QPushButton, QStackedWidget, QVBoxLayout, QWidget)

from . import __version__, theme
from .theme import T
from .widgets import H, L, ibtn, panel


def placeholder(name):
    def make(win):
        return panel(H(None, L(f'{name.upper()}   ·   NOT BUILT YET', 'meta'), None), None)
    return make


# (tab name, factory(main_window) -> QWidget). Each screen task replaces its placeholder.
TABS = [(n, placeholder(n)) for n in ('Live', 'Replay', 'Calibrate', 'Sync', 'Devices')]


def free_disk(path):
    """'412 GB FREE' for the filesystem holding `path` (or its nearest existing parent)."""
    p = Path(path)
    while not p.exists() and p != p.parent:
        p = p.parent
    return f'{shutil.disk_usage(p).free / 1e9:,.0f} GB FREE'


class MainWindow(QMainWindow):
    def __init__(self, settings):
        super().__init__()
        self.settings = settings
        self.setWindowTitle('Lynx Recorder')
        self.resize(1600, 960)
        self.cur = 0
        self.build(settings.theme)

    def build(self, mode):
        """(Re)build every widget in `mode`, keeping the current tab."""
        self.settings.theme = mode
        theme.use(mode, self.settings)
        self.mode = mode
        QApplication.instance().setStyleSheet(theme.qss())
        root = QWidget()
        root.setObjectName('root')
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        hd = QWidget()
        hd.setObjectName('header')
        hd.setFixedHeight(56)
        mark = QLabel()
        pm = QPixmap(14, 14)
        pm.fill(QColor(T['acc_fill']))
        mark.setPixmap(pm)
        modes = QWidget()
        mh = QHBoxLayout(modes)
        mh.setContentsMargins(0, 0, 0, 0)
        mh.setSpacing(2)
        self.mode_btns = {}
        for m, ic in (('Black', 'moon'), ('White', 'sun')):
            b = ibtn(ic, f'{m} mode', 18, T['acc_ink'] if m == mode else T['fg4'])
            b.clicked.connect(lambda _=False, m=m: self.build(m))
            mh.addWidget(b)
            self.mode_btns[m] = b
        gear = ibtn('settings', 'Settings', 18)
        gear.clicked.connect(lambda: self.settings_menu(gear))
        self.status = L('NO SENSORS RUNNING', 'status')
        self.disk = L(free_disk(self.settings.recordings_root), 'meta')
        hd.setLayout(H(mark, L('Lynx Recorder', 'word'), QWidget(), self.status, None, self.disk, QWidget(), modes, gear,
                       spacing=12, margins=(20, 0, 18, 0)))
        outer.addWidget(hd)

        tabs = QWidget()
        tabs.setObjectName('tabs')
        th = QHBoxLayout(tabs)
        th.setContentsMargins(20, 0, 20, 0)
        th.setSpacing(0)
        self.stack = QStackedWidget()
        self.group = QButtonGroup(self)
        for i, (n, make) in enumerate(TABS):
            b = QPushButton(n)
            b.setObjectName('tab')
            b.setCheckable(True)
            self.group.addButton(b, i)
            th.addWidget(b)
            self.stack.addWidget(make(self))
        th.addStretch(1)
        outer.addWidget(tabs)
        outer.addWidget(self.stack, 1)

        ft = QWidget()
        ft.setObjectName('footer')
        ft.setFixedHeight(40)
        self.rates = L('HESAI — HZ   |   LIVOX — HZ   |   IMU — HZ   |   — PACKETS LOST', 'meta')
        ft.setLayout(H(ibtn('folder', 'Open recording', 16), ibtn('radio', 'Sensors', 16), ibtn('circle-dot', 'Record', 16),
                       QWidget(), self.rates, None, L(f'LYNX RECORDER   ·   V{__version__}', 'meta'),
                       spacing=12, margins=(18, 0, 20, 0)))
        outer.addWidget(ft)
        self.group.idClicked.connect(self.go)
        self.go(self.cur)

    def go(self, i):
        self.cur = i
        self.group.button(i).setChecked(True)
        self.stack.setCurrentIndex(i)

    def set_sensor_color(self, key, hexc):
        """Save sensor `key`'s point colour for the current mode (None = default) and restyle."""
        self.settings.set_point_color(self.mode, key, hexc)
        self.build(self.mode)

    def settings_menu(self, anchor):
        m = QMenu(self)
        m.addAction(f'RECORDINGS   {self.settings.recordings_root}').setEnabled(False)
        m.addAction('Change recordings folder…').triggered.connect(self.pick_root)
        m.exec(anchor.mapToGlobal(anchor.rect().bottomLeft()))

    def pick_root(self):
        d = QFileDialog.getExistingDirectory(self, 'Recordings folder', self.settings.recordings_root)
        if d:
            self.settings.recordings_root = d
            self.disk.setText(free_disk(d))
