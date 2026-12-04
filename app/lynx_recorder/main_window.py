"""Main window: header, text tabs, screen stack, footer. Rebuilt from scratch on theme change."""
import os
import shutil
from pathlib import Path

from PySide6.QtCore import QTimer, QUrl
from PySide6.QtGui import QDesktopServices, QKeySequence, QShortcut
from PySide6.QtWidgets import (QApplication, QButtonGroup, QFileDialog, QHBoxLayout, QLabel, QMainWindow, QMenu,
                               QMessageBox, QPushButton, QSizePolicy, QStackedWidget, QVBoxLayout, QWidget)

from . import __version__, theme
from .calib.screen import CalibScreen
from .devices.screen import DevicesScreen
from .live.rigd_client import RigdClient
from .live.screen import LiveScreen
from .live.tap import Tap
from .replay.library import Library
from .replay.screen import ReplayScreen
from .system.helper import Ptp
from .sync.screen import SyncScreen
from .theme import T
from .icons import brand_pixmap, icon
from .widgets import H, L, ThemeSwitch, fbtn, ibtn, panel


def placeholder(name):
    def make(win):
        return panel(H(None, L(f'{name.upper()}   ·   NOT BUILT YET', 'meta'), None), None)
    return make


# (tab name, factory(main_window) -> QWidget). Each screen task replaces its placeholder.
TABS = [(n, placeholder(n)) for n in ('Live', 'Replay', 'Calibrate', 'Sync', 'Devices')]
TABS[0] = ('Live', LiveScreen)
TABS[1] = ('Replay', ReplayScreen)
TABS[2] = ('Calibrate', CalibScreen)
TABS[3] = ('Sync', SyncScreen)
TABS[4] = ('Devices', DevicesScreen)


def free_disk(path):
    """'412 GB FREE' for the recordings folder itself, or None if it is missing or not writable.

    Never falls back to a parent: an unmounted SSD would otherwise report the system disk.
    """
    p = Path(path)
    if not (p.is_dir() and os.access(p, os.W_OK)):
        return None
    return f'{shutil.disk_usage(p).free / 1e9:,.0f} GB FREE'


class MainWindow(QMainWindow):
    def __init__(self, settings):
        super().__init__()
        self.settings = settings
        self.setWindowTitle('Lynx Recorder')
        avail = self.screen().availableGeometry()
        self.resize(min(1600, avail.width()), min(960, avail.height()))
        self.cur = 0
        # rigd's client and the tap live on the window, so a theme rebuild keeps them (and a recording running in rigd)
        self.rigd, self.tap, self.live_name = RigdClient(settings), Tap(), 'session'
        self.rigd.changed.connect(self.tap.on_status)
        self.tap.start()
        self.ptp = Ptp(settings)  # starts ptp4l when nothing runs it; closeEvent stops it again (design.md section 9)
        self.ptp.open()
        self.build(settings.theme)
        self.rigd.changed.connect(self.refresh_footer)
        QShortcut(QKeySequence('Ctrl+R'), self, self.record_key)  # on the window, so a theme rebuild keeps one of each
        for i in range(len(TABS)):
            QShortcut(QKeySequence(f'Ctrl+{i + 1}'), self, lambda i=i: self.go(i))
        # ponytail: disk_usage runs on the GUI thread; a hung network mount would stall it. Move to a
        # worker if recordings ever live on NFS/SMB. U4 may also feed this from rigd status.
        self.disk_timer = QTimer(self, interval=5000, timeout=self.refresh_disk)
        self.disk_timer.start()

    def build(self, mode):
        """(Re)build every widget in `mode`, keeping the current tab. Does not save the theme."""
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
        mark.setPixmap(brand_pixmap(22))
        modes = self.theme_switch = ThemeSwitch(mode, self.set_theme)
        gear = ibtn('settings', 'Settings', 18)
        gear.clicked.connect(lambda: self.settings_menu(gear))
        self.status = L('NO SENSORS RUNNING', 'badge')
        self.status.setSizePolicy(QSizePolicy.Maximum, QSizePolicy.Fixed)  # a pill in the middle of the header, not its full height
        self.disk = L('', 'meta')
        self.refresh_disk()
        hd.setLayout(H(mark, L('Lynx Recorder', 'word'), QWidget(), self.status, None, self.disk, QWidget(), modes, gear,
                       spacing=12, margins=(20, 0, 18, 0)))
        outer.addWidget(hd)

        tabs = QWidget()
        tabs.setObjectName('tabs')
        th = QHBoxLayout(tabs)
        th.setContentsMargins(20, 0, 20, 0)
        th.setSpacing(0)
        self.stack = QStackedWidget()
        self.group = QButtonGroup(tabs)
        for i, (n, make) in enumerate(TABS):
            b = QPushButton(n)
            b.setObjectName('tab')
            b.setToolTip(f'Ctrl+{i + 1}')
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
        self.open_btn = fbtn('folder-open', 'OPEN RECORDINGS', 'Open the recordings folder in the file manager')
        self.open_btn.clicked.connect(self.open_recordings)
        self.rec_btn = fbtn('circle-dot', 'RECORD', '')
        self.rec_btn.clicked.connect(lambda: self.stack.widget(0).toggle_record())  # the Live screen owns the name and rigd call
        ft.setLayout(H(self.open_btn, self.rec_btn, QWidget(), self.rates, None, L(f'LYNX RECORDER   ·   V{__version__}', 'meta'),
                       spacing=12, margins=(10, 0, 20, 0)))
        outer.addWidget(ft)
        self.group.idClicked.connect(self.go)
        self.go(self.cur)
        self.refresh_footer(self.rigd.view())
        self.rigd.changed.emit(self.rigd.view())  # header status and footer rates, which the Live screen owns

    def open_recordings(self):
        """The recordings folder in the file manager (created if missing, so the click always shows something)."""
        root = Path(self.settings.recordings_root)
        root.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(root)))

    def refresh_footer(self, v):
        """The Record button follows rigd: usable while previewing or recording, red and 'STOP' while recording."""
        rec = v['mode'] == 'record'
        b = self.rec_btn
        b.setEnabled(v['state'] == 'running' and v['mode'] in ('preview', 'record'))
        b.setText(' STOP RECORDING' if rec else ' RECORD')
        b.setToolTip('Stop the recording  (Ctrl+R)' if rec else 'Start recording  (Ctrl+R)' if b.isEnabled() else 'Start the live preview first (Live tab)')
        b.setProperty('rec', rec)
        b.setIcon(icon('circle-dot', T['rec'] if rec else T['fg3'] if b.isEnabled() else T['fg4'], 14, fill=T['rec'] if rec else None))
        b.setStyle(b.style())  # re-polish: the rec property changed

    def record_key(self):
        """Ctrl+R: Record / Stop recording, from any tab, when the footer's Record would work."""
        if self.rec_btn.isEnabled():
            self.stack.widget(0).toggle_record()

    def go(self, i):
        if i != 1 and getattr(self, 'replay_player', None):  # leaving Replay pauses it (a rebuild doesn't)
            self.replay_player.play(False)
        if i == 1 and getattr(self, 'cur', 1) != 1:  # recordings made since the last look appear
            for lib in self.findChildren(Library):
                lib.rescan()
        self.cur = i
        self.group.button(i).setChecked(True)
        self.stack.setCurrentIndex(i)

    def set_theme(self, mode):
        """Save `mode` as the user's theme and rebuild in it."""
        self.settings.theme = mode
        self.build(mode)

    def refresh_disk(self):
        free = free_disk(self.settings.recordings_root)
        self.disk.setText(free or 'RECORDINGS FOLDER MISSING')
        self.disk.setStyleSheet('' if free else f"color: {T['warn']};")

    def set_sensor_color(self, key, hexc):
        """Save sensor `key`'s point colour for the current mode (None = default) and restyle."""
        self.settings.set_point_color(self.mode, key, hexc)
        self.build(self.mode)

    def settings_menu(self, anchor):
        m = QMenu(self)
        m.addAction(f'RECORDINGS   {self.settings.recordings_root}').setEnabled(False)
        m.addAction('Change recordings folder…').triggered.connect(self.pick_root)
        auto = m.addAction('Start live preview when the app opens')
        auto.setCheckable(True)
        auto.setChecked(self.settings.autostart_preview)
        auto.toggled.connect(lambda on: setattr(self.settings, 'autostart_preview', on))
        keep = m.addAction('Keep PTP running after closing')
        keep.setCheckable(True)
        keep.setChecked(self.settings.keep_ptp)
        keep.toggled.connect(lambda on: setattr(self.settings, 'keep_ptp', on))
        m.exec(anchor.mapToGlobal(anchor.rect().bottomLeft()))
        m.deleteLater()

    def pick_root(self):
        d = QFileDialog.getExistingDirectory(self, 'Recordings folder', self.settings.recordings_root)
        if d:
            self.settings.recordings_root = d
            self.refresh_disk()
            for lib in self.findChildren(Library):
                lib.rescan(d)

    def ask_quit(self):
        """'keep' | 'stop' | 'cancel': what to do with a recording in progress when the app closes."""
        b = QMessageBox(self)
        b.setWindowTitle('Lynx Recorder')
        b.setText('Recording in progress')
        keep = b.addButton('Keep recording in background', QMessageBox.AcceptRole)
        stop = b.addButton('Stop recording', QMessageBox.DestructiveRole)
        b.addButton('Cancel', QMessageBox.RejectRole)
        b.exec()
        return {keep: 'keep', stop: 'stop'}.get(b.clickedButton(), 'cancel')

    def closeEvent(self, e):
        """A recording may outlive the app (rigd is detached); a preview is stopped to free the sensor ports."""
        v = self.rigd.view()
        keep_bg = False
        if v['mode'] == 'record':
            choice = self.ask_quit()
            if choice == 'cancel':
                e.ignore()
                return
            if choice == 'stop':
                self.rigd.stop_sync()
            keep_bg = choice == 'keep'
        elif v['mode'] == 'preview':
            self.rigd.stop_sync()
        st = getattr(self, 'calib_state', None)
        if st and st.job:  # a calibration worker must not outlive the app
            st.job.cancel()
        self.tap.stop()
        self.rigd.close()
        self.ptp.close(keep_running=keep_bg)  # a recording left running keeps its clock
        super().closeEvent(e)
