"""Replay screen: library on the left; viewport, timeline, transport bar and IMU strip on the right (preview2.py)."""
from datetime import datetime, timezone

from PySide6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from ..viewport import PointViewport
from ..widgets import div, panel
from .imu_strip import ImuStrip
from .library import Library
from .player import Player
from .timeline import Timeline
from .transport import Transport


def timecode(t_ns):
    return datetime.fromtimestamp(t_ns / 1e9, timezone.utc).strftime('%H:%M:%S.%f')[:-3]


class ReplayScreen(QWidget):
    def __init__(self, win):
        super().__init__()
        pl = getattr(win, 'replay_player', None)
        if pl is None:
            pl = win.replay_player = Player(win)  # lives on the window, so a theme rebuild keeps the open session
        self.player = pl
        self.library = Library(win.settings.recordings_root)
        self.view = PointViewport(sources=['Fused', 'Hesai', 'Livox'], source=pl.source)
        self.view.colorChanged.connect(win.set_sensor_color)
        self.timeline, self.imu = Timeline(), ImuStrip()
        self.transport = tr = Transport(pl.step_mode, pl.speed_i, pl.cal_mode)

        center = QWidget()
        v = QVBoxLayout(center)
        v.setContentsMargins(18, 18, 18, 18)
        v.setSpacing(1)
        v.addWidget(self.view, 1)
        for w in (self.timeline, tr, self.imu):
            v.addWidget(w)
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        h.addWidget(panel(self.library, 320, (14, 18, 14, 18)))
        h.addWidget(div(True))
        h.addWidget(center, 1)

        self.library.openRequested.connect(pl.open)
        self.view.sourceChanged.connect(pl.set_source)
        self.timeline.seekRequested.connect(pl.seek_host)
        tr.first.clicked.connect(pl.first)
        tr.last.clicked.connect(pl.last_frame)
        tr.prev.clicked.connect(lambda: pl.step(-1))
        tr.next.clicked.connect(lambda: pl.step(+1))
        tr.play.clicked.connect(lambda: pl.play(not pl.playing))
        tr.step.group.idClicked.connect(lambda i: setattr(pl, 'step_mode', i))
        tr.speed.group.idClicked.connect(pl.set_speed)
        tr.cal.group.idClicked.connect(pl.set_calibration)
        pl.busyChanged.connect(self.set_busy)
        pl.opened.connect(self.on_opened)
        pl.frameShown.connect(self.on_frame)
        pl.playingChanged.connect(tr.set_playing)

        tr.set_playing(pl.playing)
        self.view.set_readout('—', 'NO RECORDING OPEN', 'fg3')
        if pl.ix:
            self.on_opened(pl.ix)
            if pl.last:
                self.on_frame(pl.last)  # stale colours for a moment; set_colors below re-decodes
        self.set_busy(pl.busy)
        pl.set_colors(self.view.colors)

    def set_busy(self, busy):
        self.library.set_busy(busy)
        if busy:
            self.view.set_readout('…', 'OPENING RECORDING', 'fg3')

    def on_opened(self, ix):
        if isinstance(ix, Exception):
            self.view.set_readout('—', f'COULD NOT OPEN: {ix}'.upper()[:80], 'warn')
            return
        self.library.select(str(ix.path))
        self.timeline.set_index(ix)
        if not ix.n:
            self.view.set_readout('—', 'NO FRAMES IN THIS RECORDING', 'warn')

    def on_frame(self, f):
        self.view.set_layers(f['layers'], f['packed'])
        if f.get('error'):
            self.view.set_tag('DECODE ERROR', f['error'][:40].upper(), 'warn')
        elif f['uncalibrated']:
            self.view.set_tag('FUSION', 'UNCALIBRATED', 'warn')
        else:
            self.view.tag = None
        self.view.set_readout(f"{f['h'] + 1}",
                              f"FRAME / {f['n']}   ·   {timecode(f['t_ns'])} {'PTP' if f['ptp'] else 'UTC'}", 'fg3')
        self.timeline.set_playhead(f['t_host'])
        self.imu.set_data(f['imu'], f['t_ns'])
