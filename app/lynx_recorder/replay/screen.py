"""Replay screen: library on the left; viewport, timeline, transport bar and IMU strip on the right (preview2.py)."""
from datetime import datetime, timezone

import numpy as np
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from ..viewport import VERTEX, PointViewport
from ..widgets import div, panel
from .imu_strip import ImuStrip
from .library import Library
from .player import HESAI, LIVOX, Player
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
        self.library = Library(pl.root or win.settings.recordings_root)  # a folder picked here survives a rebuild
        self.view = PointViewport(sources=['Fused', 'Hesai', 'Livox'], source=pl.source, settings=win.settings, decay=True)
        self.view.styleChanged.connect(pl.set_style)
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
        self.library.rootChanged.connect(lambda d: setattr(pl, 'root', d))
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
        # shown only while Replay is the visible tab; a focused search box keeps its own keys
        for key, fn in (('Space', lambda: pl.play(not pl.playing)), ('Left', lambda: pl.step(-1)),
                        ('Right', lambda: pl.step(+1)), ('Home', pl.first), ('End', pl.last_frame)):
            QShortcut(QKeySequence(key), self, fn)

        tr.set_playing(pl.playing)
        self.on_opened(pl.ix)  # None: the last open error, if any, else "no recording"
        if pl.ix and pl.last:
            self.on_frame(pl.last)  # stale colours for a moment; set_colors below re-decodes
        self.set_busy(pl.busy)
        pl.style = self.view.style
        pl.set_colors(self.view.colors)

    def set_busy(self, busy):
        self.library.set_busy(busy)
        if busy:
            self.view.set_readout('…', 'OPENING RECORDING', 'fg3')

    def on_opened(self, ix):
        """A new session (Index), a failed open (exception; `player.error` names it) or nothing (None)."""
        pl = self.player
        ok = ix is not None and not isinstance(ix, Exception)
        self.view.tag = None
        self.view.set_layers([], np.empty(0, VERTEX))
        self.imu.set_data(None, 0)
        self.timeline.set_index(ix if ok else None)
        self.library.select(str(ix.path) if ok else None)  # after a failure nothing is loaded, so nothing is marked
        self.transport.set_active(ok and ix.n > 0)
        if ok and ix.n:
            self.view.set_readout('…', 'LOADING FRAME', 'fg3')
        elif ok:
            self.view.set_readout('—', 'NO FRAMES IN THIS RECORDING', 'warn')
        elif pl.error:
            self.view.set_tag('COULD NOT OPEN', pl.error[0], 'warn')
            self.view.set_readout('—', pl.error[1].upper()[:80], 'warn')
        else:
            self.view.set_readout('—', 'NO RECORDING OPEN', 'fg3')

    def on_frame(self, f):
        liv = self.player.source != HESAI
        self.view.set_layers(f['layers'], f['packed'], f['t_ns'] / 1e9)
        if f.get('error'):
            self.view.set_tag('DECODE ERROR', f['error'][:40].upper(), 'warn')
        elif self.player.ix and self.player.ix.no_correction:
            self.view.set_tag('HESAI', 'NO CORRECTION FILE', 'warn')
        elif self.player.source == LIVOX and not f['layers']:  # before the clock tag, which would read as the cause
            recorded = not self.player.ix or 'livox_points' in self.player.ix.streams
            self.view.set_tag('LIVOX', 'NO DATA IN THIS FRAME' if recorded else 'NOT RECORDED', 'fg3')
        elif liv and self.player.ix and not self.player.ix.aligned:  # also says UNCALIBRATED: one tag slot
            self.view.set_tag('LIVOX · PAIRED BY RECEIVE TIME', 'CLOCKS NOT ALIGNED' +
                              (' · UNCALIBRATED' if f['uncalibrated'] else ''), 'warn')
        elif f['uncalibrated']:
            self.view.set_tag('FUSION', 'UNCALIBRATED', 'warn')
        else:
            self.view.tag = None
        self.view.set_readout(f"{f['h'] + 1}",
                              f"FRAME / {f['n']}   ·   {timecode(f['t_ns'])} {f['clock']}", 'fg3')
        self.timeline.set_playhead(f['t_host'])
        self.imu.set_data(f['imu'], f['imu_t'])
