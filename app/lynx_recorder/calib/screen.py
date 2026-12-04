"""Calibrate screen: current vs candidate Top views, self-calibration run, result, accept / reject / fine-tune, history.

The registration runs in a spawned process (`engine.Job`); a 100 ms timer polls it, so the GUI never blocks. Input is
either a segment of the session open on the Replay tab (pick it on the timeline) or ~3 s of frames from the live tap.
Run state lives on the window (`win.calib_state`), so a theme rebuild keeps a run, its result and the fine-tune.

CAMERA ↔ LIDAR mode (`CamLidarPage`, logic in `camlidar_flow`): a ZED's full-resolution rectified left image (its full-res
flag is set while the page shows), ChArUco detection and the 1 s lidar accumulation run in a worker; a still board is
captured automatically (or by hand), then solve, check, accept into calibration.json `cameras`. Its state lives on
`win.camlidar_state`.

SCENE (DEPTH) mode (`scene_page.ScenePage`, logic in `scene`): the same extrinsics from ZED depth against the lidar cloud.
"""
import time
from dataclasses import asdict
from datetime import datetime

import cv2
import numpy as np
from scipy.spatial import cKDTree
from PySide6.QtCore import QRectF, QSize, Qt, QThreadPool, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPixmap
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QGridLayout, QHBoxLayout, QLabel, QPushButton,
                               QSizePolicy, QSpinBox, QStackedWidget, QVBoxLayout, QWidget)

from .. import calibration
from ..icons import icon
from ..live.screen import tint
from ..replay.player import FUSED, submit
from ..replay.timeline import Timeline
from ..theme import T
from ..fonts import MONO
from ..viewport import VERTEX, PointViewport
from ..zed import shm
from ..widgets import H, L, V, div, panel, readout, scrolled, steps, toggles
from . import board, camlidar_flow as CF, engine
from .engine import N_HESAI, N_LIVOX, apply, fitness, from_T, plain_error, to_T

DEG = 180 / np.pi
LIVE, REPLAY = range(2)
SEG_NS = 3_000_000_000  # the Livox needs ~3 s; the Hesai part is the first second of it
LIVE_TIMEOUT_S = 30
SPINS = (('X', 'x', 1.0, 0.005), ('Y', 'y', 1.0, 0.005), ('Z', 'z', 1.0, 0.005),
         ('ROLL', 'roll', DEG, 0.1), ('PITCH', 'pitch', DEG, 0.1), ('YAW', 'yaw', DEG, 0.1))  # (label, key, display scale, step)


class State:
    def __init__(self):
        self.source, self.seg = REPLAY, None
        self.job = self.collect = None
        self.reading = False  # a segment is being read
        self.progress, self.msg = (0.0, ''), ('', None)  # (fraction, text); (text, colour token) when idle
        self.run = self.cand = self.cur = self.tree = None  # result dict, candidate extrinsic, extrinsic it was run against
        self.tuned, self.name = False, ''


def read_segment(ix, t0):
    """(Hesai xyz, Livox xyz): the raw frames from host time `t0` on (1 s of Hesai, 3 s of Livox). Runs in a worker."""
    if not ix.hesai or 'livox_points' not in ix.host:
        raise ValueError('this recording needs both a decodable Hesai stream and Livox points')
    out = []
    for lane, span, n in (('hesai', 1_000_000_000, N_HESAI), ('livox_points', SEG_NS, N_LIVOX)):
        h = ix.host[lane]
        a = int(np.searchsorted(h, t0))
        b = min(int(np.searchsorted(h, t0 + span)), a + n)
        if b - a < n // 2:
            raise ValueError(f'only {b - a} {lane} frames in this segment (need about {n})')
        out.append(np.concatenate([ix.session.read_frame(lane, i)['xyz'] for i in range(a, b)]))
    return out[0], out[1]


def _lidar(e):
    """A calibration entry without its camera extrinsics (they change without a new lidar entry)."""
    return {k: v for k, v in (e or {}).items() if k != 'cameras'} or None


def fmt(v, d=3):
    return f'{v:+.{d}f}'.replace('-', '−')


def metrics(run, fit, rmse, source, tuned):
    return {'fitness_10cm': fit, 'rmse': rmse, 'starts_agree': run['agree'], 'starts': run['starts'],
            'seconds': run['seconds'], 'from_init': 'fine-tune' if tuned else run['from_init'], 'source': source}


class BoardDialog(QDialog):
    """Edits the ChArUco board (size, dictionary, paper), previews it and saves a PDF at exact size. Save is enabled only for a spec that fits."""

    def __init__(self, parent, settings):
        super().__init__(parent)
        self.setObjectName('root')
        self.setWindowTitle('ChArUco board')
        self.setMinimumWidth(460)
        self.settings = settings
        sp = board.from_dict(settings.board)
        self.sx, self.sy = QSpinBox(), QSpinBox()
        for w, v in ((self.sx, sp.squares_x), (self.sy, sp.squares_y)):
            w.setRange(2, 30)
            w.setValue(v)
        self.square, self.marker, self.measured = QDoubleSpinBox(), QDoubleSpinBox(), QDoubleSpinBox()
        for w, v in ((self.square, sp.square_mm), (self.marker, sp.marker_mm), (self.measured, sp.measured_square_mm or 0)):
            w.setRange(0, 500)
            w.setDecimals(2)
            w.setSuffix(' mm')
            w.setValue(v)
        self.measured.setSpecialValueText('not measured')
        self.dict = QComboBox()
        self.dict.addItems(board.NAMES)
        self.dict.setCurrentText(sp.dictionary)
        self.paper = QComboBox()
        self.paper.addItems(board.PAPERS)
        self.paper.setCurrentText(settings.board_paper)
        self.default_b = QPushButton('Default for paper')
        self.default_b.setObjectName('outline')
        self.pdf_b = QPushButton('Save PDF…')
        self.pdf_b.setObjectName('outline')
        self.save = QPushButton('Save')
        self.save.setObjectName('primary')
        cancel = QPushButton('Cancel')
        cancel.setObjectName('outline')
        self.preview = QLabel()
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setFixedHeight(250)
        self.err = L('', 'meta', color=T['warn'], wrap=True)
        grid = QGridLayout()
        for i, (label, w) in enumerate((('Squares X', self.sx), ('Squares Y', self.sy), ('Square', self.square), ('Marker', self.marker),
                                        ('Measured square', self.measured), ('Dictionary', self.dict), ('Paper (landscape)', self.paper))):
            grid.addWidget(L(label, 'meta'), i, 0)
            grid.addWidget(w, i, 1)
        grid.addWidget(self.default_b, 6, 2)
        grid.setColumnStretch(1, 1)
        self.setLayout(V(L('ChArUco board', 'h'), grid, self.preview, self.err,
                         L('Print at 100 % (no fit-to-page), measure the 100 mm bar and the squares, and enter the measured square.', 'body', wrap=True),
                         H(self.pdf_b, None, cancel, self.save), spacing=12, margins=(24, 22, 24, 20)))
        for w in (self.sx, self.sy, self.square, self.marker, self.measured):
            w.valueChanged.connect(self.check)
        self.dict.currentIndexChanged.connect(self.check)
        self.paper.currentIndexChanged.connect(self.check)
        self.default_b.clicked.connect(self.use_default)
        self.pdf_b.clicked.connect(self.save_pdf)
        self.save.clicked.connect(self.accept)
        cancel.clicked.connect(self.reject)
        self.check()

    def spec(self):
        return board.BoardSpec(self.sx.value(), self.sy.value(), self.square.value(), self.marker.value(), self.dict.currentText(),
                               self.measured.value() or None)

    def use_default(self):
        d = board.default_spec(self.paper.currentText())
        for w, v in ((self.sx, d.squares_x), (self.sy, d.squares_y), (self.square, d.square_mm), (self.marker, d.marker_mm)):
            w.setValue(v)
        self.dict.setCurrentText(d.dictionary)

    def check(self):
        sp, err = self.spec(), board.validate(self.spec(), self.paper.currentText())
        self.err.setText(err or '')
        for b in (self.save, self.pdf_b):
            b.setEnabled(err is None)
        if err:
            return self.preview.setPixmap(QPixmap())
        k = min(380 / (sp.squares_x * sp.square_mm), 240 / (sp.squares_y * sp.square_mm))
        g = board.render_png(sp, k)
        self.preview.setPixmap(QPixmap.fromImage(QImage(g.data, g.shape[1], g.shape[0], g.strides[0], QImage.Format_Grayscale8).copy()))

    def save_pdf(self):
        paper = self.paper.currentText()
        path, _ = QFileDialog.getSaveFileName(self, 'Save board PDF', f'charuco_{paper}.pdf', 'PDF (*.pdf)')
        if path:
            board.render_pdf(self.spec(), paper, path)

    def accept(self):
        self.settings.board = asdict(self.spec())
        self.settings.board_paper = self.paper.currentText()
        super().accept()


class CalibScreen(QWidget):
    _read = Signal(object)

    def __init__(self, win):
        super().__init__()
        self.win, self.tap, self.pool = win, win.tap, QThreadPool(self)
        self.pool.setMaxThreadCount(1)
        st = self.st = win.calib_state = getattr(win, 'calib_state', None) or State()
        st.collect, st.reading = None, False  # a live collection or segment read does not survive a rebuild (it reports to this screen)
        self.player = getattr(win, 'replay_player', None)
        st.cur = st.cur if st.run else calibration.load_latest()

        views = QWidget()
        self.cur_view, self.cand_view = (PointViewport(preset='Top', legend=False, counts=False, controls=False, settings=win.settings, flat_only=True) for _ in range(2))
        vh = QHBoxLayout(views)
        vh.setContentsMargins(18, 18, 18, 8)
        vh.setSpacing(1)
        for v in (self.cur_view, self.cand_view):
            v.dist = 14.0  # the shared band is a room, not the 25 m rings
        vh.addWidget(self.cur_view)
        vh.addWidget(self.cand_view)
        self.timeline = Timeline()
        self.seg_label = L('', 'meta')
        self.note = L('Top-down view of the band both lidars see. Percent = Livox points within 10 cm of a Hesai surface.', 'note', wrap=True)
        left = V(views, self.note, self.timeline, self.seg_label, spacing=0, margins=(0, 0, 0, 14))
        left.setStretch(0, 1)
        left.setAlignment(self.note, Qt.AlignLeft)
        for w in (self.note, self.seg_label):
            w.setContentsMargins(18, 0, 0, 0)

        self.source = toggles(['LIVE', 'REPLAY SEGMENT'], st.source, self.set_source)
        self.run_btn = QPushButton('  Run calibration')
        self.run_btn.setIconSize(QSize(16, 16))
        self.status = L('', 'note', wrap=True)
        self.big, self.big_cap = L('—', 'numL', color=T['fg4']), L('LIVOX POINTS WITHIN 10 CM', 'meta')
        self.r_rmse, self.r_agree, self.r_time = (L('—', 'num') for _ in range(3))
        self.xyz, self.rpy, self.change = L('—', 'metaw'), L('—', 'metaw'), L('—', 'metaw')
        self.accept_b, self.reject_b = QPushButton('Accept'), QPushButton('Reject')
        self.accept_b.setObjectName('primary')
        self.tune_b = QPushButton('Fine-tune')
        self.tune_b.setCheckable(True)
        self.board_b = QPushButton('Board')
        for b in (self.run_btn, self.reject_b, self.tune_b, self.board_b):
            b.setObjectName('outline')
        self.spin_box = QWidget()
        grid = QGridLayout(self.spin_box)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(6)
        self.spins = {}
        for i, (lab, key, k, step) in enumerate(SPINS):
            sp = QDoubleSpinBox()
            sp.setDecimals(3 if k == 1.0 else 2)
            sp.setRange(*((-5, 5) if k == 1.0 else (-360, 360)))
            sp.setSingleStep(step)
            sp.setSuffix(' m' if k == 1.0 else '°')
            sp.valueChanged.connect(lambda v, key=key, k=k: self.spin_changed(key, v / k))
            self.spins[key] = sp
            grid.addWidget(L(lab, 'meta'), (i // 3) * 2, i % 3)
            grid.addWidget(sp, (i // 3) * 2 + 1, i % 3)
        self.spin_box.hide()
        self._setting = False
        self.hist = V(spacing=8)
        col = V(
            V(L('Self-calibration', 'h'),
              L('Hold the rig and scene still for about 5 seconds, then run. Nothing changes until you accept.', 'body', wrap=True),
              self.source, H(self.run_btn, None, self.board_b), self.status, spacing=10),
            div(),
            V(self.big, self.big_cap, spacing=2),
            H(V(self.r_rmse, L('CM RMSE', 'meta'), spacing=2), None, V(self.r_agree, L('STARTS AGREE', 'meta'), spacing=2), None,
              V(self.r_time, L('RUN TIME', 'meta'), spacing=2)),
            div(),
            V(L('Livox → Hesai', 'h'), H(L('XYZ', 'meta'), None, self.xyz), H(L('RPY', 'meta'), None, self.rpy),
              H(L('CHANGE', 'meta'), None, self.change), spacing=8),
            H(self.accept_b, self.reject_b, None, self.tune_b),
            self.spin_box,
            div(),
            V(L('History', 'h'), self.hist, spacing=8),
            None, spacing=18)
        lid = QWidget()
        h = QHBoxLayout(lid)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        h.addLayout(left, 1)
        h.addWidget(div(True))
        h.addWidget(panel(scrolled(col), 380, (20, 18, 6, 18)))
        from .scene_page import ScenePage  # it imports CamImage from here
        self.cam_page, self.scene_page = CamLidarPage(win), ScenePage(win)
        self.pages = QStackedWidget()
        for w in (lid, self.cam_page, self.scene_page):
            self.pages.addWidget(w)
        mode = getattr(win, 'calib_mode', 0)
        self.mode = toggles(['LIDAR ↔ LIDAR', 'CAMERA ↔ LIDAR', 'SCENE (DEPTH)'], mode, self.set_mode)
        bar = QWidget()
        bar.setObjectName('chrome')
        bar.setLayout(H(self.mode, None, margins=(18, 8, 18, 8)))
        self.setLayout(V(bar, div(), self.pages, spacing=0, margins=(0, 0, 0, 0)))
        self.pages.setCurrentIndex(mode)

        self._read.connect(self.on_read)
        self.run_btn.clicked.connect(self.run)
        self.board_b.clicked.connect(lambda: BoardDialog(self, self.win.settings).exec())
        self.accept_b.clicked.connect(self.accept)
        self.reject_b.clicked.connect(self.reject)
        self.tune_b.toggled.connect(self.spin_box.setVisible)
        self.timeline.seekRequested.connect(self.pick)
        self.tap.frame.connect(self.on_frame)
        if self.player:
            self.player.opened.connect(self.on_opened)
        self.timer = QTimer(self, interval=100, timeout=self.poll)
        self.timer.start()
        self.on_opened(self.player.ix if self.player else None)
        self.status.setText(st.msg[0])
        tint(self.status, st.msg[1])
        self.history()
        self.refresh()

    def set_mode(self, i):
        self.win.calib_mode = i
        self.pages.setCurrentIndex(i)

    # ---------------------------------------------------------------- source
    def on_opened(self, ix):
        ok = ix is not None and not isinstance(ix, Exception)
        self.ix = ix if ok else None
        self.timeline.set_index(self.ix)
        if self.ix and not (self.st.seg and self.ix.t0 <= self.st.seg < self.ix.t1):
            self.st.seg = self.ix.t0
        self.st.name = self.ix.path.name if self.ix else ''
        if self.ix:
            self.pick(self.st.seg)
        self.refresh()

    def set_source(self, i):
        self.st.source = i
        self.refresh()

    def pick(self, t_host):
        """The segment starts at `t_host` (host ns) and runs 3 s, clipped to the recording."""
        if self.ix:
            self.st.seg = int(min(max(t_host, self.ix.t0), max(self.ix.t0, self.ix.t1 - SEG_NS)))
            self.timeline.span = (self.st.seg, self.st.seg + SEG_NS)
            self.timeline.set_playhead(self.st.seg)
            self.refresh()

    # ---------------------------------------------------------------- run
    def busy(self):
        return self.st.job is not None or self.st.collect is not None or self.st.reading

    def say(self, text, token=None):
        self.st.msg = (text, token)
        self.status.setText(text)
        tint(self.status, token)

    def run(self):
        st = self.st
        if self.busy():  # the button reads Cancel
            self.cancel()
            return
        st.cur = calibration.load_latest()
        if st.source == LIVE:
            if self.tap.source != FUSED:
                return self.say('Set the Live tab view to FUSED first: calibration needs both lidars.', 'warn')
            st.collect = {'hes': [], 'liv': [], 't': time.monotonic()}
            st.progress = (0.0, '')
            self.say(f'Collecting live frames   0 / {N_HESAI}   0 / {N_LIVOX}')
        elif self.ix:
            self.say('Reading segment…')
            st.reading = True
            submit(self.pool, self._read, 'seg', read_segment, self.ix, st.seg)
        self.refresh()

    def cancel(self):
        if self.st.job:
            self.st.job.cancel()
        self.st.job = self.st.collect = None
        self.st.reading = False
        self.say('Cancelled')
        self.refresh()

    def on_read(self, msg):
        _, res = msg
        if not self.st.reading:  # cancelled while reading
            return
        self.st.reading = False
        if isinstance(res, Exception):
            self.say(str(res), 'warn')
        else:
            self.start(*res)
        self.refresh()

    def on_frame(self, f):
        """Live source: gather frames from the tap. Its Livox layer is already fused with the extrinsic it applies, so undo it."""
        c = self.st.collect
        if c is None or f['layers'] is None:
            return
        by = {name: xyz for name, xyz, _, _ in f['layers']}
        for key, cap in (('hes', N_HESAI), ('liv', N_LIVOX)):
            xyz = by.get(key)
            if xyz is not None and len(xyz) and len(c[key]) < cap and not (c[key] and c[key][-1] is xyz):  # `is`: the tap re-sends a frame still fresh
                c[key].append(xyz)
        if len(c['hes']) == N_HESAI and len(c['liv']) == N_LIVOX:
            self.st.collect = None
            ext = self.tap.extrinsic
            liv = np.concatenate(c['liv'])
            if ext is not None:
                liv = apply(np.linalg.inv(to_T(ext)), liv)
            self.start(np.concatenate(c['hes']), liv)
        else:
            self.say(f"Collecting live frames   {len(c['hes'])} / {N_HESAI}   {len(c['liv'])} / {N_LIVOX}")

    def start(self, hes, liv):
        self.st.job = engine.Job(hes, liv, self.st.cur)
        self.st.progress = (0.0, 'Starting')
        self.say('Starting')
        self.refresh()

    def poll(self):
        st = self.st
        if st.collect is not None and time.monotonic() - st.collect['t'] > LIVE_TIMEOUT_S:
            st.collect = None
            self.say('No frames from the live preview. Start it on the Live tab.', 'warn')
            self.refresh()
        if st.job is None:
            return
        for ev in st.job.poll():
            if ev[0] == 'progress':
                st.progress = (ev[1], ev[2])
                self.say(f'{ev[2]}   ·   {ev[1] * 100:.0f} %')
            elif ev[0] == 'done':
                st.job = None
                st.run, st.cand, st.tuned = ev[1], {k: ev[1][k] for k in engine.KEYS}, False
                st.tree = cKDTree(ev[1]['hesai'])
                self.say('Done. Nothing changes until you accept.', 'ok')
            else:
                st.job = None
                self.say(ev[1], 'warn')
            self.refresh()

    # ---------------------------------------------------------------- result
    def spin_changed(self, key, value):
        """A spin box moved (by hand, not by refresh): only that value changes, the others keep full precision."""
        if self.st.cand is None or self._setting:
            return
        self.st.cand[key] = value
        self.st.tuned = True
        self.refresh()

    def accept(self):
        st = self.st
        fit, rmse = fitness(st.run['livox'], st.tree, to_T(st.cand))
        src = 'live' if st.source == LIVE else f'replay {st.name}'
        try:
            saved = calibration.save_new(st.cand, metrics(st.run, fit, rmse, src, st.tuned),
                                         f"self-calibration, {src}" + (', fine-tuned' if st.tuned else ''))
        except OSError as e:  # the result stays on screen, so Accept can be retried
            return self.say(f'Could not save the calibration: {e}', 'warn')
        self.tap.extrinsic = saved  # the Live view and the Replay "latest" choice use it from the next frame
        if self.player and self.player.ix:
            self.player.set_calibration(self.player.cal_mode)
        st.run = st.cand = st.tree = None
        st.cur, st.tuned = saved, False
        self.say('Saved. The live view and Replay (latest) now use it.', 'ok')
        self.history()
        self.refresh()

    def reject(self):
        self.st.run = self.st.cand = self.st.tree = None
        self.say('Rejected. The calibration is unchanged.')
        self.refresh()

    # ---------------------------------------------------------------- display
    def draw(self, view, label, ext, run, fit, tone):
        if run is None:
            view.set_layers([], np.empty(0, VERTEX))
            view.set_tag(label, 'RUN A CALIBRATION TO SEE THE FIT' if label == 'CURRENT' else 'APPEARS AFTER A RUN', 'fg3')
            return
        liv = apply(to_T(ext), run['livox']) if ext else run['livox']
        view.set_layers([('hes', run['hesai'].astype(np.float32), None, None), ('liv', liv.astype(np.float32), None, None)])
        view.set_tag(label, f'{fit * 100:.1f} %' if ext else 'UNCALIBRATED', tone)

    def refresh(self):
        st, run = self.st, self.st.run
        busy = self.busy()
        self.run_btn.setText('  Cancel' if busy else '  Run calibration')
        self.run_btn.setIcon(icon('x' if busy else 'scan-line', T['acc_ink'] if not busy else None, 16))
        has_src = st.source == LIVE or self.ix is not None
        self.run_btn.setEnabled(busy or has_src)
        self.timeline.setVisible(st.source == REPLAY)
        replay = st.source == REPLAY
        self.seg_label.setVisible(replay)
        if replay:
            self.seg_label.setText(f"SEGMENT  ·  {st.name}  ·  START {(st.seg - self.ix.t0) / 1e9:.1f} S, 3 S LONG  ·  CLICK THE TIMELINE TO MOVE IT"
                                   if self.ix else 'OPEN A RECORDING ON THE REPLAY TAB, THEN PICK A SEGMENT HERE')
        ok = run is not None
        for b in (self.accept_b, self.reject_b, self.tune_b):
            b.setEnabled(ok)
        if not ok:
            self.tune_b.setChecked(False)
        self.draw(self.cur_view, 'CURRENT', st.cur, run, run and (run['current_fitness'] or 0), 'fg')
        if not ok:
            self.draw(self.cand_view, 'CANDIDATE', None, None, 0, 'fg')
            self.big.setText('—')
            tint(self.big, 'fg4')
            self.big_cap.setText('LIVOX POINTS WITHIN 10 CM')
            for lab in (self.r_rmse, self.r_agree, self.r_time, self.xyz, self.rpy, self.change):
                lab.setText('—')
        else:
            T4 = to_T(st.cand)
            fit, rmse = fitness(run['livox'], st.tree, T4)
            self.draw(self.cand_view, 'CANDIDATE', st.cand, run, fit, 'acc_ink')
            was = run['current_fitness']
            self.big.setText(f'{fit * 100:.1f} %')
            tint(self.big, 'acc_ink')
            self.big_cap.setText('LIVOX POINTS WITHIN 10 CM' + (f'  ·  WAS {was * 100:.1f} %' if was is not None else '  ·  NO CALIBRATION BEFORE'))
            self.r_rmse.setText(f'{rmse * 100:.1f}')
            self.r_agree.setText(f"{run['agree']} / {run['starts']}")
            self.r_time.setText(f"{run['seconds']:.0f} S")
            c = st.cand
            self.xyz.setText('   '.join(fmt(c[k]) for k in 'xyz') + ' m')
            self.rpy.setText('   '.join(fmt(np.degrees(c[k]), 2) + '°' for k in ('roll', 'pitch', 'yaw')))
            old = st.cur
            if old:
                dyaw = np.degrees(c['yaw'] - old['yaw'])
                dyaw = (dyaw + 180) % 360 - 180
                self.change.setText(f"YAW {fmt(dyaw, 1)}°   Z {fmt((c['z'] - old['z']) * 100, 0)} CM")
            else:
                self.change.setText('FIRST ESTIMATE')
            tint(self.change, 'acc_ink')
            self._setting = True
            for _, key, k, _ in SPINS:
                if not self.spins[key].hasFocus():
                    self.spins[key].setValue(c[key] * k)
            self._setting = False

    def history(self):
        """The newest six calibrations; rebuilt only when one is added (Accept)."""
        while self.hist.count():
            w = self.hist.takeAt(0).widget()
            w.hide()
            w.setParent(None)
            w.deleteLater()
        active = calibration.load_latest()
        marked = False
        for e in calibration.history()[:6]:
            m = e.get('metrics') or {}
            when = datetime.fromisoformat(e['utc'].replace('Z', '+00:00')).astimezone().strftime('%d %b %H:%M').upper()
            fit = m.get('fitness_10cm')
            on = not marked and _lidar(e) == _lidar(active)  # the entry whose content is calibration.json (camera entries aside), not just the newest
            marked = marked or on
            imported = m.get('source') in (None, 'imported')
            text = ('IMPORTED · hesai_livox' if imported else f'{fit * 100:.1f} %' if isinstance(fit, (int, float)) else (e.get('note') or '—').upper()[:24]) + ('   ACTIVE' if on else '')
            row = QWidget()
            row.setLayout(H(L(when, 'metaw'), None, L(text, 'meta', color=T['ok'] if on else T['fg3']), margins=(0, 0, 0, 0)))
            self.hist.addWidget(row)
        if not self.hist.count():
            self.hist.addWidget(L('NO CALIBRATION YET', 'meta'))


# ==================================================================== camera ↔ lidar
class CamState:
    def __init__(self):
        self.serial = self.flow = self.liv = self.hes = None  # newest Livox / Hesai frame (both in the Livox frame), for the overlay
        self.hesai, self.overlay, self.auto = False, True, True
        self.drop, self.next_try, self.msg = [], 0.0, ('', None)


def mark(img, d):
    """`img` (BGR) with the detected corners and the board outline drawn in."""
    out = img.copy()
    if d and d['corners'] is not None:
        col = (120, 220, 120) if d['ok'] else (40, 170, 255)
        for x, y in d['corners'].astype(int):
            cv2.circle(out, (int(x), int(y)), max(3, img.shape[1] // 400), col, -1, cv2.LINE_AA)
    return out


class CamImage(QWidget):
    """The camera image (with marks and the overlay already drawn in), scaled to fit, with a caption."""

    def __init__(self):
        super().__init__()
        self.img, self.text = None, 'NO IMAGE'
        self.setMinimumSize(320, 180)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_image(self, a, text):
        self.text = text
        if a is not None:
            h, w = a.shape[:2]
            self.img = QImage(np.ascontiguousarray(a).data, w, h, w * 3, QImage.Format_BGR888).copy()
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor(T['void']))
        W, H = self.width(), self.height()
        if self.img is not None:
            k = min(W / self.img.width(), H / self.img.height())
            w, h = self.img.width() * k, self.img.height() * k
            p.setRenderHint(QPainter.SmoothPixmapTransform)
            p.drawImage(QRectF((W - w) / 2, (H - h) / 2, w, h), self.img)
        p.setFont(QFont(MONO, 9))
        r = p.fontMetrics().boundingRect(self.text)
        p.fillRect(QRectF(8, H - 26, r.width() + 14, 18), QColor(0, 0, 0, 160))
        p.setPen(QColor('#ffffff'))
        p.drawText(QRectF(15, H - 26, r.width() + 4, 18), Qt.AlignLeft | Qt.AlignVCenter, self.text)
        p.end()


class CoverageView(QWidget):
    """Three small maps: board tilt (3x3: left/right x up/down), distance (1-2, 2-3, 3-5 m), image region (3x3)."""
    CELL = 22

    def __init__(self):
        super().__init__()
        self.cov = None
        self.setFixedHeight(3 * self.CELL + 26)

    def set_coverage(self, cov):
        self.cov = cov
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        c = self.CELL
        maps = (('TILT  L/R × U/D', np.zeros((3, 3), int) if self.cov is None else self.cov['tilt']),
                ('DISTANCE  1–2 · 2–3 · 3–5 M', np.zeros((1, 3), int) if self.cov is None else self.cov['dist'][None]),
                ('IMAGE', np.zeros((3, 3), int) if self.cov is None else self.cov['image']))
        x = 0
        p.setFont(QFont(MONO, 8))
        for title, m in maps:
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(x, 0, 220, 16), Qt.AlignLeft | Qt.AlignVCenter, title)
            for (i, j), n in np.ndenumerate(m):
                r = QRectF(x + j * (c + 2), 22 + i * (c + 2), c, c)
                p.fillRect(r, QColor(T['acc_fill'] if n else T['raised']))
                if n:
                    p.setPen(QColor(T['on_acc']))
                    p.drawText(r, Qt.AlignCenter, str(n))
            x += max(3 * (c + 2), p.fontMetrics().horizontalAdvance(title)) + 28
        p.end()


class CamLidarPage(QWidget):
    _done = Signal(object)

    def __init__(self, win):
        super().__init__()
        self.win, self.tap, self.settings = win, win.tap, win.settings
        st = self.st = win.camlidar_state = getattr(win, 'camlidar_state', None) or CamState()
        self.pool = QThreadPool(self)
        self.pool.setMaxThreadCount(1)
        self.busy, self.seq, self.img_t = False, None, 0.0
        self.image, self.cov = CamImage(), CoverageView()
        serials = [c['serial'] for c in self.settings.cameras]
        if st.serial not in serials:
            st.serial, st.flow = (serials[0] if serials else None), None
        self.cam = (toggles([f'ZED {s}' for s in serials], serials.index(st.serial), lambda i: self.set_camera(serials[i])) if serials
                    else L('NO CAMERA: ADD ONE ON DEVICES', 'meta', color=T['warn']))
        self.board_b, self.capture_b, self.clear_b, self.solve_b = (QPushButton(t) for t in ('Board', 'Capture', 'Clear poses', 'Solve'))
        self.accept_b, self.drop_b, self.reject_b = QPushButton('Accept'), QPushButton('Drop outliers'), QPushButton('Reject')
        for b in (self.board_b, self.capture_b, self.clear_b, self.drop_b, self.reject_b):
            b.setObjectName('outline')
        for b in (self.solve_b, self.accept_b):
            b.setObjectName('primary')
        self.auto_c, self.hes_c, self.ov_c = (QCheckBox(t) for t in ('Auto-capture a still board (1 s)', 'Add Hesai points (0.2 m origin offset)',
                                                                      'Lidar overlay on the image'))
        for c, v in ((self.auto_c, st.auto), (self.hes_c, st.hesai), (self.ov_c, st.overlay)):
            c.setChecked(v)
        self.auto_c.toggled.connect(lambda v: setattr(st, 'auto', v))
        self.hes_c.toggled.connect(self.set_hesai)
        self.ov_c.toggled.connect(lambda v: setattr(st, 'overlay', v))
        self.status = L('', 'note', wrap=True)
        self.r_corners, self.r_fit, self.r_dist, self.r_still = (L('—', 'num') for _ in range(4))
        self.poses_l = L('', 'metaw')
        self.poses_l.setTextFormat(Qt.PlainText)
        self.advice = L('', 'note', wrap=True)
        self.res_l = L('', 'metaw', wrap=True)
        self.res_l.setTextFormat(Qt.PlainText)
        left = V(self.image, self.cov, spacing=14, margins=(18, 18, 18, 14))
        left.setStretch(0, 1)
        col = V(
            V(L('Camera ↔ lidar', 'h'),
              steps('Trim the print to the pattern edge and mount it flat on a backing of that size: the lidar finds it by its size.',
                    'Hold the board still for a second at 1–3 m; auto-capture takes the pose.',
                    'Cover the whole image, tilted left/right and up/down. The maps under the image fill in.',
                    'Solve with 6 or more poses, check the overlay, then accept.'),
              H(self.cam, None, self.board_b), self.hes_c, self.status, spacing=10),
            div(),
            H(V(self.r_corners, L('CORNERS', 'meta'), spacing=2), None, V(self.r_fit, L('FIT PX', 'meta'), spacing=2), None,
              V(self.r_dist, L('METRES', 'meta'), spacing=2), None, V(self.r_still, L('STILL S', 'meta'), spacing=2)),
            H(self.capture_b, self.clear_b, None), self.auto_c,
            V(L('Poses', 'h'), self.poses_l, self.advice, spacing=6),
            div(),
            H(self.solve_b, None, self.ov_c), self.res_l, H(self.accept_b, self.drop_b, None, self.reject_b),
            None, spacing=16)
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        h.addLayout(left, 1)
        h.addWidget(div(True))
        h.addWidget(panel(scrolled(col), 380, (20, 18, 6, 18)))
        self.board_b.clicked.connect(self.edit_board)
        self.capture_b.clicked.connect(lambda: self.run('cap', self.capture))
        self.clear_b.clicked.connect(self.clear)
        self.solve_b.clicked.connect(lambda: self.solve(st.drop))
        self.drop_b.clicked.connect(lambda: self.solve(sorted(set(st.drop) | set(st.flow.result['outliers']))))
        self.accept_b.clicked.connect(self.accept)
        self.reject_b.clicked.connect(self.reject)
        self._done.connect(self.on_done)
        self.tap.frame.connect(self.on_frame)
        self.timer = QTimer(self, interval=100, timeout=self.poll)
        self.refresh()

    # ---------------------------------------------------------------- camera, flow
    def showEvent(self, e):
        if self.st.serial is not None:
            CF.full_res(self.st.serial, True)  # lynx-zed switches within ~0.5 s
        self.timer.start()
        super().showEvent(e)

    def hideEvent(self, e):
        self.timer.stop()
        if self.st.serial is not None:
            CF.full_res(self.st.serial, False)
        super().hideEvent(e)

    def set_camera(self, serial):
        if serial == self.st.serial:
            return
        if self.st.serial is not None:
            CF.full_res(self.st.serial, False)
        self.st.serial, self.st.flow = serial, None
        if self.isVisible():
            CF.full_res(serial, True)
        self.refresh()

    def spec(self):
        return board.from_dict(self.settings.board)

    def T_lh(self):
        """Hesai -> Livox (the inverse of the stored Livox -> Hesai extrinsic), when Hesai points are wanted."""
        ext = self.tap.extrinsic
        return np.linalg.inv(to_T(ext)) if self.st.hesai and ext is not None else None

    def ensure_flow(self, intr, size):
        f = self.st.flow
        K = CF.K_of(intr)
        if f is None or f.size != size or not np.allclose(f.K, K) or f.spec != self.spec():
            self.st.flow = f = CF.Flow(self.spec(), K, size, CF.saved_T(self.st.serial), self.T_lh())
            self.st.drop = []
        return f

    def set_hesai(self, v):
        self.st.hesai = v
        if self.st.flow:
            self.st.flow.T_lh = self.T_lh()

    def edit_board(self):
        if BoardDialog(self, self.settings).exec() == QDialog.Accepted:
            self.st.flow = None  # a new board starts a new set of poses
            self.refresh()

    def clear(self):
        if self.st.flow:
            f = self.st.flow
            self.st.flow = CF.Flow(f.spec, f.K, f.size, CF.saved_T(self.st.serial), f.T_lh)
        self.st.drop = []
        self.say('Poses cleared.')
        self.refresh()

    # ---------------------------------------------------------------- inputs
    def on_frame(self, f):
        """Tap frames: Livox points back in the Livox frame (the tap fused them into the Hesai frame), Hesai into it too.
        A frame is new when the tap says one completed (`starts`): it re-sends, re-transformed, a frame still fresh."""
        if f['layers'] is None:
            return
        by = {name: xyz for name, xyz, _, _ in f['layers']}
        starts = f.get('starts') or {}
        ext = self.tap.extrinsic
        Ti = np.linalg.inv(to_T(ext)) if ext is not None else None
        pts = h = None
        if by.get('liv') is not None and starts.get('liv') and len(by['liv']):
            pts = apply(Ti, by['liv']) if Ti is not None else np.asarray(by['liv'], float)
            self.st.liv = pts
        if self.st.hesai and Ti is not None and by.get('hes') is not None and starts.get('hes') and len(by['hes']):
            h = self.st.hes = apply(Ti, by['hes'])
        elif not self.st.hesai:
            self.st.hes = None
        if self.st.flow and (pts is not None or h is not None):
            self.st.flow.lidar(time.monotonic(), np.empty((0, 3)) if pts is None else pts, h)

    def poll(self):
        st = self.st
        if self.busy or st.serial is None:
            return
        CF.full_res(st.serial, True)  # (re)asserted: cheap, and survives a lynx-zed restart clearing /dev/shm
        r = shm.latest(st.serial)
        if r is None:  # also now and then while an 8 MB frame is being written: only a lasting gap is reported
            if time.monotonic() - self.img_t > 2:
                self.image.set_image(None, f'ZED {st.serial}: NO IMAGE  ·  START THE PREVIEW ON THE LIVE TAB WITH THIS CAMERA')
            return
        self.img_t = time.monotonic()
        img, _, seq = r
        if seq == self.seq:
            return
        self.seq = seq
        intr = CF.zed_intrinsics(st.serial)
        size = (img.shape[1], img.shape[0])
        if not intr:
            return self.image.set_image(img, 'NO INTRINSICS FROM LYNX-ZED YET')
        if size != (intr['width'], intr['height']):
            return self.image.set_image(img, f"{size[0]}×{size[1]}  ·  WAITING FOR FULL RESOLUTION {intr['width']}×{intr['height']}")
        self.ensure_flow(intr, size)
        self.run('det', self.detect, img, time.monotonic())

    def run(self, tag, fn, *args):
        if self.busy or not self.st.flow:
            return
        self.busy = True
        self.refresh()
        submit(self.pool, self._done, tag, fn, *args)

    # ---------------------------------------------------------------- worker side (one job at a time)
    def detect(self, img, t):
        st, f = self.st, self.st.flow
        d = f.image(t, img)
        cap = None
        w = f.ready() if st.auto else None
        if w and t >= st.next_try:
            cap = f.capture(w)
            if cap[0] is None:
                st.next_try = t + 1.0  # a failed segmentation is retried once a second, not on every frame
        out = mark(img, d)
        pts = [p for p in (st.liv, st.hes) if p is not None]
        if st.overlay and f.T is not None and pts:  # this solve, else the saved calibration or the provisional one
            out = CF.overlay(out, np.concatenate(pts), f.T, f.K, radius=3)
        return out, d, cap

    def capture(self):
        return None, None, self.st.flow.capture()

    # ---------------------------------------------------------------- results
    def on_done(self, msg):
        tag, r = msg
        self.busy = False
        if isinstance(r, Exception):
            self.say(plain_error(r) if tag != 'solve' else str(r), 'warn')
            return self.refresh()
        if tag == 'solve':
            self.say('Solved. Check the result, then accept.', 'ok')
            return self.refresh()
        img, d, cap = r
        if d is not None:
            self.show_detection(img, d)
        if cap:
            p, why = cap
            if p is None:
                self.say(f'Not captured: {why}', 'warn')
            else:
                self.say(f"Captured pose {len(self.st.flow.poses)}: {p['n_points']} lidar points on the board.", 'ok')
        self.refresh()

    def show_detection(self, img, d):
        f = self.st.flow
        span = f.still.span()
        still = span[1] - span[0] if span and d['ok'] else 0.0
        self.r_corners.setText(f"{d['n']}/{d['n_total']}")
        self.r_fit.setText('—' if d['rms_px'] is None else f"{d['rms_px']:.2f}")
        self.r_dist.setText(f"{np.linalg.norm(CF.board_center(d['R'], d['t'], f.spec)):.2f}" if d['R'] is not None else '—')
        self.r_still.setText(f'{min(still, 9.9):.1f}' if d['ok'] else '—')
        for lab in (self.r_corners, self.r_fit, self.r_dist, self.r_still):
            tint(lab, 'ok' if d['ok'] else 'fg4')
        later = '  ·  LIDAR OVERLAY AFTER 3 TILTED POSES' if self.st.overlay and f.T is None else ''
        self.image.set_image(img, 'BOARD  ·  ' + ('OK' if d['ok'] else d['reason'].upper()) + later)

    def solve(self, drop):
        self.st.drop = list(drop)
        self.say('Solving…')
        self.run('solve', self.st.flow.solve, self.st.drop)

    def accept(self):
        st = self.st
        cam = self.settings.camera(st.serial) or {}
        try:
            CF.save(st.serial, st.flow.entry(st.serial, cam.get('resolution')))
        except OSError as e:
            return self.say(f'Could not save: {e}', 'warn')
        self.say(f'Saved to calibration.json (cameras → {st.serial}).', 'ok')
        st.flow.result = None
        self.refresh()

    def reject(self):
        self.st.flow.result = None
        self.st.drop = []
        self.say('Rejected. Nothing was saved.')
        self.refresh()

    def say(self, text, token=None):
        self.st.msg = (text, token)
        self.status.setText(text)
        tint(self.status, token)

    def refresh(self):
        st, f = self.st, self.st.flow
        self.status.setText(st.msg[0])
        tint(self.status, st.msg[1])
        poses = f.poses if f else []
        lines = []
        for i, p in enumerate(poses):
            tx, ty = CF.tilts(p['R'])
            ring = '' if p['rings'] is None else f"  {p['rings']:>2} RINGS"
            gone = '  DROPPED' if i in st.drop else ''
            lines.append(f"{i + 1:>2}  {p['n_points']:>5} PTS{ring}  {np.linalg.norm(CF.board_center(p['R'], p['t'], f.spec)):.1f} M"
                         f"  {round(tx) + 0:+d}°/{round(ty) + 0:+d}°{gone}")
        self.poses_l.setText('\n'.join(lines[-12:]) if lines else 'NO POSES YET')
        cov = f.coverage() if f else None
        self.cov.set_coverage(cov)
        self.advice.setText(cov['advice'] if cov else 'Waiting for the camera…')
        tint(self.advice, 'ok' if cov and cov['can_solve'] else None)
        res = f.result if f else None
        self.capture_b.setEnabled(bool(f) and not self.busy)
        self.clear_b.setEnabled(bool(poses))
        self.solve_b.setEnabled(bool(cov and cov['can_solve']) and not self.busy)
        self.accept_b.setEnabled(res is not None)
        self.reject_b.setEnabled(res is not None)
        self.drop_b.setEnabled(bool(res and res['outliers']))
        if res is None:
            self.res_l.setText('Solve needs 6 poses tilted both ways; 15–30 spread over the maps is better.')
            return
        from scipy.spatial.transform import Rotation
        ypr = Rotation.from_matrix(res['R']).as_euler('zyx', degrees=True)
        out = ', '.join(str(i + 1) for i in res['outliers']) or 'none'
        self.res_l.setText(
            f"LIVOX → CAMERA  ({len(res['used'])} POSES)\n"
            f"XYZ   {'   '.join(fmt(v) for v in res['t'])} m\n"
            f"YPR   {'   '.join(fmt(v, 2) + '°' for v in ypr)}\n"
            f"PLANE RMS     {np.median(res['rms_mm']):.1f} mm, worst {max(res['rms_mm']):.1f}\n"
            f"ON BOARD      {100 * min(res['inside']):.0f} % at worst pose\n"
            f"OFF BOARD     {np.median(res['reproj_px']):.1f} px in image, worst {max(res['reproj_px']):.1f}\n"
            f"OUTLIERS      {out}")
