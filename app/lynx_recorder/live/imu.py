"""The Live tab's IMU viewer, after ZED Sensor Viewer: pick an IMU on the left (Livox, SBG, each ZED), see its orientation
large and its accelerometer, gyroscope, magnetometer, barometer and temperature over the last 10 / 30 / 60 s. COMPARE
shows every IMU's orientation side by side with their |gyro| traces overlaid, and estimates each one's time offset to
the reference IMU (the Livox, else the SBG) by gyro cross-correlation (`timesync.gyro_offset`).

Samples: the Livox IMU and the SBG (IMU_SHORT 200 Hz, EKF_QUAT 50 Hz) from the tap (`LiveFuser` hands each frame's new
samples over), the ZEDs from lynx-zed's shared-memory IMU ring (`shm.read_ring`, polled while this viewer is shown; it
holds ~80 s, so nothing is missed while hidden). Plots run on each IMU's own clock, newest sample at the right edge.
"""
import math
import time

import numpy as np
from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QFrame, QListWidget, QListWidgetItem, QPushButton, QSizePolicy, QStackedWidget,
                               QWidget)

from ..fonts import MONO
from ..orient import AXIS_COLORS, OrientationMarker, RelYaw, euler, quat_to_R
from ..theme import SWATCHES, T
from ..timesync import gyro_offset, min_delay_fit
from ..widgets import H, L, V, polyline, toggles
from ..zed import shm
from .quality import QualityPanel, livox_marker, sbg_euler, zed_quat

G = 9.80665
KEEP_S = 65  # history per IMU (the longest window plus slack)
WINDOWS = (10, 30, 60)
OFFSET_S = 30  # the time-offset estimate uses the last 30 s
MAX_LAG_S = 0.2  # and searches this far either way
LIVE_S = 2.0  # an IMU with no sample for longer is greyed
FRAME_MS = 33
GAP_S = 0.25  # samples further apart are drawn as separate runs
# (column, title, unit, scale, channel names); a source shows the plots whose column it has
PLOTS = (('acc', 'ACCELEROMETER', 'm/s²', 1.0, 'XYZ', 1.0), ('gyro', 'GYROSCOPE', '°/s', 180 / math.pi, 'XYZ', 2.0),
         ('mag', 'MAGNETOMETER', 'µT', 1.0, 'XYZ', 4.0), ('baro', 'BAROMETER', 'hPa', 1.0, ('P',), 0.5),
         ('temp', 'TEMPERATURE', '°C', 1.0, ('T',), 2.0))  # (..., smallest y range drawn: sensor noise never fills a plot)


def altitude_m(hpa):
    """Barometric altitude (international standard atmosphere, 1013.25 hPa at sea level)."""
    return 44330.0 * (1 - (hpa / 1013.25) ** 0.1903)


class History:
    """Per IMU: column arrays ('t' ns on its own clock, optional 'host' ns, 'gyro' rad/s, 'acc' m/s^2, ...), newest KEEP_S."""

    def __init__(self):
        self.s, self.seen = {}, {}

    def add(self, key, **cols):
        if not len(cols['t']):
            return
        old = self.s.get(key)
        if old is not None and int(cols['t'][0]) < int(old['t'][-1]) - 1_000_000_000:  # the clock went back: a new run
            old = None
        new = {k: np.asarray(v) for k, v in cols.items()}
        if old is not None and set(old) == set(new):
            new = {k: np.concatenate([old[k], v]) for k, v in new.items()}
        keep = new['t'].astype(np.int64) >= int(new['t'][-1]) - KEEP_S * 1_000_000_000
        self.s[key] = {k: v[keep] for k, v in new.items()}
        self.seen[key] = time.monotonic()

    def get(self, key, last_s=None):
        d = self.s.get(key)
        if d is None or last_s is None:
            return d
        keep = d['t'].astype(np.int64) >= int(d['t'][-1]) - int(last_s * 1e9)
        return {k: v[keep] for k, v in d.items()}

    def live(self, key):
        return time.monotonic() - self.seen.get(key, -1e9) < LIVE_S

    def add_tap(self, samples):
        """The tap's IMU dicts of one frame (`LiveFuser` 'samples')."""
        for o in samples:
            k = o['stream']
            if k == 'livox_imu':
                self.add('livox', t=o['t_ns'], host=o['host_ns'], gyro=o['gyro'], acc=np.asarray(o['acc']) * G)
            elif k == 'sbg_imu':
                self.add('sbg', t=o['t_ns'], host=o['host_ns'], gyro=o['gyro'], acc=o['acc'], temp=o['temp_c'][:, None])
            elif k == 'sbg_quat':
                self.add('sbg_q', t=o['t_ns'], q=o['q'], std=o['std'])

    def add_ring(self, key, r):
        """ZED ring records (shm.IMU_REC): its clock is already the host's."""
        self.add(key, t=r['t_ns'], gyro=r['gyro'], acc=r['acc'], quat=r['quat'], mag=r['mag'], baro=r['baro_hpa'][:, None],
                 temp=r['temp_c'][:, None])


def host_times(d):
    """The samples' times on the host clock: a device clock is mapped by its minimum-delay fit to the arrival times."""
    t = d['t'].astype(np.int64)
    return t if 'host' not in d else min_delay_fit(t, d['host'].astype(np.int64)).to_host(t)


def estimate_offsets(series, ref):
    """{key: (lag_ms, corr) or a message} for every IMU in `series` ({key: (t_host_ns, gyro rad/s (N,3))}) against `ref`.
    lag: add it to that IMU's (host-mapped) times to line its gyro up with the reference's."""
    out = {}
    ta, ga = series[ref]
    for k, (tb, gb) in series.items():
        if k == ref:
            continue
        try:
            lag, corr = gyro_offset(ta, ga, tb, gb, MAX_LAG_S)
        except ValueError as e:
            out[k] = 'Move the rig: rotate it by hand for a few seconds' if 'barely moved' in str(e) else str(e)
            continue
        if abs(lag) >= MAX_LAG_S - 1e-3:  # the peak sits on the search edge: the true offset is probably larger
            out[k] = f'offset beyond ±{MAX_LAG_S * 1000:.0f} ms (clocks not mapped?)'
        else:
            out[k] = (lag * 1000, corr) if corr >= 0.5 else f'weak match (corr {corr:.2f}): move the rig more'
    return out


class Plot(QWidget):
    """Traces of (t seconds before the newest sample, values (N, k)) over a window, auto-scaled, current values on top."""

    def __init__(self, title, unit, names, colors=AXIS_COLORS, h=80, span=1.0):
        super().__init__()
        self.title, self.unit, self.names, self.colors, self.span = title, unit, names, colors, span  # span: smallest y range shown
        self.t = self.y = None
        self.window, self.extra = 30, ''
        self.setMinimumHeight(h)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_data(self, t, y, window, extra=''):
        self.t, self.y, self.window, self.extra = t, y, window, extra
        self.update()

    def paintEvent(self, e):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, Hh = self.width(), self.height()
        p.fillRect(self.rect(), QColor(T['void']))
        p.setFont(QFont(MONO, 8))
        p.setPen(QColor(T['fg2']))
        p.drawText(QRectF(10, 4, 220, 14), Qt.AlignLeft | Qt.AlignVCenter, f'{self.title}  {self.unit}')
        top, left, right, bottom = 22, 58, 10, 16
        pw, ph = W - left - right, Hh - top - bottom
        p.setPen(QPen(QColor(T['line']), 1))
        p.drawRect(QRectF(left, top, pw, ph))
        for s in range(5, self.window, 5 if self.window <= 10 else 10):  # a grid line every 5 / 10 s back from now
            x = left + pw - s / self.window * pw
            p.drawLine(int(x), top, int(x), top + ph)
        ok = self.t is not None and len(self.t) > 1
        if not ok:
            p.setPen(QColor(T['fg4']))
            p.drawText(QRectF(left, top, pw, ph), Qt.AlignCenter, 'NO DATA')
            p.end()
            return
        t, y = self.t, self.y
        keep = t >= -self.window
        t, y = t[keep], y[keep]
        good = np.isfinite(y)
        if not good.any():
            p.end()
            return
        lo, hi = float(np.min(y[good])), float(np.max(y[good]))
        mid, half = (lo + hi) / 2, max((hi - lo) * 0.55, self.span / 2)  # sensor noise never fills the plot
        lo, hi = mid - half, mid + half
        p.setPen(QColor(T['fg3']))
        for v, yy in ((hi, top), (lo, top + ph - 12)):
            p.drawText(QRectF(0, yy, left - 6, 12), Qt.AlignRight | Qt.AlignVCenter, f'{v:.1f}' if abs(v) >= 100 else f'{v:.3g}')
        p.drawText(QRectF(left, top + ph + 2, pw, 12), Qt.AlignRight, 'NOW')
        p.drawText(QRectF(left, top + ph + 2, pw, 12), Qt.AlignLeft, f'-{self.window} S')
        if lo < 0 < hi:
            p.setPen(QPen(QColor(T['edge']), 1, Qt.DashLine))
            z = top + ph - (0 - lo) / (hi - lo) * ph
            p.drawLine(left, int(z), left + pw, int(z))
        step = max(1, len(t) // max(1, pw * 2))  # ponytail: stride decimation, min/max per pixel if spikes get lost
        ts = t[::step]
        xs = left + pw + ts / self.window * pw
        p.setClipRect(QRectF(left, top, pw, ph))
        for j in range(y.shape[1]):
            p.setPen(QPen(QColor(self.colors[j % len(self.colors)]), 1.1))
            yj = y[::step, j]
            m = np.isfinite(yj)
            idx = np.flatnonzero(m)
            for run in np.split(idx, np.flatnonzero(np.diff(ts[idx]) > GAP_S) + 1):  # never bridge a dropout
                if len(run) > 1:
                    polyline(p, xs[run], top + ph - (yj[run] - lo) / (hi - lo) * ph)
        p.setClipping(False)
        x = 240
        for j, n in enumerate(self.names):  # current values, in each trace's colour
            v = y[-1, j]
            p.setPen(QColor(self.colors[j % len(self.colors)]))
            text = f'{n} {v:+.3f}' if math.isfinite(v) else f'{n} —'
            p.drawText(QRectF(x, 4, 140, 14), Qt.AlignLeft | Qt.AlignVCenter, text)
            x += p.fontMetrics().horizontalAdvance(text) + 18
        if self.extra:
            p.setPen(QColor(T['fg3']))
            p.drawText(QRectF(x, 4, W - x - 10, 14), Qt.AlignLeft | Qt.AlignVCenter, self.extra)
        p.end()


def on_grid(grid, t, y):
    """`y` at times `t` interpolated onto `grid`, NaN outside the data and inside its gaps (> GAP_S)."""
    out = np.interp(grid, t, y, left=np.nan, right=np.nan)
    j = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    out[t[j] - t[j - 1] > GAP_S] = np.nan
    return out


def rate_hz(d):
    t = d['t'].astype(np.int64)
    t = t[t >= t[-1] - 2_000_000_000]
    return (len(t) - 1) / ((t[-1] - t[0]) / 1e9) if len(t) > 1 and t[-1] > t[0] else 0.0


def marker_label(key, label):
    """'LIVOX', 'SBG', 'ZED <serial>' (quality.py's tooltips read the camera after 'ZED ')."""
    return f'ZED {key[4:]}' if key.startswith('zed:') else label.split()[0]


class MarkerFeed:
    """Points one OrientationMarker at an IMU's newest orientation, with the Record screen's yaw rules (quality.py)."""

    def __init__(self, mk):
        self.mk, self.rel = mk, RelYaw()

    def update(self, key, hist, raw):
        mk = self.mk
        if key == 'livox':
            d = hist.get('livox', 1.0)
            livox_marker(mk, None if d is None or not hist.live('livox') else
                         {'t_ns': d['t'], 'gyro': d['gyro'], 'acc': d['acc'] / G}, self.rel)
        elif key == 'sbg':
            q, s = hist.get('sbg_q'), raw.get('sbg') or {}
            e = s.get('ekf')
            if q is not None and hist.live('sbg_q'):
                e = {**(e or {}), **sbg_euler(q['q'][-1], q['std'][-1])}
            QualityPanel._sbg_marker(mk, e if s.get('connected') or hist.live('sbg_q') else None, s)
        else:
            d = hist.get(key)
            st = (raw.get('zed') or {}).get(key[4:]) or {}
            q = d['quat'][-1] if d is not None and hist.live(key) else None
            QualityPanel._zed_marker(mk, None if q is None else zed_quat(q), st.get('mag') or {})


class ImuWorkspace(QWidget):
    def __init__(self, settings):
        super().__init__()
        self.settings, self.hist, self.raw = settings, History(), {}
        self.ring_since, self.sources, self.key = {}, [], 'livox'
        self.window = 30
        self.mode = toggles(['SENSOR', 'COMPARE'], 0, self.set_mode)
        self.win_btns = toggles([f'{w} S' for w in WINDOWS], WINDOWS.index(self.window), self.set_window)
        self.pages = QStackedWidget()
        self.pages.addWidget(self._sensor_page())
        self.pages.addWidget(self._compare_page())
        self.setLayout(V(H(self.mode, None, L('WINDOW', 'meta'), self.win_btns, spacing=12), self.pages, spacing=10,
                         margins=(18, 12, 18, 18)))
        self.timer = QTimer(self, interval=FRAME_MS, timeout=self.tick)
        self.frames = 0  # repaints, for the rate readout in tests and measurements

    # ---------------------------------------------------------------- layout
    def _sensor_page(self):
        self.list = QListWidget()
        self.list.setFixedWidth(210)
        self.list.currentRowChanged.connect(self.pick)
        self.big = OrientationMarker('', box=150)
        self.big.setFixedWidth(self.big.BOX + 130)
        self.feed = MarkerFeed(self.big)
        self.name, self.rate = L('', 'h'), L('', 'meta')
        self.rpy = [L('—', 'num') for _ in range(3)]
        self.yaw_note = L('', 'note', wrap=True)
        read = V(self.name, self.rate, spacing=4)
        read.addSpacing(10)
        self.yaw_cap = L('YAW', 'meta')
        for lab, cap in zip(self.rpy, (L('ROLL', 'meta'), L('PITCH', 'meta'), self.yaw_cap)):
            read.addLayout(V(lab, cap, spacing=0))
        read.addWidget(self.yaw_note)
        read.addStretch(1)
        side = QWidget()
        side.setFixedWidth(300)
        side.setLayout(V(self.big, read, spacing=12, margins=(0, 0, 0, 0)))
        self.plots = {c: Plot(t, u, n, span=sp) for c, t, u, _, n, sp in PLOTS}
        plots = V(*self.plots.values(), spacing=6, margins=(0, 0, 0, 0))
        w = QWidget()
        w.setLayout(H(self.list, side, plots, spacing=18, margins=(0, 0, 0, 0)))
        return w

    def _compare_page(self):
        self.cmp_row = H(spacing=10, margins=(0, 0, 0, 0))
        self.cmp_feeds = {}
        self.omega = Plot('|GYRO|', '°/s', [], [c for _, c in SWATCHES[T['mode']][2:]], h=180)  # readable in either mode
        self.est = QPushButton('Estimate time offsets')
        self.est.setObjectName('outline')
        self.est.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self.est.clicked.connect(self.estimate)
        self.est_out = L('', 'note', wrap=True)
        self.est_out.setTextInteractionFlags(Qt.TextSelectableByMouse)
        note = L(f'Correlates each IMU\'s |gyro| over the last {OFFSET_S} s with the reference (the Livox, else the SBG), after '
                 'mapping device clocks to the host clock. Rotate the rig by hand in all directions first.', 'note', wrap=True)
        markers = QFrame()
        markers.setLayout(self.cmp_row)
        w = QWidget()
        v = V(markers, self.omega, H(self.est, note, spacing=14), self.est_out, spacing=12, margins=(0, 0, 0, 0))
        v.setStretch(1, 1)
        w.setLayout(v)
        return w

    def sync(self, cams):
        """The IMU list: Livox, SBG, then each enabled camera (rebuilt when that set changes)."""
        sources = [('livox', 'LIVOX MID-360'), ('sbg', 'SBG ELLIPSE-D')] + [(f"zed:{c['serial']}", f"ZED 2i {c['serial']}") for c in cams]
        if sources == self.sources:
            return
        self.sources = sources
        self.list.blockSignals(True)
        self.list.clear()
        for _, label in sources:
            self.list.addItem(QListWidgetItem(label))
        keys = [k for k, _ in sources]
        self.list.setCurrentRow(keys.index(self.key) if self.key in keys else 0)
        self.list.blockSignals(False)
        self.pick(self.list.currentRow())
        while self.cmp_row.count():
            it = self.cmp_row.takeAt(0)
            if it.widget():
                it.widget().deleteLater()
        self.cmp_feeds = {}
        for k, label in sources:
            mk = OrientationMarker(marker_label(k, label), box=110)
            mk.setFixedWidth(mk.BOX + 130)  # room for 'ZED 2i <serial>' beside the box
            self.cmp_feeds[k] = MarkerFeed(mk)
            self.cmp_row.addWidget(mk)
        self.cmp_row.addStretch(1)
        self.omega.names = [label.split()[0] if not k.startswith('zed') else k[4:] for k, label in sources]

    # ---------------------------------------------------------------- input
    def set_mode(self, i):
        self.pages.setCurrentIndex(i)
        self.tick()

    def set_window(self, i):
        self.window = WINDOWS[i]
        self.tick()

    def pick(self, row):
        if 0 <= row < len(self.sources):
            self.key = self.sources[row][0]
            self.name.setText(self.sources[row][1])
            self.big.label = marker_label(self.key, self.sources[row][1])
            self.feed.rel.reset()
            self.tick()

    def on_status(self, raw):
        self.raw = raw

    def on_frame(self, f):
        self.hist.add_tap(f.get('samples') or ())

    def showEvent(self, e):
        self.timer.start()
        super().showEvent(e)

    def hideEvent(self, e):
        self.timer.stop()
        super().hideEvent(e)

    # ---------------------------------------------------------------- drawing
    def _poll_rings(self):
        for k, _ in self.sources:
            if k.startswith('zed:'):
                r = shm.read_ring(shm.imu_path(k[4:]), self.ring_since.get(k, 0))
                if r is not None:
                    recs, self.ring_since[k] = r
                    self.hist.add_ring(k, recs)

    def tick(self):
        self._poll_rings()
        for i, (k, _) in enumerate(self.sources):
            live = self.hist.live(k) or (k == 'sbg' and self.hist.live('sbg_q'))
            self.list.item(i).setForeground(QColor(T['fg'] if live else T['fg4']))
            self.list.item(i).setToolTip('' if live else 'Not running: start the preview with this sensor selected')
        if self.pages.currentIndex() == 0:
            self._sensor()
        else:
            self._compare()
        self.frames += 1

    def _sensor(self):
        k = self.key
        d = self.hist.get(k, self.window) if self.hist.live(k) else None
        self.feed.update(k, self.hist, self.raw)
        if d is not None and len(d['t']) > 1:
            self.rate.setText(f'{rate_hz(d):.0f} HZ  ·  {len(d["t"]):,} SAMPLES IN VIEW')
        else:
            self.rate.setText('NOT RUNNING' if not self.hist.live(k) else 'WAITING FOR DATA')
        q = self.big.q
        if q is not None:
            roll, pitch, _ = euler(quat_to_R(q))
            self.rpy[0].setText(f'{math.degrees(roll):+.1f}°')
            self.rpy[1].setText(f'{math.degrees(pitch):+.1f}°')
            words = (self.big.yaw_line or '').split()
            ang = next((w for w in words if '°' in w), '—')
            self.rpy[2].setText(ang)  # e.g. 'REL +3.1° mag NO CAL': the angle big, its source in the caption
            self.yaw_cap.setText('YAW  ' + ' '.join(w for w in words if w != ang))
            self.yaw_note.setText(self.big.toolTip())
        else:
            for lab in self.rpy:
                lab.setText('—')
            self.yaw_cap.setText('YAW')
            self.yaw_note.setText('')
        t = None if d is None else (d['t'].astype(np.int64) - int(d['t'][-1])) / 1e9
        for c, _, _, scale, _, _ in PLOTS:
            plot = self.plots[c]
            has = d is not None and c in d
            plot.setVisible(has or (c in ('acc', 'gyro')))
            if has:
                y = np.asarray(d[c], float) * scale
                extra = f'ALT {altitude_m(y[-1, 0]):.1f} M' if c == 'baro' and np.isfinite(y[-1, 0]) else ''
                plot.set_data(t, y, self.window, extra)
            else:
                plot.set_data(None, None, self.window)

    def _compare(self):
        ts, ys = [], []
        for k, _ in self.sources:
            self.cmp_feeds[k].update(k, self.hist, self.raw)
        for k, _ in self.sources:  # one |gyro| trace per IMU, aligned at each one's newest sample
            d = self.hist.get(k, self.window) if self.hist.live(k) else None
            if d is None or len(d['t']) < 2:
                ts.append(None)
                continue
            ts.append((d['t'].astype(np.int64) - int(d['t'][-1])) / 1e9)
            ys.append(np.degrees(np.linalg.norm(np.asarray(d['gyro'], float), axis=1)))
        # Plot draws one array: resample every trace onto a common 200 Hz grid over the window
        grid = np.arange(-self.window, 0, 1 / 200)
        cols, it = [], iter(ys)
        for t in ts:
            cols.append(np.full(len(grid), np.nan) if t is None else on_grid(grid, t, next(it)))
        self.omega.set_data(grid if cols else None, np.column_stack(cols) if cols else None, self.window)

    # ---------------------------------------------------------------- time offsets
    def estimate(self):
        series = {}
        for k, _ in self.sources:
            d = self.hist.get(k, OFFSET_S)
            if d is not None and self.hist.live(k) and len(d['t']) > 100:
                series[k] = d
        ref = next((k for k in ('livox', 'sbg') if k in series), next(iter(series), None))
        if ref is None or len(series) < 2:
            self.est_out.setText('Needs two running IMUs (the Livox or the SBG as reference).')
            return
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            res = estimate_offsets({k: (host_times(d), d['gyro']) for k, d in series.items()}, ref)
        except ValueError as e:  # a clock fit that failed
            res = {k: str(e) for k in series if k != ref}
        finally:
            QApplication.restoreOverrideCursor()
        names = dict(self.sources)
        lines = [f'REFERENCE  {names[ref]}']
        for k, r in res.items():
            lines.append(f'{names[k]}:  ' + (f'LAG {r[0]:+.1f} MS  ·  CORR {r[1]:.2f}' if isinstance(r, tuple) else r.upper()))
        self.est_out.setText('<br>'.join(lines))
