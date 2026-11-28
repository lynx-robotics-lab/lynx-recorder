"""Replay model: session index (built in a worker), fused frames, stepping, paced playback, decode with prefetch.

Hesai frames are the master clock. Fused frame i = Hesai frame i + the Livox frames whose start lies in
[start_i - JITTER_NS, start_i + 100 ms - JITTER_NS). Without a usable Hesai stream (absent, or no correction),
Livox frames are the master and each fused frame is one Livox frame.
When the two sensor clocks disagree (an unsynced Livox counts from boot) the pairing uses host receive time instead.
"""
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np
import rigpy
from PySide6.QtCore import QObject, QThreadPool, QTimer, Signal

from .. import calibration
from ..pointstyle import PointStyle
from ..viewport import VERTEX, pack

SPEEDS = (0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0)
FUSED, HESAI, LIVOX = range(3)  # step modes and view sources (same order as their toggles)
AS_RECORDED, LATEST = range(2)
LANES = ('hesai', 'livox_points', 'livox_imu')
FRAME_NS = 100_000_000
# Both lidars start a frame within ~1 ms of the same 100 ms boundary, in either order. The literal
# [start, start + 100 ms) gave 0 or 2 Livox frames for 17 % of soak30's fused frames; shifting the window back
# by 10 ms gives exactly 1 for all of them (and for live1).
JITTER_NS = 10_000_000
GAP_NS = 350_000_000  # frame spacing that means a dropout: rigd's 250 ms threshold plus one 100 ms frame
IMU_HALF_NS = 5_000_000_000  # IMU strip shows the playhead ±5 s
CACHE = 4  # decoded frames kept (current, prefetched, and a couple of steps back)


def submit(pool, signal, tag, fn, *args):
    """Run `fn(*args)` on `pool`; emit `(tag, result or exception)` on `signal`, which queues it to the GUI thread."""
    def job():
        try:
            r = fn(*args)
        except Exception as e:  # handed to the GUI thread, which reports it
            r = e
        except BaseException as e:  # a pyo3 PanicException: still report back, as an ordinary error
            r = RuntimeError(f'{type(e).__name__}: {e}')
        try:
            signal.emit((tag, r))
        except RuntimeError:  # receiver deleted (window rebuilt) while we worked
            pass
    pool.start(job)


def merge(spans):
    out = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return [tuple(s) for s in out]


def dropouts(events, host, t_end):
    """{lane: [(a_ns, b_ns)]} in host time, from `dropout_*` events plus frame spacing over GAP_NS in the index.

    The index part also shows gaps in sessions without events (pcap imports, crashed recordings).
    """
    out, start = {k: [] for k in LANES}, {}
    for e in events:
        kind = e.get('event')
        if kind not in ('dropout_start', 'dropout_end') or not isinstance(e.get('host_rx_ns'), int):
            continue
        sensor = e.get('sensor')
        for lane in (('livox_points', 'livox_imu') if sensor == 'livox' else (sensor,)):
            if lane not in out:
                continue
            if kind == 'dropout_start':
                start.setdefault(lane, e['host_rx_ns'])
            elif lane in start:
                out[lane].append((start.pop(lane), e['host_rx_ns']))
    for lane, a in start.items():
        out[lane].append((a, t_end))
    for lane, t in host.items():
        if lane in out and len(t) > 1:
            out[lane] += [(int(t[i]) + FRAME_NS, int(t[i + 1])) for i in np.flatnonzero(np.diff(t) > GAP_NS)]
    return {k: merge(v) for k, v in out.items()}


PTP_TOL_NS = 1_000_000  # rigd's HESAI_PTP_TOLERANCE_NS


def status_ok(e):
    """A Hesai `ptp_status` sample is good: `Tracking`/`Locked` (case-insensitive prefix) within 1 ms, the rule of the
    lock-fixed rigd (a null offset leaves it to the state)."""
    off = e.get('offset_ns')
    return (str(e.get('state') or '').lower().startswith(('tracking', 'locked'))
            and (not isinstance(off, (int, float)) or abs(off) <= PTP_TOL_NS))


def ptp_band(events, t_end):
    """([(a_ns, b_ns, ok)], from_status): the Hesai lock state, each state holding to the next.

    From the 1 Hz `ptp_status` samples (UI truth: soak30's `sync_change` and record codes come from the pre-fix lock
    rule), else from Hesai `sync_change` (ok = ptp_locked) for sessions without them."""
    def stamped(kind):
        return [e for e in events if e.get('event') == kind and e.get('sensor', 'hesai') == 'hesai'
                and isinstance(e.get('host_rx_ns'), int)]
    ps = stamped('ptp_status')
    st = ([(e['host_rx_ns'], status_ok(e)) for e in ps] if ps else
          [(e['host_rx_ns'], e.get('state') == 'ptp_locked') for e in stamped('sync_change')])
    st.sort()
    return [(a, b, ok) for (a, ok), (b, _) in zip(st, st[1:] + [(t_end, None)]) if b > a], bool(ps)


class Index:
    """An opened session plus everything the player and timeline need. Built in a worker."""

    def __init__(self, path):
        self.path = Path(path)
        s = self.session = rigpy.Session(str(path))
        self.meta, self.streams = s.meta, s.streams
        self.hesai = 'hesai' in self.streams and s.hesai_correction_ok and s.frame_count('hesai') > 0
        self.no_correction = 'hesai' in self.streams and not s.hesai_correction_ok  # Hesai recorded but not decodable
        self.imu = 'livox_imu' in self.streams
        empty = np.empty(0, np.int64)
        self.tl = s.frame_times('livox_points').astype(np.int64) if 'livox_points' in self.streams else empty
        master = 'hesai' if self.hesai else 'livox_points'
        self.tm = s.frame_times(master).astype(np.int64) if master in self.streams else empty
        self.host = {k: s.frame_host_times(k).astype(np.int64) for k in self.streams if k in LANES}
        self.master_host = self.host.get(master, empty)
        self.ti = s.frame_times('livox_imu').astype(np.int64) if self.imu else empty
        # pairing clock: sensor time when both clocks agree on every frame, else host time (`pm` master, `pl` Livox)
        self.aligned = not self.hesai or all(agree(self.tm, self.master_host, t, self.host[k])
                                             for k, t in (('livox_points', self.tl), ('livox_imu', self.ti)) if len(t))
        self.pm, self.pl = (self.tm, self.tl) if self.aligned else (self.master_host, self.host.get('livox_points', empty))
        if self.hesai:  # ponytail: searchsorted assumes rising time (true for soak30/live1); a clock jump mispairs
            self.lo = np.searchsorted(self.pl, self.pm - JITTER_NS)
            self.hi = np.searchsorted(self.pl, self.pm + FRAME_NS - JITTER_NS)
        else:
            self.lo = np.arange(len(self.tm))
            self.hi = self.lo + 1
        ts = [t for t in self.host.values() if len(t)]
        self.t0 = min(int(t[0]) for t in ts) if ts else 0
        self.t1 = max(int(t[-1]) + FRAME_NS for t in ts) if ts else 1
        ev = s.events()
        self.dropouts = dropouts(ev, self.host, self.t1)
        self.ptp, self.ptp_status = ptp_band(ev, self.t1)
        self.calibration = calibration.valid(s.calibration)

    @property
    def n(self):
        return len(self.tm)

    def imu_time(self, h):
        """Livox sensor time at fused frame `h`, for `read_imu`."""
        t, t_host = frame_times(self, h)
        if self.aligned or not len(self.ti):
            return t
        return int(np.interp(t_host, self.host['livox_imu'], self.ti))  # through the IMU index: host -> Livox clock

    def key(self, h):
        """Fused frame `h` (clamped) as (master index, first Livox index, end Livox index)."""
        h = min(max(int(h), 0), self.n - 1)
        return h, int(self.lo[h]), int(self.hi[h])


def agree(ta, ha, tb, hb):
    """Do sensor clocks a and b agree within one frame everywhere? Compares each b frame's sensor-minus-host offset
    with a's at the same host time. Host receive latency differs per sensor (about 40 ms between them on live1),
    so finer disagreement is not measurable this way."""
    return bool(np.abs((tb - hb) - np.interp(hb, ha, ta - ha)).max() < FRAME_NS)


def ptp_ok(spans, t_host):
    """False if a not-ok span of the Hesai lock band covers `t_host` (with no events, the record codes stand)."""
    return all(ok for a, b, ok in spans if a <= t_host < b)


def band_ok(spans, t_host):
    """True only if an ok span covers `t_host`: before the first `ptp_status` sample nothing is claimed."""
    return any(ok for a, b, ok in spans if a <= t_host < b)


def decode(ix, key, extrinsic, source, colors, style=None):
    """Read and fuse one frame, pack it for the viewport and read the IMU around it. Runs in a worker."""
    h, l0, l1 = key
    s, layers, sync = ix.session, [], None
    t, t_host = frame_times(ix, h)
    if ix.hesai and source != LIVOX:
        f = s.read_frame('hesai', h)
        layers.append(('hes', f['xyz'], f['intensity'], None))
        sync = f['sync']
    if source != HESAI and l1 > l0:
        fs = [s.read_frame('livox_points', j) for j in range(l0, l1)]
        xyz = np.concatenate([f['xyz'] for f in fs])
        if extrinsic is not None:
            xyz = rigpy.fuse_transform(np.ascontiguousarray(xyz, np.float32), extrinsic)
        layers.append(('liv', xyz, np.concatenate([f['intensity'] for f in fs]), None))
        if not ix.hesai:
            sync = np.concatenate([f['sync'] for f in fs])
    if ix.hesai and ix.ptp_status:  # the clock word is about the master's time, whatever the view shows
        ptp = band_ok(ix.ptp, t_host)  # the band alone: pre-fix sessions' codes are not UI truth
    else:
        if sync is None:
            sync = s.read_frame('hesai' if ix.hesai else 'livox_points', h)['sync']
        ptp = bool(len(sync)) and bool((sync == 2).all()) and (not ix.hesai or ptp_ok(ix.ptp, t_host))
    ti = ix.imu_time(h)
    return {'key': key, 'h': h, 'n': ix.n, 't_ns': t, 't_host': t_host, 'clock': clock(ix, ptp),
            'ptp': ptp, 'layers': layers, 'packed': pack(layers, colors, style),
            'imu': s.read_imu(max(0, ti - IMU_HALF_NS), ti + IMU_HALF_NS) if ix.imu else None, 'imu_t': ti,
            'uncalibrated': extrinsic is None and source != HESAI and l1 > l0}


def frame_times(ix, h):
    """(sensor ns, host ns) of master frame `h`."""
    return int(ix.tm[h]), int(ix.master_host[h]) if len(ix.master_host) else int(ix.tm[h])


def clock(ix, ptp):
    """The HUD's word for the master clock. Hesai time is UTC, PTP-disciplined or free-running; unsynced Livox time
    may count from boot, so it claims nothing."""
    return 'UTC · PTP' if ptp else 'UTC · UNSYNCED' if ix.hesai else 'SENSOR CLOCK'


def error_frame(key, ix, err):
    t, t_host = frame_times(ix, key[0])
    return {'key': key, 'h': key[0], 'n': ix.n, 't_ns': t, 't_host': t_host, 'clock': clock(ix, False), 'ptp': False,
            'layers': [], 'packed': np.empty(0, VERTEX), 'imu': None, 'imu_t': t, 'uncalibrated': False,
            'error': str(err)}


class Player(QObject):
    """Owned by the main window, so an open session survives the theme rebuild of the Replay screen."""
    opened = Signal(object)  # Index, or the exception that stopped the open
    busyChanged = Signal(bool)
    frameShown = Signal(object)  # frame dict from decode()
    playingChanged = Signal(bool)
    _indexed = Signal(object)
    _decoded = Signal(object)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.pool = QThreadPool(self)
        self.pool.setMaxThreadCount(2)  # the wanted frame plus one prefetch
        self.ix, self.busy, self.extrinsic = None, False, None
        self.speed_i, self.step_mode, self.source, self.cal_mode = SPEEDS.index(1.0), FUSED, FUSED, AS_RECORDED
        self.colors, self.style = {}, PointStyle()
        self.wanted = self.shown = None
        self.last = None  # last frame shown, for a rebuilt screen
        self.error = None  # (folder name, message) of the last failed open, until the next successful one
        self.root = None  # the Replay list's folder when the operator picked one, else the settings' root
        self.cache, self.inflight, self.gen, self.open_gen = OrderedDict(), set(), 0, 0
        self.playing, self.anchor = False, (0.0, 0)
        self.timer = QTimer(self, interval=10, timeout=self._tick)
        self._indexed.connect(self._on_indexed)
        self._decoded.connect(self._on_decoded)

    # ---------------------------------------------------------------- open
    def open(self, path):
        self.play(False)
        self.open_gen += 1
        self.busy = True
        self.busyChanged.emit(True)
        submit(self.pool, self._indexed, (self.open_gen, path), Index, path)

    def _on_indexed(self, msg):
        (g, path), ix = msg
        if g != self.open_gen:
            return
        self.busy = False
        self.busyChanged.emit(False)
        failed = isinstance(ix, Exception)
        # nothing of the previous session survives, so step/play can't wander through it under an error
        self.ix, self.wanted, self.last = (None if failed else ix), None, None
        self.error = (Path(path).name, str(ix)) if failed else None
        if not failed:
            self._load_calibration()
        self.invalidate()  # new generation: decodes still in flight for the old session are dropped
        self.opened.emit(ix)
        if self.ix and self.ix.n:
            self.go(self.ix.key(0))

    # ---------------------------------------------------------------- settings that change decoded frames
    def _load_calibration(self):
        self.extrinsic = self.ix.calibration if self.cal_mode == AS_RECORDED else calibration.load_latest()

    def set_calibration(self, mode):
        self.cal_mode = mode
        if self.ix:
            self._load_calibration()
            self.invalidate()

    def set_source(self, i):
        self.source = i
        self.invalidate()

    def set_style(self, style):
        self.style = style
        self.invalidate()

    def set_colors(self, colors):
        self.colors = dict(colors)
        self.invalidate()

    def invalidate(self, key=None):
        """Drop decoded frames (calibration, source or colours changed) and show `key` (default: the current one)."""
        self.gen += 1
        self.cache.clear()
        self.inflight.clear()  # stale results are recognised by their generation and dropped
        self.shown = None
        key = key or self.wanted
        if self.ix and key:
            self.go(key)

    # ---------------------------------------------------------------- frames
    def go(self, key):
        self.wanted = key
        ck = (self.gen, key)
        if ck in self.cache:
            self._show(key)
        elif ck not in self.inflight and len(self.inflight) < 2:
            self._decode(key)
        # else: picked up when a decode finishes; stepping faster than decode skips frames

    def _decode(self, key):
        ck = (self.gen, key)
        self.inflight.add(ck)
        submit(self.pool, self._decoded, ck, decode, self.ix, key, self.extrinsic, self.source, self.colors, self.style)

    def _on_decoded(self, msg):
        ck, res = msg
        self.inflight.discard(ck)
        if ck[0] == self.gen:
            self.cache[ck] = error_frame(ck[1], self.ix, res) if isinstance(res, Exception) else res
            while len(self.cache) > CACHE:
                self.cache.popitem(last=False)
        if self.wanted and self.shown != self.wanted:
            self.go(self.wanted)

    def _show(self, key):
        ck = (self.gen, key)
        self.cache.move_to_end(ck)
        self.shown, self.last = key, self.cache[ck]
        self.frameShown.emit(self.last)
        nk = self.next_key(key, +1, FUSED if self.playing else self.step_mode)  # prefetch what comes next
        if nk and (self.gen, nk) not in self.cache and (self.gen, nk) not in self.inflight and len(self.inflight) < 2:
            self._decode(nk)

    # ---------------------------------------------------------------- navigation (user actions re-anchor playback)
    def _user_go(self, key):
        if self.ix and self.ix.n:
            self.go(key)
            self._anchor()

    def next_key(self, key, d, mode):
        """The key one step `d` (+1/-1) from `key` by `mode`, or None at the end of the Livox frames."""
        ix, (h, l0, l1) = self.ix, key
        if mode == LIVOX and ix.hesai:
            l = (l1 if l1 > l0 else l0) if d > 0 else l0 - 1
            if not 0 <= l < len(ix.tl):
                return None
            # snap Hesai to the fused frame whose window holds this Livox frame
            return max(0, int(np.searchsorted(ix.pm - JITTER_NS, ix.pl[l], 'right')) - 1), l, l + 1
        return ix.key(h + d)  # FUSED and HESAI coincide: Hesai is the master clock

    def step(self, d, mode=None):
        """Step `d` (+1/-1) by `mode` (FUSED/HESAI/LIVOX, default the current step mode)."""
        if self.ix and self.ix.n and self.wanted:
            k = self.next_key(self.wanted, d, self.step_mode if mode is None else mode)
            if k:
                self._user_go(k)

    def first(self):
        if self.ix and self.ix.n:
            self._user_go(self.ix.key(0))

    def last_frame(self):
        if self.ix and self.ix.n:
            self._user_go(self.ix.key(self.ix.n - 1))

    def seek_host(self, t_ns):
        """Jump to the fused frame at host time `t_ns` (timeline clicks)."""
        if self.ix and self.ix.n:
            self._user_go(self.ix.key(np.searchsorted(self.ix.master_host, t_ns, 'right') - 1))

    # ---------------------------------------------------------------- playback, paced by host receive time
    # (only moves forward, keeps gaps; a master clock that steps when it locks would stall or skip sensor-time pacing)
    def set_speed(self, i):
        self.speed_i = i
        self._anchor()

    def _anchor(self):
        if self.ix and self.wanted:
            self.anchor = (time.monotonic(), int(self.ix.master_host[self.wanted[0]]))

    def play(self, on=True):
        on = bool(on and self.ix and self.ix.n)
        if on and self.wanted and self.wanted[0] >= self.ix.n - 1:
            self.go(self.ix.key(0))  # play from the end restarts
        if on:
            self._anchor()
            self.timer.start()
        else:
            self.timer.stop()
        if on != self.playing:
            self.playing = on
            self.playingChanged.emit(on)

    def _tick(self):
        if self.wanted is None or self.shown != self.wanted:  # never faster than decode: wait, then jump to where host time is now
            return
        if self.wanted[0] >= self.ix.n - 1:
            self.play(False)
            return
        wall, t = self.anchor
        target = t + (time.monotonic() - wall) * SPEEDS[self.speed_i] * 1e9
        h = int(np.searchsorted(self.ix.master_host, target, 'right')) - 1
        if h > self.wanted[0]:
            self.go(self.ix.key(h))  # skips frames when decode can't keep up with the speed
