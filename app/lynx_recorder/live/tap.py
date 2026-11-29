"""Live tap: a Unix datagram socket rigd copies every packet to, assembled into fused point frames for the viewport.

The socket is drained and decoded by `rigpy.TapReader`, a Rust thread that never takes the GIL, so a busy GUI cannot make
rigd's tap drop packets. It keeps only the newest 3 frames per stream between polls (older ones are skipped, which is
not packet loss), and a 20 ms GUI timer hands each poll to one worker job: it feeds the newest Hesai and Livox frames to
`LiveFuser`, which fuses and packs them and emits a frame when a new one arrived (else at 10 Hz) with the IMU samples.
"""
import logging
import socket
import time
from collections import deque
from pathlib import Path

import numpy as np
import rigpy
from PySide6.QtCore import QObject, QThreadPool, QTimer, Signal

from ..replay.player import FUSED, HESAI, LIVOX, submit
from ..settings import runtime_dir
from ..pointstyle import PointStyle
from ..viewport import VERTEX, pack

IMU_WINDOW_NS = 10_000_000_000  # the live IMU strip shows the last 10 s
STALE_S = 0.5  # a sensor's newest frame older than this is no longer drawn
RATE_S = 2.0  # window of the Hz readouts
EMIT_S = 0.1  # without a new frame, the viewport still hears this often (Hz readouts, IMU strip, stale layers)


def rate(times, now):
    """Events per second over the last RATE_S, from a deque of monotonic arrival times (trimmed in place)."""
    while times and now - times[0] > RATE_S:
        times.popleft()
    return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0


class LiveFuser:
    """Everything that runs in the worker: polls the reader, newest frames, IMU window, rates. One call at a time."""

    def __init__(self, reader):
        self.reader, self.corr_key, self.pid, self.sig = reader, None, None, None
        self.hes = self.liv = None  # (frame dict, arrival)
        self.seq = [0, 0]  # frames seen: tells a new frame from an old one (ids can be reused)
        self.imu = deque()  # (t_ns (N,), gyro (N,3), acc (N,3))
        self.samples = []  # every IMU dict (livox_imu, sbg_imu, sbg_quat) since the last emitted frame: the IMU viewers
        self.times = {k: deque() for k in ('hes', 'liv', 'imu')}
        self.emitted = 0.0

    def _correction(self, path):
        """Load the Hesai correction (rigd's status path, else the session's copy) once per file version."""
        try:
            key = (str(path), Path(path).stat().st_mtime_ns) if path else None
        except OSError:
            key = None
        if key == self.corr_key:
            return
        try:
            self.reader.set_correction(Path(path).read_text() if key else None)
            self.corr_key = key
        except (OSError, ValueError):
            self.reader.set_correction(None)
            self.corr_key = None

    def process(self, corr_path, pid, extrinsic, source, colors, style=None):
        """Take what the reader has; returns the frame dict for the viewport and strip, or None when nothing new is worth showing."""
        now = time.monotonic()
        if pid != self.pid:  # another rigd run: framing restarts
            self.pid, self.corr_key, self.hes, self.liv = pid, None, None, None
            self.reader.set_correction(None)
        self._correction(corr_path)
        batch = self.reader.poll()
        new = False
        starts = {'hes': [], 'liv': []}  # sensor-time start of each frame completed in this poll (the Sync screen's frame skew)
        for o in batch:
            if o['stream'] == 'hesai':
                self.hes = (o, now)
                self.seq[0] += 1
                starts['hes'].append(int(o['start_ns']))
                self.times['hes'].append(now)
                new = True
            elif o['stream'] == 'livox_points':
                self.liv = (o, now)
                self.seq[1] += 1
                starts['liv'].append(int(o['start_ns']))
                self.times['liv'].append(now)
                new = True
            elif o['stream'] == 'livox_imu':
                t = np.atleast_1d(o['t_ns'])
                self.imu.append((t, np.atleast_2d(o['gyro']), np.atleast_2d(o['acc'])))
                self.times['imu'].extend([now] * len(t))
                self.samples.append(o)
            elif o['stream'] in ('sbg_imu', 'sbg_quat'):
                self.samples.append(o)
        if not new and now - self.emitted < EMIT_S:
            return None
        self.emitted = now
        hes = self.hes[0] if self.hes and now - self.hes[1] < STALE_S and source != LIVOX else None
        liv = self.liv[0] if self.liv and now - self.liv[1] < STALE_S and source != HESAI else None
        sig = (self.seq[0] if hes else 0, self.seq[1] if liv else 0, source, tuple(sorted(colors.items())), style)
        f = {'layers': None, 'hz': {k: rate(v, now) for k, v in self.times.items()}, 'no_correction': self.corr_key is None,
             'uncalibrated': False, 'imu': None, 'imu_t': 0, 'starts': starts, 'samples': self.samples}
        self.samples = []
        if sig != self.sig:
            self.sig, layers = sig, []
            if hes:
                layers.append(('hes', hes['xyz'], hes['intensity'], None))
            if liv:
                xyz = liv['xyz']
                if extrinsic is not None and len(xyz):
                    xyz = rigpy.fuse_transform(np.ascontiguousarray(xyz, np.float32), extrinsic)
                f['uncalibrated'] = extrinsic is None
                layers.append(('liv', xyz, liv['intensity'], None))
            f.update(layers=layers, packed=pack(layers, colors, style))
        newest = hes or (self.hes and self.hes[0]) or (self.liv and self.liv[0])
        f['t_ns'] = int(newest['start_ns']) if newest else 0
        if self.imu:
            t1 = int(self.imu[-1][0][-1])
            while self.imu and int(self.imu[0][0][-1]) < t1 - IMU_WINDOW_NS:
                self.imu.popleft()
            f['imu'] = {'t_ns': np.concatenate([c[0] for c in self.imu]), 'gyro': np.concatenate([c[1] for c in self.imu]),
                        'acc': np.concatenate([c[2] for c in self.imu])}
            f['imu_t'] = t1
        return f


class Tap(QObject):
    frame = Signal(object)  # dict from LiveFuser.process; 'layers' is None when the points did not change
    _done = Signal(object)

    def __init__(self, interval=20, parent=None):
        super().__init__(parent)
        self.path = runtime_dir() / 'tap.sock'
        self.fuser, self.pool = None, QThreadPool(self)
        self.pool.setMaxThreadCount(1)
        self.extrinsic, self.source, self.colors, self.style = None, FUSED, {}, PointStyle()
        self.corr_path, self.pid, self.busy, self.error = None, None, False, None
        self.reader = None
        self.timer = QTimer(self, interval=interval, timeout=self.tick)
        self._done.connect(self._on_done)

    def start(self):
        """Bind the socket (replacing a stale one) and start draining. `error` says why not, if it fails."""
        try:
            self._unlink_stale()
            self.reader = rigpy.TapReader(str(self.path), None)
        except OSError as e:
            self.error = f'live view unavailable: {e}'
            return
        self.fuser = LiveFuser(self.reader)
        self.timer.start()

    def _unlink_stale(self):
        if self.path.exists():
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            try:
                probe.connect(str(self.path))
                raise OSError('tap socket is in use by another Lynx Recorder')
            except (ConnectionRefusedError, FileNotFoundError):  # nobody bound: left over from a crashed UI
                self.path.unlink(missing_ok=True)
            finally:
                probe.close()

    def stop(self):
        self.timer.stop()
        if self.reader:
            self.reader.close()  # joins the thread, removes the socket file
        self.reader = None

    def on_status(self, view):
        """From RigdClient.changed: where the Hesai correction is, and which rigd run this is."""
        raw = view['raw']
        c = raw.get('hesai_correction')
        if not c and raw.get('session_dir'):
            c = str(Path(raw['session_dir']) / 'hesai_correction.dat')
        self.corr_path, self.pid = c, view['pid']

    def tick(self):
        if self.busy or not self.reader:
            return
        self.busy = True
        submit(self.pool, self._done, None, self.fuser.process, self.corr_path, self.pid, self.extrinsic, self.source,
               dict(self.colors), self.style)

    def _on_done(self, msg):
        self.busy = False
        f = msg[1]
        if isinstance(f, Exception):
            logging.warning('live tap: %s: %s', type(f).__name__, f)
        elif f is not None:
            self.frame.emit(f)
