"""SCENE (DEPTH) mode of the Calibrate screen: camera–lidar extrinsics from a still scene (logic in `scene`).

Capture a view: the last 3 s of lidar (Livox + Hesai, Livox frame) and SNAPS full-resolution depth snapshots from lynx-zed
(`shm.want_snapshot`; depth must be on for the camera, from the Live tab, whose heartbeat owns the depth settings: this
page never writes them). Solve runs `scene.solve` in engine.Job's spawned process. The live image shows the lidar
projected with the result, else the saved calibration. State lives on `win.scene_state`.
"""
import json
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PySide6.QtCore import QThreadPool, QTimer, Signal
from PySide6.QtWidgets import QCheckBox, QPushButton, QWidget, QHBoxLayout

from ..live.screen import tint
from ..theme import T as THEME
from ..replay.player import submit
from ..widgets import H, L, V, div, panel, scrolled, steps, toggles
from ..zed import shm
from . import board, camlidar_flow as CF, engine, scene
from .engine import apply, plain_error, to_T

SNAPS = 3  # depth snapshots per view, median-combined
SNAP_TIMEOUT_S = 8.0
LIDAR_S = 3.0  # lidar accumulated per view (the Livox pattern fills in over ~3 s)
MIN_LIDAR = 5000
KEEP_VIEWS = 10  # captured views kept on disk (~/.cache/lynx-recorder/scene) for a later look


def save_view(serial, v):
    """The view as a compressed npz in ~/.cache/lynx-recorder/scene (the newest KEEP_VIEWS kept): depth, K, lidar
    (float32, Livox frame), image, the board pose if seen. Best effort: a full disk only loses the copy."""
    d = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache') / 'lynx-recorder' / 'scene'
    try:
        d.mkdir(parents=True, exist_ok=True)
        b = v['board']
        utc = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        np.savez_compressed(d / f'{serial}-{utc}.npz', depth=v['depth'], K=v['K'], lidar=v['lidar'].astype(np.float32),
                            img=v['img'], board_R=b['R'] if b else np.zeros(0), board_t=b['t'] if b else np.zeros(0),
                            board=json.dumps(board.asdict(v['spec'])) if v['spec'] is not None else '')
        for old in sorted(d.glob('*.npz'))[:-KEEP_VIEWS]:
            old.unlink()
    except OSError:
        pass


class SceneState:
    def __init__(self):
        self.serial, self.views, self.result, self.job = None, [], None, None
        self.snap = None  # capture in progress: {'depths', 'img', 'seq', 't0', 'lidar'}
        self.acc, self.liv, self.hes = CF.Accumulator(LIDAR_S), None, None
        self.overlay, self.msg, self.progress = True, ('', None), None


def zed_status(serial):
    try:
        with open(shm.status_path(serial)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


class ScenePage(QWidget):
    _done = Signal(object)

    def __init__(self, win):
        super().__init__()
        from .screen import CamImage  # screen imports this module
        self.win, self.tap, self.settings = win, win.tap, win.settings
        st = self.st = win.scene_state = getattr(win, 'scene_state', None) or SceneState()
        self.pool = QThreadPool(self)
        self.pool.setMaxThreadCount(1)
        self.busy, self.drawing, self.seq = False, False, None
        self.image = CamImage()
        serials = [c['serial'] for c in self.settings.cameras]
        if st.serial not in serials:
            st.serial, st.views, st.result = (serials[0] if serials else None), [], None
        self.cam = (toggles([f'ZED {s}' for s in serials], serials.index(st.serial), lambda i: self.set_camera(serials[i])) if serials
                    else L('NO CAMERA: ADD ONE ON DEVICES', 'meta', color=THEME['warn']))
        self.capture_b, self.clear_b, self.solve_b = QPushButton('Capture view'), QPushButton('Clear views'), QPushButton('Solve')
        self.accept_b, self.reject_b = QPushButton('Accept'), QPushButton('Reject')
        for b in (self.capture_b, self.clear_b, self.reject_b):
            b.setObjectName('outline')
        for b in (self.solve_b, self.accept_b):
            b.setObjectName('primary')
        self.ov_c = QCheckBox('Lidar overlay on the image')
        self.ov_c.setChecked(st.overlay)
        self.ov_c.toggled.connect(lambda v: setattr(st, 'overlay', v))
        self.status, self.depth_l = L('', 'note', wrap=True), L('', 'meta', wrap=True)
        self.r_pts, self.r_views = L('—', 'num'), L('—', 'num')
        self.views_l, self.res_l = L('', 'metaw', wrap=True), L('', 'metaw', wrap=True)
        col = V(
            V(L('Camera ↔ lidar from depth', 'h'),
              steps('Turn DEPTH on for this camera on the Live tab (NEURAL PLUS, fill off).',
                    'Point it at upright things 1–3.5 m away: the lander, boxes, a wall. Floor alone is not enough, '
                    'and depth beyond 3.5 m is not used.',
                    'Keep the rig and scene still, then capture a view. A second view with the lander moved makes the fit stronger.',
                    'Solve, check the overlay, then accept. A ChArUco board in view is used as a check.'),
              self.cam, self.depth_l, self.status, spacing=10),
            div(),
            H(V(self.r_pts, L(f'LIDAR PTS / {LIDAR_S:g} S', 'meta'), spacing=2), None, V(self.r_views, L('VIEWS', 'meta'), spacing=2)),
            H(self.capture_b, self.clear_b, None), self.views_l,
            div(),
            H(self.solve_b, None, self.ov_c), self.res_l, H(self.accept_b, None, self.reject_b),
            None, spacing=16)
        h = QHBoxLayout(self)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(0)
        h.addLayout(V(self.image, spacing=0, margins=(18, 18, 18, 14)), 1)
        h.addWidget(div(True))
        h.addWidget(panel(scrolled(col), 380, (20, 18, 6, 18)))
        self.capture_b.clicked.connect(self.capture)
        self.clear_b.clicked.connect(self.clear)
        self.solve_b.clicked.connect(self.solve)
        self.accept_b.clicked.connect(self.accept)
        self.reject_b.clicked.connect(self.reject)
        self._done.connect(self.on_done)
        self.tap.frame.connect(self.on_frame)
        self.timer = QTimer(self, interval=100, timeout=self.poll)
        self.refresh()

    def showEvent(self, e):
        if self.st.serial is not None:
            CF.full_res(self.st.serial, True)  # the camera's own resolution, not the downscaled preview
        self.timer.start()
        super().showEvent(e)

    def hideEvent(self, e):
        self.timer.stop()
        if self.st.serial is not None:
            CF.full_res(self.st.serial, False)
        super().hideEvent(e)

    def set_camera(self, serial):
        if serial != self.st.serial:
            if self.st.serial is not None:
                CF.full_res(self.st.serial, False)
            if self.isVisible():
                CF.full_res(serial, True)
            if self.st.job is not None:
                self.st.job.cancel()
            self.st.serial, self.st.views, self.st.result, self.st.snap, self.st.job = serial, [], None, None, None
            self.refresh()

    def T_lh(self):
        ext = self.tap.extrinsic
        return None if ext is None else np.linalg.inv(to_T(ext))

    def T(self):
        """The lidar -> camera transform to draw with: this result, else the saved calibration."""
        return self.st.result['T'] if self.st.result else CF.saved_T(self.st.serial)

    # ---------------------------------------------------------------- inputs
    def on_frame(self, f):
        """Tap frames, back in the Livox frame (as CamLidarPage.on_frame); Hesai points too when the extrinsic is known."""
        if f['layers'] is None or not self.isVisible():
            return
        by = {name: xyz for name, xyz, _, _ in f['layers']}
        starts = f.get('starts') or {}
        Ti = self.T_lh()
        liv = hes = None
        if by.get('liv') is not None and starts.get('liv') and len(by['liv']):
            liv = self.st.liv = apply(Ti, by['liv']) if Ti is not None else np.asarray(by['liv'], float)
        if Ti is not None and by.get('hes') is not None and starts.get('hes') and len(by['hes']):
            hes = self.st.hes = apply(Ti, by['hes'])
        if liv is not None or hes is not None:
            self.st.acc.add(time.monotonic(), np.empty((0, 3)) if liv is None else liv, hes)

    def lidar(self):
        now = time.monotonic()
        liv, hes = self.st.acc.cloud(now - LIDAR_S, now)
        return liv if hes is None else np.concatenate([liv, hes])

    def poll(self):
        st = self.st
        if st.serial is None:
            return
        if st.job is not None:
            self.poll_job()
        if st.snap is not None:
            self.poll_snap()
        stat = zed_status(st.serial)
        on = stat.get('depth') == 'on'
        ds = self.settings.depth_settings(st.serial)
        warn = [] if not on else (["mode is not NEURAL PLUS"] if stat.get('depth_mode') != 'NEURAL_PLUS' else []) + (
            ['fill is on (filled depth is made up): turn it off'] if ds.get('fill') else [])
        self.depth_l.setText(('DEPTH ON · ' + str(stat.get('depth_mode') or '?').replace('_', ' ')
                              + (': ' + '; '.join(warn) if warn else '')) if on else 'DEPTH OFF: turn it on for this camera on the Live tab')
        tint(self.depth_l, 'warn' if warn or not on else 'ok')
        self.r_pts.setText(f"{sum(len(f[1]) + (0 if f[2] is None else len(f[2])) for f in list(st.acc.frames)):,}")
        CF.full_res(st.serial, True)  # (re)asserted: cheap, and survives a lynx-zed restart clearing /dev/shm
        r = shm.latest(st.serial)
        if r is None or r[2] == self.seq or self.busy or self.drawing:
            return
        img, _, self.seq = r
        intr = CF.zed_intrinsics(st.serial)
        T = self.T()
        pts = [p for p in (st.liv, st.hes) if p is not None]
        text = f'ZED {st.serial}  ·  {img.shape[1]}×{img.shape[0]}'
        if st.overlay and T is not None and pts and intr:
            text += '  ·  LIDAR WITH ' + ('THIS RESULT' if st.result else 'THE SAVED CALIBRATION')
            self.drawing = True  # a 2K overlay takes tens of ms: off the GUI thread
            submit(self.pool, self._done, ('img', st.serial), lambda: (CF.overlay(
                img, np.concatenate(pts), T, CF.K_of(intr, (img.shape[1], img.shape[0])), radius=3), text))
            return
        if st.overlay and T is None:
            text += '  ·  NO CALIBRATION YET: CAPTURE, THEN SOLVE'
        self.image.set_image(img, text)

    # ---------------------------------------------------------------- capture
    def capture(self):
        st = self.st
        if zed_status(st.serial).get('depth') != 'on':
            return self.say('Depth is off for this camera: turn DEPTH on for it on the Live tab first.', 'warn')
        lid = self.lidar()
        if len(lid) < MIN_LIDAR:
            return self.say(f'Only {len(lid)} lidar points in the last {LIDAR_S:g} s: are the lidars running?', 'warn')
        old = shm.read(shm.snap_path(st.serial), depth=True)  # what is already there is not this capture's
        st.snap = {'depths': [], 'img': None, 'seq': old[3] if old else None, 't0': time.monotonic()}
        shm.want_snapshot(st.serial)
        self.say(f'Capturing depth 1 / {SNAPS}… keep everything still.')
        self.refresh()

    def poll_snap(self):
        st, s = self.st, self.st.snap
        if os.path.exists(shm.snap_flag(st.serial)):
            if time.monotonic() - s['t0'] > SNAP_TIMEOUT_S:
                st.snap = None
                try:
                    os.unlink(shm.snap_flag(st.serial))
                except FileNotFoundError:
                    pass
                self.say('No depth snapshot from the camera (is depth on?). Nothing captured.', 'warn')
                self.refresh()
            return
        r = shm.read(shm.snap_path(st.serial), depth=True)
        if r is None or r[3] == s['seq']:
            st.snap = None
            self.say('The camera sent no new depth snapshot. Nothing captured.', 'warn')
            return self.refresh()
        img, depth, _, s['seq'] = r
        s['depths'].append(depth)
        s['img'] = img if s['img'] is None else s['img']
        if len(s['depths']) < SNAPS:
            s['t0'] = time.monotonic()
            shm.want_snapshot(st.serial)
            return self.say(f"Capturing depth {len(s['depths']) + 1} / {SNAPS}… keep everything still.")
        st.snap = None
        intr = CF.zed_intrinsics(st.serial)
        if not intr:
            self.say('No intrinsics from lynx-zed yet.', 'warn')
            return self.refresh()
        K = CF.K_of(intr, (img.shape[1], img.shape[0]))
        self.busy = True
        self.say('Preparing the view…')
        # the lidar of the last LIDAR_S, which covers the snapshots (not the moment before the click)
        submit(self.pool, self._done, ('view', st.serial), scene.make_view, s['depths'], s['img'], K, self.lidar(),
               board.from_dict(self.settings.board))
        self.refresh()

    def clear(self):
        self.st.views, self.st.result = [], None
        self.say('Views cleared.')
        self.refresh()

    # ---------------------------------------------------------------- solve
    def solve(self):
        st = self.st
        views = [{k: v for k, v in x.items() if k != 'img'} for x in st.views]  # the solver needs no image
        st.job = engine.Job(fn=scene.solve, args=(views, CF.saved_T(st.serial), self.T_lh()))
        st.progress, st.result = (0.0, 'Starting'), None
        self.refresh()

    def poll_job(self):
        st = self.st
        for ev in st.job.poll():
            if ev[0] == 'progress':
                st.progress = ev[1:]
                self.say(f'{ev[2]}… {ev[1] * 100:.0f} %')
            elif ev[0] == 'done':
                st.result = ev[1]
                r = st.result
                far = r['prior_cm'] > scene.WARN_M * 100 or r['prior_tilt_deg'] > scene.WARN_DEG
                self.say('Solved, but few starts agree: the scene may not pin the pose down. Add a view with the lander moved.'
                         if r['agree'] < 3 else
                         'Solved, far from the measured layout: accept only if the overlay sits on the edges and the board check is small.'
                         if far else 'Solved. Check the overlay and the numbers, then accept.', 'warn' if far or r['agree'] < 3 else 'ok')
            else:
                self.say(f'Solve failed: {ev[1]}', 'warn')
        if st.job.finished:
            st.job = None
            self.refresh()

    def on_done(self, msg):
        (tag, serial), r = msg
        if tag == 'img':
            self.drawing = False
            if not isinstance(r, Exception) and serial == self.st.serial:
                self.image.set_image(*r)
            return
        self.busy = False
        if isinstance(r, Exception):
            self.say(plain_error(r), 'warn')
        elif serial == self.st.serial:
            self.st.views.append(r)
            self.st.result = None  # it was solved without this view
            save_view(serial, r)
            b = r['board']
            self.say(f"View {len(self.st.views)} captured" + (' (board seen).' if b is not None else '.'), 'ok')
        self.refresh()

    def accept(self):
        st = self.st
        v = st.views[0]
        size = (v['depth'].shape[1], v['depth'].shape[0])
        cam = self.settings.camera(st.serial) or {}
        try:
            CF.save(st.serial, scene.entry(st.result, v['K'], size, cam.get('resolution'), len(st.result['per_view'])))
        except OSError as e:
            return self.say(f'Could not save: {e}', 'warn')
        self.say(f'Saved to calibration.json (cameras → {st.serial}).', 'ok')
        st.result = None
        self.refresh()

    def reject(self):
        self.st.result = None
        self.say('Rejected. Nothing was saved.')
        self.refresh()

    def say(self, text, token=None):
        self.st.msg = (text, token)
        self.status.setText(text)
        tint(self.status, token)

    def refresh(self):
        st = self.st
        self.status.setText(st.msg[0])
        tint(self.status, st.msg[1])
        busy = self.busy or st.job is not None or st.snap is not None
        self.r_views.setText(str(len(st.views)))
        self.views_l.setText('\n'.join(
            f"{i + 1}  {np.isfinite(v['depth']).mean() * 100:>3.0f} % DEPTH  {len(v['lidar']):>7,} LIDAR PTS"
            + ('  BOARD' if v['board'] is not None else '') for i, v in enumerate(st.views)) or 'NO VIEWS YET')
        self.cam.setEnabled(not busy)  # a running capture or solve belongs to this camera
        self.capture_b.setEnabled(st.serial is not None and not busy)
        self.clear_b.setEnabled(bool(st.views) and not busy)
        self.solve_b.setEnabled(bool(st.views) and not busy)
        self.accept_b.setEnabled(st.result is not None and not busy)
        self.reject_b.setEnabled(st.result is not None and not busy)
        self.res_l.setText(result_text(st.result) if st.result else 'Solve needs one captured view; two or three are better.')


def result_text(r):
    from scipy.spatial.transform import Rotation
    T = r['T']
    ypr = Rotation.from_matrix(T[:3, :3]).as_euler('zyx', degrees=True)
    side = lambda a: f"{abs(a):.0f}° {'right' if a > 0 else 'left'}"
    lines = [f"LIVOX → CAMERA  ({len(r['per_view'])} VIEW{'S' if len(r['per_view']) > 1 else ''})",
             f"XYZ   {'   '.join(f'{v:+.3f}' for v in T[:3, 3])} m",
             f"YPR   {'   '.join(f'{v:+.2f}°' for v in ypr)}",
             f"MATCHED      {r['good']:,} of {r['seen']:,} lidar pts off the floor ({100 * r['good'] / max(1, r['seen']):.0f} %)",
             f"DEPTH RMS    {r['rms_mm']:.1f} mm" if r['rms_mm'] is not None else 'DEPTH RMS    —',
             f"STARTS AGREE {r['agree']} / {r['starts']}",
             f"FROM LAYOUT  {r['prior_cm']:.1f} cm, tilt {r['prior_tilt_deg']:.1f}°"
             + ('  (FAR: check the overlay)' if r['prior_cm'] > scene.WARN_M * 100 or r['prior_tilt_deg'] > scene.WARN_DEG else ''),
             "             {:+.1f} right  {:+.1f} down  {:+.1f} forward cm".format(*r['prior_vec_cm']),
             f"LIVOX X      {side(r['livox_x_deg'])} of the camera's view"]
    if r['hesai_0_deg'] is not None:
        lines.append(f"HESAI 0°     {side(r['hesai_0_deg'])} of the camera's view")
    for i, b in enumerate(r['boards']):
        if b is None:
            continue
        if b['median_mm'] is None:
            lines.append(f"BOARD {i + 1}      seen at {b['distance_m']:.2f} m, no lidar points on it")
        else:
            lines.append(f"BOARD {i + 1}      {b['n']} lidar pts, {b['median_mm']:.0f} mm from its plane (bias {b['bias_mm']:+.0f})")
        if b['scale'] is not None:
            lines.append(f"             ZED depth scale {b['scale']:.3f} at {b['distance_m']:.2f} m")
    return '\n'.join(lines)
