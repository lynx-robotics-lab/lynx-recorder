"""Camera–lidar calibration workflow, no Qt: ChArUco board pose on the full-resolution rectified left image, stillness,
1 s lidar accumulation, auto-capture, pose coverage, solve + checks, the overlay, and the `calibration.json` entry.

Frames: camera = ZED left rectified (x right, y down, z forward), pinhole K from the factory intrinsics (lynx-zed's
`intrinsics` status), no distortion. Lidar points are in the Livox frame (the solver takes the ray origin at the frame
origin); Hesai points can be added through the Hesai↔Livox extrinsic, whose ~0.2 m origin offset the solver ignores.
Times are the caller's (monotonic seconds of arrival): the board is still, so ~0.1 s of arrival jitter does not matter.
"""
import json
import os
from collections import deque
from datetime import datetime, timezone

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .. import calibration
from ..zed import shm
from . import board, camlidar

MIN_FRACTION = 0.5  # of the board's inner corners
MAX_RMS_PX = 1.0
AMBIGUOUS = 2.0  # IPPE's second solution within this error ratio of the first, and >2° away: the pose may be mirrored
STILL_S, STILL_M, STILL_DEG = 1.0, 0.01, 2.0  # an A4 board's pose jitters ~2 mm and ~1° frame to frame when still
GAP_S = 0.5  # a missed detection this short does not restart the still span
MOVED_M, MOVED_DEG = 0.05, 5.0  # the next auto-capture needs the board this far from the last capture
MIN_POINTS = 100  # lidar points on the board in the 1 s cloud
CROP_M = (0.7, 6.0)  # lidar range searched without an estimate
SHELL_M = 0.5  # ... around the camera's board distance (camera and lidar a few dm apart)
TILT_EDGES = (-45, -15, 15, 45)
DIST_EDGES = (1, 2, 3, 5)
MIN_POSES, RECOMMEND = 6, (15, 30)
SPREAD = 0.1  # smallest singular value of the board normals (the solver's own limit)
FRAME = 'zed_left_rectified (x right, y down, z forward)'


def K_of(intr, size=None):
    """3x3 pinhole from lynx-zed's `intrinsics`; scaled to image `size` (w, h) when that differs (a preview)."""
    k = 1.0 if size is None else size[0] / intr['width']
    return np.array([[intr['fx'] * k, 0, intr['cx'] * k], [0, intr['fy'] * k, intr['cy'] * k], [0, 0, 1]])


def zed_intrinsics(serial):
    """The `intrinsics` lynx-zed published for camera `serial`, or None."""
    try:
        with open(shm.status_path(serial)) as f:
            return json.load(f).get('intrinsics')
    except (OSError, ValueError, AttributeError):
        return None


def full_res(serial, on):
    """Ask lynx-zed for full-resolution images (its flag file) or stop asking."""
    p = shm.full_res_flag(serial)
    if on:
        open(p, 'a').close()
    else:
        try:
            os.unlink(p)
        except FileNotFoundError:
            pass


def _detector(spec):
    det = cv2.aruco.DetectorParameters()
    det.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det.minMarkerPerimeterRate = 0.01  # default 0.03 of 2208 px drops an A3 board's markers beyond ~2.5 m
    b = board.to_cv(spec)
    return b, cv2.aruco.CharucoDetector(b, cv2.aruco.CharucoParameters(), det)


_cache = {}


def detect(img, spec, K):
    """Board pose in the camera. Returns {'ok', 'reason', 'R', 't', 'corners' (N,2), 'ids', 'n', 'n_total', 'rms_px'}."""
    key = tuple(sorted(board.asdict(spec).items()))
    if key not in _cache:
        _cache.clear()
        _cache[key] = _detector(spec)
    b, det = _cache[key]
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    n_total = (spec.squares_x - 1) * (spec.squares_y - 1)
    out = {'ok': False, 'reason': '', 'R': None, 't': None, 'corners': None, 'ids': None, 'n': 0, 'n_total': n_total, 'rms_px': None}
    cc, ci, _, _ = det.detectBoard(gray)
    n = 0 if ci is None else len(ci)
    out['n'] = n
    if n < max(4, MIN_FRACTION * n_total):
        out['reason'] = 'no board' if n == 0 else f'{n} of {n_total} corners: show more of the board'
        return out
    cc = cv2.cornerSubPix(gray, cc.astype(np.float32), (3, 3), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    obj, imgp = b.matchImagePoints(cc, ci)
    n_sol, rvs, tvs, errs = cv2.solvePnPGeneric(obj, imgp, K, None, flags=cv2.SOLVEPNP_IPPE)
    if not n_sol:
        out['reason'] = 'pose not solvable'
        return out
    rv, tv = rvs[0], tvs[0]
    if n_sol > 1 and errs[1][0] < AMBIGUOUS * errs[0][0] and angle_deg(cv2.Rodrigues(rvs[0])[0], cv2.Rodrigues(rvs[1])[0]) > 2:
        out['reason'] = 'pose ambiguous (board small or far and facing the camera): tilt it more or come closer'
        return out
    rv, tv = cv2.solvePnPRefineLM(obj, imgp, K, None, rv, tv)
    proj = cv2.projectPoints(obj, rv, tv, K, None)[0].reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - imgp.reshape(-1, 2)) ** 2, 1))))
    out.update(R=cv2.Rodrigues(rv)[0], t=tv.ravel(), corners=imgp.reshape(-1, 2), ids=ci.ravel(), rms_px=rms)
    if rms > MAX_RMS_PX:
        out['reason'] = f'corner fit {rms:.2f} px (over {MAX_RMS_PX:g}): blurred or bent board'
        return out
    out['ok'] = True
    return out


def angle_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(Ra @ Rb.T).as_rotvec())))


class Stillness:
    """Board poses over time; still once every pose of the last STILL_S is within STILL_M and STILL_DEG of the newest,
    with no detection gap over GAP_S."""

    def __init__(self):
        self.poses = deque()

    def add(self, t, R, tv):
        self.poses.append((t, np.asarray(R, float), np.asarray(tv, float)))
        while self.poses and self.poses[0][0] < t - STILL_S - 0.5:
            self.poses.popleft()

    def reset(self):
        self.poses.clear()

    def mean(self, t0, t1):
        """(R, t) averaged over the poses in [t0, t1]: the still board's pose with the frame-to-frame jitter averaged out."""
        sel = [(R, p) for t, R, p in self.poses if t0 <= t <= t1]
        return Rotation.from_matrix([R for R, _ in sel]).mean().as_matrix(), np.mean([p for _, p in sel], 0)

    def span(self):
        """(t0, t1): how far back from the newest pose the board has stayed within STILL_M and STILL_DEG of it; None if
        no pose."""
        if not self.poses:
            return None
        t1, R1, p1 = self.poses[-1]
        t0 = t1
        for t, R, p in reversed(self.poses):
            if t0 - t > GAP_S or np.linalg.norm(p - p1) > STILL_M or angle_deg(R, R1) > STILL_DEG:
                break
            t0 = t
        return t0, t1

    def window(self):
        """(t0, t1) of the still span ending now once it is STILL_S long, else None."""
        s = self.span()
        return s if s and s[1] - s[0] >= STILL_S else None


class Accumulator:
    """Lidar frames (Livox frame) with their arrival time; `cloud(t0, t1)` is everything that arrived in between."""

    def __init__(self, keep_s=3.0):
        self.frames, self.keep = deque(), keep_s

    def add(self, t, xyz, hesai=None):
        self.frames.append((t, np.asarray(xyz, np.float32)[:, :3], None if hesai is None else np.asarray(hesai, np.float32)[:, :3]))
        while self.frames and self.frames[0][0] < t - self.keep:
            self.frames.popleft()

    def cloud(self, t0, t1):
        """(Livox points, Hesai points in the Livox frame or None) of frames arriving in [t0, t1]."""
        sel = [f for f in list(self.frames) if t0 <= f[0] <= t1]  # list(): the GUI thread appends while a worker reads
        liv = np.concatenate([f[1] for f in sel]) if sel else np.empty((0, 3), np.float32)
        hes = [f[2] for f in sel if f[2] is not None]
        return liv, (np.concatenate(hes) if hes else None)


def board_center(R, t, spec):
    return np.asarray(R) @ [board.width_m(spec) / 2, board.height_m(spec) / 2, 0] + np.ravel(t)


def apply_T(T, p):
    return np.asarray(p, float) @ np.asarray(T)[:3, :3].T + np.asarray(T)[:3, 3]


def rings(hes_pts, T_livox_hesai):
    """Hesai rings on the board: distinct elevations (0.25° steps) seen from the Hesai origin."""
    # ponytail: elevation rounding, not the laser id; Pandar40P's closest rings are 0.33° apart
    if hes_pts is None or not len(hes_pts):
        return 0
    p = apply_T(np.linalg.inv(T_livox_hesai), hes_pts)
    el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    return int(len(np.unique(np.round(el / 0.25))))


def lidar_board(liv, hes, spec, hint=None, T_livox_hesai=None, dist=None):
    """Segment the board from the accumulated cloud. `hint`: expected board centre in the Livox frame; without one,
    `dist` (the camera's board distance; camera and lidar sit close together) limits the search to a range shell.
    Returns (points, n_rings, None) or (None, 0, reason)."""
    cloud = liv if hes is None else np.concatenate([liv, hes])
    if not len(cloud):
        return None, 0, 'no lidar points in the last second (is the preview running, Livox selected?)'
    if hint is not None:
        cloud = cloud[np.linalg.norm(cloud - hint, axis=1) < max(board.width_m(spec), board.height_m(spec)) + 0.5]
    else:
        r = np.linalg.norm(cloud, axis=1)
        lo, hi = CROP_M if dist is None else (max(CROP_M[0], dist - SHELL_M), dist + SHELL_M)
        # ponytail: a range shell, so another board-sized panel at the same range can still win; the hint fixes that
        cloud = cloud[(r > lo) & (r < hi)]
    if len(cloud) < MIN_POINTS:
        return None, 0, f'only {len(cloud)} lidar points near the board'
    pts, score = camlidar.segment_board(cloud, board.width_m(spec), board.height_m(spec), hint)
    if pts is None:
        return None, 0, score
    if len(pts) < MIN_POINTS:
        return None, 0, f'{len(pts)} lidar points on the board (need {MIN_POINTS}): come closer or face the lidar'
    n_rings = 0
    if hes is not None and T_livox_hesai is not None:
        from scipy.spatial import cKDTree
        on = cKDTree(pts).query(hes, distance_upper_bound=1e-6)[0] < 1e-6
        n_rings = rings(hes[on], T_livox_hesai)
    return pts, n_rings, None


def tilts(R):
    """Board tilt (left/right, up/down) in degrees: its normal, facing the camera, against the optical axis."""
    n = np.asarray(R)[:, 2]
    if n[2] > 0:
        n = -n
    return float(np.degrees(np.arctan2(n[0], -n[2]))), float(np.degrees(np.arctan2(n[1], -n[2])))


def _bin(v, edges):
    i = int(np.searchsorted(edges, v, side='right')) - 1
    return i if 0 <= i < len(edges) - 1 else None


def pose_bins(pose, K, size, spec):
    """(tilt cell (i, j) of 3x3, distance bin 0..2, image cell (col, row) of 3x3); None where it falls outside."""
    tx, ty = tilts(pose['R'])
    c = board_center(pose['R'], pose['t'], spec)
    u, v = (K @ c)[:2] / c[2]
    ti, tj = _bin(tx, TILT_EDGES), _bin(ty, TILT_EDGES)
    img = (min(2, max(0, int(3 * u / size[0]))), min(2, max(0, int(3 * v / size[1]))))
    return (None if ti is None or tj is None else (ti, tj)), _bin(float(np.linalg.norm(c)), DIST_EDGES), img


def coverage(poses, K, size, spec):
    """{'tilt': 3x3 counts, 'dist': 3 counts, 'image': 3x3 counts (row-major [row][col]), 'spread': smallest singular
    value of the normals, 'can_solve': bool, 'advice': str}."""
    tilt, dist, img = np.zeros((3, 3), int), np.zeros(3, int), np.zeros((3, 3), int)
    for p in poses:
        tb, db, ib = pose_bins(p, K, size, spec)
        if tb:
            tilt[tb[1], tb[0]] += 1
        if db is not None:
            dist[db] += 1
        img[ib[1], ib[0]] += 1
    spread = float(np.linalg.svd(np.array([p['R'][:, 2] for p in poses]), compute_uv=False)[-1]) if len(poses) >= 3 else 0.0
    spread_cells = (tilt.any(1).sum() >= 2) and (tilt.any(0).sum() >= 2)  # tilted both left/right and up/down
    ok = len(poses) >= MIN_POSES and spread >= SPREAD and spread_cells
    if len(poses) < MIN_POSES:
        advice = f'{len(poses)} poses: capture at least {MIN_POSES} ({RECOMMEND[0]}–{RECOMMEND[1]} recommended)'
    elif spread < SPREAD or not spread_cells:
        advice = 'tilt the board left/right AND up/down: the poses are too alike to solve'
    elif len(poses) < RECOMMEND[0]:
        advice = f'{len(poses)} poses: solvable; {RECOMMEND[0]}–{RECOMMEND[1]} spread over the empty cells is better'
    else:
        advice = f'{len(poses)} poses: enough'
    return {'tilt': tilt, 'dist': dist, 'image': img, 'spread': spread, 'can_solve': ok, 'advice': advice}


class Flow:
    """One calibration session. Feed it `image()` and `lidar()`; it captures poses when the board is still."""

    def __init__(self, spec, K, size, T_estimate=None, T_livox_hesai=None):
        self.spec, self.K, self.size = spec, np.asarray(K, float), tuple(size)
        self.T = T_estimate  # lidar (Livox) -> camera, for the segmentation hint
        self.provisional = T_estimate is None  # no saved estimate: a provisional solve from 3 poses on aims the search
        self.T_lh = T_livox_hesai
        self.still, self.acc = Stillness(), Accumulator()
        self.poses, self.last, self.result = [], None, None

    def image(self, t, img):
        """Detect; returns the detection (the caller shows it)."""
        d = detect(img, self.spec, self.K)
        if d['ok']:  # a miss leaves the poses: the span breaks on a gap over GAP_S
            self.still.add(t, d['R'], d['t'])
        self.last = d
        return d

    def lidar(self, t, livox, hesai_in_livox=None):
        self.acc.add(t, livox, hesai_in_livox)

    def moved(self, d):
        if not self.poses:
            return True
        p = self.poses[-1]
        return np.linalg.norm(d['t'] - p['t']) > MOVED_M or angle_deg(d['R'], p['R']) > MOVED_DEG

    def ready(self):
        """The still window (t0, t1) for an auto-capture, or None."""
        w = self.still.window()
        return w if w and self.last and self.last['ok'] and self.moved(self.last) else None

    def capture(self, window=None):
        """Capture the current board pose with the lidar cloud of `window` (default the last STILL_S of arrivals).
        Returns (pose, None) or (None, reason); the pose is appended."""
        d = self.last
        if not d or not d['ok']:
            return None, 'no board in the image'
        t1 = self.still.poses[-1][0] if self.still.poses else 0
        t0, t1 = window or (t1 - STILL_S, t1)
        liv, hes = self.acc.cloud(t0, t1)
        if window:
            d = {**d, **dict(zip(('R', 't'), self.still.mean(t0, t1)))}
        c = board_center(d['R'], d['t'], self.spec)
        hint = None if self.T is None else apply_T(np.linalg.inv(self.T), c)
        pts, n_rings, why = lidar_board(liv, hes, self.spec, hint, self.T_lh, float(np.linalg.norm(c)))
        if pts is None and hint is not None:  # a stale estimate (the rig was remounted) aims beside the board
            pts, n_rings, why = lidar_board(liv, hes, self.spec, None, self.T_lh, float(np.linalg.norm(c)))
        if pts is None:
            return None, why
        pose = {'R': d['R'], 't': d['t'], 'corners': d['corners'], 'ids': d['ids'], 'rms_px': d['rms_px'], 'points': pts,
                'n_points': len(pts), 'rings': n_rings if hes is not None else None}
        self.poses.append(pose)
        if self.result is None and self.provisional and len(self.poses) >= 3 and coverage(self.poses, self.K, self.size, self.spec)['spread'] >= SPREAD:
            try:  # a first estimate, only to aim the segmentation of the next poses
                self.T = camlidar.solve([(p['R'], p['t'], p['points']) for p in self.poses], board.width_m(self.spec), board.height_m(self.spec))['T']
            except ValueError:
                pass
        return pose, None

    def coverage(self):
        return coverage(self.poses, self.K, self.size, self.spec)

    def solve(self, drop=()):
        """Solve over the poses not in `drop`; returns the result dict (camlidar.solve plus 'reproj_px' per pose, 'used';
        'outliers' are indices into self.poses)."""
        used = [i for i in range(len(self.poses)) if i not in set(drop)]
        res = camlidar.solve([(self.poses[i]['R'], self.poses[i]['t'], self.poses[i]['points']) for i in used],
                             board.width_m(self.spec), board.height_m(self.spec))
        res['reproj_px'] = [reproj_px(res['T'], self.K, self.poses[i], self.spec) for i in used]
        res['outliers'] = [used[i] for i in res['outliers']]  # indices into self.poses
        res['used'] = used
        self.result = res
        self.T = res['T']
        return res

    def entry(self, serial, resolution):
        """The `cameras[serial]` entry of calibration.json for the current result."""
        res = self.result
        return {'T_cam_lidar': np.round(res['T'], 7).tolist(), 'frame': FRAME, 'lidar_frame': 'livox', 'resolution': resolution,
                'intrinsics': {'fx': self.K[0, 0], 'fy': self.K[1, 1], 'cx': self.K[0, 2], 'cy': self.K[1, 2],
                               'width': self.size[0], 'height': self.size[1]},
                'board': board.asdict(self.spec), 'rms_mm': float(np.median(res['rms_mm'])), 'reproj_px': float(np.median(res['reproj_px'])),
                'n_poses': len(res['used']), 'hesai_points': self.T_lh is not None,
                'date': datetime.now(timezone.utc).isoformat(timespec='seconds').replace('+00:00', 'Z')}


def reproj_px(T, K, pose, spec):
    """How far (px, 95th percentile) the lidar board points, projected with T, fall outside the board outline the camera
    sees; 0 when they all land on it."""
    W, H = board.width_m(spec), board.height_m(spec)
    R, t = pose['R'], pose['t']
    uv = lambda p: (p[:, :2] / p[:, 2:3]) @ K[:2, :2].T + K[:2, 2]
    outline = uv(np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]]) @ R.T + t).astype(np.float32)
    q = uv(apply_T(T, pose['points']))
    d = np.array([cv2.pointPolygonTest(outline, (float(x), float(y)), True) for x, y in q])
    return float(np.percentile(np.maximum(0, -d), 95))


def save(serial, entry):
    return calibration.save_camera(serial, entry)


def saved_T(serial):
    """T_cam_lidar of camera `serial` from calibration.json, or None."""
    e = calibration.cameras().get(str(serial))
    try:
        T = np.array(e['T_cam_lidar'], float)
        return T if T.shape == (4, 4) and np.isfinite(T).all() else None
    except (TypeError, KeyError, ValueError):
        return None


def overlay(img, pts, T, K, max_range=10.0, radius=2):
    """`img` (BGR, copied) with lidar `pts` (Livox frame) projected by T and K, coloured by range (turbo, near = blue)."""
    out = img.copy()
    q = apply_T(T, pts)
    q = q[q[:, 2] > 0.1]
    if not len(q):
        return out
    uv = (q[:, :2] / q[:, 2:3]) @ K[:2, :2].T + K[:2, 2]
    h, w = out.shape[:2]
    m = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    if not m.any():  # all outside the image (cv2.applyColorMap fails on an empty array)
        return out
    uv, r = uv[m].astype(int), np.linalg.norm(q[m], axis=1)
    col = cv2.applyColorMap(np.clip(r / max_range * 255, 0, 255).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    for dy in range(-radius + 1, radius):
        for dx in range(-radius + 1, radius):
            out[np.clip(uv[:, 1] + dy, 0, h - 1), np.clip(uv[:, 0] + dx, 0, w - 1)] = col
    return out
