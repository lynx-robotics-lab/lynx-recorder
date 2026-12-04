"""Livox -> Hesai self-calibration: a port of hesai_livox/calibrate.py that takes arrays instead of ROS topics.

Both clouds are cropped to the vertical band the two lidars share, then several starting guesses (the current
extrinsic, FPFH+RANSAC, a yaw sweep) are each refined by coarse-to-fine generalized ICP; the best fit at 10 cm wins.
`Job` runs `register` in a spawned process, so the GUI never blocks on open3d. No Qt in here: the child imports it.
"""
import multiprocessing as mp
import time

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

N_HESAI, N_LIVOX = 10, 30  # frames wanted: ~1 s of Hesai (10 Hz), ~3 s of Livox (10 Hz here)
# Pandar40P sees -25..+15 deg, Mid-360 sees -7..+52 deg; only the band in between is seen by both.
EL_MIN, EL_MAX = np.radians(-10), np.radians(18)  # ponytail: assumes both mounted roughly level
VOXEL, COARSE, FIT_M = 0.08, 0.25, 0.10
KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
AGREE_DEG, AGREE_M, TOP = 2.0, 0.05, 5  # a start "agrees" when it is this close to the best, among the TOP fits


def band(p):
    """The points of (N,3) `p` between 0.5 and 30 m whose elevation is inside the shared band."""
    p = np.asarray(p, np.float64)
    r = np.linalg.norm(p, axis=1)
    el = np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1]))
    return p[(r > 0.5) & (r < 30) & (el > EL_MIN) & (el < EL_MAX)]


def to_T(e):
    """4x4 from an extrinsic dict (metres, radians; R = Rz(yaw) Ry(pitch) Rx(roll), as rigpy.fuse_transform)."""
    T = np.eye(4)
    T[:3, :3] = R.from_euler('xyz', [e['roll'], e['pitch'], e['yaw']]).as_matrix()
    T[:3, 3] = [e['x'], e['y'], e['z']]
    return T


def from_T(T):
    roll, pitch, yaw = R.from_matrix(T[:3, :3]).as_euler('xyz')
    x, y, z = T[:3, 3]
    return dict(x=float(x), y=float(y), z=float(z), roll=float(roll), pitch=float(pitch), yaw=float(yaw))


def apply(T, p):
    return np.asarray(p, np.float64) @ T[:3, :3].T + T[:3, 3]


def fitness(src, tree, T):
    """(fraction of `src` within 10 cm of the target `tree`, RMSE of those) with `src` moved by T."""
    d = tree.query(apply(T, src), distance_upper_bound=FIT_M)[0]
    d = d[np.isfinite(d)]
    return len(d) / max(1, len(src)), float(np.sqrt(np.mean(d ** 2))) if len(d) else float('inf')


def prep(p, v, o3d):
    c = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(p)).voxel_down_sample(v)
    c, _ = c.remove_statistical_outlier(20, 2.0)
    c.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(v * 4, 30))
    c.estimate_covariances(o3d.geometry.KDTreeSearchParamHybrid(v * 4, 30))
    return c


def register(hesai, livox, current=None, progress=None):
    """Pose of the Livox in the Hesai frame from (N,3) point arrays of a static scene.

    Returns the six extrinsic keys plus `fitness` / `rmse` (at 10 cm), `current_fitness` (None without `current`),
    `agree` / `starts` (how many of the TOP fits sit within 2 deg and 5 cm of the best), `seconds`, and the
    8 cm clouds `hesai` / `livox` that were scored, so a screen can redraw and re-score without redoing any of this.
    """
    import open3d as o3d  # not at import time: the GUI imports this module, only the worker needs open3d
    O = o3d.pipelines.registration
    t0 = time.time()
    say = progress or (lambda f, m: None)
    say(0.0, 'Preparing clouds')
    tgt, src = prep(band(hesai), VOXEL, o3d), prep(band(livox), VOXEL, o3d)
    if len(tgt.points) < 100 or len(src.points) < 100:
        raise ValueError(f'too few points in the band both lidars see (Hesai {len(tgt.points)}, Livox {len(src.points)}). '
                         'Face walls or objects within about 10 m, and check that both lidars are running.')
    inits = {'current': to_T(current)} if current else {}
    v = COARSE  # global registration on coarser clouds
    s2, t2 = prep(band(livox), v, o3d), prep(band(hesai), v, o3d)
    feat = lambda c: O.compute_fpfh_feature(c, o3d.geometry.KDTreeSearchParamHybrid(v * 5, 100))
    fs, ft = feat(s2), feat(t2)
    for i in range(3):
        say(0.02 + 0.06 * i, f'Feature matching {i + 1} / 3')
        inits[f'ransac{i}'] = O.registration_ransac_based_on_feature_matching(
            s2, t2, fs, ft, True, v * 1.5, O.TransformationEstimationPointToPoint(False), 3,
            [O.CorrespondenceCheckerBasedOnEdgeLength(0.9), O.CorrespondenceCheckerBasedOnDistance(v * 1.5)],
            O.RANSACConvergenceCriteria(200000, 0.999)).transformation
    for yaw in range(0, 360, 15):
        inits[f'yaw{yaw}'] = to_T(dict(x=0, y=0, z=0, roll=0, pitch=0, yaw=np.radians(yaw)))

    pt, ps = np.asarray(tgt.points), np.asarray(src.points)
    tree = cKDTree(pt)
    out = []
    for k, (name, T) in enumerate(inits.items()):
        say(0.2 + 0.78 * k / len(inits), f'Refining start {k + 1} / {len(inits)}')
        for thr in (1.0, 0.5, 0.25, 0.1):
            T = O.registration_generalized_icp(src, tgt, thr, T, O.TransformationEstimationForGeneralizedICP(),
                                               O.ICPConvergenceCriteria(max_iteration=60)).transformation
        if not np.isfinite(T).all():  # a degenerate start (GICP on exactly planar, noise-free points)
            continue
        fit, rmse = fitness(ps, tree, T)
        out.append((fit, -rmse, name, T))
    if not out:
        raise ValueError('no start converged: the lidars barely overlap here. Try a spot with more walls and corners in view.')
    out.sort(key=lambda r: r[:2], reverse=True)
    best = out[0][3]
    near = 0
    for _, _, _, T in out[:TOP]:
        d = from_T(np.linalg.inv(best) @ T)
        near += np.degrees(np.linalg.norm(R.from_matrix(T[:3, :3] @ best[:3, :3].T).as_rotvec())) < AGREE_DEG and np.linalg.norm(T[:3, 3] - best[:3, 3]) < AGREE_M
    return {**from_T(best), 'fitness': out[0][0], 'rmse': -out[0][1], 'from_init': out[0][2],
            'current_fitness': fitness(ps, tree, inits['current'])[0] if current else None,
            'agree': int(near), 'starts': min(TOP, len(out)), 'seconds': time.time() - t0,
            'hesai': pt, 'livox': ps}


def plain_error(e):
    """A ValueError is the solver refusing with a reason meant for the user: just that, as a sentence. Anything else is a
    bug, so it keeps its type for the report."""
    if isinstance(e, ValueError):
        t = str(e)
        return t[:1].upper() + t[1:]
    return f'{type(e).__name__}: {e}'


def _worker(fn, args, q):
    try:
        q.put(('done', fn(*args, progress=lambda f, m: q.put(('progress', f, m)))))
    except Exception as e:
        q.put(('error', plain_error(e)))


class Job:
    """`register` (or `fn`) in a spawned process. Call `poll()` from a GUI timer: it returns the events since the last call,
    ('progress', fraction, text) then one of ('done', result) / ('error', text). `finished` once either came."""

    def __init__(self, hesai=None, livox=None, current=None, fn=None, args=()):
        """`register(hesai, livox, current)`, or any module-level `fn(*args, progress=...)` (e.g. scene.solve)."""
        if fn is None:
            fn, args = register, (np.asarray(hesai, np.float32), np.asarray(livox, np.float32), current)
        ctx = mp.get_context('spawn')
        self.q, self.finished = ctx.Queue(), False
        self.p = ctx.Process(target=_worker, args=(fn, args, self.q), daemon=True)
        self.p.start()

    def poll(self):
        dead = not self.p.is_alive()  # read before draining: whatever it wrote before dying is then in the queue
        ev = []
        while True:
            try:
                ev.append(self.q.get_nowait())
            except Exception:  # queue.Empty
                break
        if any(e[0] in ('done', 'error') for e in ev):
            self.finished = True
            self.p.join(2)
        elif dead and not self.finished:
            self.finished = True
            ev.append(('error', f'calibration worker exited ({self.p.exitcode})'))
        return ev

    def cancel(self):
        self.finished = True
        if self.p.is_alive():
            self.p.terminate()
        self.p.join(2)
