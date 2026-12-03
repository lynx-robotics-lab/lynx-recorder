"""Camera–lidar extrinsics from a still scene, no board needed: the ZED's dense depth against the lidar cloud.

Target: the depth map as a cloud in the camera frame (ZED left rectified: x right, y down, z forward), with normals.
Source: lidar points in the Livox frame (Hesai points added through the Hesai↔Livox extrinsic). Point-to-plane ICP with a
robust weight runs from 24 headings around the rig's measured layout (PRIOR_T, lidar z = camera -y), over one or more
views (each its own scene, the rig fixed). Starts are ranked projectively: lidar points whose depth matches the ZED's at
the same pixel, the dominant plane (the floor) left out, since it fits at any heading. A result far from the layout is
rejected. A ChArUco board in a view is only a check: lidar distance from its plane, and ZED depth scale on it.
No Qt and no open3d: `solve` runs in engine.Job's spawned process.
"""
from datetime import datetime, timezone

import cv2
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from . import board, camlidar_flow as CF

# The rig (base board: x right, y forward, z up, origin its top centre): each ZED's left lens 6 cm to its own left of
# the board's front / back edge centre, 1.7 cm up, looking out; the Livox origin ~19 cm above the centre. From either
# ZED the Livox origin is then at PRIOR_T (camera frame), and the lidar's z axis is the camera's -y.
PRIOR_T = np.array([0.06, -0.173, -0.155])
LEVEL = np.array([[0., -1, 0], [0, 0, -1], [1, 0, 0]])  # lidar x -> camera z, y -> -x, z -> -y (columns: lidar axes)
GATE_M, GATE_DEG = 0.10, 10.0  # a result this far from the layout (translation; tilt of the lidar's z) is rejected
NEAR, FAR = 0.7, 4.5  # ZED depth used (stereo error grows with z^2)
VOXEL = 0.03
EDGE = 0.02  # neighbouring depths further apart than this fraction of z: a depth edge, where stereo smears
GOOD_M = 0.05  # a lidar point "matches" when the ZED depth at its pixel is this close
FLOOR_M = 0.08  # lidar points this close to the dominant plane are left out of the score
STAGES = (0.4, 0.2, 0.1, 0.05)  # ICP correspondence distances, coarse to fine
YAWS = range(0, 360, 15)
MIN_GOOD = 300  # matching off-floor lidar points needed (all views)
AGREE_DEG, AGREE_M, TOP = 1.0, 0.03, 5


def prior(yaw_deg):
    T = np.eye(4)
    T[:3, :3] = LEVEL @ Rotation.from_euler('z', yaw_deg, degrees=True).as_matrix()
    T[:3, 3] = PRIOR_T
    return T


def off_prior(T):
    """(metres from PRIOR_T, degrees the lidar's z is tilted from the camera's -y)."""
    up = T[:3, :3] @ [0, 0, 1]
    return float(np.linalg.norm(T[:3, 3] - PRIOR_T)), float(np.degrees(np.arccos(np.clip(-up[1], -1, 1))))


def heading(R, axis):
    """Degrees right of the camera's view direction that `axis` (a lidar-frame direction) points, level."""
    d = R @ axis
    return float(np.degrees(np.arctan2(d[0], d[2])))


# ---------------------------------------------------------------- depth
def clean_depth(depths):
    """Per-pixel median of the depth maps, NaN where any had none, at depth edges (dilated 2 px) and outside NEAR..FAR."""
    d = np.median(np.stack(depths), 0) if len(depths) > 1 else np.array(depths[0], np.float32)
    d = np.where(np.isfinite(d) & (d > 0), d, np.nan).astype(np.float32)
    with np.errstate(invalid='ignore'):
        edge = np.zeros(d.shape, bool)
        jv = np.abs(d[1:] - d[:-1]) > EDGE * np.fmin(d[1:], d[:-1])
        jh = np.abs(d[:, 1:] - d[:, :-1]) > EDGE * np.fmin(d[:, 1:], d[:, :-1])
        edge[1:] |= jv
        edge[:-1] |= jv
        edge[:, 1:] |= jh
        edge[:, :-1] |= jh
        bad = ndimage.binary_dilation(edge, iterations=2) | ~((d > NEAR) & (d < FAR))
    d[bad] = np.nan
    return d


def voxel(p, v=VOXEL):
    """Mean of the points in each `v` cube."""
    p = np.asarray(p, np.float64)
    if not len(p):
        return p.reshape(0, 3)
    _, inv, n = np.unique(np.floor(p / v).astype(np.int64), axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    return np.column_stack([np.bincount(inv, p[:, i]) for i in range(3)]) / n[:, None]


def normals(p, k=16):
    """Unit normals by PCA of the k nearest points, facing the origin (the camera)."""
    nb = p[cKDTree(p).query(p, k, workers=-1)[1]]
    nb = nb - nb.mean(1, keepdims=True)
    n = np.linalg.eigh(np.einsum('nki,nkj->nij', nb, nb))[1][:, :, 0]
    return n * -np.sign(np.einsum('ij,ij->i', n, p) + 1e-12)[:, None]


def depth_cloud(depth, K, step=2):
    h, w = depth.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    z = depth[v, u]
    ok = np.isfinite(z)
    z, u, v = z[ok], u[ok], v[ok]
    return np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])


def dominant_plane(p, rng, iters=300, tol=0.03):
    """(n, d) with n·x = d of the plane with the most points within `tol` (RANSAC on a sample)."""
    s = p[rng.choice(len(p), min(len(p), 20000), replace=False)]
    best, plane = -1, (np.array([0., -1, 0]), 1e9)
    for _ in range(iters):
        a, b, c = s[rng.choice(len(s), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        k = int((np.abs((s - a) @ n) < tol).sum())
        if k > best:
            best, plane = k, (n, float(n @ a))
    return plane


# ---------------------------------------------------------------- views
def make_view(depths, img, K, lidar, spec=None):
    """One still scene: ZED depth maps (median-combined), the image, K (for the depth's size), the lidar points (Livox
    frame), and the board, if `spec` is given and the image shows it, as a check."""
    d = clean_depth(depths)
    lid = np.asarray(lidar, np.float64)[:, :3]
    r = np.linalg.norm(lid, axis=1)
    det = CF.detect(img, spec, K) if spec is not None else None
    return {'depth': d, 'img': img, 'K': np.asarray(K, float), 'lidar': lid[(r > 0.3) & (r < FAR + 1.5)],
            'board': det if det and det['ok'] else None, 'spec': spec}


def _prep(view, rng):
    cam = voxel(depth_cloud(view['depth'], view['K']))
    if len(cam) < 1000:
        raise ValueError(f'too little ZED depth between {NEAR} and {FAR} m ({len(cam)} cells): is depth on, the scene lit?')
    n, d = dominant_plane(cam, rng)
    return {**view, 'cam': cam, 'nrm': normals(cam), 'tree': cKDTree(cam), 'src': voxel(view['lidar']), 'plane': (n, d)}


def _visible(v, q):
    """Mask of camera-frame points `q` in front of the camera, inside the image and within NEAR..FAR + 0.5 m."""
    h, w = v['depth'].shape
    K = v['K']
    z = q[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u, vv = K[0, 0] * q[:, 0] / z + K[0, 2], K[1, 1] * q[:, 1] / z + K[1, 2]
    return (z > NEAR - 0.2) & (z < FAR + 0.5) & (u >= 0) & (u < w) & (vv >= 0) & (vv < h)


def icp(views, T, stages=STAGES, iters=15):
    """Point-to-plane ICP of every view's lidar points onto its depth cloud, one T for all views (Tukey weights)."""
    T = T.copy()
    for thr in stages:
        for _ in range(iters):
            A, b, W = [], [], []
            for v in views:
                q = CF.apply_T(T, v['src'])
                q = q[_visible(v, q)]
                dist, i = v['tree'].query(q, distance_upper_bound=thr, workers=-1)
                ok = np.isfinite(dist)
                if not ok.any():
                    continue
                p, n = q[ok], v['nrm'][i[ok]]
                r = np.einsum('ij,ij->i', p - v['cam'][i[ok]], n)
                A.append(np.hstack([np.cross(p, n), n]))
                b.append(-r)
                W.append(np.clip(1 - (r / thr) ** 2, 0, 1) ** 2)
            if not A or sum(len(a) for a in A) < 6:
                return None
            A, b, W = np.vstack(A), np.concatenate(b), np.concatenate(W)
            x = np.linalg.solve(A.T @ (A * W[:, None]) + 1e-6 * np.eye(6), A.T @ (W * b))
            dT = np.eye(4)
            dT[:3, :3] = Rotation.from_rotvec(x[:3]).as_matrix()
            dT[:3, 3] = x[3:]
            T = dT @ T
            if np.linalg.norm(x) < 1e-5:
                break
    return T if np.isfinite(T).all() else None


def score(v, T):
    """(lidar points off the dominant plane whose depth matches the ZED's within GOOD_M, such points with ZED depth at
    their pixel, RMS of the matches in m)."""
    q = CF.apply_T(T, v['lidar'])
    q = q[_visible(v, q)]
    n, d = v['plane']
    q = q[np.abs(q @ n - d) > FLOOR_M]
    if not len(q):
        return 0, 0, float('nan')
    K, depth = v['K'], v['depth']
    u = (K[0, 0] * q[:, 0] / q[:, 2] + K[0, 2]).astype(int)
    vv = (K[1, 1] * q[:, 1] / q[:, 2] + K[1, 2]).astype(int)
    zd = depth[vv, u]
    has = np.isfinite(zd)
    r = zd[has] - q[has, 2]
    good = np.abs(r) < GOOD_M
    return int(good.sum()), int(has.sum()), float(np.sqrt(np.mean(r[good] ** 2))) if good.any() else float('nan')


def board_check(v, T):
    """Lidar points on the view's board (as the camera sees it): their distance from its plane (median |d|, mean d,
    count), and the ZED depth over the board divided by the board plane's depth there (the stereo scale). None without
    a board."""
    det = v['board']
    if det is None:
        return None
    R, t, spec, K = det['R'], det['t'], v['spec'], v['K']
    W, H = board.width_m(spec), board.height_m(spec)
    pb = (CF.apply_T(T, v['lidar']) - t) @ R  # board frame
    on = (pb[:, 0] > 0.01) & (pb[:, 0] < W - 0.01) & (pb[:, 1] > 0.01) & (pb[:, 1] < H - 0.01) & (np.abs(pb[:, 2]) < 0.1)
    corners = np.array([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]]) @ R.T + t
    poly = (corners[:, :2] / corners[:, 2:3]) @ K[:2, :2].T + K[:2, 2]
    mask = np.zeros(v['depth'].shape, np.uint8)
    cv2.fillPoly(mask, [poly.astype(np.int32)], 1)
    vv, u = np.nonzero(mask)
    nb = R[:, 2]
    ray = np.column_stack([(u - K[0, 2]) / K[0, 0], (vv - K[1, 2]) / K[1, 1], np.ones(len(u))])
    z_plane = (nb @ t) / (ray @ nb)
    zd = v['depth'][vv, u]
    ok = np.isfinite(zd) & (z_plane > 0)
    zb = pb[on, 2]
    return {'n': int(on.sum()), 'median_mm': float(np.median(np.abs(zb)) * 1000) if len(zb) else None,
            'bias_mm': float(np.mean(zb) * 1000) if len(zb) else None,
            'scale': float(np.median(zd[ok] / z_plane[ok])) if ok.sum() > 100 else None,
            'distance_m': float(np.linalg.norm(CF.board_center(R, t, spec)))}


def solve(views, saved=None, T_lh=None, progress=None):
    """T_cam_lidar (Livox frame) from `views` (make_view). `saved`: a previous T_cam_lidar tried as one more start;
    `T_lh`: Hesai -> Livox, for the Hesai's heading. Raises ValueError when no start lands near the rig's layout or too
    little off-floor structure matches."""
    say = progress or (lambda f, m: None)
    rng = np.random.default_rng(0)
    say(0.0, 'Preparing clouds')
    vs = [_prep(v, rng) for v in views]
    starts = {f'yaw{y}': prior(y) for y in YAWS}
    if saved is not None:
        starts['saved'] = np.asarray(saved, float)
    out = []
    for k, (name, T0) in enumerate(starts.items()):
        say(0.05 + 0.9 * k / len(starts), f'Refining start {k + 1} / {len(starts)}')
        T = icp(vs, T0)
        if T is None:
            continue
        dt, tilt = off_prior(T)
        if dt > GATE_M or tilt > GATE_DEG:
            continue
        s = [score(v, T) for v in vs]
        out.append((sum(g for g, _, _ in s), name, T, s))
    if not out:
        raise ValueError(f'no fit within {GATE_M * 100:.0f} cm and {GATE_DEG:.0f}° of the measured rig layout: '
                         'are the lidars running and the scene inside the camera view?')
    out.sort(key=lambda r: r[0], reverse=True)
    good, name, T, s = out[0]
    if good < MIN_GOOD:
        raise ValueError(f'only {good} lidar points off the floor match the ZED depth (need {MIN_GOOD}): '
                         'put more upright structure (the lander, boxes, a wall) 1–4 m in front of the camera')
    agree = sum(CF.angle_deg(T[:3, :3], o[2][:3, :3]) < AGREE_DEG and np.linalg.norm(T[:3, 3] - o[2][:3, 3]) < AGREE_M
                for o in out[:TOP])
    dt, tilt = off_prior(T)
    R = T[:3, :3]
    rms = [r for _, _, r in s if np.isfinite(r)]
    say(1.0, 'Done')
    return {'T': T, 'good': good, 'seen': sum(n for _, n, _ in s), 'rms_mm': float(np.mean(rms) * 1000) if rms else None,
            'per_view': [{'good': g, 'seen': n} for g, n, _ in s], 'from_start': name, 'agree': int(agree),
            'starts': min(TOP, len(out)), 'prior_cm': dt * 100, 'prior_tilt_deg': tilt,
            'livox_x_deg': heading(R, [1, 0, 0]),
            'hesai_0_deg': heading(R @ np.asarray(T_lh)[:3, :3], [0, 1, 0]) if T_lh is not None else None,
            'boards': [board_check(v, T) for v in vs]}


def entry(res, K, size, resolution, n_views):
    """The `cameras[serial]` entry of calibration.json (the board method's keys where they apply, `method` = scene_depth)."""
    b = [x for x in res['boards'] if x and x['median_mm'] is not None]
    return {'T_cam_lidar': np.round(res['T'], 7).tolist(), 'frame': CF.FRAME, 'lidar_frame': 'livox', 'resolution': resolution,
            'intrinsics': {'fx': K[0, 0], 'fy': K[1, 1], 'cx': K[0, 2], 'cy': K[1, 2], 'width': size[0], 'height': size[1]},
            'method': 'scene_depth', 'n_views': n_views, 'matched_points': res['good'], 'rms_mm': res['rms_mm'],
            'board_mm': float(np.median([x['median_mm'] for x in b])) if b else None,
            'date': datetime.now(timezone.utc).isoformat(timespec='seconds').replace('+00:00', 'Z')}
