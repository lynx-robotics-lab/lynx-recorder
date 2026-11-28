"""Camera–lidar extrinsics from a ChArUco board: board segmentation in the lidar cloud,
plane-to-plane initial estimate, and a board-plane + rectangle refinement.

Board frame (OpenCV ChArUco): origin at a corner, x along the width, y along the height,
z the board normal; the board occupies 0<=x<=W, 0<=y<=H, z=0.
"""
import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def _dims(width_m, height_m):
    if height_m is None:  # a board-like object
        return float(width_m.width_m), float(width_m.height_m)
    return float(width_m), float(height_m)


def _fit_plane(pts):
    """(unit normal facing the sensor origin, offset d with n·x = d, centroid)."""
    c = pts.mean(0)
    n = np.linalg.svd(pts - c, full_matrices=False)[2][2]
    d = n @ c
    if d > 0:
        n, d = -n, -d
    return n, d, c


def _extent(xy):
    """Min-area oriented bounding box over 1° steps: (long side, short side)."""
    best = None
    for a in np.radians(np.arange(0, 90)):
        c, s = np.cos(a), np.sin(a)
        r = xy @ np.array([[c, -s], [s, c]])
        e = r.max(0) - r.min(0)
        if best is None or e[0] * e[1] < best[0] * best[1]:
            best = e
    return max(best), min(best)


def segment_board(cloud, width_m, height_m=None, hint=None, seed=0):
    """Find the board in a lidar cloud. Returns (points, score) or (None, reason)."""
    W, H = _dims(width_m, height_m)
    bl, bs = max(W, H), min(W, H)
    cloud = np.asarray(cloud, float)[:, :3]
    cloud = cloud[np.isfinite(cloud).all(1)]
    keys, inv = np.unique(np.floor(cloud / 0.02).astype(np.int64), axis=0, return_inverse=True)
    inv = inv.ravel()
    vox = np.zeros((len(keys), 3))
    np.add.at(vox, inv, cloud)
    vox /= np.bincount(inv, minlength=len(keys))[:, None]

    rng = np.random.default_rng(seed)
    left = np.arange(len(vox))
    found, closest = [], None
    for _ in range(8):
        if len(left) < 20:
            break
        p = vox[left]
        best = None
        for _ in range(300):
            a, b, c = p[rng.choice(len(p), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            inl = np.abs((p - a) @ n) < 0.03
            if best is None or inl.sum() > best.sum():
                best = inl
        if best is None or best.sum() < 20:
            break
        idx = left[best]
        left = left[~best]
        q = vox[idx]
        n, _, c = _fit_plane(q)
        u = np.cross(n, [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0])
        u /= np.linalg.norm(u)
        xy = (q - c) @ np.stack([u, np.cross(n, u)]).T
        # ponytail: 5 cm cells so 40-ring scans at a few metres stay connected; finer if boards sit flush on walls
        cell = np.floor((xy - xy.min(0)) / 0.05).astype(int)
        grid = np.zeros(cell.max(0) + 1, bool)
        grid[tuple(cell.T)] = True
        lab, k = ndimage.label(grid, np.ones((3, 3)))
        ids = lab[tuple(cell.T)]
        for j in range(1, k + 1):
            m = ids == j
            if m.sum() < 10:
                continue
            el, es = _extent(xy[m])
            err = max(abs(el / bl - 1), abs(es / bs - 1))
            if closest is None or err < closest[0]:
                closest = (err, el, es)
            if err <= 0.15:
                found.append((idx[m], 1 - err, q[m].mean(0)))
    if not found:
        if closest is None:
            return None, "No flat surface large enough for the board was found in the cloud."
        return None, (f"No flat patch matches the {bl:.2f}×{bs:.2f} m board; the closest is "
                      f"{closest[1]:.2f}×{closest[2]:.2f} m.")
    if hint is not None:
        pick = min(found, key=lambda f: np.linalg.norm(f[2] - np.asarray(hint, float)))
    else:
        pick = max(found, key=lambda f: f[1])
    return cloud[np.isin(inv, pick[0])], float(pick[1])


def _residuals(x, poses, W, H, w):
    """Range error along each lidar ray to the board plane (lidar noise is along the ray, so
    point-to-plane distance would tilt oblique planes), plus the rectangle penalty on the
    ray-plane intersections."""
    R = Rotation.from_rotvec(x[:3]).as_matrix()
    out = []
    for (Rb, tb, p), wi in zip(poses, w):
        o = (x[3:] - tb) @ Rb  # lidar origin in board frame
        b = (p @ R.T + x[3:] - tb) @ Rb  # lidar -> camera -> board frame
        u = (b - o) / np.linalg.norm(b - o, axis=1)[:, None]
        r = b[:, 2] / np.copysign(np.maximum(np.abs(u[:, 2]), 0.2), u[:, 2])
        q = b - r[:, None] * u  # ray hits the board plane here
        # the plane offset is one camera measurement per pose, not N: weight its mean accordingly
        out += [r - r.mean(), [np.sqrt(len(r)) * wi * r.mean()],
                0.3 * np.maximum(0, np.maximum(-q[:, 0], q[:, 0] - W)),
                0.3 * np.maximum(0, np.maximum(-q[:, 1], q[:, 1] - H))]
    return np.concatenate(out)


def solve(poses, width_m, height_m=None, sig_cam=0.002):
    """poses: [(R_cam_board, t_cam_board, lidar_pts Nx3)]. Returns a dict with R, t, T
    (lidar -> camera) and per-pose quality. sig_cam: camera board-distance noise (m).
    Lidar rays are taken to start at the lidar_pts frame origin (points merged from a second
    lidar ~0.2 m away cost ~0.02° in synthetic tests)."""
    W, H = _dims(width_m, height_m)
    poses = [(np.asarray(R, float), np.asarray(t, float).ravel(), np.asarray(p, float)[:, :3])
             for R, t, p in poses]
    if len(poses) < 3:
        raise ValueError(f"Need at least 3 board poses, got {len(poses)}.")
    nc, dc, nl, dl, w = [], [], [], [], []
    for Rb, tb, p in poses:
        n = Rb[:, 2]
        d = n @ tb
        if d > 0:
            n, d = -n, -d
        nc.append(n), dc.append(d)
        n, d, c = _fit_plane(p)
        nl.append(n), dl.append(d)
        # range noise per point, from the plane-fit RMS and the incidence angle
        cos = max(0.2, abs(n @ c) / np.linalg.norm(c))
        sig_pt = max(0.002, np.linalg.svd(p - c, compute_uv=False)[2] / np.sqrt(len(p)) / cos)
        w.append(1 / np.sqrt(1 + len(p) * (sig_cam / sig_pt) ** 2))
    nc, dc, nl, dl = map(np.array, (nc, dc, nl, dl))
    if np.linalg.svd(nc, compute_uv=False)[-1] < 0.1:
        raise ValueError("The board poses are too close to parallel; tilt the board in different "
                         "directions (left/right and up/down) between poses.")
    U, _, Vt = np.linalg.svd(nl.T @ nc)
    D = np.diag([1, 1, np.linalg.det(Vt.T @ U.T)])
    R0 = Vt.T @ D @ U.T
    t0 = np.linalg.lstsq(nc, dc - dl, rcond=None)[0]

    x0 = np.r_[Rotation.from_matrix(R0).as_rotvec(), t0]
    x = least_squares(_residuals, x0, args=(poses, W, H, w), loss="huber", f_scale=0.01).x
    R, t = Rotation.from_rotvec(x[:3]).as_matrix(), x[3:]
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t

    rms, inside, tilt, dist = [], [], [], []
    for Rb, tb, p in poses:
        b = (p @ R.T + t - tb) @ Rb
        rms.append(1000 * float(np.sqrt(np.mean(b[:, 2] ** 2))))
        inside.append(float(np.mean((b[:, 0] >= 0) & (b[:, 0] <= W) & (b[:, 1] >= 0) & (b[:, 1] <= H))))
        tilt.append(float(np.degrees(np.arccos(abs(Rb[2, 2])))))
        dist.append(float(np.linalg.norm(tb + Rb @ [W / 2, H / 2, 0])))
    med = np.median(rms)
    outliers = [i for i, r in enumerate(rms) if r > 3 * med and r > 10]
    return dict(R=R, t=t, T=T, rms_mm=rms, inside=inside, outliers=outliers, tilt_deg=tilt,
                dist_m=dist, n_points=[len(p) for *_, p in poses])


def reproject(T, K, pts_lidar):
    """Pinhole projection (rectified, no distortion). Returns (uv Nx2, in-front mask)."""
    q = np.asarray(pts_lidar, float)[:, :3] @ np.asarray(T)[:3, :3].T + np.asarray(T)[:3, 3]
    front = q[:, 2] > 1e-6
    z = np.where(front, q[:, 2], np.nan)
    uv = (q[:, :2] / z[:, None]) @ np.asarray(K)[:2, :2].T + np.asarray(K)[:2, 2]
    return uv, front


def report(res):
    """Short plain-words summary of a solve() result."""
    r = Rotation.from_matrix(res["R"]).as_euler("zyx", degrees=True)
    lines = [f"Lidar to camera: translation {np.round(res['t'], 3).tolist()} m, "
             f"rotation yaw/pitch/roll {np.round(r, 2).tolist()}°.",
             f"Board-plane residual: median {np.median(res['rms_mm']):.1f} mm, worst "
             f"{max(res['rms_mm']):.1f} mm over {len(res['rms_mm'])} poses.",
             f"Lidar points inside the board: {100 * min(res['inside']):.0f}% at worst pose.",
             f"Coverage: tilt {min(res['tilt_deg']):.0f}–{max(res['tilt_deg']):.0f}°, "
             f"distance {min(res['dist_m']):.1f}–{max(res['dist_m']):.1f} m."]
    if res["outliers"]:
        lines.append("Outlier poses (consider removing): "
                     + ", ".join(str(i + 1) for i in res["outliers"]) + ".")
    else:
        lines.append("No outlier poses.")
    return "\n".join(lines)
