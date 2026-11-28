"""Camera–lidar extrinsic solver on synthetic boards: accuracy, degenerate poses, segmentation."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from lynx_recorder.calib import camlidar

W, H = 0.42, 0.30
# lidar (x fwd, y left, z up) -> camera axes (x right, y down, z fwd)
AXES = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)
R_GT = AXES @ Rotation.from_euler("zyx", [30, -10, 5], degrees=True).as_matrix()
T_GT = np.array([0.1, -0.25, 0.05])


def rings():
    """40-ring spinning lidar: elevations -25..+15°, 0.2° azimuth steps (unit ray directions)."""
    e, a = np.meshgrid(np.radians(np.linspace(-25, 15, 40)), np.radians(np.arange(0, 360, 0.2)))
    e, a = e.ravel(), a.ravel()
    return np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], 1)


def cast(rays, Rb, tb, rng, noise=0.02):
    """Ray-cast lidar rays onto the board (pose in camera), with range noise; lidar frame points."""
    Rl, tl = R_GT.T @ Rb, R_GT.T @ (tb - T_GT)
    n = Rl[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (n @ tl) / (rays @ n)
    b = (s[:, None] * rays - tl) @ Rl
    hit = (s > 0) & (b[:, 0] >= 0) & (b[:, 0] <= W) & (b[:, 1] >= 0) & (b[:, 1] <= H)
    return (s[hit] + rng.normal(0, noise, hit.sum()))[:, None] * rays[hit]


def accumulated(Rb, tb, rng, n=3000, noise=0.02):
    """Accumulated Mid-360-like hits: n random rays onto the board, range noise along the ray."""
    q = tb + (rng.uniform(0, 1, (n, 2)) * [W, H]) @ Rb[:, :2].T
    p = (q - T_GT) @ R_GT
    r = np.linalg.norm(p, axis=1)
    return p * ((r + rng.normal(0, noise, n)) / r)[:, None]


def board_pose(rng):
    """Board centre 1.5–4 m in front of the camera, tilted up to ±45°."""
    d = rng.uniform(1.5, 4)
    c = d * np.array([np.tan(np.radians(rng.uniform(-25, 25))), np.tan(np.radians(rng.uniform(-10, 10))), 1])
    Rb = Rotation.from_euler("xyz", [rng.uniform(-45, 45), rng.uniform(-45, 45), rng.uniform(-15, 15)],
                             degrees=True).as_matrix()
    return Rb, c - Rb @ [W / 2, H / 2, 0]


def test_recovers_known_extrinsics():
    # Single 40-ring scans (85-580 hits/board) leave 2 cm range noise too strong for 0.15°
    # (about 0.2° mean over seeds), so this uses accumulated Mid-360 density: 3000 hits/board.
    # Camera pose noise is per axis: 0.1° and 2 mm std. Over 30 seeds: 0.10° / 4.3 mm mean,
    # 0.20° / 9.3 mm worst; lidar range noise and camera rotation noise contribute about equally.
    rng = np.random.default_rng(0)
    rays = rings()
    poses = []
    while len(poses) < 15:
        Rb, tb = board_pose(rng)
        if len(cast(rays, Rb, tb, rng)) < 30:  # board outside the 40-ring lidar's vertical view
            continue
        pts = accumulated(Rb, tb, rng)
        noisy = Rotation.from_rotvec(rng.normal(0, np.radians(0.1), 3)).as_matrix() @ Rb
        poses.append((noisy, tb + rng.normal(0, 0.002, 3), pts))
    res = camlidar.solve(poses, W, H)
    rot_err = np.degrees(Rotation.from_matrix(res["R"] @ R_GT.T).magnitude())
    t_err = np.linalg.norm(res["t"] - T_GT)
    print(f"rotation error {rot_err:.4f}°, translation error {1000 * t_err:.2f} mm, "
          f"points/pose {min(res['n_points'])}–{max(res['n_points'])}")
    print(camlidar.report(res))
    assert rot_err < 0.15 and t_err < 0.01
    assert not res["outliers"]
    uv, front = camlidar.reproject(res["T"], np.array([[700, 0, 640], [0, 700, 360], [0, 0, 1]]), poses[0][2])
    assert front.all() and np.isfinite(uv).all()


def test_parallel_poses_rejected():
    rng = np.random.default_rng(2)
    rays = rings()
    poses = []
    for d in (2.0, 2.5, 3.0, 3.5):
        tb = np.array([-W / 2, -H / 2, d])
        poses.append((np.eye(3), tb, cast(rays, np.eye(3), tb, rng)))
    with pytest.raises(ValueError, match="parallel"):
        camlidar.solve(poses, W, H)


def test_segment_board_ignores_floor_and_wall():
    rng = np.random.default_rng(3)
    floor = np.c_[rng.uniform(-1, 6, 30000), rng.uniform(-4, 4, 30000), rng.normal(-1.2, 0.01, 30000)]
    wall = np.c_[rng.normal(5, 0.01, 20000), rng.uniform(-4, 4, 20000), rng.uniform(-1.2, 2, 20000)]
    # board 2 m ahead, tilted, sampled like an accumulated Mid-360 (dense random hits)
    Rb = Rotation.from_euler("zyx", [20, 0, 10], degrees=True).as_matrix() @ np.array(
        [[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)  # board x -> lidar y, y -> z, normal -> x
    centre = np.array([2.0, 0.3, 0.1])
    uv = rng.uniform(0, 1, (3000, 2)) * [W, H]
    board = centre + (np.c_[uv - [W / 2, H / 2], rng.normal(0, 0.01, 3000)]) @ Rb.T
    junk = rng.uniform([-1, -4, -1.2], [5, 4, 2], (1500, 3))
    cloud = np.vstack([floor, wall, board, junk])
    pts, score = camlidar.segment_board(cloud, W, H)
    assert pts is not None, score
    assert np.linalg.norm(pts.mean(0) - centre) < 0.03
    assert len(pts) > 2000
    pts, _ = camlidar.segment_board(cloud, W, H, hint=centre + 0.1)
    assert np.linalg.norm(pts.mean(0) - centre) < 0.03
    # a board-like object works for the dims, and a wrong size is explained in words
    class B:
        width_m, height_m = 1.0, 0.8
    pts, why = camlidar.segment_board(cloud, B())
    assert pts is None and "1.00×0.80" in why
