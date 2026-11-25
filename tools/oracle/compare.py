#!/usr/bin/env python3
"""Compare rig-dump output with a vendor-driver oracle dump (dump_ros.py), point for point.

Usage: compare.py <rig_dump_dir> <ros.npz> --kind hesai|livox [--tol-mm 2|1] [--match-ms 50|5] [--min-fill 0.95] [--every N]
Each ROS frame is matched to our frame with the nearest stamp within --match-ms. A cKDTree is built
on the ROS points (all-zero rows excluded) and our points are queried against it.
Exits 0 only if every criterion for --kind holds.

Truncated oracle frames (see --min-fill) are listed with their strict numbers, so nothing is hidden."""
import argparse
import sys

import numpy as np
from scipy.spatial import cKDTree

# kind -> (min matched fraction, min within-tolerance fraction pooled, min within-tolerance fraction per frame)
CRITERIA = {"hesai": (0.98, 0.999, 0.99), "livox": (0.99, 0.9999, 0.999)}
MAX_RATIO_DEV = 0.005  # pooled point count ratio, both kinds
MIN_SAME_INTENSITY = 0.999  # of the nearest-neighbour pairs within tolerance
MAX_EXCLUDED = 0.01  # truncated ROS frames, as a fraction of tested frames


def pts(d, a, b):
    """Non-zero, finite points of rows a:b as (xyz float64 [n,3], intensity float32 [n])."""
    p = np.stack([np.asarray(d[c][a:b], np.float64) for c in "xyz"], axis=1)
    m = np.isfinite(p).all(axis=1) & (p != 0).any(axis=1)
    return p[m], np.asarray(d["intensity"][a:b], np.float32)[m]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rig_dir")
    ap.add_argument("ros_npz")
    ap.add_argument("--kind", required=True, choices=CRITERIA)
    ap.add_argument("--tol-mm", type=float, help="default: 2 (hesai), 1 (livox)")
    ap.add_argument("--match-ms", type=float, help="default: 50 (hesai), 5 (livox)")
    ap.add_argument("--min-fill", type=float, default=0.95,
                    help="ROS frames with fewer raw points (zeros included) than this fraction of the median raw "
                         "frame size are truncated driver frames (lost packets, driver start/stop): matched and "
                         "reported but left out of the point statistics. 0 = strict, nothing excluded.")
    ap.add_argument("--every", type=int, default=1, help="deterministic subsample: every Nth ROS frame")
    a = ap.parse_args()
    min_match, min_within, min_frame = CRITERIA[a.kind]
    if a.tol_mm is None:
        a.tol_mm = {"hesai": 2.0, "livox": 1.0}[a.kind]
    if a.match_ms is None:
        a.match_ms = {"hesai": 50.0, "livox": 5.0}[a.kind]

    ours = {n: np.load(f"{a.rig_dir}/{n}.npy", mmap_mode="r") for n in ("stamp_ns", "offsets", "x", "y", "z", "intensity")}
    ros = np.load(a.ros_npz)
    ros_stamp, ros_off = ros["stamp_ns"].astype(np.int64), ros["offsets"]
    our_stamp, our_off = ours["stamp_ns"].astype(np.int64), ours["offsets"]
    ros_x = {c: ros[c] for c in ("x", "y", "z", "intensity")}  # decompress once
    tol = a.tol_mm / 1000.0

    total = len(ros_stamp)
    raw_n = np.diff(ros_off)
    full_n = np.median(raw_n)
    truncated = []  # (ros frame, raw size, within fraction, ros->ours within fraction)
    order = np.argsort(our_stamp)
    sorted_stamps = our_stamp[order]
    tested = range(0, total, a.every)
    matched = within = n_ours = n_ros = pairs = same_i = 0
    empty = []  # matched, non-excluded frames where either side has no points
    fracs, ratios, dts, p999s, ifracs = [], [], [], [], []
    for i in tested:
        j = np.searchsorted(sorted_stamps, ros_stamp[i])
        cand = [k for k in (j - 1, j) if 0 <= k < len(sorted_stamps)]
        if not cand:
            continue
        k = min(cand, key=lambda k: abs(sorted_stamps[k] - ros_stamp[i]))
        dt = sorted_stamps[k] - ros_stamp[i]
        if abs(dt) > a.match_ms * 1e6:
            continue
        f = order[k]
        matched += 1
        dts.append(dt / 1e6)
        r, ri = pts(ros_x, ros_off[i], ros_off[i + 1])
        o, oi = pts(ours, our_off[f], our_off[f + 1])
        if raw_n[i] < a.min_fill * full_n:
            fr = back = 0.0
            if len(r) and len(o):
                fr = float((cKDTree(r).query(o, workers=-1)[0] <= tol).mean())
                back = float((cKDTree(o).query(r, workers=-1)[0] <= tol).mean())
            truncated.append((i, int(raw_n[i]), fr, back))
            continue
        n_ros += len(r)
        n_ours += len(o)
        if len(r) == 0 or len(o) == 0:
            empty.append((i, len(r), len(o)))
            fracs.append(0.0)
            ratios.append(len(o) / len(r) if len(r) else float("inf"))
            continue
        d, nn = cKDTree(r).query(o, workers=-1)
        near = d <= tol
        within += int(near.sum())
        same = oi[near] == ri[nn[near]]
        pairs += len(same)
        same_i += int(same.sum())
        ifracs.append(same.mean() if len(same) else 0.0)
        fracs.append(near.mean())
        ratios.append(len(o) / len(r))
        p999s.append(np.percentile(d, 99.9))

    n_tested = len(tested)
    match_frac = matched / n_tested
    pooled = within / n_ours if n_ours else 0.0
    pooled_ratio = n_ours / n_ros if n_ros else float("inf")
    f = lambda v, fn: fn(v) if len(v) else float("nan")
    print(f"kind={a.kind} tol={a.tol_mm} mm match={a.match_ms} ms ros_frames={total} tested={n_tested} (every {a.every})")
    for i, n, fr, back in truncated:
        print(f"  excluded truncated ROS frame {i}: raw size {n} (median {full_n:.0f}); "
              f"ours->ros within tol {fr:.4%}, ros->ours within tol {back:.4%}")
    print(f"frames matched      {matched}/{n_tested} = {match_frac:.4%}  (need >= {min_match:.0%})")
    print(f"stamp delta ms      median {f(dts, np.median):+.3f}  min {f(dts, np.min):+.3f}  max {f(dts, np.max):+.3f}  (ours - ros)")
    print(f"within tol, pooled  {within}/{n_ours} = {pooled:.5%}  (need >= {min_within:.2%})")
    print(f"within tol, frame   median {f(fracs, np.median):.5%}  min {f(fracs, np.min):.5%}  (need min >= {min_frame:.1%})")
    print(f"99.9th pct dist mm  median over frames {f(p999s, np.median) * 1000:.4f}  max {f(p999s, np.max) * 1000:.4f}")
    print(f"point count ratio   pooled {pooled_ratio:.5f}  per-frame min {f(ratios, np.min):.5f} max {f(ratios, np.max):.5f}"
          f"  (need pooled within {MAX_RATIO_DEV:.1%})")
    same_frac = same_i / pairs if pairs else 0.0
    print(f"same intensity      {same_i}/{pairs} = {same_frac:.5%}  per-frame min {f(ifracs, np.min):.5%}  (need >= {MIN_SAME_INTENSITY:.1%})")
    max_excl = int(MAX_EXCLUDED * n_tested)
    print(f"empty frames        {len(empty)} {empty[:5] if empty else ''} (need 0)")
    print(f"excluded frames     {len(truncated)}  (need <= {max_excl}, {MAX_EXCLUDED:.0%} of tested)")
    checks = {
        "matched": match_frac >= min_match,
        "within_pooled": pooled >= min_within,
        "within_per_frame_min": bool(fracs) and min(fracs) >= min_frame,
        "no_empty_frames": not empty,
        "count_ratio": abs(pooled_ratio - 1) <= MAX_RATIO_DEV,
        "intensity": same_frac >= MIN_SAME_INTENSITY,
        "exclusions": len(truncated) <= max_excl,
    }
    failed = [k for k, v in checks.items() if not v]
    ok = not failed
    print(f"{a.kind.upper()} {'PASS' if ok else 'FAIL'} excluded={len(truncated)}" + ("" if ok else f" failed: {', '.join(failed)}"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
