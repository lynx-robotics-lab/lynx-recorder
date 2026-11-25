# Oracle check: rig-proto vs the vendor drivers

Proves that the Rust decoders reproduce the point clouds of the Hesai SDK ROS driver and the Livox ROS driver, point for point, on the real golden capture. Needs `python3` with `numpy` and `scipy` (run it without `-I`, so user site-packages are visible).

Inputs are in `fixtures/raw/` (git-ignored): `golden.pcap`, `hesai_correction_ptc.bin` (the unit's own calibration, as the ROS driver read it from the lidar), and the `dump_ros.py` outputs `hesai_ros.npz`, `livox_ros.npz`, `seq/hesai_ros.npz`.

## Run

```sh
cd core
cargo build --release -p rig-tools
R=../fixtures/raw
# 1. pcap -> session (about 8 s); lands in /tmp/rig_oracle/<date>_golden/
target/release/rig-pcap2rec $R/golden.pcap /tmp/rig_oracle golden
S=$(ls -d /tmp/rig_oracle/*_golden)
# 2. decode the frames that overlap each oracle window (+-1.5 s) into .npy files.
#    The whole capture is about 600 s and does not fit in RAM, hence --from-ns/--to-ns.
target/release/rig-dump $S hesai        /tmp/rig_dump/hesai     --correction $R/hesai_correction_ptc.bin --from-ns 1795594952000000000 --to-ns 1795595045000000000
target/release/rig-dump $S livox_points /tmp/rig_dump/livox     --from-ns 1795594952000000000 --to-ns 1795595045000000000
target/release/rig-dump $S hesai        /tmp/rig_dump/hesai_seq --correction $R/hesai_correction_ptc.bin --from-ns 1795595128000000000 --to-ns 1795595150500000000
# 3. compare (exit 0 only on PASS)
cd ..
python3 tools/oracle/compare.py /tmp/rig_dump/hesai     fixtures/raw/hesai_ros.npz     --kind hesai
python3 tools/oracle/compare.py /tmp/rig_dump/hesai_seq fixtures/raw/seq/hesai_ros.npz --kind hesai
python3 tools/oracle/compare.py /tmp/rig_dump/livox     fixtures/raw/livox_ros.npz     --kind livox
rm -rf /tmp/rig_oracle /tmp/rig_dump
```

`rig-dump <session_dir> <stream> <out_dir> [--correction <csv|ptc.bin>] [--from-ns N] [--to-ns N]` accepts a plain CSV or a PTC `.bin` (the `0x47 0x74` header is stripped). Frames come from the session index. Output: `stamp_ns` (u64), `offsets` (i64), `x y z intensity` (float32), same names as `dump_ros.py`. The Hesai stream is required to have `--correction`.

`compare.py` matches each ROS frame to our frame with the nearest stamp (`--match-ms`, default 50 Hesai / 5 Livox), builds a `cKDTree` on the ROS points (all-zero rows dropped; the Hesai driver publishes an organized 144000-point cloud padded with zeros), and queries ours. Defaults: `--tol-mm` 2 (Hesai) / 1 (Livox), `--every 1` (no subsample; each run takes under 25 s).

## Criteria

| Kind | Frames matched | Points within tolerance | Point count |
|---|---|---|---|
| Hesai, Hesai seq (1266 B) | >= 98% | >= 99.9% within 2 mm | pooled within 0.5% |
| Livox | >= 99% | >= 99.99% within 1 mm | informational |

"Within tolerance" is pooled over all points of all tested frames; the per-frame median and minimum are printed too.

### Truncated ROS frames (`--min-fill`)

A ROS frame whose raw size (zeros included) is under 95% of the median raw size is a truncated driver frame, not a decoder difference: it is excluded from the point statistics, but still counted as matched, and printed with its strict numbers. `--min-fill 0` is fully strict. In the main window this affects exactly two of 550 frames, both at the 35 s gap where UDP Sequence was toggled and the driver rejected packets (see `tools/fixture/capture.md`):

* ROS frame 498: 126400 of 144000 raw points (lost packets). All of its points are in ours (ROS to ours within 2 mm: 100%), ours has the extra ones.
* ROS frame 499: 43600 raw points, the first frame after the driver restart. 99.1% of its points are in ours; 354 are 4 mm to 80 cm off, scattered over the azimuth.

With `--min-fill 0` the Hesai main window reports FAIL (99.858% within 2 mm, count ratio 1.0014, per-frame minimum 35%) for these two frames only.

## Results (golden capture of 2026-11-25)

| Comparison | Frames matched | Within tol, pooled | Within tol, per frame (median / min) | 99.9th pct distance (max over frames) | Count ratio (pooled) | Verdict |
|---|---|---|---|---|---|---|
| HESAI (1262 B, 548 full frames, 2 truncated excluded) | 550/550 | 61 770 077 / 61 770 077 = 100% (2 mm) | 100% / 100% | 0.057 mm | 1.00000 | PASS |
| HESAI_SEQ (1266 B, 201 frames) | 201/201 | 22 742 116 / 22 742 116 = 100% (2 mm) | 100% / 100% | 0.057 mm | 1.00000 | PASS |
| LIVOX (901 frames) | 901/901 | 14 070 929 / 14 070 929 = 100% (1 mm) | 100% / 100% | 0.004 mm | 1.00000 | PASS |

Frame stamps agree to within 120 ns (the ROS stamp is a float64 seconds value), so our frame split is the SDK's. The 0.057 mm residual is the SDK's 1/25600 degree trig table.
