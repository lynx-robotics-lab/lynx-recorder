#!/usr/bin/env python3
"""Dump decoded clouds from the vendor ROS drivers as an oracle for rig-proto.

Usage: dump_ros.py <out_dir> [seconds=60]
Writes <out_dir>/hesai_ros.npz and livox_ros.npz with arrays:
  stamp_ns[N] (header stamp), offsets[N+1] (frame i = points offsets[i]:offsets[i+1]),
  x, y, z, intensity (float32), ring_or_tag (uint16), t_ns (uint64 per-point time, 0 if absent)
Needs the ROS 2 env sourced and FASTRTPS_DEFAULT_PROFILES_FILE pointing at fastdds_big.xml."""
import sys, time
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2

TOPICS = {'hesai': ('/lidar_points', 'ring'), 'livox': ('/livox/lidar', 'tag')}


class Dump(Node):
    def __init__(self):
        super().__init__('rig_fixture_dump')
        self.frames = {k: [] for k in TOPICS}
        for k, (topic, ring) in TOPICS.items():
            self.create_subscription(PointCloud2, topic, lambda m, k=k, ring=ring: self.cb(k, ring, m), qos_profile_sensor_data)

    def cb(self, k, ring, m):
        names = [f.name for f in m.fields]
        want = ['x', 'y', 'z', 'intensity'] + ([ring] if ring in names else []) + (['timestamp'] if 'timestamp' in names else [])
        a = pc2.read_points(m, field_names=want, skip_nans=False)
        self.frames[k].append((m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec, a, ring in names, 'timestamp' in names, ring))


def save(path, frames):
    stamps, offs, cols = [], [0], {c: [] for c in ('x', 'y', 'z', 'intensity', 'ring_or_tag', 't_ns')}
    for st, a, has_ring, has_t, ring in frames:
        stamps.append(st); n = len(a); offs.append(offs[-1] + n)
        for c in ('x', 'y', 'z', 'intensity'): cols[c].append(np.asarray(a[c], np.float32))
        cols['ring_or_tag'].append(np.asarray(a[ring], np.uint16) if has_ring else np.zeros(n, np.uint16))
        if has_t:
            t = np.asarray(a['timestamp'], np.float64)
            t = t * 1e9 if t.size and t.max() < 1e12 else t  # Hesai publishes seconds (float64), Livox ns
            cols['t_ns'].append(t.astype(np.uint64))
        else:
            cols['t_ns'].append(np.zeros(n, np.uint64))
    np.savez_compressed(path, stamp_ns=np.array(stamps, np.uint64), offsets=np.array(offs, np.int64),
                        **{c: (np.concatenate(v) if v else np.zeros(0)) for c, v in cols.items()})


def main():
    out, secs = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
    rclpy.init(); n = Dump(); end = time.time() + secs
    while time.time() < end: rclpy.spin_once(n, timeout_sec=0.1)
    for k in TOPICS:
        save(f'{out}/{k}_ros.npz', n.frames[k]); print(k, len(n.frames[k]), 'frames')


if __name__ == '__main__':
    main()
