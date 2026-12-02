"""Latest ZED left image in shared memory, and where a capture process writes its status. numpy only, no pyzed.

`/dev/shm/lynx-zed-<serial>`: a 64-byte header, then one BGR uint8 image (row-major, w*h*channels bytes).
Header, little-endian: magic b'LZED', u32 version, u64 seq, u32 w, u32 h, u32 channels, u32 reserved,
u64 image_ts_ns, zero padding to 64. Seqlock: the writer makes seq odd, writes the image and header fields,
then makes seq even; a reader copies and accepts the copy only if seq was even and unchanged across it.
The file is sized for the largest image up front, so readers never need to remap.

`/dev/shm/lynx-zed-<serial>-depth`: the same layout with `reserved` = 1 (DEPTH): the BGR image, then a float32 depth map
in metres of the same w*h (NaN / inf where the SDK has none). Published only while depth is asked for (`want_depth`).
`/dev/shm/lynx-zed-<serial>-snap`: the same, one frame at the camera's full resolution, written when the UI asks for a
snapshot (`want_snapshot`; lynx-zed removes the request file once the frame is there).

`/dev/shm/lynx-zed-<serial>-imu`: a ring of the newest IMU samples for live plots (the status JSON is 2 Hz). Header
(64 bytes): magic b'LZIR', u32 version, u64 count (records ever written), u32 capacity, u32 record size; then
`capacity` IMU_REC records, record n in slot n % capacity. The writer fills a record, then stores count; a reader
copies, re-reads count and keeps only records the writer cannot have reached meanwhile.
"""
import json
import mmap
import os
import struct
import time

import numpy as np

MAGIC = b'LZED'
VERSION = 1
HEADER = 64
_HDR = struct.Struct('<4sIQIIIIQ')  # magic, version, seq, w, h, channels, reserved, image_ts_ns
_SEQ = struct.Struct('<Q')
_SEQ_OFF = 8
DEPTH = 1  # header `reserved`: a float32 depth map follows the image


def shm_path(serial):
    return f'/dev/shm/lynx-zed-{serial}'


def depth_path(serial):
    return f'/dev/shm/lynx-zed-{serial}-depth'


def imu_path(serial):
    return f'/dev/shm/lynx-zed-{serial}-imu'


def snap_path(serial):
    return f'/dev/shm/lynx-zed-{serial}-snap'


def snap_flag(serial):
    return f'/dev/shm/lynx-zed-{serial}.snap'


def depth_flag(serial):
    """While this file is fresh (touched within DEPTH_FRESH_S) the capture process computes and publishes depth, with the
    settings (zed.depth.capture_params) the file holds as JSON (empty or unreadable: the defaults)."""
    return f'/dev/shm/lynx-zed-{serial}.depth'


DEPTH_FRESH_S = 5.0  # the UI touches the flag every status tick: a crashed UI stops the GPU work within this


def _flag(p, obj):
    """Write `obj` as JSON to flag file `p` (refreshing it), or remove it when `obj` is None."""
    if obj is not None:
        tmp = f'{p}.{os.getpid()}.tmp'
        with open(tmp, 'w') as f:
            json.dump(obj, f)
        os.replace(tmp, p)  # a reader never sees half a file
    else:
        try:
            os.unlink(p)
        except FileNotFoundError:
            pass


def _fresh(p, now=None):
    try:
        return (time.time() if now is None else now) - os.stat(p).st_mtime < DEPTH_FRESH_S
    except OSError:
        return False


def want_depth(serial, on, params=None):
    """Ask for depth with `params` (a JSON-able dict; refreshes the flag, a heartbeat: call it again at least every
    DEPTH_FRESH_S) or stop asking."""
    _flag(depth_flag(serial), (params or {}) if on else None)


def depth_wanted(serial, now=None):
    return _fresh(depth_flag(serial), now)


VIEWS = ('left', 'right', 'sbs')  # the Cameras viewer's VIEW: left (the preview), right, left + right side by side
MEASURES = ('depth', 'confidence', 'normals')  # its MEASURE: depth (the depth preview) or an SDK image of the same grab


def view_flag(serial):
    """Heartbeat flag (like depth_flag) holding {'view', 'measure'} while the UI shows more than LEFT and DEPTH."""
    return f'/dev/shm/lynx-zed-{serial}.view'


def view_path(serial):
    """The RIGHT or SIDE_BY_SIDE image at the preview's height, while asked for."""
    return f'/dev/shm/lynx-zed-{serial}-view'


def measure_path(serial):
    """The CONFIDENCE or NORMALS image at the depth preview's size, on the depth grabs, while asked for."""
    return f'/dev/shm/lynx-zed-{serial}-measure'


def want_view(serial, view='left', measure='depth'):
    """Ask for the extra images `view` / `measure` need (a heartbeat, as want_depth); left + depth asks for nothing."""
    _flag(view_flag(serial), None if (view, measure) == ('left', 'depth') else {'view': view, 'measure': measure})


def view_request(serial, now=None):
    """(view, measure) the UI asks for; ('left', 'depth') without a fresh, valid flag."""
    if _fresh(view_flag(serial), now):
        try:
            with open(view_flag(serial)) as f:
                d = json.load(f)
            if isinstance(d, dict) and d.get('view') in VIEWS and d.get('measure') in MEASURES:
                return d['view'], d['measure']
        except (OSError, ValueError):
            pass
    return 'left', 'depth'


def depth_request(serial, now=None):
    """The settings dict depth is asked for with, or None when it is not asked for (no flag, or a stale one)."""
    if not depth_wanted(serial, now):
        return None
    try:
        with open(depth_flag(serial)) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return {}
    return d if isinstance(d, dict) else {}


def want_snapshot(serial):
    """Ask lynx-zed for one full-resolution depth frame in snap_path (it removes snap_flag when done)."""
    with open(snap_flag(serial), 'a'):
        pass


def full_res_flag(serial):
    """While this file exists the capture process publishes full-resolution images (calibration)."""
    return f'/dev/shm/lynx-zed-{serial}.full'


def status_path(serial):
    """The capture process's status JSON: in the user's runtime dir, findable by serial alone."""
    run = f'/run/user/{os.getuid()}'
    return os.path.join(run if os.path.isdir(run) else '/tmp', f'lynx-zed-{serial}.json')


class ShmWriter:
    """Single writer. `max_bytes` is the largest image (w*h*channels) ever published."""

    def __init__(self, path, max_bytes):
        self.path = path
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            os.ftruncate(fd, HEADER + max_bytes)
            self.mm = mmap.mmap(fd, HEADER + max_bytes)
        finally:
            os.close(fd)
        self.seq = 0
        self.mm[:HEADER] = bytes(HEADER)
        _HDR.pack_into(self.mm, 0, MAGIC, VERSION, 0, 0, 0, 0, 0, 0)

    def publish(self, img, image_ts_ns, depth=None):
        """`img`: uint8 (h, w, channels); `depth`: float32 (h, w) metres, stored after the image (format DEPTH)."""
        h, w, c = img.shape
        n = h * w * c
        if HEADER + n + (0 if depth is None else h * w * 4) > len(self.mm):
            raise ValueError(f'image {w}x{h}x{c} larger than the shared memory file')
        self.seq += 1
        _SEQ.pack_into(self.mm, _SEQ_OFF, self.seq)  # odd: writing
        np.frombuffer(self.mm, np.uint8, n, HEADER)[:] = np.ascontiguousarray(img, np.uint8).reshape(-1)
        if depth is not None:
            np.frombuffer(self.mm, np.float32, h * w, HEADER + n)[:] = np.asarray(depth, np.float32).reshape(-1)
        _HDR.pack_into(self.mm, 0, MAGIC, VERSION, self.seq, w, h, c, 0 if depth is None else DEPTH, image_ts_ns)
        self.seq += 1
        _SEQ.pack_into(self.mm, _SEQ_OFF, self.seq)  # even: consistent

    def close(self, unlink=True):
        self.mm.close()
        if unlink:
            try:
                os.unlink(self.path)
            except FileNotFoundError:
                pass


_maps = {}  # path -> (inode, mmap): readers poll at UI rate, so keep the mapping


def _map(path):
    st = os.stat(path)
    m = _maps.get(path)
    if m and m[0] == st.st_ino and len(m[1]) == st.st_size:
        return m[1]
    with open(path, 'rb') as f:
        mm = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
    _maps[path] = (st.st_ino, mm)
    return mm


def read(path, tries=5, depth=False):
    """(img BGR uint8 (h, w, c) copy, image_ts_ns, seq) or None if absent, empty or never consistent.
    `depth`: (img, depth float32 (h, w) metres, image_ts_ns, seq), None unless the file carries depth."""
    try:
        mm = _map(path)
    except (OSError, ValueError):
        return None
    if len(mm) < HEADER:
        return None
    for _ in range(tries):
        magic, ver, seq, w, h, c, fmt, ts = _HDR.unpack_from(mm, 0)
        if magic != MAGIC or ver != VERSION or seq == 0 or (depth and fmt != DEPTH):
            return None
        n = w * h * c
        if seq & 1 or HEADER + n + (w * h * 4 if depth else 0) > len(mm):
            continue
        img = np.frombuffer(mm, np.uint8, n, HEADER).reshape(h, w, c).copy()
        d = np.frombuffer(mm, np.float32, w * h, HEADER + n).reshape(h, w).copy() if depth else None
        if _SEQ.unpack_from(mm, _SEQ_OFF)[0] == seq:
            return (img, d, ts, seq) if depth else (img, ts, seq)
    return None


def latest(serial):
    """Latest left image of camera `serial`: (img, image_ts_ns, seq) or None."""
    return read(shm_path(serial))


def latest_depth(serial):
    """Latest depth preview of camera `serial`: (img BGR, depth metres, image_ts_ns, seq) or None."""
    return read(depth_path(serial), depth=True)


# ---------------------------------------------------------------- IMU ring
RING_MAGIC, RING_VERSION = b'LZIR', 1
_RING = struct.Struct('<4sIQII')  # magic, version, count, capacity, record size
_COUNT = struct.Struct('<Q')
IMU_REC = np.dtype([('t_ns', '<u8'), ('acc', '<f4', 3), ('gyro', '<f4', 3), ('quat', '<f4', 4), ('mag', '<f4', 3),
                    ('baro_hpa', '<f4'), ('temp_c', '<f4')])
"""One ZED IMU sample: image-clock ns, accel m/s^2 and gyro rad/s (camera frame), the SDK's orientation (x, y, z, w), and
the newest magnetometer (calibrated uT), barometer (hPa) and IMU temperature (C) at that time (NaN when not available)."""
RING_CAP = 32768  # 400 Hz: about 80 s


class ImuRingWriter:
    def __init__(self, path, capacity=RING_CAP):
        self.path, self.cap, self.count = path, capacity, 0
        size = HEADER + capacity * IMU_REC.itemsize
        fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            os.ftruncate(fd, size)
            self.mm = mmap.mmap(fd, size)
        finally:
            os.close(fd)
        self.recs = np.ndarray(capacity, IMU_REC, self.mm, HEADER)
        _RING.pack_into(self.mm, 0, RING_MAGIC, RING_VERSION, 0, capacity, IMU_REC.itemsize)

    def push(self, t_ns, acc, gyro, quat, mag, baro_hpa, temp_c):
        self.recs[self.count % self.cap] = (t_ns, acc, gyro, quat, mag, baro_hpa, temp_c)
        self.count += 1
        _COUNT.pack_into(self.mm, 8, self.count)

    def close(self, unlink=True):
        del self.recs
        self.mm.close()
        if unlink:
            try:
                os.unlink(self.path)
            except FileNotFoundError:
                pass


def read_ring(path, since=0):
    """(records IMU_REC (n,) copy, next `since`): the records written since record number `since` that are still in the
    ring (all it holds if `since` is older), oldest first. A ring that restarted (count < since) is read from its start.
    None if absent or not a ring."""
    try:
        mm = _map(path)
    except (OSError, ValueError):
        return None
    if len(mm) < HEADER:
        return None
    magic, ver, count, cap, size = _RING.unpack_from(mm, 0)
    if magic != RING_MAGIC or ver != RING_VERSION or size != IMU_REC.itemsize or HEADER + cap * size > len(mm) or not cap:
        return None
    if since > count:
        since = 0
    lo = max(since, count - cap)
    idx = np.arange(lo, count)
    recs = np.ndarray(cap, IMU_REC, mm, HEADER)[idx % cap].copy()
    after = _COUNT.unpack_from(mm, 8)[0]
    return recs[idx > after - cap], count  # records at or before `after - cap` may have been overwritten meanwhile
