"""Latest ZED left image in shared memory, and where a capture process writes its status. numpy only, no pyzed.

`/dev/shm/lynx-zed-<serial>`: a 64-byte header, then one BGR uint8 image (row-major, w*h*channels bytes).
Header, little-endian: magic b'LZED', u32 version, u64 seq, u32 w, u32 h, u32 channels, u32 reserved,
u64 image_ts_ns, zero padding to 64. Seqlock: the writer makes seq odd, writes the image and header fields,
then makes seq even; a reader copies and accepts the copy only if seq was even and unchanged across it.
The file is sized for the largest image up front, so readers never need to remap.
"""
import mmap
import os
import struct

import numpy as np

MAGIC = b'LZED'
VERSION = 1
HEADER = 64
_HDR = struct.Struct('<4sIQIIIIQ')  # magic, version, seq, w, h, channels, reserved, image_ts_ns
_SEQ = struct.Struct('<Q')
_SEQ_OFF = 8


def shm_path(serial):
    return f'/dev/shm/lynx-zed-{serial}'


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

    def publish(self, img, image_ts_ns):
        """`img`: uint8 (h, w, channels)."""
        h, w, c = img.shape
        n = h * w * c
        if HEADER + n > len(self.mm):
            raise ValueError(f'image {w}x{h}x{c} larger than the shared memory file')
        self.seq += 1
        _SEQ.pack_into(self.mm, _SEQ_OFF, self.seq)  # odd: writing
        np.frombuffer(self.mm, np.uint8, n, HEADER)[:] = np.ascontiguousarray(img, np.uint8).reshape(-1)
        _HDR.pack_into(self.mm, 0, MAGIC, VERSION, self.seq, w, h, c, 0, image_ts_ns)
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


def read(path, tries=5):
    """(img BGR uint8 (h, w, c) copy, image_ts_ns, seq) or None if absent, empty or never consistent."""
    try:
        mm = _map(path)
    except (OSError, ValueError):
        return None
    if len(mm) < HEADER:
        return None
    for _ in range(tries):
        magic, ver, seq, w, h, c, _r, ts = _HDR.unpack_from(mm, 0)
        if magic != MAGIC or ver != VERSION or seq == 0:
            return None
        if seq & 1 or HEADER + w * h * c > len(mm):
            continue
        img = np.frombuffer(mm, np.uint8, w * h * c, HEADER).reshape(h, w, c).copy()
        if _SEQ.unpack_from(mm, _SEQ_OFF)[0] == seq:
            return img, ts, seq
    return None


def latest(serial):
    """Latest left image of camera `serial`: (img, image_ts_ns, seq) or None."""
    return read(shm_path(serial))
