"""Depth preview settings and the arithmetic on a depth map, shared by the UI and lynx-zed (stdlib + numpy only: lynx-zed
runs on the system python3 the ZED SDK installs into).

A camera's settings are one flat dict (DEFAULTS). The UI saves it per serial and sends the capture part (`capture_params`)
to lynx-zed inside the depth heartbeat flag (shm.want_depth). lynx-zed opens the camera with `init_params` (changing any of
them re-opens the camera) and sets `runtime_params` on every grab (live). The rest (colour range, cloud colour, point size,
density) only changes how the UI draws.

Depth maps are float32 metres, NaN / inf / <= 0 where the SDK has no depth. Camera frame: ZED left rectified, x right,
y down, z forward (metres).
"""
import math

import numpy as np

MODES = ('PERFORMANCE', 'QUALITY', 'ULTRA', 'NEURAL_LIGHT', 'NEURAL', 'NEURAL_PLUS')  # sl.DEPTH_MODE names offered
MODE_LABELS = {'PERFORMANCE': 'PERFORMANCE', 'QUALITY': 'QUALITY', 'ULTRA': 'ULTRA', 'NEURAL_LIGHT': 'NEURAL LIGHT',
               'NEURAL': 'NEURAL', 'NEURAL_PLUS': 'NEURAL PLUS'}
AI_MODEL = {'NEURAL_LIGHT': 'NEURAL_LIGHT_DEPTH', 'NEURAL': 'NEURAL_DEPTH', 'NEURAL_PLUS': 'NEURAL_PLUS_DEPTH'}  # sl.AI_MODELS
CLOUD_COLOURS = ('rgb', 'depth', 'height')
DENSITY = (1, 2, 4)  # cloud decimation: every pixel, every 2nd, every 4th (each way)

DEFAULTS = {
    # lynx-zed, re-open (sl.InitParameters); 0 m = the SDK's own limit
    'mode': 'NEURAL_LIGHT', 'min_m': 0.0, 'max_m': 0.0, 'stabilization': 30,
    # lynx-zed, live (sl.RuntimeParameters); the SDK 5.5 defaults
    'confidence': 95, 'texture_confidence': 100, 'fill': False,
    # UI only
    'cmap_auto': True, 'cmap_min': 0.5, 'cmap_max': 10.0, 'cloud_colour': 'rgb', 'point_size': 2.0, 'density': 1,
}
INIT_KEYS = ('mode', 'min_m', 'max_m', 'stabilization')
RUNTIME_KEYS = ('confidence', 'texture_confidence', 'fill')

# name -> overrides of DEFAULTS; Dense falls back to the best mode that opens (see `preset`). Fast and Balanced keep the
# SDK's confidence 95: measured on two ZED 2i (SDK 5.5), confidence 50 left 1-37 % of the pixels in the NEURAL modes.
PRESETS = {
    'fast': {'mode': 'NEURAL_LIGHT', 'confidence': 95, 'fill': False},
    'balanced': {'mode': 'NEURAL', 'confidence': 95, 'fill': False},
    'dense': {'mode': 'NEURAL_PLUS', 'confidence': 100, 'fill': True},
}
BEST_FIRST = ('NEURAL_PLUS', 'NEURAL', 'NEURAL_LIGHT', 'ULTRA', 'QUALITY', 'PERFORMANCE')


def _num(v, lo, hi, default, kind=float):
    try:
        v = kind(v)
    except (TypeError, ValueError):
        return default
    if isinstance(v, float) and not math.isfinite(v):
        return default
    return min(hi, max(lo, v))


def normalize(d):
    """`d` (anything, e.g. JSON from a file) as a complete, clamped settings dict: unknown keys dropped, bad values defaulted."""
    d = d if isinstance(d, dict) else {}
    D = DEFAULTS
    out = {
        'mode': d.get('mode') if d.get('mode') in MODES else D['mode'],
        'min_m': _num(d.get('min_m'), 0.0, 20.0, D['min_m']),
        'max_m': _num(d.get('max_m'), 0.0, 40.0, D['max_m']),
        'stabilization': _num(d.get('stabilization'), 0, 100, D['stabilization'], int),
        'confidence': _num(d.get('confidence'), 0, 100, D['confidence'], int),
        'texture_confidence': _num(d.get('texture_confidence'), 0, 100, D['texture_confidence'], int),
        'fill': d.get('fill') if isinstance(d.get('fill'), bool) else D['fill'],
        'cmap_auto': d.get('cmap_auto') if isinstance(d.get('cmap_auto'), bool) else D['cmap_auto'],
        'cmap_min': _num(d.get('cmap_min'), 0.0, 100.0, D['cmap_min']),
        'cmap_max': _num(d.get('cmap_max'), 0.1, 100.0, D['cmap_max']),
        'cloud_colour': d.get('cloud_colour') if d.get('cloud_colour') in CLOUD_COLOURS else D['cloud_colour'],
        'point_size': _num(d.get('point_size'), 1.0, 10.0, D['point_size']),
        'density': d.get('density') if d.get('density') in DENSITY else D['density'],
    }
    if out['max_m'] and out['max_m'] <= out['min_m']:
        out['max_m'] = 0.0  # an empty range would give no depth at all: back to the SDK's limit
    if out['cmap_max'] <= out['cmap_min']:
        out['cmap_max'] = out['cmap_min'] + 0.5
    return out


def preset(name, current, available=MODES):
    """`current` with preset `name` applied; a mode that does not open here becomes the best one that does."""
    s = normalize({**current, **PRESETS[name]})
    if s['mode'] not in available:
        s['mode'] = next((m for m in BEST_FIRST if m in available), DEFAULTS['mode'])
    return s


def matches(name, s):
    """`s` is what preset `name` sets (mode aside for Dense, which may have fallen back)."""
    p = PRESETS[name]
    return all(s.get(k) == v for k, v in p.items() if not (name == 'dense' and k == 'mode'))


def capture_params(s):
    """The part of the settings lynx-zed uses (what goes into the heartbeat flag)."""
    s = normalize(s)
    return {k: s[k] for k in INIT_KEYS + RUNTIME_KEYS}


def init_params(s):
    """sl.InitParameters fields for depth (values in the camera's default unit, mm; -1 = the SDK's limit)."""
    s = normalize(s)
    mm = lambda m: m * 1000.0 if m > 0 else -1.0
    return {'depth_mode': s['mode'], 'depth_minimum_distance': mm(s['min_m']),
            'depth_maximum_distance': mm(s['max_m']), 'depth_stabilization': s['stabilization']}


def runtime_params(s):
    """sl.RuntimeParameters fields for depth, applied on every grab without a re-open."""
    s = normalize(s)
    return {'confidence_threshold': s['confidence'], 'texture_confidence_threshold': s['texture_confidence'],
            'enable_fill_mode': s['fill']}


# ------------------------------------------------------------------ depth map arithmetic
def valid(depth):
    return np.isfinite(depth) & (depth > 0)


def stats(depth):
    """(valid fraction 0..1, median of the valid depths in m or None)."""
    ok = valid(depth)
    n = int(ok.sum())
    if not n:
        return 0.0, None
    d = depth[ok]
    return n / depth.size, float(np.median(d[:: max(1, n // 50000)]))


def pick(depth, nx, ny, K, r=1):
    """Camera-frame XYZ (m) under the normalised image position (nx, ny) in [0, 1): the median of the valid depths in the
    (2r+1)^2 patch around that pixel (single pixels are noisy), back-projected through `K` (for depth's size). None if
    the patch has no depth."""
    h, w = depth.shape
    u, v = min(w - 1, max(0, int(nx * w))), min(h - 1, max(0, int(ny * h)))
    patch = depth[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
    ok = patch[valid(patch)]
    if not len(ok):
        return None
    z = float(np.median(ok))
    return ((u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z)


def distance(a, b):
    return math.dist(a, b)


def cloud(depth, bgr, K, step=1):
    """(xyz float32 (N,3) camera frame, rgb uint8 (N,3)) of every `step`-th pixel with depth."""
    h, w = depth.shape
    z = depth[::step, ::step]
    v, u = np.mgrid[0:h:step, 0:w:step]
    ok = valid(z)
    z, u, v = z[ok], u[ok], v[ok]
    xyz = np.column_stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z]).astype(np.float32)
    return xyz, np.ascontiguousarray(bgr[::step, ::step][ok][:, ::-1])


# ------------------------------------------------------------------ PLY
_PLY_ROW = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'), ('green', 'u1'), ('blue', 'u1')])


def write_ply(path, xyz, rgb, comment='ZED left rectified camera frame: x right, y down, z forward, metres'):
    """Binary little-endian PLY of points `xyz` (N,3) with colours `rgb` (N,3) uint8."""
    a = np.empty(len(xyz), _PLY_ROW)
    a['x'], a['y'], a['z'] = (np.asarray(xyz, np.float32)[:, i] for i in range(3))
    a['red'], a['green'], a['blue'] = (np.asarray(rgb, np.uint8)[:, i] for i in range(3))
    head = (f'ply\nformat binary_little_endian 1.0\ncomment {comment}\nelement vertex {len(a)}\n'
            'property float x\nproperty float y\nproperty float z\n'
            'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n')
    with open(path, 'wb') as f:
        f.write(head.encode('ascii'))
        f.write(a.tobytes())


def read_ply(path):
    """(xyz float32 (N,3), rgb uint8 (N,3)) from a PLY written by `write_ply`."""
    with open(path, 'rb') as f:
        data = f.read()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    n = next(int(l.split()[2]) for l in data[:end].decode('ascii').splitlines() if l.startswith('element vertex'))
    a = np.frombuffer(data, _PLY_ROW, n, end)
    return np.column_stack([a['x'], a['y'], a['z']]), np.column_stack([a['red'], a['green'], a['blue']])


def depth_png_mm(depth):
    """uint16 depth in mm for a 16-bit PNG: 0 where there is no depth, clipped at 65.535 m."""
    return np.where(valid(depth), np.clip(np.nan_to_num(depth, posinf=0) * 1000 + 0.5, 0, 65535), 0).astype(np.uint16)

