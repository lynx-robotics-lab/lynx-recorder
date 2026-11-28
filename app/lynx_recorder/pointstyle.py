"""RViz2-style point colouring (PointCloud2 display): colour transformer, gradient, range, size, decay.

Everything here is pure numpy and safe off the GUI thread: `viewport.pack` calls `colorize` in the tap and replay
workers, so the viewport only uploads bytes. One `PointStyle` is shared by every viewport (Live, Replay, Calibrate);
only Flat colour is per sensor (the legend's colours, `Settings.point_color`).
"""
from collections import deque
from dataclasses import asdict, dataclass, fields, replace

import numpy as np

TRANSFORMERS = ('flat', 'intensity', 'axis', 'height')  # 'height' is axis Z, kept as the common shortcut
GRADIENTS = ('rainbow', 'minmax')
AXES = 'XYZ'
DECAY_MAX_POINTS = 2_000_000  # decay never holds more than this many points (32 MB of vertices)


@dataclass(frozen=True)
class PointStyle:
    transformer: str = 'flat'
    axis: int = 2  # 0 X, 1 Y, 2 Z; used by 'axis'
    gradient: str = 'rainbow'
    c_min: tuple = (124, 92, 255)  # 'minmax' gradient colours: readable on both the Black and the White viewport
    c_max: tuple = (255, 208, 138)
    invert: bool = False
    auto: bool = True  # min/max of the cloud (rviz "Autocompute Intensity/Value Bounds")
    i_range: tuple = (0.0, 255.0)  # manual bounds, intensity
    a_range: tuple = (-2.0, 4.0)  # manual bounds, axis / height (metres)
    size: float = 2.0  # px
    decay: float = 0.0  # seconds of past frames kept (Live and Replay); 0 = latest frame only

    @classmethod
    def from_dict(cls, d):
        """Tolerant load: unknown keys, wrong types and out-of-range values fall back to the defaults."""
        base, out = cls(), {}
        for f in fields(cls):
            if not isinstance(d, dict) or f.name not in d:
                continue
            v, dv = d[f.name], getattr(base, f.name)
            try:
                if isinstance(dv, tuple):
                    v = tuple(type(x)(y) for x, y in zip(dv, v))
                    if len(v) != len(dv):
                        continue
                elif isinstance(dv, bool):
                    v = v is True
                else:
                    v = type(dv)(v)
            except (TypeError, ValueError):
                continue
            out[f.name] = v
        s = replace(base, **out)
        if s.transformer not in TRANSFORMERS or s.gradient not in GRADIENTS or s.axis not in (0, 1, 2):
            s = replace(s, **{k: getattr(base, k) for k in ('transformer', 'gradient', 'axis')})
        return replace(s, size=min(max(s.size, 1.0), 20.0), decay=min(max(s.decay, 0.0), 30.0))

    def to_dict(self):
        return asdict(self)


def rainbow(t):
    """rviz's rainbow: t in [0, 1] -> (N, 3) float RGB 0..1; 0 is magenta, then blue, cyan, green, yellow, 1 is red."""
    t = np.clip(np.nan_to_num(np.asarray(t, np.float32), nan=0.0), 0.0, 1.0)
    h = t * 5.0 + 1.0
    i = np.floor(h)
    f = h - i
    f = np.where(i % 2 == 0, 1.0 - f, f)
    n = 1.0 - f
    z, o = np.zeros_like(t), np.ones_like(t)
    r = np.select([i <= 1, i == 2, i == 3, i == 4], [n, z, z, n], o)
    g = np.select([i <= 1, i == 2, i == 3, i == 4], [z, n, o, o], n)
    b = np.select([i <= 1, i == 2, i == 3, i == 4], [o, o, n, z], z)
    return np.stack([r, g, b], -1)


LUT = np.round(rainbow(np.linspace(0, 1, 256)) * 255).astype(np.uint8)


def gradient_rgb(t, style):
    """t in [0, 1] (N,) -> (N, 3) uint8 through the style's gradient, honouring `invert`."""
    t = np.clip(np.nan_to_num(np.asarray(t, np.float32), nan=0.0), 0.0, 1.0)
    if style.invert:
        t = 1.0 - t
    if style.gradient == 'rainbow':
        return LUT[(t * 255 + 0.5).astype(np.uint8)]
    lo, hi = np.asarray(style.c_min, np.float32), np.asarray(style.c_max, np.float32)
    return (lo + (hi - lo) * t[:, None] + 0.5).astype(np.uint8)


def channel(style, xyz, intensity):
    """The scalar each point is coloured by: intensity, or one coordinate. None when the style is Flat."""
    if style.transformer == 'flat':
        return None
    if style.transformer == 'intensity':
        return np.zeros(len(xyz), np.float32) if intensity is None else np.asarray(intensity, np.float32)
    return np.asarray(xyz, np.float32)[:, 2 if style.transformer == 'height' else style.axis]


def bounds(style, chans):
    """(lo, hi) for `chans` (one array per layer): the cloud's own min/max when `auto`, else the manual spin boxes."""
    if not style.auto:
        return style.i_range if style.transformer == 'intensity' else style.a_range
    fin = [c[np.isfinite(c)] for c in chans]
    fin = [c for c in fin if len(c)]
    if not fin:
        return 0.0, 1.0
    return float(min(c.min() for c in fin)), float(max(c.max() for c in fin))


def colorize(style, chans, rng=None):
    """(N, 3) uint8 colours for the scalar `chans` under `style`; `rng` = (lo, hi), default this array's own bounds."""
    lo, hi = bounds(style, [chans]) if rng is None else rng
    return gradient_rgb((np.asarray(chans, np.float32) - lo) / ((hi - lo) or 1.0), style)


class DecayBuffer:
    """Recent frames' packed vertices (per sensor layer), newest last, capped at `cap` points.

    Time is the caller's clock (arrival time for Live, the frame's time for Replay); the window runs back from the
    newest push, so a paused or stalled view keeps what it shows, and a push older than the last one (a seek back) restarts it.
    # ponytail: concatenates on every push (<= 32 MB memcpy at the cap); a ring buffer if decay at 2 M points ever drops frames
    """

    def __init__(self, cap=DECAY_MAX_POINTS):
        self.cap, self.q, self.n, self.last = cap, deque(), 0, {}

    def clear(self):
        self.q.clear()
        self.n, self.last = 0, {}

    def push(self, t, name, arr, fp):
        """Add one layer's vertices unless it is the layer already last pushed (`fp` fingerprints a frame)."""
        if self.q and t < self.q[-1][0]:
            self.clear()
        if self.last.get(name) == fp:
            return
        self.last[name] = fp
        arr = arr[-self.cap:]
        self.q.append((t, arr))
        self.n += len(arr)

    def get(self, window):
        """All vertices pushed within `window` seconds of the newest push, oldest first, at most `cap` points."""
        if not self.q:
            return np.empty(0)
        t1 = self.q[-1][0]
        while self.q and (self.q[0][0] < t1 - window or self.n > self.cap):
            self.n -= len(self.q.popleft()[1])
        return np.concatenate([a for _, a in self.q])
