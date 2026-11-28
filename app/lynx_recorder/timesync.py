"""Clock alignment between sensors (design.md section 13, Timing).

`min_delay_fit`: device clock to host clock from `host_rx` stamps that carry random positive delay (USB, scheduler).
`gyro_offset`: time offset between two IMUs from the rotation they both feel (|gyro| does not depend on the mounting).
Both clocks are kept as recorded; the results are stored beside the data and applied at replay.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linprog
from scipy.signal import correlate, correlation_lags

MIN_OVERLAP_S = 5.0
MIN_GYRO_STD = 0.05  # rad/s: below this |gyro| is mostly sensor noise and the correlation peak means nothing
GRID_HZ = 1000.0


@dataclass(frozen=True)
class ClockFit:
    """host = device + offset_ns + (device - t0_ns) * drift_ppm * 1e-6, the lower envelope of the data.

    So `offset_ns` includes the smallest delay actually seen (typically well under a millisecond with a few hundred samples).
    `residual_ns` is the median delay above that line: the typical jitter that was removed.
    """
    t0_ns: int
    offset_ns: float
    drift_ppm: float
    residual_ns: float

    def to_host(self, device_ns):
        d = np.asarray(device_ns, dtype=np.int64)  # int64: epoch nanoseconds do not fit a float's 53 bits
        out = d + np.rint(self.offset_ns + (d - self.t0_ns) * (self.drift_ppm * 1e-6)).astype(np.int64)
        return int(out) if out.ndim == 0 else out


def min_delay_fit(device_ns, host_ns):
    """Fit host = device * (1 + drift) + offset + delay, delay >= 0, by the line under all points of (device, host - device).

    The line minimising the summed gap to the points while staying below every one (a 2-variable linear program,
    HiGHS) is the lower convex hull edge nearest the data. A delay only ever pushes a point up, so long-tailed delays
    (spikes, scheduler stalls) cannot drag the fit the way least squares would. Returns a `ClockFit`.
    """
    d = np.asarray(device_ns, dtype=np.int64)
    h = np.asarray(host_ns, dtype=np.int64)
    if d.shape != h.shape or d.ndim != 1:
        raise ValueError('device and host timestamps must be 1-D arrays of the same length')
    if len(d) < 2:
        raise ValueError('need at least 2 timestamp pairs to fit a clock')
    o = np.argsort(d, kind='stable')
    d, h = d[o], h[o]
    x = (d - d[0]) / 1e9  # seconds of device time since the first sample
    span = float(x[-1])
    if span <= 0:
        raise ValueError('the device timestamps do not advance, so no clock drift can be fitted')
    gap0 = int(h[0] - d[0])
    y = ((h - d) - gap0) / 1e6  # ms, relative to the first sample: keeps the LP well scaled
    u = x / span  # 0..1
    # minimise sum(y - a - b u) == maximise N a + b sum(u), subject to a + b u_i <= y_i
    r = linprog([-len(u), -u.sum()], A_ub=np.column_stack([np.ones_like(u), u]), b_ub=y,
                bounds=[(None, None)] * 2, method='highs')
    if not r.success:
        raise ValueError(f'clock fit failed: {r.message}')
    a, b = r.x
    return ClockFit(t0_ns=int(d[0]), offset_ns=gap0 + a * 1e6, drift_ppm=b / span * 1e3,
                    residual_ns=float(np.median(y - a - b * u)) * 1e6)


def _magnitude_on_grid(t_ns, gyro, t0, n):
    g = np.asarray(gyro, dtype=float)
    t = (np.asarray(t_ns, dtype=np.int64) - t0) / 1e9
    return np.interp(np.arange(n) / GRID_HZ, t, np.linalg.norm(g, axis=1))


def gyro_offset(t_a_ns, gyro_a, t_b_ns, gyro_b, max_lag_s=0.2):
    """(lag_s, corr): the time shift that lines sensor B's gyro up with sensor A's.

    Sign: **lag is added to B's timestamps**, `t_b + lag` is on A's clock (B reads `lag` seconds early when lag > 0);
    equivalently b(t) = a(t + lag). Gyros are Nx3 in rad/s; any consistent unit works, only the shape of |w| matters
    (the 0.05 threshold assumes rad/s).

    |w| of each is resampled linearly onto a common 1 kHz grid over the overlap, centred and normalised, and
    cross-correlated within +-max_lag_s (peak refined by a parabola through its neighbours, so sub-millisecond).
    `corr` is the Pearson-style correlation at the peak (about 1 for a perfect match, near 0 for unrelated data).
    A peak on the edge of the window (|lag| == max_lag_s) means the true offset is probably larger: widen it.
    Raises ValueError when the overlap is under 5 s or there was too little rotation to correlate.
    """
    t_a = np.asarray(t_a_ns, dtype=np.int64)
    t_b = np.asarray(t_b_ns, dtype=np.int64)
    if len(t_a) < 2 or len(t_b) < 2:
        raise ValueError('need gyro samples from both sensors')
    lo, hi = max(t_a[0], t_b[0]), min(t_a[-1], t_b[-1])
    if (hi - lo) / 1e9 < MIN_OVERLAP_S:
        raise ValueError(f'the two gyro recordings overlap for only {max(hi - lo, 0) / 1e9:.1f} s; '
                         f'record at least {MIN_OVERLAP_S:g} s with both running while rotating the rig')
    n = int((hi - lo) / 1e9 * GRID_HZ)
    a = _magnitude_on_grid(t_a, gyro_a, lo, n)
    b = _magnitude_on_grid(t_b, gyro_b, lo, n)
    for name, s in (('first', a), ('second', b)):
        if s.std() < MIN_GYRO_STD:
            raise ValueError(f'the {name} gyro barely moved (|w| varies by {s.std():.3f} rad/s); '
                             'rotate the rig by hand in all directions for a few seconds and try again')
    a = (a - a.mean()) / a.std()
    b = (b - b.mean()) / b.std()
    c = correlate(a, b, mode='full', method='fft')  # c[k] = sum_n a[n + k] b[n]
    lags = correlation_lags(n, n, mode='full')
    m = int(round(max_lag_s * GRID_HZ))
    keep = np.abs(lags) <= m
    c, lags = c[keep] / (n - np.abs(lags[keep])), lags[keep]  # unbiased: fewer samples overlap at large lags
    i = int(np.argmax(c))
    frac = 0.0
    if 0 < i < len(c) - 1:
        den = c[i - 1] - 2 * c[i] + c[i + 1]
        if den < 0:
            frac = 0.5 * (c[i - 1] - c[i + 1]) / den
    return float((lags[i] + frac) / GRID_HZ), float(c[i])
