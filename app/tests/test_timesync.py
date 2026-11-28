import numpy as np
import pytest

from lynx_recorder import timesync


def rates(t, rng, f_lo=0.3, f_hi=8.0, k=12):
    """Band-limited random rotation rate (rad/s), Nx3, from random sinusoids; t in seconds."""
    out = np.zeros((len(t), 3))
    for ax in range(3):
        for _ in range(k):
            f, ph, amp = rng.uniform(f_lo, f_hi), rng.uniform(0, 2 * np.pi), rng.uniform(0.1, 0.5)
            out[:, ax] += amp * np.sin(2 * np.pi * f * t + ph)
    return out


def sensor(rng, true_s, f_hz, shift_s, jitter_s=0.5e-3, noise=0.01, signal_seed=7):
    """Samples at f_hz of the shared motion; the sensor's timestamps read `true - shift`: lag to add to them is +shift."""
    t = np.arange(0, true_s, 1 / f_hz)
    stamps = ((t - shift_s + rng.uniform(-jitter_s, jitter_s, len(t))) * 1e9).astype(np.int64) + 10_000_000_000  # jittered stamps
    return stamps, rates(t, np.random.default_rng(signal_seed)) + rng.normal(0, noise, (len(t), 3))


@pytest.mark.parametrize('shift', [0.0373, -0.0373, 0.1521, 0.0])
def test_gyro_offset_recovers_lag(shift):
    rng = np.random.default_rng(1)
    ta, ga = sensor(rng, 40, 200, 0.0)
    tb, gb = sensor(rng, 40, 400, shift)
    lag, corr = timesync.gyro_offset(ta, ga, tb, gb)
    assert abs(lag - shift) < 0.5e-3, (lag, shift)
    assert corr > 0.9


def test_gyro_offset_sign_adding_lag_to_b_aligns_with_a():
    rng = np.random.default_rng(2)
    ta, ga = sensor(rng, 30, 200, 0.0)
    tb, gb = sensor(rng, 30, 200, 0.05)  # B reads 50 ms early
    lag, _ = timesync.gyro_offset(ta, ga, tb, gb)
    assert lag > 0.045
    # after shifting B's stamps by +lag the offset is gone
    lag2, _ = timesync.gyro_offset(ta, ga, tb + int(lag * 1e9), gb)
    assert abs(lag2) < 0.5e-3


def test_gyro_offset_weak_motion_raises():
    rng = np.random.default_rng(3)
    ta, ga = sensor(rng, 20, 200, 0.0)
    tb = ta.copy()
    gb = rng.normal(0, 0.003, (len(tb), 3))
    with pytest.raises(ValueError, match='barely moved'):
        timesync.gyro_offset(ta, ga, tb, gb)


def test_gyro_offset_short_overlap_raises():
    rng = np.random.default_rng(4)
    ta, ga = sensor(rng, 4, 200, 0.0)
    with pytest.raises(ValueError, match='overlap for only'):
        timesync.gyro_offset(ta, ga, ta, ga)


def clock_data(rng, n=6000, rate_hz=100, drift_ppm=30.0, offset_s=1.234, t_start_ns=5_000_000_000):
    dev = t_start_ns + (np.arange(n) * (1e9 / rate_hz)).astype(np.int64)
    delay = rng.exponential(2e6, n) + (rng.random(n) < 0.01) * 50e6  # exponential mean 2 ms, rare 50 ms spikes
    truth = dev + offset_s * 1e9 + (dev * drift_ppm * 1e-6)
    return dev, np.rint(truth + delay).astype(np.int64), truth


def test_min_delay_fit_offset_and_drift():
    rng = np.random.default_rng(5)
    dev, host, truth = clock_data(rng)
    fit = timesync.min_delay_fit(dev, host)
    assert abs(fit.drift_ppm - 30.0) < 2.0, fit.drift_ppm
    pred = fit.to_host(dev)
    assert abs(pred[0] - truth[0]) < 0.2e6 and abs(np.mean(pred - truth)) < 0.2e6  # within 0.2 ms
    assert abs(fit.offset_ns - (truth[0] - dev[0])) < 0.2e6
    assert 0.5e6 < fit.residual_ns < 3e6  # typical delay removed ~ median of the exponential (1.4 ms)
    assert isinstance(fit.to_host(int(dev[0])), int)


def test_min_delay_fit_beats_least_squares_on_spikes():
    rng = np.random.default_rng(6)
    dev, host, truth = clock_data(rng, n=2000, rate_hz=50)
    err = np.mean(timesync.min_delay_fit(dev, host).to_host(dev) - truth)
    ls = np.polyfit((dev - dev[0]) / 1e9, host - dev, 1)
    ls_err = np.mean(np.polyval(ls, (dev - dev[0]) / 1e9) - (truth - dev))
    assert abs(err) < abs(ls_err) / 3


def test_min_delay_fit_validates():
    with pytest.raises(ValueError):
        timesync.min_delay_fit([1], [1])
    with pytest.raises(ValueError):
        timesync.min_delay_fit([5, 5, 5], [1, 2, 3])
