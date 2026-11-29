"""ZED capture pieces that need no camera or SDK: payloads, shared-memory preview, mode checks, probing."""
import os
import stat

import numpy as np
import pytest

from lynx_recorder.zed import capture as cap
from lynx_recorder.zed import probe, shm


def test_frame_payload_roundtrip():
    b = cap.pack_frame(7, 1_795_000_000_123_456_789, 8000, 61, cap.FLAG_RECORDING | cap.FLAG_GAP)
    assert len(b) == 24
    assert cap.unpack_frame(b) == (7, 1_795_000_000_123_456_789, 8000, 61, 3)


def test_sensor_payload_roundtrip():
    t = 1_795_000_000_000_000_001
    imu = cap.unpack_sensor(cap.pack_imu(t, (0.5, -9.75, 0.25), (0.125, -0.5, 1.0), (0, 0, 0.5, 1)))
    assert imu[:2] == (cap.IMU, t) and imu[2:] == (0.5, -9.75, 0.25, 0.125, -0.5, 1.0, 0, 0, 0.5, 1)
    assert cap.unpack_sensor(cap.pack_mag(t, (1.5, -2, 3))) == (cap.MAG, t, 1.5, -2, 3)
    assert cap.unpack_sensor(cap.pack_baro(t, 1013.25)) == (cap.BARO, t, 1013.25)


def test_shm_roundtrip_and_seqlock(tmp_path):
    p = str(tmp_path / 'lynx-zed-1')
    assert shm.read(p) is None
    w = shm.ShmWriter(p, 64 * 48 * 3)
    assert shm.read(p) is None  # nothing published yet
    img = np.random.default_rng(0).integers(0, 255, (24, 32, 3), np.uint8)
    w.publish(img, 123)
    got, ts, seq = shm.read(p)
    assert np.array_equal(got, img) and ts == 123 and seq == 2
    big = np.zeros((48, 64, 3), np.uint8)
    w.publish(big, 456)  # size changes are fine up to max_bytes
    got, ts, seq = shm.read(p)
    assert got.shape == (48, 64, 3) and (ts, seq) == (456, 4)
    shm._SEQ.pack_into(w.mm, shm._SEQ_OFF, 5)  # a writer mid-update: no torn image comes out
    assert shm.read(p) is None
    with pytest.raises(ValueError):
        w.publish(np.zeros((49, 64, 3), np.uint8), 0)
    w.close()
    assert not os.path.exists(p)


def test_mode_and_link_checks():
    assert cap.check_mode('HD720', 60) is None
    assert cap.check_mode('VGA', 100) is None
    assert 'not a ZED 2i resolution' in cap.check_mode('HD1200', 30)
    assert '15/30 fps' in cap.check_mode('HD1080', 60)
    assert cap.check_link('HD1080', 30, 5000.0) is None
    assert cap.check_link('HD1080', 30, None) is None
    assert cap.check_link('HD1080', 30, 480.0).startswith('USB 2 link (480 Mb/s): HD1080@30 needs USB 3')
    assert cap.check_link('VGA', 15, 480.0) is None


def test_link_speed_from_video_node(tmp_path):
    usbdev = tmp_path / 'devices/pci0000:00/0000:00:14.0/usb2/2-1'
    (usbdev / '2-1:1.0').mkdir(parents=True)
    (usbdev / 'speed').write_text('5000\n')
    v = tmp_path / 'class/video4linux/video0'
    v.mkdir(parents=True)
    os.symlink(usbdev / '2-1:1.0', v / 'device')
    assert cap.link_speed('/dev/video0', str(tmp_path)) == 5000.0
    assert cap.link_speed('/dev/video9', str(tmp_path)) is None


def test_capped_exposure_steers_exposure_then_gain():
    ae = cap.CappedExposure(24, gain=0)
    assert ae.update(cap.TARGET_MEAN) is None  # in band
    assert ae.update(20) == (24, 4)  # dark at the cap: gain goes up, exposure never above the cap
    assert ae.update(240) == (24, 0)  # bright: gain down first
    assert ae.update(240) == (20, 0)  # then exposure
    for _ in range(50):
        ae.update(255)
    assert (ae.exp, ae.gain) == (1, 0)


def fake_python(tmp_path, name, body):
    p = tmp_path / name
    p.write_text('#!/bin/sh\n' + body)
    p.chmod(p.stat().st_mode | stat.S_IEXEC)
    return str(p)


def test_find_python_and_list(tmp_path, monkeypatch):
    bad = fake_python(tmp_path, 'nozed', 'exit 1\n')
    good = fake_python(tmp_path, 'zed', 'case "$2" in "import pyzed.sl") exit 0;; esac\n'
                                        'echo "SDK banner"; echo \'[{"serial": 5, "model": "ZED 2i", "state": "AVAILABLE", "path": "/dev/video0"}]\'\n')
    monkeypatch.setattr(probe, 'candidates', lambda: [str(tmp_path / 'missing'), bad, good])
    assert probe.find_python() == good
    assert probe.list_cameras() == [{'serial': 5, 'model': 'ZED 2i', 'state': 'AVAILABLE', 'path': '/dev/video0'}]
    monkeypatch.setattr(probe, 'candidates', lambda: [bad])
    assert probe.find_python() is None and probe.list_cameras() is None

    monkeypatch.undo()
    monkeypatch.setenv('LYNX_ZED_PYTHON', good)
    assert probe.candidates()[0] == good


def test_mag_status():
    from types import SimpleNamespace as N

    m = N(is_available=True, magnetic_heading=123.456, magnetic_heading_accuracy=4.0, magnetic_heading_state=N(name='GOOD'),
          get_magnetic_field_calibrated=lambda: [1.234, -2.0, 30.0])
    assert cap.mag_status(m) == {'heading_deg': 123.46, 'state': 'GOOD', 'accuracy_deg': 4.0, 'field_uT': [1.23, -2.0, 30.0]}
    m.is_available, m.magnetic_heading_state = False, N(name='MAG_NOT_AVAILABLE')
    assert cap.mag_status(m)['heading_deg'] is None and cap.mag_status(m)['state'] == 'MAG_NOT_AVAILABLE'


def test_shm_depth_roundtrip(tmp_path):
    p = str(tmp_path / 'lynx-zed-1-depth')
    w = shm.ShmWriter(p, 32 * 24 * 7)
    img = np.full((24, 32, 3), 7, np.uint8)
    w.publish(img, 5)
    assert shm.read(p, depth=True) is None  # an image without depth
    d = np.linspace(0.5, 9, 24 * 32, dtype=np.float32).reshape(24, 32)
    d[0, 0] = np.nan
    w.publish(img, 9, depth=d)
    got, depth, ts, seq = shm.read(p, depth=True)
    assert np.array_equal(got, img) and np.array_equal(depth, d, equal_nan=True) and ts == 9
    assert np.array_equal(shm.read(p)[0], img)  # a plain reader still gets the image
    with pytest.raises(ValueError):
        w.publish(np.zeros((24, 33, 3), np.uint8), 0, depth=np.zeros((24, 33), np.float32))
    w.close()


def rec(i):
    return (i, (i, 0, -9.8), (0.1 * i, 0, 0), (0, 0, 0, 1), (20, 0, 40), 1013.0, 31.5)


def test_imu_ring_reads_new_records_and_survives_wraps(tmp_path):
    p = str(tmp_path / 'lynx-zed-1-imu')
    assert shm.read_ring(p) is None
    w = shm.ImuRingWriter(p, capacity=8)
    r, since = shm.read_ring(p)
    assert len(r) == 0 and since == 0
    for i in range(5):
        w.push(*rec(i))
    r, since = shm.read_ring(p)
    assert r['t_ns'].tolist() == [0, 1, 2, 3, 4] and since == 5
    assert np.allclose(r['acc'][3], (3, 0, -9.8)) and np.allclose(r['quat'][0], (0, 0, 0, 1)) and r['baro_hpa'][0] == 1013
    for i in range(5, 20):  # wraps twice: the newest capacity - 1 are safe (the oldest slot is the next one written)
        w.push(*rec(i))
    r, since = shm.read_ring(p, since)
    assert r['t_ns'].tolist() == list(range(13, 20)) and since == 20
    assert len(shm.read_ring(p, since)[0]) == 0
    w.close()
    w = shm.ImuRingWriter(p, capacity=8)  # a restarted capture process: its count starts again
    w.push(*rec(100))
    r, since = shm.read_ring(p, 20)
    assert r['t_ns'].tolist() == [100] and since == 1
    w.close()


def test_imu_ring_reader_drops_records_overwritten_while_copying(tmp_path, monkeypatch):
    p = str(tmp_path / 'lynx-zed-1-imu')
    w = shm.ImuRingWriter(p, capacity=8)
    for i in range(8):
        w.push(*rec(i))
    real = shm._COUNT

    class Racing:  # the writer adds 3 records between the copy and the second count read
        pack_into = staticmethod(real.pack_into)

        @staticmethod
        def unpack_from(mm, off):
            monkeypatch.setattr(shm, '_COUNT', real)
            for i in range(8, 11):
                w.push(*rec(i))
            return real.unpack_from(mm, off)
    monkeypatch.setattr(shm, '_COUNT', Racing)
    r, since = shm.read_ring(p)
    assert r['t_ns'].tolist() == [4, 5, 6, 7] and since == 8  # 0-3 were (or may have been) overwritten
    w.close()


def test_depth_flag_is_a_heartbeat(monkeypatch, tmp_path):
    monkeypatch.setattr(shm, 'depth_flag', lambda s: str(tmp_path / f'{s}.depth'))
    assert not shm.depth_wanted(1)
    shm.want_depth(1, True)
    assert shm.depth_wanted(1) and not shm.depth_wanted(1, now=os.stat(tmp_path / '1.depth').st_mtime + shm.DEPTH_FRESH_S + 1)
    shm.want_depth(1, False)
    shm.want_depth(1, False)  # idempotent
    assert not shm.depth_wanted(1)
