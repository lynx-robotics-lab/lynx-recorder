"""Orientation marker maths and the quality panel's feeds."""
import math

import numpy as np
import pytest

from lynx_recorder.orient import VIEW, euler, project, quat_from_euler, quat_from_tilt, quat_to_R, tilt_from_accel


def test_tilt_from_known_gravity():
    d = math.degrees
    assert tilt_from_accel((0, 0, 1)) == (0, 0)  # level
    roll, pitch = tilt_from_accel((0, 1, 0))  # left side up: right side down
    assert (d(roll), d(pitch)) == pytest.approx((90, 0))
    roll, pitch = tilt_from_accel((1, 0, 0))  # nose up
    assert (d(roll), d(pitch)) == pytest.approx((0, 90))
    roll, pitch = tilt_from_accel((0, 0.5, 0.866))  # 30 degrees of roll
    assert (d(roll), d(pitch)) == pytest.approx((30, 0), abs=0.05)
    assert tilt_from_accel((0, 5, 5)) == pytest.approx(tilt_from_accel((0, 1, 1)))  # scale does not matter


@pytest.mark.parametrize('roll,pitch', [(0.3, -0.2), (-1.0, 0.5), (0.0, 1.2), (2.0, 0.1)])
def test_quat_from_tilt_inverts_tilt_from_accel(roll, pitch):
    R = quat_to_R(quat_from_tilt(roll, pitch))
    a = R.T @ [0, 0, 1]  # what a still accelerometer reads: gravity in the body frame
    assert tilt_from_accel(a) == pytest.approx((roll, pitch))
    assert euler(R) == pytest.approx((roll, pitch, 0))


def test_quat_to_R_quarter_turns():
    s = math.sqrt(0.5)
    assert np.allclose(quat_to_R((1, 0, 0, 0)), np.eye(3))
    assert np.allclose(quat_to_R((s, 0, 0, s)), [[0, -1, 0], [1, 0, 0], [0, 0, 1]])  # +90 deg about z: x -> y
    assert np.allclose(quat_to_R((s, s, 0, 0)), [[1, 0, 0], [0, 0, -1], [0, 1, 0]])  # +90 deg about x: y -> z
    assert np.allclose(quat_to_R((s, 0, s, 0)), [[0, 0, 1], [0, 1, 0], [-1, 0, 0]])  # +90 deg about y: z -> x
    assert np.allclose(quat_to_R((2, 0, 0, 2)), quat_to_R((s, 0, 0, s)))  # normalised
    assert np.allclose(quat_to_R((0, 0, 0, 0)), np.eye(3))


def test_project_is_orthogonal():
    rng = np.random.default_rng(1)
    for _ in range(5):
        M = project(quat_to_R(rng.normal(size=4)))
        assert np.allclose(M @ M.T, np.eye(3))  # the screen axes stay orthonormal: no stretching, whatever the pose
    assert np.allclose(VIEW @ VIEW.T, np.eye(3)) and np.linalg.det(VIEW) > 0
    right, down, _ = project(np.eye(3))  # level body: the nose points right on screen, up is up
    assert right[0] > 0 and down[2] < 0


def test_quality_panel_takes_status_and_imu(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    hz = {'hes': 10.0, 'liv': 10.0, 'imu': 200.0}
    for i in range(5):
        raw = {'pid': 1, 't': 100.0 + i, 'hesai': {'lost': 2 * i, 'sync': {'state': 'ptp_locked'}},
               'livox': {'lost': 0, 'sync': {'state': 'unsynced'}}}
        q.on_status(raw, hz, now=float(i))
    q.on_status({})  # rigd stopped: no error, values go blank
    assert q.rows['hesai', 'rate'][0].text() == '—' and len(q.rows['hesai', 'rate'][1].pts) == 5
    assert [p[1] for p in q.rows['hesai', 'drops'][1].pts] == [2.0] * 4 and not q.rows['livox_imu', 'drops'][1].pts
    assert [p[1] for p in q.rows['livox_points', 'sync'][1].pts] == [0.0] * 5
    t = np.arange(50) * 5_000_000
    tilted = np.tile([0, math.sin(math.radians(20)), math.cos(math.radians(20))], (50, 1))  # g, 20 deg of roll
    q.on_imu({'t_ns': t.astype(np.uint64), 'gyro': np.zeros((50, 3)), 'acc': tilted})
    assert euler(quat_to_R(q.markers['livox'].q))[0] == pytest.approx(math.radians(20))
    q.on_imu(None)
    assert q.markers['livox'].q is None
    q.on_imu({'t_ns': t, 'gyro': np.zeros((50, 3)), 'acc': np.zeros((50, 3))})  # no gravity reading: ignored
    assert q.markers['livox'].q is None
    q.resize(340, 600)
    assert not q.grab().isNull()


def test_quat_from_euler_round_trips():
    for rpy in [(0.3, -0.2, 1.0), (-1.0, 0.5, -2.5), (0.0, 0.0, 3.0)]:
        assert euler(quat_to_R(quat_from_euler(*rpy))) == pytest.approx(rpy)


def test_quality_panel_sbg_row_and_marker(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    sbg = lambda crc, ref: {'connected': True, 'rates': {'IMU_SHORT': 10.0}, 'crc_errors': crc, 'bad_etx': 0, 'heading_referenced': ref,
                            'gnss': {'sv_used': 0, 'cn0_mean': None}, 'ekf': {'roll': 0.1, 'pitch': 0.0, 'yaw': 0.5}}
    q.on_status({'pid': 1, 't': 10.0, 'sbg': sbg(0, False)}, {}, now=0.0)
    q.on_status({'pid': 1, 't': 11.0, 'sbg': sbg(3, True)}, {}, now=1.0)
    assert q.rows['sbg', 'rate'][0].text() == '10.0' and q.rows['sbg', 'sats'][0].text() == '0' and q.rows['sbg', 'cn0'][0].text() == '—'
    assert [p[1] for p in q.rows['sbg', 'drops'][1].pts] == [3.0]
    mk = q.markers['sbg']
    assert mk.yaw_referenced and euler(quat_to_R(mk.q)) == pytest.approx((0.1, 0.0, -0.5))  # NED yaw clockwise -> marker CCW
    q.on_status({'pid': 1, 't': 12.0, 'sbg': {'connected': False}}, {}, now=2.0)
    assert mk.q is None and q.rows['sbg', 'rate'][0].text() == '—'


def test_zed_quat_camera_frame_to_marker():
    from lynx_recorder.live.quality import zed_quat

    assert zed_quat((0, 0, 0, 1)) == (1, 0, 0, 0)  # level camera, level marker
    # nose up 20° in the camera frame (x right, y down, z forward) is a rotation of +20° about x (z towards -y, up)
    a = math.radians(20)
    R = quat_to_R(zed_quat((math.sin(a / 2), 0, 0, math.cos(a / 2))))
    assert euler(R) == pytest.approx((0, a, 0))  # marker pitch is positive nose up
    # right side down 10°: a rotation of +10° about the camera's forward axis z (x towards +y, down)
    b = math.radians(10)
    assert euler(quat_to_R(zed_quat((0, 0, math.sin(b / 2), math.cos(b / 2))))) == pytest.approx((b, 0, 0))


def test_quality_panel_zed_rows_and_markers(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    q.show()
    zed = lambda dropped, state='running': {'state': state, 'fps': 29.9, 'dropped': dropped, 'imu_hz': 400.0, 'imu_quat_xyzw': [0, 0, 0, 1]}
    q.on_status({'pid': 1, 't': 10.0}, {}, now=0.0)
    assert not q.zed_titles['zed1'].isVisible() and q.markers['zed1'].q is None  # no camera: row hidden, marker grey
    q.on_status({'pid': 1, 't': 11.0, 'zed': {'32957407': zed(2), '5': zed(0, 'opening')}}, {}, now=1.0)
    q.on_status({'pid': 1, 't': 12.0, 'zed': {'32957407': zed(5), '5': zed(0, 'opening')}}, {}, now=2.0)
    assert q.zed_titles['zed1'].text() == 'ZED 2I  5' and q.zed_titles['zed2'].text() == 'ZED 2I  32957407'  # serial order
    assert q.rows['zed2', 'rate'][0].text() == '29.9' and q.rows['zed2', 'imu'][0].text() == '400'
    assert [p[1] for p in q.rows['zed2', 'drops'][1].pts] == [3.0]
    assert q.markers['zed2'].q == (1, 0, 0, 0) and not q.markers['zed2'].yaw_referenced
    assert q.markers['zed1'].q is None and q.rows['zed1', 'rate'][0].text() == '—'  # opening: no figures yet
    assert q.zed_titles['zed1'].isVisible()


def test_yaw_text():
    from lynx_recorder.orient import yaw_text

    assert yaw_text('SBG', 8.14, 180.0, False) == 'Y +8.1° ±180° EKF'
    assert yaw_text('SBG', 8.14, 0.4, True) == 'Y +8.1° ±0.4° TRUE'
    assert yaw_text('MAG', -10.0, state='GOOD') == 'MAG 350.0° GOOD'
    assert yaw_text('REL', -3.04) == 'REL -3.0°'
    assert yaw_text('REL', 2.0, state='NOT_CALIBRATED') == 'REL +2.0° mag NO CAL'
    assert len(yaw_text('REL', -123.4, state='MAG_NOT_AVAILABLE')) <= 22  # the marker's yaw line is one short line


def test_rel_yaw_integrates_the_vertical_gyro():
    from lynx_recorder.orient import RelYaw

    ry, rate = RelYaw(), math.radians(10)
    t = np.arange(600) * 5_000_000  # 3 s at 200 Hz, in two uneven chunks that overlap (the live window repeats samples)
    acc = np.tile([0, 0, 1.0], (600, 1))
    gyro = np.tile([0, 0, rate], (600, 1))
    ry.update(t[:350], gyro[:350], acc[:350])
    ry.update(t[300:], gyro[300:], acc[300:])
    assert math.degrees(ry.yaw) == pytest.approx(30, abs=0.2)
    # the board lying on its side (up is +x): the gyro's x axis is the vertical one
    side = RelYaw()
    side.update(t, np.tile([rate, 0, 0], (600, 1)), np.tile([1.0, 0, 0], (600, 1)))
    assert math.degrees(side.yaw) == pytest.approx(30, abs=0.2)
    ry.reset()
    assert ry.yaw == 0


def test_sbg_marker_axis_solid_only_with_a_valid_heading(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    sbg = lambda valid, std: {'connected': True, 'rates': {}, 'gnss': {}, 'heading_referenced': False,
                              'ekf': {'roll': 0, 'pitch': 0, 'yaw': 0.142, 'yaw_std': std, 'mode': 1, 'heading_valid': valid}}
    mk = q.markers['sbg']
    q.on_status({'pid': 1, 't': 1.0, 'sbg': sbg(False, math.pi)}, {}, now=0.0)
    assert not mk.yaw_referenced and mk.yaw_line == 'Y +8.1° ±180° EKF' and 'VERTICAL_GYRO' in mk.toolTip()
    q.on_status({'pid': 1, 't': 2.0, 'sbg': sbg(True, math.radians(0.4))}, {}, now=1.0)
    assert mk.yaw_referenced and mk.yaw_line == 'Y +8.1° ±0.4° TRUE'


def test_zed_marker_mag_or_relative_yaw(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    zed = lambda mag: {'state': 'running', 'fps': 30, 'dropped': 0, 'imu_hz': 400, 'imu_quat_xyzw': [0, 0, 0, 1], 'mag': mag}
    mk = q.markers['zed1']
    q.on_status({'pid': 1, 't': 1.0, 'zed': {'1': zed({'heading_deg': 90.0, 'state': 'GOOD', 'accuracy_deg': 5.0, 'field_uT': [1, 2, 3]})}}, {}, now=0.0)
    assert mk.yaw_referenced and mk.yaw_line == 'MAG 90.0° GOOD'
    assert euler(quat_to_R(mk.q))[2] == pytest.approx(-math.pi / 2)  # clockwise 90° from north
    q.on_status({'pid': 1, 't': 2.0, 'zed': {'1': zed({'heading_deg': 90.0, 'state': 'NOT_CALIBRATED'})}}, {}, now=1.0)
    assert not mk.yaw_referenced and mk.yaw_line == 'REL +0.0° mag NO CAL' and 'Sensor Viewer' in mk.toolTip()
    q.on_status({'pid': 1, 't': 3.0, 'zed': {'1': zed(None)}}, {}, now=2.0)
    assert mk.yaw_line.startswith('REL')


def test_livox_marker_yaw_resets_with_the_run(qapp):
    from lynx_recorder.live.quality import QualityPanel

    q = QualityPanel()
    t = np.arange(200) * 5_000_000
    imu = {'t_ns': t, 'gyro': np.tile([0, 0, math.radians(10)], (200, 1)), 'acc': np.tile([0, 0, 1.0], (200, 1))}
    q.on_imu(imu)
    assert q.markers['livox'].yaw_line == 'REL -10.0°' and not q.markers['livox'].yaw_referenced  # 1 s at 10°/s ccw = -10° clockwise
    q.on_status({}, {}, now=0.0)  # rigd gone: the next preview starts from 0
    q.on_imu(imu)
    assert q.markers['livox'].yaw_line == 'REL -10.0°'
