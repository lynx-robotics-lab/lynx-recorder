"""lynx-zed: the one process that owns a ZED camera (design.md section 13). Runs on the interpreter that can
`import pyzed` (see `probe.find_python`), with `lynx_recorder` on its path. stdlib + numpy + pyzed + rigpy, no Qt.

    python3 -m lynx_recorder.zed.capture --serial S --resolution HD720 --fps 30 --out DIR --name zed_S
        [--record] [--exposure-cap-ms 8] [--preview-width 960]

- With --record: DIR/<name>.svo2 (H.265, NVENC when present), DIR/<name>_imu.rpk (kind 5) and
  DIR/<name>_frame.rpk (kind 6), names as in rig_rec::streams. Without it nothing is written to DIR.
- Preview: latest left rectified image in /dev/shm/lynx-zed-<serial> (see shm.py); full resolution while
  shm.full_res_flag(serial) exists or with --preview-width 0.
- IMU ring: every IMU sample (with the newest magnetometer, barometer and temperature) in /dev/shm/lynx-zed-<serial>-imu
  for the live plots (shm.ImuRingWriter).
- Depth preview (off by default): while shm.depth_wanted(serial) (the UI's heartbeat flag) the camera is re-opened with
  the flag's settings (zed/depth.py: mode, range and stabilization re-open; confidence, texture confidence and fill mode
  apply on the next grab) and a <= DEPTH_WIDTH px BGR image + float32 depth (m) go to /dev/shm/lynx-zed-<serial>-depth at
  about DEPTH_HZ; depth is computed only on those grabs. When the flag goes away the camera is re-opened without depth (no
  GPU work, no depth memory). A re-open takes ~2 s of preview. A NEURAL model the SDK has not yet optimised for this GPU
  is optimised first in a side thread (status `depth: preparing`, minutes, once per GPU) while the image keeps coming.
  shm.want_snapshot asks for one full-resolution depth frame in shm.snap_path. With --record the camera is never
  re-opened (it would cut the SVO): depth runs only if it was asked for when recording started and DEPTH_WHILE_RECORDING
  allows it, else the status says `depth: paused`.
- Viewer extras (shm.view_request, the UI's heartbeat flag): the RIGHT or SIDE_BY_SIDE image at the preview size in
  shm.view_path, and the SDK's CONFIDENCE or NORMALS image of each depth grab in shm.measure_path. Nothing while not asked,
  nor while recording.
- Status JSON every 500 ms at shm.status_path(serial) (/run/user/<uid>/lynx-zed-<serial>.json), with the latest IMU
  orientation as `imu_quat_xyzw` (the SDK's fused IMU pose, camera frame: x right, y down, z forward), the magnetometer
  as `mag` ({heading_deg, state (sl.HEADING_STATE name), accuracy_deg, field_uT [x, y, z] calibrated}), and `intrinsics`:
  the factory pinhole of the rectified left image at the camera resolution (fx fy cx cy width height, px; baseline_m).
- Normally run by rigd (`rigd preview|record --zed SERIAL:RES:FPS`), which restarts, stops and records it.
- SIGTERM/SIGINT: stop, close the SVO and streams, final state 'stopped'. Exit 0 on a clean stop, 1 on failure.

Timestamps: the SDK gives image and IMU times already in the host clock (get_timestamp_clock() is SYSTEM_CLOCK,
i.e. CLOCK_REALTIME ns); they are stored as sensor_ts_ns, sync 0, and host_rx_ns is time.time_ns() when the
call returned.
"""
import argparse
import collections
import glob
import json
import math
import os
import signal
import struct
import sys
import threading
import time

from lynx_recorder.system.usb import USB3_SPEED, ZED2I_MODES, ZED_VENDOR, scan, zed_budget_mbps
from lynx_recorder.zed import depth as zdepth
from lynx_recorder.zed import shm

try:
    import pyzed.sl as sl
except ImportError:  # unit tests and the UI import this module without the SDK
    sl = None

KIND_ZED_IMU = 5  # rig_rec::KIND_ZED_IMU
KIND_ZED_FRAME = 6  # rig_rec::KIND_ZED_FRAME
SYNC_UNKNOWN = 0

# zed_frame payload: frame_number (index in the SVO when recording), image_ts_ns, exposure_us, gain, flags.
FRAME = struct.Struct('<QQIHH')
FLAG_RECORDING = 1  # the frame went into the SVO
FLAG_GAP = 2  # image timestamp more than 1.5 frame periods after the previous frame's
FLAG_EXPOSURE_ESTIMATED = 4  # exposure_us = EXPOSURE % x frame period (the ZED 2i has no EXPOSURE_TIME)
FLAG_EXPOSURE_CAPPED = 8  # exposure held at or below the cap by this process (gain steered instead)

# zed_imu payload: u8 type, u64 sensor ts, then per type (all f32):
IMU, MAG, BARO = 0, 1, 2
_SENSOR = {
    IMU: struct.Struct('<BQ3f3f4f'),  # accel m/s^2 xyz, gyro rad/s xyz, orientation quaternion xyzw
    MAG: struct.Struct('<BQ3f'),  # calibrated magnetic field uT xyz
    BARO: struct.Struct('<BQf'),  # pressure hPa
}

# Below USB 3 the ZED 2i only streams small modes. ponytail: ~35 MB/s is the practical USB 2 rate, not measured on a ZED.
USB2_MBPS = 35.0
DEPTH_WIDTH = 640
DEPTH_HZ = 15
DEPTH_WHILE_RECORDING = False
REBOOT_WAIT_S = 30  # a rebooted ZED 2i is listed again after about 8 s
TARGET_MEAN = 110  # preview mean brightness (0-255) the capped exposure steers to: about what the SDK's auto picks


def model_ready(mode):
    """The SDK's AI model for depth `mode` is downloaded and optimised for GPU 0 (True for the non-neural modes, and when
    the SDK cannot tell: the open then reports it)."""
    try:
        st = sl.check_ai_model_status(getattr(sl.AI_MODELS, zdepth.AI_MODEL[mode]), 0)
        return bool(st['downloaded'] and st['optimized'])
    except (KeyError, AttributeError, TypeError, RuntimeError):
        return True


def apply_params(obj, params):
    """Set `params` (from zdepth.init_params / runtime_params) on an sl.InitParameters or sl.RuntimeParameters."""
    for k, v in params.items():
        setattr(obj, k, getattr(sl.DEPTH_MODE, v) if k == 'depth_mode' else v)


def pack_frame(frame_number, image_ts_ns, exposure_us, gain, flags):
    return FRAME.pack(frame_number, image_ts_ns, min(exposure_us, 0xFFFFFFFF), gain, flags)


def unpack_frame(b):
    """(frame_number, image_ts_ns, exposure_us, gain, flags)."""
    return FRAME.unpack(b)


def pack_imu(ts, acc, gyro_rad, quat_xyzw):
    return _SENSOR[IMU].pack(IMU, ts, *acc, *gyro_rad, *quat_xyzw)


def mag_status(m):
    """The status file's `mag` from an sl.MagnetometerData: the SDK's magnetic heading with its state and accuracy (degrees),
    and the calibrated field (uT). Without a magnetometer only the state, MAG_NOT_AVAILABLE."""
    state = m.magnetic_heading_state.name
    if not m.is_available:
        return {'heading_deg': None, 'state': state, 'accuracy_deg': None, 'field_uT': None}
    return {'heading_deg': round(float(m.magnetic_heading), 2), 'state': state,
            'accuracy_deg': round(float(m.magnetic_heading_accuracy), 2),
            'field_uT': [round(float(v), 2) for v in m.get_magnetic_field_calibrated()]}


def pack_mag(ts, ut):
    return _SENSOR[MAG].pack(MAG, ts, *ut)


def pack_baro(ts, hpa):
    return _SENSOR[BARO].pack(BARO, ts, hpa)


def unpack_sensor(b):
    """(type, ts, values...): IMU -> 10 floats (acc, gyro, quat), MAG -> 3, BARO -> 1."""
    return _SENSOR[b[0]].unpack(b)


def check_mode(resolution, fps):
    """None if the ZED 2i supports `resolution`@`fps`, else a plain-English reason."""
    if resolution not in ZED2I_MODES:
        return f'{resolution} is not a ZED 2i resolution; choose one of {", ".join(ZED2I_MODES)}'
    allowed = ZED2I_MODES[resolution][2]
    if fps not in allowed:
        return f'{resolution} runs at {"/".join(map(str, allowed))} fps on a ZED 2i, not {fps}'
    return None


def check_link(resolution, fps, speed):
    """None if a link of `speed` Mb/s (None: unknown) carries the mode, else the reason."""
    if speed is None or speed >= USB3_SPEED:
        return None
    w, h, _ = ZED2I_MODES[resolution]
    if zed_budget_mbps(w, h, fps) > USB2_MBPS:
        return f'USB 2 link ({speed:g} Mb/s): {resolution}@{fps} needs USB 3. Use a USB 3 port and cable'
    return None


def link_speed(video_path, sys_root='/sys'):
    """Negotiated USB speed (Mb/s) of the video device `video_path` (/dev/videoN), or None.

    The serial number sits on the camera's 12 Mb/s HID device; the speed that matters is the video device's.
    """
    d = os.path.realpath(os.path.join(sys_root, 'class/video4linux', os.path.basename(video_path), 'device'))
    while d.startswith(sys_root) and len(d) > len(sys_root):
        try:
            with open(os.path.join(d, 'speed')) as f:
                return float(f.read())
        except (OSError, ValueError):
            d = os.path.dirname(d)
    return None


class CappedExposure:
    """Auto exposure with the exposure time capped. The ZED 2i has no exposure-range setting and setting EXPOSURE
    turns the SDK's AEC/AGC off, so this steers EXPOSURE (%, up to the cap) and then GAIN from the preview's mean.
    ponytail: bang-bang steps every few frames; a proper AE loop if it hunts in flickering light.
    """

    def __init__(self, cap_pct, gain=50):
        self.cap = max(1, cap_pct)
        self.exp = self.cap
        self.gain = gain

    def update(self, mean):
        """New (exposure %, gain), or None if unchanged."""
        if abs(mean - TARGET_MEAN) <= 15:
            return None
        step = 4 if abs(mean - TARGET_MEAN) > 50 else 1
        exp, gain = self.exp, self.gain
        if mean < TARGET_MEAN:
            if exp < self.cap:
                exp = min(self.cap, exp + step)
            else:
                gain = min(100, gain + step)
        elif gain > 0:
            gain = max(0, gain - step)
        else:
            exp = max(1, exp - step)
        if (exp, gain) == (self.exp, self.gain):
            return None
        self.exp, self.gain = exp, gain
        return exp, gain


def on_usb(serial, sys_root='/sys'):
    """A ZED with this serial is enumerated on USB (its HID function carries the serial)."""
    return any(d.vendor == ZED_VENDOR and d.serial == str(serial) for d in scan(sys_root).devices)


def zed_video_in_use(sys_root='/sys', proc='/proc'):
    """Some process (ZED Explorer, another lynx-zed) has a ZED's /dev/videoN open. Only processes we may inspect are seen."""
    vdir = os.path.join(sys_root, 'class/video4linux')
    zed = set()
    for v in os.listdir(vdir) if os.path.isdir(vdir) else []:
        d = os.path.realpath(os.path.join(vdir, v, 'device'))
        while d.startswith(sys_root) and len(d) > len(sys_root) and not os.path.exists(os.path.join(d, 'idVendor')):
            d = os.path.dirname(d)
        try:
            with open(os.path.join(d, 'idVendor')) as f:
                if f.read().strip() == ZED_VENDOR:
                    zed.add(f'/dev/{v}')
        except OSError:
            pass
    for fd_dir in glob.glob(os.path.join(proc, '[0-9]*', 'fd')):
        try:
            if any(os.readlink(os.path.join(fd_dir, fd)) in zed for fd in os.listdir(fd_dir)):
                return True
        except OSError:
            continue
    return False


def raise_priority():
    """Raise the calling thread's priority where permitted: 'fifo', 'nice-5' or 'none'."""
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(10))
        return 'fifo'
    except (OSError, AttributeError):
        pass
    try:
        os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), -5)  # this thread only (Linux)
        return 'nice-5'
    except OSError:
        return 'none'


def running_pid(serial):
    """pid of a live lynx-zed for `serial` according to its status file, else None."""
    try:
        with open(shm.status_path(serial)) as f:
            st = json.load(f)
        if st.get('state') in ('opening', 'running') and st.get('pid') != os.getpid():
            os.kill(st['pid'], 0)
            return st['pid']
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return None


def write_json_atomic(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(obj, f, indent=1)
    os.replace(tmp, path)


class Capture:
    def __init__(self, a):
        self.a = a
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.period_ns = round(1e9 / a.fps)
        self.status = {
            'serial': a.serial, 'model': None, 'fw': None, 'resolution': a.resolution, 'fps_target': a.fps,
            'fps': 0.0, 'frames': 0, 'dropped_sdk': 0, 'dropped_gaps': 0, 'dropped': 0, 'duplicates': 0, 'grab_errors': {},
            'imu_hz': 0.0, 'temperature_c': {}, 'link_mbps': None, 'exposure_pct': None, 'exposure_us': None,
            'gain': None, 'exposure_cap_ms': a.exposure_cap_ms, 'exposure_mode': None, 'recording': a.record,
            'svo_bytes': 0, 'rpk_bytes': 0, 'imu_records': 0, 'latency_ms': None, 'priority': None,
            'imu_quat_xyzw': None, 'mag': None, 'intrinsics': None, 'depth': 'off', 'depth_mode': None, 'depth_error': None,
            'depth_settings': None, 'depth_target': None, 'depth_switch_ns': None, 'depth_open_s': None, 'depth_fps': 0.0,
            'depth_latency_ms': None, 'depth_hz_target': min(DEPTH_HZ, a.fps), 'snapshot': None, 'clock': None, 'preview': shm.shm_path(a.serial), 'state': 'opening', 'error': None, 'pid': os.getpid(),
            'updated_ns': 0,
        }
        self.status_file = shm.status_path(a.serial)
        self.cam = self.shm = self.w_imu = self.w_frame = self.svo = self.ring = self.dshm = self.vshm = self.mshm = None
        self.view_req = ('left', 'depth')  # shm.view_request: extra images the Cameras viewer shows
        self.cam_lock = threading.Lock()  # the grab thread re-opens the camera (depth) under it; the others call it under it
        self.depth_on, self.depth_err, self.drop_base, self.speed = False, None, 0, None
        self.dinit = None  # zdepth.init_params the camera is open with (None: no depth)
        self.err_init = None  # the depth settings whose open failed: not retried until the request changes
        self.rt_depth = zdepth.runtime_params({})
        self.prep = None  # thread optimising a NEURAL model
        self.depth_n, self.dlat, self.sshm = 0, [], None
        self.mag_ut, self.baro_hpa = (math.nan,) * 3, math.nan  # newest values, repeated into each IMU ring record
        self.frames = self.gap_frames = self.duplicates = self.imu_n = 0
        self.errors = collections.Counter()
        self.lat = []  # host_rx - image_ts (ns) since the last status
        self.exposure = (None, None, None)  # exposure %, us, gain
        self.temps = {}
        self.quat = None  # latest IMU orientation (x, y, z, w), camera frame
        self.mag = None  # latest magnetometer reading for the status file, see mag_status
        self.error = None  # first failure after opening

    # --- status ---
    def publish(self, **kw):
        with self.lock:
            self.status.update(kw)
            self.status['updated_ns'] = time.time_ns()
            write_json_atomic(self.status_file, self.status)

    def fail(self, msg):
        print(f'lynx-zed {self.a.serial}: {msg}', file=sys.stderr)
        self.publish(state='failed', error=msg)
        return 1

    # --- startup ---
    def open(self):
        a = self.a
        err = check_mode(a.resolution, a.fps)
        if err:
            return err
        find = lambda: next((d for d in sl.Camera.get_device_list() if d.serial_number == a.serial), None)
        dev = find()
        if dev is None and on_usb(a.serial) and not zed_video_in_use():
            # Seen on this rig: after a close the SDK stopped listing a camera that was still on USB, until it was rebooted.
            print(f'lynx-zed {a.serial}: on USB but not listed by the SDK: rebooting the camera', file=sys.stderr)
            self.publish(note='camera on USB but not listed: rebooted it')
            sl.Camera.reboot(a.serial, True)
            end = time.monotonic() + REBOOT_WAIT_S
            while dev is None and time.monotonic() < end and not self.stop.is_set():
                time.sleep(1)
                dev = find()
        if dev is None:  # a camera open in another process is not listed at all
            return f'camera S/N {a.serial} not found (unplugged, or open in another program such as ZED Explorer)'
        if dev.camera_state != sl.CAMERA_STATE.AVAILABLE:
            return f'camera S/N {a.serial} is already in use by another program'
        self.speed = speed = link_speed(dev.path)
        self.publish(link_mbps=speed)
        err = check_link(a.resolution, a.fps, speed)
        if err:
            return err
        req = shm.depth_request(a.serial) if not a.record or DEPTH_WHILE_RECORDING else None
        if req is not None:
            self.rt_depth = zdepth.runtime_params(req)
        dinit = None if req is None else zdepth.init_params(req)
        err = self.open_camera(dinit if dinit is None or model_ready(dinit['depth_mode']) else None)
        if err and dinit:
            self.depth_err, self.err_init = err, dinit
            err = self.open_camera(None)
        if err:
            return err
        if a.record:
            os.makedirs(a.out, exist_ok=True)
            import rigpy
            self.svo = os.path.join(a.out, f'{a.name}.svo2')
            if os.path.exists(self.svo):
                return f'{self.svo} already exists'
            self.w_imu = rigpy.StreamWriter(os.path.join(a.out, f'{a.name}_imu.rpk'), KIND_ZED_IMU)
            self.w_frame = rigpy.StreamWriter(os.path.join(a.out, f'{a.name}_frame.rpk'), KIND_ZED_FRAME)
            rp = sl.RecordingParameters(self.svo, sl.SVO_COMPRESSION_MODE.H265)
            e = self.cam.enable_recording(rp)
            if e != sl.ERROR_CODE.SUCCESS:
                return f'could not start SVO recording to {self.svo}: {e}'
        self.shm = shm.ShmWriter(shm.shm_path(a.serial), self.full[0] * self.full[1] * 3)
        self.ring = shm.ImuRingWriter(shm.imu_path(a.serial))
        dw = min(DEPTH_WIDTH, self.full[0])
        self.depth_res = (dw, round(self.full[1] * dw / self.full[0] / 2) * 2)
        self.dshm = shm.ShmWriter(shm.depth_path(a.serial), self.depth_res[0] * self.depth_res[1] * 7)
        self.mshm = shm.ShmWriter(shm.measure_path(a.serial), self.depth_res[0] * self.depth_res[1] * 3)
        self.vshm = shm.ShmWriter(shm.view_path(a.serial), 2 * self.full[0] * self.full[1] * 3)  # sparse until written
        return None

    def open_camera(self, dinit):
        """Open the camera (with depth per `dinit`, zdepth.init_params, or without when None), check the mode it opened
        in, publish its intrinsics and set up exposure. None or the reason it failed."""
        a, speed, depth = self.a, self.speed, dinit is not None
        ip = sl.InitParameters()
        ip.set_from_serial_number(a.serial)
        ip.camera_resolution = getattr(sl.RESOLUTION, a.resolution)
        ip.camera_fps = a.fps
        ip.depth_mode = sl.DEPTH_MODE.NONE
        if depth:
            apply_params(ip, dinit)  # mode checked against zdepth.MODES and numbers clamped by zdepth.normalize
        ip.sdk_verbose = 0
        self.cam = sl.Camera()
        t0 = time.monotonic()
        e = self.cam.open(ip)
        if e != sl.ERROR_CODE.SUCCESS:
            self.cam = None
            if e == sl.ERROR_CODE.CAMERA_NOT_DETECTED:
                return f'camera S/N {a.serial} not found'
            if e in (sl.ERROR_CODE.LOW_USB_BANDWIDTH, sl.ERROR_CODE.CAMERA_EXCEEDS_BANDWIDTH):
                return f'not enough USB bandwidth for {a.resolution}@{a.fps} (link {speed} Mb/s)'
            return f'could not open camera S/N {a.serial}{" with depth" if depth else ""}: {e}'
        self.depth_on, self.dinit = depth, dinit
        opened = self.cam.get_init_parameters().depth_mode.name if depth else None  # what the SDK runs, should it alias a mode
        self.publish(depth_mode=opened, depth_settings=dinit, depth_target=None, depth_switch_ns=None,
                     **({'depth_open_s': round(time.monotonic() - t0, 2)} if depth else {}))
        ci = self.cam.get_camera_information()
        cc = ci.camera_configuration
        want = ZED2I_MODES[a.resolution][:2]
        if (cc.resolution.width, cc.resolution.height) != want or round(cc.fps) != a.fps:
            return (f'camera opened at {cc.resolution.width}x{cc.resolution.height}@{cc.fps:g} '
                    f'instead of {a.resolution}@{a.fps}')
        self.full = (cc.resolution.width, cc.resolution.height)
        cp = cc.calibration_parameters  # the rectified pair (calibration_parameters_raw is the unrectified one)
        lc = cp.left_cam
        self.publish(intrinsics={'fx': lc.fx, 'fy': lc.fy, 'cx': lc.cx, 'cy': lc.cy, 'width': self.full[0], 'height': self.full[1],
                                 'baseline_m': cp.get_camera_baseline() / 1000, 'image': 'left rectified'},  # baseline in InitParameters' mm
                     model=str(ci.camera_model), fw=cc.firmware_version,
                     clock=f'host CLOCK_REALTIME ({self.cam.get_timestamp_clock()}), SDK-synthesised')
        self.setup_exposure()
        return None

    def switch_depth(self, dinit):
        """Re-open the camera with depth per `dinit` or without (None). Grab thread only; preview only: a re-open would cut
        an SVO. A failed depth open is tried once more (two cameras opening at once can fail), then falls back to no depth
        and is not retried until other settings are asked for."""
        self.depth_on = False
        self.publish(depth='starting' if dinit else 'off', depth_target=dinit and dinit['depth_mode'], depth_switch_ns=time.time_ns())
        with self.cam_lock:
            self.drop_base += self.cam.get_frame_dropped_count()  # restarts at 0 with each open
            self.cam.close()
            self.cam = None
            err = self.open_camera(dinit)
            if err and dinit:
                time.sleep(1)
                err = self.open_camera(dinit)
            if err and dinit:
                self.depth_err, self.err_init = err, dinit
                err = self.open_camera(None)
            if err:
                raise RuntimeError(err)

    def update_depth(self, req):
        """Follow the UI's request (shm.depth_request: settings dict or None). True if the camera was re-opened."""
        if req is None:
            self.depth_err = self.err_init = None
        else:
            self.rt_depth = zdepth.runtime_params(req)
        want = None if req is None else zdepth.init_params(req)
        preparing = self.prep and self.prep.is_alive()  # the model can't be cancelled: only depth off is followed meanwhile
        if self.a.record or want == self.dinit or (want and want == self.err_init) or (preparing and want):
            return False
        if want and not model_ready(want['depth_mode']):
            self.publish(depth='preparing', depth_target=want['depth_mode'], depth_switch_ns=time.time_ns())
            self.prep = threading.Thread(target=self.prepare, args=(want,), name='prepare', daemon=True)
            self.prep.start()
            return False
        self.depth_err = None
        self.switch_depth(want)
        return True

    def prepare(self, dinit):
        """Optimise the AI model of `dinit`'s depth mode for this GPU (first use; minutes). Status says `depth: preparing`.
        A failure is not retried until other settings are asked for."""
        mode = dinit['depth_mode']
        try:
            e = sl.optimize_ai_model(getattr(sl.AI_MODELS, zdepth.AI_MODEL[mode]), 0)
            err = None if e == sl.ERROR_CODE.SUCCESS else str(e)
        except Exception as e:  # noqa: BLE001 - the preview goes on without depth
            err = f'{type(e).__name__}: {e}'
        if err:
            self.depth_err, self.err_init = f'could not prepare the {mode} depth model: {err}', dinit

    def depth_state(self):
        if self.prep and self.prep.is_alive():
            return 'preparing'  # even with the previous mode still on: the cell must say why the new one is not there
        if self.depth_on:
            return 'on'
        if self.depth_err:
            return 'error'
        if not shm.depth_wanted(self.a.serial):
            return 'off'
        return 'paused' if self.a.record else 'starting'

    def setup_exposure(self):
        V = sl.VIDEO_SETTINGS
        cap = self.a.exposure_cap_ms
        self.ae = None
        if cap <= 0:
            self.cam.set_camera_settings(V.AEC_AGC, 1)
            mode = 'sdk_auto'
        elif self.cam.is_camera_setting_supported(V.AUTO_EXPOSURE_TIME_RANGE) and self.cam.set_camera_settings_range(
                V.AUTO_EXPOSURE_TIME_RANGE, 28, int(cap * 1000)) == sl.ERROR_CODE.SUCCESS:
            mode = 'sdk_auto_capped'  # cameras with an exposure-range control (not the ZED 2i)
        else:
            self.ae = CappedExposure(int(cap * 1e6 / self.period_ns * 100))
            self.cam.set_camera_settings(V.EXPOSURE, self.ae.exp)
            self.cam.set_camera_settings(V.GAIN, self.ae.gain)
            mode = 'capped_by_app'
        self.publish(exposure_mode=mode)

    # --- threads ---
    def grab_loop(self):
        self.publish(priority=raise_priority())
        V = sl.VIDEO_SETTINGS
        rt = sl.RuntimeParameters()
        mat = sl.Mat()
        flags_base = (FLAG_RECORDING if self.a.record else 0) | FLAG_EXPOSURE_ESTIMATED | (FLAG_EXPOSURE_CAPPED if self.ae else 0)
        last_ts = None
        full_req = self.a.preview_width <= 0
        dmat, dimg, mimg, vmat = sl.Mat(), sl.Mat(), sl.Mat(), sl.Mat()
        every = max(1, round(self.a.fps / DEPTH_HZ))
        while not self.stop.is_set():
            rt.enable_depth = self.depth_on and self.frames % every == 0  # depth only for the grabs that publish it
            if rt.enable_depth:
                apply_params(rt, self.rt_depth)
            e = self.cam.grab(rt)
            host = time.time_ns()
            if e != sl.ERROR_CODE.SUCCESS:
                self.errors[str(e)] += 1
                time.sleep(0.01)
                continue
            ts = self.cam.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
            if ts == last_ts:  # the SDK handed the previous image again; the SVO does not store it twice
                self.duplicates += 1
                continue
            flags = flags_base
            if last_ts is not None and ts - last_ts > 1.5 * self.period_ns:
                flags |= FLAG_GAP
                self.gap_frames += round((ts - last_ts) / self.period_ns) - 1
            last_ts = ts
            if self.ae:
                exp_pct, gain = self.ae.exp, self.ae.gain
            else:
                exp_pct, gain = self.cam.get_camera_settings(V.EXPOSURE)[1], self.cam.get_camera_settings(V.GAIN)[1]
            exp_us = round(exp_pct / 100 * self.period_ns / 1000)
            if self.w_frame:
                self.w_frame.append(host, ts, SYNC_UNKNOWN, pack_frame(self.frames, ts, exp_us, gain, flags))
            self.frames += 1
            self.lat.append(host - ts)
            self.exposure = (exp_pct, exp_us, gain)
            # preview
            if self.frames % 15 == 0:
                full_req = self.a.preview_width <= 0 or os.path.exists(shm.full_res_flag(self.a.serial))
                self.view_req = ('left', 'depth') if self.a.record else shm.view_request(self.a.serial)  # never cost recorded frames
                if self.update_depth(shm.depth_request(self.a.serial)):
                    last_ts = None  # the re-open's pause is not a frame gap
                    continue
            if rt.enable_depth:
                dres = sl.Resolution(*self.depth_res)
                if (self.cam.retrieve_measure(dmat, sl.MEASURE.DEPTH, sl.MEM.CPU, dres) == sl.ERROR_CODE.SUCCESS
                        and self.cam.retrieve_image(dimg, sl.VIEW.LEFT, sl.MEM.CPU, dres) == sl.ERROR_CODE.SUCCESS):
                    self.dshm.publish(dimg.get_data()[:, :, :3], ts, depth=dmat.get_data() / 1000)  # SDK depth is in mm
                    self.depth_n += 1
                    self.dlat.append(time.time_ns() - ts)
                    m = self.view_req[1]
                    if m != 'depth' and self.cam.retrieve_image(
                            mimg, sl.VIEW.CONFIDENCE if m == 'confidence' else sl.VIEW.NORMALS, sl.MEM.CPU, dres) == sl.ERROR_CODE.SUCCESS:
                        self.mshm.publish(mimg.get_data()[:, :, :3], ts)
                if os.path.exists(shm.snap_flag(self.a.serial)):
                    self.snapshot(ts)
            fw, fh = self.full
            pw = fw if full_req else min(fw, self.a.preview_width)
            res = sl.Resolution(pw, round(fh * pw / fw / 2) * 2)
            if self.cam.retrieve_image(mat, sl.VIEW.LEFT, sl.MEM.CPU, res) == sl.ERROR_CODE.SUCCESS:
                img = mat.get_data()[:, :, :3]  # BGRA -> BGR
                self.shm.publish(img, ts)
                v = self.view_req[0]
                if v != 'left' and self.cam.retrieve_image(
                        vmat, sl.VIEW.RIGHT if v == 'right' else sl.VIEW.SIDE_BY_SIDE, sl.MEM.CPU,
                        res if v == 'right' else sl.Resolution(2 * res.width, res.height)) == sl.ERROR_CODE.SUCCESS:
                    self.vshm.publish(vmat.get_data()[:, :, :3], ts)
                if self.ae and self.frames % 5 == 0:
                    upd = self.ae.update(float(img[::8, ::8].mean()))
                    if upd:
                        self.cam.set_camera_settings(V.EXPOSURE, upd[0])
                        self.cam.set_camera_settings(V.GAIN, upd[1])

    def snapshot(self, ts):
        """One full-resolution depth frame (and its image) in shm.snap_path, then the request file is removed."""
        full = sl.Resolution(*self.full)
        dm, im = sl.Mat(), sl.Mat()
        if (self.cam.retrieve_measure(dm, sl.MEASURE.DEPTH, sl.MEM.CPU, full) == sl.ERROR_CODE.SUCCESS
                and self.cam.retrieve_image(im, sl.VIEW.LEFT, sl.MEM.CPU, full) == sl.ERROR_CODE.SUCCESS):
            if self.sshm is None:
                self.sshm = shm.ShmWriter(shm.snap_path(self.a.serial), self.full[0] * self.full[1] * 7)
            self.sshm.publish(im.get_data()[:, :, :3], ts, depth=dm.get_data() / 1000)
            self.publish(snapshot={'ts_ns': ts, 'width': self.full[0], 'height': self.full[1], 'settings': self.dinit})
        try:
            os.unlink(shm.snap_flag(self.a.serial))
        except FileNotFoundError:
            pass

    def sensors_loop(self):
        """get_sensors_data_batch returns every IMU sample since the last call (400 Hz on a ZED 2i); magnetometer
        and barometer values repeat in each sample, so they are kept only when their timestamp moves."""
        last = {IMU: 0, MAG: 0, BARO: 0}
        while not self.stop.is_set():
            batch = []
            with self.cam_lock:
                if self.cam is not None:
                    self.cam.get_sensors_data_batch(batch)
            host = time.time_ns()
            for sd in batch:
                imu = sd.get_imu_data()
                t = imu.timestamp.get_nanoseconds()
                if t > last[IMU]:
                    last[IMU] = t
                    self.imu_n += 1
                    q = imu.get_pose().get_orientation().get()
                    self.quat = q  # the UI's orientation marker, through the status file
                    acc = imu.get_linear_acceleration()
                    g = [math.radians(v) for v in imu.get_angular_velocity()]
                    if self.w_imu:
                        self.w_imu.append(host, t, SYNC_UNKNOWN, pack_imu(t, acc, g, q))
                    self.ring.push(t, acc, g, q, self.mag_ut, self.baro_hpa, self.temps.get('imu', math.nan))
                m = sd.get_magnetometer_data()
                t = m.timestamp.get_nanoseconds()
                if m.is_available and t > last[MAG]:
                    last[MAG] = t
                    self.mag_ut = tuple(m.get_magnetic_field_calibrated())
                    if self.w_imu:
                        self.w_imu.append(host, t, SYNC_UNKNOWN, pack_mag(t, self.mag_ut))
                b = sd.get_barometer_data()
                t = b.timestamp.get_nanoseconds()
                if b.is_available and t > last[BARO]:
                    last[BARO] = t
                    self.baro_hpa = b.pressure / 100  # the SDK reports Pa
                    if self.w_imu:
                        self.w_imu.append(host, t, SYNC_UNKNOWN, pack_baro(t, self.baro_hpa))
            if batch:
                self.mag = mag_status(batch[-1].get_magnetometer_data())
                td = batch[-1].get_temperature_data()
                L = sl.SENSOR_LOCATION
                self.temps = {n: round(td.get(loc), 1) for n, loc in
                              (('imu', L.IMU), ('left', L.ONBOARD_LEFT), ('right', L.ONBOARD_RIGHT))}
            time.sleep(0.005)

    # --- main ---
    def worker(self, f):
        """Any exception in a thread stops the whole capture with that reason, so the SVO is still closed."""
        try:
            f()
        except Exception as e:  # noqa: BLE001 - reported in status, then a clean shutdown
            self.error = self.error or f'{f.__name__}: {type(e).__name__}: {e}'
            self.stop.set()

    def run(self):
        self.publish()  # state 'opening'
        try:
            err = self.open()
        except Exception as e:  # noqa: BLE001
            err = f'{type(e).__name__}: {e}'
        if err:
            self.close()
            return self.fail(err)
        if self.stop.is_set():  # signalled while opening
            self.close()
            self.publish(state='stopped')
            return 0
        threads = [threading.Thread(target=self.worker, args=(f,), name=f.__name__, daemon=True)
                   for f in (self.grab_loop, self.sensors_loop)]
        for t in threads:
            t.start()
        self.publish(state='running')
        hist = collections.deque([(time.monotonic(), 0, 0, 0)], maxlen=5)  # rates over the last 2 s

        def tick():
            for w in (self.w_imu, self.w_frame):
                if w:
                    w.flush()
            hist.append((time.monotonic(), self.frames, self.imu_n, self.depth_n))
            (t0, f0, i0, d0), (t1, f1, i1, d1) = hist[0], hist[-1]
            self.report(f1 - f0, i1 - i0, t1 - t0, d1 - d0)

        while not self.stop.wait(0.5):
            self.worker(tick)
        for t in threads:
            t.join(5)
        stuck = [t.name for t in threads if t.is_alive()]
        if stuck:  # closing the camera under a running grab could crash the SDK: leave it to process exit
            return self.fail(f'{self.error or "stopped"}; {", ".join(stuck)} did not finish')
        self.worker(lambda: self.report(0, 0, 0))  # SDK drop count, while the camera is open
        self.close()
        self.worker(lambda: self.report(0, 0, 0))  # final file sizes
        if self.error:
            return self.fail(self.error)
        self.publish(state='stopped')
        return 0

    def report(self, df, di, dt, dd=0):
        lat, self.lat = self.lat, []
        dlat, self.dlat = self.dlat, []
        kw = {'depth_latency_ms': round(sum(dlat) / len(dlat) / 1e6, 1) if dlat else None}
        if dt > 0:
            kw.update(fps=round(df / dt, 2), imu_hz=round(di / dt, 1), depth_fps=round(dd / dt, 1) if self.depth_on else 0.0)
        if lat:
            lat.sort()
            kw['latency_ms'] = {'min': round(lat[0] / 1e6, 2), 'mean': round(sum(lat) / len(lat) / 1e6, 2),
                                'max': round(lat[-1] / 1e6, 2)}
        sdk_drop = self.status['dropped_sdk']
        if self.cam_lock.acquire(blocking=False):  # never wait out a depth re-open: the status must keep coming
            try:
                if self.cam:
                    sdk_drop = self.drop_base + self.cam.get_frame_dropped_count()
            finally:
                self.cam_lock.release()
        exp = self.exposure
        self.publish(
            frames=self.frames, dropped_sdk=sdk_drop, dropped_gaps=self.gap_frames, dropped=max(sdk_drop, self.gap_frames), duplicates=self.duplicates,
            grab_errors=dict(self.errors), temperature_c=self.temps, imu_records=self.w_imu.packets if self.w_imu else 0,
            exposure_pct=exp[0], exposure_us=exp[1], gain=exp[2],
            imu_quat_xyzw=None if self.quat is None else [round(float(v), 5) for v in self.quat], mag=self.mag,
            svo_bytes=os.path.getsize(self.svo) if self.svo and os.path.exists(self.svo) else 0,
            rpk_bytes=sum(w.bytes for w in (self.w_imu, self.w_frame) if w), depth=self.depth_state(), depth_error=self.depth_err, **kw)

    def close(self):
        """Close everything that is open; each step is attempted even if an earlier one fails."""
        steps = []
        if self.cam:
            if self.a.record:
                steps.append(self.cam.disable_recording)
            steps.append(self.cam.close)
        steps += [w.close for w in (self.w_imu, self.w_frame) if w]
        steps += [w.close for w in (self.shm, self.ring, self.dshm, self.sshm, self.vshm, self.mshm) if w]
        for f in steps:
            try:
                f()
            except Exception as e:  # noqa: BLE001
                self.error = self.error or f'closing: {type(e).__name__}: {e}'
        self.cam = self.shm = self.ring = self.dshm = self.sshm = self.vshm = self.mshm = None


def main(argv=None):
    p = argparse.ArgumentParser(prog='lynx-zed', description=__doc__.split('\n\n')[0])
    p.add_argument('--serial', type=int, required=True)
    p.add_argument('--resolution', default='HD720')
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--out', help='session folder (needed with --record)')
    p.add_argument('--name', help='file stem, default zed_<serial>')
    p.add_argument('--record', action='store_true')
    p.add_argument('--exposure-cap-ms', type=float, default=8.0, help='0: SDK auto exposure, uncapped')
    p.add_argument('--preview-width', type=int, default=960, help='0: full resolution')
    a = p.parse_args(argv)
    a.name = a.name or f'zed_{a.serial}'
    if a.record and not a.out:
        p.error('--record needs --out')
    other = running_pid(a.serial)
    if other:  # its status file is not ours to overwrite
        print(f'lynx-zed {a.serial}: already running as pid {other}', file=sys.stderr)
        return 1
    c = Capture(a)
    signal.signal(signal.SIGTERM, lambda *_: c.stop.set())
    signal.signal(signal.SIGINT, lambda *_: c.stop.set())
    if sl is None:
        return c.fail('ZED SDK not installed (pyzed not importable by this python)')
    return c.run()


if __name__ == '__main__':
    sys.exit(main())
