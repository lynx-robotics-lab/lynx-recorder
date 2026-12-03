"""User settings: `$XDG_CONFIG_HOME/lynx-recorder/settings.ini` (QSettings, INI format)."""
import json
import logging
import os
import re
from pathlib import Path

from PySide6.QtCore import QSettings, QStandardPaths

ORG, APP = 'Lynx Robotics Lab', 'Lynx Recorder'
REPO = Path(__file__).resolve().parents[2]
DEFAULTS = {
    'theme': 'Black',
    'recordings_root': str(Path.home() / 'LidarRecordings'),
    'sensors/hesai_ip': '192.168.1.201',
    'sensors/livox_ip': '192.168.1.3',
    'sensors/host_ip': '192.168.1.100',
    'sensors/nic': '',  # empty: /etc/lynx-recorder/rig-nic, else the interface holding host_ip
}


STREAM_NAMES = ('hesai', 'livox_points', 'livox_imu', 'sbg')  # what rigd can record today, in its `--streams` order
ZED_STREAM = re.compile(r'zed_(\d+)_(imu|frame)$')  # per camera; both are recorded together


def zed_streams(serial):
    return [f'zed_{serial}_imu', f'zed_{serial}_frame']


def valid_stream(name):
    return name in STREAM_NAMES or bool(ZED_STREAM.match(name))


def order_streams(names):
    """`names` in rigd's order: STREAM_NAMES first, then the ZED streams by name; unknown names dropped."""
    return [n for n in STREAM_NAMES if n in names] + sorted({n for n in names if ZED_STREAM.match(n)})


def zed_python():
    """The interpreter given to rigd for lynx-zed: $LYNX_ZED_PYTHON, else the system python3 the ZED SDK installs into."""
    return os.environ.get('LYNX_ZED_PYTHON') or '/usr/bin/python3'


def app_dir():
    """The directory holding the `lynx_recorder` package (lynx-zed's PYTHONPATH)."""
    return str(Path(__file__).resolve().parents[1])


def config_dir() -> Path:
    """`~/.config/lynx-recorder` (honours XDG_CONFIG_HOME)."""
    return Path(QStandardPaths.writableLocation(QStandardPaths.GenericConfigLocation)) / 'lynx-recorder'


def runtime_dir() -> Path:
    """`$XDG_RUNTIME_DIR/lynx-recorder` (rigd status, pid and log files, the tap socket); created 0700."""
    base = os.environ.get('XDG_RUNTIME_DIR') or f'/tmp/lynx-recorder-{os.getuid()}'
    d = Path(base) / 'lynx-recorder'
    d.mkdir(mode=0o700, parents=True, exist_ok=True)
    return d


class Settings:
    def __init__(self):
        self.q = QSettings(str(config_dir() / 'settings.ini'), QSettings.IniFormat)

    def _get(self, key):
        return str(self.q.value(key, DEFAULTS.get(key)))

    def _set(self, key, value):
        self.q.setValue(key, value)
        self._sync()

    def _sync(self):
        self.q.sync()
        if self.q.status() != QSettings.NoError:
            logging.warning('could not save settings to %s (%s)', self.q.fileName(), self.q.status())

    theme = property(lambda s: 'White' if s._get('theme') == 'White' else 'Black', lambda s, v: s._set('theme', v))
    recordings_root = property(lambda s: s._get('recordings_root'), lambda s, v: s._set('recordings_root', str(v)))
    hesai_ip = property(lambda s: s._get('sensors/hesai_ip'), lambda s, v: s._set('sensors/hesai_ip', v))
    livox_ip = property(lambda s: s._get('sensors/livox_ip'), lambda s, v: s._set('sensors/livox_ip', v))
    host_ip = property(lambda s: s._get('sensors/host_ip'), lambda s, v: s._set('sensors/host_ip', v))

    nic = property(lambda s: s._get('sensors/nic'), lambda s, v: s._set('sensors/nic', v))

    @property
    def streams(self):
        """Streams to record and preview (STREAM_NAMES and zed_<serial>_imu/_frame), the lidars and SBG by default."""
        v = self.q.value('record/streams')
        return order_streams(str(v).split(',')) or list(STREAM_NAMES)  # none saved or none valid: all

    @streams.setter
    def streams(self, names):
        self._set('record/streams', ','.join(order_streams(names)))

    @property
    def cameras(self):
        """Configured ZED cameras: [{'serial': int, 'resolution': str, 'fps': int, 'enabled': bool}], [] by default."""
        try:
            v = json.loads(str(self.q.value('zed/cameras', '[]')))
        except ValueError:
            return []
        out = []
        for c in v if isinstance(v, list) else []:
            try:
                out.append({'serial': int(c['serial']), 'resolution': str(c['resolution']), 'fps': int(c['fps']),
                            'enabled': bool(c.get('enabled', True))})
            except (KeyError, TypeError, ValueError):
                continue
        return out

    @cameras.setter
    def cameras(self, cams):
        self._set('zed/cameras', json.dumps(list(cams)))

    def camera(self, serial):
        return next((c for c in self.cameras if c['serial'] == int(serial)), None)

    @property
    def keep_ptp(self):
        """Leave ptp4l running when the app closes (default off)."""
        return str(self.q.value('ptp/keep', False)).lower() == 'true'

    @keep_ptp.setter
    def keep_ptp(self, v):
        self._set('ptp/keep', bool(v))

    @property
    def autostart_preview(self):
        """Start the live preview when the app opens (default on)."""
        return str(self.q.value('live/autostart', True)).lower() != 'false'

    @autostart_preview.setter
    def autostart_preview(self, v):
        self._set('live/autostart', bool(v))

    @property
    def rigd_path(self):
        """`$LYNX_RIGD`, else the saved path, else the repo's release build."""
        return os.environ.get('LYNX_RIGD') or self.q.value('rigd_path') or str(REPO / 'core/target/release/rigd')

    @rigd_path.setter
    def rigd_path(self, v):
        self._set('rigd_path', str(v))

    def _json(self, key):
        """A dict saved as JSON under `key`, {} when none or unreadable."""
        try:
            d = json.loads(str(self.q.value(key, '')))
        except ValueError:
            return {}
        return d if isinstance(d, dict) else {}

    @property
    def point_style(self):
        """The shared point display style (pointstyle.PointStyle.to_dict) as saved, {} when none or unreadable."""
        return self._json('points/style')

    @point_style.setter
    def point_style(self, d):
        self._set('points/style', json.dumps(d))

    @property
    def board(self):
        """The ChArUco board spec (calib.board.BoardSpec as a dict) as saved, {} when none or unreadable."""
        return self._json('calib/board')

    @board.setter
    def board(self, d):
        self._set('calib/board', json.dumps(d))

    @property
    def board_paper(self):
        return 'A4' if self._get('calib/board_paper') == 'A4' else 'A3'

    @board_paper.setter
    def board_paper(self, v):
        self._set('calib/board_paper', v)

    def point_color(self, mode, key):
        """User-chosen '#rrggbb' for sensor `key` ('hes'/'liv') in `mode`, or None for the theme default."""
        return self.q.value(f'points/{mode}/{key}') or None

    def set_point_color(self, mode, key, hexc):
        """Save a point colour; None resets to the theme default."""
        if hexc is None:
            self.q.remove(f'points/{mode}/{key}')
            self._sync()
        else:
            self._set(f'points/{mode}/{key}', hexc)

    @property
    def live_viewer(self):
        """The Live tab's viewer: 0 lidar + cameras, 1 cameras, 2 IMU."""
        try:
            return min(2, max(0, int(self.q.value('live/viewer', 0))))
        except (TypeError, ValueError):
            return 0

    @live_viewer.setter
    def live_viewer(self, i):
        self._set('live/viewer', int(i))

    @property
    def live_zed_cloud(self):
        """ZED POINTS IN 3D on the Live tab: calibrated cameras' depth points in the lidar view."""
        return str(self.q.value('live/zed_cloud', 'false')).lower() == 'true'

    @live_zed_cloud.setter
    def live_zed_cloud(self, on):
        self._set('live/zed_cloud', bool(on))

    @property
    def live_split(self):
        """The lidar | camera strip divider: {'orient': 'right' or 'bottom', 'sizes': [lidar px, strip px]}, {} = defaults."""
        return self._json('live/split')

    @live_split.setter
    def live_split(self, d):
        self._set('live/split', json.dumps(d))

    VIEW_MODES = ('image', 'depth', 'cloud', 'sbs')  # the Cameras viewer's per-camera modes; all but 'image' compute depth

    def view_mode(self, serial):
        """Camera `serial`'s Cameras-viewer mode, 'image' (no depth computed) until the user picks another."""
        m = self._json('zed/view_modes').get(str(serial))
        return m if m in self.VIEW_MODES else 'image'

    def set_view_mode(self, serial, mode):
        self._set('zed/view_modes', json.dumps({**self._json('zed/view_modes'), str(serial): mode}))

    def depth_settings(self, serial):
        """Camera `serial`'s depth preview settings (zed.depth.DEFAULTS until changed), complete and clamped."""
        from .zed.depth import normalize
        return normalize(self._json('zed/depth').get(str(serial)))

    def set_depth_settings(self, serial, d):
        from .zed.depth import normalize
        self._set('zed/depth', json.dumps({**self._json('zed/depth'), str(serial): normalize(d)}))

    def cam_view(self, serial):
        """Camera `serial`'s (VIEW, MEASURE) in the Cameras viewer (zed.shm.VIEWS / MEASURES), ('left', 'depth') at first."""
        from .zed.shm import MEASURES, VIEWS
        d = self._json('zed/cam_view').get(str(serial))
        d = d if isinstance(d, dict) else {}
        return (d['view'] if d.get('view') in VIEWS else 'left', d['measure'] if d.get('measure') in MEASURES else 'depth')

    def set_cam_view(self, serial, view, measure):
        self._set('zed/cam_view', json.dumps({**self._json('zed/cam_view'), str(serial): {'view': view, 'measure': measure}}))

    CAMS_WS = {'layout': 'one', 'active': None, 'shading': False, 'lidar': False, 'imu': True, 'voxel': False,
               'point_size': 2.0, 'hidden': [], 'split': []}

    @property
    def cams_ws(self):
        """The Cameras viewer's own options (CAMS_WS keys): ONE / ALL, the active camera, the point-cloud tickboxes, point
        size, cameras hidden from the cloud, the image | cloud divider."""
        d = self._json('zed/cams_ws')
        out = dict(self.CAMS_WS)
        for k, v in d.items():
            if k in out and (v is None or isinstance(v, type(out[k])) or (k == 'active' and isinstance(v, int))
                             or (k == 'point_size' and isinstance(v, (int, float)))):
                out[k] = v
        out['layout'] = out['layout'] if out['layout'] in ('one', 'all') else 'one'
        out['point_size'] = min(10.0, max(1.0, float(out['point_size'])))
        return out

    @cams_ws.setter
    def cams_ws(self, d):
        self._set('zed/cams_ws', json.dumps(d))
