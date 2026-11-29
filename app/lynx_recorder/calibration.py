"""Livox -> Hesai extrinsic store: `calibration.json` (latest) plus `calibrations/<utc>.json` history.

`calibration.json` is flat (`x, y, z` in metres, `roll, pitch, yaw` in radians, plus `utc`, `note`, `metrics`):
rigd copies it verbatim into each session, and `rigpy.fuse_transform` reads those six keys directly.
Camera extrinsics live beside them under `cameras: {serial: {...}}` (`save_camera`); a new lidar calibration keeps them.
"""
import json
import math
import os
from datetime import datetime, timezone
from pathlib import Path

from .settings import config_dir

KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
HESAI_LIVOX = Path('/home/mt-labpc/HESAI lidar/hesai_livox/extrinsic.json')  # the pre-app calibration, imported once


def valid(cal):
    """`cal` if it is a usable extrinsic (all six keys finite numbers), else None (treated as uncalibrated)."""
    def ok(v):
        try:
            return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        except OverflowError:  # a huge JSON int
            return False
    return cal if isinstance(cal, dict) and all(ok(cal.get(k)) for k in KEYS) else None


def _write(path, obj):
    """Atomic: temp file in the same folder, fsync, rename."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.tmp')
    with open(tmp, 'w') as f:
        json.dump(obj, f, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def save_new(extrinsic, metrics, note=''):
    """Store a new calibration: `calibration.json` first, then the history entry, each written atomically. Returns it."""
    now = datetime.now(timezone.utc)
    entry = {k: float(extrinsic[k]) for k in KEYS}
    entry.update(utc=now.isoformat(timespec='milliseconds').replace('+00:00', 'Z'), note=note, metrics=dict(metrics or {}))
    if (cams := _raw().get('cameras')):
        entry['cameras'] = cams
    _write(config_dir() / 'calibration.json', entry)  # first: the active file is never behind the history
    _write(config_dir() / 'calibrations' / f"{now.strftime('%Y-%m-%dT%H-%M-%S.%f')}Z.json", entry)
    return entry


def _raw():
    """calibration.json as a dict ({} when absent or unreadable)."""
    try:
        v = json.loads((config_dir() / 'calibration.json').read_text())
    except (OSError, ValueError):
        return {}
    return v if isinstance(v, dict) else {}


def cameras():
    """{serial (str): camera entry} from calibration.json."""
    c = _raw().get('cameras')
    return c if isinstance(c, dict) else {}


def save_camera(serial, entry):
    """Store camera `serial`'s calibration under `cameras`, keeping every other key (the lidar extrinsic). Atomic."""
    load_latest()  # a first run imports the lidar extrinsic before this file exists
    cal = _raw()
    cal['cameras'] = {**(cal.get('cameras') if isinstance(cal.get('cameras'), dict) else {}), str(serial): entry}
    _write(config_dir() / 'calibration.json', cal)
    return cal


def load_latest():
    """The current calibration dict, or None. On first run imports hesai_livox's extrinsic.json if present."""
    p = config_dir() / 'calibration.json'
    if not p.exists():
        try:  # a damaged source or an unwritable config dir means uncalibrated, never a crash
            src = valid(json.loads(HESAI_LIVOX.read_text())) if HESAI_LIVOX.exists() else None
            if not src:
                return None
            mtime = datetime.fromtimestamp(HESAI_LIVOX.stat().st_mtime, timezone.utc).isoformat(timespec='seconds').replace('+00:00', 'Z')
            return save_new(src, {'source': 'imported', 'fitness_ref': src.get('fitness_10cm'), 'rmse_ref': src.get('rmse'),
                                  'file_mtime': mtime}, 'imported from hesai_livox')
        except (OSError, ValueError):
            return None
    try:
        return valid(json.loads(p.read_text()))
    except (OSError, ValueError):
        return None


def history():
    """Every stored calibration, newest first."""
    out = []
    for f in sorted((config_dir() / 'calibrations').glob('*.json'), reverse=True):
        try:
            out.append(json.loads(f.read_text()))
        except (OSError, ValueError):
            continue
    return out
