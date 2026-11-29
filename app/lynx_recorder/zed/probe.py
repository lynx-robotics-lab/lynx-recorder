"""Find the interpreter that can import pyzed (the ZED SDK installs it for the system python3), and list cameras
through it. The app's own venv never imports pyzed."""
import json
import os
import shutil
import subprocess

_LIST = (
    'import json, pyzed.sl as sl\n'
    'print(json.dumps([{"serial": d.serial_number, "model": str(d.camera_model), "state": str(d.camera_state),'
    ' "path": d.path} for d in sl.Camera.get_device_list()]))'
)


def candidates():
    env = os.environ.get('LYNX_ZED_PYTHON')
    return [p for p in (env, '/usr/bin/python3', shutil.which('python3')) if p]


def find_python(timeout=10):
    """First candidate that imports pyzed.sl, or None. LYNX_ZED_PYTHON, then /usr/bin/python3, then python3 on PATH."""
    for py in dict.fromkeys(candidates()):
        try:
            r = subprocess.run([py, '-c', 'import pyzed.sl'], capture_output=True, timeout=timeout)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if r.returncode == 0:
            return py
    return None


def list_cameras(python=None, timeout=15):
    """[{serial, model, state, path}] of connected ZEDs, or None when no interpreter has the SDK."""
    py = python or find_python()
    if not py:
        return None
    r = subprocess.run([py, '-c', _LIST], capture_output=True, text=True, timeout=timeout)
    if r.returncode:
        raise RuntimeError(f'listing ZED cameras failed: {r.stderr.strip()[-500:]}')
    return json.loads(r.stdout.strip().splitlines()[-1])
