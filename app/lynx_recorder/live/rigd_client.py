"""Starts, watches and stops `rigd` (preview or record) as a detached child, and adopts one that is already running.

rigd outlives the UI: a recording keeps going when the app is killed, and the next `RigdClient` finds it again through
`rigd.pid` / `status.json` in the runtime dir. The status file is polled every 500 ms (never trusted when its `pid`
is not ours). Switching modes (preview -> record, record -> preview) is a SIGINT, a wait for the exit and a new start,
all driven by the poll timer so the GUI never blocks.
"""
import glob
import json
import os
import re
import shlex
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

from PySide6.QtCore import QObject, QTimer, Signal

from ..settings import STREAM_NAMES, ZED_STREAM, app_dir, order_streams, runtime_dir, zed_python

RESPONSE_S = 5  # a `running` status file not rewritten for this long (rigd writes it every second) means rigd is stuck
SEP = '=== rigd launch'
STOP_WAIT_S = 10  # a stop that takes longer is reported, never forced (a kill could cut a session short)
EXIT_MESSAGES = {2: 'port busy', 3: 'disk full', 4: 'sensor not found'}


def alive(pid):
    """`pid` is a running rigd (not a reused pid, not a zombie waiting to be reaped)."""
    try:
        comm = Path(f'/proc/{pid}/comm').read_text().strip()
        state = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[0]
    except (OSError, IndexError):
        return False
    return comm == 'rigd' and state != 'Z'


def pid_of(path):
    try:
        return int(Path(path).read_text().strip())
    except (OSError, ValueError):
        return None


def read_json(path):
    try:
        v = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None
    return v if isinstance(v, dict) else None


def safe_name(name):
    """Folder suffix rigd gets: letters, digits, `_` and `-`; anything else becomes `_`. Empty becomes `session`."""
    return re.sub(r'[^A-Za-z0-9_-]+', '_', name.strip()).strip('_') or 'session'


def run_cameras(selected, cameras):
    """The enabled cameras with a selected stream."""
    return [c for c in cameras if c['enabled'] and {f"zed_{c['serial']}_imu", f"zed_{c['serial']}_frame"} & set(selected)]


USB_SERIAL = '/sys/bus/usb-serial/devices'  # rigd looks for the SBG on these ttyUSB ports


def sbg_detected(raw):
    """A USB serial port the SBG could be on is plugged in, or rigd already reads the SBG."""
    return bool((raw.get('sbg') or {}).get('connected') or glob.glob(USB_SERIAL + '/ttyUSB*'))


def streams_args(selected, cameras=()):
    """rigd's `--streams` (unknown names and streams of cameras not running dropped, rigd's own order) and one `--zed` per
    camera to run (with the interpreter and package dir lynx-zed needs)."""
    on = {str(c['serial']) for c in run_cameras(selected, cameras)}
    names = [n for n in order_streams(selected) if not ZED_STREAM.match(n) or ZED_STREAM.match(n)[1] in on]
    args = ['--streams', ','.join(names or STREAM_NAMES)]  # only streams of a disabled camera: rigd needs something
    for c in run_cameras(selected, cameras):
        args += ['--zed', f"{c['serial']}:{c['resolution']}:{c['fps']}"]
    return args + (['--zed-python', zed_python(), '--zed-app-dir', app_dir()] if on else [])


class RigdClient(QObject):
    changed = Signal(dict)  # view(), after every poll and every action
    ended = Signal(str)  # session folder of a recording that has just ended

    def __init__(self, settings, interval=500, parent=None):
        super().__init__(parent)
        self.settings = settings
        rt = self.rt = runtime_dir()
        self.sock, self.status_file, self.pid_file, self.log = (rt / n for n in ('tap.sock', 'status.json', 'rigd.pid', 'rigd.log'))
        self.pid = self.proc = self.pending = self.stop_t = None
        self.mode, self.message, self.detail, self.last, self.unresponsive = None, '', '', None, False
        self.carry_lock = False  # the Hesai lock the stopping preview reported, handed to the recording that follows
        self.skip = set()  # streams selected but left out of the next recording (an SBG that is not plugged in)
        self.hold = ''  # non-empty: why rigd may not start now (another program has a sensor port, e.g. the SBG save)
        self._adopt()
        self.timer = QTimer(self, interval=interval, timeout=self.poll)
        self.timer.start()
        self._read()

    # ---------------------------------------------------------------- what is running
    def _adopt(self):
        """A rigd left running by an earlier UI (or one still starting): its pid file, else its status file."""
        st = read_json(self.status_file) or {}
        pid = pid_of(self.pid_file)
        if not (isinstance(pid, int) and alive(pid)):  # a stale pid file must not hide a rigd that is still starting
            pid = st.get('pid')
        if isinstance(pid, int) and alive(pid):
            self.pid = pid
            self.mode = st.get('mode') if st.get('pid') == pid else None
            if self.mode not in ('preview', 'record'):  # no status yet: its own command line says
                try:
                    argv = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
                except OSError:
                    argv = []
                self.mode = 'record' if b'record' in argv else 'preview'

    def _read(self):
        st = read_json(self.status_file)
        self.last = st if st and st.get('pid') == self.pid else None
        try:
            age = time.time() - self.status_file.stat().st_mtime
        except OSError:
            age = 0
        self.unresponsive = bool(self.last and self.last.get('state') == 'running' and age > RESPONSE_S)

    def view(self):
        raw = self.last or {}
        if self.pid is None:
            state = 'failed' if self.message else 'idle'
        elif self.stop_t is not None or raw.get('state') == 'stopping':
            state = 'stopping'
        else:
            state = 'running' if raw.get('state') == 'running' else 'starting'
        return {'state': state, 'mode': self.mode if self.pid else None, 'raw': raw, 'message': self.message or ('rigd not responding' if self.unresponsive else ''),
                'detail': self.detail, 'pid': self.pid, 'session_dir': raw.get('session_dir')}

    # ---------------------------------------------------------------- actions
    def command(self, mode, name=None):
        s = self.settings
        cmd = [s.rigd_path, mode]
        if mode == 'record':
            cmd += ['--root', s.recordings_root, '--name', safe_name(name or '')]
        cmd += ['--tap', str(self.sock), '--status-file', str(self.status_file), '--pid-file', str(self.pid_file),
                '--hesai-ip', s.hesai_ip, '--livox-ip', s.livox_ip, '--host-ip', s.host_ip,
                *streams_args([n for n in s.streams if not (mode == 'record' and n in self.skip)], s.cameras)]
        if mode == 'record' and self.carry_lock:  # the preview just saw it locked: the recording's first seconds are not unsynced
            cmd.append('--hesai-was-locked')
        return cmd + shlex.split(os.environ.get('LYNX_RIGD_EXTRA_ARGS', '') if os.environ.get('LYNX_TESTING') == '1' else '')  # test hook (replay a pcap), honoured only under LYNX_TESTING=1

    def start(self, mode, name=None):
        """Run `mode` ('preview' or 'record'): stops whatever runs now first (async) and then starts it."""
        if self.pid is not None:
            if self.mode == mode and mode in ('preview', 'record'):  # already there (a second Record must not restart it)
                return
            raw = self.view()['raw']
            self.carry_lock = (mode == 'record' and self.mode == 'preview'
                               and ((raw.get('hesai') or {}).get('sync') or {}).get('state') == 'ptp_locked')
            # what the Streams boxes show is what is recorded: an SBG with no port to be on (its box greyed out) is left out
            self.skip = {'sbg'} if mode == 'record' and self.mode == 'preview' and not sbg_detected(raw) else set()
            self.pending = (mode, name)
            self._signal_stop()
        else:
            self._launch(mode, name)

    def stop(self, back_to_preview=True):
        """Stop what runs (SIGINT); a recording then returns to preview unless `back_to_preview` is False."""
        if self.pid is not None:
            self.pending = ('preview', None) if back_to_preview and self.mode == 'record' else None
            self._signal_stop()

    def restart_preview(self):
        """Stop a running preview and start it again (new addresses); a recording is never touched."""
        if self.pid is not None and self.mode == 'preview':
            self.stop(False)
            self.pending = ('preview', None)

    def stop_sync(self, timeout=STOP_WAIT_S):
        """Stop and wait for the exit (app quit). True if rigd is gone."""
        self.stop(False)
        end = time.monotonic() + timeout
        while self.pid is not None and time.monotonic() < end:
            time.sleep(0.05)
            self.poll()
        return self.pid is None

    def _signal_stop(self):
        try:
            os.kill(self.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        self.stop_t = time.monotonic()
        self.changed.emit(self.view())

    def _launch(self, mode, name):
        if self.hold:
            self.message, self.detail = f'cannot start rigd: {self.hold}', ''
            self.changed.emit(self.view())
            return
        self.message = self.detail = ''
        # a stale `failed` status must not read as this run's, but files naming a live rigd stay
        for f, pid in ((self.pid_file, pid_of(self.pid_file)), (self.status_file, (read_json(self.status_file) or {}).get('pid'))):
            if not (isinstance(pid, int) and alive(pid)):
                f.unlink(missing_ok=True)
        cmd = self.command(mode, name)
        self.carry_lock, self.skip = False, set()
        try:
            with open(self.log, 'ab') as log:
                log.write(f"{SEP} {datetime.now(timezone.utc).isoformat(timespec='seconds')} ===\n".encode())
                log.flush()
                self.proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                             stderr=log, start_new_session=True)
        except OSError as e:
            self.message, self.proc = f'cannot start rigd: {e}', None
            self.changed.emit(self.view())
            return
        self.pid, self.mode, self.stop_t, self.last = self.proc.pid, mode, None, None
        self.changed.emit(self.view())

    def close(self):
        """Stop polling; rigd (a recording especially) keeps running."""
        self.timer.stop()

    # ---------------------------------------------------------------- poll
    def poll(self):
        if self.pid is None:
            return
        rc = self.proc.poll() if self.proc else None
        gone = rc is not None if self.proc else not alive(self.pid)
        if gone:
            self._ended(rc)
            return
        self._read()
        if self.stop_t is not None and not self.message and time.monotonic() - self.stop_t > STOP_WAIT_S:
            self.message = f'rigd is slow to stop (pid {self.pid})'
        self.changed.emit(self.view())

    def _log_tail(self):
        try:
            lines = self.log.read_text(errors='replace').splitlines()
            last = max((i for i, l in enumerate(lines) if l.startswith(SEP)), default=-1)  # this launch's lines only
            return '; '.join(lines[last + 1:][-3:])
        except OSError:
            return ''

    def _ended(self, rc):
        raw = read_json(self.status_file)
        raw = raw if raw and raw.get('pid') == self.pid else None
        failed = raw and raw.get('state') == 'failed'
        session = (raw or {}).get('session_dir') or (self.last or {}).get('session_dir')
        code = rc if rc is not None else (raw.get('exit_code') if failed else 0 if raw is None else -1)
        if self.stop_t is not None and code in (-signal.SIGINT, 128 + signal.SIGINT):  # our own stop, killed by the SIGINT before rigd's handler was up
            code = 0
        if code:
            self.detail = (raw or {}).get('error') or self._log_tail()
            base = EXIT_MESSAGES.get(code) or ('rigd stopped unexpectedly' if code < 0 else f'rigd failed (exit {code})')
            self.message = f'{base}: {self.detail}' if code == 2 and self.detail else base
        pending, mode = self.pending, self.mode
        self.pid = self.proc = self.pending = self.stop_t = self.last = None
        self.mode = None
        if mode == 'record' and session:
            self.ended.emit(str(session))
        if pending and not code:
            self._launch(*pending)
        else:
            self.changed.emit(self.view())
