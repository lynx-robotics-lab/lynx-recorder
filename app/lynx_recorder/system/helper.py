"""Calls to the root helper (`lynx-rig-helper`, through pkexec) with QProcess, so the GUI never blocks, plus the PTP lifecycle.

Lifecycle (design.md section 9): on open, `ptp status`; if ptp4l already runs (ours or outside) do nothing, else `ptp start`.
On close, `ptp stop` only if the app started it, "Keep PTP running after closing" is off, nothing was running outside,
and no recording is left running in the background. Tests point `LYNX_HELPER` at a fake script (honoured only when
`LYNX_TESTING=1`, and then it is run directly: pkexec is never used and the installed helper is never touched).
"""
import json
import os
import re

from PySide6.QtCore import QProcess

from .. import system_checks

HELPER = '/usr/libexec/lynx-recorder/lynx-rig-helper'
PKEXEC = '/usr/bin/pkexec'
NOT_INSTALLED = 'Install the Lynx Recorder .deb package to fix this from the app'
ROLES = {'MASTER': 'master', 'SLAVE': 'slave'}  # helper portState -> subtitle role; anything else says nothing
SERIAL_ROLES = ('sbg', 'vectornav', 'witmotion', 'gnss2', 'imu2')  # /dev/lynx-<role>; keep in step with the helper's ROLES
SERIAL_TTY = re.compile(r'tty(USB|ACM)[0-9]{1,3}')
_live = set()  # running QProcesses (keeps them referenced; `settle` waits for them)
# pkexec exit codes for "auth dialog dismissed" and "not authorized". After one, background polls (the Sync tab's PTP role)
# stop calling the helper, so a user not yet in the lynx-recorder group (no re-login since install) is not asked for a
# password every few seconds; buttons the user clicks still ask.
PKEXEC_DENIED = (126, 127)
NO_AUTH = 'Not in the lynx-recorder group yet: reboot once after installing (a re-login is not enough when user lingering is on)'
denied = False


def in_group(name='lynx-recorder'):
    """Whether this process holds the group polkit lets run the helper without a password. Not yet after install
    until a re-login, and with lingering (`loginctl enable-linger`) not until a reboot: the user's systemd manager,
    and so GNOME and every app it starts, keeps the old group list."""
    import grp
    try:
        return grp.getgrnam(name).gr_gid in os.getgroups()
    except KeyError:
        return False


def _program():
    if os.environ.get('LYNX_TESTING') == '1':
        p = os.environ.get('LYNX_HELPER')
        return [p] if p and os.access(p, os.X_OK) else None
    return [PKEXEC, HELPER] if os.access(HELPER, os.X_OK) and os.access(PKEXEC, os.X_OK) else None


def installed():
    return _program() is not None


def parse(out, code, err=''):
    """The helper's one JSON line from its stdout, or a failure dict when it printed none (pkexec refused, crash)."""
    for line in reversed(out.splitlines()):
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if isinstance(d, dict):
            return d
    return {'ok': False, 'detail': (err.strip().splitlines() or [f'helper failed (exit {code})'])[0]}


def run(args, done=None):
    """Start the helper with `args` (strings); `done(reply dict)` runs on the GUI thread. Not installed: replies at once
    with `{'ok': False, 'missing': True}`."""
    prog = _program()
    if prog is None:
        if done:
            done({'ok': False, 'missing': True, 'detail': NOT_INSTALLED})
        return
    p = QProcess()
    _live.add(p)
    fired = []

    def fin(code=127, _status=None):
        if fired:
            return
        fired.append(1)
        _live.discard(p)
        r = parse(bytes(p.readAllStandardOutput()).decode(errors='replace'), code, bytes(p.readAllStandardError()).decode(errors='replace'))
        p.deleteLater()
        if prog[0] == PKEXEC and code in PKEXEC_DENIED and 'action' not in r:
            global denied
            denied = True
            r['detail'] = NO_AUTH
        if done:
            done(r)

    p.finished.connect(fin)
    p.errorOccurred.connect(lambda e: fin() if e == QProcess.FailedToStart else None)
    p.start(prog[0], [*prog[1:], *map(str, args)])


def serial_pin(role, tty, done=None):
    """Pin `tty`'s adapter (by its USB serial number) to /dev/lynx-<role>. Refuses an unknown role or a malformed tty name
    before anything runs; `done(reply)` as in `run`."""
    if role not in SERIAL_ROLES or not SERIAL_TTY.fullmatch(tty):
        if done:
            done({'ok': False, 'detail': f'cannot pin {role!r} to {tty!r}'})
        return
    run(['serial', 'pin', role, tty], done)


def settle(ms=8000):
    """Wait (bounded) for running helper calls; used on close, when the event loop is about to go away."""
    while _live:
        p = next(iter(_live))
        if not p.waitForFinished(ms):
            _live.discard(p)


class Ptp:
    def __init__(self, settings):
        self.settings = settings
        self.started = False  # this app started ptp4l
        self.outside = False  # ptp4l was started some other way: never stopped by us
        self.role = None  # last `portState` the helper reported (MASTER, SLAVE, unknown...)
        self._asking = False

    def nic(self):
        return system_checks.rig_nic(self.settings)

    def open(self):
        if not installed():
            return
        nic = self.nic()
        run(['ptp', 'status', nic], lambda r: self._opened(r, nic))

    def _opened(self, r, nic):
        d = r.get('detail')
        if not (r.get('ok') and isinstance(d, dict)):
            return
        self.role = d.get('role')
        if d.get('active') or d.get('outside'):
            self.outside = bool(d.get('outside'))
            return
        run(['ptp', 'start', nic], lambda r: setattr(self, 'started', bool(r.get('ok'))))

    def refresh_role(self, done):
        """Ask for the role again (the Sync tab, while visible); `done()` after it is stored. One call at a time."""
        if self._asking or not installed() or denied or (os.environ.get('LYNX_TESTING') != '1' and not in_group()):
            return  # a background poll must never pop a password dialog
        self._asking = True

        def got(r):
            self._asking = False
            if r.get('ok') and isinstance(r.get('detail'), dict):
                self.role = r['detail'].get('role')
                done()
        run(['ptp', 'status', self.nic()], got)

    def close(self, keep_running=False):
        """`keep_running`: a recording stays up in the background, so it keeps its clock."""
        settle()  # a start still in flight finishes first, so it can be stopped
        if self.started and not self.settings.keep_ptp and not self.outside and not keep_running:
            run(['ptp', 'stop', self.nic()])
            settle()
        self.started = False
