"""`python -m lynx_recorder [--shots DIR]`.

--shots renders every tab in both modes to DIR/<mode>_<n>_<tab>.png and exits. GL viewports are
pasted in from grabFramebuffer(), because window.grab() leaves them blank under the offscreen
platform. GL needs an X display (DISPLAY, or xvfb-run in CI).

The shots never touch the real rig or the user's settings: they run with a throw-away config and runtime dir,
Live shows rigd replaying `fixtures/raw/golden.pcap` (else a generated test pcap), Replay shows the soak30
recording from ~/LidarRecordings (read-only) when it is there.
"""
import argparse
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from PySide6.QtCore import QLockFile, QPoint
from PySide6.QtGui import QPainter
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtWidgets import QApplication, QMessageBox

from . import calibration, fonts
from .main_window import TABS, MainWindow
from .settings import APP, ORG, REPO, Settings, runtime_dir
from .viewport import grab_with_children


def grab(win):
    """Screenshot of `win`, including any visible QOpenGLWidget content and the widgets on top of it."""
    pm = win.grab()
    p = QPainter(pm)
    for gl in win.findChildren(QOpenGLWidget):
        if gl.isVisible():
            p.drawImage(gl.mapTo(win, QPoint(0, 0)), grab_with_children(gl))
    p.end()
    return pm


SOAK = Path.home() / 'LidarRecordings/2026-11-25_10-49-44_soak30'
GOLDEN = REPO / 'fixtures/raw/golden.pcap'


def pump(app, cond, timeout):
    """Run the event loop until `cond()` or `timeout` seconds; True if `cond` held."""
    end = time.monotonic() + timeout
    while not cond() and time.monotonic() < end:
        app.processEvents()
        time.sleep(0.01)
    return bool(cond())


def replay_args(tmp):
    """`--replay-pcap` arguments for rigd: the golden capture, else the generated test pcap (no lidars either way)."""
    corr = SOAK / 'hesai_correction.dat'
    if GOLDEN.exists():
        pcap = GOLDEN
    else:
        r = subprocess.run(['cargo', 'run', '-q', '--release', '-p', 'rig-tools', '--example', 'mini_session', '--', str(tmp)],
                           cwd=REPO / 'core', check=True, capture_output=True, text=True)
        pcap, session = (Path(x) for x in r.stdout.split())
        corr = corr if corr.exists() else session / 'hesai_correction.dat'
    return ['--replay-pcap', str(pcap), '--replay-correction', str(corr), '--loop']


def shots(app, win, out):
    out.mkdir(parents=True, exist_ok=True)
    first = win.mode
    if SOAK.exists():
        win.settings.recordings_root = str(SOAK.parent)
        win.refresh_disk()
        pl = win.replay_player
        pl.open(str(SOAK))
        if pump(app, lambda: pl.ix is not None, 120):
            pl.go(pl.ix.key(pl.ix.n // 3))  # a frame from the middle, not the partial first one
            pump(app, lambda: pl.shown is not None and pl.shown == pl.wanted, 60)
        cal = win.stack.widget(2)  # a calibration run on the segment (nothing changes until it is accepted), so the tab has something to show
        cal.run()
        pump(app, lambda: cal.st.run is not None or not cal.busy(), 180)
    win.rigd.start('preview')
    if pump(app, lambda: win.rigd.view()['state'] == 'running', 30):
        live = win.stack.widget(0)
        pump(app, lambda: live.last is not None and live.h_tag.text() == '● LIVE', 30)
        pump(app, lambda: False, 2)  # a few seconds of rates and the IMU strip
    for mode in ('Black', 'White'):
        win.build(mode)  # build() does not save the theme, so the user's choice is untouched
        win.resize(1600, 960)
        for i, (name, _) in enumerate(TABS):
            win.go(i)
            if name == 'Sync':
                pump(app, lambda: getattr(win.stack.widget(i), 'res', 1) is not None, 10)
            pump(app, lambda: False, 0.5)
            f = out / f'{mode.lower()}_{i + 1}_{name.lower()}.png'
            if name == 'Live':  # packets per second need two 1 Hz status samples after a rebuild
                pump(app, lambda: win.stack.widget(0).h_pps.text() != '—', 5)
            pm = grab(win)
            if name == 'Live':  # the rebuild stalls the GUI and rigd's tap drops datagrams: "preview skipping frames" flickers on; retake until it is off
                live = win.stack.widget(0)
                for _ in range(20):
                    if live.view.tag is None:
                        break
                    pump(app, lambda: live.view.tag is None, 10)
                    pm = grab(win)
            pm.save(str(f))
            print(f)
    win.build(first)


def instance_lock():
    """A held QLockFile in the runtime dir, or None when another Lynx Recorder already runs."""
    lock = QLockFile(str(runtime_dir() / 'app.lock'))
    lock.setStaleLockTime(0)  # never expire a live holder's lock; a dead holder's is detected by its pid
    return lock if lock.tryLock(0) else None


def main(argv=None):
    ap = argparse.ArgumentParser(prog='lynx-recorder')
    ap.add_argument('--shots', type=Path, metavar='DIR', help='render every tab in both modes to PNG and exit')
    args, qt_args = ap.parse_known_args(argv)
    tmp = None
    if args.shots:
        from . import system_checks  # the Sync tab probes the rig subnet: the shots never contact it (the lidars are a replay here)
        system_checks.http_reachable = lambda ip, timeout=1.0: False
        system_checks.ping = lambda ip: False  # a throw-away config and runtime dir: never the user's settings, never a rigd of theirs
        tmp = Path(tempfile.mkdtemp(prefix='lynx-shots-'))
        os.environ.update(XDG_CONFIG_HOME=str(tmp / 'config'), XDG_RUNTIME_DIR=str(tmp / 'run'), LYNX_TESTING='1')
        os.environ.setdefault('LYNX_RIGD_EXTRA_ARGS', shlex.join(replay_args(tmp)))
    app = QApplication([sys.argv[0], *qt_args])
    app.setOrganizationName(ORG)
    app.setApplicationName(APP)
    fonts.load()
    lock = instance_lock()  # held until exit
    if lock is None and not args.shots:
        QMessageBox.warning(None, 'Lynx Recorder', 'Lynx Recorder is already running')
        return 1
    calibration.load_latest()  # first run: import hesai_livox's extrinsic, so rigd records it from the start
    win = MainWindow(Settings())
    win.show()
    if not args.shots and win.settings.autostart_preview and win.rigd.view()['state'] == 'idle':
        win.rigd.start('preview')  # an adopted rigd (a recording that outlived the last UI) is left as it is
    if args.shots:
        try:
            shots(app, win, args.shots)
        finally:
            win.rigd.stop_sync(10)
            win.close()
            shutil.rmtree(tmp, ignore_errors=True)
        return 0
    return app.exec()


if __name__ == '__main__':
    sys.exit(main())
