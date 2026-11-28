"""`python -m lynx_recorder [--shots DIR]`.

--shots renders every tab in both modes to DIR/<mode>_<n>_<tab>.png and exits. GL viewports are
pasted in from grabFramebuffer(), because window.grab() leaves them blank under the offscreen
platform. GL needs an X display (DISPLAY, or xvfb-run in CI).
"""
import argparse
import sys
from pathlib import Path

from PySide6.QtCore import QLockFile, QPoint
from PySide6.QtGui import QPainter
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtWidgets import QApplication, QMessageBox

from . import calibration, fonts
from .main_window import TABS, MainWindow
from .settings import APP, ORG, Settings, runtime_dir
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


def shots(app, win, out):
    out.mkdir(parents=True, exist_ok=True)
    first = win.mode
    for mode in ('Black', 'White'):
        win.build(mode)  # build() does not save the theme, so the user's choice is untouched
        win.resize(1600, 960)
        for i, (name, _) in enumerate(TABS):
            win.go(i)
            for _ in range(3):
                app.processEvents()
            f = out / f'{mode.lower()}_{i + 1}_{name.lower()}.png'
            grab(win).save(str(f))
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
        shots(app, win, args.shots)
        win.close()
        return 0
    return app.exec()


if __name__ == '__main__':
    sys.exit(main())
