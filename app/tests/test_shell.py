"""App shell: window builds in both modes, tabs switch, theme and settings persist via QSettings."""
import configparser

from PySide6.QtCore import QEvent, QTimer
from PySide6.QtWidgets import QApplication, QButtonGroup, QLabel, QMenu, QPushButton

from lynx_recorder import theme
from lynx_recorder.main_window import MainWindow
from lynx_recorder.settings import Settings

TAB_NAMES = ['Live', 'Replay', 'Calibrate', 'Sync', 'Devices']


def tab_names(win):
    return [b.text() for b in win.group.buttons()]


def test_window_builds_in_both_modes(qapp, xdg):
    win = MainWindow(Settings())
    for mode in ('Black', 'White'):
        win.build(mode)
        assert tab_names(win) == TAB_NAMES
        assert win.stack.count() == 5
        assert f"#header {{ background: {theme.MODES[mode]['void']}; }}" in qapp.styleSheet()
        assert win.windowTitle() == 'Lynx Recorder'
        assert win.grab().width() > 0
    win.close()


def test_tabs_switch(qapp, xdg):
    win = MainWindow(Settings())
    assert win.stack.currentIndex() == 0
    win.group.button(3).click()
    assert win.stack.currentIndex() == 3 and win.group.checkedId() == 3
    win.close()


def test_theme_toggle_persists_and_keeps_tab(qapp, xdg):
    win = MainWindow(Settings())
    assert win.mode == 'Black'
    win.go(2)
    win.theme_switch.click()
    assert win.mode == 'White' and win.stack.currentIndex() == 2 and win.group.checkedId() == 2
    win.theme_switch.click()  # one switch: a second click goes back
    assert win.mode == 'Black' and win.theme_switch.mode == 'Black'
    win.theme_switch.click()
    win.close()
    ini = configparser.ConfigParser()
    ini.read(xdg / 'lynx-recorder' / 'settings.ini')  # on disk, not just QSettings' in-process cache
    assert ini['General']['theme'] == 'White'
    again = MainWindow(Settings())
    assert again.mode == 'White' and theme.T['void'] == '#ffffff'
    again.close()


def test_settings_defaults(xdg, monkeypatch):
    s = Settings()
    assert (s.hesai_ip, s.livox_ip, s.host_ip) == ('192.168.1.201', '192.168.1.3', '192.168.1.100')
    assert s.recordings_root.endswith('LidarRecordings')
    monkeypatch.delenv('LYNX_RIGD', raising=False)
    assert s.rigd_path.endswith('core/target/release/rigd')
    monkeypatch.setenv('LYNX_RIGD', '/opt/rigd')
    assert s.rigd_path == '/opt/rigd'
    s.rigd_path = '/x/rigd'
    s.hesai_ip = '10.0.0.5'
    assert s.rigd_path == '/opt/rigd'  # env override beats the saved path
    monkeypatch.delenv('LYNX_RIGD')
    s2 = Settings()
    assert s2.rigd_path == '/x/rigd' and s2.hesai_ip == '10.0.0.5'


def test_missing_recordings_root_warns(qapp, xdg, tmp_path):
    s = Settings()
    s.recordings_root = str(tmp_path / 'usb_not_mounted' / 'LidarRecordings')
    win = MainWindow(s)
    assert win.disk.text() == 'RECORDINGS FOLDER MISSING'
    assert theme.T['warn'] in win.disk.styleSheet()
    s.recordings_root = str(tmp_path)
    win.refresh_disk()
    assert win.disk.text().endswith('GB FREE') and win.disk.styleSheet() == ''
    win.close()


def test_corrupt_point_colour_falls_back(qapp, xdg):
    s = Settings()
    s.set_point_color('Black', 'hes', 'not-a-colour')
    win = MainWindow(s)  # must not raise
    assert theme.T['hes'] == theme.MODES['Black']['hes']
    win.close()


def test_rebuilds_and_menus_do_not_leak(qapp, xdg):
    win = MainWindow(Settings())
    groups = len(win.findChildren(QButtonGroup))  # tabs plus the screens' toggle rows
    for _ in range(5):
        win.set_theme('White')
        win.set_theme('Black')
    for _ in range(3):
        QTimer.singleShot(0, lambda: QApplication.activePopupWidget().close())
        win.settings_menu(win.theme_switch)
    qapp.sendPostedEvents(None, QEvent.DeferredDelete)  # flush deleteLater
    assert len(win.findChildren(QButtonGroup)) == groups
    assert len(win.findChildren(QMenu)) == 0
    win.close()


def fview(state='idle', mode=None):
    return {'state': state, 'mode': mode, 'raw': {}, 'message': '', 'detail': '', 'pid': None, 'session_dir': None}


def test_footer_open_recordings_folder(qapp, xdg, monkeypatch):
    from PySide6.QtGui import QDesktopServices
    opened = []
    monkeypatch.setattr(QDesktopServices, 'openUrl', lambda u: opened.append(u.toLocalFile()) or True)
    win = MainWindow(Settings())
    assert 'OPEN RECORDINGS' in win.open_btn.text() and win.open_btn.toolTip() and not win.open_btn.icon().isNull()
    win.open_btn.click()
    assert opened == [win.settings.recordings_root]
    win.close()


def test_footer_record_follows_rigd(qapp, xdg, monkeypatch):
    win = MainWindow(Settings())
    b, calls = win.rec_btn, []
    monkeypatch.setattr(win.stack.widget(0), 'toggle_record', lambda: calls.append(1))
    win.refresh_footer(fview())
    assert not b.isEnabled() and 'preview' in b.toolTip() and not b.property('rec')
    win.refresh_footer(fview('running', 'preview'))
    assert b.isEnabled() and b.text().strip() == 'RECORD' and not b.property('rec')
    b.click()
    win.refresh_footer(fview('running', 'record'))
    assert b.isEnabled() and 'STOP' in b.text() and b.property('rec') is True
    b.click()
    assert calls == [1, 1]
    win.refresh_footer(fview('stopping', 'record'))
    assert not b.isEnabled()
    for mode in ('Black', 'White'):
        win.build(mode)  # a rebuild keeps the button honest
        assert win.rec_btn.property('rec') is False and not win.rec_btn.isEnabled()
    win.close()


def test_window_fits_screen(qapp, xdg):
    win = MainWindow(Settings())
    avail = win.screen().availableGeometry()
    assert win.width() <= avail.width() and win.height() <= avail.height()
    win.close()


def test_shots_never_save_theme(qapp, xdg, tmp_path, monkeypatch):
    import lynx_recorder.__main__ as m
    seen = []
    monkeypatch.setattr(m, 'grab', lambda win: (seen.append(Settings().theme), win.grab())[1])
    win = MainWindow(Settings())
    m.shots(qapp, win, tmp_path / 'shots')
    assert set(seen) == {'Black'} and len(seen) == 10  # saved theme untouched even mid-run
    win.close()


def test_unwritable_settings_warn(xdg, caplog):
    s = Settings()
    s.theme = 'Black'
    (xdg / 'lynx-recorder').chmod(0o500)
    try:
        s.theme = 'White'
    finally:
        (xdg / 'lynx-recorder').chmod(0o700)
    assert 'could not save settings' in caplog.text


def test_point_colours_are_per_mode(qapp, xdg):
    win = MainWindow(Settings())
    win.set_sensor_color('liv', '#7fe3ff')
    assert theme.T['liv'] == (0x7f, 0xe3, 0xff)
    win.build('White')
    assert theme.T['liv'] == theme.MODES['White']['liv']  # White keeps its own default
    win.build('Black')
    assert theme.T['liv'] == (0x7f, 0xe3, 0xff)
    win.set_sensor_color('liv', None)
    assert theme.T['liv'] == theme.MODES['Black']['liv']
    assert Settings().point_color('Black', 'liv') is None
    win.close()


def test_all_buttons_styled(qapp, xdg):
    """Every button carries a stylesheet role, so none render with the native look."""
    win = MainWindow(Settings())
    roles = ('tab', 'ib', 'mt', 'primary', 'legend', 'rec', 'outline', 'fb', 'themeswitch')
    assert all(b.objectName() in roles and f'#{b.objectName()}' in qapp.styleSheet() for b in win.findChildren(QPushButton))
    win.close()


def test_widget_helpers_smoke(qapp):
    from PySide6.QtGui import QColor, QImage, QPainter, QPen

    from lynx_recorder.icons import icon, swatch
    from lynx_recorder.widgets import div, polyline, readout, toggles

    hit = []
    t = toggles(['A', 'B', 'C'], 1, hit.append, disabled=(2,))
    t.group.button(0).click()
    assert hit == [0] and not t.group.button(2).isEnabled()
    assert readout('1.0', 'HZ').count() == 2 and div(True).objectName() == 'vdiv'
    assert not icon('play', '#ff0000', 16, fill='#ff0000').isNull()
    assert swatch('#7fe3ff').pixmap(10, 10).toImage().pixelColor(5, 5) == QColor('#7fe3ff')
    img = QImage(20, 20, QImage.Format_RGB32)
    img.fill(0)
    p = QPainter(img)
    p.setPen(QPen(QColor('#ffffff'), 1))
    polyline(p, [0, 19], [10, 10])
    p.end()
    assert img.pixelColor(10, 10) == QColor('#ffffff')


def test_brand_icon_renders_and_matches_the_brand_master(qapp, xdg):
    from lynx_recorder.icons import BRAND, app_icon, brand_pixmap
    from lynx_recorder.settings import REPO
    master = REPO / 'docs/brand/lynx-recorder-icon.svg'
    assert not master.exists() or master.read_bytes() == BRAND.read_bytes()  # the packaged copy is not stale
    img = brand_pixmap(22).toImage()
    assert img.width() == 44 and img.pixelColor(22, 4).alpha() == 255 and img.pixelColor(0, 0).alpha() == 0  # violet tile, rounded corner
    assert len(app_icon().availableSizes()) == 7
    win = MainWindow(Settings())
    assert any(l.pixmap() and not l.pixmap().isNull() and l.pixmap().width() == 22 for l in win.findChildren(QLabel))
    win.close()
