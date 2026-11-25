"""App shell: window builds in both modes, tabs switch, theme and settings persist via QSettings."""
from PySide6.QtWidgets import QPushButton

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
    win.mode_btns['White'].click()
    assert win.mode == 'White' and win.stack.currentIndex() == 2 and win.group.checkedId() == 2
    assert (xdg / 'lynx-recorder' / 'settings.ini').exists()
    win.close()
    again = MainWindow(Settings())  # fresh QSettings reads the file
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
    s2 = Settings()
    assert s2.rigd_path == '/x/rigd' and s2.hesai_ip == '10.0.0.5'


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
    """Every header/footer/tab button carries a stylesheet role, so none render with the native look."""
    win = MainWindow(Settings())
    assert all(b.objectName() in ('tab', 'ib') for b in win.findChildren(QPushButton))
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
