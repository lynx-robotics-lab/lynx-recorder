"""GPU point viewport and sensor legend. GL tests need an X display (offscreen QPA + DISPLAY, or xvfb-run)."""
import math
from dataclasses import replace

import numpy as np
import pytest
from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QMouseEvent, QVector3D, QWheelEvent

from lynx_recorder import theme
from lynx_recorder.pointstyle import PointStyle
from lynx_recorder.viewport import GROUND_Z, PointViewport, grab_with_children, pack

HES, LIV = 144_400, 20_000  # the spike's 164,400-point scene


@pytest.fixture
def black(qapp):
    theme.use('Black')
    qapp.setStyleSheet(theme.qss())
    yield
    theme.use('Black')


@pytest.fixture
def gl_view(qapp, black):
    v = PointViewport(preset='Top')
    v.resize(800, 600)
    v.show()
    for _ in range(3):
        qapp.processEvents()
    if v.context() is None or not v.context().isValid() or v.gl is None:
        v.close()
        pytest.skip('no OpenGL 3.3 context (needs an X display: set DISPLAY or use xvfb-run)')
    yield v
    v.close()
    v.deleteLater()


def pixels(img, rgb):
    """Number of pixels exactly `rgb` in a grabbed QImage."""
    img = img.convertToFormat(img.Format.Format_RGB888)
    a = np.frombuffer(img.constBits(), np.uint8).reshape(img.height(), img.bytesPerLine())[:, :img.width() * 3]
    return int((a.reshape(img.height(), img.width(), 3) == rgb).all(-1).sum())


def scene(rng=np.random.default_rng(0)):
    """Two sensors on a 9 m disc around the origin, at ground height plus a little."""
    def disc(n):
        r, t = 9 * np.sqrt(rng.random(n)), rng.random(n) * 2 * np.pi
        return np.column_stack([r * np.cos(t), r * np.sin(t), GROUND_Z + rng.random(n) * 3]).astype(np.float32)
    return [('hes', disc(HES), rng.random(HES) * 255, None), ('liv', disc(LIV), rng.random(LIV) * 255, None)]


def test_renders_164k_points_in_sensor_colours(qapp, gl_view):
    gl_view.set_color('liv', '#7fe3ff')  # Ice: no HUD text uses it
    gl_view.set_layers(scene())
    assert len(gl_view.data) == HES + LIV
    for _ in range(2):  # a second frame must still draw: QPainter's HUD pass changes GL state
        img = gl_view.grabFramebuffer()
        assert pixels(img, theme.MODES['Black']['hes']) > 5000
        assert pixels(img, (0x7f, 0xe3, 0xff)) > 1000
    assert gl_view.gl.glGetError() == 0


def test_survives_blend_state_left_by_qpainter(qapp, gl_view):
    """On xcb the HUD's QPainter leaves blending on; points must still draw at full colour next frame."""
    gl_view.set_layers(scene())
    gl_view.makeCurrent()
    gl_view.gl.glEnable(0x0BE2)  # GL_BLEND
    gl_view.gl.glBlendFunc(0, 1)  # GL_ZERO, GL_ONE: a blended draw would leave the background untouched
    gl_view.doneCurrent()
    assert pixels(gl_view.grabFramebuffer(), theme.MODES['Black']['hes']) > 5000


def test_intensity_and_height_draw_the_rainbow(qapp, gl_view):
    xyz = np.zeros((2000, 3), np.float32)
    xyz[:, 0] = np.linspace(-5, 5, 2000)
    xyz[:, 2] = np.repeat([GROUND_Z, GROUND_Z + 3], 1000)
    inten = np.repeat([0.0, 255.0], 1000)
    gl_view.set_point_size(4)
    gl_view.set_layers([('liv', xyz, inten, None)])
    liv, magenta, red = theme.MODES['Black']['liv'], (255, 0, 255), (255, 0, 0)
    img = gl_view.grabFramebuffer()
    assert pixels(img, liv) > 500 and pixels(img, magenta) < 50 and pixels(img, red) < 50  # Flat: the sensor colour
    for name in ('intensity', 'height'):  # lowest value is rainbow 0 (magenta), highest is 1 (red): bounds are the cloud's own
        gl_view.set_style(replace(gl_view.style, transformer=name))
        img = gl_view.grabFramebuffer()
        assert pixels(img, magenta) > 300 and pixels(img, red) > 300 and pixels(img, liv) < 50
    gl_view.set_style(replace(gl_view.style, transformer='intensity', invert=True))
    assert gl_view.cmode_toggles.group.checkedId() == 1


def test_grab_with_children_shows_legend(qapp, gl_view):
    gl_view.set_color('liv', '#ff9ad5')  # Rose, only in the legend swatch (no points)
    assert pixels(gl_view.grabFramebuffer(), (0xff, 0x9a, 0xd5)) == 0
    assert pixels(grab_with_children(gl_view), (0xff, 0x9a, 0xd5)) > 20


def mouse(v, kind, pos, buttons, mods=Qt.NoModifier):
    button = Qt.NoButton if kind == QEvent.MouseMove else Qt.LeftButton
    e = QMouseEvent(kind, QPointF(*pos), v.mapToGlobal(QPointF(*pos)), button, buttons, mods)
    v.event(e)


def drag(v, a, b, buttons=Qt.LeftButton, mods=Qt.NoModifier):
    mouse(v, QEvent.MouseButtonPress, a, buttons, mods)
    mouse(v, QEvent.MouseMove, b, buttons, mods)
    mouse(v, QEvent.MouseButtonRelease, b, Qt.NoButton, mods)


def test_orbit_pan_zoom(qapp, black):
    v = PointViewport()
    v.resize(800, 600)
    m0, yaw, pitch = v.view_matrix(), v.yaw, v.pitch
    drag(v, (400, 300), (450, 280))
    assert v.yaw != yaw and v.pitch != pitch and v.view_matrix() != m0
    assert np.allclose(v.center, 0)
    yaw = v.yaw
    drag(v, (400, 300), (500, 300), mods=Qt.ShiftModifier)  # shift-drag pans
    assert v.yaw == yaw and not np.allclose(v.center, 0)
    c = v.center.copy()
    drag(v, (400, 300), (400, 350), buttons=Qt.MiddleButton)  # middle-drag pans
    assert v.yaw == yaw and not np.allclose(v.center, c)
    d = v.dist
    v.wheelEvent(QWheelEvent(QPointF(400, 300), QPointF(400, 300), QPoint(), QPoint(0, 120), Qt.NoButton, Qt.NoModifier,
                             Qt.NoScrollPhase, False))
    assert v.dist < d
    drag(v, (400, 300), (400, 5000))  # dragging down raises the eye; it clamps at straight down
    assert v.pitch == pytest.approx(math.pi / 2)
    v.deleteLater()


def test_top_preset_view_matrix(qapp, black):
    v = PointViewport()
    v.resize(800, 600)
    v.yaw = 1.0
    v.center[:] = 3
    v.set_preset('Top')
    m = np.array(v.view_matrix().data()).reshape(4, 4).T  # data() is column-major
    expected = np.eye(4)
    expected[2, 3] = -23.0  # eye straight above the origin; world x right, y up, looking down -z
    assert np.allclose(m, expected, atol=1e-6)
    assert v.preset_toggles.group.checkedId() == 1
    mvp = v.mvp()  # +x lands right of centre and +y above it on screen (no mirror)
    px, py = mvp.map(QVector3D(5, 0, 0)), mvp.map(QVector3D(0, 5, 0))
    assert px.x() > 0.1 and abs(px.y()) < 1e-6 and py.y() > 0.1 and abs(py.x()) < 1e-6
    v.deleteLater()


def test_pack_layout():
    xyz = np.arange(12, dtype=np.float32).reshape(4, 3)
    a = pack([('hes', xyz[:2], [0, 100], None), ('x', xyz[2:], None, [(1, 2, 3), (4, 5, 6)])], {'hes': (9, 8, 7)})
    assert a.dtype.itemsize == 16 and np.array_equal(a['p'], xyz)
    assert a['c'].tolist() == [[9, 8, 7, 255], [9, 8, 7, 255], [1, 2, 3, 255], [4, 5, 6, 255]]  # colour is final, alpha unused
    assert len(pack([], {})) == 0


def test_set_layers_accepts_prepacked(qapp, black):
    v = PointViewport()
    layers = [('hes', np.zeros((3, 3), np.float32), None, None)]
    packed = pack(layers, v.colors)  # what a decode worker would do
    v.set_layers(layers, packed)
    assert v.data is packed and v.dirty
    v.deleteLater()


def test_legend_menu_emits_colours(qapp, black):
    v = PointViewport()
    got = []
    v.colorChanged.connect(lambda k, c: got.append((k, c)))
    m = v.legend.menu('liv', 'Livox Mid-360')
    acts = [a for a in m.actions() if not a.isSeparator()]
    names = [a.text() for a in acts]
    assert names[0] == 'Livox Mid-360 points' and not acts[0].isEnabled()
    assert names[3] == 'Lavender      ✓'  # the current colour is ticked
    assert names[-2:] == ['Custom colour…', 'Reset to default']
    acts[4].trigger()  # Ice
    assert got == [('liv', '#7fe3ff')] and v.colors['liv'] == (0x7f, 0xe3, 0xff)
    assert v.legend.colors['liv'] == (0x7f, 0xe3, 0xff)
    m2 = v.legend.menu('liv', 'Livox Mid-360')
    assert [a.text() for a in m2.actions()][4] == 'Ice      ✓'
    [a for a in m2.actions() if a.text() == 'Reset to default'][0].trigger()
    assert got[-1] == ('liv', None) and v.colors['liv'] == theme.MODES['Black']['liv']
    m.deleteLater()
    m2.deleteLater()
    v.deleteLater()


def test_legend_white_swatches_and_custom_tick(qapp, xdg):
    theme.use('White')
    try:
        v = PointViewport()
        v.set_color('hes', '#123456')
        names = [a.text() for a in v.legend.menu('hes', 'Hesai Pandar40P').actions()]
        assert 'Black' in names and 'White' not in names
        assert 'Custom colour…      ✓' in names
        v.deleteLater()
    finally:
        theme.use('Black')


def test_legend_pick_in_main_window_rebuild_raises_nothing(qapp, xdg, black, monkeypatch):
    """A swatch pick rebuilds the window (deleting the legend) inside the menu's exec(); nothing may touch it after."""
    import sys

    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication

    from lynx_recorder import main_window
    from lynx_recorder.settings import Settings

    views, errors = [], []
    monkeypatch.setattr(sys, 'excepthook', lambda *a: errors.append(a))

    def make(win):
        v = PointViewport()
        v.colorChanged.connect(win.set_sensor_color)
        views.append(v)
        return v
    monkeypatch.setattr(main_window, 'TABS', [('Live', make)] + main_window.TABS[1:])
    win = main_window.MainWindow(Settings())

    def pick():
        m = QApplication.activePopupWidget()
        [a for a in m.actions() if a.text().startswith('Ice')][0].trigger()
    QTimer.singleShot(0, pick)
    views[-1].legend.btns['liv'].click()  # the real open() -> exec() path
    qapp.processEvents()
    assert errors == []
    assert len(views) == 2 and views[-1].colors['liv'] == (0x7f, 0xe3, 0xff)  # saved, and the rebuilt view uses it
    win.close()


def wheel(v, dx, dy):
    v.wheelEvent(QWheelEvent(QPointF(400, 300), QPointF(400, 300), QPoint(), QPoint(dx, dy), Qt.NoButton,
                             Qt.NoModifier, Qt.NoScrollPhase, False))


def test_wheel_ignores_horizontal_and_scales_by_delta(qapp, black):
    v = PointViewport()
    d = v.dist
    wheel(v, 120, 0)  # sideways trackpad scroll: no zoom
    assert v.dist == d
    wheel(v, 0, 12)  # a tenth of a notch zooms a tenth as much
    assert v.dist == pytest.approx(d * 0.9 ** 0.1)
    v.deleteLater()


def test_bad_packed_array_and_nan_intensity(qapp, black):
    import warnings
    v = PointViewport()
    layers = [('hes', np.zeros((3, 3), np.float32), np.array([np.nan, 50, 100]), None)]
    with pytest.raises(ValueError):
        v.set_layers(layers, pack(layers[:0], v.colors))
    with warnings.catch_warnings():
        warnings.simplefilter('error')  # NaN must not warn on every live frame
        assert (pack(layers, v.colors)['c'][:, 3] == 255).all()
        c = pack(layers, v.colors, PointStyle(transformer='intensity'))['c']  # NaN is bounds-free: lowest colour
        assert c[:, :3].tolist() == [[255, 0, 255], [255, 0, 255], [255, 0, 0]]
    v.deleteLater()


def test_source_toggle_and_view_state_survive_rebuild(qapp, black):
    v = PointViewport(sources=['Fused', 'Hesai', 'Livox'], source=1)
    assert v.source_toggles.group.checkedId() == 1
    v.set_source(2)
    assert v.source_toggles.group.checkedId() == 2
    drag(v, (400, 300), (450, 280))
    v.set_style(PointStyle(transformer='height'))
    st = v.view_state()
    w = PointViewport()
    w.set_view_state(st)
    assert (w.yaw, w.pitch, w.dist) == (v.yaw, v.pitch, v.dist) and w.view_matrix() == v.view_matrix()
    assert v.cmode_toggles.group.checkedId() == 2
    v.deleteLater()
    w.deleteLater()


def test_shader_failure_shows_message_not_tracebacks(qapp, black, monkeypatch):
    import sys

    from lynx_recorder import viewport
    errors = []
    monkeypatch.setattr(sys, 'excepthook', lambda *a: errors.append(a))
    monkeypatch.setattr(viewport, 'FS', '#version 999\nbroken')
    v = PointViewport()
    v.resize(400, 300)
    v.show()
    for _ in range(3):
        qapp.processEvents()
    v.update()
    qapp.processEvents()
    assert errors == [] and v.gl is None
    assert v.gl_msg is not None and v.gl_msg.isVisible() and v.gl_msg.text() == 'OPENGL 3.3 UNAVAILABLE'
    v.close()
    v.deleteLater()
