"""RViz2-style point colouring: gradient maths, bounds, persistence, the Display popover, decay."""
from dataclasses import replace

import numpy as np
import pytest

from lynx_recorder import theme
from lynx_recorder.pointstyle import DECAY_MAX_POINTS, DecayBuffer, PointStyle, bounds, channel, colorize, gradient_rgb, rainbow
from lynx_recorder.settings import Settings
from lynx_recorder.viewport import VERTEX, PointViewport, pack


def test_rainbow_endpoints_and_order():
    c = rainbow([0, 0.2, 0.4, 0.6, 0.8, 1]).round(3).tolist()
    assert c == [[1, 0, 1], [0, 0, 1], [0, 1, 1], [0, 1, 0], [1, 1, 0], [1, 0, 0]]  # rviz: magenta blue cyan green yellow red
    assert rainbow([-5, 7, np.nan]).round(3).tolist() == [[1, 0, 1], [1, 0, 0], [1, 0, 1]]  # clamped, NaN is the low end
    assert gradient_rgb([0, 1], PointStyle()).tolist() == [[255, 0, 255], [255, 0, 0]]


def test_invert_and_minmax_gradient():
    inv = replace(PointStyle(), invert=True)
    assert gradient_rgb([0, 1], inv).tolist() == [[255, 0, 0], [255, 0, 255]]
    mm = replace(PointStyle(), gradient='minmax', c_min=(0, 0, 0), c_max=(200, 100, 50))
    assert gradient_rgb([0, 0.5, 1], mm).tolist() == [[0, 0, 0], [100, 50, 25], [200, 100, 50]]
    assert gradient_rgb([0, 1], replace(mm, invert=True)).tolist() == [[200, 100, 50], [0, 0, 0]]


def test_axis_selection():
    xyz = np.array([[1, 2, 3], [4, 5, 6]], np.float32)
    inten = np.array([7, 8], np.float32)
    for tr, axis, want in (('axis', 0, [1, 4]), ('axis', 1, [2, 5]), ('axis', 2, [3, 6]), ('height', 0, [3, 6]),
                           ('intensity', 1, [7, 8])):
        assert channel(PointStyle(transformer=tr, axis=axis), xyz, inten).tolist() == want
    assert channel(PointStyle(), xyz, inten) is None  # Flat: nothing to map
    assert channel(PointStyle(transformer='intensity'), xyz, None).tolist() == [0, 0]  # no intensity: all lowest


def test_auto_and_manual_bounds():
    a, b = np.array([2.0, 4.0, np.nan], np.float32), np.array([10.0, -np.inf], np.float32)
    st = PointStyle(transformer='height')
    assert bounds(st, [a, b]) == (2.0, 10.0)  # one range over all sensors, non-finite ignored
    assert bounds(st, [np.array([np.nan], np.float32)]) == (0.0, 1.0)
    man = replace(st, auto=False, a_range=(0.0, 4.0), i_range=(0.0, 100.0))
    assert bounds(man, [a, b]) == (0.0, 4.0) and bounds(replace(man, transformer='intensity'), [a]) == (0.0, 100.0)
    # manual 0..4: z = 0, 2, 4 and beyond both ends
    c = colorize(man, np.array([-3, 0, 2, 4, 9], np.float32))
    assert c.tolist() == gradient_rgb([0, 0, 0.5, 1, 1], man).tolist() and c[0].tolist() == [255, 0, 255] and c[-1].tolist() == [255, 0, 0]
    assert colorize(st, np.full(3, 5.0, np.float32)).shape == (3, 3)  # flat cloud: zero span must not divide by zero


def test_pack_uses_one_range_for_all_layers_and_keeps_flat_per_sensor():
    xyz = lambda z: np.column_stack([np.zeros(2), np.zeros(2), z]).astype(np.float32)
    layers = [('hes', xyz([0, 1]), None, None), ('liv', xyz([2, 4]), None, None)]
    a = pack(layers, {'hes': (1, 2, 3), 'liv': (4, 5, 6)}, PointStyle(transformer='height'))
    assert a['c'][0, :3].tolist() == [255, 0, 255] and a['c'][3, :3].tolist() == [255, 0, 0]  # lowest of hes, highest of liv
    assert a['c'][1, :3].tolist() != a['c'][2, :3].tolist()
    f = pack(layers, {'hes': (1, 2, 3), 'liv': (4, 5, 6)}, PointStyle())
    assert f['c'][:, :3].tolist() == [[1, 2, 3]] * 2 + [[4, 5, 6]] * 2


def test_164k_points_colour_in_a_few_ms():
    import time
    rng = np.random.default_rng(1)
    xyz, inten = rng.random((164_400, 3), dtype=np.float32), rng.random(164_400, dtype=np.float32) * 255
    layers = [('hes', xyz, inten, None)]
    st = PointStyle(transformer='intensity')
    pack(layers, {}, st)
    t = time.perf_counter()
    for _ in range(5):
        pack(layers, {}, st)
    assert (time.perf_counter() - t) / 5 < 0.03  # measured ~2.5 ms; 30 ms leaves room for a loaded CI box while 10 Hz needs < 100


def test_from_dict_is_tolerant():
    st = PointStyle(transformer='axis', axis=1, invert=True, c_min=(1, 2, 3), size=5.0, decay=2.5, i_range=(1.0, 9.0))
    assert PointStyle.from_dict(st.to_dict()) == st
    assert PointStyle.from_dict(None) == PointStyle() and PointStyle.from_dict({'transformer': 'nope', 'bogus': 1}) == PointStyle()
    assert PointStyle.from_dict({'size': 'x', 'c_min': [1, 2], 'axis': 7}) == PointStyle()
    assert PointStyle.from_dict({'size': 999, 'decay': -4}) == replace(PointStyle(), size=20.0, decay=0.0)


def test_settings_persist_and_survive_garbage(qapp, xdg):
    s = Settings()
    assert s.point_style == {}
    st = PointStyle(transformer='axis', axis=0, gradient='minmax', auto=False, a_range=(-5.0, 7.5), size=3.5, decay=1.5)
    s.point_style = st.to_dict()
    assert PointStyle.from_dict(Settings().point_style) == st  # a fresh Settings reads it back from disk
    s.q.setValue('points/style', '{not json')
    assert Settings().point_style == {}
    s.q.setValue('points/style', '[1, 2]')
    assert Settings().point_style == {}


def test_viewport_saves_and_restores_style(qapp, xdg):
    s = Settings()
    v = PointViewport(settings=s)
    got = []
    v.styleChanged.connect(got.append)
    v.set_style(replace(v.style, transformer='intensity', decay=2.0))
    v.set_style(v.style)  # no change: no echo
    assert len(got) == 1
    w = PointViewport(settings=Settings())  # another screen's viewport starts from the saved style
    assert w.style == v.style
    v.set_style(replace(v.style, transformer='height'))
    w.set_style(PointStyle.from_dict(Settings().point_style), save=False)  # what showEvent does when the tab is shown
    assert w.style.transformer == 'height' and w.cmode_toggles.group.checkedId() == 2
    v.deleteLater()
    w.deleteLater()


def test_toggles_are_shortcuts_and_axis_checks_none(qapp, xdg):
    v = PointViewport(settings=Settings())
    for i, name in enumerate(('flat', 'intensity', 'height')):
        v.cmode_toggles.group.button(i).click()
        assert v.style.transformer == name
    v.set_style(replace(v.style, transformer='axis', axis=0))
    assert v.cmode_toggles.group.checkedId() == -1
    v.deleteLater()


def test_display_panel_edits_the_style(qapp, xdg):
    theme.use('Black')
    qapp.setStyleSheet(theme.qss())
    v = PointViewport(settings=Settings(), decay=True)
    v.show_panel()
    p = v.panel
    assert p.rows['flat'][1].isVisibleTo(p) and not p.rows['range'][1].isVisibleTo(p)  # Flat: no gradient, no range
    p.by.group.button(2).click()  # AXIS
    assert v.style.transformer == 'axis' and p.rows['axis'][1].isVisibleTo(p) and p.rows['range'][1].isVisibleTo(p)
    p.axis.group.button(0).click()
    p.grad.group.button(1).click()
    p.inv.click()
    p.auto.click()  # manual
    assert (v.style.axis, v.style.gradient, v.style.invert, v.style.auto) == (0, 'minmax', True, False)
    assert p.rows['mm'][1].isVisibleTo(p) and p.lo.isEnabled()
    p.lo.setValue(-3.0)
    p.hi.setValue(8.0)
    p.size.setValue(4.5)
    p.decay.setValue(1.5)
    assert v.style.a_range == (-3.0, 8.0) and v.style.i_range == (0.0, 255.0) and v.style.size == 4.5 and v.style.decay == 1.5
    assert PointStyle.from_dict(Settings().point_style) == v.style
    c = PointViewport(settings=Settings())  # Calibrate-style viewport: no Decay row
    c.show_panel()
    assert 'decay' not in c.panel.rows and 'decay' in p.rows
    v.deleteLater()
    c.deleteLater()


def test_calibrate_viewport_without_toolbar_still_has_the_gear(qapp, xdg):
    v = PointViewport(controls=False, legend=False, counts=False, settings=Settings())
    v.resize(400, 300)
    assert v.gear.parent() is v and v.gear.toolTip()
    v.deleteLater()


def vertices(n, t=0.0):
    a = np.zeros(n, VERTEX)
    a['p'][:, 0] = np.arange(n) + t * 1e6  # distinct first / last point per frame
    return a


def test_decay_buffer_window_and_cap():
    b = DecayBuffer()
    for k in range(5):
        b.push(float(k), 'hes', vertices(10, k), ('f', k))
    assert len(b.get(2.0)) == 30  # frames at t = 2, 3, 4
    assert len(b.get(10.0)) == 30  # a read drops frames outside the window for good
    assert len(b.get(0.0)) == 10
    b.push(5.0, 'hes', vertices(10, 5), ('f', 4))  # same frame again: not added twice
    assert len(b.get(10.0)) == 10
    b.push(1.0, 'hes', vertices(10, 9), ('f', 9))  # time went backwards (a seek): restart
    assert len(b.get(10.0)) == 10


def test_decay_buffer_never_holds_more_than_the_cap():
    b = DecayBuffer()
    for k in range(6):
        b.push(float(k), 'hes', vertices(DECAY_MAX_POINTS // 3 + 1, k), ('f', k))
        assert b.n <= DECAY_MAX_POINTS + DECAY_MAX_POINTS // 3 + 1  # transiently one frame over, trimmed on read
        assert len(b.get(100.0)) <= DECAY_MAX_POINTS and b.n <= DECAY_MAX_POINTS
    b.push(9.0, 'liv', vertices(DECAY_MAX_POINTS * 2), ('big', 1))  # one frame bigger than the cap keeps its newest points
    assert len(b.get(100.0)) == DECAY_MAX_POINTS


def test_viewport_decay_accumulates_and_caps(qapp, xdg):
    s = Settings()
    s.point_style = PointStyle(decay=2.0).to_dict()
    v = PointViewport(settings=s, decay=True)
    frame = lambda n, z: [('hes', np.full((n, 3), z, np.float32), None, None)]
    v.set_layers(frame(100, 0), t=0.0)
    v.set_layers(frame(100, 1), t=1.0)
    assert len(v.data) == 200
    v.set_layers(frame(100, 2), t=5.0)  # the older two are beyond 2 s
    assert len(v.data) == 100
    for k in range(3):
        v.set_layers(frame(1_200_000, k), t=6.0 + k)
    assert len(v.data) <= DECAY_MAX_POINTS  # 3 x 1.2 M frames inside the window
    v.set_layers([], np.empty(0, VERTEX))
    assert len(v.data) == 0 and v.decay_buf.n == 0  # clearing the view (new recording) clears the history
    v.set_style(replace(v.style, decay=0.0))
    v.set_layers(frame(100, 0), t=0.0)
    v.set_layers(frame(100, 1), t=0.5)
    assert len(v.data) == 100  # decay 0: latest frame only
    c = PointViewport(settings=s)  # no decay row, no decay (Calibrate)
    c.set_layers(frame(100, 0), t=0.0)
    c.set_layers(frame(100, 1), t=0.5)
    assert len(c.data) == 100
    v.deleteLater()
    c.deleteLater()


def test_live_and_replay_workers_follow_the_viewport_style(qapp, xdg):
    from lynx_recorder.main_window import MainWindow
    win = MainWindow(Settings())
    st = PointStyle(transformer='height', decay=1.0)
    win.stack.widget(0).view.set_style(st)
    assert win.tap.style == st  # the tap's next frames are packed with it
    pl = win.replay_player
    pl.set_style(st)
    assert pl.style == st
    win.stack.widget(1).view.set_style(replace(st, invert=True))
    assert pl.style.invert  # Replay's viewport tells its player
    win.close()
