"""GPU point viewport: QOpenGLWidget, GL 3.3 core, one interleaved VBO (recipe: docs/spikes/gl_viewport_spike.py).

Each vertex is 16 bytes: xyz float32, then normalised uint8 rgba where rgb is the point's sensor colour and
the alpha byte carries its ramped intensity. The colour mode (Sensor / Intensity / Height) is a shader uniform,
so switching modes costs nothing. The HUD (fade, tag, counts, timecode) is painted with QPainter after the GL draw;
the sensor legend and the mono toggles are child widgets on top.
"""
import math

import numpy as np
from PySide6.QtCore import QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QFontMetrics, QLinearGradient, QMatrix4x4, QPainter, QSurfaceFormat, QVector3D
from PySide6.QtOpenGL import (QOpenGLBuffer, QOpenGLFunctions_3_3_Core, QOpenGLShader, QOpenGLShaderProgram,
                              QOpenGLVertexArrayObject)
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtWidgets import QLabel, QSizePolicy, QVBoxLayout, QWidget

from . import theme
from .fonts import MONO
from .legend import SENSORS, Legend
from .theme import T, to_rgb
from .widgets import toggles

VERTEX = np.dtype([('p', '<f4', 3), ('c', 'u1', 4)])  # 16 B/vertex, interleaved
SENSOR, INTENSITY, HEIGHT = range(3)
INTENSITY_FULL = 100.0  # intensity at which the ramp reaches the sensor colour (preview2.py)
GROUND_Z, HEIGHT_SPAN = -1.6, 4.0  # height ramp: grey at GROUND_Z, full colour GROUND_Z + HEIGHT_SPAN (preview2.py)
RING_RADII = (5, 10, 15, 20, 25)
FOV = math.degrees(2 * math.atan(0.5))  # the preview's focal length f = viewport height
# preset: (yaw, pitch, distance); eye = center + dist * (cos p cos y, cos p sin y, sin p), +z up
PRESETS = {'3D': (math.radians(62), math.radians(30), 28.0), 'Top': (math.radians(-90), math.pi / 2, 23.0),
           'Side': (0.0, 0.0, 22.0)}
SHORT = {k: s for k, _, s in SENSORS}

VS = """#version 330 core
layout(location=0) in vec3 p; layout(location=1) in vec4 c;
uniform mat4 mvp; uniform int mode; uniform float psize; uniform vec3 lo;
out vec3 vc;
void main() {
    gl_Position = mvp * vec4(p, 1.0); gl_PointSize = psize;
    float v = mode == 1 ? c.a : clamp((p.z - %f) / %f, 0.0, 1.0);
    vc = mode == 0 ? c.rgb : mix(lo, c.rgb, v);
}""" % (GROUND_Z, HEIGHT_SPAN)
FS = """#version 330 core
in vec3 vc; out vec4 o; void main() { o = vec4(vc, 1.0); }"""
GL_FLOAT, GL_UNSIGNED_BYTE = 0x1406, 0x1401
GL_POINTS, GL_LINE_LOOP = 0x0000, 0x0002
GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST, GL_PROGRAM_POINT_SIZE = 0x4000, 0x100, 0x0B71, 0x8642
GL_BLEND = 0x0BE2


def pack(layers, colors):
    """Interleave `layers` [(name, xyz (N,3), intensity (N,) or None, rgb or None)] into one VERTEX array.

    rgb None uses `colors[name]`; rgb may be one colour or (N,3) per point. Pure numpy, safe off the GUI thread.
    """
    a = np.empty(sum(len(xyz) for _, xyz, _, _ in layers), VERTEX)
    o = 0
    for name, xyz, inten, rgb in layers:
        s = slice(o, o + len(xyz))
        a['p'][s] = xyz
        a['c'][s, :3] = colors.get(name, (160, 160, 160)) if rgb is None else rgb
        # sqrt ramp: real Hesai intensities sit mostly below 30, a linear ramp leaves them all grey
        a['c'][s, 3] = 255 if inten is None else np.sqrt(np.clip(np.nan_to_num(np.asarray(inten, np.float32)) / INTENSITY_FULL, 0, 1)) * 255
        o += len(xyz)
    return a


def rings():
    """Range-ring line loops on the ground plane, in the grid colour."""
    t = np.linspace(0, 2 * np.pi, 180, endpoint=False)
    a = np.empty(len(RING_RADII) * len(t), VERTEX)
    a['p'] = np.concatenate([np.column_stack([r * np.cos(t), r * np.sin(t), np.full_like(t, GROUND_Z)]) for r in RING_RADII])
    a['c'] = (*T['grid'], 255)
    return a


def gl_format():
    fmt = QSurfaceFormat()
    fmt.setVersion(3, 3)
    fmt.setProfile(QSurfaceFormat.CoreProfile)
    fmt.setDepthBufferSize(24)
    return fmt


class PointViewport(QOpenGLWidget):
    """Orbit (left drag), pan (middle or shift-drag), zoom (wheel). Presets '3D', 'Top', 'Side'.

    HUD parts are opt-in: `legend` (clickable sensor colours, bottom-left), `counts` (point counts line),
    `controls` (SENSOR / INTENSITY / HEIGHT and 3D / TOP / SIDE toggles), `sources` (an extra first toggle
    row, e.g. FUSED / HESAI / LIVOX, reported via `sourceChanged`; `source` / `set_source` pick the checked one).
    `set_readout` and `set_tag` set the big bottom-right number and the top-left tag. `view_state()` /
    `set_view_state()` carry camera and colour mode across a window rebuild.
    """
    colorChanged = Signal(str, object)  # (sensor key, '#rrggbb' or None = default); the owner persists it
    sourceChanged = Signal(int)

    def __init__(self, parent=None, preset='3D', legend=True, counts=True, controls=True, sources=None, source=0):
        super().__init__(parent)
        self.setFormat(gl_format())
        self.setMinimumSize(360, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.colors = {k: tuple(T[k]) for k in theme.POINT_KEYS}
        self.layers, self.data, self.dirty, self.n = [], np.empty(0, VERTEX), False, 0
        self.cmode, self.point_size, self.counts = SENSOR, 2.0, counts
        self.readout, self.tag = None, None  # (big, caption, colour token), (label, value, colour token)
        self._drag, self.gl = None, None
        self.gl_msg = None  # QLabel shown instead of points when OpenGL 3.3 is unavailable
        self.legend = None
        if legend:
            self.legend = Legend(self, self.colors)
            self.legend.colorChanged.connect(self.set_color)
        self.controls = self.source_toggles = None
        if controls:
            self.controls = QWidget(self)
            self.controls.setAttribute(Qt.WA_TranslucentBackground)
            v = QVBoxLayout(self.controls)
            v.setContentsMargins(16, 12, 0, 0)
            v.setSpacing(4)
            if sources:
                self.source_toggles = toggles([s.upper() for s in sources], source, self.sourceChanged.emit)
                v.addWidget(self.source_toggles)
            self.cmode_toggles = toggles(['SENSOR', 'INTENSITY', 'HEIGHT'], 0, self.set_color_mode)
            self.preset_toggles = toggles(['3D', 'TOP', 'SIDE'], list(PRESETS).index(preset),
                                          lambda i: self.set_preset(list(PRESETS)[i]))
            v.addWidget(self.cmode_toggles)
            v.addWidget(self.preset_toggles)
            self.controls.adjustSize()
        self.set_preset(preset)

    # ---------------------------------------------------------------- data and style
    def set_layers(self, layers, packed=None):
        """[(name, xyz float32 (N,3), intensity (N,) or None, rgb or None)]; name 'hes'/'liv' picks the sensor colour.

        `packed` = `pack(layers, view.colors)` built in a worker skips the packing on the GUI thread.
        """
        self.layers = list(layers)
        if packed is None:
            packed = pack(self.layers, self.colors)
        if packed.dtype != VERTEX or len(packed) != sum(len(x) for _, x, _, _ in self.layers):
            raise ValueError('packed array does not match layers')
        self.data, self.dirty = packed, True
        self.update()

    def _repack(self):
        self.set_layers(self.layers)

    def set_color(self, key, hexc):
        """Recolour sensor `key` ('#rrggbb', or None for the mode default) and re-emit `colorChanged`."""
        self.colors[key] = tuple(theme.MODES[T['mode']][key]) if hexc is None else to_rgb(hexc)
        if self.legend:
            self.legend.set_color(key, self.colors[key])
        self._repack()
        self.colorChanged.emit(key, hexc)

    def set_color_mode(self, m):
        self.cmode = m
        if self.controls:
            self.cmode_toggles.group.button(m).setChecked(True)
        self.update()

    def set_source(self, i):
        """Check source toggle `i` from code (no `sourceChanged`): the owner already knows what it sends."""
        if self.source_toggles:
            self.source_toggles.group.button(i).setChecked(True)

    def view_state(self):
        return {'yaw': self.yaw, 'pitch': self.pitch, 'dist': self.dist, 'center': self.center.copy(),
                'cmode': self.cmode}

    def set_view_state(self, st):
        self.yaw, self.pitch, self.dist, self.center = st['yaw'], st['pitch'], st['dist'], np.array(st['center'])
        self.set_color_mode(st['cmode'])

    def set_point_size(self, px):
        self.point_size = float(px)
        self.update()

    def set_readout(self, big, caption='', color='acc_ink'):
        """Big mono number bottom-right (timecode or frame number) with a small caption under it."""
        self.readout = (big, caption, color)
        self.update()

    def set_tag(self, label, value, color='fg'):
        """Small label over a mid-size value, top-left (Calibrate's CURRENT / CANDIDATE)."""
        self.tag = (label, value, color)
        self.update()

    # ---------------------------------------------------------------- camera
    def set_preset(self, name):
        self.yaw, self.pitch, self.dist = PRESETS[name]
        self.center = np.zeros(3)
        if self.controls:
            self.preset_toggles.group.button(list(PRESETS).index(name)).setChecked(True)
        self.update()

    def basis(self):
        """(eye, right, up, back) of the orbit camera; `back` points from the centre to the eye."""
        cy, sy, cp, sp = math.cos(self.yaw), math.sin(self.yaw), math.cos(self.pitch), math.sin(self.pitch)
        back = np.array([cp * cy, cp * sy, sp])
        right = np.array([-sy, cy, 0.0])  # horizontal, so straight-down views stay defined
        return self.center + back * self.dist, right, np.cross(back, right), back

    def view_matrix(self):
        eye, r, u, b = self.basis()
        rows = [(*r, -r @ eye), (*u, -u @ eye), (*b, -b @ eye), (0, 0, 0, 1)]
        return QMatrix4x4(*[float(x) for row in rows for x in row])

    def mvp(self):
        m = QMatrix4x4()
        m.perspective(FOV, max(self.width(), 1) / max(self.height(), 1), 0.1, 2000.0)
        return m * self.view_matrix()

    def mousePressEvent(self, e):
        self._drag = e.position()

    def mouseMoveEvent(self, e):
        if self._drag is None:
            return
        d = e.position() - self._drag
        self._drag = e.position()
        if e.buttons() & Qt.MiddleButton or e.modifiers() & Qt.ShiftModifier:
            _, r, u, _ = self.basis()
            k = self.dist / max(self.height(), 1)  # keeps the centre-depth plane under the cursor
            self.center = self.center - r * d.x() * k + u * d.y() * k
        else:
            self.yaw -= d.x() * 0.008
            self.pitch = max(-1.5, min(math.pi / 2, self.pitch + d.y() * 0.008))
        self.update()

    def mouseReleaseEvent(self, e):
        self._drag = None

    def wheelEvent(self, e):
        y = e.angleDelta().y()
        if not y:  # horizontal scroll
            return
        self.dist = max(1.0, min(500.0, self.dist * 0.9 ** (y / 120)))  # 120 = one notch; touchpads send less
        self.update()

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.legend:
            self.legend.move(6, self.height() - 30 - self.legend.height())
        if self.gl_msg:
            self.gl_msg.setGeometry(self.rect())

    def showEvent(self, e):
        super().showEvent(e)
        ctx = self.context()  # no display / no GL at all: Qt never calls initializeGL
        if ctx is not None and not ctx.isValid():
            self._gl_failed()

    def _gl_failed(self):
        """Cover the widget with a plain message instead of a silent blank viewport."""
        self.gl = None
        if self.gl_msg is None:
            self.gl_msg = QLabel('OPENGL 3.3 UNAVAILABLE', self, alignment=Qt.AlignCenter)
            self.gl_msg.setStyleSheet(f"background: {T['void']}; color: {T['warn']}; font: 11pt '{MONO}';")
            self.gl_msg.lower()  # legend and toggles stay on top
        self.gl_msg.setGeometry(self.rect())
        self.gl_msg.show()

    # ---------------------------------------------------------------- GL
    def initializeGL(self):
        gl, self.prog = QOpenGLFunctions_3_3_Core(), QOpenGLShaderProgram(self)
        if not (gl.initializeOpenGLFunctions() and self.prog.addShaderFromSourceCode(QOpenGLShader.Vertex, VS)
                and self.prog.addShaderFromSourceCode(QOpenGLShader.Fragment, FS) and self.prog.link()):
            self._gl_failed()  # Qt has already logged the driver / shader messages
            return
        self.vao, self.vbo, self.cap = self._buffer(np.empty(1, VERTEX))
        self.ring_vao, self.ring_vbo, _ = self._buffer(rings())
        self.dirty, self.gl = True, gl  # set last: paintGL draws only once everything above exists
        # no explicit teardown: each viewport gets its own context, which takes its buffers with it when the widget
        # is deleted (GPU memory measured flat over 40 MainWindow-style central-widget swaps)

    def _buffer(self, arr):
        vao = QOpenGLVertexArrayObject(self)
        vao.create()
        vao.bind()
        vbo = QOpenGLBuffer(QOpenGLBuffer.VertexBuffer)
        vbo.create()
        vbo.bind()
        vbo.setUsagePattern(QOpenGLBuffer.DynamicDraw)
        vbo.allocate(arr.tobytes(), arr.nbytes)
        self.prog.bind()  # setAttributeBuffer, never a raw glVertexAttribPointer (unreliable in PySide6)
        self.prog.enableAttributeArray(0)
        self.prog.setAttributeBuffer(0, GL_FLOAT, 0, 3, VERTEX.itemsize)
        self.prog.enableAttributeArray(1)
        self.prog.setAttributeBuffer(1, GL_UNSIGNED_BYTE, 12, 4, VERTEX.itemsize)
        vao.release()
        self.prog.release()
        return vao, vbo, arr.nbytes

    def paintGL(self):
        f = self.gl
        if f is None:
            return
        if self.dirty:
            self.vbo.bind()
            if self.data.nbytes > self.cap:
                self.vbo.allocate(self.data, self.data.nbytes)
                self.cap = self.data.nbytes
            elif self.data.nbytes:
                self.vbo.write(0, self.data, self.data.nbytes)
            self.n, self.dirty = len(self.data), False
        bg = QColor(T['void'])
        f.glClearColor(bg.redF(), bg.greenF(), bg.blueF(), 1.0)
        f.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        # the HUD's QPainter leaves GL state behind every frame, so set everything again each time. On xcb it leaves
        # blending on, which dimmed every point to ~54 % from the second frame (offscreen grabs never showed it)
        f.glEnable(GL_DEPTH_TEST)
        f.glEnable(GL_PROGRAM_POINT_SIZE)
        f.glDisable(GL_BLEND)
        p = self.prog
        p.bind()
        p.setUniformValue('mvp', self.mvp())
        p.setUniformValue1i('mode', SENSOR)
        self.ring_vao.bind()
        k = 180
        for i in range(len(RING_RADII)):
            f.glDrawArrays(GL_LINE_LOOP, i * k, k)
        lo = 70 / 255 if T['void'] == '#000000' else 190 / 255  # neutral grey start of the ramps (preview2.py)
        p.setUniformValue1i('mode', self.cmode)
        p.setUniformValue1f('psize', self.point_size * self.devicePixelRatioF())
        p.setUniformValue('lo', QVector3D(lo, lo, lo))
        self.vao.bind()
        if self.n:
            f.glDrawArrays(GL_POINTS, 0, self.n)
        self.vao.release()
        p.release()
        f.glDisable(GL_DEPTH_TEST)
        self.paint_hud()

    def paint_hud(self):
        p = QPainter(self)
        p.setRenderHint(QPainter.TextAntialiasing)
        W, Hh = self.width(), self.height()
        mono = lambda s: QFont(MONO, s)
        top = self.controls.geometry().bottom() + 6 if self.controls else 0  # tag goes under the toggles
        hold = top + (60 if self.tag else 0)  # near-opaque behind every toggle row and the tag, then fade out
        fade = max(96, hold + 40)
        g = QLinearGradient(0, 0, 0, fade)
        c0, c1 = QColor(T['void']), QColor(T['void'])
        c0.setAlpha(235)
        c1.setAlpha(0)
        g.setColorAt(0, c0)
        g.setColorAt(hold / fade, c0)
        g.setColorAt(1, c1)
        p.fillRect(QRectF(0, 0, W, fade), g)  # keeps HUD text legible over points
        if self.tag:
            label, value, col = self.tag
            p.setFont(mono(9))
            p.setPen(QColor(T['fg3']))
            p.drawText(16, top + 24, label)
            p.setFont(mono(22))
            p.setPen(QColor(T[col]))
            p.drawText(16, top + 54, value)
        right = W  # counts stop short of the readout so narrow (split) views do not overlap
        if self.readout:
            big, cap, col = self.readout
            right = W - 18 - max(QFontMetrics(mono(28)).horizontalAdvance(big),
                                 QFontMetrics(mono(8)).horizontalAdvance(cap)) - 24
            p.setFont(mono(28))
            p.setPen(QColor(T['fg']))
            p.drawText(QRectF(0, Hh - 64, W - 18, 40), Qt.AlignRight, big)
            p.setFont(mono(8))
            p.setPen(QColor(T[col]))
            p.drawText(QRectF(0, Hh - 24, W - 20, 14), Qt.AlignRight, cap)
        if self.counts:
            text = f'{len(self.data):,} PTS' + ''.join(
                f'   ·   {SHORT.get(name, name.upper())} {len(xyz):,}' for name, xyz, _, _ in self.layers)
            p.setFont(mono(8))
            p.setPen(QColor(T['fg3']))
            p.drawText(16, Hh - 16, QFontMetrics(mono(8)).elidedText(text, Qt.ElideRight, max(0, right - 16)))
        p.end()


def grab_with_children(gl):
    """`grabFramebuffer()` plus the child widgets (legend, toggles) that it leaves out."""
    img = gl.grabFramebuffer()
    p = QPainter(img)
    for c in gl.findChildren(QWidget, options=Qt.FindDirectChildrenOnly):
        if c.isVisible():
            c.render(p, c.pos(), renderFlags=QWidget.DrawChildren)
    p.end()
    return img

