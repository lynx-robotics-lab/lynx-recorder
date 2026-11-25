# THROWAWAY spike: QOpenGLWidget point cloud bench + screenshot test.
# usage: spike.py bench [secs] [vsync0|vsync1] | shot [outprefix]
import sys, time, math, ctypes, numpy as np
from PySide6.QtCore import QTimer, Qt, QElapsedTimer
from PySide6.QtGui import QSurfaceFormat, QMatrix4x4, QVector3D, QOpenGLContext
from PySide6.QtWidgets import QApplication, QMainWindow
from PySide6.QtOpenGLWidgets import QOpenGLWidget
from PySide6.QtOpenGL import QOpenGLVersionFunctionsFactory, QOpenGLFunctions_3_3_Core as F

import os; NPZ = os.environ.get('NPZ', '/home/mt-labpc/HESAI lidar/rigcapture/docs/ui-spec/data.npz')
VS = """#version 330 core
layout(location=0) in vec3 p; layout(location=1) in vec4 c;
uniform mat4 mvp; out vec4 vc;
void main(){ gl_Position = mvp*vec4(p,1); gl_PointSize = 2.0; vc = c; }"""
FS = """#version 330 core
in vec4 vc; out vec4 o; void main(){ o = vc; }"""
GL_POINTS, GL_FLOAT, GL_UNSIGNED_BYTE, GL_ARRAY_BUFFER, GL_DYNAMIC_DRAW = 0, 0x1406, 0x1401, 0x8892, 0x88E8
GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST, GL_PROGRAM_POINT_SIZE = 0x4000, 0x100, 0xB71, 0x8642

d = np.load(NPZ)
HES = d['hesai'][:, :3].copy(); HI = d['hesai'][:, 3]
LIV = d['livox'][:20000, :3].copy()          # 144400 + 20000 = 164400 pts
N = len(HES) + len(LIV)
DT = np.dtype([('p', '<f4', 3), ('c', 'u1', 4)])   # 16 B/vertex interleaved

def make_frame(t):
    """New arrays each call: jittered xyz + intensity-ramped color (Hesai grey, Livox violet)."""
    a = np.empty(N, DT)
    rng = np.random.default_rng(int(t * 10) & 0xFFFF)
    a['p'][:len(HES)] = HES + rng.normal(0, .01, HES.shape).astype('f4')
    a['p'][len(HES):] = LIV + rng.normal(0, .01, LIV.shape).astype('f4')
    g = (80 + 170 * HI / 255).astype('u1')
    a['c'][:len(HES)] = np.stack([g, g, g, np.full_like(g, 255)], 1)
    a['c'][len(HES):] = (198, 170, 255, 255)
    return a

class GL(QOpenGLWidget):
    def __init__(s):
        super().__init__(); s.ang = 0.; s.data = make_frame(0); s.dirty = True
        s.t_paint = []; s.t_gpu = []; s.last = None; s.ivals = []
    def initializeGL(s):
        ctx = QOpenGLContext.currentContext()
        s.f = QOpenGLVersionFunctionsFactory.get(QSurfaceFormat.defaultFormat() if False else __import__('PySide6.QtOpenGL',fromlist=['x']).QOpenGLVersionProfile(), ctx) if False else F(); assert s.f.initializeOpenGLFunctions()
        from PySide6.QtOpenGL import QOpenGLShaderProgram, QOpenGLBuffer, QOpenGLVertexArrayObject
        from PySide6.QtOpenGL import QOpenGLShader
        s.prog = QOpenGLShaderProgram(s)
        s.prog.addShaderFromSourceCode(QOpenGLShader.Vertex, VS); s.prog.addShaderFromSourceCode(QOpenGLShader.Fragment, FS)
        assert s.prog.link(), s.prog.log()
        s.vao = QOpenGLVertexArrayObject(s); s.vao.create(); s.vao.bind()
        s.vbo = QOpenGLBuffer(QOpenGLBuffer.VertexBuffer); s.vbo.create(); s.vbo.bind()
        s.vbo.setUsagePattern(QOpenGLBuffer.DynamicDraw); s.vbo.allocate(s.data.tobytes(), s.data.nbytes)
        s.prog.bind()   # setAttributeBuffer == glVertexAttribPointer with a real byte offset (raw f.glVertexAttribPointer(..., ptr) is unreliable in PySide6)
        s.prog.enableAttributeArray(0); s.prog.setAttributeBuffer(0, GL_FLOAT, 0, 3, 16)
        s.prog.enableAttributeArray(1); s.prog.setAttributeBuffer(1, GL_UNSIGNED_BYTE, 12, 4, 16)
        s.f.glEnable(GL_PROGRAM_POINT_SIZE)
        s.info = (s.f.glGetString(0x1F01), s.f.glGetString(0x1F02))
    def set_points(s, arr): s.data = arr; s.dirty = True; s.update()
    def paintGL(s):
        t0 = time.perf_counter()
        if s.last is not None: s.ivals.append((t0 - s.last) * 1e3)
        s.last = t0
        f = s.f
        if s.dirty:
            s.vbo.bind(); s.vbo.write(0, s.data.tobytes(), s.data.nbytes); s.dirty = False   # orphan-free sub-upload
        f.glClearColor(0, 0, 0, 1); f.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        m = QMatrix4x4(); w, h = max(s.width(), 1), max(s.height(), 1)
        m.perspective(45, w / h, .5, 400)
        r = 60; m.lookAt(QVector3D(r * math.cos(s.ang), r * math.sin(s.ang), 30), QVector3D(0, 0, 0), QVector3D(0, 0, 1))
        s.prog.bind(); s.prog.setUniformValue('mvp', m); s.vao.bind()
        f.glDrawArrays(GL_POINTS, 0, N)
        s.err = f.glGetError()
        t1 = time.perf_counter(); f.glFinish(); t2 = time.perf_counter()
        s.t_paint.append((t1 - t0) * 1e3); s.t_gpu.append((t2 - t0) * 1e3)

def pct(a): a = np.array(a); return f"median {np.median(a):.2f} ms  p99 {np.percentile(a,99):.2f} ms  max {a.max():.2f}  n={len(a)}"

def main():
    mode = sys.argv[1]
    fmt = QSurfaceFormat(); fmt.setVersion(3, 3); fmt.setProfile(QSurfaceFormat.CoreProfile); fmt.setDepthBufferSize(24)
    fmt.setSwapInterval(0 if 'vsync0' in sys.argv else 1); QSurfaceFormat.setDefaultFormat(fmt)
    app = QApplication(sys.argv)
    win = QMainWindow(); gl = GL(); win.setCentralWidget(gl); win.resize(1280, 800); win.show()
    def pump(ms):
        e = QElapsedTimer(); e.start()
        while e.elapsed() < ms: app.processEvents(); time.sleep(0.002)
    pump(500)
    print('GL err', gl.err, 'GL:', gl.info, 'platform', app.platformName(), flush=True)
    if mode == 'bench':
        secs = float(sys.argv[2]); t0 = time.perf_counter(); gen = []
        def orbit(): gl.ang += 0.02; gl.update()
        def upd():
            g0 = time.perf_counter(); a = make_frame(time.perf_counter()); gen.append((time.perf_counter() - g0) * 1e3); gl.set_points(a)
        to = QTimer(); to.setTimerType(Qt.PreciseTimer); to.timeout.connect(orbit); to.start(16)
        tu = QTimer(); tu.setTimerType(Qt.PreciseTimer); tu.timeout.connect(upd); tu.start(100)
        gl.ivals.clear(); gl.t_paint.clear(); gl.t_gpu.clear()
        while time.perf_counter() - t0 < secs: app.processEvents(); time.sleep(0.0005)
        print('frame interval:', pct(gl.ivals)); print('paintGL cpu (submit):', pct(gl.t_paint))
        print('paintGL +glFinish (incl upload+GPU):', pct(gl.t_gpu)); print('numpy make_frame:', pct(gen))
        print('fps', 1000 / np.mean(gl.ivals))
    else:
        pre = sys.argv[2]; gl.ang = 0.5; gl.update(); pump(500)
        for name, fn in [('widget_grab', lambda: gl.grab().toImage()), ('grabFramebuffer', gl.grabFramebuffer), ('window_grab', lambda: win.grab().toImage())]:
            try:
                im = fn(); im.save(f'{pre}_{name}.png'); a = np.frombuffer(im.constBits(), 'u1').reshape(im.height(), im.width(), -1)
                print(f'{name}: {im.width()}x{im.height()} nonblack_frac={(a[..., :3].max(-1) > 8).mean():.4f}')
            except Exception as ex: print(name, 'FAIL', ex)
    win.close(); app.quit()
main()
