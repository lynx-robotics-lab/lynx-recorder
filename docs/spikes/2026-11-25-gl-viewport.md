# Lynx Recorder GL viewport spike (throwaway)

Code: `/tmp/lynx-spike-gl/spike.py` (~110 lines; `bench` and `shot` modes). Raw bench output: `scratch/bench_*.txt`. Evidence PNGs: `shots/`.
Test scene: 144,400 Hesai points plus 20,000 Livox points, 164,400 in total. One interleaved VBO, 16 B/vertex (float xyz + uint8 rgba), 2 px points, 1280x800 window.

## BLOCKER (read first): PySide6 6.12.0 on Python 3.10 corrupts the None refcount
- Every PySide6 method that returns void (`QMatrix4x4.lookAt/translate/perspective`, `QVector3D.setX`, `QRectF.setWidth`, ...) decrements `sys.getrefcount(None)` by 1 per call.
- The process dies with `Fatal Python error: none_dealloc: deallocating None` after about 4,000-20,000 calls. This is the likely root cause of the `QPainterPath.lineTo` crash.
- Reproduced with a plain `QVector3D().setX` loop (no GL).
- Python 3.12 is not affected, because None is immortal there. 2M `setX` calls in the container were fine, and the 30 s bench ran OK.
- PySide6-Essentials 6.11.3, 6.10.3 and 6.8.3 on 3.10 do not leak (200k calls, no crash).
- **Pin `PySide6-Essentials>=6.8,<6.12` (tested 6.11.3) on 3.10. 6.12.0 is only safe on 3.12+.**

## Q1 Speed (RTX 5060 Ti, X11 :1, GL 3.3 core, PySide6 6.11.3 / py3.10)
30 s run: a 16 ms QTimer orbits the camera and a 100 ms QTimer builds new numpy arrays and re-uploads the whole 2.6 MB VBO.

| Metric | vsync on | vsync off |
|---|---|---|
| Frame interval, median | 15.8 ms | 15.8 ms |
| Frame interval, p99 | 21.6 ms | 21.5 ms |
| fps | 68.9 | 69.0 |
| paintGL CPU submit, median / p99 | 0.02 / 0.51 ms | 0.02 / 0.47 ms |
| paintGL + glFinish (upload + GPU), median / p99 / max | 0.10 / 0.79 / 1.04 ms | 0.11 / 0.93 / 1.14 ms |

- The interval is the QTimer period, not the GPU. The GPU cost is about 0.1 ms, so there is large headroom, and 60 fps orbit with 10 Hz updates is easy.
- The p99 interval of about 21 ms comes from the GUI thread being blocked while the 5.3 ms numpy `make_frame` runs in the spike. In the real app, build the frames off-thread and only upload on the GUI thread.
- The interval max of about 490 ms is the first frame (context and shader setup). Drop it.
- Not tested: real mouse events and a larger window. At this GPU cost they should not matter.

## Q2 Screenshots
Non-black means about 1.97% of pixels are lit. The 3.3 core context was created on every platform.

| Platform | `widget.grab()` | `grabFramebuffer()` | `window.grab()` |
|---|---|---|---|
| (a) X11 `:1`, NVIDIA | OK | OK | OK |
| (b) `QT_QPA_PLATFORM=offscreen` with `DISPLAY` set (NVIDIA GLX) | **grey `#eee`, no points** | **OK** | **grey, no points** |
| (b') `offscreen`, no `DISPLAY` | context creation fails | context creation fails | context creation fails |
| (c) xvfb + llvmpipe (container), xcb | OK | OK | OK |
| (c') container, `offscreen` + xvfb | grey, no points | OK | grey, no points |

- Under `offscreen`, Qt prints "QOpenGLWidget is not supported on this platform". Only `grabFramebuffer()` works there, and it needs some X display for GLX, so xvfb is still required.
- A "nonblack" check alone is misleading under `offscreen`: the grey `#eee` placeholder passes it. Check for the point colors or a known pixel.
- `LIBGL_ALWAYS_SOFTWARE=1` makes no difference inside the container, because Mesa already picks llvmpipe there.
- Evidence PNGs in `shots/`: `x11_*`, `offscreen_*`, `c_xvfb_*`, `c_sw_*`, `c_off_xvfb_*`. All the OK images show the same cloud: grey Hesai points and a violet Livox blob.

## Q3 Software GL (ubuntu:24.04, xvfb, llvmpipe 4.5 core, Mesa 25.2.8, 20 cores, same 30 s bench, PySide6 6.12.0 / py3.12)
- Frame interval: median 18.3 ms, p99 29.0 ms, about 51 fps.
- paintGL + glFinish: median 15.2 ms, p99 22.2 ms, max 25.3 ms.
- That is usable for CI screenshots, and even close to interactive on a 20-core box. On a small CI runner expect much slower, since llvmpipe scales with core count.

## Q4 Pip-only
- py3.10 here (venv, pip PySide6 6.12.0 and 6.11.3) and py3.12 in the container (6.12.0) both work with no system Qt. Use `PySide6-Essentials`, which includes QtOpenGL and QtOpenGLWidgets and is much smaller than the full `PySide6`.
- 6.12.0 on 3.10 is not usable (see the blocker above).
- Exact apt list that worked on ubuntu:24.04, with `--no-install-recommends`:
  `python3 python3-venv xvfb libgl1 libegl1 libglib2.0-0t64 libfontconfig1 libdbus-1-3 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-xkb1`
- Pulled in automatically: `xauth` (needed by `xvfb-run`), `libgl1-mesa-dri` and `libglx-mesa0` (llvmpipe, via libgl1), `libxkbcommon0`, and the other xcb libs.
- A broader list (`python3-pip`, `libxcb-*` extras, etc.) is not needed. The first attempt used python3-pip and only needed the ones above.
- Before `libglib2.0-0t64` and the five xcb/xkb libs were added, the import failed with `libglib-2.0.so.0` and "xcb-cursor0 needed" errors.

## Recommended approach
`QOpenGLWidget` (QtOpenGLWidgets) with `QSurfaceFormat` 3.3 core, depth 24. Use `QOpenGLFunctions_3_3_Core()` plus `initializeOpenGLFunctions()` inside `initializeGL`. PyOpenGL is not needed.
- Shaders and buffers: `QOpenGLShaderProgram`, `QOpenGLBuffer`, `QOpenGLVertexArrayObject`.
- Vertex layout: `prog.enableAttributeArray(i)` and `prog.setAttributeBuffer(i, GL_FLOAT, 0, 3, 16)` / `(i, GL_UNSIGNED_BYTE, 12, 4, 16)`, with a normalised uint8 rgba color.
- Data: `vbo.allocate(bytes, n)` once, then `vbo.write(0, arr.tobytes(), n)` per frame. A numpy structured array `[('p','<f4',3),('c','u1',4)]` works.
- Draw: `glEnable(GL_PROGRAM_POINT_SIZE)` (0x8642) and set `gl_PointSize` in the vertex shader. Uniform `mvp` via `prog.setUniformValue('mvp', QMatrix4x4)`, then `glDrawArrays(GL_POINTS, 0, n)`.
- Per-sensor color: the same VBO with a per-vertex rgba (as tested), or a `vec4` uniform per sensor draw call.
- Pitfalls found:
  - Raw `f.glVertexAttribPointer(..., int_or_None)` is rejected, or with `ctypes.c_void_p(0)` rendered a black frame. Use `setAttributeBuffer`.
  - Avoid `QMatrix4x4` method chains in hot loops on PySide 6.12 + py3.10 (the blocker above).
  - `QOpenGLWidget` is imported from `PySide6.QtOpenGLWidgets`, not `QtWidgets`.
  - Qt Quick / QRhi was not evaluated, because QOpenGLWidget has ample headroom.

## Screenshot recipe (CI, works)
`xvfb-run -a -s "-screen 0 1920x1080x24" python app.py --shot` and in the app `gl.grabFramebuffer().save(path)` for the viewport, `window.grab()` for the full UI.
- Pure `QT_QPA_PLATFORM=offscreen` (no X) cannot create a GL context here. Under offscreen plus a display, only `grabFramebuffer()` is valid.
- Composite chrome and viewport yourself in that case: `window.grab()` for the Qt widgets (the GL area shows blank), then paste the `grabFramebuffer()` image into the viewport rect (`gl.geometry()`).
- Simplest: use the xcb platform on both the real display and xvfb, where all three grab methods work and `window.grab()` already contains the GL content.
