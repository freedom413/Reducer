"""VisPy line rendering inside Qt's plot viewport; Qt retains axes and interaction."""
import logging
import os
import weakref
from functools import partial

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QTimer
from PySide6.QtGui import QOffscreenSurface, QOpenGLContext, QPaintEngine
from PySide6.QtWidgets import QApplication, QGraphicsView

log = logging.getLogger(__name__)

_VERTEX = """
attribute vec2 position;
uniform vec2 scale;
uniform vec2 offset;
void main() { gl_Position = vec4(position * scale + offset, 0.0, 1.0); }
"""
_FRAGMENT = """
uniform vec4 color;
void main() { gl_FragColor = color; }
"""


def _available():
    if os.getenv('REDUCER_RENDERER', 'auto').lower() == 'cpu':
        return False
    if QApplication.platformName() in ('offscreen', 'minimal'):
        return False
    app = QApplication.instance()
    if not hasattr(app, '_waveform_gl'):
        try:
            from vispy import gloo
            context = QOpenGLContext()
            surface = QOffscreenSurface()
            surface.create()
            app._waveform_gl = (context.create() and surface.isValid()
                                and context.makeCurrent(surface))
            if app._waveform_gl:
                context.doneCurrent()
            else:
                log.warning('OpenGL unavailable; using CPU waveforms')
        except Exception:
            log.exception('VisPy unavailable; using CPU waveforms')
            app._waveform_gl = False
    return app._waveform_gl


def create_waveform_plot():
    plot = pg.PlotWidget()
    if _available():
        plot.useOpenGL(True)
        plot.setViewportUpdateMode(QGraphicsView.ViewportUpdateMode.FullViewportUpdate)
        plot.waveform_gpu = WaveformRenderer(plot)
    return plot


def _paint(ref, painter, option, widget=None):
    item = ref()
    renderer = getattr(item.getViewWidget(), 'waveform_gpu', None)
    if (renderer is not None and not item._exportOpts and painter.isActive()
            and painter.paintEngine().type() == QPaintEngine.Type.OpenGL2
            and renderer.draw(item, painter)):
        return
    pg.PlotCurveItem.paint(item, painter, option, widget)


def attach_waveform(curve):
    # Only intercept the line, not markers, menus, axes or export painters.
    if getattr(curve.getViewWidget(), 'waveform_gpu', None) is not None:
        curve.curve.paint = partial(_paint, weakref.ref(curve.curve))


class QtFramebuffer:
    def __init__(self, viewport):
        self.viewport = viewport

    def _vispy_get_fb_bind_location(self):
        # QOpenGLWidget renders to a nonzero FBO that changes on resize.
        return self.viewport.defaultFramebufferObject()


class WaveformRenderer:
    def __init__(self, plot):
        self.plot = weakref.proxy(plot)
        self.context = None
        self.frames = 0
        self.failed = False

    def fallback(self):
        self.plot.useOpenGL(False)
        self.plot.waveform_gpu = None
        self.plot.viewport().update()

    def draw(self, item, painter):
        if self.failed:
            return False
        x, y = item.getData()
        if x is None or len(x) < 2:
            return False
        transform = painter.deviceTransform()
        if transform.m12() or transform.m21():
            return False
        viewport = self.plot.viewport()
        ratio = viewport.devicePixelRatioF()
        width, height = round(viewport.width() * ratio), round(viewport.height() * ratio)
        if not width or not height:
            return False
        rect = self.plot.viewportTransform().mapRect(item.getViewBox().sceneBoundingRect())
        painter.beginNativePainting()
        try:
            from vispy import gloo
            from vispy.gloo.context import FakeCanvas, set_current_canvas, forget_canvas
            current = QOpenGLContext.currentContext()
            if current is None:
                raise RuntimeError('No current OpenGL context')
            if current is not self.context:
                self.context = current
                self.canvas = FakeCanvas()
                self.canvas._backend = QtFramebuffer(viewport)
                self.program = gloo.Program(_VERTEX, _FRAGMENT)
                self.buffer = gloo.VertexBuffer()
            set_current_canvas(self.canvas)
            try:
                # Rebase before float32 conversion to preserve long-running sample indices.
                x0, y0 = float(x[0]), float(y[0])
                vertices = np.empty((len(x), 2), dtype=np.float32)
                np.subtract(x, x0, out=vertices[:, 0], dtype=np.float64)
                np.subtract(y, y0, out=vertices[:, 1], dtype=np.float64)
                if not np.isfinite(vertices).all():
                    return False
                self.buffer.set_data(vertices)
                self.program['position'] = self.buffer
                self.program['scale'] = (2 * transform.m11() / width, -2 * transform.m22() / height)
                px, py = transform.map(x0, y0)
                self.program['offset'] = (2 * px / width - 1, 1 - 2 * py / height)
                self.program['color'] = item.opts['pen'].color().getRgbF()
                gloo.set_viewport(0, 0, width, height)
                gloo.set_state(depth_test=False, blend=False, scissor_test=True, stencil_test=False)
                gloo.set_scissor(round(rect.left() * ratio), height - round(rect.bottom() * ratio),
                                 round(rect.width() * ratio), round(rect.height() * ratio))
                self.program.draw('line_strip')
                gloo.set_state(scissor_test=False)
                self.canvas.flush()
                self.frames += 1
            finally:
                forget_canvas(self.canvas)
            return True
        except Exception:
            log.exception('VisPy rendering failed; switching plot to CPU')
            self.failed = True
            QTimer.singleShot(0, viewport, self.fallback)
            return False
        finally:
            painter.endNativePainting()
