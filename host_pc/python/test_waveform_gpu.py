"""Run separately on a desktop to verify actual GPU framebuffer pixels."""
import unittest
import numpy as np
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

if __package__:
    from .waveform_gpu import attach_waveform, create_waveform_plot
else:
    from waveform_gpu import attach_waveform, create_waveform_plot


class TestWaveformGPU(unittest.TestCase):
    def test_two_traces_after_resize(self):
        app = QApplication.instance() or QApplication([])
        plot = create_waveform_plot()
        self.addCleanup(plot.close)
        if not getattr(plot, 'waveform_gpu', None):
            self.skipTest('Requires desktop OpenGL')
        x = np.arange(100) + 100_000_000
        plot.setRange(xRange=(x[0], x[-1]), yRange=(-1, 1), padding=0)
        for level, color in [(0.5, 'r'), (-0.5, 'g')]:
            curve = plot.plot(x, np.full(len(x), level), pen=color)
            attach_waveform(curve)
        plot.show()
        for width in (640, 800):
            plot.resize(width, 400)
            app.processEvents()
            image = plot.viewport().grabFramebuffer().convertToFormat(QImage.Format.Format_RGBA8888)
            h, w = image.height(), image.width()
            rgba = np.frombuffer(image.bits(), np.uint8).reshape(h, w, 4)
            self.assertGreater(plot.waveform_gpu.frames, 0)
            for band, channel in [(rgba[:h//2], 0), (rgba[h//2:], 1)]:
                self.assertGreater(np.count_nonzero(band[:, :, channel] > 220), w // 2)


if __name__ == '__main__':
    unittest.main()
