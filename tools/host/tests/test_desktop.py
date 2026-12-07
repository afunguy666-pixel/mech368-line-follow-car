"""End-to-end regression through the GUI's normal serial worker and session reader."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication

from recording import Replay
from ui.main_window import MainWindow


class DesktopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def wait(self, condition):
        deadline = time.monotonic() + 6
        while not condition():
            self.app.processEvents()
            if time.monotonic() > deadline:
                self.fail(self.window.connection.text() + " " + self.window.status.text())
            time.sleep(0.005)

    def test_simulated_session_and_reverse_seek(self):
        with TemporaryDirectory() as root:
            w = self.window = MainWindow()
            w.root = Path(root)
            w.port.setCurrentText("SIM")
            w.record.setChecked(True)
            w.connect_device()
            try:
                self.wait(lambda: w.ready and w.monitor.times and len(w.controls.params) == 25)
                w.controls.send.emit(0x16, {"count": 5})
                self.wait(lambda: bool(w.baseline))
                w.controls.send.emit(0x22, {"id": 5, "type": "int", "value": 75})
                self.wait(lambda: w.values.get("FORWARD_PWM") == 75 and not w.verify)
                w.controls.start.click()
                self.wait(lambda: w.monitor.samples[-1]["state"] == 2)
                self.wait(lambda: w.monitor.issues.count() > 0)
                w.emergency.click()
                self.wait(lambda: w.monitor.samples[-1]["state"] == 12)
                path = w.recorder.path
                w.disconnect_device()
                self.wait(lambda: w.link is None)
                self.assertGreater((path / "raw.bin").stat().st_size, 0)
                w.load_replay(Replay(path))
                self.assertFalse(w.controls.start.isEnabled())
                w.scrub(100000)
                self.wait(lambda: w.index == len(w.replay.events))
                self.assertEqual(w.values["FORWARD_PWM"], 75)
                self.assertEqual(w.monitor.samples[-1]["state"], 12)
                w.scrub(0)
                self.wait(lambda: w.cursor == w.begin)
                self.assertEqual(w.values["FORWARD_PWM"], 80)
            finally:
                if w.link:
                    w.disconnect_device()
                    self.wait(lambda: w.link is None)
                w.close()
