"""Verify that UI cancellation/close cannot orphan the camera workflow thread."""
import os
import time
from unittest.mock import Mock, patch

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PySide6.QtCore import QObject, Signal
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QWidget

from pcbvision.backtracking_window import BacktrackingWindow
from test_backtracking import Scene


class Worker(QObject):
    message = Signal(str)


class Camera(QWidget):
    snapshot_ready = Signal(object)
    def __init__(self):
        super().__init__()
        self.worker = Worker()
        self._message = Mock()
        self._pcb_pose_succeeded = Mock()
        self._busy = self._tuning = False
        self._pending_tunes = {}
        self._is_open = True
        self._active_production_profile = 'test'
        self._capabilities = {}
        self._camera_intrinsic_identity = Mock(return_value={})
        self._production_store = Mock()
        self.frames = 0
        self.scene = Scene()

    def capture_snapshot(self):
        import numpy as np
        self.frames += 1
        self.snapshot_ready.emit(np.zeros((20, 30), np.uint8))


def wait_for(app, condition):
    deadline = time.monotonic()+5.
    while time.monotonic() < deadline:
        app.processEvents()
        if condition(): return
        QTest.qWait(10)
    assert condition()


def test_record_and_teach_use_a_fresh_capture_then_save_under_active_profile():
    app = QApplication.instance() or QApplication([])
    camera = Camera(); dialog = BacktrackingWindow(camera); dialog.show()
    scene = camera.scene
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value={**scene.context, 'name': 'test'}), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a: scene.image()):
            scene.tcp[2] = 12.
            dialog.record.click()
            wait_for(app, lambda: dialog.job is None)
            assert dialog.pickup['xyz'][2] == 12.
            assert dialog.teach.isEnabled()
            scene.tcp[2] = 50.
            dialog.teach.click()
            wait_for(app, lambda: dialog.job is None)
            assert camera.frames == 1
            name, template = camera._production_store().save_backtracking.call_args.args
            assert name == 'test' and template['capture_z_mm'] == 50.
            assert template['pickup_xyz'][2] == 12.
            assert not scene.commands
            camera._pcb_pose_succeeded.assert_not_called()
        closed = []
        dialog.finished.connect(closed.append)
        dialog.close()
        app.processEvents()
        assert closed
    finally:
        dialog.close(); camera.close(); app.processEvents()


def test_alignment_button_waits_reimages_and_reports_measured_success():
    from types import SimpleNamespace
    from PySide6.QtWidgets import QMessageBox
    from pcbvision.backtracking import AlignmentRunner
    app = QApplication.instance() or QApplication([])
    camera = Camera(); dialog = BacktrackingWindow(camera); dialog.show()
    scene = camera.scene
    scene.point += [7., -2.]
    scene.board_angle += 12.
    display = SimpleNamespace(result='old result')
    def configure(_context):
        dialog.preview = display
    measured_results = []
    def progress(payload):
        assert display.result is None
        measured_results.append(payload['result'])
    dialog.progress = progress
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value={**scene.context, 'name': 'test'}), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch.object(dialog, 'configure_preview', side_effect=configure), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a: scene.image()), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog.align.click()
            wait_for(app, lambda: dialog.job is None)
            assert dialog.status.text().startswith('Aligned:')
            assert camera.frames == len(scene.commands)+1
            assert len(scene.commands) > 1
            assert scene.tcp[2] == 50.
            assert len(measured_results) > 1
            assert display.result is measured_results[-1]
            camera._pcb_pose_succeeded.assert_not_called()
    finally:
        dialog.close(); camera.close(); app.processEvents()


def test_close_cancels_while_waiting_for_camera_without_orphaning_thread():
    app = QApplication.instance() or QApplication([])
    camera = Camera(); dialog = BacktrackingWindow(camera); dialog.show()
    scene = camera.scene
    dialog.pickup = dict(xyz=[0., 0., 10.], yaw_deg=17., token='session',
                         tool_signature='tool', fingerprint='geometry')
    camera.capture_snapshot = Mock()  # delayed camera: no frame yet
    closed = []; dialog.finished.connect(closed.append)
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value={**scene.context, 'name': 'test'}), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene):
            dialog.start('teach')
            wait_for(app, lambda: camera.capture_snapshot.called)
            dialog.close()
            wait_for(app, lambda: bool(closed))
            assert dialog.job is None
            assert not scene.commands
    finally:
        dialog.close(); camera.close(); app.processEvents()
