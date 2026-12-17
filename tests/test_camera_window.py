"""Exercise asynchronous camera controls and selector delivery with a fake camera."""
import os
import sys
import threading
import time
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

try:
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication
except ImportError:
    QApplication = None
else:
    from pcbvision.camera_window import CameraWindow
    from tools.select_pcb_holes import HoleSelector
    from pcbvision.cad import BoardModel, CircleFeature


class FakeCamera:
    def __init__(self):
        self.is_open = False
        self.is_streaming = False
        self.resolution = (1600, 1200)
        self.resolution_id = 0
        self.thread_ids = set()
        self.applied = None
        self.apply_history = []
        self.tune_entered = threading.Event()
        self.tune_release = threading.Event()
        self.tune_release.set()
        self.snapshot_entered = threading.Event()
        self.snapshot_release = threading.Event()
        self.snapshot_release.set()
        self.fail_snapshot = False

    def record(self):
        self.thread_ids.add(threading.get_ident())

    def enumerate_devices(self):
        self.record()
        return [{"name": "Test Hikvision (123)", "sn": "123", "dev_info": "device"}]

    def open(self, device):
        self.record()
        assert device == "device"
        self.is_open = True

    def parameters(self):
        self.record()
        return {"resolution_id": self.resolution_id,
                "resolutions": [{"id": 0, "label": "1600 × 1200 — full"},
                                {"id": 1, "label": "800 × 600 — bin2x2"}],
                "acquisition_geometry": {"Width": self.resolution[0], "Height": self.resolution[1]},
                "exposure": {"value": 30000., "min": 100., "max": 1000000.},
                "gain": {"value": 3.5, "min": 0., "max": 24.}, "gamma": None,
                "auto_exposure": False, "reverse_x": False, "reverse_y": None}

    def apply_parameters(self, values):
        self.record()
        self.tune_entered.set()
        if not self.tune_release.wait(3):
            raise RuntimeError('Fake parameter write blocked')
        self.applied = values
        self.apply_history.append(dict(values))
        if 'resolution_id' in values:
            self.resolution_id = values['resolution_id']
            self.resolution = (1600, 1200) if self.resolution_id == 0 else (800, 600)

    def start_live(self):
        self.record()
        self.is_streaming = True

    def stop_live(self):
        self.record()
        self.is_streaming = False

    def capture_frame(self, timeout_ms=200):
        self.record()
        return np.full((self.resolution[1], self.resolution[0], 3), 9, np.uint8)

    def snapshot(self):
        self.record()
        self.snapshot_entered.set()
        if not self.snapshot_release.wait(2):
            raise RuntimeError("Fake snapshot blocked")
        if self.fail_snapshot:
            raise RuntimeError("Snapshot timed out")
        return np.full((1200, 1600, 3), (20, 60, 100), np.uint8)

    def close(self):
        self.record()
        self.is_streaming = self.is_open = False


@unittest.skipIf(QApplication is None, "PySide6 is not installed")
class CameraWindowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self._old_xdg_data_home = os.environ.get('XDG_DATA_HOME')
        self._test_data_home = tempfile.TemporaryDirectory(prefix='camera-window-test-')
        os.environ['XDG_DATA_HOME'] = self._test_data_home.name
        self.errors = []
        self.old_hook = sys.excepthook
        sys.excepthook = lambda *args: self.errors.append(args)
        self.fake = FakeCamera()
        self.window = CameraWindow(camera_factory=lambda: self.fake)
        self.worker = self.window.worker
        self.window.show()
        self.wait_until(lambda: self.window.open_button.isEnabled())

    def tearDown(self):
        self.fake.snapshot_release.set()
        self.fake.tune_release.set()
        self.window.close()
        self.wait_until(lambda: not self.worker.isRunning())
        self.app.processEvents()
        sys.excepthook = self.old_hook
        self.assertEqual(self.errors, [])
        if self._old_xdg_data_home is None:
            os.environ.pop('XDG_DATA_HOME', None)
        else:
            os.environ['XDG_DATA_HOME'] = self._old_xdg_data_home
        self._test_data_home.cleanup()

    def wait_until(self, predicate):
        deadline = time.monotonic() + 3
        while not predicate() and time.monotonic() < deadline:
            QTest.qWait(10)
        self.assertTrue(predicate())

    def open_camera(self):
        self.window.open_button.click()
        self.wait_until(lambda: self.window.snapshot_button.isEnabled())

    def test_controls_parameters_live_and_native_resolution_snapshot(self):
        self.assertFalse(self.window.snapshot_button.isEnabled())
        self.open_camera()
        self.assertFalse(self.window.float_controls["gamma"].isEnabled())
        self.assertFalse(self.window.reverse_y.isEnabled())
        self.window.auto_exposure.setChecked(True)
        self.assertFalse(self.window.float_controls["exposure"].isEnabled())
        self.window.auto_exposure.setChecked(False)
        self.window.float_controls["gain"].setValue(5.25)
        self.window.apply_button.click()
        self.wait_until(lambda: not self.window._busy)
        self.assertEqual(self.fake.applied["gain"], 5.25)
        self.assertNotIn("gamma", self.fake.applied)
        self.window.live_button.click()
        self.wait_until(lambda: not self.window._preview_image.isNull())
        self.assertEqual(self.window._preview_image.width(), 1280)
        snapshots = []
        self.window.snapshot_ready.connect(snapshots.append)
        self.window.snapshot_button.click()
        self.wait_until(lambda: bool(snapshots) and not self.window._busy)
        self.assertEqual(snapshots[0].shape, (1200, 1600, 3))
        np.testing.assert_array_equal(snapshots[0][0, 0], [20, 60, 100])
        self.assertTrue(self.window._is_live)
        self.window.live_button.click()
        self.wait_until(lambda: not self.window._is_live and not self.window._busy)
        self.window.disconnect_button.click()
        self.wait_until(lambda: not self.window._is_open and not self.window._busy)
        self.assertEqual(len(self.fake.thread_ids), 1)
        self.assertNotIn(threading.get_ident(), self.fake.thread_ids)

    def test_failed_snapshot_does_not_send_preview_as_snapshot(self):
        self.open_camera()
        self.fake.fail_snapshot = True
        snapshots = []
        self.window.snapshot_ready.connect(snapshots.append)
        self.window.snapshot_button.click()
        self.wait_until(lambda: not self.window._busy)
        self.assertEqual(snapshots, [])
        self.assertIn("timed out", self.window.status.text())
        self.assertTrue(self.window.snapshot_button.isEnabled())

    def test_pcb_pose_requires_matching_intrinsics_and_uses_native_snapshot(self):
        import json
        import tempfile
        from pathlib import Path
        from unittest.mock import patch as mock_patch
        from pcbvision.cad import BoardModel

        self.open_camera()
        self.addCleanup(self.window._settings.remove, 'pcb/intrinsics_path')
        self.addCleanup(self.window._settings.remove, 'pcb/dxf_path')
        self.addCleanup(self.window._settings.remove, 'pcb/layer')
        self.assertFalse(self.window.pcb_estimate_button.isEnabled())
        board = BoardModel(
            np.zeros(2), [np.array([[0., 0.], [20., 0.], [20., 10.], [0., 10.], [0., 0.]])],
            np.array([[1., 1.], [19., 1.], [1., 9.], [19., 9.]]), np.full(4, .5),
            ['a', 'b', 'c', 'd'], np.array([20., 10.]), 'mm')
        valid = {'schema_version': 1, 'kind': 'camera_intrinsics', 'model': 'opencv_pinhole_brown5',
                 'identity': {'backend': 'hikvision', 'serial': '123', 'image_size': [1600, 1200],
                              'resolution_id': 0, 'reverse_x': 0, 'reverse_y': 0},
                 'image_size': [1600, 1200], 'K': [[1000., 0., 800.], [0., 1000., 600.], [0., 0., 1.]],
                 'D': [0., 0., 0., 0., 0.], 'status': 'fit_complete_requires_independent_validation',
                 'warnings': []}
        with tempfile.TemporaryDirectory() as directory:
            dxf_path = Path(directory) / 'board.dxf'
            dxf_path.write_text('test')
            with mock_patch('pcbvision.cad.read_entities', return_value=[{8: ['OUTLINE']}]), \
                    mock_patch('pcbvision.cad.load_board', return_value=board):
                self.window._set_pcb_cad(dxf_path, 'OUTLINE')
            self.assertIs(self.window._pcb_board, board)
            path = Path(directory) / 'intrinsics.json'
            path.write_text(json.dumps(valid))
            self.window._set_pcb_intrinsics(path)
            self.assertTrue(self.window.pcb_estimate_button.isEnabled())

            mismatched = dict(valid, identity=dict(valid['identity'], image_size=[800, 600]),
                              image_size=[800, 600])
            mismatch_path = Path(directory) / 'mismatch.json'
            mismatch_path.write_text(json.dumps(mismatched))
            with self.assertRaisesRegex(ValueError, 'image_size'):
                self.window._set_pcb_intrinsics(mismatch_path)

            def estimate(frame, board, intrinsics, reference=None):
                self.assertEqual(frame.shape, (1200, 1600, 3))
                return {'image': frame, 'matrix': np.array([[1., 0., 0.], [0., -1., 0.]]),
                        'center_mm': np.array([10., 5.]), 'center_px': np.array([800., 600.]),
                        'angle_deg': 0., 'scale_px_per_mm': 1.,
                        'diagnostics': {'method': 'test', 'contour_support': 1.,
                                        'contour_visible': 1., 'coarse_ms': 3.}}

            with mock_patch('pcbvision.pose_estimation.estimate_pcb_pose', side_effect=estimate), \
                    mock_patch('pcbvision.pose_estimation.draw_pose_overlay', side_effect=lambda image, board, result: image.copy()):
                self.window.pcb_estimate_button.click()
                self.wait_until(lambda: self.window._pcb_pose_job is None and 'CAD area center' in self.window.pcb_result.text())
            self.assertIn('800.0, 600.0 px', self.window.pcb_result.text())
            self.assertIsNotNone(self.window._pcb_overlay_frame)

    def test_pcb_cad_and_intrinsics_buttons_open_qt_file_dialogs(self):
        from unittest.mock import patch as mock_patch
        from PySide6.QtWidgets import QFileDialog

        with mock_patch('pcbvision.camera_window.QFileDialog.getOpenFileName',
                        return_value=('', '')) as chooser:
            self.window.pcb_cad_button.click()
            chooser.assert_called_once()
            self.assertTrue(chooser.call_args.kwargs['options'] & QFileDialog.DontUseNativeDialog)

        self.open_camera()
        with mock_patch('pcbvision.camera_window.QFileDialog.getOpenFileName',
                        return_value=('', '')) as chooser:
            self.window.pcb_intrinsics_button.click()
            chooser.assert_called_once()
            self.assertTrue(chooser.call_args.kwargs['options'] & QFileDialog.DontUseNativeDialog)

        self.window._pcb_board = object()
        self.window._update_controls()
        with mock_patch('pcbvision.camera_window.QFileDialog.getOpenFileName',
                        return_value=('', '')) as chooser:
            self.window.pcb_sift_button.click()
            chooser.assert_called_once()
            self.assertTrue(chooser.call_args.kwargs['options'] & QFileDialog.DontUseNativeDialog)

    def test_pcb_anchor_editor_is_prominent_and_layer_selector_is_advanced(self):
        self.assertTrue(self.window.pcb_advanced_group.isHidden())
        self.window.pcb_advanced_toggle.click()
        self.assertFalse(self.window.pcb_advanced_group.isHidden())
        self.window.pcb_advanced_toggle.click()
        self.window._pcb_dxf_path = '/tmp/test-board.dxf'

        class Editor:
            def __init__(self, *args, **kwargs):
                self.args = args
                self.kwargs = kwargs
                self.sift_reference = None
                self.save_reference_button = type('Button', (), {'setEnabled': lambda *_: None})()
                self.reference_label = type('Label', (), {'setText': lambda *_: None})()
                self.snapshot_ready = None
                self.probe_pose_ready = type('Signal', (), {'connect': lambda *_: None})()
                self.sift_reference_ready = type('Signal', (), {'connect': lambda *_: None})()
                self.closed = type('Signal', (), {'connect': lambda *_: None})()
                self.destroyed = type('Signal', (), {'connect': lambda *_: None})()
            def setWindowTitle(self, *_): pass
            def load_camera_frame(self, *_): pass
            def show(self): pass
            def raise_(self): pass
            def activateWindow(self): pass
            def close(self): pass

        from unittest.mock import patch as mock_patch
        with mock_patch('tools.select_pcb_holes.HoleSelector', return_value=Editor()) as factory:
            self.window._open_anchor_editor()
        factory.assert_called_once()
        self.assertEqual(factory.call_args.args, ('/tmp/test-board.dxf',))
        self.assertTrue(callable(factory.call_args.kwargs['snapshot_callback']))
        self.assertEqual(factory.call_args.kwargs['initial_layer'], self.window.pcb_layer_combo.currentText() or 'KEEPOUTLAYER')
        self.assertIn('at least two CAD probe-pad centers', self.window.pcb_anchor_info.text())
        self.window._clear_anchor_editor(self.window._anchor_editor_image)

    def test_resume_live_preview_enabled_after_editor_closes_without_overlay(self):
        self.open_camera()
        class FakeSignal:
            def __init__(self): self.slots = []
            def connect(self, slot): self.slots.append(slot)
            def emit(self, *args):
                for slot in list(self.slots): slot(*args)

        class Editor:
            def __init__(self, *_args, **_kwargs):
                self.snapshot_callback = None
                self.closed = FakeSignal()
                self.destroyed = FakeSignal()
                self.probe_pose_ready = FakeSignal()
                self.sift_reference_ready = FakeSignal()
            def load_camera_frame(self, _frame): pass
            def setWindowTitle(self, *_): pass
            def show(self): pass
            def raise_(self): pass
            def activateWindow(self): pass

        self.window._pcb_dxf_path = '/tmp/test-board.dxf'
        editor = Editor()
        self.window.live_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        with patch('tools.select_pcb_holes.HoleSelector', return_value=editor) as factory:
            self.window._open_anchor_editor()
        editor.snapshot_callback = factory.call_args.kwargs['snapshot_callback']
        self.assertFalse(self.window.pcb_resume_button.isEnabled())

        # Registration snapshots intentionally leave acquisition stopped.
        editor.snapshot_callback()
        self.wait_until(lambda: not self.window._is_live and not self.window._busy)
        self.assertTrue(self.window.pcb_resume_button.isEnabled())

        # Closing hides the editor; it does not have to destroy the QObject.
        # The explicit close signal keeps the action available for the paused
        # registration image and the main-window Resume action starts streaming.
        editor.closed.emit()
        self.assertIsNone(self.window._anchor_editor_image)
        self.assertTrue(self.window.pcb_resume_button.isEnabled())
        self.assertIsNone(self.window._pcb_overlay_frame)

        self.window.pcb_resume_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        self.assertFalse(self.window.pcb_resume_button.isEnabled())

    def test_registration_capture_pauses_live_view_and_enables_resume(self):
        self.open_camera()
        self.window.live_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        self.assertFalse(self.window.pcb_resume_button.isEnabled())

        self.window.capture_registration_snapshot()
        self.wait_until(lambda: not self.window._is_live and not self.window._busy)
        self.assertTrue(self.window.pcb_resume_button.isEnabled())

        self.window.pcb_resume_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        self.assertFalse(self.window.pcb_resume_button.isEnabled())

    def test_backtracking_opens_live_and_fresh_captures_do_not_freeze_preview(self):
        self.open_camera()
        self.window._pcb_overlay_frame = np.zeros((20, 30, 3), np.uint8)
        with patch('pcbvision.backtracking_window.load_context', side_effect=ValueError('No calibration')):
            self.window.open_backtracking()
        dialog = self.window.backtracking_window
        try:
            self.wait_until(lambda: self.window._is_live and not self.window._busy)
            self.assertIsNone(self.window._pcb_overlay_frame)
            frames = []
            self.window.snapshot_ready.connect(frames.append)
            dialog.capture()  # no job: no capture command
            self.window.capture_snapshot()
            self.wait_until(lambda: bool(frames) and not self.window._busy)
            self.assertEqual(frames[0].shape, (1200, 1600, 3))
            self.assertTrue(self.window._is_live)
            # Even an old registration still cannot hide motion video.
            self.window._pcb_overlay_frame = np.zeros((20, 30, 3), np.uint8)
            self.window._show_preview(np.full((80, 100, 3), 170, np.uint8))
            self.assertEqual(self.window._preview_image.pixelColor(50, 40).red(), 170)
        finally:
            dialog.close()
            self.app.processEvents()

    def test_probe_registration_close_signal_fires_when_qt_hides_window(self):
        editor = HoleSelector()
        closed = []
        editor.closed.connect(lambda: closed.append(True))
        editor.close()
        self.assertEqual(closed, [True])

    def test_live_sliders_coalesce_edits_without_stopping_preview_or_resetting_drag(self):
        self.open_camera()
        self.window.live_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        gain = self.window.parameter_sliders['gain']
        self.fake.tune_release.clear()
        gain.slider.setSliderDown(True)
        gain.slider.setValue(250)  # 6 dB, first worker write
        self.wait_until(self.fake.tune_entered.is_set)
        # While the worker is blocked, the GUI can still accept a newer value.
        for position in (300, 500, 700, 750):
            gain.slider.setValue(position)
        self.assertEqual(gain.spin.value(), 18.)
        QTest.qWait(150)
        self.assertTrue(gain.slider.isEnabled())
        self.assertTrue(self.window._is_live)
        self.fake.tune_release.set()
        self.wait_until(lambda: len(self.fake.apply_history) == 2 and not self.window._tuning)
        self.assertEqual(self.fake.apply_history, [{'gain': 6.}, {'gain': 18.}])
        # Fake camera returns its old value; never jump back during a drag.
        self.assertEqual(gain.spin.value(), 18.)
        # Saved production settings are sourced from SDK readback, not the
        # requested slider position when a camera rejects/coerces a write.
        self.assertEqual(self.window._capabilities['gain']['value'], 3.5)
        self.assertTrue(self.fake.is_streaming)
        self.assertNotIn(threading.get_ident(), self.fake.thread_ids)
        gain.slider.setSliderDown(False)

    def test_exposure_scale_exact_entry_and_unsupported_slider(self):
        self.open_camera()
        exposure = self.window.parameter_sliders['exposure']
        self.assertFalse(self.window.parameter_sliders['gamma'].isEnabled())
        self.window.auto_exposure.setChecked(True)
        self.assertFalse(exposure.slider.isEnabled())
        self.wait_until(lambda: self.fake.applied == {'auto_exposure': True} and not self.window._tuning)
        self.window.auto_exposure.setChecked(False)
        exposure.slider.setValue(500)
        self.assertAlmostEqual(exposure.spin.value(), 10000., places=3)
        self.wait_until(lambda: self.fake.applied.get('exposure') == 10000. and not self.window._tuning)
        self.assertFalse(self.fake.applied['auto_exposure'])
        gain = self.window.parameter_sliders['gain']
        gain.spin.setFocus()
        gain.spin.setValue(5.25)
        gain.spin.editingFinished.emit()
        self.wait_until(lambda: self.fake.applied == {'gain': 5.25} and not self.window._tuning)
        self.assertEqual(gain.slider.value(), round(5.25 / 24 * 1000))
        self.fake.apply_history.clear()
        self.window._set_parameters(self.fake.parameters())
        QTest.qWait(150)
        self.assertEqual(self.fake.apply_history, [])  # readback never writes

    def test_resolution_apply_updates_native_size_indicator_while_preview_display_stays_fit(self):
        self.open_camera()
        self.window.live_button.click()
        self.wait_until(lambda: self.window._is_live and not self.window._busy)
        self.assertIn('1600 × 1200 px', self.window.resolution_info.text())
        self.window.resolution_combo.setCurrentIndex(1)
        self.assertIn('pending Apply', self.window.resolution_info.text())
        self.assertEqual(self.fake.resolution, (1600, 1200))
        self.window.apply_button.click()
        self.wait_until(lambda: self.fake.resolution == (800, 600) and not self.window._busy)
        self.assertIn('800 × 600 px', self.window.resolution_info.text())
        self.assertIn('800 × 600 — bin2x2', self.window.resolution_info.text())
        self.assertTrue(self.fake.is_streaming)
        self.window._show_preview(np.zeros((480, 640, 3), np.uint8))  # display-only downscaled frame
        self.assertEqual(self.window._preview_image.width(), 640)
        self.assertIn('800 × 600 px', self.window.resolution_info.text())
        self.assertIn('800 × 600 px', self.window.resolution_info.text())

    def test_close_during_snapshot_waits_for_worker_and_discards_late_frame(self):
        self.open_camera()
        self.fake.snapshot_release.clear()
        snapshots = []
        self.window.snapshot_ready.connect(snapshots.append)
        self.window.snapshot_button.click()
        self.wait_until(self.fake.snapshot_entered.is_set)
        self.window.close()
        self.assertTrue(self.worker.isRunning())
        self.assertTrue(self.window._closing)
        self.fake.snapshot_release.set()
        self.wait_until(lambda: not self.worker.isRunning() and not self.window.isVisible())
        self.assertEqual(snapshots, [])
        self.assertFalse(self.fake.is_open)

    def test_snapshot_loads_into_selector_and_keeps_recipe_without_registering(self):
        root = HoleSelector()
        board = BoardModel(np.zeros(2), [], np.array([[1., 15.], [33., 15.], [1., 2.], [33., 2.]]),
                           np.full(4, .6), ["a", "b", "c", "d"], np.array([34., 21.]), "mm",
                           [CircleFeature(np.array([8., 8.]), .4, "probe", "TOPSOLDER"),
                            CircleFeature(np.array([20., 8.]), .4, "probe2", "TOPSOLDER")])
        with patch("tools.select_pcb_holes.load_board", return_value=board):
            root.load_path("board.dxf")
        root.canvas.assignments = {i: i for i in range(4)}
        root.update_assignments()
        root.extra_anchors.append({"feature_index": 0, "cad_center": np.array([8., 8.]),
                                   "clicked_image_px": np.array([200., 200.]),
                                   "image_center_px": np.array([200., 200.]), "refined": False})
        root.extra_anchors.append({"feature_index": 1, "cad_center": np.array([20., 8.]),
                                   "clicked_image_px": np.array([400., 200.]),
                                   "image_center_px": np.array([400., 200.]), "refined": False})
        self.window.snapshot_ready.connect(root.load_camera_frame)
        self.open_camera()
        with patch("tools.select_pcb_holes.detect_anchor_centers") as detector:
            self.window.snapshot_button.click()
            self.wait_until(lambda: root.gray_image is not None)
            detector.assert_not_called()
        self.assertEqual(root.gray_image.shape, (1200, 1600))
        np.testing.assert_array_equal(root.source_bgr_image[0, 0], [20, 60, 100])
        self.assertEqual(len(root.extra_anchors), 2)
        self.assertTrue(all(anchor["clicked_image_px"] is None for anchor in root.extra_anchors))
        self.assertIsNone(root.image_path)
        self.assertIn("Hikvision snapshot", root.image_source)
        self.assertFalse(root.register_button.isEnabled())
        self.assertNotIn("ms", root.runtime_label.text())
        root.close()

    def test_missing_sdk_is_reported_and_find_can_retry(self):
        self.window.worker._factory = lambda: (_ for _ in ()).throw(RuntimeError("SDK missing"))
        # Use a separate worker/window so the already-created fake isn't reused.
        other = CameraWindow(camera_factory=self.window.worker._factory)
        other_worker = other.worker
        try:
            self.wait_until(lambda: not other._busy)
            self.assertIn("SDK missing", other.status.text())
            self.assertTrue(other.refresh_button.isEnabled())
            self.assertFalse(other.open_button.isEnabled())
        finally:
            other.close()
            self.wait_until(lambda: not other_worker.isRunning())

    def test_preview_only_crosshair_does_not_modify_image_pixels(self):
        other = CameraWindow(camera_factory=FakeCamera, camera_name="MindVision", preview_only=True)
        worker = other.worker
        try:
            other.show()
            self.wait_until(lambda: not other._busy)
            self.assertFalse(other.snapshot_button.isVisible())
            self.assertTrue(other.crosshair.isChecked())
            self.assertIn("MindVision", other.windowTitle())
            frame = np.full((120, 160, 3), 23, np.uint8)
            other._show_preview(frame)
            original = other._preview_image.copy()
            other.crosshair.setChecked(False)
            self.assertEqual(other._preview_image, original)
            self.assertTrue(np.all(frame == 23))
        finally:
            other.close()
            self.wait_until(lambda: not worker.isRunning())

    def test_resolution_contrast_and_manual_exposure_are_submitted_to_worker(self):
        self.open_camera()
        parameters = dict(self.window._capabilities)
        parameters.update({"contrast": {"value": 100, "min": 0, "max": 200},
                           "resolutions": [{"id": 0, "label": "2592 × 1944"},
                                           {"id": 1, "label": "1296 × 972 BIN2X2"}],
                           "resolution_id": 0})
        self.window._set_parameters(parameters)
        self.window.auto_exposure.setChecked(True)
        self.assertFalse(self.window.float_controls["exposure"].isEnabled())
        self.window.manual_exposure_button.click()
        self.assertTrue(self.window.float_controls["exposure"].isEnabled())
        self.window.float_controls["exposure"].setValue(12000.)
        self.window.float_controls["contrast"].setValue(110)
        self.window.resolution_combo.setCurrentIndex(1)
        self.window.apply_button.click()
        self.wait_until(lambda: self.fake.applied is not None and not self.window._busy)
        self.assertEqual(self.fake.applied["resolution_id"], 1)
        self.assertEqual(self.fake.applied["contrast"], 110)
        self.assertEqual(self.fake.applied["exposure"], 12000.)
        self.assertFalse(self.fake.applied["auto_exposure"])
        self.assertNotIn(threading.get_ident(), self.fake.thread_ids)

    def test_launcher_autostart_uses_exact_serial_and_runs_on_worker(self):
        import tempfile
        data_home = tempfile.TemporaryDirectory(prefix='camera-autostart-test-')
        self.addCleanup(data_home.cleanup)
        old_data_home = os.environ.get('XDG_DATA_HOME')
        os.environ['XDG_DATA_HOME'] = data_home.name
        self.addCleanup(lambda: os.environ.pop('XDG_DATA_HOME', None) if old_data_home is None
                        else os.environ.__setitem__('XDG_DATA_HOME', old_data_home))
        fake = FakeCamera()
        other = CameraWindow(camera_factory=lambda: fake, device_serial='123', auto_preview=True)
        # A machine-level remembered production profile should not change this
        # test's legacy camera-only autostart scenario.
        other._settings.setValue('production/last_profile', '')
        worker = other.worker
        try:
            other.show()
            self.wait_until(lambda: other._is_live and not other._preview_image.isNull())
            self.assertTrue(fake.is_open)
            self.assertNotIn(threading.get_ident(), fake.thread_ids)
        finally:
            other.close()
            self.wait_until(lambda: not worker.isRunning())

    def test_launcher_wrong_serial_never_opens_another_camera(self):
        fake = FakeCamera()
        other = CameraWindow(camera_factory=lambda: fake, device_serial='missing', auto_preview=True)
        worker = other.worker
        try:
            self.wait_until(lambda: not other._busy)
            self.assertFalse(fake.is_open)
            self.assertEqual(other.device_combo.currentIndex(), -1)
            self.assertIn('not selected', other.status.text())
        finally:
            other.close()
            self.wait_until(lambda: not worker.isRunning())

    def test_main_window_owns_single_camera_window_and_waits_for_camera_on_exit(self):
        root = HoleSelector()
        root.show()
        fake = FakeCamera()
        with patch("pcbvision.camera_window.CameraWindow",
                   side_effect=lambda parent: CameraWindow(parent, camera_factory=lambda: fake)) as factory:
            try:
                root.camera_button.click()
                camera_window = root.camera_window
                self.wait_until(lambda: camera_window.open_button.isEnabled())
                root.camera_button.click()
                self.assertEqual(factory.call_count, 1)
                self.assertIs(root.camera_window, camera_window)
                camera_window.open_button.click()
                self.wait_until(lambda: camera_window.snapshot_button.isEnabled())
                camera_window.close()
                self.wait_until(lambda: root.camera_window is None)
                self.assertTrue(root.isVisible())
                root.camera_button.click()
                self.assertEqual(factory.call_count, 2)
                second_window = root.camera_window
                self.wait_until(lambda: second_window.open_button.isEnabled())
                second_window.open_button.click()
                self.wait_until(lambda: second_window.snapshot_button.isEnabled())
                second_window.live_button.click()
                self.wait_until(lambda: second_window._is_live)
                root.close()
                self.wait_until(lambda: root.camera_window is None and not root.isVisible())
                self.assertFalse(fake.is_open)
                self.assertFalse(fake.is_streaming)
            finally:
                root.close()
                self.wait_until(lambda: root.camera_window is None)

    def test_planar_mapping_window_has_editable_11_by_8_default(self):
        class UnavailableLink:
            def state(self):
                raise RuntimeError('test bridge is intentionally absent')

        from pcbvision.planar_mapping_window import PlanarMappingWindow
        dialog = PlanarMappingWindow(self.window, link=UnavailableLink())
        try:
            self.assertEqual(dialog.board_cols.value(), 11)
            self.assertEqual(dialog.board_rows.value(), 8)
            self.assertAlmostEqual(dialog.square_mm.value(), 1.5)
            self.assertFalse(dialog.capture_xy.isEnabled())
            self.assertFalse(dialog.capture_yaw.isEnabled())
            self.assertFalse(dialog.move_button.isEnabled())
            # A solved mapping and selected target expose the action even when
            # Studio is unavailable; the click handler must reject safely.
            dialog.intrinsics = object()
            dialog.fit = object()
            dialog.target = [320., 240.]
            dialog.refresh_robot_state()
            self.assertTrue(dialog.move_button.isEnabled())
        finally:
            dialog.close()

    def test_planar_preview_draws_red_image_center_marker(self):
        from PySide6.QtGui import QImage
        from pcbvision.planar_mapping_window import FiducialView
        view = FiducialView()
        view.resize(520, 360)
        view.set_frame(np.zeros((80, 100, 3), np.uint8))
        rendered = QImage(view.size(), QImage.Format_RGB32)
        rendered.fill(0)
        view.render(rendered)
        # The image is aspect-fitted inside 8 px margins, so its native pixel
        # center lands a few pixels above/left of the widget center here.
        center = rendered.pixelColor(view.width()//2-3, view.height()//2-3)
        self.assertGreater(center.red(), 200)
        self.assertLess(center.green(), 80)
        self.assertLess(center.blue(), 80)

    def test_unrequested_camera_snapshot_does_not_try_planar_undistortion(self):
        from unittest.mock import patch as mock_patch
        from pcbvision.planar_mapping_window import PlanarMappingWindow

        class UnavailableLink:
            def state(self):
                raise RuntimeError('test bridge is intentionally absent')

        dialog = PlanarMappingWindow(self.window, link=UnavailableLink())
        try:
            self.assertIsNone(dialog.intrinsics)
            with mock_patch('pcbvision.planar_mapping_window.QMessageBox.warning') as warning:
                dialog._snapshot_ready(np.zeros((24, 32, 3), np.uint8))
            warning.assert_not_called()
            self.assertIsNone(dialog.pending_capture_state)
        finally:
            dialog.close()

    def test_planar_calibration_views_can_be_selected_and_deleted(self):
        import tempfile
        from pathlib import Path
        from pcbvision.planar_affine import PlanarSample
        from pcbvision.planar_mapping_window import PlanarMappingWindow

        class UnavailableLink:
            def state(self):
                raise RuntimeError('test bridge is intentionally absent')

        dialog = PlanarMappingWindow(self.window, link=UnavailableLink())
        try:
            with tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                xy_path = root/'xy.png'
                yaw_path = root/'yaw.png'
                other_path = root/'other-xy.png'
                for path in (xy_path, yaw_path, other_path):
                    path.write_bytes(b'test')
                dialog.samples = [
                    PlanarSample(str(xy_path), [10., 20.], [0., 0.], [0., 0., 0.], 10., 0., 'xy'),
                    PlanarSample(str(other_path), [30., 40.], [10., 0.], [0., 0., 0.], 10., 0., 'xy'),
                    PlanarSample(str(yaw_path), [25., 35.], [0., 0.], [0., 0., 20.], 10., 20., 'yaw'),
                ]
                for index, sample in enumerate(dialog.samples, 1):
                    dialog.views.addItem(f'{index} · {sample.capture_kind.upper()}')
                self.assertFalse(dialog.delete.isEnabled())
                dialog.views.setCurrentRow(0)
                self.assertTrue(dialog.delete.isEnabled())
                dialog.delete.click()
                self.assertEqual([sample.capture_kind for sample in dialog.samples], ['xy'])
                self.assertTrue(other_path.exists())
                self.assertFalse(xy_path.exists())
                self.assertFalse(yaw_path.exists())
                self.assertEqual(dialog.views.count(), 1)
                self.assertTrue(dialog.delete.isEnabled())
        finally:
            dialog.close()

    def test_planar_window_can_request_move_to_first_xy_pivot(self):
        from unittest.mock import patch as mock_patch
        from pcbvision.planar_affine import PlanarSample
        from pcbvision.planar_mapping_window import PlanarMappingWindow

        class ReadyLink:
            def __init__(self):
                self.target = None
            def state(self):
                return {'motion_ready': True, 'plane_signature': 'same-plane',
                        'plane_xyz': [30., 30., 10.]}
            def move_to_plane(self, _state, target):
                self.target = target
                return {'accepted': True, 'message': 'queued by FR3 Studio'}

        from PySide6.QtWidgets import QMessageBox
        link = ReadyLink()
        dialog = PlanarMappingWindow(self.window, link=link)
        try:
            dialog.samples = [PlanarSample('', [float(i), float(i)], [5.+i, 8.+i],
                                           [0., 0., 0.], 12., 0., 'xy')
                              for i in range(9)]
            for sample in dialog.samples:
                sample.plane_signature = 'same-plane'
            with mock_patch.object(QMessageBox, 'question', return_value=QMessageBox.Yes):
                dialog.move_to_first_xy()
            self.assertEqual(link.target, [5., 8., 12.])
            self.assertIn('queued by FR3 Studio', dialog.status.text())
        finally:
            dialog.close()


if __name__ == "__main__":
    unittest.main()
