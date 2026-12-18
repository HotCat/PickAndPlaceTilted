"""UI regression checks for offline planar-profile loading."""
import os
from unittest.mock import patch
import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PySide6.QtCore import QObject, Signal
from PySide6.QtWidgets import QApplication, QWidget

from pcbvision.planar_mapping_window import PlanarMappingWindow


class _CameraSignals(QObject):
    snapshot_ready = Signal(object)


class _WorkerSignals(QObject):
    preview_ready = Signal(object)


class _Camera(QWidget):
    camera_name = 'MindVision'
    _opened_device = {'sn': 'camera-123'}
    _native_frame_size = (80, 60)
    _active_resolution_id = 0
    _is_open = True
    class _Check:
        def isChecked(self): return False

    reverse_x = _Check()
    reverse_y = _Check()
    worker = _WorkerSignals()

    def __init__(self):
        super().__init__()
        self._signals = _CameraSignals()
        self.snapshot_ready = self._signals.snapshot_ready


class TestPlanarWindowUi:
    @classmethod
    def setup_class(cls):
        cls.app = QApplication.instance() or QApplication([])

    def test_load_button_does_not_pass_qt_checked_boolean_as_path(self, tmp_path):
        camera = _Camera()

        class MissingRobotLink:
            def state(self):
                raise FileNotFoundError(2, 'No such file or directory',
                                         str(tmp_path/'fr3-studio-link.json'))

        window = PlanarMappingWindow(camera, link=MissingRobotLink())
        try:
            assert 'Saved profiles can still be loaded and fitted offline' in window.state_label.text()
            with patch.object(window, 'load_profile') as load:
                window.load_button.click()
                load.assert_called_once_with()
        finally:
            window.close()
            self.app.processEvents()

    def test_restore_z_submits_a_workpiece_frame_relative_delta(self):
        from types import SimpleNamespace
        class Link:
            def __init__(self):
                self.request = None
            def state(self):
                return dict(motion_ready=True, plane_signature='plane',
                            plane_xyz=[12., 34., -173.09], linear_travel_limit_mm=10.)
            def move_relative(self, state, dx, dy, dz, **kwargs):
                self.request = (dx, dy, dz, kwargs)
                return {'message': 'accepted'}
        link = Link()
        window = PlanarMappingWindow(_Camera(), link=link)
        try:
            window.calibration = SimpleNamespace(calibration_z_mm=-165.50)
            window.samples = [SimpleNamespace(plane_signature='plane', capture_kind='xy')]
            window.move_cap.setValue(10.)
            from PySide6.QtWidgets import QMessageBox
            with patch('pcbvision.planar_mapping_window.QMessageBox.question', return_value=QMessageBox.Yes):
                window.restore_workpiece_z()
            dx, dy, dz, options = link.request
            assert (dx, dy, dz) == (0., 0., pytest.approx(7.59))
            assert options == {'expected_z_mm': -173.09, 'coordinate_frame': 'workpiece'}
        finally:
            window.close(); self.app.processEvents()

    def test_loading_and_saving_select_shared_mapping_without_robot_link(self, tmp_path, monkeypatch):
        from test_shared_calibration import make_calibration
        from pcbvision.shared_calibration import selected_path
        monkeypatch.setenv('XDG_CONFIG_HOME', str(tmp_path/'config'))
        path, data, identity = make_calibration(tmp_path)
        camera = _Camera()
        class MissingLink:
            def state(self): raise FileNotFoundError('Studio is offline')
        window = PlanarMappingWindow(camera, link=MissingLink())
        loaded, saved = [], []
        window.profile_loaded.connect(loaded.append)
        window.profile_saved.connect(saved.append)
        try:
            with patch('pcbvision.planar_mapping_window.QMessageBox.warning') as warning, \
                    patch('pcbvision.planar_mapping_window.QFileDialog.getOpenFileName', return_value=(str(path), '')):
                window.load_button.click()
                assert loaded == [str(path)]
                assert selected_path() == path
                assert window.calibration.calibration_z_mm == 50.
                assert len(window.samples) == 12
                assert not warning.called
                window.save_button.click()
                assert saved == [str(path)]
                assert not warning.called
            window.close()
            # A new editor opens the persisted selection, not a product asset.
            window = PlanarMappingWindow(camera, link=MissingLink(), profile_path=selected_path())
            assert window.fit is not None
            assert window.profile_directory is None
            assert window.calibration.calibration_z_mm == 50.
        finally:
            window.close(); camera.close(); self.app.processEvents()
