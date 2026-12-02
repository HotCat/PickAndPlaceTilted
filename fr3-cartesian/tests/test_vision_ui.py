import json
import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PySide6.QtCore import QSettings
from PySide6.QtWidgets import QApplication

from fr3_cartesian.app import MainWindow
from fr3_cartesian.vision_calibration import VisionPlaneCalibrationDialog


def test_chessboard_wizard_loads_intrinsics_without_connecting_or_moving(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    monkeypatch.setenv('XDG_DATA_HOME', str(tmp_path/'xdg'))
    profile = tmp_path/'xdg/pickplace-workbench/camera-calibration/ge502m/intrinsics.json'
    profile.parent.mkdir(parents=True)
    profile.write_text(json.dumps(dict(
        kind='camera_intrinsics', model='opencv_pinhole_brown5',
        status='fit_complete_requires_independent_validation',
        identity=dict(serial='test-camera', image_size=[640, 480]),
        image_size=[640, 480], board_inner_corners=[11, 8], square_size_mm=3.,
        K=[[500, 0, 320], [0, 500, 240], [0, 0, 1]], D=[0, 0, 0, 0, 0], rms_px=.3)))
    settings = QSettings(str(tmp_path/'studio.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, backend='simulator')
    try:
        window.open_vision_calibration()
        dialog = window.vision_window
        assert isinstance(dialog, VisionPlaneCalibrationDialog)
        assert dialog.intrinsics_path == profile
        assert not window.connected
        assert not dialog.capture_button.isEnabled()
        dialog.close()
    finally:
        window.connected = False
        window.close()
