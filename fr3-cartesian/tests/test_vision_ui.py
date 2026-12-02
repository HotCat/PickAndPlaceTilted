import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from PySide6.QtCore import QSettings
from PySide6.QtWidgets import QApplication

from fr3_cartesian.app import MainWindow
def test_chessboard_experiment_is_not_exposed_as_plane_calibration_ui(tmp_path):
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'studio.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, backend='simulator')
    try:
        assert not hasattr(window, 'vision_plane_button')
        assert not window.connected
    finally:
        window.connected = False
        window.close()
