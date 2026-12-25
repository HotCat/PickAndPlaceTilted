"""Dedicated integrated stress-test entry point (launch authorizes startup motion)."""
import argparse
import json
import os
from pathlib import Path
import sys


def robot_options():
    """Read existing launcher overrides; never fork calibration or write defaults."""
    from launcher.config import config_path, default_config, parameter_value, validate_config
    data = json.loads(config_path().read_text()) if config_path().exists() else default_config()
    validate_config(data)
    tool = next(t for t in data['tools'] if t['id'] == 'fr3-studio')
    values = {p['key']: parameter_value(tool, p) for p in tool['parameters']}
    camera = next(t for t in data['tools'] if t['id'] == 'camera-preview')
    for parameter in camera['parameters']:
        if parameter.get('env') in ('MINDVISION_SDK_LIBRARY', 'HIKVISION_MVS_ROOT'):
            value = parameter_value(camera, parameter)
            if value:
                os.environ.setdefault(parameter['env'], str(value))
    return dict(robot_ip=values['robot_ip'], sdk_folder=values['sdk_folder'],
                session_path=values['session_path'], backend='robot', language=values.get('language', 'en'),
                log_stdout=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description='Supervised PCB production stress test; automatically connects and moves to home')
    parser.add_argument('--profile', default='H89A')
    parser.add_argument('--smoke-test', action='store_true', help='UI only: no camera, robot, or I/O access')
    parser.add_argument('--screenshot', type=Path)
    args = parser.parse_args(argv)
    # Both source trees use the same camera Python environment in this process
    # and in its isolated Studio worker. No second robot interpreter is launched.
    repository = Path(__file__).resolve().parents[1]
    studio = str(repository/'fr3-cartesian')
    sys.path.insert(0, studio)
    os.environ['PYTHONPATH'] = os.pathsep.join([studio, str(repository), os.environ.get('PYTHONPATH', '')])
    import cv2
    for key in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR'):
        if 'cv2' in os.environ.get(key, ''):
            os.environ.pop(key, None)
    from PySide6.QtCore import Qt, QTimer
    from PySide6.QtGui import QColor, QPalette
    from PySide6.QtWidgets import QApplication, QMessageBox
    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setStyle('Fusion')
    palette = QPalette()
    for role, color in ((QPalette.Window, '#222b35'), (QPalette.WindowText, '#edf2f8'),
                        (QPalette.Base, '#121b25'), (QPalette.Text, '#edf2f8'),
                        (QPalette.Button, '#334455'), (QPalette.ButtonText, '#edf2f8'),
                        (QPalette.Highlight, '#197c9b'), (QPalette.HighlightedText, '#ffffff')):
        palette.setColor(role, QColor(color))
    for role in (QPalette.Text, QPalette.WindowText, QPalette.ButtonText):
        palette.setColor(QPalette.Disabled, role, QColor('#8c95a3'))
    app.setPalette(palette)
    reservation = None
    try:
        if not args.smoke_test:
            from .production_guard import ProductionReservation
            reservation = ProductionReservation()
        from .production_window import ProductionWindow
        window = ProductionWindow(robot_options(), profile=args.profile, smoke=args.smoke_test)
        window.setAttribute(Qt.WA_DeleteOnClose)
        window.show()
        # Close only the visible owner, not its hidden Studio service separately.
        import signal
        closing = []
        for signum in (signal.SIGTERM, signal.SIGINT):
            signal.signal(signum, lambda *_: closing.append(True))
        shutdown_timer = QTimer(app)
        def requested_close():
            if closing:
                closing.clear()
                window.close()
        shutdown_timer.timeout.connect(requested_close)
        shutdown_timer.start(100)
        if args.smoke_test:
            def smoke_done():
                if args.screenshot:
                    window.grab().save(str(args.screenshot))
                window.close()
            QTimer.singleShot(350, smoke_done)
        return app.exec()
    except Exception as exc:
        print(f'Production stress test not started: {exc}', file=sys.stderr, flush=True)
        if not args.smoke_test:
            QMessageBox.warning(None, 'Production stress test not started', str(exc))
        return 1
    finally:
        if reservation:
            reservation.close()


if __name__ == '__main__':
    raise SystemExit(main())
