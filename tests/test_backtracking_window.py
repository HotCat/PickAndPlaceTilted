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
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: scene.image()):
            dialog.record.click()
            wait_for(app, lambda: dialog.job is None)
            assert dialog.vision_reference['xyz'][2] == 50.
            assert len(dialog.vision_reference['tcp_base']) == 6
            assert dialog.return_yaw_pivot.isEnabled()
            assert dialog.teach.isEnabled()
            scene.tcp[2] = 50.
            dialog.teach.click()
            wait_for(app, lambda: dialog.job is None)
            assert camera.frames == 1
            name, template = camera._production_store().save_backtracking.call_args.args
            assert name == 'test' and template['capture_z_mm'] == 50.
            assert template['workflow'] == 'vision-first'
            assert template['capture_xyz'] == [0., 0., 50.]
            assert dialog.target_record.isEnabled()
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
    publish_progress = dialog.progress
    def progress(payload):
        assert display.result is None
        measured_results.append(payload['result'])
        publish_progress(payload)
    dialog.progress = progress
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value={**scene.context, 'name': 'test'}), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch.object(dialog, 'configure_preview', side_effect=configure), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: scene.image()), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog.align.click()
            wait_for(app, lambda: dialog.job is None)
            assert dialog.status.text().startswith('Aligned:')
            assert camera.frames == len(scene.commands)+1
            assert len(scene.commands) > 1
            assert scene.tcp[2] == 50.
            assert len(measured_results) > 1
            assert display.result is measured_results[-1]
            alignment_logs = [call.args[0] for call in camera._message.call_args_list
                              if call.args and call.args[0].startswith('Alignment measurement ')]
            assert len(alignment_logs) == len(measured_results)
            assert alignment_logs[0].startswith('Alignment measurement 1: measured center error ')
            assert 'measured yaw error ' in alignment_logs[0]
            assert 'observed center=' in alignment_logs[0] and 'template yaw=' in alignment_logs[0]
            camera._pcb_pose_succeeded.assert_not_called()
    finally:
        dialog.close(); camera.close(); app.processEvents()


def test_vision_first_workflow_persists_target_then_runs_after_reopen(tmp_path):
    import numpy as np
    from PySide6.QtWidgets import QMessageBox
    from pcbvision.backtracking import AlignmentRunner, rotation
    from pcbvision.production_profiles import ProductionProfileStore
    from test_production_profiles import camera_parameters, anchor_recipe
    app = QApplication.instance() or QApplication([])
    camera = Camera()
    scene = camera.scene
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'; path.write_bytes(b'fixture'); sources[key] = path
    store.save('test', {'backend': 'mindvision', 'serial': 'SN'}, camera_parameters(),
               (1600, 1200), 'BOARD', sources, anchor_recipe())
    camera._production_store = lambda: store
    def context(*args):
        profile = store.load('test')
        return dict(scene.context, name='test', template=profile.get('backtracking'),
                    pickup_offset=profile.get('pickup_offset'))
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    dialog = None
    try:
        with patch('pcbvision.backtracking_window.load_context', side_effect=context), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: scene.image()), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog = BacktrackingWindow(camera)
            def click(button):
                button.click()
                wait_for(app, lambda: dialog.job is None)
                assert not dialog.status.text().startswith('Backtracking stopped'), dialog.status.text()
            assert not hasattr(dialog, 'offset_record') and not hasattr(dialog, 'offset_save')
            assert not dialog.target_record.isEnabled() and not dialog.apply_offset.isEnabled()
            scene.tcp[:] = [3., 1., 45.]
            click(dialog.return_yaw_pivot)
            click(dialog.record)
            click(dialog.teach)
            assert dialog.target_record.isEnabled()
            # Move the nozzle to the PCB surface only after saving the image.
            scene.tcp[:] = [-28., 4., 12.]; scene.yaw = 22.
            before = len(scene.commands)
            click(dialog.target_record)
            offset = store.load('test')['pickup_offset']
            assert offset['from_xyz'] == [0., 0., 50.]
            assert offset['target_xyz'] == [-28., 4., 12.]
            assert offset['dz_mm'] == -38.
            assert offset['dx_mm'] == -28. and offset['dy_mm'] == 4.
            assert dialog.apply_offset.isEnabled()
            click(dialog.target_record)  # repeated capture retains the origin
            assert store.load('test')['pickup_offset'] == offset
            assert len(scene.commands) == before
            assert 'Target − reference' in dialog.offset_summary.text()
            dialog.close(); app.processEvents()
            dialog = BacktrackingWindow(camera)
            assert dialog.apply_offset.isEnabled()
            assert '12.000' in dialog.offset_summary.text()
            # A new part is displaced and rotated in workpiece coordinates.
            shift, angle = np.array([6., -3.]), 12.
            scene.point = rotation(angle) @ scene.point + shift
            scene.board_angle += angle
            click(dialog.return_yaw_pivot)
            assert dialog.apply_offset.isEnabled()
            click(dialog.align)
            assert dialog.apply_offset.isEnabled()
            np.testing.assert_allclose(scene.tcp, [6., -3., 50.], atol=1e-8)
            click(dialog.apply_offset)
            np.testing.assert_allclose(scene.tcp[:2], rotation(angle) @ [-28., 4.] + shift, atol=1e-8)
            assert scene.tcp[2] == 50.  # never command the recorded 12 mm surface
            assert scene.yaw == 34.
            # Re-teaching the image invalidates the prior target in UI and disk.
            click(dialog.return_yaw_pivot); click(dialog.record); click(dialog.teach)
            assert not dialog.apply_offset.isEnabled()
            assert 'pickup_offset' not in store.load('test')
            assert scene.stops == 0
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()


def test_failed_target_recording_reason_survives_return_and_alignment():
    from PySide6.QtWidgets import QMessageBox
    from pcbvision.backtracking import AlignmentRunner
    app = QApplication.instance() or QApplication([])
    camera = Camera(); scene = camera.scene
    camera._production_store.return_value.load.return_value = {'backtracking': scene.template}
    context = dict(scene.context, name='test', pickup_offset=None)
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    dialog = None
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value=context), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: scene.image()), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog = BacktrackingWindow(camera)
            scene.tcp[0] = 101.
            dialog.target_record.click()
            wait_for(app, lambda: dialog.job is None)
            assert '101.000 mm' in dialog.offset_summary.text()
            assert not dialog.apply_offset.isEnabled()
            camera._production_store.return_value.save_pickup_offset.assert_not_called()
            scene.tcp[0] = 0.
            for button in (dialog.return_yaw_pivot, dialog.align):
                button.click()
                wait_for(app, lambda: dialog.job is None)
                assert not dialog.apply_offset.isEnabled()
                assert '101.000 mm' in dialog.offset_summary.text()
                assert '100 mm total XY' in dialog.apply_offset.toolTip()
            assert not scene.commands and scene.stops == 0
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()


def test_close_cancels_while_waiting_for_camera_without_orphaning_thread():
    app = QApplication.instance() or QApplication([])
    camera = Camera(); dialog = BacktrackingWindow(camera); dialog.show()
    scene = camera.scene
    dialog.vision_reference = dict(xyz=[0., 0., 50.], yaw_deg=17., token='session',
                         tcp_base=[0.,0.,50.,0.,0.,17.], tool_signature='tool', fingerprint='geometry')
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


def test_combined_button_captures_once_keeps_live_overlay_and_original_actions():
    import numpy as np
    from types import SimpleNamespace
    from PySide6.QtWidgets import QMessageBox
    from pcbvision.backtracking import AlignmentRunner, rotation
    from test_backtracking import make_offset
    app = QApplication.instance() or QApplication([])
    camera = Camera(); scene = camera.scene
    offset = make_offset(scene, [-28., 4., 12.], 22.)
    context = dict(scene.context, name='test', pickup_offset=offset)
    camera._production_store.return_value.load.return_value = dict(backtracking=scene.template, pickup_offset=offset)
    angle, shift = 12., np.array([6., -3.])
    scene.point = rotation(angle) @ scene.point + shift; scene.board_angle += angle
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    dialog = None
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value=context), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: scene.image()), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog = BacktrackingWindow(camera)
            dialog.preview = SimpleNamespace(result='old measurement')
            assert dialog.combined.isEnabled() and dialog.align.isEnabled() and dialog.apply_offset.isEnabled()
            dialog.combined.click()
            assert not dialog.combined.isEnabled() and not dialog.align.isEnabled()
            wait_for(app, lambda: dialog.job is None)
            assert camera.frames == 1 and len(scene.commands) == 1
            np.testing.assert_allclose(scene.tcp, [*(rotation(angle) @ [-28., 4.] + shift), 50.], atol=1e-8)
            assert dialog.preview.result is None
            assert 'No post-move image check' in dialog.status.text()
            assert dialog.combined.isEnabled() and dialog.align.isEnabled() and dialog.apply_offset.isEnabled()
            assert any('Combined move initial measurement' in call.args[0] for call in camera._message.call_args_list)
            camera._production_store.return_value.save_backtracking.assert_not_called()
            camera._production_store.return_value.save_pickup_offset.assert_not_called()
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()


def test_secondary_fixture_workflow_teaches_profile_and_runs_without_unrelated_actions():
    from PySide6.QtWidgets import QMessageBox
    from pcbvision.backtracking import AlignmentRunner
    from test_backtracking import secondary_baseline
    app = QApplication.instance() or QApplication([])
    camera = Camera(); scene = camera.scene
    baseline = secondary_baseline(scene)
    context = dict(scene.context, name='test', secondary_vision=baseline)
    camera._production_store.return_value.load.return_value = {
        'backtracking': scene.template, 'secondary_vision': baseline}
    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)
    dialog = None
    try:
        with patch('pcbvision.backtracking_window.load_context', return_value=context), \
                patch('pcbvision.backtracking_window.RobotStudioLink', return_value=scene), \
                patch('pcbvision.backtracking_window.AlignmentRunner', side_effect=runner), \
                patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda *a, **kw: baseline), \
                patch('pcbvision.backtracking_window.QMessageBox.question', return_value=QMessageBox.Yes):
            dialog = BacktrackingWindow(camera)
            assert dialog.secondary_teach.isEnabled() and dialog.secondary_correct.isEnabled()
            dialog.secondary_teach.click()
            wait_for(app, lambda: dialog.job is None)
            assert 'baseline saved' in dialog.status.text()
            saved_name, saved_baseline = camera._production_store.return_value.save_secondary_vision.call_args.args
            assert saved_name == 'test'
            assert saved_baseline['workflow'] == 'fixture-relative-to-tcp'
            assert saved_baseline['baseline_id'] != baseline['baseline_id']
            assert saved_baseline['capture_xyz'] == [0., 0., 50.]
            assert not scene.commands
            dialog.secondary_correct.click()
            wait_for(app, lambda: dialog.job is None)
            assert 'below the motion threshold' in dialog.status.text()
            assert camera.frames == 2
            assert not scene.commands and scene.stops == 0
            assert dialog.secondary_teach.isEnabled() and dialog.secondary_correct.isEnabled()
            assert dialog.align.isEnabled() and dialog.apply_offset.isEnabled() is False
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()
