"""Verify that UI cancellation/close cannot orphan the camera workflow thread."""
import os
import time
from unittest.mock import Mock, patch

import pytest

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
from PySide6.QtCore import QObject, Signal
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QWidget, QMessageBox

from pcbvision.backtracking_window import BacktrackingWindow
from test_backtracking import Scene, placement_checkpoint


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


def test_supervised_cycle_settings_and_touch_z_are_saved_in_active_profile():
    from types import SimpleNamespace
    from pcbvision.pick_place_cycle_window import PickPlaceCycleWindow
    app = QApplication.instance() or QApplication([])
    camera = Camera(); camera._active_production_profile = 'test'
    settings = {'pickup_descent_mm': -8., 'speed_percent': 3.,
                'route_poses_base': [[10., 20., 30., 180., 0., 0.]]}
    class Store:
        saved = None
        def pick_place_cycle_settings(self, name):
            assert name == 'test'
            return dict(settings)
        def save_pick_place_cycle_settings(self, name, payload):
            assert name == 'test'
            self.saved = payload
            settings.update(payload)
    store = Store()
    camera._production_store = lambda: store
    template = dict(camera.scene.template, capture_xyz=[0., 0., 50.])
    from test_backtracking import secondary_baseline
    context = dict(camera.scene.context, name='test', template=template,
                   pickup_offset={'test': True},
                   secondary_vision=secondary_baseline(camera.scene))
    dialog = None
    try:
        with patch('pcbvision.pick_place_cycle_window.load_context', return_value=context):
            dialog = PickPlaceCycleWindow(camera)
            assert dialog.descent.value() == -8.
            assert dialog.speed.value() == 3.
            assert dialog.routes.rowCount() == 1
            assert dialog.placement_checkpoint is None
            assert not dialog.start_combined.isEnabled()
            assert 'not taught' in dialog.destination.text()
            dialog.review.setChecked(True)
            assert not dialog.start_pickup.isEnabled()
            checkpoint_state = camera.scene.state()
            checkpoint_state.update(tcp=[12., 23., 55., 0., 0., 17.], plane_xyz=[12., 23., 55.])
            with patch('pcbvision.pick_place_cycle_window.RobotStudioLink') as link:
                link.return_value.state.return_value = checkpoint_state
                dialog.capture_checkpoint.click()
            assert store.saved['placement_checkpoint']['tcp_base'] == checkpoint_state['tcp']
            assert not dialog.review.isChecked()
            assert '12.000, 23.000, 55.000' in dialog.destination.text()
            dialog.review.setChecked(True)
            assert dialog.start_pickup.isEnabled()
            assert dialog.start_combined.isEnabled()
            with patch('pcbvision.pick_place_cycle_window.QMessageBox.question', return_value=QMessageBox.No), \
                    patch.object(dialog, '_start_job') as start:
                dialog.start_combined.click()
                start.assert_not_called()
            with patch('pcbvision.pick_place_cycle_window.QMessageBox.question', return_value=QMessageBox.Yes), \
                    patch.object(dialog, '_get_context', return_value=(context, settings)), \
                    patch.object(dialog, '_start_job') as start:
                dialog.start_combined.click()
                start.assert_called_once_with(context, 'combined', settings)
            dialog.pickup_ready = True
            dialog.refresh_controls()
            assert not dialog.start_combined.isEnabled()
            assert dialog.continue_transport.isEnabled()
            dialog.pickup_ready = False
            dialog.refresh_controls()
            dialog.speed.setValue(5.)
            assert store.saved['speed_percent'] == 5.
            assert dialog.segment_limit.value() == 100.
            dialog.review.setChecked(True)
            dialog.segment_limit.setValue(400.)
            assert store.saved['transport_segment_limit_mm'] == 400.
            assert not dialog.review.isChecked()
            # The touch teach computes a signed delta from saved vision Z and
            # stores only that relative distance, never an absolute target.
            fake_state = dict(motion_ready=True, plane_signature='plane', plane_xyz=[2., 3., 37.])
            with patch('pcbvision.pick_place_cycle_window.RobotStudioLink') as link:
                link.return_value.state.return_value = fake_state
                dialog.record_descent()
            assert dialog.descent.value() == -13.
            assert store.saved['pickup_descent_mm'] == -13.
            assert dialog.start_pickup.isEnabled() is False  # path review is still required
            dialog.close()
            dialog = PickPlaceCycleWindow(camera)
            assert dialog.placement_checkpoint['tcp_base'] == checkpoint_state['tcp']
            assert '12.000, 23.000, 55.000' in dialog.destination.text()
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()


def test_cycle_job_waits_for_pivot_worker_before_capture_and_descent():
    from pcbvision.backtracking import AlignmentRunner
    from pcbvision.pick_place_cycle_window import CycleJob
    from test_backtracking import make_offset
    app = QApplication.instance() or QApplication([])
    scene = Scene()
    scene.context['pickup_offset'] = make_offset(scene)
    scene.tcp[:] = [3., 4., 50.]
    original_state = scene.state
    captures = []

    def state():
        result = original_state()
        if scene.commands and scene.t < 1.5:
            result.update(capture_ready=False, motion_ready=False,
                          camera_motion=dict(id=1, status='pending'))
        return result

    def capture():
        assert scene.state()['motion_ready']  # Never capture during pending return.
        captures.append(scene.t)
        return scene.image()

    scene.state = state
    job = CycleJob(scene.context, 'pickup', -4., [], 3.,
                   placement_checkpoint=placement_checkpoint(scene))
    job.capture = capture
    successes, failures = [], []
    job.succeeded.connect(successes.append)
    job.failed.connect(failures.append)

    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)

    with patch('pcbvision.pick_place_cycle_window.RobotStudioLink', return_value=scene), \
            patch('pcbvision.pick_place_cycle_window.AlignmentRunner', side_effect=runner), \
            patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda frame, *a, **k: frame):
        job.run()
    assert failures == [] and len(successes) == 1
    assert len(captures) == 1 and captures[0] >= 1.5
    assert scene.tcp[2] == 46. and scene.stops == 0
    assert successes[0]['descent']['delta_z_mm'] == -4.


def test_return_travel_limit_control_loads_and_saves_active_profile():
    app = QApplication.instance() or QApplication([])
    camera = Camera()
    profile = {'return_travel_limit_mm': 250.}
    store = Mock()
    store.load.return_value = profile
    def save(name, value):
        assert name == 'test'
        profile['return_travel_limit_mm'] = value
    store.save_return_travel_limit.side_effect = save
    camera._production_store.return_value = store
    dialog = None
    try:
        dialog = BacktrackingWindow(camera)
        assert dialog.return_limit.value() == 250.
        store.save_return_travel_limit.assert_not_called()
        dialog.return_limit.setValue(400.)
        store.save_return_travel_limit.assert_called_once_with('test', 400.)
        dialog.close()
        dialog = BacktrackingWindow(camera)
        assert dialog.return_limit.value() == 400.
    finally:
        if dialog: dialog.close()
        camera.close(); app.processEvents()


def test_transport_job_passes_profile_segment_limit_after_ascent():
    from pcbvision.pick_place_cycle_window import CycleJob
    app = QApplication.instance() or QApplication([])
    scene = Scene()
    baseline = {'baseline': True}
    checkpoint = placement_checkpoint(scene)
    scene.context['secondary_vision'] = baseline
    route = [[300., 0., 50., 180., 0., 0.]]
    job = CycleJob(scene.context, 'transport', -8., route, 4.,
                   transport_segment_limit_mm=400., placement_checkpoint=checkpoint)
    failures = []
    stages = []
    job.failed.connect(failures.append)
    job.stage_changed.connect(stages.append)
    with patch('pcbvision.pick_place_cycle_window.RobotStudioLink'), \
            patch('pcbvision.pick_place_cycle_window.AlignmentRunner') as runner_class:
        runner = runner_class.return_value
        job.run()
        runner.move_relative_z.assert_called_once_with(8.)
        runner.transport_to_fixture.assert_called_once_with(baseline, route, 4., segment_limit_mm=400.,
                                                            placement_checkpoint=checkpoint)
    assert not failures
    assert stages[0] == 'Relative ascent to vision Z: started'
    assert stages[1].startswith('Relative ascent to vision Z: completed in ')


@pytest.mark.parametrize('mode', ['pickup', 'transport', 'combined'])
def test_cycle_without_checkpoint_refuses_before_any_motion(mode):
    from pcbvision.pick_place_cycle_window import CycleJob
    app = QApplication.instance() or QApplication([])
    s = Scene()
    job = CycleJob(s.context, mode, -4., [], 4.)
    failures = []
    job.failed.connect(failures.append)
    with patch('pcbvision.pick_place_cycle_window.RobotStudioLink'), \
            patch('pcbvision.pick_place_cycle_window.AlignmentRunner') as runner:
        job.run()
        runner.assert_not_called()
    assert failures == ['Record a placement checkpoint before starting the cycle']


@pytest.mark.parametrize('accurate_endpoint', [True, False])
def test_transport_cycle_replays_ascent_drift_before_dispatching_route(accurate_endpoint):
    from pcbvision.backtracking import AlignmentRunner
    from pcbvision.pick_place_cycle_window import CycleJob
    from test_backtracking import secondary_baseline
    app = QApplication.instance() or QApplication([])
    scene = Scene()
    scene.context['secondary_vision'] = secondary_baseline(scene)
    checkpoint = placement_checkpoint(scene)
    scene.tcp[2] = 46.
    original_state = scene.state
    moving = [False]
    samples = [0]

    def move(state, dx, dy, dz, **kwargs):
        assert (dx, dy, dz) == (0., 0., 4.)
        scene.commands.append(('ascent', dz))
        moving[0] = True
        return dict(accepted=True, motion_id=1)

    def state():
        pending = False
        if moving[0]:
            samples[0] += 1
            pending = samples[0] < 10
            scene.tcp[2] = min(50., 46.+samples[0]*.4)
            scene.tcp[:2] = (-.0917, .0597) if pending or not accurate_endpoint else (0., 0.)
            moving[0] = pending
        result = original_state()
        if pending:
            result.update(capture_ready=False, motion_ready=False, controller_stopped=False,
                          camera_motion=dict(id=1, status='pending'))
        return result

    scene.state, scene.move_relative = state, move
    job = CycleJob(scene.context, 'transport', -4., [[10., 0., 50., 0., 0., 17.]], 4.,
                   placement_checkpoint=checkpoint)
    job.capture = scene.image
    successes, failures, stages = [], [], []
    job.succeeded.connect(successes.append)
    job.failed.connect(failures.append)
    job.stage_changed.connect(stages.append)

    def runner(*args, **kwargs):
        return AlignmentRunner(*args, **kwargs, clock=scene.clock, pause=scene.sleep)

    with patch('pcbvision.pick_place_cycle_window.RobotStudioLink', return_value=scene), \
            patch('pcbvision.pick_place_cycle_window.AlignmentRunner', side_effect=runner), \
            patch('pcbvision.probe_registration.estimate_probe_pose', side_effect=lambda frame, *a, **k: frame):
        job.run()
    if accurate_endpoint:
        assert not failures and len(successes) == 1
        assert [command[0] for command in scene.commands] == ['ascent', 'route']
        assert stages[1].startswith('Relative ascent to vision Z: completed in ')
        assert stages[-2] == 'Secondary fixture correction: completed'
        assert stages[-1].startswith('Transport and secondary correction: completed in ')
        assert scene.stops == 0
    else:
        assert not successes and 'Relative Z endpoint outside tolerance' in failures[0]
        assert [command[0] for command in scene.commands] == ['ascent']
        assert stages == ['Relative ascent to vision Z: started']
        assert scene.stops == 1


@pytest.mark.parametrize('outcome', ['success', 'descent_failure', 'cancel_after_descent', 'image_failure'])
def test_continuous_cycle_order_timing_and_failure_boundaries(outcome):
    from pcbvision.pick_place_cycle_window import CycleJob
    app = QApplication.instance() or QApplication([])
    scene = Scene()
    scene.context.update(pickup_offset={'offset': True}, secondary_vision={'baseline': True})
    job = CycleJob(scene.context, 'combined', -4., [], 4.,
                   placement_checkpoint=placement_checkpoint(scene))
    stages, successes, failures, calls = [], [], [], []
    job.stage_changed.connect(stages.append)
    job.succeeded.connect(successes.append)
    job.failed.connect(failures.append)
    clock = [100.]

    def operation(name):
        def run(*args, **kwargs):
            calls.append(name)
            clock[0] += 1.
            if name == 'descent' and outcome == 'descent_failure':
                raise ValueError('Endpoint outside tolerance')
            if name == 'descent' and outcome == 'cancel_after_descent':
                job.cancel.set()
            if name == 'transport' and outcome == 'image_failure':
                raise ValueError('Robot moved during camera exposure; discard this frame')
            return {'stage': name}
        return run

    with patch('pcbvision.pick_place_cycle_window.RobotStudioLink'), \
            patch('pcbvision.pick_place_cycle_window.AlignmentRunner') as runner_class, \
            patch('pcbvision.pick_place_cycle_window.time.monotonic', side_effect=lambda: clock[0]):
        runner = runner_class.return_value
        runner.align_and_return_to_vision.side_effect = operation('return')
        runner.align_and_apply_pickup_offset.side_effect = operation('align')
        runner.move_relative_z.side_effect = lambda dz: operation('descent' if dz < 0 else 'ascent')()
        runner.transport_to_fixture.side_effect = operation('transport')
        job.run()
    if outcome in ('descent_failure', 'cancel_after_descent'):
        assert calls == ['return', 'align', 'descent']
    else:
        assert calls == ['return', 'align', 'descent', 'ascent', 'transport']
    if outcome == 'success':
        assert not failures and len(successes) == 1
        assert successes[0]['elapsed_seconds'] == 5.
        assert successes[0]['descent']['stage'] == 'descent'
        assert successes[0]['correction']['stage'] == 'transport'
        assert stages[-1] == 'Combined pickup + transport: completed in 5.00 s total'
    else:
        assert len(failures) == 1 and not successes
        assert stages[-1].startswith('Combined pickup + transport: stopped after ')


def test_auto_fixture_button_keeps_manual_controls_and_saves_pair(monkeypatch):
    from test_fixture_teaching import setup_scene
    from test_backtracking import secondary_baseline
    from pcbvision.fixture_teaching import FixtureTeachingRunner
    from PySide6.QtWidgets import QScrollArea
    app=QApplication.instance() or QApplication([])
    runner,scene,calls,frames=setup_scene(monkeypatch)
    camera=Camera();camera.scene=scene
    context=dict(scene.context,name='test')
    store=camera._production_store.return_value
    store.load.return_value=dict(backtracking=scene.template,pickup_offset=context['pickup_offset'],
                                 fixture_auto_calibration=context['fixture_auto_calibration'])
    dialog=None
    def factory(*a,**kw):
        value=FixtureTeachingRunner(*a,**kw,clock=scene.clock,pause=scene.sleep)
        value.dispatch=runner.dispatch
        return value
    try:
        with patch('pcbvision.backtracking_window.load_context',return_value=context), \
             patch('pcbvision.backtracking_window.RobotStudioLink',return_value=scene), \
             patch('pcbvision.fixture_teaching.FixtureTeachingRunner',side_effect=factory), \
             patch('pcbvision.backtracking_window.QMessageBox.question',return_value=QMessageBox.Yes):
            dialog=BacktrackingWindow(camera)
            assert dialog.findChild(QScrollArea) is not None
            assert dialog.secondary_teach.isEnabled() and dialog.fixture_auto.isEnabled()
            dialog.fixture_auto.click()
            wait_for(app,lambda:dialog.job is None)
            assert 'saved together' in dialog.status.text()
            saved=store.save_secondary_vision.call_args
            assert saved.args[0]=='test'
            assert saved.kwargs['checkpoint']['tcp_base']==saved.args[1]['capture_tcp_base']
            assert camera.frames==2
            assert dialog.secondary_teach.isEnabled() and dialog.fixture_auto.isEnabled()
            store.save_backtracking.assert_not_called()
            store.save_pickup_offset.assert_not_called()
    finally:
        if dialog:dialog.close()
        camera.close();app.processEvents()


def test_full_cycle_button_is_separate_and_requires_lua_release_support():
    from pcbvision.pick_place_cycle_window import PickPlaceCycleWindow
    from pcbvision.production_profiles import ProductionProfileStore
    from test_backtracking import secondary_baseline,make_offset
    from test_controller_cycle import taught_placement
    from PySide6.QtCore import QSignalBlocker
    app=QApplication.instance() or QApplication([])
    camera=Camera();s=camera.scene
    checkpoint=placement_checkpoint(s);taught_placement(s,checkpoint)
    context=dict(s.context,name='test',pickup_offset=make_offset(s),secondary_vision=secondary_baseline(s))
    settings=ProductionProfileStore._validate_pick_place_cycle(dict(
        execution_mode='lua',lua={'vacuum':{'enabled':True,'ignore_confirmation':True}},
        pickup_descent_mm=-12,placement_checkpoint=checkpoint))
    store=camera._production_store.return_value
    store.pick_place_cycle_settings.return_value=settings
    dialog=None
    try:
        with patch('pcbvision.pick_place_cycle_window.load_context',return_value=context):
            dialog=PickPlaceCycleWindow(camera)
        dialog.lua_status_timer.stop()
        dialog._lua_status=dict(lua_runtime={'vacuum_release':True})
        with patch.object(dialog,'lua_block_reason',return_value=None):
            dialog.review.setChecked(True);dialog.refresh_controls()
            assert dialog.start_full.isEnabled() and dialog.start_combined.isEnabled()
            with patch.object(dialog,'_get_context',return_value=(context,settings)), \
                 patch.object(dialog,'_start_job') as start, \
                 patch('pcbvision.pick_place_cycle_window.QMessageBox.question',return_value=QMessageBox.Yes):
                dialog.start_full.click()
                start.assert_called_once_with(context,'full',settings)
                start.reset_mock()
                dialog.start_combined.click()
                start.assert_called_once_with(context,'combined',settings)
            dialog._lua_status={'lua_runtime':{}}
            dialog.refresh_controls()
            assert not dialog.start_full.isEnabled() and dialog.start_combined.isEnabled()
            with QSignalBlocker(dialog.controller.mode):dialog.controller.mode.setCurrentIndex(0)
            dialog.refresh_controls()
            assert not dialog.start_full.isEnabled() and 'Lua' in dialog.start_full.toolTip()
    finally:
        if dialog:dialog.close()
        camera.close();app.processEvents()
