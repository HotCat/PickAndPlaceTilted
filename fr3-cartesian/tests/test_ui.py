"""Exercise the real Qt/process boundary without opening any robot connection."""
import os
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import time
import json
from dataclasses import asdict
import numpy as np
import pytest
from PySide6.QtCore import QEvent, QSettings, Qt
from PySide6.QtWidgets import QApplication, QFileDialog, QScrollArea
from PySide6.QtTest import QTest
from fr3_cartesian.app import MainWindow
from fr3_cartesian.geometry import Plane


def wait_until(app, condition, seconds=5):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        app.processEvents()
        if condition():
            return
        QTest.qWait(10)
    # qWait delivers Qt callbacks too. The final wait can complete the request
    # while crossing the deadline in a loaded suite; inspect that result before
    # declaring a timeout (the worker has its own independent bounded timeout).
    if condition():
        return
    details = [dict(messages=w.messages.toPlainText()[-2000:], connected=w.connected,
                    pending=w.client.pending, production_active=w.client.production_active,
                    process_error=w.client.process.errorString() if w.client.process else None)
               for w in app.topLevelWidgets() if isinstance(w, MainWindow) and w.isVisible()]
    raise AssertionError('Timed out waiting for Qt worker result: '+repr(details))


def test_launcher_initial_settings_and_stdout_do_not_connect_robot(tmp_path, capsys):
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'preferences.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, robot_ip='192.168.58.99',
                        sdk_folder=tmp_path/'sdk', backend='simulator',
                        session_path=tmp_path/'session.json', log_stdout=True)
    try:
        assert window.ip.text() == '192.168.58.99'
        assert window.sdk.text() == str(tmp_path/'sdk')
        assert window.mode.currentIndex() == 0
        assert not window.connected and window.client.process is None
        window.log('launcher test message')
        assert 'launcher test message' in capsys.readouterr().out
    finally:
        window.close()
        app.processEvents()


def test_reviewed_camera_permission_preserves_cartesian_arm_on_window_deactivate(tmp_path):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-focus.ini'), QSettings.IniFormat),
                        backend='simulator')
    try:
        # Simulate a manually enabled arm after all readiness checks; the test
        # focuses on focus-loss policy and deliberately avoids robot motion.
        window.arm.blockSignals(True)
        window.arm.setChecked(True)
        window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        window.event(QEvent(QEvent.WindowDeactivate))
        assert window.arm.isChecked()

        window.camera_unfocused_motion.setChecked(False)
        window.event(QEvent(QEvent.WindowDeactivate))
        assert not window.arm.isChecked()
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_camera_bridge_requires_explicit_unfocused_permission(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-link-focus.ini'), QSettings.IniFormat),
                        backend='simulator')
    try:
        from fr3_cartesian.worker import Session
        plane = Plane.teach('camera-test', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 10., 0., 0., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [0., 0., 0.]
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)

        assert window.robot_link_snapshot()['motion_ready'] is False
        window.camera_unfocused_motion.setChecked(True)
        snapshot = window.robot_link_snapshot()
        assert snapshot['motion_ready'] is True
        assert snapshot['camera_focus_authorized'] is True
        # Stopped telemetry does not imply the worker released its command.
        window.client.pending = (27, 'move', time.monotonic())
        snapshot = window.robot_link_snapshot()
        assert snapshot['controller_stopped'] is True
        assert snapshot['capture_ready'] is False
        assert snapshot['capture_blockers'] == ['wait for the current Studio command to finish']
        window.client.pending = None
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_camera_bridge_rechecks_saved_workpiece_z_before_move(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-z.ini'), QSettings.IniFormat), backend='simulator')
    sent = []
    try:
        plane = Plane.teach('camera-z', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 40., 0., 0., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [0., 0., 0.]
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)
        monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
        snapshot = window.robot_link_snapshot()
        request = {'plane_signature': snapshot['plane_signature'], 'dx_mm': 1., 'dy_mm': 0.,
                   'expected_z_mm': 41., 'z_tolerance_mm': .5}
        rejected = Future()
        window.camera_link_move_requested(request, rejected)
        assert rejected.result()['accepted'] is False
        assert 'differs from requested calibration Z' in rejected.result()['error']
        assert sent == []

        request['expected_z_mm'] = 40.
        accepted = Future()
        window.camera_link_move_requested(request, accepted)
        assert accepted.result()['accepted'] is True
        assert len(sent) == 1
    finally:
        window.connected = False
        window.close()
        app.processEvents()


@pytest.mark.parametrize('motion_frame', [0, 1])
@pytest.mark.parametrize('dz', [-4., 4.])
def test_camera_vertical_move_preserves_live_attitude_in_tilted_plane(tmp_path, monkeypatch, motion_frame, dz):
    from concurrent.futures import Future
    from fr3_cartesian.geometry import rpy, rotate_about_axis
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'vertical-attitude.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('tilted', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])
    attitude = rpy(np.asarray(plane.basis))
    xyz = [20., 20., 30.]
    tcp = [*plane.to_base(xyz), *attitude]
    snapshot = dict(motion_ready=True, plane_signature='tilted', plane_xyz=xyz, tcp=tcp, tcp_rpy=list(attitude))
    sent = []
    try:
        window.motion_frame.setCurrentIndex(motion_frame)
        window.base_linear_limit.setValue(5.)
        window.orientation = rotate_about_axis(attitude, np.asarray(plane.basis)[:, 2], .3)
        monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
        monkeypatch.setattr(window, 'current_plane', lambda: plane)
        monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
        response = Future()
        window.camera_link_move_requested(dict(plane_signature='tilted', expected_tcp=tcp,
            dx_mm=0., dy_mm=0., dz_mm=dz, expected_z_mm=30., coordinate_frame='workpiece'), response)
        assert response.result()['accepted']
        args, kwargs = sent[0]
        target = [20., 20., 30.+dz]
        np.testing.assert_allclose(args[0], target if motion_frame == 0 else plane.to_base(target))
        np.testing.assert_allclose(kwargs['orientation'], attitude)
        assert window.camera_motion['kind'] == 'relative_z'
        # Keep existing lock-drift, captured-pose and per-move distance gates.
        for failure in ('lock', 'stale_pose', 'distance'):
            window.orientation = rotate_about_axis(attitude, np.asarray(plane.basis)[:, 2],
                                                   1.1 if failure == 'lock' else .3)
            expected = list(tcp)
            if failure == 'stale_pose': expected[0] += .2
            rejected = Future()
            window.camera_link_move_requested(dict(plane_signature='tilted', expected_tcp=expected,
                dx_mm=0., dy_mm=0., dz_mm=6. if failure == 'distance' else dz,
                expected_z_mm=30., coordinate_frame='workpiece'), rejected)
            assert not rejected.result()['accepted']
        assert len(sent) == 1
    finally:
        window.connected = False; window.close(); app.processEvents()


def test_camera_bridge_accepts_bounded_move_to_first_xy_pose(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-pivot.ini'), QSettings.IniFormat), backend='simulator')
    sent = []
    try:
        plane = Plane.teach('camera-pivot', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 40., 0., 0., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [0., 0., 0.]
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)
        monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
        snapshot = window.robot_link_snapshot()
        future = Future()
        target = [25., 30., 40.]
        window.camera_link_move_requested({'plane_signature': snapshot['plane_signature'],
                                           'target_plane_xyz': target}, future)
        assert future.result()['accepted'] is True
        assert sent == [((target,), {'jog': False})]

        far = Future()
        window.camera_link_move_requested({'plane_signature': snapshot['plane_signature'],
                                           'target_plane_xyz': [150., 20., 40.]}, far)
        assert far.result()['accepted'] is False
        assert '100 mm' in far.result()['error']
        assert len(sent) == 1
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_camera_bridge_queues_profiled_blended_transport_route(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-route.ini'), QSettings.IniFormat), backend='simulator')
    submitted = []
    try:
        plane = Plane.teach('cycle plane', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 40., 180., 0., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [180., 0., 0.]
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)
        monkeypatch.setattr(window.client, 'call', lambda method, args: submitted.append((method, args)) or True)
        snapshot = window.robot_link_snapshot()
        request = {'action': 'blended_route', 'plane_signature': snapshot['plane_signature'],
                   'expected_tcp': snapshot['tcp'], 'poses': [[30., 30., 50., 180., 0., 0.]],
                   'speed': 4., 'blend_radius': 10.}
        future = Future()
        window.camera_link_move_requested(request, future)
        assert future.result()['accepted'] is True
        assert submitted[0][0] == 'move_blended_route'
        assert submitted[0][1]['poses'] == request['poses']
        assert submitted[0][1]['speed'] == 4.
        assert window.camera_motion['kind'] == 'blended_route'

        invalid = Future()
        window.camera_link_move_requested(dict(request, speed=101.), invalid)
        assert invalid.result()['accepted'] is False
        assert len(submitted) == 1
        long_route = dict(request, poses=[[270., 20., 40., 180., 0., 0.],
                                         [520., 20., 40., 180., 0., 0.]])
        for limit in [100., 200., 0., 1001., float('nan')]:
            rejected = Future()
            window.camera_link_move_requested(dict(long_route, segment_limit_mm=limit), rejected)
            assert not rejected.result()['accepted']
        assert len(submitted) == 1
        accepted = Future()
        window.camera_link_move_requested(dict(long_route, segment_limit_mm=300.), accepted)
        assert accepted.result()['accepted']
        assert submitted[-1][1]['segment_limit_mm'] == 300.
    finally:
        window.connected = False
        window.close(); app.processEvents()


def test_camera_bridge_aligns_tcp_orientation_in_place_before_vision_return(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-align.ini'), QSettings.IniFormat), backend='simulator')
    sent = []
    try:
        plane = Plane.teach('cycle plane', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 40., 180., 2., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [180., 2., 0.]
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)
        monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
        snapshot = window.robot_link_snapshot()
        request = {'plane_signature': snapshot['plane_signature'], 'target_plane_xyz': snapshot['plane_xyz'],
                   'target_rpy': [180., 0., 0.], 'orientation_only': True,
                   'expected_tcp': snapshot['tcp']}
        accepted = Future()
        window.camera_link_move_requested(request, accepted)
        assert accepted.result()['accepted'] is True
        assert len(sent) == 1 and sent[0][1]['orientation'] == [180., 0., 0.]
        assert sent[0][1]['reviewed_pose'] is True
        assert window.orientation_alignment_pending
        rejected = Future()
        window.camera_link_move_requested(dict(request, target_plane_xyz=[21., 20., 40.]), rejected)
        assert rejected.result()['accepted'] is False
        assert len(sent) == 1
    finally:
        window.connected = False
        window.close(); app.processEvents()


def test_camera_yaw_move_updates_orientation_lock_for_following_xy_move(tmp_path, monkeypatch):
    """A camera yaw correction must not invalidate the next XY request.

    The camera preview and FR3 Studio communicate asynchronously. Model the
    accepted yaw command, then its measured completion, and finally the next
    camera translation. This catches stale orientation-lock state without
    connecting to or moving a physical robot.
    """
    from concurrent.futures import Future
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'camera-yaw-lock.ini'), QSettings.IniFormat), backend='simulator')
    sent = []
    try:
        plane = Plane.teach('camera-yaw-lock', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
        window.current_plane = lambda: plane
        window.connected = True
        window.client.simulation = False
        window.state = Session().read()
        window.state.update(tcp=[20., 20., 40., 0., 0., 0.], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1)
        window.state_time = time.monotonic()
        window.tool_applied = True
        window.orientation = [0., 0., 0.]
        window.saved_orientation = [0., 0., 0.]
        window.base_rotation_limit.setValue(5.)
        window.axes_verified.setChecked(True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        window.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(window, 'isActiveWindow', lambda: False)
        monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
        snapshot = window.robot_link_snapshot()
        future = Future()
        window.camera_link_move_requested({'plane_signature': snapshot['plane_signature'],
                                           'yaw_delta_deg': 4., 'expected_z_mm': 40.,
                                           'z_tolerance_mm': .5}, future)
        assert future.result()['accepted'] is True
        assert window.rotation_jog_pending is True
        assert window.orientation != [0., 0., 0.]

        # The worker reports its measured final orientation. Completion must
        # commit that reading as the new lock before a subsequent XY command.
        measured = Session().read()
        measured.update(tcp=[20., 20., 40., 0., 0., 4.], safe=True, errors=[0, 0], enabled=True,
                        stopped=True, program_stopped=True, mode=1, user=0, tool=1,
                        tcp_verified=True, tool_offset=[0., 0., 0., 0., 0., 0.])
        window.tool_result = {'tool': [0., 0., 0., 0., 0., 0.]}
        window.source = 'robot'
        window.completed('move', measured)
        assert window.orientation == measured['tcp'][3:]
        assert window.saved_orientation == measured['tcp'][3:]
        assert window.rotation_jog_pending is False
        assert window.arm.isChecked()
        assert window.robot_link_snapshot()['motion_ready'] is True

        # A follow-up camera translation should now pass the same orientation
        # lock checks that a manual +RZ/-RZ teaching step passes.
        next_snapshot = window.robot_link_snapshot()
        follow_up = Future()
        window.camera_link_move_requested({'plane_signature': next_snapshot['plane_signature'],
                                           'dx_mm': 1., 'dy_mm': 0., 'expected_z_mm': 40.,
                                           'z_tolerance_mm': .5}, follow_up)
        assert follow_up.result()['accepted'] is True
        assert len(sent) == 2
        assert window.orientation == measured['tcp'][3:]
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_auto_plane_alignment_sends_in_place_rotation_and_locks_confirmed_orientation(tmp_path, monkeypatch):
    from fr3_cartesian.geometry import rotation, perpendicular_tool_orientation
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'auto-align.ini'), QSettings.IniFormat))
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda method, args: calls.append((method, args)) or True)
    try:
        plane = Plane.teach('tilted', [[300, 0, 200], [400, 20, 200], [280, 100, 210]])
        window.planes = [plane]
        window.sync_planes()
        window.motion_frame.setCurrentIndex(0)
        window.connected = True
        window.tool_applied = True
        window.source = 'simulation'
        window.client.simulation = True
        window.tool_result = {'tool': [0., 0., 0., 0., 0., 0.]}
        window.state = Session().read()
        window.state.update(tcp=[300, 0, 200, 0, 0, 0], safe=True, errors=[0, 0], enabled=True,
                            stopped=True, program_stopped=True, mode=1, user=0, tool=1,
                            tcp_verified=True, tool_offset=[0., 0., 0., 0., 0., 0.])
        window.state_time = time.monotonic()
        window.align_orientation_to_plane()
        assert len(calls) == 1
        method, args = calls[0]
        expected = perpendicular_tool_orientation(plane, [0, 0, 0])
        assert method == 'move'
        assert args['target'] == pytest.approx([0, 0, 0])
        np.testing.assert_allclose(rotation(expected)[:, 2], np.asarray(plane.basis)[:, 2], atol=1e-9)
        assert args['orientation'] == pytest.approx(expected)
        assert args['sequence'] == 'transfer'
        assert window.orientation_alignment_pending

        confirmed = dict(window.state, tcp=[300, 0, 200, *expected])
        window.completed('move', confirmed)
        assert window.orientation == pytest.approx(expected)
        assert window.saved_orientation == pytest.approx(expected)
        assert not window.orientation_alignment_pending
        assert 'perpendicular' in window.messages.toPlainText().splitlines()[-1]
    finally:
        window.connected = False
        window.close()


@pytest.mark.parametrize('step,direction', [(2., 1), (20., 1), (20., -1)])
def test_xyz_rz_jog_rotates_about_selected_frame_z_and_stops_on_release(tmp_path, monkeypatch, step, direction):
    from fr3_cartesian.geometry import rotation, perpendicular_tool_orientation
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'rz-jog.ini'), QSettings.IniFormat))
    calls = []
    monkeypatch.setattr(window.client, 'start_plane_jog', lambda args: calls.append(('jog', args)) or True)
    monkeypatch.setattr(window.client, 'end_plane_jog', lambda: calls.append(('stop', None)))
    try:
        plane = Plane.teach('tilted', [[300, 0, 200], [400, 30, 200], [280, 100, 220]])
        window.planes = [plane]
        window.sync_planes()
        window.motion_frame.setCurrentIndex(0)
        window.connected = True
        window.tool_applied = True
        window.source = 'simulation'
        window.client.simulation = True
        window.tool_result = {'tool': [0., 0., 0., 0., 0., 0.]}
        window.orientation = perpendicular_tool_orientation(plane, [180, 0, 0])
        window.state = Session().read()
        position = plane.to_base([20, 30, 5])
        window.state.update(tcp=[*position, *window.orientation], safe=True, errors=[0, 0],
                            enabled=True, stopped=True, program_stopped=True, mode=1, user=0,
                            tool=1, tcp_verified=True, tool_offset=[0., 0., 0., 0., 0., 0.])
        window.state_time = time.monotonic()
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        window.state['tcp'] = [*position, *window.orientation]
        window.base_rotation_limit.setValue(step)
        initial_orientation = list(window.orientation)
        window.motion_frame.setCurrentIndex(0)
        assert window.motion_frame.currentIndex() == 0

        window.arrow_pressed(3, direction, window.rz_plus_button if direction > 0 else window.rz_minus_button)
        assert calls[-1][0] == 'jog'
        args = calls[-1][1]
        assert args['rotation_step'] == step
        assert args['target'] == pytest.approx([20, 30, 5])
        before = rotation(initial_orientation)
        after = rotation(args['orientation'])
        delta = after @ before.T
        assert np.trace(delta) == pytest.approx(1+2*np.cos(np.radians(step)))
        assert not np.allclose(after, before)
        window.arrow_released()
        assert calls[-1] == ('stop', None)
        measured = dict(window.state, tcp=[*position, 180, 0, 1.9])
        window.completed('move', measured)
        assert window.orientation == pytest.approx(measured['tcp'][3:])
        assert not window.rotation_jog_pending
    finally:
        window.connected = False
        window.close()


def test_xyz_coordinate_frame_toggle_converts_targets_and_keeps_controller_base_frame(tmp_path, monkeypatch):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'coordinate-frame.ini'), QSettings.IniFormat))
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda method, args: calls.append((method, args)) or True)
    try:
        plane = Plane.teach('tilted', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])
        window.planes = [plane]
        window.sync_planes()
        window.connected = True
        window.tool_applied = True
        window.orientation = [180, 0, 0]
        window.state = Session().read()
        window.state.update(tcp=[*plane.to_base([0, 0, 10]), 180, 0, 0], safe=True,
                            errors=[0, 0], enabled=True, stopped=True, program_stopped=True,
                            mode=1, user=0)
        window.state_time = time.monotonic()
        window.axes_verified.setChecked(True)

        # Input starts in workpiece-plane coordinates. Switching to base must
        # convert the edited target but preserve its physical destination.
        workpiece_target = [12, 23, 31]
        for widget, value in zip(window.targets, workpiece_target):
            widget.setValue(value)
        expected_base = plane.to_base(workpiece_target)
        window.motion_frame.setCurrentIndex(1)
        assert [widget.value() for widget in window.targets] == pytest.approx(expected_base)
        assert window.motion_frame.currentText() == 'Robot base'

        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        assert window.arm.isChecked()
        window.send_move(expected_base)
        method, args = calls[-1]
        assert method == 'move'
        assert args['target'] == pytest.approx(workpiece_target)
        assert args['plane']['name'] == plane.name
        assert args.get('user', 0) == 0
        assert window.state['user'] == 0

        # Switching back converts the displayed target to plane millimetres.
        window.motion_frame.setCurrentIndex(0)
        assert [widget.value() for widget in window.targets] == pytest.approx(workpiece_target)
        assert not window.arm.isChecked()
    finally:
        window.connected = False
        window.close()


@pytest.mark.parametrize('connected', [False, True])
def test_failure_sends_stop_only_after_connection_was_established(tmp_path, monkeypatch, connected):
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'failure.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, session_path=tmp_path/'session.json')
    actions = []
    monkeypatch.setattr(window.client, 'shutdown', lambda: actions.append('shutdown'))
    monkeypatch.setattr(window.client, 'stop', lambda: actions.append('stop'))
    try:
        window.connected = connected
        window.failure('Connection refused')
        assert actions == (['shutdown', 'stop'] if connected else ['shutdown'])
        assert not window.connected and not window.tool_applied
        assert not window.arm.isChecked()
    finally:
        window.close()


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_origin_target_explains_outside_start_and_sends_no_command(tmp_path, monkeypatch, language):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'limits.ini'), QSettings.IniFormat), language=language)
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda *args, **kwargs: calls.append((args, kwargs)))
    try:
        window.planes = [Plane.teach('tilted', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])]
        window.sync_planes()
        window.connected = True
        window.tool_applied = True
        window.state = Session().read()
        window.state['tcp'] = [*window.planes[0].to_base([230, 0, 5]), 180, 0, 0]
        window.state_time = time.monotonic()
        window.orientation = [180, 0, 0]
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        window.refresh()
        assert 'X=230.000' in window.position_limit_status.text()
        assert '[-200.000, 200.000]' in window.position_limit_status.text()
        window.move_button.click()  # The default target is the valid plane origin.
        assert not calls
        assert window.connected and window.tool_applied
        assert not window.arm.isChecked()
        assert 'X=230.000' in window.messages.toPlainText().splitlines()[-1]
    finally:
        window.connected = False
        window.close()


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_plane_apply_explains_each_blocker_and_guards_direct_calls(tmp_path, monkeypatch, language):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'upload.ini'), QSettings.IniFormat), language=language)
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda *args, **kwargs: calls.append((args, kwargs)))
    try:
        window.planes = [Plane.teach('pick', [[100, 200, 300], [200, 200, 300], [100, 300, 300]])]
        window.sync_planes()
        for blocker, english, chinese in [
            ('offline', 'Connect to the robot', '先连接机器人'),
            ('busy', 'Wait for the current', '等待当前控制器指令'),
            ('plane', 'Select a saved plane', '选择已保存的平面'),
            ('stale', 'Waiting for fresh', '等待最新'),
            ('fault', 'fault 1/2', '故障 1/2'),
            ('unsafe', 'stop, collision', '停止、碰撞或故障'),
            ('moving', 'Release jogging', '松开点动'),
            ('program', 'Lua program', 'Lua 程序'),
            ('tcp', 'Verify or apply the saved TCP', '验证或应用已保存的 TCP'),
            ('review', 'check the replacement acknowledgment', '勾选此按钮上方的覆盖确认项'),
        ]:
            window.connected = True
            window.state = Session().read()
            window.state_time = time.monotonic()
            window.tool_applied = True
            window.plane_combo.setCurrentIndex(0)
            window.plane_replace_confirm.setChecked(True)
            window.client.pending = None
            if blocker == 'offline': window.connected = False
            elif blocker == 'busy': window.client.pending = (1, 'capture', time.monotonic())
            elif blocker == 'plane': window.plane_combo.setCurrentIndex(-1)
            elif blocker == 'stale': window.state_time -= 2
            elif blocker == 'fault': window.state['errors'] = [1, 2]
            elif blocker == 'unsafe': window.state['safe'] = False
            elif blocker == 'moving': window.state['stopped'] = False
            elif blocker == 'program': window.state['program_stopped'] = False
            elif blocker == 'tcp': window.tool_applied = False
            elif blocker == 'review': window.plane_replace_confirm.setChecked(False)
            window.refresh()
            expected = english if language == 'en' else chinese
            assert not window.apply_plane_button.isEnabled(), blocker
            assert expected in window.plane_apply_guidance.text(), blocker
            assert expected in window.apply_plane_button.toolTip(), blocker
            window.apply_plane()  # Programmatic invocation must obey the same gates.
            assert not calls, blocker
        window.plane_replace_confirm.setChecked(True)
        assert window.apply_plane_button.isEnabled()
        window.workpiece_slot.setValue(2)
        assert not window.plane_replace_confirm.isChecked()
        assert not window.apply_plane_button.isEnabled()
        window.plane_replace_confirm.setChecked(True)
        window.apply_plane_button.click()
        assert calls[0][0] == ('apply_plane', dict(plane=asdict(window.planes[0]), slot=2))
        assert not window.arm.isChecked() and window.orientation is None
    finally:
        window.client.pending = None
        window.connected = False
        window.close()


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_guided_simulator_workflow_and_stop(tmp_path, monkeypatch, language):
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'preferences.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, language=language)
    window.mode.setCurrentIndex(0)
    window.show()
    try:
        window.connect_robot()
        wait_until(app, lambda: window.connected and not window.client.busy)
        window.timer.stop()
        for i in range(4):
            window.demo_tool()
            wait_until(app, lambda: len(window.tool_samples) == i+1 and not window.client.busy)
        window.solve_tool()
        np.testing.assert_allclose(window.tool_result['tool'][:3], [0,0,120], atol=1e-8)
        window.apply_tool()
        wait_until(app, lambda: window.tool_applied and not window.client.busy)
        for i in range(3):
            window.demo_plane()
            wait_until(app, lambda: len(window.plane_points) == i+1 and not window.client.busy)
        window.add_plane()
        assert len(window.planes) == 1
        # A local plane is only uploaded following explicit review of its slot
        # and coordinates. The simulator applies the same reference semantics.
        assert not window.apply_plane_button.isEnabled()
        window.workpiece_slot.setValue(2)
        assert 'Wobj2' in window.plane_upload_preview.text()
        window.plane_replace_confirm.setChecked(True)
        window.apply_plane_button.click()
        wait_until(app, lambda: window.last_plane_application is not None and not window.client.busy)
        assert window.state['user'] == 2 and window.tool_applied
        assert not window.plane_replace_confirm.isChecked()
        assert not window.arm.isChecked() and window.orientation is None
        assert window.last_plane_application['pose'] == pytest.approx(window.planes[0].pose())
        # Explicitly return to base for the app's software-transformed XYZ path.
        window.base_frame_button.click()
        wait_until(app, lambda: window.state['user'] == 0 and not window.client.busy)
        window.tabs.setCurrentIndex(2)
        assert window.current_plane().name == window.planes[0].name
        assert window.lock_button.isEnabled()
        window.lock_button.click()
        wait_until(app, lambda: window.orientation is not None and not window.client.busy)
        window.arm.setChecked(True)
        assert not window.arm.isChecked()
        assert window.orientation is not None
        expected = 'Review the plane directions and travel limits' if language == 'en' else '请检查平面方向与行程限制'
        assert expected in window.messages.toPlainText().splitlines()[-1]
        window.axes_verified.setChecked(True)
        window.state['user'] = 7
        window.arm.setChecked(True)
        assert not window.arm.isChecked()
        assert window.connected and window.tool_applied
        expected = 'Use base workpiece 0' if language == 'en' else '使用基坐标系工件 0'
        assert expected in window.messages.toPlainText().splitlines()[-1]
        assert window.base_frame_button.isEnabled()
        window.base_frame_button.click()
        wait_until(app, lambda: window.state['user'] == 0 and not window.client.busy)
        assert window.connected and window.tool_applied
        assert window.orientation is None and not window.axes_verified.isChecked()
        assert not window.arm.isChecked()
        window.lock_button.click()
        wait_until(app, lambda: window.orientation is not None and not window.client.busy)
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        assert window.arm.isChecked()
        # A worker-side validation refusal must disarm without discarding this
        # calibrated session, and must cancel any pending hold repetition.
        window.client.call('move', dict(plane=asdict(window.current_plane()), target=[999, 0, 0],
                                       orientation=window.orientation, bounds=window.limits(), speed=3))
        window.repeat_direction = (0, 1)
        wait_until(app, lambda: not window.client.busy)
        assert window.connected and window.tool_applied
        assert window.client.process is not None
        assert not window.arm.isChecked() and window.repeat_direction is None
        expected = 'Connection remains open' if language == 'en' else '连接保持打开'
        assert expected in window.messages.toPlainText().splitlines()[-1]
        window.arm.setChecked(True)
        assert window.arm.isChecked()
        before = window.state['tcp'][:3]
        window.send_step(2, 1)
        wait_until(app, lambda: not window.client.busy)
        assert np.linalg.norm(np.array(window.state['tcp'][:3])-before) > .9
        assert window.state['tcp'][3:] == pytest.approx(window.orientation)
        if os.environ.get('FR3_TEST_SCREENSHOT'):
            from pathlib import Path
            screenshot = Path(os.environ['FR3_TEST_SCREENSHOT'])
            window.grab().save(str(screenshot.with_stem(screenshot.stem+'-'+language)))

        # Translation is presentation-only, even with Cartesian controls armed.
        other = 'zh_CN' if language == 'en' else 'en'
        pose_before = list(window.state['tcp'])
        orientation_before = list(window.orientation)
        plane_before = window.current_plane()
        target_before = window.targets[0].value()
        window.plane_name.setText('Station A / 取料工位')
        window.mark_plane_name_edited(window.plane_name.text())
        for code in (other, language):
            with monkeypatch.context() as context:
                def unexpected_command(*args, **kwargs):
                    raise AssertionError('Language switching must never issue robot commands')
                context.setattr(window.client, 'call', unexpected_command)
                window.language_combo.setCurrentIndex(window.language_combo.findData(code))
            assert window.arm.isChecked() and window.tool_applied
            assert window.axes_verified.isChecked()
            assert window.current_plane() is plane_before
            assert window.orientation == orientation_before
            assert window.state['tcp'] == pose_before
            assert window.targets[0].value() == target_before
            assert window.plane_name.text() == 'Station A / 取料工位'
            assert settings.value('ui/language') == code
            assert window.stop_button.text() == ('停止  ·  Esc' if code == 'zh_CN' else 'STOP  ·  Esc')
            assert window.messages.toPlainText().endswith('直线运动已完成' if code == 'zh_CN' else 'Linear move completed')

        # Holding repeats only while the button remains held; release cannot queue another move.
        window.disarm()
        window.hold.setChecked(True)
        window.arm.setChecked(True)
        window.arrow_pressed(2, 1)
        window.arrow_released()
        wait_until(app, lambda: not window.client.busy)
        QTest.qWait(150)
        app.processEvents()
        assert window.repeat_direction is None

        # Save/load recalculates calibration and never restores an armed state.
        window.disarm()
        path = str(tmp_path / 'calibration.json')
        # Studio uses a themed dialog instance, not the native static helpers.
        # Stub the actual factory so this unattended test cannot block in exec().
        from types import SimpleNamespace
        monkeypatch.setattr(window, 'calibration_file_dialog', lambda *a: SimpleNamespace(
            exec=lambda: QFileDialog.Accepted, selectedFiles=lambda: [path]))
        window.save()
        saved = json.loads((tmp_path/'calibration.json').read_text())
        assert 'language' not in saved
        assert saved['source'] == 'simulation' and saved['schema'] == 4
        assert saved['tool']['tool'][2] == pytest.approx(120)
        window.clear_tool_samples()
        window.load()
        assert len(window.planes) == 1
        assert not window.arm.isChecked()
        assert window.current_plane() is window.planes[0]
        # Loading while connected verifies the already-applied TCP by reading it.
        wait_until(app, lambda: not window.client.busy)
        assert window.tool_applied, window.messages.toPlainText()
        window.plane_list.setCurrentRow(0)
        assert window.lock_button.isEnabled()
        window.lock_button.click()
        wait_until(app, lambda: window.orientation is not None and not window.client.busy)
        window.grab().save(str(tmp_path / 'motion-ui.png'))
        window.stop()
        assert not window.connected and window.client.process is None
        restored = MainWindow(settings=settings)
        assert restored.language == language
        assert not restored.arm.isChecked() and not restored.connected
        restored.close()
    finally:
        window.close()
        app.processEvents()


def test_live_poll_keeps_jog_usable_and_backend_can_switch(tmp_path):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'ui.ini'), QSettings.IniFormat))
    try:
        window.mode.setCurrentIndex(0)
        window.connect_robot()
        wait_until(app, lambda: window.connected and window.client.pending is None)
        window.timer.stop()
        assert window.mode.count() == 2
        assert window.tabs.count() == 4 and not hasattr(window, 'pendant')
        window.teach_enabled.setChecked(True)
        window.refresh()
        assert all(button.isEnabled() for button in window.joint_buttons)
        assert window.joint_limit.isEnabled()
        assert window.base_linear_limit.isEnabled()
        assert window.base_rotation_limit.isEnabled()
        status = window.status.text()
        for _ in range(3):
            window.poll()
            assert window.client.reading and not window.client.busy
            assert window.status.text() == status
            assert all(button.isEnabled() for button in window.joint_buttons)
            assert window.mode.isEnabled()
            wait_until(app, lambda: window.client.pending is None)
        window.poll()
        before = window.state['joints'][0]
        steady_status = window.status.text()
        QTest.mousePress(window.joint_buttons[1], Qt.LeftButton)
        QTest.qWait(120)
        assert window.active_jog is not None
        assert window.status.text() == steady_status
        assert not window.joint_limit.isEnabled()
        assert not window.base_linear_limit.isEnabled()
        assert not window.base_rotation_limit.isEnabled()
        QTest.mouseRelease(window.joint_buttons[1], Qt.LeftButton)
        assert window.active_jog is None
        assert not window.joint_buttons[1].isDown()
        wait_until(app, lambda: window.client.pending is None)
        assert before < window.state['joints'][0] < before+.5
        assert window.connected
        base_before = window.state['tcp'][0]
        window.base_jog_speed_slider.setValue(5)
        assert window.base_jog_speed.value()==5 and window.jog_speed.value()==3
        base_x_plus = window.base_jog_buttons[1]
        QTest.mousePress(base_x_plus, Qt.LeftButton)
        assert not window.base_jog_speed.isEnabled() and not window.base_jog_speed_slider.isEnabled()
        QTest.qWait(120)
        # Exercise the application-level fallback when scrolling reroutes release.
        QTest.mouseRelease(window.status, Qt.LeftButton)
        assert window.active_jog is None
        wait_until(app, lambda: window.client.pending is None)
        assert base_before < window.state['tcp'][0] < base_before+5
        assert window.base_jog_speed.isEnabled() and window.base_jog_speed_slider.isEnabled()
        window.jog_speed_slider.setValue(6)
        assert window.jog_speed.value() == 6
        assert window.joint_limit.maximum() == 10
        assert '#101820' in window.findChild(QScrollArea).viewport().styleSheet()
        assert '#101820' in window.findChild(QScrollArea).styleSheet()
        # Selecting Real FR3 leaves simulation and makes the real connection
        # editable; it does not connect or move automatically.
        window.mode.setCurrentIndex(1)
        assert not window.connected
        assert window.client.process is None
        assert window.mode.isEnabled() and window.ip.isEnabled() and window.sdk.isEnabled()
        assert window.client.simulation  # No real connection was opened.
        assert window.demo_tool_button.isHidden()
    finally:
        window.close()
        app.processEvents()


def test_first_launch_selects_real_without_connecting_and_remembers_backend(tmp_path):
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'backend.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings)
    try:
        assert window.mode.currentIndex() == 1
        assert not window.connected and window.client.process is None
        window.mode.setCurrentIndex(0)
        assert settings.value('connection/backend') == 'simulation'
    finally:
        window.close()
    restored = MainWindow(settings=settings)
    try:
        assert restored.mode.currentIndex() == 0
        assert not restored.connected
    finally:
        restored.close()


def test_focus_change_keeps_idle_session_and_stops_held_jog_without_disconnect(tmp_path):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'focus.ini'), QSettings.IniFormat))
    window.mode.setCurrentIndex(0)
    window.connect_robot()
    wait_until(app, lambda: window.connected and window.client.pending is None)
    window.timer.stop()
    window.teach_enabled.setChecked(True)
    try:
        app.sendEvent(window, QEvent(QEvent.WindowDeactivate))
        assert window.connected and window.teach_enabled.isChecked()

        button = window.joint_buttons[1]
        QTest.mousePress(button, Qt.LeftButton)
        QTest.qWait(80)
        assert window.active_jog is not None
        app.sendEvent(window, QEvent(QEvent.WindowDeactivate))
        assert window.active_jog is None
        wait_until(app, lambda: window.client.pending is None)
        assert window.connected and window.state['stopped']
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize('field,value,expected', [
    ('enabled', False, 'Enable the robot'),
    ('mode', 0, 'manual mode'),
    ('stopped', False, 'stationary'),
    ('program_stopped', False, 'Lua program'),
    ('safe', False, 'stop, collision'),
])
def test_jog_explains_controller_blockers(tmp_path, field, value, expected):
    app = QApplication.instance() or QApplication([])
    from fr3_cartesian.worker import Session
    window = MainWindow(settings=QSettings(str(tmp_path/'ui.ini'), QSettings.IniFormat), language='en')
    try:
        window.connected = True
        window.state = Session().read()
        window.state_time = time.monotonic()
        window.teach_enabled.setChecked(True)
        window.state[field] = value
        window.refresh()
        assert expected in window.jog_status.text()
        assert not any(button.isEnabled() for button in window.joint_buttons)
    finally:
        window.connected = False
        window.close()


def test_base_jog_uses_its_own_speed_and_matching_release_stop(tmp_path,monkeypatch):
    from fr3_cartesian.worker import Session
    app=QApplication.instance() or QApplication([])
    window=MainWindow(settings=QSettings(str(tmp_path/'speed.ini'),QSettings.IniFormat))
    window.timer.stop()
    calls=[]
    monkeypatch.setattr(window.client,'call',lambda method,args=None:calls.append((method,args)) or True)
    try:
        window.connected=True
        window.state=Session().read();window.state_time=time.monotonic()
        window.teach_enabled.setChecked(True)
        window.jog_speed.setValue(2);window.base_jog_speed_slider.setValue(7)
        for axis in (1,4):
            window.begin_base_jog(axis,1,window.base_jog_buttons[(axis-1)*2+1])
            assert calls[-1]==('start_jog',dict(ref=2,axis=axis,direction=1,
                distance=5 if axis==1 else 1,speed=7))
            window.end_jog(3)
            assert calls[-1]==('stop_jog',dict(stop_ref=3))
        window.begin_jog(0,1,1,.5,window.joint_buttons[1])
        assert calls[-1]==('start_jog',dict(ref=0,axis=1,direction=1,distance=.5,speed=2))
        window.end_jog(1)
        assert calls[-1]==('stop_jog',dict(stop_ref=1))
    finally:
        window.connected=False;window.close();app.processEvents()


@pytest.mark.parametrize('hold', [False, True])
@pytest.mark.parametrize('release', ['button', 'redirected', 'focus', 'disarm'])
def test_plane_arrow_release_interrupts_current_step_and_keeps_connection(tmp_path, hold, release):
    from fr3_cartesian.geometry import calibrate_pivot
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'plane-release.ini'), QSettings.IniFormat))
    window.mode.setCurrentIndex(0)
    window.show()
    try:
        # Prepare a valid synthetic tilted plane and tool, then exercise actual
        # Qt mouse events, pipe cancellation and the simulator worker process.
        sim = Session()
        window.tool_samples = [sim.demo_pose('pivot', i)['flange'] for i in range(4)]
        window.tool_result = asdict(calibrate_pivot(window.tool_samples))
        window.source = 'simulation'
        window.planes = [Plane.teach('tilted', [[300, 0, 200], [400, 20, 200], [280, 100, 210]])]
        window.sync_planes()
        window.connect_robot()
        wait_until(app, lambda: window.connected and window.client.pending is None)
        window.timer.stop()
        window.apply_tool()
        wait_until(app, lambda: window.tool_applied and window.client.pending is None)
        window.tabs.setCurrentIndex(2)
        window.capture('orientation')
        wait_until(app, lambda: window.orientation is not None and window.client.pending is None)
        window.step.setValue(10)
        window.speed.setValue(3)
        window.hold.setChecked(hold)
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        before = np.array(window.state['tcp'][:3])
        button = window.arrows[2]  # +X of the tilted plane
        QTest.mousePress(button, Qt.LeftButton)
        QTest.qWait(50 if hold else 160)
        assert window.plane_arrow_held and button.isEnabled()
        assert window.client.busy
        if release == 'button':
            QTest.mouseRelease(button, Qt.LeftButton)
        elif release == 'redirected':
            QTest.mouseRelease(window.status, Qt.LeftButton)
        elif release == 'focus':
            app.sendEvent(window, QEvent(QEvent.WindowDeactivate))
        else:
            window.arm.setChecked(False)
        assert not window.plane_arrow_held and not button.isDown()
        assert window.repeat_direction is None and not window.plane_repeat_timer.isActive()
        wait_until(app, lambda: window.client.pending is None)
        stopped = np.array(window.state['tcp'][:3])
        distance = np.linalg.norm(stopped-before)
        if hold:
            # Under event-loop load the 1 mm increment can finish before Qt
            # delivers release. It must never start another increment; the
            # stopped-pose check below verifies that independently of timing.
            assert 0 < distance <= 1. + 1e-8
        else:
            assert 0 < distance < 10.
        assert window.state['stopped'] and window.connected and window.tool_applied
        assert window.state['tcp'][3:] == pytest.approx(window.orientation)
        delta = window.current_plane().from_base(stopped)-np.array(window.current_plane().from_base(before))
        assert delta[0] > 0 and delta[1:] == pytest.approx([0, 0], abs=1e-8)
        QTest.qWait(150)
        app.processEvents()
        assert window.client.pending is None  # No delayed repeat after release.
        np.testing.assert_allclose(window.state['tcp'][:3], stopped)
        # Another stroke needs no reconnect or TCP reapplication.
        window.arm.setChecked(True)
        QTest.mousePress(button, Qt.LeftButton)
        QTest.qWait(100)
        QTest.mouseRelease(button, Qt.LeftButton)
        wait_until(app, lambda: window.client.pending is None)
        assert window.connected and window.tool_applied
        assert np.linalg.norm(np.array(window.state['tcp'][:3])-stopped) > 0
    finally:
        window.close()
        app.processEvents()


def test_static_pick_place_recipe_runs_serially_in_simulator_and_persists(tmp_path):
    from fr3_cartesian.geometry import calibrate_pivot
    from fr3_cartesian.persistence import read_calibration
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    settings = QSettings(str(tmp_path/'static-task.ini'), QSettings.IniFormat)
    session_path = tmp_path/'calibration-session.json'
    window = MainWindow(settings=settings, session_path=session_path)
    window.mode.setCurrentIndex(0)
    window.show()
    try:
        simulator = Session()
        window.tool_samples = [simulator.demo_pose('pivot', i)['flange'] for i in range(4)]
        window.tool_result = asdict(calibrate_pivot(window.tool_samples))
        window.source = 'simulation'
        window.planes = [Plane.teach('my plane', [[300, 0, 200], [400, 20, 200], [280, 100, 210]])]
        window.sync_planes()
        window.connect_robot()
        wait_until(app, lambda: window.connected and not window.client.busy)
        window.timer.stop()
        window.apply_tool()
        wait_until(app, lambda: window.tool_applied and not window.client.busy)
        for index in range(3):
            window.demo_plane()
            wait_until(app, lambda: len(window.plane_points) == index+1 and not window.client.busy)
        window.add_plane()
        # Return to base and create an active tool orientation before arming.
        window.base_frame_button.click()
        wait_until(app, lambda: window.state['user'] == 0 and not window.client.busy)
        window.tabs.setCurrentIndex(2)
        window.lock_button.click()
        wait_until(app, lambda: window.orientation is not None and not window.client.busy)
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        window.tabs.setCurrentIndex(3)
        window.task_rows.setValue(1)
        window.task_columns.setValue(2)
        for row, point in enumerate(([0, 5, 0], [5, 5, 0])):
            for column, value in enumerate(point, start=2):
                window.task_points.item(row, column).setText(str(value))
        # The destination leaves the pickup Z box and uses a taught attitude.
        # The return to Pick 2 must restore the locked source orientation.
        destination = [320, 30, 150, 160, 20, 40]
        for widget, value in zip(window.task_destination, destination):
            widget.setValue(value)
        assert window.task_waypoints.rowCount() == 0
        assert window.task_block_reason() is not None  # Operator review is required.
        window.task_ack.setChecked(True)
        assert window.task_block_reason() is None
        assert window.task_start.isEnabled()
        assert 'Pick 1' in window.task_review.toPlainText()
        assert 'Place 2' in window.task_review.toPlainText()
        window.task_start.click()
        assert window.task_running
        wait_until(app, lambda: not window.task_running and not window.client.busy, seconds=8)
        assert window.connected and window.tool_applied and window.arm.isChecked(), window.messages.toPlainText()
        assert window.state['tcp'] == pytest.approx([window.task_destination[i].value() for i in range(6)], abs=.02)
        assert 'Pick/place sequence completed' in window.messages.toPlainText()
        window.schedule_autosave()
        window.autosave()
        saved = read_calibration(session_path)
        assert saved['task']['rows'] == 1 and saved['task']['columns'] == 2
        assert saved['task']['points'] == [[0, 5, 0], [5, 5, 0]]
        assert saved['task']['destination'] == destination
        assert 'task_ack' not in json.loads(session_path.read_text())  # execution permission is never persisted
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_task_start_explains_geometry_blocker_then_enables_after_route_correction(tmp_path, monkeypatch, language):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'task-preflight.ini'), QSettings.IniFormat),
                        session_path=tmp_path/'session.json', language=language)
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda method, args: calls.append((method, args)) or True)
    try:
        window.timer.stop()
        window.planes = [Plane.teach('pick', [[300, 0, 200], [400, 0, 200], [300, 100, 200]])]
        window.sync_planes()
        window.connected = window.tool_applied = True
        window.state = Session().read()
        window.state['tcp'] = [300, 0, 200, 180, 0, 0]
        window.state_time = time.monotonic()
        window.orientation = [180, 0, 0]
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        window.task_rows.setValue(1)
        window.task_columns.setValue(1)
        for widget, value in zip(window.task_destination, [470.45, 0, 200, 160, 20, 40]):
            widget.setValue(value)
        window.task_ack.setChecked(True)
        window.refresh()
        reason = window.task_guidance.text()
        assert not window.task_start.isEnabled()
        assert '170.4' in reason and '100' in reason
        assert ('Pick 1 → Place 1' if language == 'en' else '取料 1 → 放料 1') in reason
        assert window.task_start.toolTip() == reason
        window.start_task()  # Direct invocation must not bypass preflight.
        assert not calls
        # Shorten the straight segment to satisfy the reviewed 100 mm cap.
        window.task_destination[0].setValue(390)
        window.task_ack.setChecked(True)
        window.state_time = time.monotonic()
        window.refresh()
        assert window.task_block_reason() is None
        assert window.task_start.isEnabled()
        assert ('Ready to start' if language == 'en' else '已就绪') in window.task_guidance.text()
        window.start_task()
        assert calls[0][0] == 'move'
        assert calls[0][1]['sequence'] == 'pick'
        assert not window.task_start.isEnabled()
    finally:
        window.task_running = False
        window.connected = False
        window.close()


def test_task_batches_transit_points_into_blended_moves_ending_at_place(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'blended-batch.ini'), QSettings.IniFormat))
    plane = Plane.teach('pick', [[300, 0, 200], [400, 0, 200], [300, 100, 200]])
    requests = []
    monkeypatch.setattr(window.client, 'call', lambda method, args: requests.append((method, args)) or True)
    try:
        window.timer.stop()
        window.planes = [plane]
        window.sync_planes()
        window.state = {'tcp': [300, 0, 200, 180, 0, 0]}
        window.state_time = time.monotonic()
        window.arm.setChecked(True)
        window.task_running = True
        window.task_path = [
            ('Pick 1', [300, 0, 200, 180, 0, 0]),
            ('Route 1.1', [320, 0, 210, 175, 5, 5]),
            ('Route 1.2', [340, 0, 220, 170, 10, 10]),
            ('Place 1', [360, 0, 200, 180, 0, 0]),
        ]
        window.task_index = 1
        window.send_task_segment()
        assert len(requests) == 1
        method, args = requests[0]
        assert method == 'move_blended_route'
        assert args['poses'] == [pose for _, pose in window.task_path[1:]]
        assert args['poses'][-1] == window.task_path[-1][1]
        assert args['blend_radius'] == 10
        assert window.task_batch_end == 3
    finally:
        window.task_running = False
        window.connected = False
        window.close()


def test_capture_live_tcp_teaches_selected_array_row_in_plane_coordinates(tmp_path):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'capture-task.ini'), QSettings.IniFormat))
    plane = Plane.teach('pick plane', [[100, 200, 300], [200, 200, 300], [100, 300, 310]])
    try:
        window.planes = [plane]
        window.sync_planes()
        window.connected = True
        window.tool_applied = True
        window.state = Session().read()
        window.state.update(tcp=[*plane.to_base([42.5, 27.25, 6.0]), 180, 0, 0], user=0,
                             safe=True, errors=[], stopped=True, program_stopped=True)
        window.state_time = time.monotonic()
        window.task_points.setCurrentCell(2, 2)
        assert window.task_capture_block_reason() is None
        window.refresh()
        assert window.task_capture_button.isEnabled()
        window.capture_task_point()
        captured = [float(window.task_points.item(2, column).text()) for column in (2, 3, 4)]
        assert captured == pytest.approx([42.5, 27.25, 6.0])
        assert 'Captured current TCP into array row 3' in window.messages.toPlainText()
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_capture_live_tcp_teaches_fixed_destination_in_robot_base(tmp_path):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'capture-destination.ini'), QSettings.IniFormat))
    pose = [450.25, -123.5, 678.75, 179.5, -12.25, 88.0]
    try:
        window.connected = True
        window.tool_applied = True
        window.state = Session().read()
        window.state.update(tcp=pose, user=0, safe=True, errors=[], stopped=True, program_stopped=True)
        window.state_time = time.monotonic()
        window.task_points.clearSelection()  # Destination teaching does not depend on an array row.
        assert window.task_capture_block_reason(require_array_row=False, require_calibrated_plane=False) is None
        window.refresh()
        assert window.task_destination_capture.isEnabled()
        window.task_destination_capture.click()
        assert [widget.value() for widget in window.task_destination] == pytest.approx(pose)
        assert 'Captured current TCP as fixed base destination' in window.messages.toPlainText()
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_calibration_file_dialogs_use_dark_theme(tmp_path):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'file-dialog-theme.ini'), QSettings.IniFormat))
    try:
        for mode, initial in ((QFileDialog.AcceptSave, tmp_path/'calibration.json'),
                              (QFileDialog.AcceptOpen, tmp_path)):
            dialog = window.calibration_file_dialog(mode, str(initial))
            assert dialog.testOption(QFileDialog.DontUseNativeDialog)
            assert '#101820' in dialog.styleSheet()
            assert '#182732' in dialog.styleSheet()
            assert dialog.nameFilters() == ['JSON (*.json)']
            dialog.close()
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_capture_independent_transit_routes_switch_resize_and_restore(tmp_path, language):
    from fr3_cartesian.worker import Session
    from fr3_cartesian.persistence import read_calibration
    app = QApplication.instance() or QApplication([])
    path = tmp_path/'route-session.json'
    window = MainWindow(settings=QSettings(str(tmp_path/'route-ui.ini'), QSettings.IniFormat),
                        session_path=path, language=language)
    pose_a = [301.123, 32.456, 220.789, 180, 0, 0]
    pose_b = [350, 40, 230, 180, 0, 0]
    try:
        window.connected = True
        window.tool_applied = True
        window.state = Session().read()
        window.state.update(tcp=pose_a, user=0)
        window.state_time = time.monotonic()
        window.refresh()
        assert window.task_add_waypoint.isEnabled()
        window.task_add_waypoint.click()
        assert window.task_waypoint_values() == [pose_a]
        assert window.task_data()['routes'][0] == [pose_a]
        assert window.task_data()['routes'][1] == []
        window.task_points.setCurrentCell(1, 2)
        assert window.task_waypoints.rowCount() == 0
        window.state['tcp'] = pose_b
        window.task_add_waypoint.click()
        window.task_waypoints.item(0, 0).setText('351.125')
        expected_b = [351.125, *pose_b[1:]]
        window.task_points.setCurrentCell(0, 2)
        assert window.task_waypoint_values() == [pose_a]
        window.task_columns.setValue(3)
        assert window.task_data()['routes'][:3] == [[pose_a], [expected_b], []]
        window.task_points.setCurrentCell(1, 2)
        assert window.task_waypoint_values() == [expected_b]
        # An uncompleted edit is retained across selection, and cannot be saved
        # or executed until it becomes a finite six-axis pose again.
        window.task_waypoints.item(0, 0).setText('-')
        window.task_points.setCurrentCell(0, 2)
        window.task_points.setCurrentCell(1, 2)
        assert window.task_waypoints.item(0, 0).text() == '-'
        window.task_waypoints.item(0, 0).setText(str(expected_b[0]))
        window.schedule_autosave()
        window.autosave()
        saved = read_calibration(path)
        assert saved['task']['routes'][:3] == [[pose_a], [expected_b], []]
        window.restore_calibration(saved)
        window.task_points.setCurrentCell(1, 2)
        assert window.task_waypoint_values() == [expected_b]
        window.task_points.setCurrentCell(0, 2)
        assert window.task_waypoint_values() == [pose_a]
    finally:
        window.connected = False
        window.close()
        app.processEvents()


@pytest.mark.parametrize('state_change', [dict(stopped=False), dict(program_stopped=False),
                                          dict(user=1), dict(safe=False), dict(errors=[1, 2])])
def test_waypoint_capture_rejects_unsafe_or_nonbase_feedback(tmp_path, state_change):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'blocked-route.ini'), QSettings.IniFormat))
    try:
        window.connected = True
        window.tool_applied = True
        window.state = Session().read()
        window.state.update(state_change)
        window.state_time = time.monotonic()
        window.add_task_waypoint()
        assert window.task_waypoints.rowCount() == 0
        assert 'Waypoint capture blocked' in window.messages.toPlainText()
    finally:
        window.connected = False
        window.close()
        app.processEvents()


def test_camera_bridge_uses_tilted_plane_normal_and_rejects_stale_capture(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.geometry import rotation, rpy, rotate_about_axis
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'backtracking.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('tilt', [[0, 0, 0], [100, 0, 0], [0, 80, 60]])
    pose = [*plane.to_base([20., 20., 30.]), *rpy(np.asarray(plane.basis))]
    snapshot = dict(motion_ready=True, plane_signature='tilt', plane_xyz=[20., 20., 30.],
                    tcp=pose, tcp_rpy=pose[3:])
    sent = []
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
    monkeypatch.setattr(window, 'current_plane', lambda: plane)
    monkeypatch.setattr(window, 'send_move', lambda *a, **kw: sent.append((a, kw)) or True)
    window.base_rotation_limit.setValue(10.)
    try:
        request = dict(plane_signature='tilt', expected_tcp=pose,
                       yaw_delta_deg=5., expected_z_mm=30.)
        accepted = Future(); window.camera_link_move_requested(request, accepted)
        assert accepted.result()['accepted']
        expected = rotate_about_axis(pose[3:], np.asarray(plane.basis)[:, 2], 5.)
        np.testing.assert_allclose(rotation(sent[0][1]['orientation']), rotation(expected), atol=1e-9)
        stale = dict(request, expected_tcp=[pose[0]+1., *pose[1:]])
        rejected = Future(); window.camera_link_move_requested(stale, rejected)
        assert not rejected.result()['accepted']
        assert 'moved since camera capture' in rejected.result()['error']
        assert len(sent) == 1
    finally:
        window.connected = False; window.close(); app.processEvents()


def test_camera_stop_works_when_robot_is_not_motion_ready(tmp_path, monkeypatch):
    from concurrent.futures import Future
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'backtracking-stop.ini'), QSettings.IniFormat), backend='simulator')
    stopped = []
    monkeypatch.setattr(window, 'stop', lambda **kwargs: stopped.append(kwargs))
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: {'motion_ready': False})
    try:
        future = Future()
        window.camera_link_move_requested({'action': 'stop'}, future)
        assert future.result()['accepted']
        assert len(stopped) == 1
    finally:
        window.close(); app.processEvents()


@pytest.mark.parametrize('motion_frame', [0, 1])
def test_camera_bridge_coordinates_xy_yaw_in_one_target_and_retains_caps(tmp_path, monkeypatch, motion_frame):
    from concurrent.futures import Future
    from fr3_cartesian.geometry import rotation, rpy, rotate_about_axis
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'combined.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('tilt', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])
    pose = [*plane.to_base([20., 20., 30.]), *rpy(np.asarray(plane.basis))]
    snapshot = dict(motion_ready=True, plane_signature='tilt', plane_xyz=[20., 20., 30.],
                    tcp=pose, tcp_rpy=pose[3:])
    sent = []
    window.motion_frame.setCurrentIndex(motion_frame)
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
    monkeypatch.setattr(window, 'current_plane', lambda: plane)
    monkeypatch.setattr(window, 'send_move', lambda *a, **kw: sent.append((a, kw)) or True)
    window.base_linear_limit.setValue(5.)
    window.base_rotation_limit.setValue(6.)
    try:
        request = dict(plane_signature='tilt', expected_tcp=pose, dx_mm=3., dy_mm=4.,
                       yaw_delta_deg=5., expected_z_mm=30.)
        accepted = Future(); window.camera_link_move_requested(request, accepted)
        assert accepted.result()['accepted']
        assert accepted.result()['target_plane_xyz'] == [23., 24., 30.]
        assert len(sent) == 1 and sent[0][1]['coordinated_planar']
        target = plane.to_base([23., 24., 30.]) if motion_frame else [23., 24., 30.]
        np.testing.assert_allclose(sent[0][0][0], target)
        expected = rotate_about_axis(pose[3:], np.asarray(plane.basis)[:, 2], 5.)
        np.testing.assert_allclose(rotation(sent[0][1]['orientation']), rotation(expected), atol=1e-9)
        for change in (dict(dx_mm=4.), dict(yaw_delta_deg=7.), dict(dz_mm=1.), dict(expected_z_mm=29.)):
            rejected = Future(); window.camera_link_move_requested(dict(request, **change), rejected)
            assert not rejected.result()['accepted']
        assert len(sent) == 1
        # The step widget and the camera bridge both allow the new 30 mm
        # ceiling; the camera's configured shared travel cap still applies.
        assert window.step.maximum() == 30.
        window.base_linear_limit.setValue(30.)
        large = dict(request, dx_mm=18., dy_mm=24.)
        accepted = Future(); window.camera_link_move_requested(large, accepted)
        assert accepted.result()['accepted']
        assert len(sent) == 2
        for cap, dx in ((30., 18.01), (10., 18.)):
            window.base_linear_limit.setValue(cap)
            rejected = Future()
            window.camera_link_move_requested(dict(large, dx_mm=dx), rejected)
            assert not rejected.result()['accepted']
        assert len(sent) == 2
    finally:
        window.connected = False; window.close(); app.processEvents()


def test_explicit_workpiece_frame_camera_move_ignores_manual_base_jog_toggle(tmp_path, monkeypatch):
    from concurrent.futures import Future
    from fr3_cartesian.geometry import Plane, rpy
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'restore-z-frame.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('tilt-z-restore', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])
    current_plane_xyz = [20., 20., -173.09]
    tcp = [*plane.to_base(current_plane_xyz), *rpy(np.asarray(plane.basis))]
    snapshot = dict(motion_ready=True, plane_signature='tilt-z-restore',
                    plane_xyz=current_plane_xyz, tcp=tcp, tcp_rpy=tcp[3:])
    sent = []
    # This reproduces the user's manual Base frame toggle while the restore
    # command must still interpret its delta in the calibrated workpiece frame.
    window.motion_frame.setCurrentIndex(1)
    window.base_linear_limit.setValue(10.)
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
    monkeypatch.setattr(window, 'current_plane', lambda: plane)
    monkeypatch.setattr(window, 'send_move', lambda *args, **kwargs: sent.append((args, kwargs)) or True)
    try:
        request = dict(plane_signature='tilt-z-restore', dx_mm=0., dy_mm=0., dz_mm=7.59,
                       expected_z_mm=-173.09, coordinate_frame='workpiece')
        future = Future(); window.camera_link_move_requested(request, future)
        assert future.result()['accepted']
        expected = plane.to_base([20., 20., -165.50])
        np.testing.assert_allclose(sent[0][0][0], expected)
        assert np.linalg.norm(np.asarray(sent[0][0][0])-np.asarray(tcp[:3])) == pytest.approx(7.59)
    finally:
        window.connected = False; window.close(); app.processEvents()


def test_studio_advertises_coordinated_camera_motion_before_connection(tmp_path):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'capabilities.ini'), QSettings.IniFormat), backend='simulator')
    try:
        snapshot = window.robot_link_snapshot()
        assert {'coordinated_xy_yaw', 'planar_yaw_pivot_return'}.issubset(snapshot['camera_motion_capabilities'])
        assert not snapshot['motion_ready']
    finally:
        window.close(); app.processEvents()


def test_camera_bridge_accepts_reviewed_yaw_pivot_pose_and_updates_orientation_lock(tmp_path, monkeypatch):
    from concurrent.futures import Future
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'pickup-return.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('pickup', [[300, 0, 200], [400, 0, 200], [300, 100, 200]])
    start = [*plane.to_base([5., 5., 30.]), 180., 0., 2.]
    snapshot = dict(motion_ready=True, plane_signature='pickup', plane_xyz=[5., 5., 30.], tcp=start)
    sent = []
    window.motion_frame.setCurrentIndex(0)
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
    monkeypatch.setattr(window, 'current_plane', lambda: plane)
    monkeypatch.setattr(window, 'send_move', lambda *a, **kw: sent.append((a, kw)) or True)
    try:
        request = dict(plane_signature='pickup', expected_tcp=start,
                       target_plane_xyz=[8., 9., 10.], target_rpy=[180., 0., 8.])
        future = Future(); window.camera_link_move_requested(request, future)
        assert future.result()['accepted']
        assert len(sent) == 1 and sent[0][1]['reviewed_pose']
        assert sent[0][0][0] == [8., 9., 10.]
        assert sent[0][1]['orientation'] == [180., 0., 8.]
        assert window.yaw_pivot_return_pending
        reject = Future(); window.camera_link_move_requested(dict(request, target_rpy=[180., 0., 25.]), reject)
        assert not reject.result()['accepted']
        assert len(sent) == 1
        longer = dict(request, target_plane_xyz=[255., 5., 30.], return_travel_limit_mm=300.)
        accepted = Future(); window.camera_link_move_requested(longer, accepted)
        assert accepted.result()['accepted']
        assert sent[-1][1]['return_travel_limit_mm'] == 300.
        denied = Future()
        window.camera_link_move_requested(dict(longer, return_travel_limit_mm=200.), denied)
        assert not denied.result()['accepted']
        assert len(sent) == 2
    finally:
        window.connected = False; window.close(); app.processEvents()


def test_camera_move_outcome_publishes_worker_refusal_with_matching_id(tmp_path):
    from concurrent.futures import Future
    from fr3_cartesian.messages import Message
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'motion-outcome.ini'), QSettings.IniFormat), backend='simulator')
    try:
        response = Future()
        window.accept_camera_motion(response, message='Queued')
        first_id = response.result()['motion_id']
        window.move_rejected(Message('Z changed by {difference} mm', {'difference': .06}))
        outcome = window.robot_link_snapshot()['camera_motion']
        assert outcome == dict(id=first_id, status='rejected', error='Z changed by 0.06 mm')
        next_response = Future()
        window.accept_camera_motion(next_response, message='Queued')
        assert next_response.result()['motion_id'] != first_id
        assert window.robot_link_snapshot()['camera_motion']['status'] == 'pending'
    finally:
        window.close(); app.processEvents()


@pytest.mark.parametrize('kind,typed,keeps_authorization', [
    ('lua_phase', True, True), ('lua_phase', False, False), ('relative_z', True, False),
])
def test_only_typed_idle_lua_plan_refusal_keeps_camera_authorization(
        tmp_path, monkeypatch, kind, typed, keeps_authorization):
    from fr3_cartesian.messages import Message, ProductionPlanStale
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'stale-plan.ini'), QSettings.IniFormat), backend='simulator')
    disarmed = []
    try:
        monkeypatch.setattr(window, 'refresh', lambda: None)
        monkeypatch.setattr(window, 'disarm', lambda: disarmed.append(True))
        window.connected = True
        window.camera_motion = dict(id='phase-42', kind=kind, status='pending')
        text = 'TCP moved since production planning; acquire again'
        message = ProductionPlanStale(text).message if typed else Message(text)
        window.move_rejected(message)
        assert window.connected
        assert bool(disarmed) is (not keeps_authorization)
        assert window.camera_motion['id'] == 'phase-42'
        assert window.camera_motion['status'] == 'rejected'
        assert (window.camera_motion.get('rejection_code') == 'production_plan_stale') is keeps_authorization
    finally:
        window.connected = False
        window.close(); app.processEvents()


def test_send_return_move_forwards_profile_limit_to_worker(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'return-limit.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('return', [[0, 0, 0], [100, 0, 0], [0, 100, 0]])
    sent = []
    try:
        window.motion_frame.setCurrentIndex(0)
        window.state = {'tcp': [0., 0., 20., 180., 0., 0.]}
        window.state_time = time.monotonic()
        monkeypatch.setattr(window, 'current_plane', lambda: plane)
        monkeypatch.setattr(window, 'limits', lambda: [[-1000., 1000.]]*3)
        monkeypatch.setattr(window, 'refresh', lambda: None)
        monkeypatch.setattr(window.client, 'call', lambda method, args: sent.append((method, args)) or True)
        window.arm.blockSignals(True); window.arm.setChecked(True); window.arm.blockSignals(False)
        assert window.send_move([250., 0., 20.], orientation=[180., 0., 0.],
                                reviewed_pose=True, return_travel_limit_mm=300.)
        assert sent[0][0] == 'move'
        assert sent[0][1]['return_travel_limit_mm'] == 300.
        assert not window.send_move([350., 0., 20.], orientation=[180., 0., 0.],
                                    reviewed_pose=True, return_travel_limit_mm=300.)
        assert len(sent) == 1
    finally:
        window.state = None
        window.close(); app.processEvents()


@pytest.mark.parametrize('method,kind', [('move', None), ('move', 'relative_z'),
                                       ('move_blended_route', 'blended_route')])
def test_camera_completion_carries_its_endpoint_feedback_timestamp(tmp_path, method, kind):
    from fr3_cartesian.worker import Session
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'completion-feedback.ini'), QSettings.IniFormat),
                        backend='simulator')
    try:
        window.camera_motion = dict(id=9, status='pending', kind=kind)
        feedback = Session().read()
        window.completed('move_state', feedback)
        assert window.camera_motion['status'] == 'pending'
        assert 'feedback_time' not in window.camera_motion
        window.completed(method, feedback)
        if kind == 'relative_z':
            assert window.orientation == feedback['tcp'][3:]
            assert window.saved_orientation == feedback['tcp'][3:]
        completion = dict(window.camera_motion)
        assert completion == dict(id=9, status='completed', kind=kind, feedback_time=window.state_time)
        snapshot = window.robot_link_snapshot()
        assert snapshot['feedback_time'] == completion['feedback_time']
        # Later idle telemetry must not make an old completion look newer.
        window.completed('read', feedback)
        assert window.camera_motion == completion
        assert window.state_time >= completion['feedback_time']
        # Replaying an old transport packet cannot refresh its receive age.
        old = time.monotonic()-2.
        window.completed('move_state', dict(feedback, feedback_received_at=old))
        assert window.state_time == old
        assert not window.robot_link_snapshot()['fresh']
        assert window.camera_motion == completion
    finally:
        window.close(); app.processEvents()


@pytest.mark.parametrize('motion_frame', [0, 1])
@pytest.mark.parametrize('dx,dy,yaw', [(28., 4., 18.), (0., 0., -18.), (28., 4., 0.)])
def test_taught_nozzle_offset_dispatches_one_reviewed_xy_yaw_target(tmp_path, monkeypatch, motion_frame, dx, dy, yaw):
    from concurrent.futures import Future
    from fr3_cartesian.geometry import rotation, rpy, rotate_about_axis
    app = QApplication.instance() or QApplication([])
    window = MainWindow(settings=QSettings(str(tmp_path/'nozzle.ini'), QSettings.IniFormat), backend='simulator')
    plane = Plane.teach('tilt', [[100, 200, 300], [200, 200, 300], [100, 280, 360]])
    pose = [*plane.to_base([20., 20., 30.]), *rpy(np.asarray(plane.basis))]
    snapshot = dict(motion_ready=True, plane_signature='tilt', plane_xyz=[20., 20., 30.], tcp=pose, tcp_rpy=pose[3:])
    sent = []
    window.motion_frame.setCurrentIndex(motion_frame)
    window.base_linear_limit.setValue(5.); window.base_rotation_limit.setValue(6.)
    monkeypatch.setattr(window, 'robot_link_snapshot', lambda: snapshot)
    monkeypatch.setattr(window, 'current_plane', lambda: plane)
    monkeypatch.setattr(window, 'send_move', lambda *a, **kw: sent.append((a, kw)) or True)
    request = dict(plane_signature='tilt', expected_tcp=pose, dx_mm=dx, dy_mm=dy, yaw_delta_deg=yaw,
                   expected_z_mm=30., coordinate_frame='workpiece', motion_kind='taught_nozzle_offset')
    try:
        result = Future(); window.camera_link_move_requested(request, result)
        assert result.result()['accepted']
        assert len(sent) == 1
        target = [20.+dx, 20.+dy, 30.]
        np.testing.assert_allclose(sent[0][0][0], plane.to_base(target) if motion_frame else target)
        assert sent[0][1]['reviewed_pose'] and sent[0][1]['coordinated_planar']
        expected = rotate_about_axis(pose[3:], np.asarray(plane.basis)[:, 2], yaw)
        np.testing.assert_allclose(rotation(sent[0][1]['orientation']), rotation(expected), atol=1e-9)
        for change in (dict(dx_mm=101.), dict(yaw_delta_deg=21.), dict(dz_mm=.01),
                       dict(expected_z_mm=29.), dict(expected_z_mm=None), dict(expected_tcp=None),
                       dict(expected_tcp=[pose[0]+1., *pose[1:]]), dict(z_tolerance_mm=1.),
                       dict(coordinate_frame='base'), dict(motion_kind=None)):
            rejected = Future(); window.camera_link_move_requested(dict(request, **change), rejected)
            assert not rejected.result()['accepted'], change
        assert len(sent) == 1
    finally:
        window.connected = False; window.close(); app.processEvents()
