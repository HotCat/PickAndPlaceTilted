"""Calibration recovery across restarts, without robot communication."""
import copy
import json
import os
import time
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

from dataclasses import asdict
import numpy as np
import pytest
from PySide6.QtCore import QSettings, QSignalBlocker
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication

from fr3_cartesian.app import MainWindow
from fr3_cartesian.geometry import Plane, calibrate_pivot
from fr3_cartesian.persistence import decode_calibration, read_calibration, write_calibration
from fr3_cartesian.worker import Session


@pytest.fixture
def document():
    session = Session()
    contacts = [session.demo_pose('pivot', i)['flange'] for i in range(4)]
    tool = asdict(calibrate_pivot(contacts))
    points = [[300, 0, 200], [400, 0, 200], [300, 100, 200]]
    return dict(schema=3, source='robot', samples=contacts, samples_reference='robot_base', tolerance=.5, tool=tool,
                slot=2, tool_id=1, load=3, workpiece_slot=4,
                planes=[asdict(Plane.teach(name, points)) for name in ('Pick plane', 'Place / 放料')],
                bounds=[[-100, 150], [-50, 100], [-5, 120]], selected_plane='Place / 放料',
                plane_draft=dict(name='Next / 下一个', points=points[:2]),
                xyz=dict(step=2.5, speed=4, hold=True, targets=[10, 20, 30],
                         orientation_reference=[180, 0, 25]), active_tab=2)


def test_legacy_file_recomputes_calibration_and_supplies_xyz_defaults(document):
    document['schema'] = 1
    for key in ('selected_plane', 'plane_draft', 'xyz', 'active_tab'):
        del document[key]
    document['tool']['tool'][2] = 999  # Never trust stored fitted values.
    restored = decode_calibration(document)
    assert restored['tool']['tool'][2] == pytest.approx(120)
    assert restored['selected_plane'] == 'Pick plane'
    assert restored['xyz']['step'] == 1
    assert restored['xyz']['orientation_reference'] is None
    assert restored['xyz']['coordinate_frame'] == 0


def test_xyz_coordinate_frame_setting_is_validated_and_restored(document):
    document['xyz']['coordinate_frame'] = 1
    assert decode_calibration(document)['xyz']['coordinate_frame'] == 1
    document['xyz']['coordinate_frame'] = 2
    with pytest.raises(ValueError, match='Invalid saved calibration setting'):
        decode_calibration(document)


def test_workpiece_thirty_mm_step_round_trips_and_rejects_larger_value(document):
    document['xyz']['step'] = 30.
    assert decode_calibration(document)['xyz']['step'] == 30.
    document['xyz']['step'] = 30.01
    with pytest.raises(ValueError, match='Invalid saved calibration setting'):
        decode_calibration(document)


def test_legacy_workpiece_speed_below_new_minimum_is_migrated_to_three_percent(document):
    document['xyz']['speed'] = .5
    assert decode_calibration(document)['xyz']['speed'] == 3


def test_camera_handeye_calibration_is_validated_and_restored(document):
    sample = dict(tcp_base=[300, 0, 350, 180, 0, 0],
                  board_camera_rvec=[0, 0, 0], board_camera_t=[0, 0, 60],
                  reprojection_rms_px=.3)
    document['schema'] = 4
    document['vision_calibration'] = dict(
        result=dict(tcp_camera=[1, 2, 3, 0, 0, 0], base_board=[10, 20, 30, 0, 0, 0],
                    translation_rms_mm=.2, translation_max_mm=.4,
                    rotation_rms_deg=.1, rotation_max_deg=.2,
                    board_size=[11, 8], square_size_mm=3., observations=8),
        intrinsics_path='/tmp/intrinsics.json', camera_identity=dict(serial='test-camera'),
        samples=[sample.copy() for _ in range(8)])
    decoded = decode_calibration(document)
    assert decoded['vision_calibration']['result']['tcp_camera'] == [1, 2, 3, 0, 0, 0]
    document['vision_calibration']['samples'][0]['tcp_base'] = [float('nan')]*6
    with pytest.raises(ValueError, match='finite'):
        decode_calibration(document)


def test_legacy_robot_calibration_is_preserved_but_never_silently_relabelled_as_base(document):
    document['schema'] = 2
    document.pop('samples_reference')
    for plane in document['planes']:
        plane.pop('reference')
    decoded = decode_calibration(document)
    assert decoded['samples_reference'] == 'legacy_workpiece_unknown'
    assert decoded['plane_draft']['reference'] == 'legacy_workpiece_unknown'
    assert all(p.reference == 'legacy_workpiece_unknown' for p in decoded['planes'])
    assert decoded['planes'][0].points == document['planes'][0]['points']
    np.testing.assert_allclose(decoded['tool']['tool'], document['tool']['tool'], atol=1e-9)


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_legacy_plane_is_blocked_until_reteach_and_frame_provenance_survives_save(tmp_path, monkeypatch, document, language):
    app = QApplication.instance() or QApplication([])
    document['schema'] = 2
    document.pop('samples_reference')
    for plane in document['planes']:
        plane.pop('reference')
    settings = QSettings(str(tmp_path/'legacy.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, language=language)
    calls = []
    monkeypatch.setattr(window.client, 'call', lambda *args, **kwargs: calls.append((args, kwargs)))
    try:
        window.restore_calibration(decode_calibration(document))
        window.connected = True
        window.tool_applied = True
        window.client.simulation = False
        window.state = Session().read()
        window.state_time = time.monotonic()
        window.plane_replace_confirm.setChecked(True)
        window.refresh()
        assert not window.apply_plane_button.isEnabled()
        assert not window.plane_replace_confirm.isEnabled()
        assert window.current_plane().name in window.plane_apply_guidance.text()
        assert ('Reteach' if language == 'en' else '重新示教') in window.apply_plane_button.text()
        assert ('Remove plane' if language == 'en' else '删除平面') in window.plane_apply_guidance.text()
        assert ('Clear points' if language == 'en' else '清空点位') in window.plane_apply_guidance.text()
        assert not window.lock_button.isEnabled()
        window.apply_plane()
        window.capture('tool')
        window.capture('plane1')
        assert not calls
        window.axes_verified.setChecked(True)
        window.orientation = [180, 0, 0]
        window.arm.setChecked(True)
        assert not window.arm.isChecked()
        window.schedule_autosave()
        window.autosave()
        saved = json.loads(window.session_path.read_text())
        assert saved['schema'] == 4
        assert saved['planes'][0]['reference'] == 'legacy_workpiece_unknown'
        assert saved['samples_reference'] == 'legacy_workpiece_unknown'
        assert read_calibration(window.session_path)['planes'][0].reference == 'legacy_workpiece_unknown'
        # Follow the displayed recovery steps without recalibrating the TCP.
        old_tool = copy.deepcopy(window.tool_result)
        old_name = window.current_plane().name
        window.remove_plane()
        window.clear_plane_points()
        state = dict(Session().read(), tool=window.slot.value(), tcp_verified=True,
                     tool_offset=old_tool['tool'])
        for i, point in enumerate([[300, 0, 200], [400, 0, 200], [300, 100, 200]]):
            window.capture(f'plane{i}')
            assert calls[-1][0] == ('capture',)
            window.completed('capture', dict(state, tcp=[*point, 180, 0, 0]))
        window.plane_name.setText(old_name)
        window.add_plane()
        assert window.current_plane().name == old_name
        assert window.current_plane().reference == 'robot_base'
        assert window.tool_applied and window.tool_result == old_tool
        assert window.plane_replace_confirm.isEnabled()
        assert not window.apply_plane_button.isEnabled()  # New points need a new review.
        window.plane_replace_confirm.setChecked(True)
        assert window.apply_plane_button.isEnabled()
        assert window.apply_plane_button.text() == window.tr('Apply plane to controller')
        window.apply_plane_button.click()
        assert [args[0] for args, _ in calls] == ['capture']*3 + ['apply_plane']
        assert calls[-1][0][1]['plane']['reference'] == 'robot_base'
    finally:
        window.connected = False
        window.close()


@pytest.mark.parametrize('key,value', [
    ('bounds', [[-1, 1], [-1, 1], [float('nan'), 10]]),
    ('selected_plane', 'missing'),
    ('slot', 99),
    ('workpiece_slot', 0),
    ('workpiece_slot', 15),
    ('xyz', {'speed':101}),
    ('plane_draft', {'points': [[0, 0, 0]]*4}),
])
def test_invalid_saved_data_is_rejected(document, key, value):
    document[key] = value
    with pytest.raises(ValueError):
        decode_calibration(document)


def test_failed_serialization_preserves_previous_file(tmp_path, document):
    path = tmp_path/'session.json'
    write_calibration(path, document)
    before = path.read_bytes()
    broken = copy.deepcopy(document)
    broken['xyz']['speed'] = float('nan')
    with pytest.raises(ValueError):
        write_calibration(path, broken)
    assert path.read_bytes() == before


def test_static_array_recipe_defaults_migrates_and_roundtrips(document, tmp_path):
    decoded = decode_calibration(document)
    assert decoded['task']['rows'] == 3 and decoded['task']['columns'] == 2
    assert decoded['task']['points'] == [[0, 0, 0], [30, 0, 0], [0, 30, 0],
                                         [30, 30, 0], [0, 60, 0], [30, 60, 0]]
    assert decoded['task']['routes'] == [[] for _ in range(6)]
    document['task'] = dict(rows=2, columns=2,
        points=[[1, 2, 3], [4, 5, 6], [7, 8, 9], [10, 11, 12]],
        destination=[200, 300, 400, 180, 0, 10],
        waypoints=[[150, 250, 350, 180, 0, 0]])
    path = tmp_path/'task-calibration.json'
    write_calibration(path, document)
    restored = read_calibration(path)
    assert restored['task']['routes'] == [document['task']['waypoints'] for _ in range(4)]
    assert restored['task']['routes'][0] is not restored['task']['routes'][1]
    assert restored['task']['routes'][0][0] is not restored['task']['routes'][1][0]
    document['task'].pop('waypoints')
    document['task']['routes'] = restored['task']['routes']
    document['task']['routes'][1].append([180, 270, 390, 180, 0, 10])
    write_calibration(path, document)
    assert read_calibration(path)['task'] == document['task']


@pytest.mark.parametrize('task', [
    dict(rows=0, columns=2, points=[]),
    dict(rows=2, columns=2, points=[[0, 0, 0]]*3),
    dict(rows=1, columns=1, points=[[float('nan'), 0, 0]]),
    dict(rows=1, columns=1, points=[[0, 0, 0]], destination=[3000, 0, 0, 0, 0, 0]),
    dict(rows=1, columns=1, points=[[0, 0, 0]], waypoints=[[0, 0, 0]]*21),
    dict(rows=1, columns=2, points=[[0, 0, 0]]*2, routes=[[]]),
    dict(rows=1, columns=1, points=[[0, 0, 0]], routes=[[[float('nan'), 0, 0, 0, 0, 0]]]),
    dict(rows=1, columns=1, points=[[0, 0, 0]], routes=[[[0, 0, 0, 0, 0, 0]]*21]),
])
def test_invalid_static_array_recipe_is_rejected(document, task):
    document['task'] = task
    with pytest.raises(ValueError):
        decode_calibration(document)


@pytest.mark.parametrize('language', ['en', 'zh_CN'])
def test_autosave_restart_keeps_planes_draft_and_xyz_without_robot_commands(tmp_path, monkeypatch, document, language):
    app = QApplication.instance() or QApplication([])
    def unexpected_command(*args, **kwargs):
        raise AssertionError('Restoring calibration must never send robot commands')
    monkeypatch.setattr('fr3_cartesian.client.RobotClient.call', unexpected_command)
    settings = QSettings(str(tmp_path/'preferences.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, language=language)
    try:
        window.restore_calibration(decode_calibration(document))
        # Real operator edits trigger autosave without an explicit Save or close.
        window.targets[0].setValue(12.34)
        window.plane_name.setText('Draft / 待标定')
        QTest.qWait(450)
        app.processEvents()
        assert window.session_path.exists()
        saved = read_calibration(window.session_path)
        assert saved['xyz']['targets'][0] == 12.34
        assert len(saved['plane_draft']['points']) == 2
        assert saved['plane_draft']['name'] == 'Draft / 待标定'
        # Close immediately after editing: the final edit must also be saved.
        window.speed.setValue(6)
        window.tool_applied = True
        with QSignalBlocker(window.arm):
            window.arm.setChecked(True)
        window.refresh()
        assert window.speed.isEnabled()
        assert not window.step.isEnabled()
        window.speed.setValue(100)
    finally:
        window.close()

    restored = MainWindow(settings=settings, language=language)
    try:
        assert [p.name for p in restored.planes] == ['Pick plane', 'Place / 放料']
        assert restored.speed.minimum()==3 and restored.speed.maximum()==100
        assert restored.speed.value()==100
        assert restored.current_plane().name == 'Place / 放料'
        assert restored.plane_list.currentRow() == 1
        assert restored.plane_points == document['plane_draft']['points']
        assert restored.plane_name.text() == 'Draft / 待标定'
        assert restored.limits() == document['bounds']
        assert restored.workpiece_slot.value() == 4
        assert restored.last_plane_application is None
        assert not restored.plane_replace_confirm.isChecked()
        assert restored.step.value() == 2.5 and restored.speed.value() == 100
        assert restored.hold.isChecked()
        assert [w.value() for w in restored.targets] == [12.34, 20, 30]
        assert restored.tabs.currentIndex() == 2
        assert restored.saved_orientation == [180, 0, 25]
        assert restored.orientation is None
        assert ('Saved orientation' if language == 'en' else '已保存姿态') in restored.orientation_label.text()
        assert restored.slot.value() == 2 and restored.load_number.value() == 3
        assert not restored.tool_applied and not restored.axes_verified.isChecked()
        assert not restored.arm.isChecked() and not restored.teach_enabled.isChecked()
        assert not restored.connected and restored.client.process is None
        # Saving again must retain the reference, without making it a live lock.
        restored.step.setValue(3)
        restored.autosave()
        assert read_calibration(restored.session_path)['xyz']['orientation_reference'] == [180, 0, 25]
    finally:
        restored.close()


def test_corrupt_autosave_is_reported_and_not_overwritten_on_close(tmp_path):
    app = QApplication.instance() or QApplication([])
    path = tmp_path/'calibration-session.json'
    path.write_text('{broken file', encoding='utf-8')
    window = MainWindow(settings=QSettings(str(tmp_path/'preferences.ini'), QSettings.IniFormat), language='en')
    try:
        assert not window.planes and not window.connected
        assert 'Cannot restore saved calibration' in window.messages.toPlainText()
    finally:
        window.close()
    assert path.read_text() == '{broken file'


def test_partial_tcp_contacts_can_be_recovered(tmp_path, document):
    document['samples'] = document['samples'][:2]
    document['tool'] = None
    document['planes'] = []
    document['selected_plane'] = None
    document['plane_draft']['points'] = []
    path = tmp_path/'partial.json'
    write_calibration(path, document)
    recovered = read_calibration(path)
    assert len(recovered['samples']) == 2
    assert recovered['tool'] is None


def test_loaded_tcp_can_be_applied_from_xyz_controls_and_external_change_revokes_it(tmp_path, document):
    app = QApplication.instance() or QApplication([])
    document['source'] = 'simulation'
    path = tmp_path/'calibration-session.json'
    write_calibration(path, document)
    settings = QSettings(str(tmp_path/'preferences.ini'), QSettings.IniFormat)
    window = MainWindow(settings=settings, language='en')
    def wait_for(condition):
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            app.processEvents()
            if condition():
                return
            QTest.qWait(10)
        raise AssertionError('Timed out waiting for SDK worker')
    try:
        window.mode.setCurrentIndex(0)
        window.connect_robot()
        wait_for(lambda: window.connected and window.client.pending is None)
        window.timer.stop()
        assert not window.tool_applied and not window.lock_button.isEnabled()
        assert window.apply_saved_tcp_button.isEnabled()
        assert 'Apply saved TCP' in window.orientation_guidance.text()
        window.apply_saved_tcp_button.click()
        wait_for(lambda: window.tool_applied and window.client.pending is None)
        assert window.lock_button.isEnabled()
        window.lock_button.click()
        wait_for(lambda: window.orientation is not None and window.client.pending is None)
        window.axes_verified.setChecked(True)
        window.arm.setChecked(True)
        assert window.arm.isChecked()
        # Represent a controller tool change independently of the saved settings.
        window.client.call('apply_tool', dict(tool=[0, 0, 80, 0, 0, 0], slot=3, tool_id=1, load=0))
        wait_for(lambda: window.client.pending is None)
        assert not window.tool_applied and not window.arm.isChecked()
        assert window.orientation is None and not window.axes_verified.isChecked()
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize('language',['en','zh_CN'])
def test_jog_speeds_restore_with_legacy_joystick_tab_and_no_input_profile_loading(tmp_path,document,language):
    app=QApplication.instance() or QApplication([])
    settings=QSettings(str(tmp_path/'jogs.ini'),QSettings.IniFormat)
    profile=tmp_path/'joystick-profile.json';profile.write_text('{retired profile: do not parse}')
    document['active_tab']=3
    document['jog']=dict(joint_speed=2,tcp_speed=95,joint_limit=1.5,linear_limit=12,rotation_limit=15)
    document['xyz']['speed']=75
    write_calibration(tmp_path/'calibration-session.json',document)
    window=MainWindow(settings=settings,language=language)
    try:
        assert window.tabs.count()==4 and window.tabs.currentIndex()==2
        assert not hasattr(window,'pendant')
        assert window.base_jog_speed.value()==window.base_jog_speed_slider.value()==95
        assert window.jog_speed.value()==2
        assert window.base_linear_limit.value()==12 and window.base_rotation_limit.value()==15
        assert window.base_rotation_limit.maximum()==20
        assert window.base_jog_speed.maximum()==window.base_jog_speed_slider.maximum()==100
        assert window.speed.maximum()==100 and window.speed.value()==75
        assert window.joint_limit.value()==1.5
        assert window.client.process is None and not window.connected
        assert not window.teach_enabled.isChecked() and not window.arm.isChecked()
        assert 'Cannot restore' not in window.messages.toPlainText()
        window.base_jog_speed_slider.setValue(6)
        window.base_rotation_limit.setValue(20)
    finally:
        window.close();app.processEvents()
    assert profile.read_text()=='{retired profile: do not parse}'
    restored=MainWindow(settings=settings,language=language)
    try:
        assert restored.base_jog_speed.value()==restored.base_jog_speed_slider.value()==6
        assert restored.base_rotation_limit.value()==20
        assert restored.speed.value()==75
        assert restored.jog_speed.value()==2 and restored.tabs.currentIndex()==2
        assert not restored.teach_enabled.isChecked() and restored.client.process is None
        assert len(restored.planes)==2 and restored.tool_result is not None
    finally:
        restored.close();app.processEvents()
