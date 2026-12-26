"""Headless UI tests with real Qt workers and fake hardware boundaries."""
import copy
import hashlib
import json
import time
from dataclasses import asdict
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from PySide6.QtCore import QSettings, QTimer
from PySide6.QtWidgets import QApplication

from pcbvision.production_window import ProductionWindow, StressJob
from pcbvision.production_profiles import ProductionProfileStore
from pcbvision.camera_profiles import ProfileStore
from test_backtracking_window import wait_for
from test_camera_window import FakeCamera


def test_camera_startup_uses_exact_serial_native_frame_and_shared_profile(monkeypatch,tmp_path):
    app=QApplication.instance() or QApplication([])
    camera=FakeCamera()
    recipe=ProfileStore('hikvision','123',tmp_path).build('H89A',camera.parameters(),camera.resolution)
    data=dict(name='H89A',camera=dict(backend='hikvision',serial='123'),camera_settings=recipe)
    monkeypatch.setattr(ProductionProfileStore,'list_profiles',lambda self:(['H89A'],[]))
    monkeypatch.setattr(ProductionProfileStore,'load',lambda self,name:copy.deepcopy(data))
    monkeypatch.setattr(ProductionProfileStore,'validate',lambda *a:None)
    monkeypatch.setattr('pcbvision.hikvision.HikvisionCamera',lambda:camera)
    window=ProductionWindow({},smoke=True)
    window.smoke=False
    context_calls=[]
    window.start_job=lambda operation,**kw:context_calls.append((operation,kw))
    try:
        window.initialize()
        wait_for(app,lambda:bool(context_calls))
        assert context_calls[0][0]=='context'
        assert context_calls[0][1]['identity']==dict(backend='hikvision',serial='123',
            native_size=[1600,1200],resolution_id=0,reverse_x=False,reverse_y=False)
        assert camera.applied is not None and camera.is_streaming
        assert window.profiles.currentText()=='H89A'
        assert window.robot is None  # No robot is opened until full context validation.
    finally:
        window.close();app.processEvents()


def test_run_button_requires_own_fresh_idle_home_and_empty_nozzle(monkeypatch):
    app=QApplication.instance() or QApplication([])
    monkeypatch.setattr(ProductionProfileStore,'list_profiles',lambda self:(['H89A'],[]))
    window=ProductionWindow({},smoke=True)
    state=dict(production=dict(owner=window.owner,waiting=True),production_ready=True,
               cartesian_enabled=True,axes_verified=True)
    window.robot=SimpleNamespace(robot_link_snapshot=lambda:state,close=lambda:None,deleteLater=lambda:None)
    window.camera=SimpleNamespace(shutdown=lambda:None,wait=lambda ms:True,deleteLater=lambda:None)
    window.ready=True;window.last_preview=time.monotonic()
    try:
        window.refresh();assert window.run_button.isEnabled()
        window.held=True;window.refresh()
        assert not window.run_button.isEnabled() and window.empty_button.isEnabled()
        window.empty_button.click();assert window.run_button.isEnabled()
        state['production_ready']=False;window.refresh();assert not window.run_button.isEnabled()
        state['production_ready']=True;state['production']['owner']='other'
        window.refresh();assert not window.run_button.isEnabled()
        state['production']['owner']=window.owner;window.last_preview-=5
        window.refresh();assert not window.run_button.isEnabled()
        # Disconnected Studio retains its last feedback dictionary. That stale
        # production marker must not trap the user with Initialize disabled.
        window.robot.connected=False
        window.refresh();assert window.initialize_button.isEnabled()
    finally:
        window.close();app.processEvents()


def test_late_capture_cannot_satisfy_another_attempt():
    job=StressJob('full')
    job.capture_id='new'
    job.accept_frame('old',np.zeros((2,3)))
    assert not job.frame_ready.is_set()
    job.accept_frame('new',np.ones((2,3)))
    assert job.frame_ready.is_set() and np.all(job.frame==1)


@pytest.mark.parametrize('storage_fails',[False,True])
def test_failed_vision_job_keeps_actual_capture_and_preserves_recovery(monkeypatch,tmp_path,storage_fails):
    app=QApplication.instance() or QApplication([])
    monkeypatch.setenv('XDG_STATE_HOME',str(tmp_path))
    job=StressJob('full',context={'name':'H89A','fingerprint':'recipe'},owner='owner',profile='H89A')
    failures=[];logs=[]
    job.failed.connect(failures.append);job.progress.connect(logs.append)
    def fail_cycle():
        job.capture_id='capture-at-checkpoint'
        job.accept_frame(job.capture_id,np.full((20,30),77,np.uint8),metadata={'exposure':123})
        raise ValueError('SIFT match consensus is too weak. Returned to initial vision position')
    runner=SimpleNamespace(full_cycle=fail_cycle,vision_stage='secondary',recovered_home=True,pcb_may_be_held=True)
    monkeypatch.setattr('pcbvision.production_window.StressCycleRunner',lambda *a,**kw:runner)
    if storage_fails:
        def broken(*a,**kw):raise OSError('disk unavailable')
        monkeypatch.setattr('pcbvision.vision_evidence.save_failure',broken)
    job.run()
    assert len(failures)==1 and failures[0]['recovered_home'] and failures[0]['pcb_may_be_held']
    if storage_fails:
        assert any('disk unavailable' in line for line in logs)
    else:
        import cv2
        images=list(tmp_path.rglob('native.png'))
        assert len(images)==1 and np.all(cv2.imread(str(images[0]),cv2.IMREAD_UNCHANGED)==77)
        metadata=json.loads(images[0].with_name('diagnostics.json').read_text())
        assert metadata['stage']=='secondary' and metadata['capture_metadata']['exposure']==123


@pytest.mark.parametrize('tcp_matches',[False,True])
def test_embedded_studio_startup_verifies_applies_base_and_aligns_without_saving(monkeypatch,tmp_path,tcp_matches):
    from pcbvision.production_robot import ProductionRobot
    from fr3_cartesian.geometry import Plane
    from fr3_cartesian.worker import Session
    app=QApplication.instance() or QApplication([])
    path=tmp_path/'calibration-session.json'
    window=ProductionRobot(settings=QSettings(str(tmp_path/'settings.ini'),QSettings.IniFormat),backend='simulator')
    window.timer.stop()
    window.client.timer.stop()
    plane=Plane.teach('production',[[0,0,0],[100,0,0],[0,100,0]])
    window.planes=[plane];window.sync_planes()
    window.tool_result=dict(tool=[0.]*6,rms=0.,max_error=0.)
    window.source='robot';window.slot.setValue(1)
    tool=hashlib.sha256(json.dumps(dict(slot=1,tool=[0.]*6),sort_keys=True).encode()).hexdigest()
    signature=hashlib.sha256(json.dumps(asdict(plane),sort_keys=True,separators=(',',':')).encode()).hexdigest()
    context=dict(planar=dict(plane_signature=signature),secondary_vision=dict(tool_signature=tool),pickup_offset=dict(tool_signature=tool))
    state=Session().read()
    state.update(tcp=[20.,20.,50.,0.,0.,0.],tool_offset=[0.]*6,tool=1,user=0,
                 tcp_verified=tcp_matches,mode=1,stopped=True,program_stopped=True,enabled=True,safe=True,errors=[0,0])
    calls=[];ready=[];errors=[]
    window.ready.connect(lambda:ready.append(True));window.startup_failed.connect(errors.append)
    def dispatch(method,args=None):
        calls.append(method)
        if method=='apply_tool':state['tcp_verified']=True
        if method=='move':state['tcp'][3:]=args['orientation']
        def done():
            value=copy.deepcopy(state);value['feedback_received_at']=time.monotonic()
            window.client.completed.emit(method,value)
        QTimer.singleShot(0,done)
        return True
    monkeypatch.setattr(window.client,'call',dispatch)
    def connect(**kwargs):
        window.client.simulation=False
        dispatch('connect')
    monkeypatch.setattr(window.client,'connect_robot',connect)
    monkeypatch.setattr(window.client,'stop',lambda:None)
    try:
        window.initialize(context)
        wait_for(app,lambda:bool(ready or errors))
        assert not errors
        assert calls==(['connect','verify_tool','select_base_frame','move'] if tcp_matches else
                       ['connect','verify_tool','apply_tool','select_base_frame','move'])
        assert window.robot_link_snapshot()['motion_ready']
        assert not path.exists()
    finally:
        window.connected=False;window.close();app.processEvents()


def test_exclusive_guard_blocks_other_apps_until_release(monkeypatch,tmp_path):
    from pcbvision.production_guard import ProductionReservation,check_production_closed
    monkeypatch.setenv('XDG_DATA_HOME',str(tmp_path))
    monkeypatch.setattr('launcher.processes.external_instances',lambda module:[])
    guard=ProductionReservation()
    try:
        with pytest.raises(RuntimeError,match='Close PCB'):check_production_closed()
        with pytest.raises(BlockingIOError):ProductionReservation()
    finally:guard.close()
    check_production_closed()


def test_stopping_or_closing_does_not_rearm_from_late_success(monkeypatch):
    app=QApplication.instance() or QApplication([])
    monkeypatch.setattr(ProductionProfileStore,'list_profiles',lambda self:(['H89A'],[]))
    window=ProductionWindow({},smoke=True)
    job=StressJob('full')
    window.job=job
    try:
        window.stop()
        assert job.cancel.is_set() and window.held
        window.job_succeeded(dict(message='late success'))
        assert not window.ready and window.successes==0
    finally:
        window.job=None;window.close();app.processEvents()


def test_closing_lease_does_not_post_back_into_gui_thread(monkeypatch):
    import threading
    app=QApplication.instance() or QApplication([])
    monkeypatch.setattr(ProductionProfileStore,'list_profiles',lambda self:(['H89A'],[]))
    window=ProductionWindow({},smoke=True)
    lease=SimpleNamespace(done=threading.Event(),close=Mock(side_effect=AssertionError('would deadlock')))
    window.lease=lease
    window.close_lease()
    assert lease.done.is_set() and window.lease is None
    lease.close.assert_not_called()
    window.close();app.processEvents()


@pytest.mark.parametrize('source', ['button', 'escape', 'close'])
def test_stop_records_ui_source_without_delaying_or_changing_stop(monkeypatch, source):
    from PySide6.QtGui import QShortcut, QCloseEvent
    app = QApplication.instance() or QApplication([])
    monkeypatch.setattr(ProductionProfileStore, 'list_profiles', lambda self: (['H89A'], []))
    window = ProductionWindow({}, smoke=True)
    robot = SimpleNamespace(initializing=False, init_timeout=Mock(), stop=Mock(),
                            robot_link_snapshot=lambda: {}, close=Mock(), deleteLater=Mock())
    window.robot = robot
    job = StressJob('full')
    window.job = job
    try:
        if source == 'button':
            window.stop_button.click()
            reason = 'STOP button activation'
        elif source == 'escape':
            next(s for s in window.findChildren(QShortcut) if s.key().toString() == 'Esc').activated.emit()
            reason = 'Escape shortcut'
        else:
            event = QCloseEvent()
            window.closeEvent(event)
            assert not event.isAccepted()
            reason = 'window close while job active'
        robot.stop.assert_called_once_with(reason=f'Stress-test STOP ({reason})')
        assert job.cancel.is_set() and window.held and not window.ready
    finally:
        window.job = None
        window.close()
        app.processEvents()
