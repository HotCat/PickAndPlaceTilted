"""Exercise owned Lua queueing/heartbeat and orientation feedback without hardware."""
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
import time
from concurrent.futures import Future
from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QSettings
from fr3_cartesian.app import MainWindow
from fr3_cartesian.geometry import Plane
from fr3_cartesian.worker import Session
from fr3_cartesian.lua_cycle import settings


def test_lua_preload_queue_runtime_gate_and_matching_heartbeat(tmp_path,monkeypatch):
    app=QApplication.instance() or QApplication([])
    w=MainWindow(settings=QSettings(str(tmp_path/'prefs.ini'),QSettings.IniFormat),backend='simulator')
    submitted=[]
    try:
        w.current_plane=lambda:Plane.teach('test',[[0,0,0],[100,0,0],[0,100,0]])
        w.connected=True;w.client.simulation=False;w.state=Session().read()
        w.state.update(tcp=[20,20,40,180,0,0],safe=True,errors=[0,0],enabled=True,stopped=True,program_stopped=True,mode=1,user=0,tool=1)
        w.state_time=time.monotonic();w.tool_applied=True;w.orientation=[180,0,0]
        w.axes_verified.setChecked(True)
        w.arm.blockSignals(True);w.arm.setChecked(True);w.arm.blockSignals(False)
        w.camera_unfocused_motion.setChecked(True)
        monkeypatch.setattr(w.client,'call',lambda method,args:submitted.append((method,args)) or True)
        state=w.robot_link_snapshot();cfg=settings({})
        request=dict(action='lua-sequence',plane_signature=state['plane_signature'],expected_tcp=state['tcp'],config=cfg,points=[])
        denied=Future();w.camera_link_move_requested(request,denied)
        assert not denied.result()['accepted'] and not submitted
        request['action']='lua-preload'
        accepted=Future();w.camera_link_move_requested(request,accepted)
        assert accepted.result()['accepted'] and submitted[0][0]=='lua_preload'
        motion_id=accepted.result()['motion_id']
        w.lua_heartbeat_at=0
        # Heartbeat remains valid while the owned program is in Auto/not ready.
        w.state['mode']=0
        heartbeat=Future();w.camera_link_move_requested(dict(action='lua-heartbeat',motion_id=motion_id),heartbeat)
        assert heartbeat.result()['accepted'] and w.lua_heartbeat_at>0
        denied=Future();w.camera_link_move_requested(dict(action='lua-heartbeat',motion_id=motion_id+1),denied)
        assert not denied.result()['accepted']
        w.client.pending=(7,'lua_preload',time.monotonic())
        w.lua_heartbeat_at=time.monotonic()-3
        stopped=[];monkeypatch.setattr(w,'stop',lambda **kw:stopped.append(kw))
        w.poll()
        assert stopped and 'heartbeat expired' in stopped[0]['reason']
    finally:
        w.client.pending=None;w.connected=False;w.close();app.processEvents()


def test_preload_rejection_keeps_connection_and_cartesian_authorization(tmp_path,monkeypatch):
    from fr3_cartesian.messages import Message
    app=QApplication.instance() or QApplication([])
    w=MainWindow(settings=QSettings(str(tmp_path/'reject.ini'),QSettings.IniFormat),backend='simulator')
    try:
        w.connected=True
        w.arm.blockSignals(True);w.arm.setChecked(True);w.arm.blockSignals(False)
        w.camera_motion=dict(id=4,status='pending',kind='lua_preload')
        w.lua_runtime={'verified':True}
        monkeypatch.setattr(w,'refresh',lambda:None)
        monkeypatch.setattr(w.client,'shutdown',lambda:__import__('pytest').fail('Do not disconnect'))
        monkeypatch.setattr(w.client,'stop',lambda:__import__('pytest').fail('Do not stop'))
        w.move_rejected(Message('Controller lacks SetRobotStopOnComDisc'))
        assert w.connected and w.arm.isChecked()
        assert w.lua_runtime is None and w.camera_motion['status']=='rejected'
        assert w.camera_motion['id']==4
        assert 'SetRobotStopOnComDisc' in w.lua_preload_error
        assert w.robot_link_snapshot()['lua_preload_error']==w.lua_preload_error
        monkeypatch.setattr(w,'robot_link_snapshot',lambda:dict(motion_ready=True,plane_signature='plane'))
        rejected=Future()
        w.camera_link_move_requested(dict(action='lua-sequence',plane_signature='plane',config={}),rejected)
        assert not rejected.result()['accepted']
        assert 'SetRobotStopOnComDisc' in rejected.result()['error']
    finally:
        monkeypatch.undo()
        w.connected=False;w.close();app.processEvents()


def test_worker_failure_publishes_matching_error_before_disconnect(tmp_path,monkeypatch):
    from fr3_cartesian.messages import Message
    app=QApplication.instance() or QApplication([])
    w=MainWindow(settings=QSettings(str(tmp_path/'failure.ini'),QSettings.IniFormat),backend='simulator')
    try:
        w.connected=True
        w.camera_motion=dict(id=17,status='pending',kind='lua_sequence')
        events=[]
        def shutdown():events.append(dict(w.camera_motion))
        monkeypatch.setattr(w.client,'shutdown',shutdown)
        monkeypatch.setattr(w.client,'stop',lambda:None)
        w.failure(Message('Lua endpoint tolerance not reached'))
        assert events[0]==dict(id=17,status='failed',kind='lua_sequence',error='Lua endpoint tolerance not reached')
        assert not w.connected and w.camera_motion['status']=='failed'
    finally:
        w.connected=False;w.close();app.processEvents()


def test_resident_wait_blocks_jogs_but_accepts_only_owner_phase_and_end(tmp_path,monkeypatch):
    app=QApplication.instance() or QApplication([])
    w=MainWindow(settings=QSettings(str(tmp_path/'resident.ini'),QSettings.IniFormat),backend='simulator')
    submitted=[]
    try:
        w.connected=True;w.client.simulation=False;w.client.production_active=True
        w.current_plane=lambda:Plane.teach('test',[[0,0,0],[100,0,0],[0,100,0]])
        w.state=Session().read();w.state.update(mode=0,program_stopped=False,tool=1,user=0,
            tcp=[20,20,50,180,0,0],production=dict(owner='owner',id='p1',step=0,waiting=True))
        w.state_time=time.monotonic();w.tool_applied=True;w.orientation=[180,0,0]
        w.axes_verified.setChecked(True)
        w.arm.blockSignals(True);w.arm.setChecked(True);w.arm.blockSignals(False)
        w.camera_unfocused_motion.setChecked(True)
        snapshot=w.robot_link_snapshot()
        assert not snapshot['motion_ready'] and snapshot['production_ready']
        monkeypatch.setattr(w.client,'call',lambda method,args:submitted.append((method,args)) or True)
        request=dict(action='lua-phase',owner='other',production_id='p1',step=1,points=[],expected_tcp=w.state['tcp'],plane_signature=snapshot['plane_signature'])
        denied=Future();w.camera_link_move_requested(request,denied)
        assert not denied.result()['accepted'] and not submitted
        request['owner']='owner'
        accepted=Future();w.camera_link_move_requested(request,accepted)
        assert accepted.result()['accepted'] and submitted[-1][0]=='lua_phase'
        heartbeat=Future();w.camera_link_move_requested(dict(action='lua-heartbeat',owner='owner',production_id='p1'),heartbeat)
        assert heartbeat.result()['accepted']
        bad=Future();w.camera_link_move_requested(dict(action='lua-heartbeat',owner='other',production_id='p1'),bad)
        assert not bad.result()['accepted']
        # End may restore Manual even after Cartesian permission is unchecked.
        w.arm.blockSignals(True);w.arm.setChecked(False);w.arm.blockSignals(False)
        ended=Future();w.camera_link_move_requested(dict(action='lua-end',owner='owner',production_id='p1',plane_signature=snapshot['plane_signature']),ended)
        assert ended.result()['accepted'] and submitted[-1][0]=='lua_end'
    finally:
        w.client.production_active=False;w.connected=False;w.close();app.processEvents()


def test_resident_idle_wait_keeps_heartbeat_watchdog_active(tmp_path,monkeypatch):
    app=QApplication.instance() or QApplication([])
    w=MainWindow(settings=QSettings(str(tmp_path/'lease.ini'),QSettings.IniFormat),backend='simulator')
    try:
        w.client.production_active=True;w.camera_motion=dict(id=1,status='completed',kind='lua_phase')
        w.lua_heartbeat_at=time.monotonic()-3
        stopped=[];monkeypatch.setattr(w,'stop',lambda **kw:stopped.append(kw))
        w.poll()
        assert stopped and 'heartbeat expired' in stopped[0]['reason']
    finally:
        w.client.production_active=False;w.connected=False;w.close();app.processEvents()
