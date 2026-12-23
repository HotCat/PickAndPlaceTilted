"""Offline production batching tests. No SDK, camera or physical I/O is opened."""
import copy
import threading
import numpy as np
import pytest
from pcbvision.controller_cycle import ControllerCycleRunner, pose_at
from pcbvision.controller_settings import settings
from pcbvision.backtracking import orientation_error
from pcbvision.production_profiles import ProductionProfileStore
from test_backtracking import Scene, placement_checkpoint, secondary_baseline, make_offset


def runner_scene(monkeypatch):
    s = Scene()
    s.context['secondary_vision'] = secondary_baseline(s)
    s.context['pickup_offset'] = make_offset(s)
    old_state = s.state
    def state():
        value = old_state()
        value['cartesian_speed_percent'] = 9.
        value['camera_motion_capabilities'].append('controller_lua_v1')
        return value
    s.state = state
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', lambda frame, *a, **kw: frame)
    r = ControllerCycleRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    calls = []
    def dispatch(cfg, points=None, **kwargs):
        calls.append(copy.deepcopy(points))
        if points:
            s.tcp[:] = points[-1]['pose'][:3]
            s.yaw = points[-1]['pose'][5]
        return s.state()
    r.dispatch = dispatch
    return r, s, calls


def test_combined_batch_has_touch_output_then_ascent_then_blended_route(monkeypatch):
    r, s, calls = runner_scene(monkeypatch)
    checkpoint = placement_checkpoint(s)
    cfg = settings({'vacuum': {'enabled': True}})
    r.correct_secondary_fixture = lambda *a, **kw: dict(skipped=True)
    r.run_cycle('combined', cfg, -12., [[10, 20, 60, 0, 0, 17]], 70, 100, checkpoint)
    assert len(calls) == 1
    points = calls[0]
    assert [p['action'] for p in points] == [0, 1, 2, 0, 0]
    assert points[1]['pose'][2] == points[0]['pose'][2]-12
    assert points[2]['pose'] == points[0]['pose']
    assert points[3]['blend'] == 10 and points[3]['speed'] == 70
    assert points[-1]['pose'] == checkpoint['tcp_base'] and points[-1]['blend'] == -1
    assert not s.commands


def test_pickup_only_stops_at_touch_and_transport_needs_capture_height(monkeypatch):
    r, s, calls = runner_scene(monkeypatch)
    cfg = settings({'vacuum': {'enabled': True, 'ignore_confirmation': True}})
    checkpoint = placement_checkpoint(s)
    r.run_cycle('pickup', cfg, -12., [], 10, 100, checkpoint)
    assert len(calls[0]) == 2 and calls[0][-1]['action'] == 1
    s.tcp[2] = 0
    with pytest.raises(ValueError, match='original vision'):
        r.run_cycle('transport', cfg, -12., [], 10, 100, checkpoint)
    assert len(calls) == 1


def test_disabled_vacuum_and_long_carry_are_rejected_before_batch(monkeypatch):
    r, s, calls = runner_scene(monkeypatch)
    checkpoint = placement_checkpoint(s)
    with pytest.raises(ValueError, match='confirmation bypass'):
        r.run_cycle('combined', settings({}), -12, [], 10, 100, checkpoint)
    with pytest.raises(ValueError, match='Carrying segment'):
        r.run_cycle('combined', settings({'vacuum': {'enabled': True}}), -12, [[500,0,50,0,0,17]], 10, 100, checkpoint)
    assert not calls


def test_explicit_vacuum_bypass_allows_supervised_batch_without_changing_config(monkeypatch):
    r,s,calls=runner_scene(monkeypatch)
    cfg=settings({'vacuum':{'enabled':False,'ignore_confirmation':True}})
    before=copy.deepcopy(cfg)
    r.run_cycle('pickup',cfg,-12,[],10,100,placement_checkpoint(s))
    assert len(calls)==1 and calls[0][-1]['action']==1
    assert cfg==before and not cfg['vacuum']['enabled']


def test_tilted_plane_conversion_rotates_about_plane_normal():
    from pcbvision.backtracking import rpy_matrix
    basis = rpy_matrix([25, -10, 33])
    state = dict(plane=dict(origin=[120,20,30], basis=basis), tcp_rpy=[25,-10,33])
    pose = pose_at(state, [2,3,4], 20)
    assert pose[:3] == pytest.approx(np.array([120,20,30])+basis @ [2,3,4])
    assert rpy_matrix(pose[3:])[:,2] == pytest.approx(basis[:,2])
    assert orientation_error(pose[3:], state['tcp_rpy']) == pytest.approx(20)


def test_profile_preserves_mode_io_and_explicit_confirmation_bypass():
    v = ProductionProfileStore._validate_pick_place_cycle(dict(execution_mode='lua', lua=dict(
        vacuum=dict(enabled=True, output_bank=1, output_channel=1, ignore_confirmation=True))))
    assert v['execution_mode'] == 'lua'
    assert v['lua']['vacuum']['ignore_confirmation'] is True
    assert v['lua']['vacuum']['output_channel'] == 1
    with pytest.raises(ValueError): settings({'vacuum': {'input_bank': 1, 'input_channel': 2}})


def test_plan_only_vision_never_sends_motion(monkeypatch):
    r, s, _ = runner_scene(monkeypatch)
    result = r.align_and_apply_pickup_offset(s.context['pickup_offset'], plan_only=True)
    assert result['captured_state']['tcp'] == s.state()['tcp']
    assert not s.commands and s.stops == 0


def test_dispatch_matches_completion_and_stops_ambiguous_failure(monkeypatch):
    r, s, _ = runner_scene(monkeypatch)
    del r.dispatch
    requests = []
    old_state = s.state
    def state():
        v = old_state(); v['camera_motion'] = dict(id=99, status='completed'); return v
    s.state = state
    def request(before, action, **kw):
        requests.append(action)
        return dict(accepted=True, motion_id=99)
    s.lua_request = request
    r.dispatch(settings({}), [dict(pose=s.state()['tcp'])])
    assert requests == ['lua-sequence', 'lua-heartbeat']
    def bad(*a, **kw): raise RuntimeError('response lost')
    s.lua_request = bad
    with pytest.raises(RuntimeError): r.dispatch(settings({}), [])
    assert s.stops == 1


def test_changed_pose_or_tool_rejected_before_lua_submission(monkeypatch):
    r,s,_=runner_scene(monkeypatch)
    del r.dispatch
    planned=s.state()
    s.tcp[0]+=1
    s.lua_request=lambda *a,**kw:pytest.fail('No command allowed after planning pose changes')
    with pytest.raises(ValueError,match='since Lua batch planning'):
        r.dispatch(settings({}),[dict(pose=planned['tcp'])],expected_state=planned)
    assert s.stops==0


def test_worker_camera_config_normalization_agrees():
    from fr3_cartesian.lua_cycle import settings as worker_settings
    for cfg in ({},{'vacuum':{'enabled':True,'ignore_confirmation':True}},
                {'socket_id':3,'port':30000,'vacuum':{'output_bank':1,'output_channel':1}}):
        assert settings(cfg)==worker_settings(cfg)


def test_heartbeat_rejection_after_acceptance_still_stops_controller(monkeypatch):
    from pcbvision.robot_link_client import MotionNotAccepted
    r,s,_=runner_scene(monkeypatch);del r.dispatch
    def request(before,action,**kw):
        if action=='lua-heartbeat':raise MotionNotAccepted('wrong command')
        return dict(accepted=True,motion_id=1)
    s.lua_request=request
    with pytest.raises(MotionNotAccepted):r.dispatch(settings({}),[dict(pose=s.state()['tcp'])])
    assert s.stops==1


def test_prequeue_rejection_does_not_stop_unrelated_motion(monkeypatch):
    from pcbvision.robot_link_client import MotionNotAccepted
    r,s,_=runner_scene(monkeypatch);del r.dispatch
    def reject(*a,**kw):raise MotionNotAccepted('not preloaded')
    s.lua_request=reject
    with pytest.raises(MotionNotAccepted):r.dispatch(settings({}),[])
    assert s.stops==0


def test_http_timeout_is_ambiguous_not_a_definite_rejection(monkeypatch):
    import urllib.error, io
    from pcbvision.robot_link_client import RobotStudioLink, MotionNotAccepted
    link=RobotStudioLink();link.descriptor=lambda:dict(token='x',port=1234)
    def fail(*a,**kw):raise urllib.error.HTTPError('local',400,'timeout',{},io.BytesIO(b'{"error":"future timeout"}'))
    monkeypatch.setattr('urllib.request.urlopen',fail)
    with pytest.raises(RuntimeError) as error:link.lua_request(dict(token='x',plane_signature='p'),'lua-sequence')
    assert not isinstance(error.value,MotionNotAccepted)


@pytest.mark.parametrize('status,expected_stops',[('rejected',0),('failed',1)])
def test_matching_worker_rejection_does_not_disconnect_but_failure_stops(monkeypatch,status,expected_stops):
    from pcbvision.robot_link_client import MotionNotAccepted
    r,s,_=runner_scene(monkeypatch);del r.dispatch
    old_state=s.state
    def state():
        value=old_state();value['camera_motion']=dict(id=99,status=status,error='Unsupported firmware');return value
    s.state=state
    s.lua_request=lambda *a,**kw:dict(accepted=True,motion_id=99)
    with pytest.raises((ValueError,MotionNotAccepted),match='Unsupported firmware'):
        r.dispatch(settings({}))
    assert s.stops==expected_stops


def test_matching_lua_failure_survives_disconnected_studio_identity(monkeypatch):
    r,s,_=runner_scene(monkeypatch);del r.dispatch
    original=s.state
    count=[0]
    def state():
        v=original();count[0]+=1
        if count[0]>1:
            v.update(real_robot=False,tool_signature=None,motion_ready=False)
            v['camera_motion']=dict(id=99,status='failed',error='Lua endpoint tolerance not reached')
        return v
    s.state=state
    s.lua_request=lambda *a,**kw:dict(accepted=True,motion_id=99)
    with pytest.raises(ValueError,match='Lua endpoint tolerance'):
        r.dispatch(settings({}))
    assert s.stops==1


def test_other_session_cannot_supply_matching_failure(monkeypatch):
    r,s,_=runner_scene(monkeypatch);del r.dispatch
    original=s.state;count=[0]
    def state():
        v=original();count[0]+=1
        if count[0]>1:
            v['token']='different-session'
            v['camera_motion']=dict(id=99,status='failed',error='Unrelated failure')
        return v
    s.state=state;s.lua_request=lambda *a,**kw:dict(accepted=True,motion_id=99)
    with pytest.raises(ValueError,match='Studio session changed'):
        r.dispatch(settings({}))
