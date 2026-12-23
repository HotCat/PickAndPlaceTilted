"""Preview resident ownership and stage routing, without hardware or network."""
import copy
import pytest
from pcbvision.resident_cycle import ResidentCycleRunner,route_recipe,recipe_id
from pcbvision.controller_settings import settings
from test_controller_cycle import runner_scene
from test_backtracking import placement_checkpoint


def scene(monkeypatch):
    old,s,_=runner_scene(monkeypatch)
    r=ResidentCycleRunner(s.context,s,s.image,owner='owner',clock=s.clock,pause=s.sleep)
    cfg=settings({'vacuum':{'enabled':True,'ignore_confirmation':True}})
    checkpoint=placement_checkpoint(s)
    route=route_recipe([],50,100,checkpoint)
    base=s.state
    active=[False];step=[0];calls=[]
    def state():
        v=base();v['camera_motion_capabilities'].append('controller_lua_resident_v3')
        v['lua_runtime']=dict(protocol=3,verified=True,recipe_id=recipe_id(route),config=cfg)
        if active[0]:
            v.update(production=dict(owner='owner',id='prod',step=step[0],waiting=True),
                     production_ready=True,capture_ready=False,motion_ready=False,controller_stopped=False,
                     cartesian_enabled=True,axes_verified=True,camera_focus_authorized=True)
        return v
    s.state=state
    def request(action,**opts):
        calls.append((action,copy.deepcopy(opts)))
        if action=='lua-begin':active[0]=True
        elif action=='lua-end':active[0]=False
        elif action=='lua-phase':
            step[0]+=1
            s.tcp[:]=opts['points'][-1]['pose'][:3];s.yaw=opts['points'][-1]['pose'][5]
        return r.owned_state(state()) if active[0] else state()
    r.request=request
    r.correct_secondary_fixture=lambda *a,**kw:dict(skipped=True)
    return r,s,cfg,checkpoint,calls,active


def test_pickup_then_transport_reuses_same_running_program(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    r.run_cycle('pickup',cfg,-12,[],50,100,checkpoint)
    assert active[0] and sum(a=='lua-begin' for a,_ in calls)==1
    r.run_cycle('transport',cfg,-12,[],50,100,checkpoint)
    assert sum(a=='lua-begin' for a,_ in calls)==1
    assert [a for a,_ in calls]==['lua-begin','lua-phase','lua-phase']
    r.run_cycle('end',cfg,-12,[],50,100,checkpoint)
    assert not active[0] and calls[-1][0]=='lua-end'


def test_combined_mode_and_secondary_correction_share_owner(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    def correction(*a,**kw):
        state=r.state(motion=True,capture_height=False)
        return dict(skipped=False,captured_state=state,target_xyz=state['plane_xyz'],applied_yaw_deg=0.)
    r.correct_secondary_fixture=correction
    r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
    assert [a for a,_ in calls]==['lua-begin','lua-phase','lua-phase']
    assert [d['step'] for a,d in calls if a=='lua-phase']==[1,2]
    assert active[0]


def test_preload_carries_current_recipe_and_never_begins_motion(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    r.run_cycle('preload',cfg,-12,[],50,100,checkpoint)
    assert [a for a,_ in calls]==['lua-preload'] and not active[0]
    assert calls[0][1]['route']['poses']==[checkpoint['tcp_base']]


def test_changed_route_requires_preload_before_start(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    with pytest.raises(ValueError,match='Preload the current'):
        r.run_cycle('combined',cfg,-12,[],90,100,checkpoint)
    assert not calls and not active[0]


def test_owned_adapter_does_not_authorize_unrelated_auto_program(monkeypatch):
    r,s,*_=scene(monkeypatch)
    v=s.state();v.update(production=dict(owner='other'),production_ready=True)
    with pytest.raises(ValueError,match='another camera window'):r.owned_state(v)
    v['production']['owner']='owner';v['production_ready']=False
    with pytest.raises(ValueError,match='stationary'):r.owned_state(v)


@pytest.mark.parametrize('explicit_refusal',[False,True])
def test_begin_ack_failure_distinguishes_uncertain_acceptance(monkeypatch,explicit_refusal):
    from pcbvision.robot_link_client import MotionNotAccepted
    r,s,*_=scene(monkeypatch)
    # Exercise the real request wrapper rather than scene's phase simulator.
    stopped=[]
    s.stop=lambda:stopped.append(True)
    def failed(*args,**kwargs):
        if explicit_refusal:raise MotionNotAccepted('not queued')
        raise TimeoutError('response lost after queueing')
    s.lua_request=failed
    with pytest.raises((MotionNotAccepted,TimeoutError)):
        ResidentCycleRunner.request(r,'lua-begin')
    assert bool(stopped) is (not explicit_refusal)
