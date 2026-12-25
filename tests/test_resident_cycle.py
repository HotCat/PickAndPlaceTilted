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
        v=base();v['controller_manual']=not active[0];v['camera_motion_capabilities'].append('controller_lua_resident_v3')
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


@pytest.mark.parametrize('new_runtime',[False,True])
def test_full_cycle_requires_release_receiver_and_reuses_owner(monkeypatch,new_runtime):
    from test_controller_cycle import taught_placement
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    taught_placement(s,checkpoint)
    original=s.state
    def state():
        result=original();result['lua_runtime']['vacuum_release']=new_runtime;return result
    s.state=state
    if not new_runtime:
        with pytest.raises(ValueError,match='updated production Lua'):
            r.run_cycle('full',cfg,-12,[],50,100,checkpoint)
        assert not calls and not active[0]
    else:
        r.run_cycle('full',cfg,-12,[],50,100,checkpoint)
        assert [a for a,_ in calls]==['lua-begin','lua-phase','lua-phase']
        assert [p['action'] for p in calls[-1][1]['points']]==[3,0]
        assert active[0]  # no program reload or Manual transition between phases


@pytest.mark.parametrize('failures',[1,2])
def test_secondary_stale_plan_reimages_once_then_manual_on_exhaustion(monkeypatch,failures):
    from pcbvision.robot_link_client import ProductionPlanStale
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    captures=[];targets=[];stages=[]
    r.stage_report=stages.append
    def correction(*a,**kw):
        captures.append(s.state())
        state=r.state(motion=True,capture_height=False)
        return dict(skipped=False,captured_state=state,target_xyz=[float(len(captures)),0.,50.],applied_yaw_deg=0.)
    r.correct_secondary_fixture=correction
    dispatch=r.dispatch
    def reject(cfg,points=None,**kwargs):
        if points and len(points)==1:
            targets.append(copy.deepcopy(points))
            if len(targets)<=failures:raise ProductionPlanStale('TCP moved since production planning; acquire again')
        return dispatch(cfg,points,**kwargs)
    r.dispatch=reject
    if failures==1:
        r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
        assert active[0] and s.tcp[0]==2.
        assert [a for a,_ in calls]==['lua-begin','lua-phase','lua-phase']
    else:
        with pytest.raises(ValueError,match='Manual mode restored'):
            r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
        assert not active[0] and calls[-1][0]=='lua-end'
    assert len(captures)==2 and len(targets)==2 and s.stops==0
    assert targets[0][0]['pose'][0]==1. and targets[1][0]['pose'][0]==2.
    assert sum('retry 1/1' in stage for stage in stages)==1


def test_primary_detection_failure_ends_idle_program_without_disconnect(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    def failed(*a,**kw):raise ValueError('No primary silkscreen found')
    r.align_and_apply_pickup_offset=failed
    with pytest.raises(ValueError,match='No primary silkscreen found.*Manual mode restored'):
        r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
    assert [a for a,_ in calls]==['lua-begin','lua-end']
    assert not active[0] and s.stops==0


def test_retry_image_failure_ends_without_placement_or_release(monkeypatch):
    from pcbvision.robot_link_client import ProductionPlanStale
    from test_controller_cycle import taught_placement
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    taught_placement(s,checkpoint)
    old=s.state
    def state():
        v=old();v['lua_runtime']['vacuum_release']=True;return v
    s.state=state
    captures=[]
    def correction(*a,**kw):
        captures.append(1)
        if len(captures)==2:raise ValueError('Retry image detection failed')
        v=r.state(motion=True,capture_height=False)
        return dict(skipped=False,captured_state=v,target_xyz=[1.,0.,50.],applied_yaw_deg=0.)
    r.correct_secondary_fixture=correction
    dispatch=r.dispatch
    def reject(cfg,points=None,**kw):
        if len(points)==1:raise ProductionPlanStale('stale')
        return dispatch(cfg,points,**kw)
    r.dispatch=reject
    with pytest.raises(ValueError,match='Retry image detection failed.*Manual mode restored'):
        r.run_cycle('full',cfg,-12,[],50,100,checkpoint)
    assert len(captures)==2 and calls[-1][0]=='lua-end' and s.stops==0
    assert all(p['action']!=3 for a,d in calls if a=='lua-phase' for p in d['points'])


@pytest.mark.parametrize('failure_kind',['timeout','failed','session','rejected','stale'])
def test_real_request_distinguishes_explicit_refusal_from_uncertain_motion(monkeypatch,failure_kind):
    from pcbvision.robot_link_client import ProductionPlanStale,MotionNotAccepted
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    active[0]=True
    original=s.state
    responses=[]
    def request(before,action,**opts):
        responses.append(action)
        if action=='lua-heartbeat':return {'accepted':True}
        if failure_kind=='timeout':raise TimeoutError('GO response lost')
        return {'accepted':True,'motion_id':77}
    s.lua_request=request
    n=[0]
    def state():
        v=original();n[0]+=1
        if n[0]>1:
            v['camera_motion']=dict(id=77,status='failed' if failure_kind=='failed' else 'rejected',error='test refusal')
            if failure_kind=='stale':v['camera_motion']['rejection_code']='production_plan_stale'
            if failure_kind=='session':v['token']='other-session'
        return v
    s.state=state
    expected=ProductionPlanStale if failure_kind=='stale' else MotionNotAccepted if failure_kind=='rejected' else Exception
    with pytest.raises(expected):
        ResidentCycleRunner.request(r,'lua-phase',production_id='prod',step=1,points=[])
    assert s.stops==(0 if failure_kind in ('rejected','stale') else 1)
    assert r.motion_in_flight is (failure_kind not in ('rejected','stale'))


def test_manual_recovery_failure_falls_back_to_stop_without_retry(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    def failed(*a,**kw):raise ValueError('No primary detection')
    r.align_and_apply_pickup_offset=failed
    request=r.request
    def broken_end(action,**opts):
        if action=='lua-end':raise TimeoutError('Manual confirmation unavailable')
        return request(action,**opts)
    r.request=broken_end
    with pytest.raises(RuntimeError,match='could not confirm Manual recovery'):
        r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
    assert s.stops==1


def test_untyped_stale_error_does_not_retry(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    captures=[]
    def correction(*a,**kw):
        captures.append(1)
        raise ValueError('TCP moved since production planning; acquire again')
    r.correct_secondary_fixture=correction
    with pytest.raises(ValueError,match='Manual mode restored'):
        r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
    assert len(captures)==1 and s.stops==0 and calls[-1][0]=='lua-end'


@pytest.mark.parametrize('changed', ['token','tool_signature','plane_signature','fresh','safe','production_ready'])
def test_manual_recovery_requires_same_session_and_safe_idle_feedback(monkeypatch,changed):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    original=s.state
    def failed(*a,**kw):
        def changed_state():
            v=original()
            v[changed]=False if changed in ('fresh','safe','production_ready') else 'changed'
            return v
        s.state=changed_state
        raise ValueError('No primary detection')
    r.align_and_apply_pickup_offset=failed
    with pytest.raises(RuntimeError,match='could not confirm Manual recovery'):
        r.run_cycle('combined',cfg,-12,[],50,100,checkpoint)
    assert s.stops==1 and all(a!='lua-end' for a,_ in calls)


def test_idle_cancellation_allows_confirmed_manual_exit(monkeypatch):
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    active[0]=True
    original=s.state
    def request(before,action,**opts):
        calls.append((action,opts))
        if action=='lua-end':active[0]=False
        return dict(accepted=True,motion_id=91)
    def state():
        v=original()
        if not active[0]:v['camera_motion']=dict(id=91,status='completed')
        return v
    s.state=state;s.lua_request=request
    r.cancel.set()
    result=ResidentCycleRunner.request(r,'lua-end',production_id='prod')
    assert result['controller_manual'] and not result.get('production')
    assert s.stops==0 and calls[0][0]=='lua-end'


@pytest.mark.parametrize('delta,angle,config,accepted', [
    (.08,.12,{},True), (.11,0.,{},False), (0.,.16,{},False),
    (.19,.24,dict(planning_position_tolerance_mm=.20,planning_angle_tolerance_deg=.25),True),
])
def test_preview_uses_profile_drift_budget_and_passes_original_capture(monkeypatch,delta,angle,config,accepted):
    from pcbvision.robot_link_client import ProductionPlanStale
    r,s,cfg,checkpoint,calls,active=scene(monkeypatch)
    active[0]=True
    captured=s.state()
    s.tcp[0]+=delta;s.yaw+=angle
    stages=[];r.stage_report=stages.append
    cfg=settings(dict(cfg,**config))
    if accepted:
        r.dispatch(cfg,[dict(pose=captured['tcp'])],expected_state=captured)
        assert calls[-1][1]['expected_tcp']==captured['tcp']
    else:
        with pytest.raises(ProductionPlanStale,match='position=.*orientation='):
            r.dispatch(cfg,[dict(pose=captured['tcp'])],expected_state=captured)
        assert not calls
    assert s.stops==0 and any('Pre-motion TCP drift:' in text for text in stages)
