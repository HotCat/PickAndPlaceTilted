"""Integrated cycle policy with simulated camera geometry; no hardware access."""
import copy
import pytest

from pcbvision.stress_cycle import StressCycleRunner
from pcbvision.resident_cycle import route_recipe, recipe_id
from test_resident_cycle import scene
from test_controller_cycle import taught_placement


def stress_scene(monkeypatch):
    old,s,cfg,checkpoint,calls,active = scene(monkeypatch)
    taught_placement(s,checkpoint)
    route = [[5.,10.,60.,0.,0.,17.], [10.,10.,60.,0.,0.,17.]]
    s.context['return_travel_limit_mm'] = 100.
    s.context['cycle_settings'] = dict(lua=cfg,pickup_descent_mm=-12.,route_poses_base=route,
                                      speed_percent=50.,transport_segment_limit_mm=100.,placement_checkpoint=checkpoint)
    r = StressCycleRunner(s.context,s,s.image,owner='owner',clock=s.clock,pause=s.sleep)
    r.request = old.request
    r.correct_secondary_fixture = lambda *a,**kw: dict(skipped=True)
    original = s.state
    def state():
        value = original()
        value['lua_runtime'].update(vacuum_release=True,recipe_id=recipe_id(route_recipe(route,50,100,checkpoint)))
        return value
    s.state = state
    return r,s,calls,active


def test_two_full_cycles_return_home_without_lua_restart_or_manual(monkeypatch):
    r,s,calls,active = stress_scene(monkeypatch)
    r.prepare()
    assert [a for a,_ in calls] == ['lua-preload','lua-begin']
    home = s.state()['tcp']
    for _ in range(2):
        start = len(calls)
        result = r.full_cycle()
        assert s.state()['tcp'] == pytest.approx(home)
        assert active[0] and not r.pcb_may_be_held
        phases = [d for a,d in calls[start:] if a == 'lua-phase']
        assert len(phases) == 3  # pickup/carry; seat/release/retract; home
        assert [p['action'] for p in phases[-2]['points']] == [3,0]
        reverse = [p['pose'] for p in phases[-1]['points']]
        assert reverse[:2] == list(reversed(r.carry_route))
        assert reverse[-1] == pytest.approx(home)
        assert all(p['action'] == 0 and p['blend'] == -1 for p in phases[-1]['points'])
        assert result['elapsed_seconds'] >= 0
    assert sum(a=='lua-begin' for a,_ in calls)==1
    assert sum(a=='lua-preload' for a,_ in calls)==1
    assert not any(a=='lua-end' for a,_ in calls) and s.stops==0


@pytest.mark.parametrize('stage',['primary','secondary'])
def test_vision_failure_returns_home_keeps_auto_and_never_releases(monkeypatch,stage):
    r,s,calls,active=stress_scene(monkeypatch)
    r.prepare()
    home=s.state()['tcp']
    def failed(*a,**kw):raise ValueError('Vision has no usable features')
    if stage=='primary':
        monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',failed)
    else:
        r.correct_secondary_fixture=failed
    with pytest.raises(ValueError,match='Returned to initial vision position'):
        r.full_cycle()
    assert s.state()['tcp']==pytest.approx(home)
    assert r.recovered_home and active[0] and s.stops==0
    assert r.pcb_may_be_held is (stage=='secondary')
    assert all(p['action']!=3 for a,d in calls if a=='lua-phase' for p in d['points'])
    assert all(a!='lua-end' for a,_ in calls)


def test_secondary_failed_go_stops_without_return_or_release(monkeypatch):
    r,s,calls,active=stress_scene(monkeypatch)
    r.prepare()
    def correction(*a,**kw):
        state=r.state(motion=True,capture_height=False)
        return dict(skipped=False,captured_state=state,target_xyz=[1.,0.,50.],applied_yaw_deg=0.)
    r.correct_secondary_fixture=correction
    original=r.request
    def uncertain(action,**opts):
        if action=='lua-phase' and len(opts['points'])==1:
            r.motion_in_flight=True
            raise TimeoutError('GO acceptance unknown')
        return original(action,**opts)
    r.request=uncertain
    with pytest.raises(TimeoutError):r.full_cycle()
    assert not r.recovered_home and s.stops==1
    assert sum(a=='lua-phase' for a,_ in calls)==1


def test_cancel_at_vision_boundary_never_returns_home(monkeypatch):
    r,s,calls,active=stress_scene(monkeypatch)
    r.prepare()
    def cancel(*a,**kw):
        r.cancel.set()
        raise ValueError('cancelled')
    r.correct_secondary_fixture=cancel
    with pytest.raises(ValueError,match='Manual mode restored'):r.full_cycle()
    assert not active[0] and not r.recovered_home
    assert calls[-1][0]=='lua-end' and sum(a=='lua-phase' for a,_ in calls)==1


def test_return_path_limit_rejection_does_not_rearm_cycle(monkeypatch):
    r,s,calls,active=stress_scene(monkeypatch)
    r.prepare()
    # Reject only the return-home leg; the carrying path itself remains valid.
    original=r.return_home
    def reject(*,from_checkpoint):
        if from_checkpoint:
            r.context['return_travel_limit_mm']=.01
        return original(from_checkpoint=from_checkpoint)
    r.return_home=reject
    with pytest.raises(ValueError,match='Home return segment'):r.full_cycle()
    assert s.stops==1 and not r.recovered_home


@pytest.mark.parametrize('failures', [1, 2])
def test_secondary_observation_drift_retries_before_any_correction_or_release(monkeypatch, failures):
    r, s, calls, active = stress_scene(monkeypatch)
    r.prepare()
    home = s.state()['tcp']
    secondary_images = []
    def detector(frame, *args, **kwargs):
        if kwargs.get('partial'):
            secondary_images.append(frame)
            if len(secondary_images) <= failures:
                s.tcp[0] += .0646
        return frame
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', detector)
    def correction(*args, **kwargs):
        r.observe(motion=True, partial=True, capture_height=False)
        return dict(skipped=True)
    r.correct_secondary_fixture = correction
    if failures == 2:
        with pytest.raises(ValueError, match='during registration.*Returned to initial vision position'):
            r.full_cycle()
        assert r.recovered_home and r.pcb_may_be_held
        phases = [d for a, d in calls if a == 'lua-phase']
        assert len(phases) == 2  # Pickup/carry then home; no correction/placement.
        assert all(p['action'] != 3 for d in phases for p in d['points'])
    else:
        r.full_cycle()
        assert not r.recovered_home and not r.pcb_may_be_held
        assert sum(p['action'] == 3 for a, d in calls if a == 'lua-phase' for p in d['points']) == 1
    assert len(secondary_images) == 2 and secondary_images[0] is not secondary_images[1]
    assert s.state()['tcp'] == pytest.approx(home)
    assert active[0] and not s.stops and all(a != 'lua-end' for a, _ in calls)


def test_unsent_placement_drift_returns_home_without_descending_or_releasing(monkeypatch):
    from pcbvision.robot_link_client import ProductionPlanStale
    r, s, calls, active = stress_scene(monkeypatch)
    r.prepare()
    home = s.state()['tcp']
    stages = []
    r.stage_report = stages.append
    def correction(*args, **kwargs):
        state = r.state(motion=True, capture_height=False)
        return dict(skipped=False, captured_state=state,
                    target_xyz=[.8, .1, 50.], applied_yaw_deg=1.75)
    r.correct_secondary_fixture = correction
    original = r.request
    rejected = []
    def request(action, **options):
        if action == 'lua-phase' and any(p['action'] == 3 for p in options['points']):
            rejected.append(options)
            s.tcp[0] += .1013  # Drift rejected before the placement GO.
            raise ProductionPlanStale('TCP moved during production preflight; acquire again')
        return original(action, **options)
    r.request = request
    with pytest.raises(ValueError, match='Returned to initial vision position'):
        r.full_cycle()
    assert len(rejected) == 1  # Never replay seating with stale alignment.
    assert r.placement_plan_rejected and r.recovered_home and r.pcb_may_be_held
    assert r.vision_stage is None  # This is not a failed camera exposure.
    assert s.state()['tcp'] == pytest.approx(home)
    phases = [d for a, d in calls if a == 'lua-phase']
    assert len(phases) == 3  # Pickup/carry, completed correction, reviewed home.
    assert phases[1]['points'][0]['pose'][0] == pytest.approx(.8)
    assert all(p['action'] != 3 for phase in phases for p in phase['points'])
    assert all(p['action'] == 0 for p in phases[-1]['points'])
    assert active[0] and s.stops == 0 and all(a != 'lua-end' for a, _ in calls)
    assert any('Recovery planning stability' in stage for stage in stages)


@pytest.mark.parametrize('failure', ['untyped', 'uncertain', 'cancelled', 'never_stable'])
def test_placement_recovery_never_guesses_motion_acceptance_or_ignores_cancel(monkeypatch, failure):
    from pcbvision.robot_link_client import ProductionPlanStale
    r, s, calls, active = stress_scene(monkeypatch)
    r.prepare()
    original = r.request
    def request(action, **options):
        if action == 'lua-phase' and any(p['action'] == 3 for p in options['points']):
            if failure == 'untyped':
                raise ValueError('TCP moved during production preflight; acquire again')
            if failure == 'uncertain':
                r.motion_in_flight = True
                raise TimeoutError('Placement GO response lost')
            if failure == 'cancelled':
                r.cancel.set()
            if failure == 'never_stable':
                base = s.state
                def drifting():
                    s.tcp[0] += .03
                    return base()
                s.state = drifting
            raise ProductionPlanStale('Placement not sent')
        return original(action, **options)
    r.request = request
    with pytest.raises((ValueError, RuntimeError, TimeoutError)):
        r.full_cycle()
    assert not r.recovered_home and r.pcb_may_be_held
    assert sum(a == 'lua-phase' for a, _ in calls) == 1  # Only pickup/carry.
    if failure in ('untyped', 'cancelled'):
        assert calls[-1][0] == 'lua-end' and not active[0] and s.stops == 0
    else:
        assert s.stops == 1
    assert all(p['action'] != 3 for a, d in calls if a == 'lua-phase' for p in d['points'])
