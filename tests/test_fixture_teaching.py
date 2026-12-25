"""No-hardware fixture-teaching tests: geometry, operation order, failures."""
import copy
import threading
import numpy as np
import pytest
from pcbvision.fixture_teaching import FixtureTeachingRunner, validate_teaching
from pcbvision.backtracking import build_placement_checkpoint
from pcbvision.controller_settings import settings
from test_backtracking import Scene, make_offset, secondary_baseline


def setup_scene(monkeypatch):
    s = Scene()
    secondary_baseline(s)  # supplies an outline for baseline validation
    s.context['pickup_offset'] = make_offset(s)
    s.context['reference'] = object()
    s.context['recipe'] = {'probe_anchors': [1, 2]}
    s.context['cycle_settings'] = {'lua': settings({'vacuum': {'enabled': True, 'ignore_confirmation': True}})}
    def height(z):
        state = s.state()
        state.update(plane_xyz=[0., 0., z], tcp=[0., 0., z, 0., 0., s.yaw])
        return build_placement_checkpoint(s.context, state)
    s.context['fixture_auto_calibration'] = dict(seated=height(70.), checkpoint=height(85.), speed_percent=3.)
    old_state = s.state
    def state():
        v = old_state()
        v['camera_motion_capabilities'].append('controller_lua_v1')
        return v
    s.state = state
    # Destination is 30 mm above pickup's calibrated absolute Z. The simulated
    # board-to-camera geometry remains equal, as when the fixture is elevated.
    s.tcp[2] = 80.
    s.point += [2., -1.]
    frames = []
    def detector(frame, *args, **kw):
        frames.append(bool(kw.get('partial')))
        result = s.image()
        x, y = result['center_px']
        result['matrix'] = [[40., 0., float(x)], [0., 40., float(y)]]
        return result
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', detector)
    r = FixtureTeachingRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    calls = []
    def dispatch(cfg, points=None, **kwargs):
        r.check_cancel()
        calls.append(copy.deepcopy(points))
        if points:
            s.tcp[:] = points[-1]['pose'][:3]
            s.yaw = points[-1]['pose'][5]
        return s.state()
    r.dispatch = dispatch
    return r, s, calls, frames


def test_auto_fixture_uses_current_capture_z_then_contact_vacuum_lift(monkeypatch):
    r,s,calls,frames = setup_scene(monkeypatch)
    planar = copy.deepcopy(s.planar)
    output = r.run_fixture_teaching()
    assert calls[0] is None  # empty preload before image planning
    assert len(calls) == 2
    points = calls[1]
    assert [p['action'] for p in points] == [0, 1, 2]
    assert [p['blend'] for p in points] == [-1, -1, -1]
    assert [p['pose'][2] for p in points] == [80., 70., 85.]
    assert all(p['speed']==3. for p in points)
    np.testing.assert_allclose(points[0]['pose'][:2], points[1]['pose'][:2])
    np.testing.assert_allclose(points[1]['pose'][:2], points[2]['pose'][:2])
    np.testing.assert_allclose(points[0]['pose'][3:], points[2]['pose'][3:])
    assert frames == [False, True]  # one primary, one lifted partial baseline
    assert output['secondary_vision']['capture_z_mm'] == 85.
    assert output['placement_checkpoint']['tcp_base'] == output['secondary_vision']['capture_tcp_base']
    assert output['teaching_record']['seated_target_plane_xyz'][2] == 70.
    assert s.planar == planar and s.stops == 0 and not s.commands
    # The normal combined button still enforces pickup's calibrated Z.
    with pytest.raises(ValueError, match='capture height'):
        r.align_and_apply_pickup_offset(s.context['pickup_offset'], plan_only=True)
    with pytest.raises(ValueError, match='fixture teaching planner'):
        r.align_and_apply_pickup_offset(s.context['pickup_offset'], capture_height=False)


@pytest.mark.parametrize('fault', ['disabled', 'stale', 'wrong_side', 'too_far', 'missing', 'running'])
def test_invalid_setup_never_preloads_or_moves(monkeypatch, fault):
    r,s,calls,_ = setup_scene(monkeypatch)
    cfg = s.context['fixture_auto_calibration']
    if fault=='disabled':s.context['cycle_settings']['lua']['vacuum']['enabled']=False
    if fault=='stale':cfg['seated']['tool_signature']='other-tool'
    if fault=='wrong_side':cfg['checkpoint']['plane_xyz'][2]=60.
    if fault=='too_far':cfg['checkpoint']['plane_xyz'][2]=200.
    if fault=='missing':cfg['seated']=None
    if fault=='running':
        original=s.state
        s.state=lambda:dict(original(), production={'owner':'another-cycle'})
    with pytest.raises(ValueError):r.run_fixture_teaching()
    assert calls == [] and s.stops == 0


def test_bad_scale_cancels_before_any_motion(monkeypatch):
    r,s,calls,_ = setup_scene(monkeypatch)
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                        lambda *a,**kw:dict(s.image(), scale_px_per_mm=50.))
    with pytest.raises(ValueError, match='scale differs'):r.run_fixture_teaching()
    assert calls == [None] and s.stops == 0


def test_cancel_after_preload_sends_no_motion(monkeypatch):
    r,s,calls,_ = setup_scene(monkeypatch)
    dispatch=r.dispatch
    def cancel(*args,**kwargs):
        value=dispatch(*args,**kwargs);r.cancel.set();return value
    r.dispatch=cancel
    with pytest.raises(ValueError,match='cancelled'):r.run_fixture_teaching()
    assert calls==[None]


def test_failed_secondary_detection_returns_no_teaching_result(monkeypatch):
    r,s,calls,_ = setup_scene(monkeypatch)
    def fail():raise ValueError('No secondary features')
    r.record_secondary_baseline=fail
    with pytest.raises(ValueError,match='No secondary features'):r.run_fixture_teaching()
    assert len(calls)==2 and s.tcp[2]==85.
