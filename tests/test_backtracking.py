"""Independent fixed-PCB/moving-camera model tests; no robot or camera is opened."""
import copy
import threading

import numpy as np
import pytest

from pcbvision.backtracking import (AlignmentRunner, correction, rotation, validate_state,
                                    build_pickup_offset)
from pcbvision.robot_link_client import MotionNotAccepted


class Scene:
    """Pinhole-like affine camera attached to a yawing TCP, including mirroring."""
    def __init__(self, mirrored=True):
        self.C = np.array([[40., 3.], [2., -38. if mirrored else 38.]])
        self.pivot = np.array([810., 470.])  # TCP axis is NOT the image center
        self.tcp = np.array([0., 0., 50.])
        self.yaw = 17.
        self.ref = 17.
        self.point = np.array([3., -2.])
        self.board_angle = 32.
        self.commands = []
        self.stops = 0
        self.ticks = 0
        self.t = 0.
        self.route_motion_id = 1
        self.j = -rotation(self.ref) @ np.linalg.inv(self.C)
        # A stationary fiducial orbit independently determines the yaw basis.
        v = rotation(-self.ref) @ np.array([4., 5.])
        self.B = self.C @ np.column_stack([v, -rotation(90) @ v])
        self.planar = dict(schema=3, method='opencv-12pose-xy-yaw-undistorted', plane_signature='plane',
            calibration=dict(translation=dict(matrix=np.column_stack([self.j, [1., 2.]]).tolist()),
                rotation_orbit_basis_px=self.B.tolist(), rotation_center_px=self.pivot.tolist(),
                reference_yaw_deg=self.ref, calibration_z_mm=50.),
            samples=[dict(capture_kind='xy' if i < 9 else 'yaw',
                          robot_xy_mm=[0., 0.] if i in (0, 9, 10, 11) else [float(i), 0.],
                          robot_z_mm=50., tcp_rpy_deg=[0., 0., 17.]) for i in range(12)])
        pose = self.image()
        self.template = dict(schema=1, fingerprint='geometry', center_px=pose['center_px'].tolist(),
                             angle_deg=pose['angle_deg'], scale_px_per_mm=40., capture_z_mm=50.,
                             tool_signature='tool', plane_signature='plane', workflow='vision-first', template_id='template-1',
                             capture_xyz=[0., 0., 50.], capture_yaw_deg=17., capture_tcp_base=[0.,0.,50.,0.,0.,17.])
        self.context = dict(planar=self.planar, template=self.template, fingerprint='geometry',
                            board=None, intrinsics=None, reference=None, recipe=None)

    def image(self):
        center = self.pivot + self.C @ rotation(-self.yaw) @ (self.point-self.tcp[:2])
        direction = self.C @ rotation(self.board_angle-self.yaw) @ [1., 0.]
        return dict(center_px=center, angle_deg=float(np.degrees(np.arctan2(*direction[::-1]))), scale_px_per_mm=40.)

    def state(self):
        self.ticks += 1
        return dict(token='session', tool_signature='tool', fresh=True, safe=True, real_robot=True,
                    camera_motion_capabilities=['coordinated_xy_yaw', 'motion_outcomes', 'planar_yaw_pivot_return', 'single_nozzle_offset', 'camera_orientation_alignment', 'blended_transport_route'],
                    camera_motion=dict(id=self.route_motion_id, status='completed', kind='blended_route'),
                    capture_ready=True, motion_ready=True, stopped=True, controller_stopped=True,
                    plane_signature='plane',
                    plane_xyz=self.tcp.tolist(), tcp_rpy=[0., 0., self.yaw],
                    tcp=[*self.tcp, 0., 0., self.yaw],
                    plane=dict(origin=[0., 0., 0.], basis=np.eye(3).tolist()),
                    feedback_time=self.ticks, linear_travel_limit_mm=5., rotation_travel_limit_deg=6.)

    def move_relative(self, state, dx, dy, dz=0., **kwargs):
        kwargs.setdefault('yaw_delta_deg', 0.)
        kwargs['dz_mm'] = dz
        self.commands.append((dx, dy, kwargs))
        self.tcp[:2] += [dx, dy]
        self.tcp[2] += dz
        self.yaw += kwargs['yaw_delta_deg']
        return {'accepted': True}

    def move_to_plane(self, state, xyz, rpy):
        self.tcp[:] = xyz
        self.yaw = float(rpy[2])
        self.commands.append(('pickup', list(xyz), list(rpy)))
        return {'accepted': True, 'motion_id': 1}

    def align_orientation(self, state, rpy):
        self.yaw = float(rpy[2])
        self.commands.append(('orient', list(rpy)))
        return {'accepted': True, 'motion_id': 1}

    def move_blended_route(self, state, poses, speed_percent, blend_radius_mm=10.):
        self.route_motion_id += 1
        pose = poses[-1]
        self.tcp[:] = pose[:3]
        self.yaw = float(pose[5])
        self.commands.append(('route', poses, speed_percent, blend_radius_mm))
        return {'accepted': True, 'motion_id': self.route_motion_id}

    def stop(self): self.stops += 1
    def sleep(self, delay): self.t += delay
    def clock(self): return self.t

    def runner(self, monkeypatch, **kwargs):
        monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', lambda frame, *args, **kwargs: frame)
        return AlignmentRunner(self.context, self, self.image, clock=self.clock, pause=self.sleep, **kwargs)


def placement_checkpoint(scene):
    from pcbvision.backtracking import build_placement_checkpoint
    return build_placement_checkpoint(scene.context, scene.state())


def secondary_baseline(scene):
    """Construct the image/TCP transform recorded with a board seated in fixture."""
    from types import SimpleNamespace
    scene.context['board'] = SimpleNamespace(outline=[np.array(
        [[-5., -5.], [5., -5.], [5., 5.], [-5., 5.], [-5., -5.]])])
    pose = scene.image()
    x, y = pose['center_px']
    matrix = [[40., 0., float(x)], [0., 40., float(y)]]
    return dict(schema=1, workflow='fixture-relative-to-tcp', baseline_id='fixture-1',
                fingerprint=scene.context['fingerprint'], plane_signature='plane',
                tool_signature='tool', center_px=[float(x), float(y)],
                angle_deg=pose['angle_deg'], matrix=matrix, scale_px_per_mm=40.,
                capture_xyz=[0., 0., 50.], capture_yaw_deg=17.,
                capture_tcp_base=[0., 0., 50., 0., 0., 17.], capture_z_mm=50., diagnostics={})


def test_secondary_fixture_baseline_captures_partial_view_without_motion(monkeypatch):
    scene = Scene()
    pose = secondary_baseline(scene)
    # The detector result is a partial SIFT view; capture mode must request the
    # lower spatial coverage threshold while retaining the same pose contract.
    seen = []
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                        lambda frame, *args, **kwargs: (seen.append(kwargs['partial']) or pose))
    runner = AlignmentRunner(scene.context, scene, lambda: object(), clock=scene.clock, pause=scene.sleep)
    saved, result = runner.record_secondary_baseline()
    assert seen == [True]
    assert saved['capture_xyz'] == [0., 0., 50.]
    assert saved['capture_yaw_deg'] == pytest.approx(17.)
    assert result is pose
    assert not scene.commands and scene.stops == 0


def test_cycle_z_touch_and_ascent_are_relative_workpiece_moves(monkeypatch):
    scene = Scene()
    runner = scene.runner(monkeypatch)
    down = runner.move_relative_z(-12.)
    assert down['commands'] == 3  # Each request stays within Studio's 5 mm travel cap.
    assert scene.tcp[2] == pytest.approx(38.)
    assert all(entry[2]['coordinate_frame'] == 'workpiece' for entry in scene.commands)
    assert sum(entry[2]['dz_mm'] for entry in scene.commands) == pytest.approx(-12.)
    runner.move_relative_z(12.)
    assert scene.tcp[2] == pytest.approx(50.)
    assert sum(entry[2]['dz_mm'] for entry in scene.commands) == pytest.approx(0.)
    assert all(abs(entry[2]['dz_mm']) <= 5. for entry in scene.commands)


@pytest.mark.parametrize('delta', [-4., 4.])
@pytest.mark.parametrize('tracking_xy', [(0., 0.), (-.0917, .0597), (.24, 0.)])
def test_cycle_z_move_accepts_measured_progress_before_endpoint(delta, tracking_xy):
    s = Scene()
    original_state = s.state
    target_z = [None]

    def move(state, dx, dy, dz, **kwargs):
        target_z[0] = s.tcp[2] + dz
        s.commands.append(dz)
        return dict(accepted=True, motion_id=1)

    def state():
        if target_z[0] is not None:
            s.tcp[2] += np.clip(target_z[0]-s.tcp[2], -.4, .4)
            # Replay the reported ascent deviation only during travel. The
            # stationary endpoint must still meet the original 0.1 mm limit.
            s.tcp[:2] = tracking_xy if abs(s.tcp[2]-target_z[0]) > 1e-6 else (0., 0.)
        result = original_state()
        if target_z[0] is not None and abs(s.tcp[2]-target_z[0]) > 1e-6:
            result.update(capture_ready=False, motion_ready=False, controller_stopped=False,
                          camera_motion=dict(id=1, status='pending'))
        return result

    s.move_relative, s.state = move, state
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    runner.move_relative_z(delta)
    assert s.tcp[2] == pytest.approx(50.+delta)
    assert s.commands == [delta] and s.stops == 0


@pytest.mark.parametrize('endpoint_error', [(-.0917, .0597, 0.), (0., 0., .11)])
def test_cycle_z_completed_endpoint_still_requires_point_one_mm(endpoint_error):
    s = Scene()
    original_move = s.move_relative

    def move(*args, **kwargs):
        original_move(*args, **kwargs)
        s.tcp += endpoint_error
        return dict(accepted=True, motion_id=1)

    s.move_relative = move
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    # The first bounded segment fails; no second segment or transport is sent.
    with pytest.raises(ValueError, match='Relative Z endpoint outside tolerance:.*limit 0.1000 mm'):
        runner.move_relative_z(-8.)
    assert len(s.commands) == 1 and s.stops == 1
    assert s.t == 0.  # A matching completed endpoint must not time out for 45 s.


@pytest.mark.parametrize('failure', ['z_overshoot', 'xy', 'yaw', 'stale', 'unsafe', 'cancel'])
def test_cycle_z_move_stops_on_path_or_feedback_failure(failure):
    s = Scene()
    original_state = s.state
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)

    def state():
        if s.commands:
            if failure == 'z_overshoot':
                s.tcp[2] = 44.  # command ends at Z=46
            elif failure == 'xy':
                s.tcp[0] = .251
            elif failure == 'yaw':
                s.yaw += .3
            elif failure == 'cancel':
                runner.cancel.set()
        result = original_state()
        if s.commands and failure in ('stale', 'unsafe'):
            result['fresh' if failure == 'stale' else 'safe'] = False
        return result

    s.state = state
    with pytest.raises(ValueError) as error:
        runner.move_relative_z(-4.)
    if failure in ('xy', 'yaw'):
        text = str(error.value)
        assert 'ΔX=' in text and 'ΔY=' in text and 'Δyaw=' in text
        assert 'tracking limit 0.2500 mm' in text and 'limit ±0.1500°' in text
        assert 'Z start=' in text and 'target=' in text
    assert len(s.commands) == 1 and s.stops == 1


def test_cycle_does_not_send_stop_when_studio_explicitly_rejects_z_move():
    scene = Scene()
    runner = AlignmentRunner(scene.context, scene, scene.image,
                             clock=scene.clock, pause=scene.sleep)
    scene.move_relative = lambda *args, **kwargs: (_ for _ in ()).throw(
        MotionNotAccepted('FR3 Studio did not accept the relative move'))
    with pytest.raises(MotionNotAccepted, match='did not accept'):
        runner.move_relative_z(-8.)
    # An explicit refusal proves no command was queued. A Stop here would
    # unnecessarily disarm Cartesian motion after a completed prior stage.
    assert scene.stops == 0


def test_readiness_error_names_unfocused_camera_permission():
    scene = Scene()
    state = scene.state()
    state.update(motion_ready=False, cartesian_enabled=True, axes_verified=True,
                 camera_focus_authorized=False)
    with pytest.raises(ValueError, match='allow reviewed camera motion while FR3 Studio is unfocused'):
        validate_state(state, scene.planar, motion=True)


def test_readiness_error_reports_studio_command_ownership():
    scene = Scene()
    state = dict(scene.state(), capture_ready=False,
                 capture_blockers=['wait for the current Studio command to finish'])
    with pytest.raises(ValueError, match='current Studio command'):
        validate_state(state, scene.planar, motion=True)


def test_cycle_aligns_plane_orientation_before_returning_to_calibrated_vision_pose():
    scene = Scene()
    scene.tcp[:] = [5., 0., 50.]
    scene.yaw = 20.
    runner = AlignmentRunner(scene.context, scene, lambda: None,
                             clock=scene.clock, pause=scene.sleep)
    result = runner.align_and_return_to_vision()
    assert scene.commands[0][0] == 'orient'
    assert scene.commands[1][0] == 'pickup'
    assert scene.tcp.tolist() == [0., 0., 50.]
    assert scene.yaw == pytest.approx(17.)
    assert result['pivot_xyz'] == [0., 0., 50.]


def test_cycle_transport_uses_blended_base_route_then_secondary_fixture_check(monkeypatch):
    scene = Scene()
    stages = []
    baseline = secondary_baseline(scene)
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                        lambda frame, *args, **kwargs: frame)
    runner = AlignmentRunner(scene.context, scene, scene.image,
                             clock=scene.clock, pause=scene.sleep, stage_report=stages.append)
    route = [[10., 0., 50., 0., 0., 17.]]
    result = runner.transport_to_fixture(baseline, route, 4., placement_checkpoint=placement_checkpoint(scene))
    route_call = next(command for command in scene.commands if command[0] == 'route')
    assert route_call[1][0] == route[0]
    assert route_call[1][-1][:3] == [0., 0., 50.]
    assert route_call[2:] == (4., 10.)
    assert result['skipped'] and result['post_checked'] is False
    assert scene.stops == 0
    assert stages == [
        'Blended transport: validating route and fixture approach',
        'Blended transport: moving to fixture approach',
        'Blended transport: completed; stationary fixture endpoint verified',
        'Secondary fixture correction: capturing, measuring and correcting',
        'Secondary vision timing: capture/feedback 0.000 s, registration 0.000 s, final feedback 0.000 s',
        'Secondary fixture correction: completed',
    ]


def test_transport_exact_endpoint_is_checkpoint_not_vision_baseline():
    s = Scene()
    baseline = secondary_baseline(s)
    baseline_before = copy.deepcopy(baseline)
    checkpoint = placement_checkpoint(s)
    checkpoint['tcp_base'] = [2., -1., 55., 0., 0., 19.]
    checkpoint['plane_xyz'] = [2., -1., 55.]
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    seen = []

    def correct(saved):
        # Only after route completion, call precisely the standalone algorithm
        # with its original image/fixture baseline, at the taught checkpoint Z.
        seen.append(s.state())
        assert saved is baseline
        assert s.tcp.tolist() == checkpoint['tcp_base'][:3]
        assert s.yaw == 19.
        return 'corrected'

    runner.correct_secondary_fixture = correct
    route = [[10., 0., 52., 0., 0., 18.]]
    result = runner.transport_to_fixture(baseline, route, 4., placement_checkpoint=checkpoint)
    assert result == 'corrected' and len(seen) == 1
    assert s.commands[0][1] == route + [checkpoint['tcp_base']]
    assert baseline == baseline_before


@pytest.mark.parametrize('change', ['missing', 'fingerprint', 'plane_signature', 'tool_signature'])
def test_transport_refuses_missing_or_stale_checkpoint_without_motion(change):
    s = Scene()
    baseline = secondary_baseline(s)
    checkpoint = placement_checkpoint(s)
    if change == 'missing':
        checkpoint = None
    else:
        checkpoint[change] = 'changed'
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='[Pp]lacement checkpoint'):
        runner.transport_to_fixture(baseline, [], 4., placement_checkpoint=checkpoint)
    assert not s.commands and s.stops == 0


@pytest.mark.parametrize('field,value', [('fresh', False), ('safe', False), ('controller_stopped', False),
                                        ('capture_ready', False), ('tool_signature', 'other'),
                                        ('plane_signature', 'other')])
def test_placement_checkpoint_teaching_requires_stationary_verified_feedback(field, value):
    from pcbvision.backtracking import build_placement_checkpoint
    s = Scene()
    with pytest.raises(ValueError):
        build_placement_checkpoint(s.context, dict(s.state(), **{field: value}))
    assert not s.commands


@pytest.mark.parametrize('limit,ok', [(100., False), (249., False), (250., True), (400., True)])
def test_transport_profile_limit_covers_start_via_and_fixture_segments(limit, ok):
    s = Scene()
    baseline = secondary_baseline(s)
    baseline['capture_xyz'][0] = 750.
    baseline['capture_tcp_base'][0] = 750.
    checkpoint = placement_checkpoint(s)
    checkpoint['tcp_base'][0] = checkpoint['plane_xyz'][0] = 750.
    original = s.state
    def state():
        result = original()
        result['camera_motion_capabilities'].append('configurable_transport_limit')
        return result
    s.state = state
    send = s.move_blended_route
    limits = []
    def move(state, poses, speed, blend_radius_mm=10., **kwargs):
        limits.append(kwargs.get('segment_limit_mm', 100.))
        return send(state, poses, speed, blend_radius_mm)
    s.move_blended_route = move
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    corrected = []
    runner.correct_secondary_fixture = lambda baseline: corrected.append(True) or 'corrected'
    route = [[250., 0., 50., 0., 0., 17.], [500., 0., 50., 0., 0., 17.]]
    if ok:
        assert runner.transport_to_fixture(baseline, route, 4., segment_limit_mm=limit,
                                           placement_checkpoint=checkpoint) == 'corrected'
        assert limits == [limit] and corrected == [True]
    else:
        with pytest.raises(ValueError, match='Transport segment'):
            runner.transport_to_fixture(baseline, route, 4., segment_limit_mm=limit,
                                        placement_checkpoint=checkpoint)
        assert not s.commands and not corrected
    assert s.stops == 0


@pytest.mark.parametrize('limit', [0., 1001., float('inf'), float('nan')])
def test_invalid_transport_limit_never_dispatches(limit):
    s = Scene(); baseline = secondary_baseline(s)
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='Transport segment'):
        runner.transport_to_fixture(baseline, [], 4., segment_limit_mm=limit,
                                    placement_checkpoint=placement_checkpoint(s))
    assert not s.commands and s.stops == 0


def test_custom_transport_limit_requires_updated_studio():
    s = Scene(); baseline = secondary_baseline(s)
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='Restart FR3 Studio'):
        runner.transport_to_fixture(baseline, [], 4., segment_limit_mm=300.,
                                    placement_checkpoint=placement_checkpoint(s))
    assert not s.commands and s.stops == 0


@pytest.mark.parametrize('mirrored', [False, True])
def test_secondary_correction_composes_carried_board_pose_inverts_relative_transform(monkeypatch, mirrored):
    scene = Scene(mirrored)
    baseline = secondary_baseline(scene)
    # E_fixture is the board pose relative to the TCP at the taught fixture.
    fixture = np.eye(3)
    fixture[:2, :2] = rotation(baseline['capture_yaw_deg'])
    fixture[:2, 2] = baseline['capture_xyz'][:2]
    e_fixture = np.eye(3)
    e_fixture[:2, :2] = rotation(scene.board_angle - scene.yaw)
    e_fixture[:2, 2] = rotation(-scene.yaw) @ scene.point

    # Model a small board slip while it is carried by a displaced TCP. The
    # desired robot pose is T_fixture * E_fixture * inverse(E_current).
    current = np.eye(3)
    current[:2, :2] = rotation(20.)
    current[:2, 2] = [4., -3.]
    slip = np.eye(3)
    slip[:2, :2] = rotation(2.)
    slip[:2, 2] = [.5, -.3]
    e_current = e_fixture @ slip
    board_current = current @ e_current
    scene.tcp[:] = [*current[:2, 2], 50.]
    scene.yaw = 20.
    current_state = scene.state
    scene.state = lambda: {**current_state(), 'linear_travel_limit_mm': 10.}
    scene.point = board_current[:2, 2]
    scene.board_angle = scene.yaw + np.degrees(np.arctan2(e_current[1, 0], e_current[0, 0]))
    expected = fixture @ e_fixture @ np.linalg.inv(e_current)
    observed = scene.image()
    x, y = observed['center_px']
    observed['matrix'] = [[40., 0., float(x)], [0., 40., float(y)]]
    observed['diagnostics'] = {'sift_inliers': 24}
    partial_modes = []
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                        lambda frame, *args, **kwargs: (partial_modes.append(kwargs['partial']) or frame))
    runner = AlignmentRunner(scene.context, scene, lambda: observed,
                             clock=scene.clock, pause=scene.sleep)
    result = runner.correct_secondary_fixture(baseline)
    target = np.eye(3)
    target[:2, :2] = rotation(result['target_yaw_deg'])
    target[:2, 2] = result['target_xyz'][:2]
    np.testing.assert_allclose(target, expected, atol=1e-8)
    assert partial_modes == [True]
    assert len(scene.commands) == 1 and scene.stops == 0
    assert scene.commands[0][2]['coordinate_frame'] == 'workpiece'
    assert scene.commands[0][2]['expected_z_mm'] == 50.
    assert result['held_z_mm'] == 50. and result['post_checked'] is False


@pytest.mark.parametrize('failure', ['fingerprint', 'plane', 'tool', 'scale', 'distance', 'old_studio', 'moved'])
def test_secondary_correction_rejects_stale_or_unbounded_input_before_move(monkeypatch, failure):
    scene = Scene()
    baseline = secondary_baseline(scene)
    if failure == 'fingerprint': baseline['fingerprint'] = 'stale'
    if failure == 'plane': baseline['plane_signature'] = 'stale'
    if failure == 'tool': baseline['tool_signature'] = 'stale'
    if failure == 'distance': scene.point += [15., 0.]
    if failure == 'old_studio':
        scene.state = lambda: {**Scene.state(scene), 'camera_motion_capabilities': []}
    if failure == 'moved':
        def moved_detector(frame, *args, **kwargs):
            scene.tcp[0] += .2
            return frame
        monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', moved_detector)
    else:
        observed = scene.image()
        x, y = observed['center_px']
        observed['matrix'] = [[40., 0., float(x)], [0., 40., float(y)]]
        observed['diagnostics'] = {}
        if failure == 'scale': observed['scale_px_per_mm'] = 45.
        monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                            lambda frame, *args, **kwargs: observed)
    runner = AlignmentRunner(scene.context, scene, lambda: scene.image() if failure == 'moved' else observed,
                             clock=scene.clock, pause=scene.sleep)
    with pytest.raises(ValueError):
        runner.correct_secondary_fixture(baseline)
    assert not scene.commands and scene.stops == 0


def test_secondary_retains_fine_detector_when_primary_ocr_recipe_exists(monkeypatch):
    scene = Scene()
    scene.context['primary_registration'] = {'schema': 'pcbvision.silkscreen.v1'}
    observed = scene.image()
    modes = []
    monkeypatch.setattr('pcbvision.silkscreen.estimate_silkscreen_pose',
                        lambda *a, **kw: pytest.fail('Primary coarse OCR must not replace fine secondary detection'))
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose',
                        lambda *a, **kw: modes.append(kw['partial']) or observed)
    runner = AlignmentRunner(scene.context, scene, lambda: observed,
                             clock=scene.clock, pause=scene.sleep)
    result, _ = runner.observe(partial=True)
    assert result is observed and modes == [True]


@pytest.mark.parametrize('mirrored', [False, True])
@pytest.mark.parametrize('angle', [-19., 19.])
def test_combined_correction_uses_tcp_pivot_and_affine_angle_not_image_center(mirrored, angle):
    s = Scene(mirrored)
    # Transform the whole PCB in world space while holding the camera still.
    s.point = rotation(angle) @ s.point + [8., -7.]
    s.board_angle += angle
    delta = correction(s.planar, s.template, s.image(), s.yaw)
    assert delta['yaw_deg'] == pytest.approx(angle)
    s.yaw += delta['yaw_deg']
    s.tcp[:2] += delta['xy_mm']
    np.testing.assert_allclose(s.image()['center_px'], s.template['center_px'], atol=1e-8)
    assert s.image()['angle_deg'] == pytest.approx(s.template['angle_deg'])


@pytest.mark.parametrize('mirrored', [True, False])
def test_closed_loop_coordinates_xy_yaw_reimages_and_verifies(monkeypatch, mirrored):
    s = Scene(mirrored)
    angle = -18.
    s.point = rotation(angle) @ s.point + [12., -8.]
    s.board_angle += angle
    result = s.runner(monkeypatch).align()
    assert result['center_error_mm'] < .001
    assert result['angle_error_deg'] < .001
    assert len(s.commands) >= 3
    assert s.tcp[2] == 50.
    assert s.stops == 0
    for dx, dy, kw in s.commands:
        assert np.hypot(dx, dy) <= 5.00001
        assert abs(kw['yaw_delta_deg']) <= 6.
        assert kw['expected_z_mm'] == 50.
        assert kw['require_capture_pose']
    assert s.commands[0][2]['yaw_delta_deg'] != 0
    assert np.hypot(*s.commands[0][:2]) > .05


@pytest.mark.parametrize('failure', ['z', 'plane', 'tool', 'stale', 'range_xy', 'range_yaw', 'fingerprint'])
def test_wrong_context_or_out_of_range_sends_no_motion(monkeypatch, failure):
    s = Scene()
    if failure == 'z': s.tcp[2] = 51.
    if failure == 'plane': s.planar['plane_signature'] = 'different'
    if failure == 'tool': s.template['tool_signature'] = 'different'
    if failure == 'fingerprint': s.template['fingerprint'] = 'different'
    if failure == 'range_xy': s.point += [21., 0.]
    if failure == 'range_yaw': s.board_angle += 21.
    if failure == 'stale':
        state = s.state
        s.state = lambda: {**state(), 'fresh': False}
    with pytest.raises(ValueError): s.runner(monkeypatch).align()
    assert s.commands == []


def test_capture_motion_rejected_and_ambiguous_move_timeout_requests_stop(monkeypatch):
    s = Scene()
    runner = s.runner(monkeypatch)
    def moving_capture():
        frame = s.image(); s.tcp[0] += 1.; return frame
    runner.capture = moving_capture
    with pytest.raises(ValueError, match='during camera exposure'): runner.align()
    assert not s.commands
    s = Scene(); s.point += [4., 0.]
    def timeout(*args, **kwargs): raise TimeoutError('reply lost')
    s.move_relative = timeout
    with pytest.raises(TimeoutError): s.runner(monkeypatch).align()
    assert s.stops == 1


def test_stationary_old_feedback_never_counts_as_completed(monkeypatch):
    s = Scene(); s.point += [4., 0.]
    original = s.state
    s.state = lambda: {**original(), 'feedback_time': 1.}
    with pytest.raises(ValueError, match='45 seconds'): s.runner(monkeypatch).align()
    assert len(s.commands) == 1
    assert s.stops == 1


@pytest.mark.parametrize('kind', ['correction', 'pivot'])
def test_matching_completion_hands_off_on_first_fresh_endpoint(kind):
    s = Scene()
    before = s.state()
    endpoint = dict(before, feedback_time=before['feedback_time']+1,
                    camera_motion=dict(id=7, status='completed',
                                       feedback_time=before['feedback_time']+1))
    reads = []
    if kind == 'pivot':
        s.tcp[0] = 4.
        before.update(plane_xyz=s.tcp.tolist(), tcp=[*s.tcp, 0., 0., s.yaw])
        sent = []
        s.move_to_plane = lambda *args: sent.append(True) or dict(accepted=True, motion_id=7)
        s.state = lambda: (reads.append(True) or endpoint) if sent else before
    else:
        s.state = lambda: reads.append(True) or endpoint
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    runner.token, runner.tool = before['token'], before['tool_signature']
    runner.motion_in_flight = True
    if kind == 'pivot':
        runner.return_to_yaw_pivot()
    else:
        runner.wait_move(before, np.array([0., 0., 50.]), s.yaw, 7, settle=False)
    assert len(reads) == 1
    assert s.t == 0.  # no pre-poll sleep or extra stable-sample delay
    assert not runner.motion_in_flight


@pytest.mark.parametrize('failure', ['pending', 'wrong_id', 'old_feedback', 'old_completion',
                                     'future_completion', 'moving', 'busy', 'position', 'yaw'])
def test_completion_wait_does_not_accept_invalid_endpoint(failure):
    s = Scene()
    before = s.state()
    valid = dict(before, feedback_time=2., camera_motion=dict(id=7, status='completed', feedback_time=2.))
    invalid = copy.deepcopy(valid)
    if failure == 'pending': invalid['camera_motion']['status'] = 'pending'
    if failure == 'wrong_id': invalid['camera_motion']['id'] = 8
    if failure == 'old_feedback': invalid['feedback_time'] = 1.
    if failure == 'old_completion': invalid['camera_motion']['feedback_time'] = 1.
    if failure == 'future_completion': invalid['camera_motion']['feedback_time'] = 3.
    if failure == 'moving': invalid['controller_stopped'] = False
    if failure == 'busy': invalid.update(capture_ready=False, motion_ready=False)
    if failure == 'position': invalid['plane_xyz'] = [1., 0., 50.]
    if failure == 'yaw': invalid['tcp_rpy'] = [0., 0., s.yaw+1.]
    reads = []
    s.state = lambda: reads.append(True) or (invalid if len(reads) <= 4 else valid)
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    runner.token, runner.tool = before['token'], before['tool_signature']
    runner.wait_move(before, np.array([0., 0., 50.]), s.yaw, 7, settle=False)
    assert len(reads) == 5
    assert s.t == pytest.approx(.6)


def test_cancel_while_inflight_stops_and_never_sends_next_command(monkeypatch):
    s = Scene(); s.point += [8., 0.]
    event = threading.Event()
    original = s.move_relative
    def move(*args, **kwargs):
        response = original(*args, **kwargs)
        event.set()
        return response
    s.move_relative = move
    with pytest.raises(ValueError, match='cancelled'): s.runner(monkeypatch, cancel=event).align()
    assert len(s.commands) == 1 and s.stops == 1


def make_offset(scene, xyz=(-8., 4., 12.), yaw=22.):
    state = scene.state()
    state.update(plane_xyz=list(xyz), tcp=[*xyz, 0., 0., yaw], tcp_rpy=[0., 0., yaw])
    return build_pickup_offset(scene.context['template'], state, 'geometry', scene.planar)


def test_template_records_initial_vision_pose_and_refuses_jog_between_1_and_2(monkeypatch):
    s = Scene()
    runner = s.runner(monkeypatch)
    reference = runner.record_vision_reference()
    template, _ = runner.teach(reference)
    assert template['capture_xyz'] == [0., 0., 50.]
    assert template['workflow'] == 'vision-first' and template['template_id']
    again, _ = s.runner(monkeypatch).teach(reference)
    assert again['template_id'] != template['template_id']
    s.tcp[0] += 1.
    with pytest.raises(ValueError, match='TCP moved'):
        s.runner(monkeypatch).teach(reference)
    with pytest.raises(ValueError, match='initial vision position'):
        s.runner(monkeypatch).record_vision_reference()
    assert not s.commands


@pytest.mark.parametrize('xy', [(-28., 4.), (60., 80.)])
def test_taught_nozzle_offset_uses_one_xy_yaw_command(monkeypatch, xy):
    s = Scene()
    offset = make_offset(s, [*xy, 12.])
    # Alignment may rotate the taught vector; its norm, not individual axes,
    # defines the offset range. Send the entire transform in one command.
    s.yaw += 12.
    result = s.runner(monkeypatch).apply_pickup_offset(offset)
    np.testing.assert_allclose(s.tcp[:2], rotation(12.) @ xy, atol=1e-8)
    assert s.tcp[2] == 50.
    assert result['steps'] == 1 and len(s.commands) == 1
    assert s.commands[0][2]['motion_kind'] == 'taught_nozzle_offset'
    assert s.commands[0][2]['yaw_delta_deg'] == 5.


@pytest.mark.parametrize('xyz,yaw', [([100.1, 0., 12.], 17.), ([0., 0., 12.], 37.1)])
def test_taught_nozzle_offset_rejects_excess_total_distance_or_yaw(xyz, yaw):
    s = Scene()
    with pytest.raises(ValueError, match='100 mm total XY'):
        make_offset(s, xyz, yaw)
    assert not s.commands and s.stops == 0


def test_nozzle_offset_is_absolute_target_minus_immutable_vision_reference():
    s = Scene()
    # Use non-zero reference coordinates to catch subtraction/sign mistakes.
    s.template['capture_xyz'] = [2., -3., 50.]
    s.template['capture_yaw_deg'] = 17.
    offset = make_offset(s, [8., 4., 12.], 22.)
    assert offset['schema'] == 2
    assert offset['dx_mm'] == pytest.approx(6.)
    assert offset['dy_mm'] == pytest.approx(7.)
    assert offset['dz_mm'] == pytest.approx(-38.)
    assert offset['yaw_delta_deg'] == pytest.approx(5.)
    assert offset['from_xyz'] == [2., -3., 50.]
    assert offset['target_xyz'] == [8., 4., 12.]
    again = make_offset(s, [8., 4., 12.], 22.)
    assert again == offset  # repeated target recording must never replace origin


@pytest.mark.parametrize('dx,dy,yaw', [(0., 0., 0.), (-.00056095584, .00031324773, 1.6879e-8),
                                    (.049, 0., .00009)])
def test_subminimum_pickup_offset_never_sends_move_or_stop(monkeypatch, dx, dy, yaw):
    s = Scene()
    offset = make_offset(s, [dx, dy, 12.], 17.+yaw)
    result = s.runner(monkeypatch).apply_pickup_offset(offset)
    assert result['skipped'] and result['steps'] == 0
    assert result['offset_distance_mm'] == pytest.approx(np.hypot(dx, dy))
    assert not s.commands and s.stops == 0
    np.testing.assert_array_equal(s.tcp, [0., 0., 50.])


@pytest.mark.parametrize('dx,yaw', [(.05, 0.), (0., 1.)])
def test_valid_small_translation_and_yaw_only_offsets_still_move(monkeypatch, dx, yaw):
    s = Scene()
    offset = make_offset(s, [dx, 0., 12.], 17.+yaw)
    result = s.runner(monkeypatch).apply_pickup_offset(offset)
    assert not result.get('skipped') and result['steps'] == 1
    assert len(s.commands) == 1 and s.stops == 0


def test_apply_pickup_offset_uses_workpiece_frame_and_preserves_vision_z(monkeypatch):
    s = Scene()
    s.template['capture_xyz'][2] = 50.08
    offset = make_offset(s)
    result = s.runner(monkeypatch).apply_pickup_offset(offset)
    np.testing.assert_allclose(s.tcp, [-8., 4., 50.])
    assert s.yaw == pytest.approx(22.)
    assert result['steps'] == 1
    assert offset['target_xyz'][2] == 12.  # stored surface Z is NOT sent
    for dx, dy, kw in s.commands:
        assert kw['coordinate_frame'] == 'workpiece'
        assert kw['expected_z_mm'] == 50. and kw.get('dz_mm', 0.) == 0.


@pytest.mark.parametrize('mirrored', [False, True])
@pytest.mark.parametrize('angle', [-19., 19.])
def test_capture_reteach_align_then_apply_offset_follows_displaced_rotated_pcb(monkeypatch, mirrored, angle):
    s = Scene(mirrored)
    reference = s.runner(monkeypatch).record_vision_reference()
    for _ in range(2):
        template, _ = s.runner(monkeypatch).teach(reference)
        s.context['template'] = template
    offset = make_offset(s)
    saved = copy.deepcopy(offset)
    shift = np.array([8., -6.])
    s.point = rotation(angle) @ s.point + shift
    s.board_angle += angle
    s.runner(monkeypatch).align()
    np.testing.assert_allclose(s.tcp[:2], shift, atol=1e-8)
    assert s.yaw == pytest.approx(s.ref+angle)
    s.tcp[2] = 50.12
    before = s.tcp.copy()
    commands_before = len(s.commands)
    runner = s.runner(monkeypatch)
    runner.capture = lambda: pytest.fail('Offset-only action must not capture')
    result = runner.apply_pickup_offset(offset)
    expected = np.r_[rotation(angle) @ [-8., 4.] + shift, before[2]]
    np.testing.assert_allclose(s.tcp, expected, atol=1e-8)
    np.testing.assert_allclose(result['target_xyz'], expected, atol=1e-8)
    assert result['target_yaw_deg'] == pytest.approx(s.ref+angle+5.)
    assert s.yaw == pytest.approx(result['target_yaw_deg'])
    assert result['held_z_mm'] == before[2]
    assert len(s.commands) == commands_before + 1
    dx, dy, kw = s.commands[-1]
    np.testing.assert_allclose([dx, dy], rotation(angle) @ [-8., 4.])
    assert kw['yaw_delta_deg'] == 5. and kw.get('dz_mm', 0.) == 0.
    assert offset == saved


@pytest.mark.parametrize('failure', ['z', 'saved_z', 'tool', 'plane', 'fingerprint', 'stale',
                                     'template', 'legacy', 'bad_delta'])
def test_apply_offset_still_refuses_invalid_height_and_calibration(monkeypatch, failure):
    s = Scene()
    offset = make_offset(s)
    if failure == 'z': s.tcp[2] = 50.6
    if failure == 'saved_z': offset['from_xyz'][2] = 51.
    if failure == 'tool': offset['tool_signature'] = 'different'
    if failure == 'plane': offset['plane_signature'] = 'different'
    if failure == 'fingerprint': offset['fingerprint'] = 'different'
    if failure == 'template': offset['template_id'] = 'previous-template'
    if failure == 'legacy': offset['schema'] = 1
    if failure == 'bad_delta': offset['dx_mm'] = 0.
    if failure == 'stale':
        state = s.state
        s.state = lambda: {**state(), 'fresh': False}
    with pytest.raises(ValueError):
        s.runner(monkeypatch).apply_pickup_offset(offset)
    assert not s.commands


def test_nonconverging_measurements_stop_bounded_loop(monkeypatch):
    s = Scene(); s.point += [2., 0.]
    original_image = copy.deepcopy(s.image())
    runner = s.runner(monkeypatch)
    runner.capture = lambda: original_image
    with pytest.raises(ValueError, match='not converging'): runner.align()
    assert len(s.commands) == 4


def test_angles_wrap_at_image_plus_minus_180():
    s = Scene()
    target = dict(s.template, angle_deg=179.)
    observed = dict(target, angle_deg=-179.)
    delta = correction(s.planar, target, observed, s.yaw)
    assert abs(delta['yaw_deg']) < 3.


def test_noisy_registration_converges_with_configured_tolerances(monkeypatch):
    s = Scene(); s.point += [7., -3.]
    runner = s.runner(monkeypatch, xy_tolerance=.2, yaw_tolerance=.3)
    rng = np.random.default_rng(10)
    def noisy_capture():
        pose = s.image()
        pose['center_px'] += rng.normal(0., .5, 2)
        pose['angle_deg'] += float(rng.normal(0., .03))
        return pose
    runner.capture = noisy_capture
    result = runner.align()
    assert result['center_error_mm'] <= .2
    assert result['angle_error_deg'] <= .3


def test_teach_rejects_changed_session(monkeypatch):
    s = Scene()
    reference = s.runner(monkeypatch).record_vision_reference()
    reference['token'] = 'previous-session'
    with pytest.raises(ValueError, match='session changed'): s.runner(monkeypatch).teach(reference)


def test_robot_move_during_detection_cannot_report_success(monkeypatch):
    s = Scene()
    runner = s.runner(monkeypatch)
    def slow_detector(frame, *args, **kwargs):
        s.tcp[0] += 1.
        return frame
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', slow_detector)
    with pytest.raises(ValueError, match='during registration'): runner.align()
    assert not s.commands


@pytest.mark.parametrize("shared", [False, True])
def test_saved_bundle_context_checks_intrinsics_and_detects_changed_geometry(tmp_path, monkeypatch, shared):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path/"config"))
    import json
    from types import SimpleNamespace
    from pcbvision.backtracking import load_context
    from pcbvision.production_profiles import ProductionProfileStore
    from test_production_profiles import camera_parameters, anchor_recipe
    from pcbvision.cad import CircleFeature
    scene = Scene()
    identity = dict(backend='mindvision', serial='SN', native_size=[1600, 1200],
                    resolution_id=3, reverse_x=True, reverse_y=False)
    intrinsics = dict(schema_version=1, kind='camera_intrinsics', model='opencv_pinhole_brown5',
        identity=dict(backend='mindvision', serial='SN', image_size=[1600, 1200],
                      resolution_id=3, reverse_x=1, reverse_y=0),
        image_size=[1600, 1200], K=[[1500., 0., 800.], [0., 1500., 600.], [0., 0., 1.]],
        D=[0., 0., 0., 0., 0.], warnings=[], status='fit_complete_requires_independent_validation')
    lens = tmp_path/'intrinsics.json'; lens.write_text(json.dumps(intrinsics))
    image = tmp_path/'view.png'; image.write_bytes(b'image')
    planar = {**scene.planar, 'camera': {**identity, 'backend': 'MindVision'},
              'intrinsics_path': str(lens), 'samples': [{'image': str(image)} for _ in range(12)]}
    planar_file = tmp_path/'planar.json'; planar_file.write_text(json.dumps(planar))
    cad = tmp_path/'board.dxf'; cad.write_text('CAD fixture')
    sift = tmp_path/'sift.npz'; sift.write_bytes(b'SIFT fixture')
    recipe = anchor_recipe()
    board = SimpleNamespace(units='mm', origin=np.zeros(2), circle_features=[
        CircleFeature(np.array(p['center_board_mm']), p['radius_mm'], p['dxf_handle'], p['layer'])
        for p in recipe['probe_anchors']])
    monkeypatch.setattr('pcbvision.cad.load_board', lambda *a: board)
    monkeypatch.setattr('pcbvision.registration.SIFTReference.load', lambda *a: object())
    store = ProductionProfileStore(tmp_path/'profiles')
    store.save('test', dict(backend='mindvision', serial='SN'), camera_parameters(), (1600, 1200),
               'BOARD', dict(cad=cad, intrinsics=lens, sift=sift, planar=None if shared else planar_file), recipe)
    if shared:
        from pcbvision.shared_calibration import select_calibration
        select_calibration(planar_file, identity)
        assert 'planar' not in store.load('test')['assets']
        store.save('other-product', dict(backend='mindvision', serial='SN'), camera_parameters(), (1600, 1200),
                   'BOARD', dict(cad=cad, intrinsics=lens, sift=sift), recipe)
        assert load_context(store, 'other-product', identity, camera_parameters())['planar'] == planar
    context = load_context(store, 'test', identity, camera_parameters())
    assert context['planar']['calibration'] == scene.planar['calibration']
    assert context['template'] is None
    with pytest.raises(ValueError, match='serial|camera mode'):
        load_context(store, 'test', {**identity, 'serial': 'other'}, camera_parameters())
    # Exact content, rather than the external source pathname, binds a template.
    bundled = store.asset_path('test', 'intrinsics')
    changed = json.loads(bundled.read_text()); changed['D'][0] = -.05
    bundled.write_text(json.dumps(changed))
    if shared:
        with pytest.raises(ValueError, match='different lens intrinsics'):
            load_context(store, 'test', identity, camera_parameters())
        lens.write_text(json.dumps(changed))
    assert load_context(store, 'test', identity, camera_parameters())['fingerprint'] != context['fingerprint']


@pytest.mark.parametrize('mirrored', [True, False])
@pytest.mark.parametrize('angle', [-18., 18.])
def test_partial_yaw_translation_predicts_actual_commanded_pose(mirrored, angle):
    from pcbvision.backtracking import translation_for_yaw
    s = Scene(mirrored)
    s.point = rotation(angle) @ s.point + [6., -4.]
    s.board_angle += angle
    partial_yaw = np.copysign(4., angle)
    translation = translation_for_yaw(s.planar, s.template, s.image(), s.yaw, partial_yaw)
    s.tcp[:2] += translation
    s.yaw += partial_yaw
    np.testing.assert_allclose(s.image()['center_px'], s.template['center_px'], atol=1e-8)
    # Only the commanded fraction of yaw has been applied, while XY was
    # computed for that fraction rather than for the full remaining angle.
    remaining = correction(s.planar, s.template, s.image(), s.yaw)
    assert remaining['yaw_deg'] == pytest.approx(angle-partial_yaw)


def test_older_studio_is_rejected_before_capture_move_or_stop(monkeypatch):
    s = Scene(); s.point += [4., 0.]; s.board_angle += 5.
    state = s.state
    def older_state():
        result = state()
        result.pop('camera_motion_capabilities')
        return result
    s.state = older_state
    runner = s.runner(monkeypatch)
    runner.capture = lambda: pytest.fail('Must detect old Studio before camera capture')
    with pytest.raises(ValueError, match='Restart FR3/Cartesian Studio'):
        runner.align()
    assert not s.commands and s.stops == 0


def test_return_to_first_planar_xy_yaw_pivot_waits_for_stable_feedback():
    s = Scene()
    s.tcp[:] = [3., 4., 20.]
    s.yaw = 22.
    runner = AlignmentRunner(s.context, s, lambda: None, clock=s.clock, pause=s.sleep)
    result = runner.return_to_yaw_pivot()
    assert s.commands == [('pickup', [0., 0., 50.], [0., 0., 17.])]
    assert result['distance_mm'] == pytest.approx(np.sqrt(925.))
    assert result['pivot_xyz'] == [0., 0., 50.]
    assert runner.motion_in_flight is False


@pytest.mark.parametrize('handoff', ['busy', 'pending', 'wrong_id'])
def test_cycle_waits_for_studio_pivot_completion_before_next_stage(handoff):
    s = Scene()
    s.tcp[:] = [3., 4., 50.]
    original_state = s.state

    def state():
        result = original_state()
        if s.commands and s.t < 1.5:
            # The worker can report stopped, near-target feedback several
            # times while its tighter endpoint check still owns the command.
            result['camera_motion'] = dict(id=1, status='pending')
            if handoff == 'busy':
                result.update(capture_ready=False, motion_ready=False)
            elif handoff == 'wrong_id':
                result['camera_motion'] = dict(id=99, status='completed')
        return result

    s.state = state
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    runner.align_and_return_to_vision()
    assert s.t >= 1.5
    assert runner.state(motion=True)['capture_ready']
    assert len(s.commands) == 1 and s.stops == 0


def test_pivot_return_never_advances_if_worker_completion_is_missing():
    s = Scene()
    s.tcp[0] = 3.
    original_state = s.state
    s.state = lambda: dict(original_state(), camera_motion=dict(id=1, status='pending'))
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='within 45 seconds'):
        runner.return_to_yaw_pivot()
    assert len(s.commands) == 1 and s.stops == 1


def test_yaw_pivot_return_already_at_vision_pose_sends_no_command():
    s = Scene()
    runner = AlignmentRunner(s.context, s, lambda: None, clock=s.clock, pause=s.sleep)
    result = runner.return_to_yaw_pivot()
    assert result['already_there'] and result['distance_mm'] == 0.
    assert not s.commands and s.stops == 0
    assert not runner.motion_in_flight


def test_yaw_pivot_return_refuses_large_distance_before_move():
    s = Scene()
    s.tcp[:] = [150., 0., 50.]
    runner = AlignmentRunner(s.context, s, lambda: None, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='100 mm single-move limit'):
        runner.return_to_yaw_pivot()
    assert not s.commands


def test_profile_limit_allows_long_return_and_is_sent_to_studio():
    s = Scene()
    s.tcp[0] = 250.
    s.context['return_travel_limit_mm'] = 300.
    original = s.state
    def state():
        result = original()
        result['camera_motion_capabilities'].append('configurable_vision_return')
        return result
    s.state = state
    move = s.move_to_plane
    limits = []
    def send(state, xyz, rpy, **kwargs):
        limits.append(kwargs['return_travel_limit_mm'])
        return move(state, xyz, rpy)
    s.move_to_plane = send
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    assert runner.return_to_yaw_pivot()['distance_mm'] == 250.
    assert limits == [300.] and s.stops == 0


@pytest.mark.parametrize('limit', [0., 1001., float('nan'), float('inf')])
def test_invalid_profile_return_limit_never_dispatches(limit):
    s = Scene(); s.tcp[0] = 5.
    s.context['return_travel_limit_mm'] = limit
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='between 1 and 1000'):
        runner.return_to_yaw_pivot()
    assert not s.commands and s.stops == 0


def test_long_return_requires_updated_studio_before_motion():
    s = Scene(); s.tcp[0] = 250.
    s.context['return_travel_limit_mm'] = 300.
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    with pytest.raises(ValueError, match='Restart FR3 Studio'):
        runner.return_to_yaw_pivot()
    assert not s.commands and s.stops == 0


def test_worker_refusal_ends_wait_immediately_without_stop_or_retry(monkeypatch):
    s = Scene(); s.point += [4., 0.]; s.board_angle += 5.
    state = s.state
    outcome = {}
    s.state = lambda: {**state(), 'camera_motion': dict(outcome)}
    def reject_at_worker(*args, **kwargs):
        outcome.update(id=7, status='rejected', error='Target outside plane limits')
        return {'accepted': True, 'motion_id': 7}
    s.move_relative = reject_at_worker
    with pytest.raises(ValueError, match='did not send the correction: Target outside plane limits'):
        s.runner(monkeypatch).align()
    assert s.stops == 0 and not s.commands
    assert s.t < 1.


@pytest.mark.parametrize('wrong_session', [False, True])
def test_unrelated_rejection_does_not_suppress_stop(monkeypatch, wrong_session):
    s = Scene(); s.point += [4., 0.]
    state = s.state
    queued = False
    def uncertain_move(*args, **kwargs):
        nonlocal queued
        queued = True
        return {'accepted': True, 'motion_id': 7}
    def measured():
        result = state()
        if queued:
            result.update(camera_motion=dict(id=7 if wrong_session else 6, status='rejected', error='Old failure'))
            if wrong_session: result['token'] = 'another-session'
        return result
    s.state = measured
    s.move_relative = uncertain_move
    with pytest.raises(ValueError): s.runner(monkeypatch).align()
    assert s.stops == 1


def test_taught_offset_refuses_old_studio_before_motion(monkeypatch):
    s = Scene()
    original = s.state
    s.state = lambda: dict(original(), camera_motion_capabilities=['coordinated_xy_yaw', 'motion_outcomes'])
    with pytest.raises(ValueError, match='Restart FR3/Cartesian Studio'):
        s.runner(monkeypatch).apply_pickup_offset(make_offset(s))
    assert not s.commands and s.stops == 0


@pytest.mark.parametrize('mirrored', [False, True])
@pytest.mark.parametrize('angle', [-12., 12.])
@pytest.mark.parametrize('initial_yaw_delta', [-2., 2.])
def test_combined_vision_and_nozzle_move_captures_once_and_composes_final_pose(monkeypatch, mirrored, angle, initial_yaw_delta):
    s = Scene(mirrored)
    # Start away from the reference XY/yaw so composition cannot accidentally
    # depend on returning to the pivot or use the pre-alignment yaw for offset.
    offset = make_offset(s, [-28., 4., 12.], s.ref+5.)
    shift = np.array([6., -3.])
    s.point = rotation(angle) @ s.point + shift
    s.board_angle += angle
    s.tcp[:] = [1., -2., 50.12]; s.yaw += initial_yaw_delta
    runner = s.runner(monkeypatch)
    frames, reports, waits = [], [], []
    def capture():
        frames.append(1)
        assert len(frames) == 1 and not s.commands
        return s.image()
    runner.capture = capture
    runner.report = reports.append
    runner.pause = lambda duration: (waits.append(duration), s.sleep(duration))
    result = runner.align_and_apply_pickup_offset(offset)
    np.testing.assert_allclose(s.tcp, [*(rotation(angle) @ [-28., 4.] + shift), 50.12], atol=1e-8)
    assert s.yaw == pytest.approx(s.ref+angle+5.)
    assert len(s.commands) == len(frames) == len(reports) == 1
    assert result['steps'] == 1 and result['post_checked'] is False
    assert 'result' not in result  # no stale detection presented as a final one
    assert .3 not in waits and s.stops == 0
    assert s.commands[0][2]['motion_kind'] == 'taught_nozzle_offset'
    assert s.commands[0][2]['require_capture_pose']


@pytest.mark.parametrize('failure', ['z', 'fingerprint', 'template', 'tool', 'scale', 'range', 'total_xy', 'total_yaw', 'old_studio', 'moved'])
def test_combined_move_refuses_invalid_inputs_without_dispatch(monkeypatch, failure):
    s = Scene(); offset = make_offset(s)
    runner = s.runner(monkeypatch)
    if failure == 'z': s.tcp[2] = 51.
    if failure == 'fingerprint': s.context['fingerprint'] = 'changed'
    if failure == 'template': offset['template_id'] = 'changed'
    if failure == 'tool':
        original = s.state
        s.state = lambda: dict(original(), tool_signature='changed')
    if failure == 'scale':
        runner.capture = lambda: dict(s.image(), scale_px_per_mm=45.)
    if failure == 'range': s.point += [21., 0.]
    if failure == 'total_xy':
        offset = make_offset(s, [95., 0., 12.], s.ref)
        s.point += [10., 0.]
    if failure == 'total_yaw':
        offset = make_offset(s, [5., 0., 12.], s.ref+15.)
        s.point = rotation(10.) @ s.point; s.board_angle += 10.
    if failure == 'old_studio':
        original = s.state
        s.state = lambda: dict(original(), camera_motion_capabilities=[])
    if failure == 'moved': runner.report = lambda _: s.tcp.__setitem__(0, 1.)
    with pytest.raises(ValueError): runner.align_and_apply_pickup_offset(offset)
    assert not s.commands and s.stops == 0


def test_combined_move_cancels_before_dispatch_and_stops_on_ambiguous_failure(monkeypatch):
    s = Scene(); runner = s.runner(monkeypatch)
    runner.report = lambda _: runner.cancel.set()
    with pytest.raises(ValueError, match='cancelled'):
        runner.align_and_apply_pickup_offset(make_offset(s))
    assert not s.commands and s.stops == 0
    runner = s.runner(monkeypatch)
    def timeout(*args, **kwargs):
        raise TimeoutError('ambiguous dispatch')
    s.move_relative = timeout
    with pytest.raises(TimeoutError): runner.align_and_apply_pickup_offset(make_offset(s))
    assert s.stops == 1


def test_combined_cancelled_displacements_are_noop(monkeypatch):
    s = Scene(); s.point += [8., -4.]
    offset = make_offset(s, [-8., 4., 12.], s.ref)
    result = s.runner(monkeypatch).align_and_apply_pickup_offset(offset)
    assert result['skipped'] and not result['post_checked'] and result['steps'] == 0
    assert not s.commands and s.stops == 0


def test_secondary_correction_passes_validated_baseline_hint_to_detector(monkeypatch):
    s = Scene()
    baseline = secondary_baseline(s)
    modes = []
    def detector(frame, *args, **kwargs):
        modes.append(kwargs)
        return frame
    monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', detector)
    runner = AlignmentRunner(s.context, s, s.image, clock=s.clock, pause=s.sleep)
    runner.correct_secondary_fixture(baseline, plan_only=True)
    assert len(modes) == 1 and modes[0]['partial'] is True
    assert modes[0]['baseline_matrix'] == baseline['matrix']
    assert not s.commands
