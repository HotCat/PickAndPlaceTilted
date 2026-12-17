"""Independent fixed-PCB/moving-camera model tests; no robot or camera is opened."""
import copy
import threading

import numpy as np
import pytest

from pcbvision.backtracking import AlignmentRunner, correction, rotation, validate_state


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
        self.j = -rotation(self.ref) @ np.linalg.inv(self.C)
        # A stationary fiducial orbit independently determines the yaw basis.
        v = rotation(-self.ref) @ np.array([4., 5.])
        self.B = self.C @ np.column_stack([v, -rotation(90) @ v])
        self.planar = dict(schema=3, method='opencv-12pose-xy-yaw-undistorted', plane_signature='plane',
            calibration=dict(translation=dict(matrix=np.column_stack([self.j, [1., 2.]]).tolist()),
                rotation_orbit_basis_px=self.B.tolist(), rotation_center_px=self.pivot.tolist(),
                reference_yaw_deg=self.ref, calibration_z_mm=50.))
        pose = self.image()
        self.template = dict(schema=1, fingerprint='geometry', center_px=pose['center_px'].tolist(),
                             angle_deg=pose['angle_deg'], scale_px_per_mm=40., capture_z_mm=50.,
                             tool_signature='tool')
        self.context = dict(planar=self.planar, template=self.template, fingerprint='geometry',
                            board=None, intrinsics=None, reference=None, recipe=None)

    def image(self):
        center = self.pivot + self.C @ rotation(-self.yaw) @ (self.point-self.tcp[:2])
        direction = self.C @ rotation(self.board_angle-self.yaw) @ [1., 0.]
        return dict(center_px=center, angle_deg=float(np.degrees(np.arctan2(*direction[::-1]))), scale_px_per_mm=40.)

    def state(self):
        self.ticks += 1
        return dict(token='session', tool_signature='tool', fresh=True, safe=True, real_robot=True,
                    capture_ready=True, motion_ready=True, plane_signature='plane',
                    plane_xyz=self.tcp.tolist(), tcp_rpy=[0., 0., self.yaw],
                    tcp=[*self.tcp, 0., 0., self.yaw], plane=dict(basis=np.eye(3).tolist()),
                    feedback_time=self.ticks, linear_travel_limit_mm=5., rotation_travel_limit_deg=6.)

    def move_relative(self, state, dx, dy, **kwargs):
        self.commands.append((dx, dy, kwargs))
        self.tcp[:2] += [dx, dy]
        self.yaw += kwargs['yaw_delta_deg']
        return {'accepted': True}

    def stop(self): self.stops += 1
    def sleep(self, delay): self.t += delay
    def clock(self): return self.t

    def runner(self, monkeypatch, **kwargs):
        monkeypatch.setattr('pcbvision.probe_registration.estimate_probe_pose', lambda frame, *args: frame)
        return AlignmentRunner(self.context, self, self.image, clock=self.clock, pause=self.sleep, **kwargs)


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
def test_closed_loop_rotates_reimages_translates_and_verifies(monkeypatch, mirrored):
    s = Scene(mirrored)
    angle = -18.
    s.point = rotation(angle) @ s.point + [12., -8.]
    s.board_angle += angle
    result = s.runner(monkeypatch).align()
    assert result['center_error_mm'] < .001
    assert result['angle_error_deg'] < .001
    assert len(s.commands) >= 5
    assert s.tcp[2] == 50.
    assert s.stops == 0
    for dx, dy, kw in s.commands:
        assert np.hypot(dx, dy) <= 5.00001
        assert abs(kw['yaw_delta_deg']) <= 6.
        assert kw['expected_z_mm'] == 50.
        assert kw['require_capture_pose']
        assert not (kw['yaw_delta_deg'] and np.hypot(dx, dy))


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


def test_cancel_while_inflight_stops_and_never_sends_next_command(monkeypatch):
    s = Scene(); s.point += [8., 0.]
    event = threading.Event()
    original = s.move_relative
    def move(*args, **kwargs):
        original(*args, **kwargs); event.set()
    s.move_relative = move
    with pytest.raises(ValueError, match='cancelled'): s.runner(monkeypatch, cancel=event).align()
    assert len(s.commands) == 1 and s.stops == 1


def test_teach_requires_z_only_lift_and_saves_both_heights(monkeypatch):
    s = Scene()
    pickup = dict(xyz=[0., 0., 12.], yaw_deg=17., token='session', tool_signature='tool')
    template, _ = s.runner(monkeypatch).teach(pickup)
    assert template['pickup_xyz'][2] == 12.
    assert template['capture_z_mm'] == 50.
    s.tcp[0] = 1.
    with pytest.raises(ValueError, match='Lift only Z'): s.runner(monkeypatch).teach(pickup)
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
    pickup = dict(xyz=[0., 0., 12.], yaw_deg=17., token='previous-session', tool_signature='tool')
    with pytest.raises(ValueError, match='session changed'): s.runner(monkeypatch).teach(pickup)


def test_robot_move_during_detection_cannot_report_success(monkeypatch):
    s = Scene()
    runner = s.runner(monkeypatch)
    def slow_detector(frame, *args):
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
