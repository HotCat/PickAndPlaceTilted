"""Closed-loop PCB template alignment at a fixed workpiece capture height.

Image positions below are UNDISTORTED native pixels. The yaw orbit basis, not
an assumed image-angle sign, converts clockwise image angles to robot yaw.
This matters for mirrored cameras and for TCP +Z facing either plane normal.
No pickup descent or vacuum operation is performed by this module.
"""
from __future__ import annotations

import hashlib
import json
import math
import time
import threading
import uuid
from pathlib import Path

import numpy as np

from .planar_affine import CameraIntrinsics, plane_yaw_from_pose
from .robot_link_client import MotionNotAccepted


# Servo tracking during travel is distinct from stationary endpoint accuracy.
# A measured ascent had 0.1094 mm transient XY deviation; keep a bounded path
# envelope without treating that intermediate sample as a failed endpoint.
RELATIVE_Z_TRACKING_XY_MM = .25


class VisionFrameMoved(ValueError):
    """Discard an observation whose TCP feedback changed before planning.

    No correction has been generated or sent at this point. A controller-cycle
    caller may recheck stationary ownership and acquire a new image; generic
    detector, session and command failures must not take that retry path.
    """


def rotation(degrees):
    a = math.radians(float(degrees))
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrapped(degrees):
    return (float(degrees) + 180.) % 360. - 180.


def rpy_matrix(rpy):
    """Build a base-frame orientation matrix for Rx/Ry/Rz in degrees."""
    rx, ry, rz = np.radians(finite(rpy, (3,)))
    sx, cx, sy, cy, sz, cz = np.sin(rx), np.cos(rx), np.sin(ry), np.cos(ry), np.sin(rz), np.cos(rz)
    return np.array([[cz*cy, cz*sy*sx-sz*cx, cz*sy*cx+sz*sx],
                     [sz*cy, sz*sy*sx+cz*cx, sz*sy*cx-cz*sx], [-sy, cy*sx, cy*cx]])


def orientation_error(current, target):
    relative = rpy_matrix(current).T @ rpy_matrix(target)
    return math.degrees(math.acos(float(np.clip((np.trace(relative)-1.)/2., -1., 1.))))


def finite(value, shape):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError('Invalid or non-finite backtracking geometry')
    return array


def calibration_geometry(planar):
    if planar.get('schema') != 3 or planar.get('method') != 'opencv-12pose-xy-yaw-undistorted':
        raise ValueError('Load a fitted 9 XY + 3 yaw calibration in Planar camera-to-workpiece calibration to select the shared mapping')
    c = planar['calibration']
    jacobian = finite(c['translation']['matrix'], (2, 3))[:, :2]
    basis = finite(c['rotation_orbit_basis_px'], (2, 2))
    pivot = finite(c['rotation_center_px'], (2,))
    finite([c['reference_yaw_deg'], c['calibration_z_mm']], (2,))
    if abs(np.linalg.det(jacobian)) < 1e-10 or abs(np.linalg.det(basis)) < 1e-6:
        raise ValueError('Singular planar XY/yaw calibration')
    return jacobian, basis, pivot


def yaw_pivot_pose(planar):
    """Return the absolute workpiece XYZ/base RPY of the first XY capture.

    The calibration protocol takes all three yaw observations at the first
    XY pose, so this sample is the defined pivot for the fitted yaw orbit.
    """
    samples = planar.get('samples', [])
    if (len(samples) != 12 or not all(isinstance(sample, dict) for sample in samples) or
            [sample.get('capture_kind') for sample in samples] != ['xy']*9 + ['yaw']*3 or
            not planar.get('plane_signature')):
        raise ValueError('Shared planar calibration is missing its first XY yaw-pivot capture')
    first = samples[0]
    xyz = np.r_[finite(first['robot_xy_mm'], (2,)), float(first['robot_z_mm'])]
    rpy = finite(first['tcp_rpy_deg'], (3,))
    if not np.isfinite(xyz).all():
        raise ValueError('First XY yaw-pivot capture has invalid workpiece coordinates')
    for sample in samples[9:]:
        yaw_xyz = np.r_[finite(sample['robot_xy_mm'], (2,)), float(sample['robot_z_mm'])]
        if np.linalg.norm(yaw_xyz-xyz) > .5:
            raise ValueError('Saved yaw captures do not share the first XY capture as their pivot')
    return xyz, rpy


def correction(planar, target, observed, current_yaw):
    """Return a coordinated robot yaw/XY correction including the camera lever arm.

    A yaw d rotates image vectors by B R(d) B^-1 about the fitted TCP-axis
    projection c. Predict that shift of the observed PCB center first; use the
    image-to-plane Jacobian at the *new* robot yaw to calculate translation.
    Thus translation does not incorrectly rotate about the image/PCB center.
    Execution re-images after each coordinated move to verify the prediction.
    """
    j, b, pivot = calibration_geometry(planar)
    current = finite(observed['center_px'], (2,))
    desired = finite(target['center_px'], (2,))
    angles = finite([observed['angle_deg'], target['angle_deg'], current_yaw], (3,))
    def phase(angle):
        unit = [math.cos(math.radians(angle)), math.sin(math.radians(angle))]
        v = np.linalg.solve(b, unit)
        return math.degrees(math.atan2(v[1], v[0]))
    yaw = wrapped(phase(angles[1]) - phase(angles[0]))
    after_yaw = pivot + b @ rotation(yaw) @ np.linalg.solve(b, current - pivot)
    ref_yaw = planar['calibration']['reference_yaw_deg']
    xy = rotation(current_yaw + yaw - ref_yaw) @ j @ (desired - after_yaw)
    # For reporting convergence use the presently observed center, not the
    # predicted post-yaw center. Never claim success from a commanded pose.
    center_error = rotation(current_yaw - ref_yaw) @ j @ (desired - current)
    return dict(yaw_deg=yaw, xy_mm=xy.tolist(), center_error_mm=float(np.linalg.norm(center_error)),
                angle_error_deg=abs(yaw))


def translation_for_yaw(planar, target, observed, current_yaw, yaw_delta):
    """Center the PCB at the yaw actually commanded, which may be travel-capped.

    Using the full-angle translation with a partial rotation would move toward
    the wrong XY target, especially when the camera is offset from the TCP.
    Both components describe one final pose and are sent in one MoveL.
    """
    j, basis, pivot = calibration_geometry(planar)
    predicted = pivot + basis @ rotation(yaw_delta) @ np.linalg.solve(
        basis, finite(observed['center_px'], (2,)) - pivot)
    return rotation(current_yaw + yaw_delta - planar['calibration']['reference_yaw_deg']) @ j @ (
        finite(target['center_px'], (2,)) - predicted)


def load_context(store, name, camera_identity, camera_parameters):
    """Freeze a saved production recipe; never mix unsaved setup edits into motion."""
    from .camera_profiles import ProfileStore
    from .cad import load_board
    from .registration import SIFTReference
    from .probe_registration import _probe_features
    data = store.load(name)
    from .shared_calibration import selected_path, read_calibration
    paths = {k: store.asset_path(name, k) for k in data['assets']}
    planar_path = selected_path()
    if planar_path is not None:
        planar = read_calibration(planar_path, camera_identity)
    elif 'planar' in paths:
        # Older bundles remain readable until the operator selects the shared
        # calibration. A broken shared selection must never fall back here.
        planar_path = paths['planar']
        planar = json.loads(planar_path.read_text())
    else:
        raise ValueError('Open Planar camera-to-workpiece calibration → Load profile once to select the shared mapping for all products')
    calibration_geometry(planar)
    intrinsics = CameraIntrinsics.load(paths['intrinsics'], camera_identity)
    planar_intrinsics_path = Path(planar['intrinsics_path'])
    if not planar_intrinsics_path.is_absolute():
        planar_intrinsics_path = planar_path.parent / planar_intrinsics_path
    planar_intrinsics = CameraIntrinsics.load(planar_intrinsics_path, camera_identity)
    if (planar_intrinsics.camera_matrix != intrinsics.camera_matrix or
            planar_intrinsics.distortion != intrinsics.distortion):
        raise ValueError('Planar and PCB calibration use different lens intrinsics')
    metadata = dict(planar['camera'])
    metadata['backend'] = metadata['backend'].lower()
    if metadata != camera_identity:
        raise ValueError('Saved planar calibration camera mode differs from the open camera')
    ProfileStore(**data['camera']).verify_applied(data['camera_settings'], camera_parameters,
                                               camera_identity['native_size'])
    board = load_board(paths['cad'], data['board_layer'])
    reference = SIFTReference.load(paths['sift'], board) if 'sift' in paths else None
    recipe = json.loads(paths['anchors'].read_text()) if 'anchors' in paths else None
    if recipe is not None:
        _probe_features(board, recipe)
    from .silkscreen import load_profile_recipe
    primary = load_profile_recipe(store, name, data, board)
    # Paths can change when a bundle is copied. Bind the template to geometry,
    # exact lens parameters, camera mode and taught feature assets, not paths.
    signature = dict(planar=planar['calibration'], plane=planar['plane_signature'],
                     camera=camera_identity, K=intrinsics.camera_matrix, D=intrinsics.distortion,
                     layer=data['board_layer'], camera_settings=data['camera_settings']['settings'],
                     cad=hashlib.sha256(paths['cad'].read_bytes()).hexdigest(),
                     sift=hashlib.sha256(paths['sift'].read_bytes()).hexdigest() if 'sift' in paths else None,
                     anchors=recipe.get('probe_anchors') if recipe else None)
    fingerprint = hashlib.sha256(json.dumps(signature, sort_keys=True, allow_nan=False).encode()).hexdigest()
    secondary_fingerprint = fingerprint
    if primary is not None:
        fingerprint = hashlib.sha256(json.dumps(dict(base=signature, primary=primary), sort_keys=True, allow_nan=False).encode()).hexdigest()
    return dict(name=name, planar=planar, board=board, reference=reference, recipe=recipe,
                primary_registration=primary, secondary_fingerprint=secondary_fingerprint,
                intrinsics=intrinsics, fingerprint=fingerprint, template=data.get('backtracking'),
                pickup_offset=data.get('pickup_offset'),
                return_travel_limit_mm=data.get('return_travel_limit_mm', 100.),
                secondary_vision=data.get('secondary_vision'),
                fixture_auto_calibration=data.get('fixture_auto_calibration', {}),
                cycle_settings=store._validate_pick_place_cycle(data.get('pick_place_cycle', {})))


def robot_pose(state):
    return finite(state['plane_xyz'], (3,)), plane_yaw_from_pose(state['tcp_rpy'], state['plane']['basis'])


def template_identity(template):
    """Bind the nozzle target to one successfully saved vision template."""
    if (not isinstance(template, dict) or template.get('workflow') != 'vision-first' or
            not isinstance(template.get('template_id'), str) or not template['template_id']):
        raise ValueError('Use 4 → 1 → 2 to teach the initial vision template, then Record nozzle target')
    return template['template_id']


def validate_pickup_offset(offset, template):
    """Reject legacy A/B offsets and stale or inconsistent absolute targets."""
    template_id = template_identity(template)
    if (not isinstance(offset, dict) or offset.get('schema') != 2 or
            offset.get('template_id') != template_id or
            offset.get('fingerprint') != template.get('fingerprint') or
            offset.get('plane_signature') != template.get('plane_signature') or
            offset.get('tool_signature') != template.get('tool_signature')):
        raise ValueError('Record nozzle target for the current vision template; old A/B offsets cannot be used')
    origin = finite(offset['from_xyz'], (3,))
    target = finite(offset['target_xyz'], (3,))
    delta = finite([offset['dx_mm'], offset['dy_mm'], offset['dz_mm']], (3,))
    from_yaw, target_yaw, dyaw, z = finite(
        [offset['from_yaw_deg'], offset['target_yaw_deg'], offset['yaw_delta_deg'],
         offset['capture_z_mm']], (4,))
    if (not np.allclose(origin, finite(template['capture_xyz'], (3,)), atol=1e-6, rtol=0) or
            abs(wrapped(from_yaw-template['capture_yaw_deg'])) > 1e-6 or
            abs(z-template['capture_z_mm']) > 1e-6 or
            not np.allclose(delta, target-origin, atol=1e-6, rtol=0) or
            abs(wrapped(dyaw-wrapped(target_yaw-from_yaw))) > 1e-6):
        raise ValueError('Saved nozzle offset differs from target minus vision reference; record the target again')
    if abs(origin[2]-z) > .5:
        raise ValueError('Saved vision reference is outside calibrated vision Z')
    # A taught camera-to-nozzle displacement is fixture geometry, not the
    # ±20 mm search region for an unknown PCB. Bound its total XY length
    # independently; execution still obeys every Studio per-move interlock.
    distance = float(np.linalg.norm(delta[:2]))
    if distance > 100.00001 or abs(dyaw) > 20.00001:
        raise ValueError(f'Nozzle target not saved: offset XY {distance:.3f} mm '
                         f'(ΔX {delta[0]:+.3f}, ΔY {delta[1]:+.3f}), yaw {dyaw:+.3f}° '
                         'exceeds the taught-offset limit (100 mm total XY / ±20° yaw)')
    return offset


def validate_secondary_baseline(baseline, context):
    """Validate the fixture pose and camera-relative PCB image transform."""
    template = context.get('template') or {}
    if (not isinstance(baseline, dict) or baseline.get('schema') != 1 or
            baseline.get('workflow') != 'fixture-relative-to-tcp' or
            baseline.get('fingerprint') != context.get('secondary_fingerprint', context.get('fingerprint')) or
            (not context.get('primary_registration') and
             template.get('fingerprint') != context.get('fingerprint')) or
            baseline.get('plane_signature') != context['planar'].get('plane_signature') or
            template.get('plane_signature') != context['planar'].get('plane_signature') or
            baseline.get('tool_signature') != template.get('tool_signature')):
        raise ValueError('Teach the fixture baseline for the current production calibration, plane and TCP')
    from .pose_estimation import outline_centroid
    from .registration import project
    matrix = finite(baseline.get('matrix'), (2, 3))
    center = finite(baseline.get('center_px'), (2,))
    xyz = finite(baseline.get('capture_xyz'), (3,))
    tcp = finite(baseline.get('capture_tcp_base'), (6,))
    yaw, scale, angle, capture_z = finite(
        [baseline.get('capture_yaw_deg'), baseline.get('scale_px_per_mm'),
         baseline.get('angle_deg'), baseline.get('capture_z_mm')], (4,))
    if scale <= 0. or abs(np.linalg.det(matrix[:, :2])) < 1e-9:
        raise ValueError('Fixture baseline image transform is invalid')
    expected_center = project(np.asarray([outline_centroid(context['board'].outline)]), matrix)[0]
    if not np.allclose(center, expected_center, atol=1e-4, rtol=0):
        raise ValueError('Fixture baseline center does not match its saved image transform')
    if not baseline.get('baseline_id'):
        raise ValueError('Fixture baseline identity is missing')
    # capture_xyz is in the selected workpiece frame while capture_tcp_base is
    # in the robot base frame, so comparing their translations is meaningless.
    # The persisted base pose is retained as an auditable teaching record; the
    # plane signature and verified tool signature bind it to this calibration.
    if abs(xyz[2]-capture_z) > .01:
        raise ValueError('Fixture baseline TCP position is inconsistent')
    return baseline


def validate_placement_checkpoint(checkpoint, context):
    from .production_profiles import ProductionProfileStore
    checkpoint = ProductionProfileStore.validate_placement_checkpoint(checkpoint)
    if (checkpoint['fingerprint'] != context.get('secondary_fingerprint', context.get('fingerprint')) or
            checkpoint['plane_signature'] != context['planar'].get('plane_signature') or
            checkpoint['tool_signature'] != (context.get('template') or {}).get('tool_signature')):
        raise ValueError('Placement checkpoint calibration, plane or TCP changed; record the checkpoint again')
    return checkpoint


def build_placement_checkpoint(context, state):
    """Capture only fresh stationary feedback; this teaching action sends no motion."""
    xyz, _yaw = validate_state(state, context['planar'], capture_height=False,
                              tool=context['template']['tool_signature'])
    if not state.get('controller_stopped'):
        raise ValueError('Stop the robot before recording the placement checkpoint')
    checkpoint = dict(tcp_base=finite(state['tcp'], (6,)).tolist(), plane_xyz=xyz.tolist(),
                      fingerprint=context.get('secondary_fingerprint', context['fingerprint']), plane_signature=state['plane_signature'],
                      tool_signature=state['tool_signature'])
    return validate_placement_checkpoint(checkpoint, context)


def build_pickup_offset(template, state, fingerprint, planar):
    """Save target minus immutable vision capture, never the last button click.

    Target Z can be the PCB surface height. It is retained for inspection only;
    the separate Apply action executes XY/yaw at the current vision Z.
    """
    template_id = template_identity(template)
    if template.get('fingerprint') != fingerprint:
        raise ValueError('Production calibration changed; teach the vision template again')
    xyz, yaw = validate_state(state, planar, capture_height=False, tool=template['tool_signature'])
    origin = finite(template['capture_xyz'], (3,))
    reference_yaw = float(template['capture_yaw_deg'])
    delta = xyz-origin
    offset = dict(schema=2, template_id=template_id, fingerprint=fingerprint,
                  plane_signature=planar['plane_signature'], tool_signature=state['tool_signature'],
                  capture_z_mm=float(planar['calibration']['calibration_z_mm']),
                  from_xyz=origin.tolist(), from_yaw_deg=reference_yaw,
                  target_xyz=xyz.tolist(), target_yaw_deg=float(yaw),
                  target_tcp_base=finite(state['tcp'], (6,)).tolist(),
                  dx_mm=float(delta[0]), dy_mm=float(delta[1]), dz_mm=float(delta[2]),
                  yaw_delta_deg=wrapped(yaw-reference_yaw))
    return validate_pickup_offset(offset, template)


def validate_state(state, planar, *, capture_height=True, motion=False, token=None, tool=None):
    if token is not None and state.get('token') != token:
        raise ValueError('FR3 Studio session changed; alignment cancelled')
    if not state.get('fresh') or not state.get('safe') or not state.get('real_robot'):
        raise ValueError('Fresh safe real-robot feedback is required')
    if state.get('plane_signature') != planar['plane_signature']:
        raise ValueError('Select the same workpiece plane used for planar calibration')
    if tool is not None and state.get('tool_signature') != tool:
        raise ValueError('The verified TCP changed; reteach the backtracking template')
    if not state.get('capture_ready'):
        if state.get('capture_blockers'):
            raise ValueError('FR3 Studio is not stopped/ready: ' + '; '.join(state['capture_blockers']))
        blockers = []
        if not state.get('real_robot'):
            blockers.append('connect the real robot')
        if not state.get('fresh') or not state.get('safe'):
            blockers.append('wait for fresh safe controller feedback')
        if not state.get('controller_stopped'):
            blockers.append('stop the controller program and wait until motion stops')
        if not state.get('tool_verified', bool(state.get('tool_signature'))):
            blockers.append('verify the calibrated TCP')
        if not state.get('plane_signature'):
            blockers.append('select a verified base workpiece plane')
        raise ValueError('FR3 Studio is not stopped/ready: ' +
                         ('; '.join(blockers) if blockers else 'check connection, TCP, plane and controller state'))
    if motion and not state.get('motion_ready'):
        blockers = []
        if not state.get('cartesian_enabled'):
            blockers.append('enable Cartesian motion')
        if not state.get('axes_verified'):
            blockers.append('verify the selected plane axes')
        if not state.get('camera_focus_authorized'):
            blockers.append('allow reviewed camera motion while FR3 Studio is unfocused')
        raise ValueError('FR3 Studio is connected and stopped, but camera motion is not authorized: ' +
                         ('; '.join(blockers) if blockers else
                          'check Cartesian enable, plane verification and camera-window permission'))
    if not state.get('tool_signature') or state.get('feedback_time') is None:
        raise ValueError('Restart the updated FR3 Studio to publish TCP identity and feedback timestamps')
    xyz, yaw = robot_pose(state)
    if capture_height and abs(xyz[2] - planar['calibration']['calibration_z_mm']) > .5:
        raise ValueError('Workpiece Z differs from the saved vision capture height (tolerance 0.5 mm)')
    return xyz, yaw


class AlignmentRunner:
    """Synchronous engine run on a worker; injectable camera/link for simulation tests."""
    def __init__(self, context, link, capture, report=lambda _: None, cancel=None,
                 xy_tolerance=.2, yaw_tolerance=.3, clock=time.monotonic, pause=time.sleep,
                 stage_report=lambda _: None):
        self.context, self.link, self.capture, self.report = context, link, capture, report
        self.stage_report = stage_report
        self.planar = context['planar']
        self.cancel = cancel or threading.Event()
        self.xy_tolerance, self.yaw_tolerance = float(xy_tolerance), float(yaw_tolerance)
        if not .05 <= self.xy_tolerance <= 2 or not .1 <= self.yaw_tolerance <= 2:
            raise ValueError('Alignment tolerance outside supported range')
        self.clock, self.pause = clock, pause
        self.token = self.tool = None
        self.motion_in_flight = False

    def check_cancel(self):
        if self.cancel.is_set():
            raise ValueError('Backtracking cancelled')

    @staticmethod
    def completed_feedback(before, current, motion_id):
        """Match the worker completion to a newer, stationary endpoint sample.

        Studio publishes completion and its feedback together. Further idle
        polling is not proof of anything the worker has not already checked.
        Older bridges omit the completion timestamp; their matching outcome
        still requires a live feedback timestamp newer than the pre-move one.
        Pose, session, calibration and safety checks stay with each caller.
        """
        outcome = current.get('camera_motion') or {}
        if (motion_id is None or outcome.get('id') != motion_id or
                outcome.get('status') != 'completed' or
                not current.get('fresh') or not current.get('controller_stopped') or
                not current.get('capture_ready') or not current.get('motion_ready')):
            return False
        try:
            start = float(before['feedback_time'])
            live = float(current['feedback_time'])
            completion = float(outcome.get('feedback_time', live))
        except (KeyError, TypeError, ValueError):
            return False
        return all(map(math.isfinite, (start, live, completion))) and start < completion <= live

    def state(self, motion=False, *, capture_height=True):
        self.check_cancel()
        state = self.link.state()
        validate_state(state, self.planar, capture_height=capture_height,
                       motion=motion, token=self.token, tool=self.tool)
        return state

    def observe(self, motion=False, *, partial=False, capture_height=True, secondary_baseline=None):
        from .probe_registration import estimate_probe_pose
        started = self.clock()
        before = self.state(motion, capture_height=capture_height)
        frame = self.capture()
        after = self.state(motion, capture_height=capture_height)
        captured_at = self.clock()
        p0, y0 = robot_pose(before); p1, y1 = robot_pose(after)
        if np.linalg.norm(p1-p0) > .05 or abs(wrapped(y1-y0)) > .1:
            raise VisionFrameMoved(f'Robot moved during camera exposure; discard this frame (TCP delta {np.linalg.norm(p1-p0):.4f} mm, yaw {abs(wrapped(y1-y0)):.4f}°, feedback interval {after["feedback_time"]-before["feedback_time"]:.3f} s)')
        # Both stages use the exact same BoardModel from assets/cad. Only the
        # image evidence changes: full-view OCR for pickup, partial-view texture
        # and pad refinement for the carried PCB. Never silently fall back from
        # a failed OCR measurement to the old detector during robot motion.
        primary = self.context.get('primary_registration')
        if primary is not None and not partial:
            from .silkscreen import estimate_silkscreen_pose
            result = estimate_silkscreen_pose(
                frame, self.context['board'], self.context['intrinsics'], primary)
        else:
            options = dict(partial=partial)
            if partial and secondary_baseline is not None:
                options['baseline_matrix'] = secondary_baseline['matrix']
            result = estimate_probe_pose(frame, self.context['board'], self.context['intrinsics'],
                                        self.context['reference'], self.context['recipe'], **options)
        registered_at = self.clock()
        # Registration can take longer than exposure. Recheck before reporting
        # convergence as well as before movement: a stale image must never
        # produce an "aligned" result after somebody has jogged the robot.
        measured = self.state(motion, capture_height=capture_height)
        p2, y2 = robot_pose(measured)
        if np.linalg.norm(p2-p1) > .05 or abs(wrapped(y2-y1)) > .1:
            raise VisionFrameMoved('Robot moved during registration; discard this image result '
                             f'(TCP delta {np.linalg.norm(p2-p1):.4f} mm / 0.0500 mm, '
                             f'yaw {abs(wrapped(y2-y1)):.4f}° / 0.1000°, '
                             f'feedback interval {measured["feedback_time"]-after["feedback_time"]:.3f} s)')
        self.stage_report(f'{"Secondary" if partial else "Primary"} vision timing: '
                          f'capture/feedback {captured_at-started:.3f} s, '
                          f'registration {registered_at-captured_at:.3f} s, '
                          f'final feedback {self.clock()-registered_at:.3f} s')
        return result, measured

    def record_secondary_baseline(self):
        """Capture the desired fixture placement and its absolute TCP pose."""
        template = self.context.get('template')
        if not template:
            raise ValueError('Save the production PCB/SIFT/probe recipe before teaching a fixture baseline')
        template_identity(template)
        if (template.get('fingerprint') != self.context.get('fingerprint') or
                template.get('plane_signature') != self.planar.get('plane_signature')):
            raise ValueError('Teach the primary PCB template for the current production calibration first')
        state = self.state(capture_height=False)
        self.token, self.tool = state.get('token'), state.get('tool_signature')
        # The fixture view may intentionally contain only the patch of PCB
        # visible beside the nozzle. Use the detector's partial-view mode here
        # as well as during transport; its inlier/consensus gates still apply.
        result, state = self.observe(partial=True, capture_height=False)
        xyz, yaw = robot_pose(state)
        baseline = dict(schema=1, workflow='fixture-relative-to-tcp', baseline_id=uuid.uuid4().hex,
                        fingerprint=self.context.get('secondary_fingerprint', self.context['fingerprint']),
                        plane_signature=self.planar['plane_signature'], tool_signature=self.tool,
                        center_px=np.asarray(result['center_px'], dtype=float).tolist(),
                        angle_deg=float(result['angle_deg']), matrix=np.asarray(result['matrix'], dtype=float).tolist(),
                        scale_px_per_mm=float(result['scale_px_per_mm']),
                        capture_xyz=xyz.tolist(), capture_yaw_deg=float(yaw),
                        capture_tcp_base=finite(state['tcp'], (6,)).tolist(),
                        capture_z_mm=float(xyz[2]), diagnostics=dict(result.get('diagnostics') or {}))
        validate_secondary_baseline(baseline, self.context)
        return baseline, result

    def correct_secondary_fixture(self, baseline, *, plan_only=False):
        """Move a carried PCB to the taught fixture pose with one visual correction.

        The estimated relative transform is treated as a camera pose change that
        would align a stationary PCB to the fixture image. For a PCB rigidly
        carried by the TCP, invert that transform and compose it with the saved
        fixture TCP pose. The command changes plane X/Y/yaw together and holds
        the current Z. There is intentionally no post-move image iteration.
        """
        validate_secondary_baseline(baseline, self.context)
        state = self.state(motion=True, capture_height=False)
        self.token, self.tool = state['token'], baseline['tool_signature']
        xyz, yaw = validate_state(state, self.planar, capture_height=False,
                                  motion=True, tool=self.tool)
        required = {'coordinated_xy_yaw', 'motion_outcomes'}
        if not required.issubset(state.get('camera_motion_capabilities') or []):
            raise ValueError('Restart FR3/Cartesian Studio for coordinated secondary correction, then reconnect')
        result, captured = self.observe(motion=True, partial=True, capture_height=False,
                                        secondary_baseline=baseline)
        current_xyz, current_yaw = robot_pose(captured)
        scales = finite([result['scale_px_per_mm'], baseline['scale_px_per_mm']], (2,))
        if np.any(scales <= 0.) or abs(scales[0]/scales[1]-1.) > .05:
            raise ValueError('Secondary PCB scale differs from the fixture baseline by more than 5%; check camera height')
        target = dict(center_px=baseline['center_px'], angle_deg=baseline['angle_deg'])
        measured = dict(center_px=result['center_px'], angle_deg=result['angle_deg'])
        virtual = correction(self.planar, target, measured, current_yaw)
        # T_virtual is the hypothetical camera pose that would see the current
        # stationary PCB as in the fixture. C maps current TCP pose to T_virtual.
        current_transform = np.eye(3)
        current_transform[:2, :2] = rotation(current_yaw)
        current_transform[:2, 2] = current_xyz[:2]
        virtual_transform = np.eye(3)
        virtual_transform[:2, :2] = rotation(current_yaw + virtual['yaw_deg'])
        virtual_transform[:2, 2] = current_xyz[:2] + finite(virtual['xy_mm'], (2,))
        relative_camera = np.linalg.inv(current_transform) @ virtual_transform
        fixture_tcp = np.eye(3)
        fixture_tcp[:2, :2] = rotation(baseline['capture_yaw_deg'])
        fixture_tcp[:2, 2] = finite(baseline['capture_xyz'], (3,))[:2]
        target_transform = fixture_tcp @ np.linalg.inv(relative_camera)
        target_yaw = math.degrees(math.atan2(target_transform[1, 0], target_transform[0, 0]))
        target_xyz = current_xyz.copy()
        target_xyz[:2] = target_transform[:2, 2]
        move_xy = target_xyz[:2] - current_xyz[:2]
        move_yaw = wrapped(target_yaw-current_yaw)
        distance = float(np.linalg.norm(move_xy))
        # Use the limits from the post-capture state, matching the state token
        # and TCP pose that will be sent with this command.
        linear_cap = min(10., float(captured['linear_travel_limit_mm']))
        rotation_cap = min(10., float(captured['rotation_travel_limit_deg']))
        if linear_cap < .05 or rotation_cap < .1:
            raise ValueError('Increase the shared linear and rotation travel limits in FR3 Studio')
        if distance > linear_cap+1e-5 or abs(move_yaw) > rotation_cap+1e-5:
            raise ValueError(f'Secondary fixture correction is {distance:.3f} mm / {move_yaw:+.3f}°; '
                             f'current single-move limits are {linear_cap:.3f} mm / ±{rotation_cap:.3f}°; '
                             'reposition closer or adjust the reviewed Studio travel limits')
        self.report(dict(result=result, iteration=0,
                         center_error_mm=virtual['center_error_mm'],
                         angle_error_deg=virtual['angle_error_deg'],
                         xy_mm=move_xy.tolist(), yaw_deg=move_yaw,
                         diagnostics=result.get('diagnostics') or {},
                         label='secondary fixture correction (partial-board image)'))
        if plan_only:
            return dict(target_xyz=target_xyz.tolist(), target_yaw_deg=float(target_yaw),
                        captured_state=captured, applied_yaw_deg=float(move_yaw),
                        skipped=distance < .05 and abs(move_yaw) <= 1e-4)
        if distance < .05 and abs(move_yaw) <= 1e-4:
            return dict(skipped=True, steps=0, target_xyz=target_xyz.tolist(),
                        target_yaw_deg=target_yaw, held_z_mm=float(current_xyz[2]),
                        applied_xy_mm=move_xy.tolist(), applied_yaw_deg=move_yaw,
                        center_error_mm=virtual['center_error_mm'],
                        yaw_error_deg=virtual['angle_error_deg'], post_checked=False)
        latest = self.state(motion=True, capture_height=False)
        latest_xyz, latest_yaw = robot_pose(latest)
        if (np.linalg.norm(latest_xyz-current_xyz) > .05 or
                abs(wrapped(latest_yaw-current_yaw)) > .1):
            raise ValueError('Robot moved after secondary image capture; capture a new frame')
        if (distance > min(10., float(latest['linear_travel_limit_mm']))+1e-5 or
                abs(move_yaw) > min(10., float(latest['rotation_travel_limit_deg']))+1e-5):
            raise ValueError('FR3 Studio travel limits changed after the secondary image capture; retry after reviewing them')
        try:
            self.check_cancel()
            self.motion_in_flight = True
            response = self.link.move_relative(
                captured, *move_xy, expected_z_mm=float(current_xyz[2]), z_tolerance_mm=.5,
                yaw_delta_deg=move_yaw, require_capture_pose=True,
                coordinate_frame='workpiece')
            self.wait_move(captured, target_xyz, target_yaw, response.get('motion_id'),
                           settle=False, expected_z_mm=float(current_xyz[2]))
            return dict(skipped=False, steps=1, target_xyz=target_xyz.tolist(),
                        target_yaw_deg=target_yaw, held_z_mm=float(current_xyz[2]),
                        applied_xy_mm=move_xy.tolist(), applied_yaw_deg=move_yaw,
                        center_error_mm=virtual['center_error_mm'],
                        yaw_error_deg=virtual['angle_error_deg'], post_checked=False)
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from stop_error
            raise

    def align_and_return_to_vision(self):
        """Align TCP +Z to the taught plane pose, then return to vision pivot."""
        target_xyz, target_rpy = yaw_pivot_pose(self.planar)
        state = self.state(motion=True, capture_height=False)
        self.token, self.tool = state['token'], state['tool_signature']
        xyz, yaw = validate_state(state, self.planar, capture_height=False,
                                  motion=True, tool=self.tool)
        if orientation_error(state['tcp_rpy'], target_rpy) > .15:
            if 'camera_orientation_alignment' not in (state.get('camera_motion_capabilities') or []):
                raise ValueError('Restart FR3/Cartesian Studio to load camera orientation-alignment support')
            response = self.link.align_orientation(state, target_rpy.tolist())
            target_yaw = plane_yaw_from_pose(target_rpy, state['plane']['basis'])
            self.motion_in_flight = True
            try:
                self.wait_move(state, xyz, target_yaw, response.get('motion_id'),
                               settle=False, expected_z_mm=float(xyz[2]))
                aligned = self.state(motion=True, capture_height=False)
                if orientation_error(aligned['tcp_rpy'], target_rpy) > .2:
                    raise ValueError('TCP orientation did not reach the taught plane-normal orientation')
            except Exception:
                if self.motion_in_flight:
                    self.link.stop()
                raise
        return self.return_to_yaw_pivot()

    def move_relative_z(self, delta_z_mm):
        """Move along workpiece Z using bounded relative moves, never an absolute target."""
        delta = float(delta_z_mm)
        if not math.isfinite(delta) or abs(delta) < .05 or abs(delta) > 100.:
            raise ValueError('Pickup descent must be a nonzero relative workpiece-Z move of at most 100 mm')
        state = self.state(motion=True, capture_height=False)
        self.token, self.tool = state['token'], state['tool_signature']
        xyz, yaw = robot_pose(state)
        remaining = delta
        commands = 0
        try:
            while abs(remaining) > 1e-6:
                self.check_cancel()
                live = self.state(motion=True, capture_height=False)
                cap = min(10., float(live['linear_travel_limit_mm']))
                if cap < .05:
                    raise ValueError('FR3 Studio linear travel limit is too small for the relative Z move')
                dz = math.copysign(min(abs(remaining), cap), remaining)
                before_xyz, before_yaw = robot_pose(live)
                target_xyz = before_xyz + np.array([0., 0., dz])
                self.motion_in_flight = True
                response = self.link.move_relative(
                    live, 0., 0., dz, expected_z_mm=float(before_xyz[2]),
                    require_capture_pose=True, coordinate_frame='workpiece')
                self.wait_move(live, target_xyz, before_yaw, response.get('motion_id'),
                               settle=False, expected_z_mm=float(target_xyz[2]), relative_z=True)
                remaining -= dz
                commands += 1
            return dict(delta_z_mm=delta, commands=commands,
                        target_xyz=robot_pose(self.link.state())[0].tolist())
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise

    def transport_to_fixture(self, baseline, route_poses_base, speed_percent, *, segment_limit_mm=100.,
                             placement_checkpoint=None):
        """Run the saved controller-blended route, then apply one fixture correction."""
        self.stage_report('Blended transport: validating route and fixture approach')
        validate_secondary_baseline(baseline, self.context)
        checkpoint = validate_placement_checkpoint(placement_checkpoint, self.context)
        from .production_profiles import ProductionProfileStore
        segment_limit_mm = ProductionProfileStore.validate_transport_segment_limit(segment_limit_mm)
        state = self.state(motion=True, capture_height=False)
        self.token, self.tool = state['token'], baseline['tool_signature']
        xyz, _yaw = validate_state(state, self.planar, capture_height=False,
                                   motion=True, tool=self.tool)
        if abs(xyz[2]-self.context['template']['capture_z_mm']) > .5:
            raise ValueError('Ascend to the original vision snapshot Z before transport')
        if 'blended_transport_route' not in (state.get('camera_motion_capabilities') or []):
            raise ValueError('Restart FR3/Cartesian Studio to load blended transport-route support')
        if segment_limit_mm != 100. and 'configurable_transport_limit' not in (state.get('camera_motion_capabilities') or []):
            raise ValueError('Restart FR3 Studio to load configurable transport segment travel limits')
        # The route terminates at the operator-taught approach pose, including
        # Z and orientation. Never silently substitute the image baseline pose
        # or rewrite the taught Z to pickup vision height.
        destination_pose = finite(checkpoint['tcp_base'], (6,))
        destination_base, destination_rpy = destination_pose[:3], destination_pose[3:]
        poses = [finite(pose, (6,)).tolist() for pose in route_poses_base]
        poses.append(destination_pose.tolist())
        previous = finite(state['tcp'], (6,))
        for index, pose in enumerate(poses, 1):
            distance = float(np.linalg.norm(np.asarray(pose[:3])-previous[:3]))
            if distance > segment_limit_mm:
                raise ValueError(f'Transport segment {index} is {distance:.1f} mm, over the {segment_limit_mm:g} mm limit; '
                                 'adjust Transport segment travel limit in the cycle page or add a waypoint')
            previous = np.asarray(pose)
        speed = float(speed_percent)
        if not math.isfinite(speed) or not 0. < speed <= 100.:
            raise ValueError('Transport TCP speed must be in (0, 100]%')
        already_at_destination = (not route_poses_base and
            np.linalg.norm(finite(state['tcp'], (6,))[:3]-destination_base) < .05 and
            orientation_error(state['tcp_rpy'], destination_rpy) <= .15)
        try:
            self.stage_report('Blended transport: already at fixture approach' if already_at_destination
                              else 'Blended transport: moving to fixture approach')
            if not already_at_destination:
                self.motion_in_flight = True
                options = {} if segment_limit_mm == 100. else {'segment_limit_mm': segment_limit_mm}
                response = self.link.move_blended_route(state, poses, speed, blend_radius_mm=10., **options)
            else:
                response = {'motion_id': None}
            deadline = self.clock()+240.
            motion_id = response.get('motion_id')
            if already_at_destination:
                self.motion_in_flight = False
            else:
                while self.clock() < deadline:
                    self.check_cancel()
                    live = self.link.state()
                    self.check_cancel()
                    if (live.get('token') != self.token or not live.get('fresh') or
                            not live.get('safe') or not live.get('real_robot') or
                            live.get('plane_signature') != self.planar['plane_signature'] or
                            live.get('tool_signature') != self.tool):
                        reasons = [reason for failed, reason in (
                            (live.get('token') != self.token, 'Studio session changed'),
                            (not live.get('fresh'), 'robot feedback is stale'),
                            (not live.get('safe'), 'controller safety/fault state is not ready'),
                            (not live.get('real_robot'), 'robot disconnected'),
                            (live.get('plane_signature') != self.planar['plane_signature'], 'workpiece plane changed'),
                            (live.get('tool_signature') != self.tool, 'verified TCP changed'),
                        ) if failed]
                        raise ValueError('Blended transport stopped: ' + '; '.join(reasons))
                    outcome = live.get('camera_motion') or {}
                    if outcome.get('id') == motion_id and outcome.get('status') == 'rejected':
                        self.motion_in_flight = False
                        raise ValueError('FR3 Studio rejected the blended transport: '+outcome.get('error', 'move rejected'))
                    if self.completed_feedback(state, live, motion_id):
                        final = np.asarray(live['tcp'], dtype=float)
                        if (np.linalg.norm(final[:3]-destination_base) > .2 or
                                orientation_error(final[3:], destination_rpy) > .3):
                            raise ValueError('Blended transport did not finish at the reviewed fixture approach pose')
                        self.motion_in_flight = False
                        break
                    self.pause(.15)
                else:
                    raise ValueError('Blended transport did not report completion within 240 seconds')
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise
        self.stage_report('Blended transport: completed; stationary fixture endpoint verified')
        self.stage_report('Secondary fixture correction: capturing, measuring and correcting')
        result = self.correct_secondary_fixture(baseline)
        self.stage_report('Secondary fixture correction: completed')
        return result

    def record_vision_reference(self):
        state = self.state()
        xyz, yaw = robot_pose(state)
        pivot, rpy = yaw_pivot_pose(self.planar)
        if np.linalg.norm(xyz-pivot) > .5 or orientation_error(state['tcp_rpy'], rpy) > .2:
            raise ValueError('Use 4 Return to initial vision position before recording the vision reference')
        return dict(xyz=xyz.tolist(), yaw_deg=yaw, tcp_base=list(state['tcp']),
                    token=state['token'], tool_signature=state['tool_signature'],
                    plane_signature=state['plane_signature'], fingerprint=self.context['fingerprint'])

    def teach(self, reference):
        if not reference or reference.get('fingerprint') != self.context['fingerprint']:
            raise ValueError('Record initial vision position with button 1 before capturing the template')
        self.token, self.tool = reference['token'], reference['tool_signature']
        reference_xyz = finite(reference['xyz'], (3,))
        def verify_pose(state):
            xyz, yaw = validate_state(state, self.planar, token=self.token, tool=self.tool)
            if (np.linalg.norm(xyz-reference_xyz) > .2 or
                    orientation_error(state['tcp_rpy'], reference['tcp_base'][3:]) > .2):
                raise ValueError('TCP moved from the recorded vision position; return with 4, then repeat 1 → 2')
            return xyz, yaw
        verify_pose(self.state())
        result, state = self.observe()
        xyz, yaw = verify_pose(state)
        # Every re-teach gets a new identity even at the same pose: the PCB may
        # have moved, so an old nozzle target must never silently be reused.
        target = dict(schema=1, workflow='vision-first', template_id=uuid.uuid4().hex,
                      fingerprint=self.context['fingerprint'],
                      center_px=np.asarray(result['center_px']).tolist(), angle_deg=float(result['angle_deg']),
                      scale_px_per_mm=float(result['scale_px_per_mm']),
                      capture_xyz=xyz.tolist(), capture_yaw_deg=yaw,
                      capture_tcp_base=list(state['tcp']),
                      tool_signature=self.tool, plane_signature=self.planar['plane_signature'],
                      capture_z_mm=self.planar['calibration']['calibration_z_mm'],
                      xy_tolerance_mm=self.xy_tolerance, yaw_tolerance_deg=self.yaw_tolerance)
        if 'matrix' in result:
            target['matrix'] = np.asarray(result['matrix']).tolist()
        return target, result

    def apply_pickup_offset(self, offset):
        """Apply the taught camera-to-pickup transform at the current vision pose."""
        validate_pickup_offset(offset, self.context.get('template'))
        if offset['fingerprint'] != self.context['fingerprint']:
            raise ValueError('Teach a nozzle target for the current production calibration first')
        state = self.state(motion=True)
        self.token, self.tool = state['token'], offset.get('tool_signature')
        xyz, yaw = validate_state(state, self.planar, motion=True, tool=self.tool)
        if offset.get('plane_signature') != self.planar['plane_signature']:
            raise ValueError('Pickup offset belongs to a different workpiece plane')
        capture_z = float(self.planar['calibration']['calibration_z_mm'])
        saved_z = finite([offset.get('capture_z_mm')], (1,))[0]
        if abs(saved_z-capture_z) > .01:
            raise ValueError('Pickup offset vision Z differs from the current planar calibration')
        from_yaw, yaw_delta = finite(
            [offset['from_yaw_deg'], offset['yaw_delta_deg']], (2,))
        delta = finite([offset['dx_mm'], offset['dy_mm']], (2,))
        # Apply the camera-to-nozzle transform relative to the aligned pose.
        # The stored absolute surface Z is intentionally excluded: this action
        # moves XY/yaw only, preserving the live, verified vision height.
        # Compute the final XY/yaw target once for one controller-interpolated MoveL.
        delta = rotation(wrapped(yaw-from_yaw)) @ delta
        target_xyz = xyz + np.r_[delta, 0.]
        target_yaw = yaw + yaw_delta
        # A valid nozzle target can share the reference XY/yaw (e.g. only its
        # surface Z differs). This is not a controller motion: do not send a
        # sub-minimum MoveL or enter the ambiguous-command STOP path.
        if np.linalg.norm(delta) < .05 and abs(yaw_delta) <= 1e-4:
            return dict(xyz=xyz.tolist(), yaw_deg=yaw, target_xyz=target_xyz.tolist(),
                        target_yaw_deg=float(target_yaw), steps=0, capture_z_mm=capture_z,
                        held_z_mm=float(xyz[2]), applied_xy_mm=[0., 0.], skipped=True,
                        offset_distance_mm=float(np.linalg.norm(delta)),
                        offset_yaw_deg=float(yaw_delta))
        capabilities = state.get('camera_motion_capabilities') or []
        if not {'single_nozzle_offset', 'motion_outcomes'}.issubset(capabilities):
            raise ValueError('Restart FR3/Cartesian Studio for single-move nozzle offsets, then reconnect')
        held_z = float(xyz[2])
        try:
            self.check_cancel()
            self.motion_in_flight = True
            response = self.link.move_relative(
                state, *delta, expected_z_mm=capture_z, z_tolerance_mm=.5,
                yaw_delta_deg=yaw_delta, require_capture_pose=True,
                coordinate_frame='workpiece', motion_kind='taught_nozzle_offset')
            self.wait_move(state, target_xyz, target_yaw, response.get('motion_id'))
            xyz, yaw = robot_pose(self.state(motion=True))
            return dict(xyz=xyz.tolist(), yaw_deg=yaw, target_xyz=target_xyz.tolist(),
                        target_yaw_deg=float(target_yaw), steps=1, capture_z_mm=capture_z,
                        held_z_mm=held_z, applied_xy_mm=delta.tolist())
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise

    def align_and_apply_pickup_offset(self, offset, *, plan_only=False, capture_height=True):
        """Compose one image correction with the taught nozzle transform.

        The virtual aligned pose is never commanded. Its yaw rotates the taught
        XY vector before adding it to the image correction. Only the resulting
        nozzle pose is sent; arrival is checked using robot feedback, with no
        post-move image, convergence loop, or rolling-shutter settling delay.
        """
        # Height reuse is restricted to the explicitly reviewed fixture-teaching
        # planner. Ordinary combined execution retains the saved-Z interlock.
        if not capture_height and not plan_only:
            raise ValueError('Alternate capture height requires the fixture teaching planner')
        template = self.context.get('template')
        validate_pickup_offset(offset, template)
        if offset['fingerprint'] != self.context['fingerprint']:
            raise ValueError('Teach a nozzle target for the current production calibration first')
        state = self.state(motion=True, capture_height=capture_height)
        self.token, self.tool = state['token'], offset['tool_signature']
        validate_state(state, self.planar, motion=True, tool=self.tool, capture_height=capture_height)
        if not {'single_nozzle_offset', 'motion_outcomes'}.issubset(
                state.get('camera_motion_capabilities') or []):
            raise ValueError('Restart FR3/Cartesian Studio for single-move nozzle offsets, then reconnect')
        capture_z = float(self.planar['calibration']['calibration_z_mm'])
        if abs(offset['capture_z_mm']-capture_z) > .01:
            raise ValueError('Pickup offset vision Z differs from the current planar calibration')
        result, captured = self.observe(motion=True, capture_height=capture_height)
        xyz, yaw = robot_pose(captured)
        scale = finite([result['scale_px_per_mm'], template['scale_px_per_mm']], (2,))
        if np.any(scale <= 0.) or abs(scale[0]/scale[1]-1.) > .05:
            raise ValueError('PCB scale differs from template by more than 5%; check height and detection')
        correction_delta = correction(self.planar, template, result, yaw)
        vision_xy = finite(correction_delta['xy_mm'], (2,))
        vision_yaw = correction_delta['yaw_deg']
        self.report(dict(result=result, iteration=0, **correction_delta))
        if np.max(np.abs(vision_xy)) > 20.00001 or abs(vision_yaw) > 20.00001:
            raise ValueError('PCB correction is outside the ±20 mm XY / ±20° yaw capture range')
        aligned_yaw = yaw + vision_yaw
        nozzle_xy = rotation(wrapped(aligned_yaw-offset['from_yaw_deg'])) @ finite(
            [offset['dx_mm'], offset['dy_mm']], (2,))
        move_xy = vision_xy + nozzle_xy
        move_yaw = wrapped(vision_yaw + offset['yaw_delta_deg'])
        # Individual transforms can be valid but their sum too large. Never
        # clip or split the requested combined move: reject before dispatch.
        if np.linalg.norm(move_xy) > 100. or abs(move_yaw) > 20.:
            raise ValueError(f'Combined move is {np.linalg.norm(move_xy):.3f} mm XY / '
                             f'{move_yaw:+.3f}° yaw; exceeds the single-move 100 mm / ±20° limit')
        current = self.state(motion=True, capture_height=capture_height)
        now_xyz, now_yaw = robot_pose(current)
        if np.linalg.norm(now_xyz-xyz) > .05 or abs(wrapped(now_yaw-yaw)) > .1:
            raise ValueError('Robot moved after capture; start the combined move again')
        target_xyz = xyz + np.r_[move_xy, 0.]
        target_yaw = yaw + move_yaw
        summary = dict(target_xyz=target_xyz.tolist(), target_yaw_deg=float(target_yaw),
                       held_z_mm=float(xyz[2]), vision_xy_mm=vision_xy.tolist(),
                       vision_yaw_deg=float(vision_yaw), applied_xy_mm=move_xy.tolist(),
                       applied_yaw_deg=float(move_yaw), post_checked=False,
                       initial_center_error_mm=correction_delta['center_error_mm'],
                       initial_yaw_error_deg=correction_delta['angle_error_deg'])
        if plan_only:
            return dict(summary, captured_state=captured)
        if np.linalg.norm(move_xy) < .05 and abs(move_yaw) <= 1e-4:
            return dict(summary, skipped=True, steps=0)
        try:
            self.check_cancel()
            self.motion_in_flight = True
            response = self.link.move_relative(
                captured, *move_xy, expected_z_mm=capture_z, z_tolerance_mm=.5,
                yaw_delta_deg=move_yaw, require_capture_pose=True,
                coordinate_frame='workpiece', motion_kind='taught_nozzle_offset')
            self.wait_move(captured, target_xyz, target_yaw, response.get('motion_id'), settle=False)
            return dict(summary, steps=1)
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise

    def wait_move(self, before, target_xyz, target_yaw, motion_id=None, *, settle=True,
                  expected_z_mm=None, relative_z=False):
        deadline, stable, previous_feedback = self.clock()+45., 0, before['feedback_time']
        if expected_z_mm is None:
            expected_z_mm = self.planar['calibration']['calibration_z_mm']
        start_xyz, start_yaw = robot_pose(before)
        while self.clock() < deadline:
            self.check_cancel()
            state = self.link.state()
            self.check_cancel()
            # Only a matching command in the same Studio session can prove
            # that no motion was sent. Stale outcomes must never suppress stop.
            outcome = state.get('camera_motion') or {}
            if (state.get('token') == self.token and motion_id is not None
                    and outcome.get('id') == motion_id and outcome.get('status') == 'rejected'):
                self.motion_in_flight = False
                raise ValueError('FR3 Studio did not send the correction: ' + outcome.get('error', 'Move rejected'))
            if (state.get('token') != self.token or not state.get('fresh') or not state.get('safe') or
                    state.get('plane_signature') != self.planar['plane_signature'] or
                    state.get('tool_signature') != self.tool):
                raise ValueError('Robot feedback/session/calibration changed during correction')
            xyz, yaw = robot_pose(state)
            if relative_z:
                # Descent/ascent intentionally changes Z. Intermediate feedback
                # must stay on the commanded vertical segment, not already be
                # at its endpoint. XY/yaw and final arrival remain constrained.
                low, high = sorted((float(start_xyz[2]), float(target_xyz[2])))
                if not low-.5 <= xyz[2] <= high+.5:
                    raise ValueError('Workpiece Z left the commanded descent/ascent segment')
                delta_xy = xyz[:2]-start_xyz[:2]
                xy_error = float(np.linalg.norm(delta_xy))
                yaw_delta = wrapped(yaw-start_yaw)
                if xy_error > RELATIVE_Z_TRACKING_XY_MM or abs(yaw_delta) > .15:
                    raise ValueError(
                        f'Workpiece XY/yaw changed during relative Z motion: '
                        f'ΔX={delta_xy[0]:+.4f} mm, ΔY={delta_xy[1]:+.4f} mm, '
                        f'XY drift={xy_error:.4f} mm (tracking limit {RELATIVE_Z_TRACKING_XY_MM:.4f} mm), '
                        f'Δyaw={yaw_delta:+.4f}° (limit ±0.1500°); '
                        f'Z start={start_xyz[2]:.4f}, measured={xyz[2]:.4f}, target={target_xyz[2]:.4f} mm; '
                        f'motion id={motion_id}, status={outcome.get("status", "unknown")}, '
                        f'stopped={state.get("controller_stopped")}')
            elif abs(xyz[2]-expected_z_mm) > .5:
                raise ValueError(f'Workpiece Z changed during correction (expected {expected_z_mm:.3f} mm)')
            command_completed = self.completed_feedback(before, state, motion_id)
            # Completion plus fresh stationary feedback is authoritative. A
            # looser in-flight envelope never permits an inaccurate endpoint,
            # nor should an already completed bad endpoint wait out 45 seconds.
            position_error = float(np.linalg.norm(xyz-target_xyz))
            endpoint_yaw_error = abs(wrapped(yaw-target_yaw))
            if relative_z and command_completed and (position_error > .1 or endpoint_yaw_error > .15):
                raise ValueError(
                    f'Relative Z endpoint outside tolerance: position error={position_error:.4f} mm '
                    f'(limit 0.1000 mm), yaw error={endpoint_yaw_error:.4f}° (limit 0.1500°); '
                    f'motion id={motion_id}')
            arrived = ((command_completed or motion_id is None) and state.get('capture_ready') and state.get('motion_ready') and
                       state.get('controller_stopped') and position_error <= .1 and endpoint_yaw_error <= .15)
            if state['feedback_time'] != previous_feedback:
                stable = stable+1 if arrived else 0
                previous_feedback = state['feedback_time']
            if arrived and (command_completed or (motion_id is None and stable >= 3)):
                self.motion_in_flight = False
                if settle:
                    self.pause(.3)  # rolling shutter: expose only after settled feedback
                return
            self.pause(.15)
        raise ValueError('Correction did not reach its target within 45 seconds')

    def align(self):
        template = self.context['template']
        if not template or template.get('schema') != 1 or template.get('fingerprint') != self.context['fingerprint']:
            raise ValueError('Teach a backtracking template for the saved production calibration first')
        # Python modules already loaded by Studio do not update when files on
        # disk change. Detect an older bridge before capture or dispatch, when
        # no move is in flight and no software stop needs to be requested.
        capabilities = self.link.state().get('camera_motion_capabilities') or []
        if not {'coordinated_xy_yaw', 'motion_outcomes'}.issubset(capabilities):
            raise ValueError('Restart FR3/Cartesian Studio to load coordinated XY/yaw support, '
                             'then reconnect and enable Cartesian motion. / '
                             '请重启 FR3/Cartesian Studio 以加载 XY/偏航同步运动功能，然后重新连接并启用笛卡尔运动。')
        state = self.state(motion=True)
        self.token, self.tool = state['token'], template['tool_signature']
        start_xyz, start_yaw = validate_state(state, self.planar, motion=True, tool=self.tool)
        previous_error, stagnant = None, 0
        try:
            for iteration in range(17):
                self.check_cancel()
                result, captured = self.observe(motion=True)
                xyz, yaw = robot_pose(captured)
                if abs(result['scale_px_per_mm']/template['scale_px_per_mm'] - 1.) > .05:
                    raise ValueError('PCB scale differs from template by more than 5%; check height and detection')
                delta = correction(self.planar, template, result, yaw)
                self.report(dict(result=result, iteration=iteration, **delta))
                xy = np.asarray(delta['xy_mm'])
                angle = delta['yaw_deg']
                if np.max(np.abs(xy)) > 20.00001 or abs(angle) > 20.00001:
                    raise ValueError('PCB correction is outside the ±20 mm XY / ±20° yaw capture range')
                if delta['center_error_mm'] <= self.xy_tolerance and abs(angle) <= self.yaw_tolerance:
                    return dict(result=result, corrections=iteration, **delta)
                if iteration == 16:
                    raise ValueError('Alignment did not converge after 16 bounded corrections')
                error = delta['center_error_mm'] + abs(angle)
                stagnant = stagnant+1 if previous_error is not None and error >= previous_error*.98 else 0
                if stagnant >= 4:
                    raise ValueError('Alignment is not converging; check calibration and PCB registration')
                previous_error = error
                # Recheck the measured capture pose immediately before sending;
                # no command may be based on an image from another TCP pose.
                state = self.state(motion=True)
                now_xyz, now_yaw = robot_pose(state)
                if np.linalg.norm(now_xyz-xyz) > .05 or abs(wrapped(now_yaw-yaw)) > .1:
                    raise ValueError('Robot moved after capture; start alignment again')
                move_yaw = 0.
                if abs(angle) > self.yaw_tolerance:
                    cap = min(10., float(state['rotation_travel_limit_deg']))
                    if cap < .1: raise ValueError('Increase the shared rotation travel limit in FR3 Studio')
                    move_yaw = float(np.clip(angle, -cap, cap))
                xy = translation_for_yaw(self.planar, template, result, yaw, move_yaw)
                cap = min(10., float(state['linear_travel_limit_mm']))
                if cap < .05: raise ValueError('Increase the shared linear travel limit in FR3 Studio')
                move_xy = xy * min(1., cap / max(np.linalg.norm(xy), 1e-9))
                target_xyz = xyz + np.r_[move_xy, 0.]
                target_yaw = yaw + move_yaw
                if (np.max(np.abs(target_xyz[:2]-start_xyz[:2])) > 20.00001 or
                        abs(wrapped(target_yaw-start_yaw)) > 20.00001):
                    raise ValueError('Cumulative correction exceeded ±20 mm XY / ±20° yaw')
                self.check_cancel()
                # HTTP timeout is ambiguous: the robot may have accepted the
                # command. Never retry it; request a stop on any in-flight error.
                self.motion_in_flight = True
                response = self.link.move_relative(state, *move_xy, expected_z_mm=template['capture_z_mm'],
                                                   z_tolerance_mm=.5, yaw_delta_deg=move_yaw, require_capture_pose=True)
                self.wait_move(state, target_xyz, target_yaw, response.get('motion_id'))
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted):
                self.motion_in_flight = False
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise

    def return_to_yaw_pivot(self):
        """Return to the exact first planar XY capture, the calibrated yaw pivot."""
        capabilities = self.link.state().get('camera_motion_capabilities') or []
        if 'planar_yaw_pivot_return' not in capabilities:
            raise ValueError('Restart FR3/Cartesian Studio to load reviewed yaw-pivot return support, then reconnect')
        target_xyz, target_rpy = yaw_pivot_pose(self.planar)
        state = self.link.state()
        self.token, self.tool = state.get('token'), state.get('tool_signature')
        validate_state(state, self.planar, capture_height=False, motion=True, tool=self.tool)
        before_xyz = finite(state['plane_xyz'], (3,))
        from .production_profiles import ProductionProfileStore
        limit = ProductionProfileStore.validate_return_travel_limit(
            self.context.get('return_travel_limit_mm', 100.))
        distance = float(np.linalg.norm(before_xyz-target_xyz))
        if distance > limit:
            raise ValueError(f'First planar XY capture is {distance:.1f} mm away, over the {limit:g} mm single-move limit; '
                             'adjust Return-to-vision travel limit in PCB backtracking or jog closer')
        if limit != 100. and 'configurable_vision_return' not in capabilities:
            raise ValueError('Restart FR3 Studio to load configurable return-to-vision travel limits')
        target_yaw = plane_yaw_from_pose(target_rpy, state['plane']['basis'])
        target_base_xyz = np.asarray(state['plane']['origin']) + np.asarray(state['plane']['basis']) @ target_xyz
        # Setup often starts at this exact capture pose. Do not send a zero
        # distance command that Studio correctly rejects below its move minimum.
        if (np.linalg.norm(before_xyz-target_xyz) < .05 and
                np.linalg.norm(finite(state['tcp'], (6,))[:3]-target_base_xyz) < .05 and
                orientation_error(state['tcp_rpy'], target_rpy) <= .15):
            self.check_cancel()
            return dict(pivot_xyz=target_xyz.tolist(), tcp_base=[*target_base_xyz, *target_rpy],
                        distance_mm=0., already_there=True)
        deadline, stable, previous_feedback = self.clock()+45., 0, state['feedback_time']
        try:
            self.check_cancel()
            self.motion_in_flight = True
            options = {} if limit == 100. else {'return_travel_limit_mm': limit}
            response = self.link.move_to_plane(state, target_xyz.tolist(), target_rpy.tolist(), **options)
            while self.clock() < deadline:
                self.check_cancel()
                current = self.link.state()
                self.check_cancel()
                outcome = current.get('camera_motion') or {}
                motion_id = response.get('motion_id')
                if (current.get('token') == self.token and motion_id is not None
                        and outcome.get('id') == motion_id and outcome.get('status') == 'rejected'):
                    self.motion_in_flight = False
                    raise ValueError('FR3 Studio did not send the yaw-pivot return: ' + outcome.get('error', 'Move rejected'))
                # Studio intentionally reports motion_ready=False while its
                # single-flight MoveL is active. Continue monitoring safety,
                # freshness and calibration without treating that expected
                # busy state as an interlock failure.
                if (current.get('token') != self.token or not current.get('fresh') or
                        not current.get('safe') or not current.get('real_robot') or
                        current.get('plane_signature') != self.planar['plane_signature'] or
                        current.get('tool_signature') != self.tool or
                        current.get('feedback_time') is None):
                    raise ValueError('Robot feedback/session/calibration changed during yaw-pivot return')
                xyz = finite(current['plane_xyz'], (3,))
                tcp = finite(current['tcp'], (6,))
                # Near-target feedback is published while the worker still
                # owns MoveL (its endpoint tolerance is tighter than ours).
                # Do not hand off to capture/3+5 until that exact command has
                # completed AND Studio permits the next camera operation.
                command_completed = self.completed_feedback(state, current, motion_id)
                arrived = ((command_completed or motion_id is None) and current.get('capture_ready') and current.get('motion_ready') and
                           np.linalg.norm(xyz-target_xyz) <= .1 and
                           np.linalg.norm(tcp[:3]-target_base_xyz) <= .1 and
                           orientation_error(tcp[3:], target_rpy) <= .15 and
                           abs(wrapped(robot_pose(current)[1]-target_yaw)) <= .15)
                if current['feedback_time'] != previous_feedback:
                    stable = stable+1 if current.get('controller_stopped') and arrived else 0
                    previous_feedback = current['feedback_time']
                if arrived and current.get('controller_stopped') and (command_completed or (motion_id is None and stable >= 3)):
                    self.motion_in_flight = False
                    return dict(pivot_xyz=target_xyz.tolist(), tcp_base=[*target_base_xyz, *target_rpy],
                                distance_mm=float(np.linalg.norm(before_xyz-target_xyz)))
                self.pause(.15)
            raise ValueError('Yaw-pivot return did not reach its target within 45 seconds')
        except Exception:
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'Yaw-pivot return failed; STOP request failed: {stop_error}. Use the physical stop.') from stop_error
            raise
