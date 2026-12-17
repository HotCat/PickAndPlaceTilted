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
from pathlib import Path

import numpy as np

from .planar_affine import CameraIntrinsics, plane_yaw_from_pose


def rotation(degrees):
    a = math.radians(float(degrees))
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrapped(degrees):
    return (float(degrees) + 180.) % 360. - 180.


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


def correction(planar, target, observed, current_yaw):
    """Return robot yaw then XY correction, accounting for the camera lever arm.

    A yaw d rotates image vectors by B R(d) B^-1 about the fitted TCP-axis
    projection c. Predict that shift of the observed PCB center first; use the
    image-to-plane Jacobian at the *new* robot yaw to calculate translation.
    Thus translation does not incorrectly rotate about the image/PCB center.
    Execution re-images after yaw instead of trusting this prediction blindly.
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
    reference = SIFTReference.load(paths['sift'], board)
    recipe = json.loads(paths['anchors'].read_text())
    _probe_features(board, recipe)
    # Paths can change when a bundle is copied. Bind the template to geometry,
    # exact lens parameters, camera mode and taught feature assets, not paths.
    signature = dict(planar=planar['calibration'], plane=planar['plane_signature'],
                     camera=camera_identity, K=intrinsics.camera_matrix, D=intrinsics.distortion,
                     layer=data['board_layer'], camera_settings=data['camera_settings']['settings'],
                     cad=hashlib.sha256(paths['cad'].read_bytes()).hexdigest(),
                     sift=hashlib.sha256(paths['sift'].read_bytes()).hexdigest(),
                     anchors=recipe.get('probe_anchors'))
    fingerprint = hashlib.sha256(json.dumps(signature, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return dict(name=name, planar=planar, board=board, reference=reference, recipe=recipe,
                intrinsics=intrinsics, fingerprint=fingerprint, template=data.get('backtracking'))


def robot_pose(state):
    return finite(state['plane_xyz'], (3,)), plane_yaw_from_pose(state['tcp_rpy'], state['plane']['basis'])


def validate_state(state, planar, *, capture_height=True, motion=False, token=None, tool=None):
    if token is not None and state.get('token') != token:
        raise ValueError('FR3 Studio session changed; alignment cancelled')
    if not state.get('fresh') or not state.get('safe') or not state.get('real_robot'):
        raise ValueError('Fresh safe real-robot feedback is required')
    if state.get('plane_signature') != planar['plane_signature']:
        raise ValueError('Select the same workpiece plane used for planar calibration')
    if tool is not None and state.get('tool_signature') != tool:
        raise ValueError('The verified TCP changed; reteach the backtracking template')
    if not state.get('capture_ready') or (motion and not state.get('motion_ready')):
        raise ValueError('FR3 Studio must be stopped and ready; enable Cartesian motion and camera-window permission for alignment')
    if not state.get('tool_signature') or state.get('feedback_time') is None:
        raise ValueError('Restart the updated FR3 Studio to publish TCP identity and feedback timestamps')
    xyz, yaw = robot_pose(state)
    if capture_height and abs(xyz[2] - planar['calibration']['calibration_z_mm']) > .5:
        raise ValueError('Workpiece Z differs from the saved vision capture height (tolerance 0.5 mm)')
    return xyz, yaw


class AlignmentRunner:
    """Synchronous engine run on a worker; injectable camera/link for simulation tests."""
    def __init__(self, context, link, capture, report=lambda _: None, cancel=None,
                 xy_tolerance=.2, yaw_tolerance=.3, clock=time.monotonic, pause=time.sleep):
        self.context, self.link, self.capture, self.report = context, link, capture, report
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

    def state(self, motion=False):
        self.check_cancel()
        state = self.link.state()
        validate_state(state, self.planar, motion=motion, token=self.token, tool=self.tool)
        return state

    def observe(self, motion=False):
        from .probe_registration import estimate_probe_pose
        before = self.state(motion)
        frame = self.capture()
        after = self.state(motion)
        p0, y0 = robot_pose(before); p1, y1 = robot_pose(after)
        if np.linalg.norm(p1-p0) > .05 or abs(wrapped(y1-y0)) > .1:
            raise ValueError('Robot moved during camera exposure; discard this frame')
        result = estimate_probe_pose(frame, self.context['board'], self.context['intrinsics'],
                                    self.context['reference'], self.context['recipe'])
        # Registration can take longer than exposure. Recheck before reporting
        # convergence as well as before movement: a stale image must never
        # produce an "aligned" result after somebody has jogged the robot.
        measured = self.state(motion)
        p2, y2 = robot_pose(measured)
        if np.linalg.norm(p2-p1) > .05 or abs(wrapped(y2-y1)) > .1:
            raise ValueError('Robot moved during registration; discard this image result')
        return result, measured

    def teach(self, pickup):
        state = self.state()
        self.token = state['token']
        self.tool = pickup['tool_signature']
        validate_state(state, self.planar, token=pickup['token'], tool=self.tool)
        xyz, yaw = robot_pose(state)
        if (np.linalg.norm(xyz[:2]-finite(pickup['xyz'], (3,))[:2]) > .2 or
                abs(wrapped(yaw-pickup['yaw_deg'])) > .2):
            raise ValueError('Lift only Z from the taught pickup: XY/yaw must stay within 0.2 mm / 0.2°')
        result, state = self.observe()
        xyz, yaw = robot_pose(state)
        if np.linalg.norm(xyz[:2]-np.asarray(pickup['xyz'])[:2]) > .2 or abs(wrapped(yaw-pickup['yaw_deg'])) > .2:
            raise ValueError('XY/yaw changed after teaching pickup; teach again')
        target = dict(schema=1, fingerprint=self.context['fingerprint'],
                      center_px=np.asarray(result['center_px']).tolist(), angle_deg=float(result['angle_deg']),
                      scale_px_per_mm=float(result['scale_px_per_mm']),
                      pickup_xyz=pickup['xyz'], capture_xyz=xyz.tolist(), capture_yaw_deg=yaw,
                      tool_signature=self.tool, plane_signature=self.planar['plane_signature'],
                      capture_z_mm=self.planar['calibration']['calibration_z_mm'],
                      xy_tolerance_mm=self.xy_tolerance, yaw_tolerance_deg=self.yaw_tolerance)
        if 'matrix' in result:
            # Store the exact verified CAD transform for the live target overlay.
            target['matrix'] = np.asarray(result['matrix']).tolist()
        return target, result

    def wait_move(self, before, target_xyz, target_yaw):
        deadline, stable, previous_feedback = self.clock()+45., 0, before['feedback_time']
        while self.clock() < deadline:
            self.check_cancel()
            self.pause(.15)
            state = self.link.state()
            if (state.get('token') != self.token or not state.get('fresh') or not state.get('safe') or
                    state.get('plane_signature') != self.planar['plane_signature'] or
                    state.get('tool_signature') != self.tool):
                raise ValueError('Robot feedback/session/calibration changed during correction')
            xyz, yaw = robot_pose(state)
            if abs(xyz[2]-self.planar['calibration']['calibration_z_mm']) > .5:
                raise ValueError('Capture Z changed during correction')
            arrived = (state.get('motion_ready') and np.linalg.norm(xyz-target_xyz) <= .1 and
                       abs(wrapped(yaw-target_yaw)) <= .15)
            if state['feedback_time'] != previous_feedback:
                stable = stable+1 if arrived else 0
                previous_feedback = state['feedback_time']
            if stable >= 3:
                self.motion_in_flight = False
                self.pause(.3)  # rolling shutter: expose only after settled feedback
                return
        raise ValueError('Correction did not reach its target within 45 seconds')

    def align(self):
        template = self.context['template']
        if not template or template.get('schema') != 1 or template.get('fingerprint') != self.context['fingerprint']:
            raise ValueError('Teach a backtracking template for the saved production calibration first')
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
                move_yaw, move_xy = 0., np.zeros(2)
                if abs(angle) > self.yaw_tolerance:
                    cap = min(10., float(state['rotation_travel_limit_deg']))
                    if cap < .1: raise ValueError('Increase the shared rotation travel limit in FR3 Studio')
                    move_yaw = float(np.clip(angle, -cap, cap))
                else:
                    # At accepted yaw, center the currently observed image;
                    # don't apply the small residual yaw prediction a second time.
                    j, _, _ = calibration_geometry(self.planar)
                    xy = rotation(yaw-self.planar['calibration']['reference_yaw_deg']) @ j @ (
                        np.asarray(template['center_px'])-result['center_px'])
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
                self.link.move_relative(state, *move_xy, expected_z_mm=template['capture_z_mm'],
                                        z_tolerance_mm=.5, yaw_delta_deg=move_yaw, require_capture_pose=True)
                self.wait_move(state, target_xyz, target_yaw)
        except Exception as exc:
            if self.motion_in_flight:
                try:
                    self.link.stop()
                except Exception as stop_error:
                    raise RuntimeError(f'{exc}; STOP request failed: {stop_error}. Use the physical stop.') from exc
            raise
