"""Vision-boundary orchestration; each preloaded Lua batch owns its motion path.

The host computes geometry, never streams per-waypoint commands during a batch.
Fresh stationary feedback is still required for each image and completed batch.
"""
import math
import time
import numpy as np
from .backtracking import (AlignmentRunner, VisionFrameMoved, finite, orientation_error, rpy_matrix,
                           robot_pose, wrapped, yaw_pivot_pose,
                           validate_placement_checkpoint, validate_secondary_baseline)
from .robot_link_client import MotionNotAccepted
from .controller_settings import settings as normalize_settings


def pose_at(state, xyz, yaw_delta=0., rpy=None):
    """Convert a workpiece pose; yaw rotates about the calibrated plane normal."""
    basis = finite(state['plane']['basis'], (3, 3))
    base = finite(state['plane']['origin'], (3,)) + basis @ finite(xyz, (3,))
    if rpy is None:
        axis = basis[:, 2]
        axis = axis / np.linalg.norm(axis)
        x, y, z = axis
        skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
        a = math.radians(float(yaw_delta))
        turn = np.eye(3)*math.cos(a)+(1-math.cos(a))*np.outer(axis, axis)+math.sin(a)*skew
        matrix = turn @ rpy_matrix(state['tcp_rpy'])
        ry = math.asin(float(np.clip(-matrix[2, 0], -1., 1.)))
        if abs(math.cos(ry)) > 1e-8:
            rx, rz = math.atan2(matrix[2, 1], matrix[2, 2]), math.atan2(matrix[1, 0], matrix[0, 0])
        else:
            rx, rz = 0., math.atan2(-matrix[0, 1], matrix[1, 1])
        rpy = np.degrees([rx, ry, rz])
    return [*base.tolist(), *finite(rpy, (3,)).tolist()]


def point(pose, speed, blend=-1., action=0):
    return dict(pose=finite(pose, (6,)).tolist(), speed=float(speed), blend=float(blend), action=action)


def placement_settings(context, cfg, checkpoint):
    """Validate all taught destination prerequisites before a full cycle starts."""
    from .fixture_teaching import validate_settings
    teach = validate_settings(context.get('fixture_auto_calibration', {}))
    checkpoint = validate_placement_checkpoint(checkpoint, context)
    for key in ('seated', 'checkpoint'):
        if teach[key] is None:
            raise ValueError('Teach fixture seated Z and lifted checkpoint Z in PCB backtracking first')
        validate_placement_checkpoint(teach[key], context)
    if not normalize_settings(cfg)['vacuum']['enabled']:
        raise ValueError('Full placement requires configured vacuum output enabled')
    seated_z = float(teach['seated']['plane_xyz'][2])
    checkpoint_z = float(checkpoint['plane_xyz'][2])
    if abs(checkpoint_z-teach['checkpoint']['plane_xyz'][2]) > .1:
        raise ValueError('Placement checkpoint Z differs from taught lifted Z; reteach the fixture heights/checkpoint')
    if not .05 <= abs(checkpoint_z-seated_z) <= 100.:
        raise ValueError('Fixture placement descent must be 0.05–100 mm')
    return dict(seated_z_mm=seated_z, checkpoint_z_mm=checkpoint_z,
                speed_percent=teach['speed_percent'])


class ControllerCycleRunner(AlignmentRunner):
    def dispatch(self, config, points=None, *, limit=100., expected_state=None):
        started = self.clock()
        before = self.state(motion=True, capture_height=False)
        if expected_state is not None and (
                before['token'] != expected_state['token'] or
                before['tool_signature'] != expected_state['tool_signature'] or
                before['plane_signature'] != expected_state['plane_signature'] or
                np.linalg.norm(np.asarray(before['tcp'][:3])-expected_state['tcp'][:3]) > .05 or
                orientation_error(before['tcp_rpy'], expected_state['tcp_rpy']) > .1):
            raise ValueError('Robot or calibration moved since Lua batch planning; capture/plan again')
        self.token, self.tool = before['token'], before['tool_signature']
        if 'controller_lua_v1' not in before.get('camera_motion_capabilities', []):
            raise ValueError('Restart FR3 Studio for controller Lua support')
        cfg = normalize_settings(config)
        action = 'lua-preload' if points is None else 'lua-sequence'
        options = dict(config=cfg, expected_tcp=before['tcp'])
        if points is not None:
            options.update(points=points, segment_limit_mm=limit)
        accepted = False
        try:
            self.check_cancel()
            self.motion_in_flight = True
            response = self.link.lua_request(before, action, **options)
            accepted = True
            motion_id = response['motion_id']
            deadline = self.clock()+180.
            while self.clock() < deadline:
                self.check_cancel()
                self.link.lua_request(before, 'lua-heartbeat', motion_id=motion_id)
                live = self.link.state()
                if live.get('token') != self.token:
                    raise ValueError('Studio session changed during Lua operation')
                outcome = live.get('camera_motion') or {}
                if outcome.get('id') == motion_id and outcome.get('status') == 'rejected':
                    # A matching, same-session worker rejection is an explicit
                    # pre-dispatch outcome, unlike a failed/unknown operation.
                    self.motion_in_flight = False
                    raise MotionNotAccepted(outcome.get('error', 'Controller Lua operation rejected'))
                if outcome.get('id') == motion_id and outcome.get('status') == 'failed':
                    raise ValueError(outcome.get('error', 'Controller Lua operation failed'))
                if (not live.get('real_robot') or
                        live.get('plane_signature') != before['plane_signature'] or
                        live.get('tool_signature') != self.tool):
                    raise ValueError('Studio session, TCP or plane changed during Lua operation')
                # Upload and sequential IK can take seconds. Do not call stale
                # cached GUI state a live safety sample; the worker checks its
                # independent state stream before GO and throughout execution.
                if self.completed_feedback(before, live, motion_id):
                    target = before['tcp'] if points is None else points[-1]['pose']
                    if (np.linalg.norm(np.asarray(live['tcp'][:3])-target[:3]) > .1 or
                            orientation_error(live['tcp_rpy'], target[3:]) > .15):
                        raise ValueError('Lua endpoint feedback differs from the reviewed target')
                    self.motion_in_flight = False
                    self.stage_report(f'Lua {"preload" if points is None else str(len(points))+"-point batch"}: '
                                      f'completed in {self.clock()-started:.3f} s including planning and controller handoff')
                    return live
                self.pause(.15)
            raise ValueError('Controller Lua operation did not complete within 180 seconds')
        except Exception as exc:
            if isinstance(exc, MotionNotAccepted) and not accepted:
                self.motion_in_flight = False
            if self.motion_in_flight:
                self.link.stop()
            raise

    def observe(self, motion=False, *, partial=False, capture_height=True, secondary_baseline=None):
        identity = self.state(motion, capture_height=capture_height)
        for attempt in range(2):
            # A rejected exposure has sent no motion. Bind both attempts to the
            # same session/calibration, then reacquire rather than reuse its pose.
            live = self.state(motion, capture_height=capture_height)
            if any(live[key] != identity[key] for key in
                   ('token', 'tool_signature', 'plane_signature')):
                raise ValueError('Robot session or calibration changed before camera reacquisition')
            self._wait_for_exposure_stability(motion, partial=partial,
                                             capture_height=capture_height,
                                             window=.2 if attempt == 0 else .4)
            try:
                return super().observe(motion, partial=partial, capture_height=capture_height,
                                       secondary_baseline=secondary_baseline)
            except VisionFrameMoved as exc:
                if attempt or self.motion_in_flight:
                    raise
                # Only the typed, pre-correction feedback-drift rejection is
                # retryable here. Do not suppress SIFT, camera, permission or
                # ambiguous command failures, or widen the 0.05 mm / 0.1° gates.
                self.check_cancel()
                self.stage_report(f'{"Secondary" if partial else "Primary"} image discarded: {exc}. '
                                  'No correction sent; checking 0.4 s of stationary feedback '
                                  'and acquiring a new image (retry 1/1).')

    def _wait_for_exposure_stability(self, motion, *, partial, capture_height, window, label=None):
        # A controller stop flag alone does not prove an exposure was stationary.
        # Require distinct feedback over a short bounded window only at image
        # boundaries, never an arbitrary dwell between motion instructions.
        started = self.clock()
        deadline = started+3.
        anchor = self.state(motion, capture_height=capture_height)
        start = anchor['feedback_time']
        while self.clock() < deadline:
            self.pause(.05)
            live = self.state(motion, capture_height=capture_height)
            if any(live[key] != anchor[key] for key in
                   ('token', 'tool_signature', 'plane_signature')):
                raise ValueError('Robot session or calibration changed while waiting for camera exposure')
            p0, y0 = robot_pose(anchor); p1, y1 = robot_pose(live)
            if np.linalg.norm(p1-p0) > .025 or abs(wrapped(y1-y0)) > .05:
                anchor, start = live, live['feedback_time']
            elif live['feedback_time']-start >= window:
                self.stage_report(f'{label or ("Secondary exposure" if partial else "Primary exposure")} stability: '
                                  f'{self.clock()-started:.3f} s')
                return
        if label:
            raise ValueError(f'TCP did not stabilize for {label.lower()} within 3 seconds; no recovery move sent')
        raise ValueError('TCP did not stabilize for camera exposure within 3 seconds; no image correction sent')

    def run_cycle(self, mode, cfg, descent, route, speed, limit, checkpoint):
        self.stage_report(f'Lua {mode}: starting validation and planning')
        cfg = normalize_settings(cfg)
        if mode == 'preload':
            self.stage_report('Preloading receiver and probing actual controller APIs; no motion or I/O')
            live = self.dispatch(cfg)
            return dict(lua_runtime=live.get('lua_runtime'))
        full_placement = mode == 'full'
        placement = placement_settings(self.context, cfg, checkpoint) if full_placement else None
        if full_placement:
            mode = 'combined'
        if mode not in ('pickup', 'transport', 'combined'):
            raise ValueError('Unknown controller cycle mode')
        if not cfg['vacuum']['enabled'] and not cfg['vacuum']['ignore_confirmation']:
            raise ValueError('Disabled vacuum requires explicit confirmation bypass for supervised testing')
        if not cfg['vacuum']['enabled']:
            self.stage_report('Supervised Lua test: vacuum output DISABLED, confirmation IGNORED; secure the PCB manually')
        checkpoint = validate_placement_checkpoint(checkpoint, self.context)
        baseline = validate_secondary_baseline(self.context.get('secondary_vision'), self.context)
        self.tool = baseline['tool_signature']
        initial = self.state(motion=True, capture_height=False)
        self.token = initial['token']
        descent = float(descent)
        if not math.isfinite(descent) or not .05 <= abs(descent) <= 100.:
            raise ValueError('Relative pickup Z must be 0.05–100 mm')
        start = time.monotonic()
        if mode in ('pickup', 'combined'):
            state = self.state(motion=True, capture_height=False)
            xyz, rpy = yaw_pivot_pose(self.planar)
            return_limit = float(self.context.get('return_travel_limit_mm', 100.))
            if np.linalg.norm(np.asarray(state['plane_xyz'])-xyz) > return_limit:
                raise ValueError('First planar XY capture exceeds the profile return travel limit')
            angle = orientation_error(state['tcp_rpy'], rpy)
            if angle > 20.:
                raise ValueError('Plane alignment exceeds 20 degrees; align manually before the cycle')
            setup = []
            move_speed = float(state['cartesian_speed_percent'])
            if angle > .15:
                setup.append(point([*state['tcp'][:3], *rpy], move_speed))
            if np.linalg.norm(np.asarray(state['plane_xyz'])-xyz) >= .05:
                setup.append(point(pose_at(state, xyz, rpy=rpy), move_speed))
            if setup:
                self.stage_report('Lua: plane alignment and return to vision position')
                self.dispatch(cfg, setup, limit=return_limit, expected_state=state)
            self.stage_report('Primary vision: capture and plan combined 3 + 5')
            primary = self.align_and_apply_pickup_offset(self.context['pickup_offset'], plan_only=True)
            state = primary['captured_state']
            approach = pose_at(state, primary['target_xyz'], primary['applied_yaw_deg'])
            touch = np.array(approach)
            touch[:3] += np.asarray(state['plane']['basis'])[:, 2]*descent
            move_speed = float(state['cartesian_speed_percent'])
            points = [point(approach, move_speed), point(touch, move_speed, action=1)]
            if mode == 'combined':
                points.append(point(approach, move_speed, action=2))
        else:
            state = self.state(motion=True, capture_height=False)
            xyz = np.asarray(state['plane_xyz'], dtype=float)
            target = xyz + [0., 0., -descent]
            if abs(target[2]-self.context['template']['capture_z_mm']) > .5:
                raise ValueError('Transport ascent must return to the original vision snapshot Z')
            points = [point(pose_at(state, target), state['cartesian_speed_percent'], action=2)]
        if mode in ('transport', 'combined'):
            points.extend(point(pose, speed, blend=10.) for pose in route)
            points.append(point(checkpoint['tcp_base'], speed))
        # Validate the carrying portion against its own limit. The independently
        # bounded primary XY/relative Z stages do not borrow a larger route cap.
        carry_start = 3 if mode == 'combined' else 1
        if mode in ('transport', 'combined'):
            for i in range(carry_start, len(points)):
                if math.dist(points[i-1]['pose'][:3], points[i]['pose'][:3]) > limit:
                    raise ValueError('Carrying segment exceeds the profile transport travel limit')
        self.stage_report('Lua: executing reviewed motion batch; vacuum confirmation '+
                          ('BYPASSED by profile' if cfg['vacuum']['ignore_confirmation'] else 'required'))
        self.dispatch(cfg, points, limit=max(100., limit), expected_state=state)
        result = dict(elapsed_seconds=time.monotonic()-start)
        if mode in ('transport', 'combined'):
            result['correction'] = self.run_secondary_correction(cfg)
        if full_placement:
            result['placement'] = self.place_and_retract(cfg, placement)
        result['elapsed_seconds'] = time.monotonic()-start
        return result


    def run_secondary_correction(self, cfg):
        self.stage_report('Secondary vision: fresh stationary checkpoint capture')
        correction = self.correct_secondary_fixture(self.context['secondary_vision'], plan_only=True)
        if not correction['skipped']:
            state = correction['captured_state']
            target = pose_at(state, correction['target_xyz'], correction['applied_yaw_deg'])
            self.dispatch(cfg, [point(target, state['cartesian_speed_percent'])], limit=10., expected_state=state)
        return correction

    def place_and_retract(self, cfg, placement):
        """Keep the corrected XY/yaw while seating and retracting along plane Z."""
        state = self.state(motion=True, capture_height=False)
        xyz, _yaw = robot_pose(state)
        if abs(xyz[2]-placement['checkpoint_z_mm']) > .1:
            raise ValueError('Corrected TCP is not at the taught checkpoint Z; placement not sent')
        seated = xyz.copy()
        seated[2] = placement['seated_z_mm']
        lifted = xyz.copy()
        lifted[2] = placement['checkpoint_z_mm']
        # Keep the measured post-correction attitude, not the nominal route
        # attitude. Both vertical targets are preflighted together before GO.
        points = [point(pose_at(state, seated), placement['speed_percent'], action=3),
                  point(pose_at(state, lifted), placement['speed_percent'], action=0)]
        self.stage_report('Placement: descend at corrected XY/yaw → vacuum OFF at seated exact stop → retract to checkpoint Z')
        self.dispatch(cfg, points, limit=100., expected_state=state)
        return dict(seated_z_mm=float(seated[2]), checkpoint_z_mm=float(lifted[2]),
                    corrected_xy=xyz[:2].tolist(), release_commanded=True)
