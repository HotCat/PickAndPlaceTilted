"""Single-fixture teaching using coarse vision and the existing bounded Lua batch.

Only this planner permits capture away from the planar calibration's absolute
Z. Image scale, camera/TCP identity, stationary exposure, bounds and endpoint
checks remain mandatory. Never mutate the shared hand-eye calibration.
"""
import copy
import math
import numpy as np
from .backtracking import (build_placement_checkpoint, validate_placement_checkpoint,
                           validate_pickup_offset, robot_pose, wrapped)
from .controller_cycle import ControllerCycleRunner, pose_at, point
from .controller_settings import settings as lua_settings


def validate_settings(value):
    if not isinstance(value, dict):
        raise ValueError('Invalid fixture teaching settings')
    from .production_profiles import ProductionProfileStore
    result = dict(speed_percent=float(value.get('speed_percent', 3.)))
    if not math.isfinite(result['speed_percent']) or not 1 <= result['speed_percent'] <= 100:
        raise ValueError('Fixture teaching speed must be 1–100%')
    for key in ('seated', 'checkpoint'):
        record = value.get(key)
        result[key] = (None if record is None else
                       ProductionProfileStore.validate_placement_checkpoint(record))
    return result


def validate_teaching(context, state):
    cfg = validate_settings(context.get('fixture_auto_calibration', {}))
    validate_pickup_offset(context.get('pickup_offset'), context.get('template'))
    if context.get('reference') is None or not context.get('recipe'):
        raise ValueError('Teach/load the secondary SIFT reference and probe recipe before automatic fixture teaching')
    for key in ('seated', 'checkpoint'):
        if cfg[key] is None:
            raise ValueError('Record seated nozzle Z and checkpoint Z before automatic fixture teaching')
        validate_placement_checkpoint(cfg[key], context)
    seated = cfg['seated']['plane_xyz'][2]
    checkpoint = cfg['checkpoint']['plane_xyz'][2]
    start_z = float(state['plane_xyz'][2])
    descent, ascent = seated-start_z, checkpoint-seated
    # The plane normal can point either way: derive direction from taught Zs,
    # rather than assuming that positive workpiece Z is physically upward.
    if not .05 <= abs(descent) <= 100 or not .05 <= abs(ascent) <= 100 or descent*ascent >= 0:
        raise ValueError('Capture and checkpoint Z must be on the same side of seated Z; each vertical move must be 0.05–100 mm')
    io = lua_settings(context.get('cycle_settings', {}).get('lua'))
    if not io['vacuum']['enabled']:
        raise ValueError('Enable and configure vacuum output in Supervised pick/place cycle before automatic fixture teaching')
    if state.get('production'):
        raise ValueError('End production → Manual mode before automatic fixture teaching')
    if 'controller_lua_v1' not in state.get('camera_motion_capabilities', []):
        raise ValueError('Restart Studio with controller Lua support')
    return cfg, io


class FixtureTeachingRunner(ControllerCycleRunner):
    def run_fixture_teaching(self):
        initial = self.state(motion=True, capture_height=False)
        self.token, self.tool = initial['token'], self.context['template']['tool_signature']
        cfg, io = validate_teaching(self.context, initial)
        self.stage_report('Fixture teaching: prepare bounded Lua receiver (empty probe, no motion/I/O)')
        # Teaching has no existing destination/route requirement. Its dedicated
        # batch preload replaces any idle production preload; re-preload the
        # production route afterwards using the newly recorded checkpoint.
        self.dispatch(io)
        self.check_cancel()
        self.stage_report('Fixture teaching: primary 3 + 5 at current Z; saved absolute vision-Z check omitted')
        primary = self.align_and_apply_pickup_offset(
            self.context['pickup_offset'], plan_only=True, capture_height=False)
        state = primary['captured_state']
        cfg, io = validate_teaching(self.context, state)
        approach = pose_at(state, primary['target_xyz'], primary['applied_yaw_deg'])
        seated_xyz = np.asarray(primary['target_xyz'], dtype=float)
        seated_xyz[2] = cfg['seated']['plane_xyz'][2]
        lifted_xyz = seated_xyz.copy()
        lifted_xyz[2] = cfg['checkpoint']['plane_xyz'][2]
        touch = pose_at(state, seated_xyz, rpy=approach[3:])
        lift = pose_at(state, lifted_xyz, rpy=approach[3:])
        # All three poses are checked together by Studio (bounds, segment
        # length and continuous IK) before GO. Exact stops separate yaw, contact
        # and lift. Action 1 turns vacuum on AFTER contact; action 2 checks held
        # input BEFORE lift. Existing configured confirmation bypass/dwell apply.
        points = [point(approach, cfg['speed_percent']),
                  point(touch, cfg['speed_percent'], action=1),
                  point(lift, cfg['speed_percent'], action=2)]
        self.stage_report('Fixture teaching: align → seated Z → vacuum ON → checkpoint Z; confirmation ' +
                          ('BYPASSED' if io['vacuum']['ignore_confirmation'] else 'required'))
        self.dispatch(io, points, limit=100., expected_state=state)
        self.check_cancel()
        self.stage_report('Fixture teaching: stationary secondary image and measured checkpoint')
        baseline, result = self.record_secondary_baseline()
        live = self.state(capture_height=False)
        xyz, yaw = robot_pose(live)
        if (np.linalg.norm(xyz-np.asarray(baseline['capture_xyz'])) > .05 or
                abs(wrapped(yaw-baseline['capture_yaw_deg'])) > .1 or
                np.linalg.norm(np.asarray(live['tcp'][:3])-np.asarray(lift[:3])) > .1):
            raise ValueError('TCP moved after fixture baseline capture; teaching was not saved')
        # Derive checkpoint from the SAME measured exposure pose, rather than
        # another poll which could record a subtly different destination.
        measured = copy.deepcopy(live)
        measured.update(tcp=baseline['capture_tcp_base'], tcp_rpy=baseline['capture_tcp_base'][3:],
                        plane_xyz=baseline['capture_xyz'])
        checkpoint = build_placement_checkpoint(self.context, measured)
        return dict(secondary_vision=baseline, placement_checkpoint=checkpoint, result=result,
                    teaching_record=dict(seated_target_tcp_base=touch,
                                         seated_target_plane_xyz=seated_xyz.tolist(),
                                         capture_z_mm=primary['held_z_mm'],
                                         checkpoint_z_mm=float(lifted_xyz[2]),
                                         vacuum=copy.deepcopy(io['vacuum']),
                                         template_id=self.context['template']['template_id']))
