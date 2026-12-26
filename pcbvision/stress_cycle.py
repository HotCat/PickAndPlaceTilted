"""Repeatable supervised cycles using the existing persistent production Lua.

No new SDK motion owner, relaxed geometry checks or replay of ambiguous GO.
Recovery is limited to vision boundaries with verified stationary ownership.
"""
import math
import time

from .backtracking import (orientation_error, validate_placement_checkpoint,
                           validate_secondary_baseline, yaw_pivot_pose)
from .controller_cycle import placement_settings, point, pose_at
from .controller_settings import settings
from .resident_cycle import ResidentCycleRunner, route_recipe
from .robot_link_client import ProductionPlanStale


class StressCycleRunner(ResidentCycleRunner):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.vision_stage = None
        self.return_anchor = None
        self.recovered_home = False
        self.pcb_may_be_held = False
        self.placement_plan_rejected = False

    def configure(self):
        cycle = self.context['cycle_settings']
        self.cfg = settings(cycle['lua'])
        self.checkpoint = validate_placement_checkpoint(cycle['placement_checkpoint'], self.context)
        validate_secondary_baseline(self.context['secondary_vision'], self.context)
        placement_settings(self.context, self.cfg, self.checkpoint)
        self.descent = float(cycle['pickup_descent_mm'])
        if not math.isfinite(self.descent) or not .05 <= abs(self.descent) <= 100.:
            raise ValueError('Teach a valid relative pickup descent before starting')
        self.carry_route = cycle['route_poses_base']
        self.speed = cycle['speed_percent']
        self.limit = cycle['transport_segment_limit_mm']
        self.route = route_recipe(self.carry_route, self.speed, self.limit, self.checkpoint)
        self.tool = self.context['secondary_vision']['tool_signature']
        current = self.state(motion=True, capture_height=False)
        self.token = current['token']
        return current

    def prepare(self):
        """One empty compatibility probe, one BEGIN, then home in resident Auto."""
        self.configure()
        if self.link.state().get('production'):
            raise ValueError('End the previous production session before initialization')
        self.stage_report('Preloading reviewed route and persistent Lua; empty compatibility probe')
        self.dispatch(self.cfg)
        self.request('lua-begin', config=self.cfg, route=self.route)
        try:
            self.return_home(from_checkpoint=False)
        except Exception:
            # A rejected startup home must not leave an unattended Auto owner.
            if not self.motion_in_flight and not self._stop_requested:
                self.return_to_manual_after_failure()
            raise
        return dict(ready=True, message='Ready at initial vision position; Lua remains in Auto')

    def align_and_apply_pickup_offset(self, *args, **kwargs):
        self.vision_stage = 'primary'
        result = super().align_and_apply_pickup_offset(*args, **kwargs)
        self.return_anchor = pose_at(result['captured_state'], result['target_xyz'], result['applied_yaw_deg'])
        self.vision_stage = None
        return result

    def dispatch(self, config, points=None, **kwargs):
        if points and any(p.get('action') == 1 for p in points):
            # If the acknowledgment is lost, pickup may already have actuated.
            # Require an empty-nozzle acknowledgment after later reinitializing.
            self.pcb_may_be_held = True
        return super().dispatch(config, points, **kwargs)

    def run_secondary_correction(self, cfg):
        # This is reached only after confirmed ascent/carry completion.
        self.pcb_may_be_held = True
        self.vision_stage = 'secondary'
        result = super().run_secondary_correction(cfg)
        self.vision_stage = None
        return result

    def place_and_retract(self, cfg, placement):
        self.placement_plan_rejected = False
        try:
            return super().place_and_retract(cfg, placement)
        except ProductionPlanStale:
            # This typed rejection proves no GO was sent for the entire
            # seat/release/retract batch. The previous correction completed at
            # checkpoint height, so returning with the PCB held is admissible.
            # Never infer this from an error string, timeout or failed endpoint:
            # those may follow descent/release and require manual recovery.
            self.placement_plan_rejected = True
            raise

    def recover_idle_failure(self):
        if self.cancel.is_set() or (self.vision_stage not in ('primary', 'secondary')
                                   and not self.placement_plan_rejected):
            # Cancellation is never a request for a further return movement.
            return super().recover_idle_failure()
        if self.placement_plan_rejected:
            self.stage_report('Placement plan rejected before descent or vacuum release; '
                              'waiting for stable feedback before returning home with vacuum unchanged.')
            # A new home plan must not immediately use the same drifting
            # feedback that invalidated the placement plan. Keep the bounded
            # stationary check and normal home preflight/clearance limits.
            self._wait_for_exposure_stability(True, partial=True, capture_height=False,
                                             window=.4, label='Recovery planning')
        else:
            self.stage_report(f'{self.vision_stage.capitalize()} vision failed; returning home through the reviewed path')
        self.return_home(from_checkpoint=self.placement_plan_rejected or self.vision_stage == 'secondary')
        self.recovered_home = True
        return ('Returned to initial vision position; Lua remains running, connection retained. '
                + ('Vacuum unchanged; unload the held PCB and acknowledge nozzle empty before another pickup.'
                   if self.pcb_may_be_held else 'Ready to try again.'))

    def return_home(self, *, from_checkpoint):
        state = self.state(motion=True, capture_height=False)
        production = state.get('production') or {}
        if production.get('owner') != self.owner or not production.get('waiting'):
            raise ValueError('Home return requires this app’s stationary production session')
        xyz, rpy = yaw_pivot_pose(self.planar)
        home = pose_at(state, xyz, rpy=rpy)
        poses = []
        if from_checkpoint:
            # Rejoin the nominal lifted checkpoint before reversing the taught
            # carrying path. Never return directly across the workspace.
            if (math.dist(state['tcp'][:3], self.checkpoint['tcp_base'][:3]) > 10.1 or
                    orientation_error(state['tcp_rpy'], self.checkpoint['tcp_base'][3:]) > 10.15):
                raise ValueError('TCP is outside the corrected checkpoint envelope; return not sent')
            if self.return_anchor is None:
                raise ValueError('No verified pickup approach exists for the reverse carrying path')
            poses = [self.checkpoint['tcp_base'], *reversed(self.carry_route), self.return_anchor]
        poses.append(home)
        points = []
        previous = state['tcp']
        for index, pose in enumerate(poses):
            # Exact stops on the reverse path make its geometry easy to inspect;
            # they do not change the forward route's existing blending policy.
            cap = float(self.context['return_travel_limit_mm']) if index == len(poses)-1 else self.limit
            if math.dist(previous[:3], pose[:3]) > cap:
                raise ValueError(f'Home return segment exceeds the reviewed {cap:g} mm travel limit')
            if math.dist(previous[:3], pose[:3]) > .01 or orientation_error(previous[3:], pose[3:]) > .02:
                points.append(point(pose, self.speed))
            previous = pose
        if points:
            self.stage_report('Lua return: reverse carrying waypoints → pickup approach → initial vision position')
            self.dispatch(self.cfg, points, limit=max(self.limit, float(self.context['return_travel_limit_mm'])),
                          expected_state=state)
        arrived = self.state(motion=True, capture_height=False)
        if (math.dist(arrived['tcp'][:3], home[:3]) > .10 or
                orientation_error(arrived['tcp_rpy'], home[3:]) > .15):
            raise ValueError('Home endpoint was not verified')
        self.stage_report('Home verified. Persistent Lua remains in Auto; no program reload.')

    def full_cycle(self):
        self.recovered_home = False
        self.return_anchor = None
        self.vision_stage = None
        self.placement_plan_rejected = False
        self.configure()
        started = time.monotonic()
        result = self.run_cycle('full', self.cfg, self.descent, self.carry_route,
                                self.speed, self.limit, self.checkpoint)
        self.pcb_may_be_held = False  # Release command and retract both confirmed.
        try:
            self.return_home(from_checkpoint=True)
        except Exception:
            # A failed return is not a vision failure and must never rearm Run.
            self.stop_once()
            raise
        result['elapsed_seconds'] = time.monotonic()-started
        result['message'] = f"Full cycle + home completed in {result['elapsed_seconds']:.2f} s; ready for next cycle"
        return result
