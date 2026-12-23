"""Preview ownership/lease for a persistent Studio-controlled production program."""
import copy
import hashlib
import json
import threading
import time
import uuid

from .controller_cycle import ControllerCycleRunner
from .controller_settings import settings
from .backtracking import validate_state, validate_placement_checkpoint
from .robot_link_client import RobotStudioLink, MotionNotAccepted


def route_recipe(route,speed,limit,checkpoint):
    return dict(poses=[*[list(p) for p in route],list(checkpoint['tcp_base'])],speed=float(speed),limit=float(limit))


def recipe_id(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


class ProductionLease:
    """Only this dialog renews its own Auto-session lease, including idle waits.

    No motion is sent by the lease. Losing Preview or closing this dialog lets
    Studio's watchdog stop the program. An unrelated session is never adopted.
    """
    def __init__(self,owner):
        self.owner=owner;self.done=threading.Event();self.token=None
        self.thread=threading.Thread(target=self.run,name='production-lease',daemon=True)
        self.thread.start()

    def run(self):
        link=RobotStudioLink()
        while not self.done.wait(.3):
            try:
                s=link.state();r=s.get('production') or {}
                if r.get('owner')!=self.owner:continue
                if self.token is None:self.token=s['token']
                if s['token']!=self.token:continue
                link.lua_request(s,'lua-heartbeat',owner=self.owner,production_id=r['id'])
            except Exception:
                pass  # Studio owns the bounded fail-stop, never auto-reconnect/run.

    def close(self):
        self.done.set()
        # No network operation is needed to guarantee expiry of the lease.
        # Dialog close also requests stop promptly if its same-session owner exists.
        try:
            link=RobotStudioLink();s=link.state();r=s.get('production') or {}
            if r.get('owner')==self.owner and (self.token is None or s['token']==self.token):link.stop()
        except Exception:pass


class ResidentCycleRunner(ControllerCycleRunner):
    def __init__(self,*args,owner=None,**kwargs):
        super().__init__(*args,**kwargs)
        self.owner=owner or uuid.uuid4().hex
        self.route=None

    def owned_state(self,state):
        r=state.get('production') or {}
        if not r:return state
        if r.get('owner')!=self.owner:raise ValueError('Production is owned by another camera window')
        if not state.get('production_ready'):raise ValueError('Production is not at a fresh stationary vision boundary')
        if not state.get('cartesian_enabled') or not state.get('axes_verified') or not state.get('camera_focus_authorized'):
            raise ValueError('Production camera motion permission was revoked')
        # Local adapter for shared vision math only. Studio's public ordinary
        # motion_ready remains false and every command must use the owned API.
        return dict(state,capture_ready=True,motion_ready=True,controller_stopped=True,capture_blockers=[])

    def state(self,motion=False,*,capture_height=True):
        self.check_cancel();state=self.owned_state(self.link.state())
        validate_state(state,self.planar,capture_height=capture_height,motion=motion,token=self.token,tool=self.tool)
        return state

    def request(self,action,**options):
        self.check_cancel()
        before=self.link.state()
        # A localhost timeout may happen after Studio accepted BEGIN/GO. Keep
        # it inside the uncertain-operation stop path, including initial BEGIN.
        self.motion_in_flight=True
        try:
            try:
                response=self.link.lua_request(before,action,owner=self.owner,**options)
            except MotionNotAccepted:
                self.motion_in_flight=False
                raise
            mid=response['motion_id']
            end=self.clock()+180.
            while self.clock()<end:
                self.check_cancel()
                live=self.link.state()
                if live['token']!=before['token']:raise ValueError('Studio session changed during production')
                r=live.get('production') or {}
                self.link.lua_request(live,'lua-heartbeat',motion_id=mid,owner=self.owner,production_id=r.get('id'))
                outcome=live.get('camera_motion') or {}
                if outcome.get('id')==mid:
                    if outcome.get('status') in ('failed','rejected'):
                        raise ValueError(outcome.get('error','Production operation failed'))
                    if outcome.get('status')=='completed':
                        if action not in ('lua-preload','lua-end'):
                            live=self.owned_state(live)
                        if not live.get('fresh') or not live.get('safe'):raise ValueError('Production completion feedback is not fresh/safe')
                        self.motion_in_flight=False
                        return live
                self.pause(.04)
            raise ValueError('Production operation timed out')
        except Exception:
            if self.motion_in_flight:self.link.stop()
            raise

    def dispatch(self,config,points=None,*,limit=100.,expected_state=None):
        if points is None:
            return self.request('lua-preload',config=settings(config),route=self.route)
        before=self.state(motion=True,capture_height=False)
        from .backtracking import orientation_error
        import numpy as np
        if expected_state is not None and (
            before['token']!=expected_state['token'] or before['tool_signature']!=expected_state['tool_signature'] or
            before['plane_signature']!=expected_state['plane_signature'] or
            np.linalg.norm(np.asarray(before['tcp'][:3])-expected_state['tcp'][:3])>.05 or
            orientation_error(before['tcp_rpy'],expected_state['tcp_rpy'])>.1):
            raise ValueError('Robot/calibration changed after production planning')
        r=before.get('production') or {}
        if r.get('owner')!=self.owner:raise ValueError('Start the owned production program before a phase')
        started=self.clock()
        result=self.request('lua-phase',production_id=r['id'],step=r['step']+1,
                            points=points,expected_tcp=before['tcp'],segment_limit_mm=limit)
        self.stage_report(f'Production phase {r["step"]+1}: {len(points)} points completed in '
                          f'{self.clock()-started:.3f} s including preflight and endpoint feedback; Lua remains running')
        return result

    def run_cycle(self,mode,cfg,descent,route,speed,limit,checkpoint):
        cycle_started=time.monotonic()
        if mode=='end':
            r=self.link.state().get('production') or {}
            if r.get('owner')!=self.owner:raise ValueError('No production session owned by this window')
            return self.request('lua-end',production_id=r['id'])
        checkpoint=validate_placement_checkpoint(checkpoint,self.context)
        self.route=route_recipe(route,speed,limit,checkpoint)
        initial=self.link.state()
        if 'controller_lua_resident_v3' not in initial.get('camera_motion_capabilities',[]):
            raise ValueError('Restart Studio for persistent production program support')
        if mode=='preload':
            return dict(lua_runtime=self.dispatch(cfg).get('lua_runtime'))
        runtime=initial.get('lua_runtime') or {}
        if runtime.get('protocol')!=3 or not runtime.get('verified') or runtime.get('recipe_id')!=recipe_id(self.route) or runtime.get('config')!=settings(cfg):
            raise ValueError('Preload the current production route/settings before starting')
        r=initial.get('production') or {}
        if not r:
            self.stage_report('Starting production Lua once; it will remain active through vision and button waits')
            started=self.clock()
            initial=self.request('lua-begin',config=settings(cfg),route=self.route)
            self.stage_report(f'Production startup: {self.clock()-started:.3f} s; reused by subsequent phases/cycles')
        elif r.get('owner')!=self.owner:
            raise ValueError('Production belongs to another window; end it there first')
        try:
            result=super().run_cycle(mode,cfg,descent,route,speed,limit,checkpoint)
            result['elapsed_seconds']=time.monotonic()-cycle_started
            self.stage_report('Production Lua remains active. Use End production → Manual mode before jogging.')
            return result
        except Exception:
            # A vision/planning failure while Lua waits must also end ownership.
            # Never leave a prepared program available after the job has failed.
            self.link.stop()
            raise
