"""One owned Auto program, preloaded route, atomic plans and explicit Manual exit.

No ordinary jog/SDK motion may run while this owner is active. Lua waits between
batches; Studio monitors fresh feedback and supplies idle heartbeats. Preview's
separate lease is enforced by the GUI. Neither timeout nor failure replays GO.
"""
from collections import deque
import hashlib
import json
import math
import secrets
import sys
import time
from pathlib import Path
import tempfile
import numpy as np

from . import lua_cycle as batch
from .geometry import rotation
from .messages import MoveRejected, ProductionPlanStale


def recipe(value):
    value = value or {}
    poses = value.get('poses', [])
    if not isinstance(poses, list) or not 1 <= len(poses) <= 49:
        raise ValueError('Preload requires the carrying route and placement checkpoint (1–49 points)')
    from .geometry import vector
    poses = [vector(p, 6).tolist() for p in poses]
    speed, limit = float(value['speed']), float(value['limit'])
    if not math.isfinite(speed) or not 0 < speed <= 100 or not math.isfinite(limit) or not 1 <= limit <= 1000:
        raise ValueError('Invalid production route speed/travel limit')
    return dict(poses=poses, speed=speed, limit=limit)


def identity(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def source(config, token, cached):
    """Same uploaded program handles all stages; parsing never executes a partial plan."""
    prefix = batch.source(config['socket_id'], token, vacuum_allowed=config['vacuum']['enabled'])
    prefix = prefix[:prefix.index('-- QX LuaUpLoadUpdate')].replace('#pending > 4096','#pending > 65536')
    rows = []
    for p in cached:
        rows.append('{'+','.join(str(float(v)) for v in [*p['joints'], *p['pose'], p['speed'], p['blend'], p['action']])+'}')
    io = config['vacuum']
    config_lua = '\nlocal cached={'+','.join(rows)+'}\n'
    for key, value in io.items():
        config_lua += 'local '+key+'='+('true' if value is True else 'false' if value is False else str(value))+'\n'
    return prefix+config_lua+RESIDENT


RESIDENT = r'''
-- Verify the configured I/O functions during the empty compatibility probe,
-- without calling them. A missing function must fail before any touchdown.
if enabled then
    local output=output_bank==0 and "SetDO" or "SetToolDO"
    if type(_G[output])~="function" then error("Missing Lua API: "..output) end
    if not ignore_confirmation then
        local input=input_bank==0 and "WaitDI" or "WaitToolDI"
        if type(_G[input])~="function" then error("Missing Lua API: "..input) end
    end
end
-- Import-time QX socket stubs must return without accepting any motion plan.
if OpenSocketConnect(sid)~=1 then return end
send("HELLO|3|"..token)
local first=line(true)
if first==nil then return end
local begin=fields(first)
if #begin~=2 or begin[1]~="BEGIN" then error("Missing production BEGIN") end
local nonce=begin[2]
integer(nonce,1,2147483647)
send("STARTED|"..nonce)
local next_step=1
while true do
    local h=fields(line())
    if h[1]=="PING" and #h==2 and h[2]==nonce then
        -- PC idle heartbeat. No motion, output, or implicit repeat.
    elseif h[1]=="END" and #h==2 and h[2]==nonce then
        send("ENDED|"..nonce)
        return
    else
        if #h~=4 or h[1]~="BATCH" or h[2]~=nonce or integer(h[3],1,1000000)~=next_step then error("Invalid production batch") end
        local count=integer(h[4],0,52)
        local points={}
        for i=1,count do
            local f=fields(line())
            local p={}
            if f[1]=="C" and #f==3 then
                local index=integer(f[2],1,#cached)
                for k=1,15 do p[k]=cached[index][k] end
                p[14]=num(f[3],-1,25)
                if p[14]>cached[index][14] then error("Cached blend cannot increase") end
            elseif f[1]=="P" and #f==16 then
                for k=1,12 do p[k]=num(f[k+1],-100000,100000) end
                p[13]=num(f[14],0.01,100)
                p[14]=num(f[15],-1,25)
                p[15]=integer(f[16],0,3)
            else error("Invalid production point") end
            if (i==count or p[15]~=0) and p[14]~=-1 then error("Endpoint/I/O must stop exactly") end
            if p[15]==3 and not enabled then error("Release requires enabled vacuum output") end
            if p[15]~=0 and not enabled and not ignore_confirmation then error("Disabled output requires confirmation bypass") end
            points[i]=p
        end
        send("READY|"..nonce.."|"..next_step)
        if line()~="GO|"..nonce.."|"..next_step then error("Missing single-use production GO") end
        for i,p in ipairs(points) do
            if p[15]==2 and enabled and not ignore_confirmation then
                if input_bank==0 then WaitDI(input_channel,confirmed_level,timeout_ms,0) else WaitToolDI(input_channel,confirmed_level,timeout_ms,0) end
            end
            MoveL(p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],p[12],
                  __TOOL__,0,p[13],0,100,p[14],0,0,0,0,0,0,0,0,0,0,0,0,0,100,0)
            if p[15]==1 and enabled then
                if output_bank==0 then SetDO(output_channel,active_level,0,0) else SetToolDO(output_channel,active_level,0,0) end
                if not ignore_confirmation then
                    if input_bank==0 then WaitDI(input_channel,confirmed_level,timeout_ms,0) else WaitToolDI(input_channel,confirmed_level,timeout_ms,0) end
                end
                if dwell_ms>0 then WaitMs(dwell_ms) end
            elseif p[15]==3 then
                -- Deliberate release at a seated exact-stop point only. The
                -- following retract has action 0: held DI must not gate it.
                if output_bank==0 then SetDO(output_channel,1-active_level,0,0) else SetToolDO(output_channel,1-active_level,0,0) end
            end
        end
        send("DONE|"..nonce.."|"..next_step)
        next_step=next_step+1
    end
end
'''


class Channel(batch.Channel):
    def _hello(self, check, deadline):
        if self.read(check, deadline) != 'HELLO|3|'+self.token:
            raise ValueError('Production program identity mismatch; preload again')

    def transfer_plan(self, nonce, step, planned, cached, monitor):
        # One send, one READY, one GO. Fixed carrying coordinates/joints are
        # referenced by index; they are not re-transmitted for each cycle.
        lines = [f'BATCH|{nonce}|{step}|{len(planned)}']
        for p in planned:
            match = next((i for i,c in enumerate(cached,1) if
                p['pose']==c['pose'] and p['speed']==c['speed'] and p['action']==c['action'] and
                p['blend']<=c['blend'] and max(abs(a-b) for a,b in zip(p['joints'],c['joints']))<=.01), None)
            if match:
                lines.append(f'C|{match}|{p["blend"]}')
            else:
                lines.append('|'.join(map(str,['P',*p['joints'],*p['pose'],p['speed'],p['blend'],p['action']])))
        self.connection.sendall(('\n'.join(lines)+'\n').encode('ascii'))
        self.expect(f'READY|{nonce}|{step}',monitor,time.monotonic()+5.)
        monitor()
        self.send(['GO',nonce,step])
        self.expect(f'DONE|{nonce}|{step}',monitor,time.monotonic()+120.)


def public(session):
    r=getattr(session,'production',None)
    if not r or r['owner']=='preload-probe':return None
    return dict(active=True,owner=r['owner'],id=r['id'],step=r['step'],waiting=r['waiting'],recipe_id=r['runtime']['recipe_id'])


def sample_motion_diagnostics(session):
    """Capture existing feedback before fault checks; never query or command RPC.

    Actual joint velocity is sampled by the host, not the controller's commanded
    velocity. A short overspeed peak may be absent, so these records locate a
    failure but must not be used as proof that the speed limit was not exceeded.
    """
    r = getattr(session, 'production', None)
    sample = getattr(session.robot, '_fr3_feedback_sample', None)
    if not r or sample is None:
        return
    try:
        pkg, received = sample
        if received == r.get('_diagnostic_received'):
            return
        record = dict(feedback_time=float(received), age_s=time.monotonic()-received,
                      errors=[int(pkg.main_code), int(pkg.sub_code)],
                      joints=[float(x) for x in pkg.jt_cur_pos],
                      tcp=[float(x) for x in pkg.tl_cur_pos],
                      actual_joint_speed_deg_s=[float(x) for x in pkg.actual_qd],
                      program_state=int(pkg.program_state), robot_state=int(pkg.robot_state))
        if not all(math.isfinite(x) for x in [record['feedback_time'], record['age_s'],
                   *record['joints'], *record['tcp'], *record['actual_joint_speed_deg_s']]):
            return
        # Copy ctypes arrays now: the SDK may replace its packet on another thread.
        r['_diagnostic_received'] = received
        r.setdefault('_motion_trace', deque(maxlen=12)).append(record)
        peaks = r.setdefault('_joint_speed_peaks', [0.]*6)
        for i, value in enumerate(record['actual_joint_speed_deg_s'][:6]):
            if math.isfinite(value):
                peaks[i] = max(peaks[i], abs(value))
    except (AttributeError, TypeError, ValueError):
        # Diagnostics cannot turn missing optional packet fields into a motion
        # failure or prevent the normal safety check/abort from running.
        return


def log_plan(step, state, planned):
    previous, joints = state['tcp'], state['joints']
    print(f'Production phase {step} start: tcp={previous}, joints={joints}', file=sys.stderr, flush=True)
    for index, p in enumerate(planned, 1):
        delta = np.asarray(p['joints'])-joints
        relative = rotation(previous[3:]).T @ rotation(p['pose'][3:])
        angle = math.degrees(math.acos(float(np.clip((np.trace(relative)-1.)/2., -1., 1.))))
        print(f'Production phase {step} point {index}: speed={p["speed"]:.1f}%, '
              f'blend={p["blend"]:.3f} mm, segment={math.dist(previous[:3],p["pose"][:3]):.3f} mm, '
              f'orientation={angle:.4f} deg, delta_joints={delta.tolist()}, '
              f'tcp={p["pose"]}, joints={p["joints"]}', file=sys.stderr, flush=True)
        previous, joints = p['pose'], p['joints']


def monitor(session):
    sample_motion_diagnostics(session)
    r=session.production
    if time.monotonic()>r['deadline']:
        raise ValueError('Production command exceeded its execution deadline')
    feedback=session.route_feedback(r['verified'],expected_mode=0)
    # A resident wait is an owned RUNNING program, never general motion-ready.
    if feedback['program_stopped']:
        raise ValueError('Production Lua program stopped unexpectedly')
    feedback['production']=public(session)
    if session.event_sink:session.event_sink(dict(event='move_state',result=feedback))
    return feedback


def stationary(session, target, after):
    """Program remains running; require new stopped TCP feedback at the target."""
    from .lua_cycle import wait_endpoint
    def sample():
        f=monitor(session)
        # Only adapt the helper's program-lifecycle predicate locally. Public
        # feedback continues to report that the owned program is RUNNING.
        return dict(f,program_stopped=True)
    result=wait_endpoint(sample,target,after)
    return dict(result,program_stopped=False,production=public(session))


def abort(session):
    from .worker import check
    r=getattr(session,'production',None)
    if not r:return
    sample_motion_diagnostics(session)
    try:
        if r.get('_motion_trace'):
            print('Production pre-abort motion diagnostics: '+json.dumps(dict(
                sampled_peak_actual_joint_speed_deg_s=r.get('_joint_speed_peaks'),
                recent_feedback=list(r['_motion_trace'])), allow_nan=False), file=sys.stderr, flush=True)
    except (TypeError, ValueError, OSError):
        pass  # Logging must never prevent the existing stop/Manual cleanup.
    try:
        pkg=session.robot.robot_state_pkg
        print('Production abort feedback: '+str({k:getattr(pkg,k,None) for k in
            ('main_code','sub_code','robot_mode','robot_state','program_state')}),file=sys.stderr,flush=True)
    except Exception:pass
    session.production=None
    session.lua_runtime['verified']=False
    for fn in (session.robot.ProgramStop,session.robot.StopMotion):
        try:check(fn(),'Production abort')
        except Exception:pass
    r['channel'].close()
    try:check(session.robot.Mode(1),'Manual after production abort')
    except Exception:pass


def tick(session):
    r=getattr(session,'production',None)
    if not r:return
    try:
        monitor(session)
        if r['waiting'] and time.monotonic()-r['ping_at']>.5:
            r['channel'].send(['PING',r['nonce']]);r['ping_at']=time.monotonic()
    except Exception:
        abort(session)
        raise


def prepare(session, config, route, plane, bounds):
    from .worker import check
    from .lua_transfer import upload
    cfg=batch.settings(config);route=recipe(route)
    if getattr(session,'production',None):raise MoveRejected('End production before preloading')
    previous=getattr(session,'lua_runtime',None)
    if previous and previous.get('_channel'):previous['_channel'].close()
    session.lua_runtime=None
    state=session.ready(motion=True)
    if session.sim or state['mode']!=1 or not state['tcp_verified'] or state['user']!=0:
        raise MoveRejected('Preload requires real stopped Manual robot, verified TCP and base workpiece 0')
    # Preload validates the fixed route itself; the image-dependent entry to
    # its first point is validated separately before every runtime GO.
    seed=dict(state,tcp=route['poses'][0])
    points=[dict(pose=p,speed=route['speed'],blend=10. if i<len(route['poses'])-1 else -1.,action=0)
            for i,p in enumerate(route['poses'])]
    cached=batch.prepare_points(session.robot,seed,points,plane,bounds,cfg,route['limit'])
    # First cached corner has no fixed incoming segment. Bound only its outgoing
    # segment here; runtime preflight clamps against the actual incoming length
    # and orientation. Never undo an exact stop chosen for outgoing rotation.
    if len(cached)>1 and cached[0]['blend']>=0:
        cached[0]['blend']=min(10.,math.dist(cached[0]['pose'][:3],cached[1]['pose'][:3])*.25)
    signature=dict(route=route,plane=plane,bounds=bounds,tool=state['tool'],tool_offset=state['tool_offset'])
    token=secrets.token_hex(16);name='production_'+token[:12]+'.lua'
    execution_attempted=False
    try:
        check(session.robot.robot.SetRobotStopOnComDisc([3,1,500]),'SetRobotStopOnComDisc')
        batch._assert_disconnect_stop(session)
        versions=session.robot.GetSoftwareVersion();check(versions,'GetSoftwareVersion')
        with tempfile.TemporaryDirectory(prefix='production-lua-') as directory:
            path=Path(directory)/name
            path.write_text(source(cfg,token,cached).replace('__TOOL__',str(int(state['tool']))))
            upload(session.robot,path)
        runtime=dict(config=cfg,token=token,path='/fruser/'+name,versions=list(versions[1:]),
                     verified=False,protocol=3,cached=cached,signature=signature,recipe_id=identity(route),vacuum_release=True)
        session.lua_runtime=runtime
        # Exact production receiver, zero-point batch: no action/I/O can run.
        execution_attempted=True
        begin(session,cfg,route,plane,bounds,'preload-probe',probe=True)
        r=session.production
        r['waiting']=False
        r['channel'].transfer_plan(r['nonce'],1,[],cached,lambda:monitor(session))
        r['step']=1
        stationary(session,state['tcp'],time.monotonic())
        r['waiting']=True
        result=end(session,'preload-probe',r['id'])
        runtime['verified']=True
        result['lua_runtime']=batch.public_runtime(session)
        return result
    except Exception as exc:
        if getattr(session,'production',None):abort(session)
        session.lua_runtime=None
        if execution_attempted:raise
        raise MoveRejected('Production preload failed; do not start a cycle: {detail}',detail=str(exc)) from exc


def begin(session,config,route,plane,bounds,owner,probe=False):
    from .worker import check
    if getattr(session,'production',None):raise MoveRejected('Production is already running')
    runtime=getattr(session,'lua_runtime',None)
    cfg=batch.settings(config);route=recipe(route)
    state=session.ready(motion=True)
    signature=dict(route=route,plane=plane,bounds=bounds,tool=state['tool'],tool_offset=state['tool_offset'])
    if (not runtime or runtime.get('protocol')!=3 or not(probe or runtime['verified']) or
        cfg!=runtime['config'] or signature!=runtime['signature']):
        raise MoveRejected('Production route, settings or calibration changed; preload again')
    if not isinstance(owner,str) or not 1<=len(owner)<=64 or owner=='preload-probe' and not probe:raise MoveRejected('Invalid production owner')
    if state['mode']!=1 or not state['tcp_verified'] or state['user']!=0:raise MoveRejected('Production start requires verified Manual state')
    batch._assert_disconnect_stop(session)
    check(session.robot.ProgramLoad(runtime['path']),'Load production')
    channel=Channel(cfg,session.robot.ip_address,runtime['token'])
    r=dict(owner=owner,id=secrets.token_hex(16),nonce=secrets.randbelow(2147483646)+1,
           channel=channel,runtime=runtime,verified=state,step=0,waiting=False,
           deadline=time.monotonic()+180.,ping_at=time.monotonic())
    session.production=r
    try:
        check(session.robot.Mode(0),'Auto production')
        deadline=time.monotonic()+2.
        while int(session.robot.robot_state_pkg.robot_mode)!=0 and time.monotonic()<deadline:time.sleep(.01)
        session.route_feedback(state,expected_mode=0)
        check(session.robot.ProgramRun(),'Start production')
        # Program-start feedback can trail HELLO. Verify safety while permitting
        # this one startup transition, then require running for the full session.
        channel.accept(lambda:session.route_feedback(state,expected_mode=0),time.monotonic()+8.)
        channel.send(['BEGIN',r['nonce']])
        channel.expect(f'STARTED|{r["nonce"]}',lambda:session.route_feedback(state,expected_mode=0),time.monotonic()+5.)
        deadline=time.monotonic()+2.
        while session.route_feedback(state,expected_mode=0)['program_stopped'] and time.monotonic()<deadline:time.sleep(.01)
        result=stationary(session,state['tcp'],time.monotonic())
        r['waiting']=True;r['deadline']=float('inf')
        return dict(result,production=public(session),lua_runtime=batch.public_runtime(session))
    except Exception:abort(session);raise


def check_planning_drift(expected, actual, config, *, during_ik=False):
    """Use one image-relative budget across dispatch and IK, never two allowances."""
    distance = math.dist(expected[:3], actual[:3])
    relative = rotation(expected[3:]).T @ rotation(actual[3:])
    angle = math.degrees(math.acos(float(np.clip((np.trace(relative)-1.)/2., -1., 1.))))
    detail = (f"position={distance:.4f} mm / {config['planning_position_tolerance_mm']:.2f} mm, "
              f"orientation={angle:.4f} deg / {config['planning_angle_tolerance_deg']:.2f} deg")
    print('Production pre-motion TCP drift'+(' after IK: ' if during_ik else ': ')+detail, file=sys.stderr, flush=True)
    if distance > config['planning_position_tolerance_mm'] or angle > config['planning_angle_tolerance_deg']:
        reason = 'TCP moved during production preflight' if during_ik else 'TCP moved since production planning'
        raise ProductionPlanStale(reason+'; acquire again ('+detail+')')


def phase(session,owner,production_id,step,points,expected_tcp,segment_limit_mm):
    from .geometry import vector
    r=getattr(session,'production',None)
    if not r or owner!=r['owner'] or production_id!=r['id'] or step!=r['step']+1 or not r['waiting']:
        raise MoveRejected('Production phase identity/sequence mismatch')
    if any(p.get('action') == 3 for p in points) and not r['runtime'].get('vacuum_release'):
        raise MoveRejected('Preload updated production Lua before vacuum release')
    try:
        batch._assert_disconnect_stop(session)
        monitor(session)
        state=session.read()
        if (state['mode']!=0 or not state['tcp_verified'] or state['user']!=0 or
                not state['safe'] or any(state['errors']) or not state['enabled'] or
                not np.allclose(state['tool_offset'],r['verified']['tool_offset'],atol=.001,rtol=0) or
                not np.allclose(state['workpiece_offset'],0.,atol=.001,rtol=0)):
            raise ValueError('Production tool/frame/safety changed')
        if not state['stopped']:raise ValueError('Production TCP is not stationary')
        expected=vector(expected_tcp,6)
        signature=r['runtime']['signature'];cfg=batch.settings(r['runtime']['config'])
        check_planning_drift(expected, state['tcp'], cfg)
        planned=batch.prepare_points(session.robot,state,points,signature['plane'],signature['bounds'],cfg,segment_limit_mm)
        # The chain starts at live joints even for cached points. This resolves
        # branch ambiguity before GO. Cache references require the same IK;
        # a different valid solution is transmitted explicitly, never substituted.
        monitor(session)
        live=session.read()
        if (live['tool']!=state['tool'] or live['user']!=0 or not live['tcp_verified'] or
                live['mode']!=0 or live['program_stopped'] or not live['stopped'] or
                not live['safe'] or any(live['errors']) or not live['enabled'] or
                not np.allclose(live['tool_offset'],state['tool_offset'],atol=.001,rtol=0) or
                not np.allclose(live['workpiece_offset'],state['workpiece_offset'],atol=.001,rtol=0)):
            raise ValueError('Production frame/safety changed during IK preflight')
        # Compare with the original captured pose, not the first preflight read:
        # otherwise two individually allowed changes could exceed the budget.
        check_planning_drift(expected, live['tcp'], cfg, during_ik=True)
        log_plan(step, state, planned)
        r['_motion_trace'] = deque(maxlen=12)
        r['_joint_speed_peaks'] = [0.]*6
        r.pop('_diagnostic_received', None)
        r['waiting']=False;r['deadline']=time.monotonic()+150.
        started=time.monotonic()
        r['channel'].transfer_plan(r['nonce'],step,planned,r['runtime']['cached'],lambda:monitor(session))
        result=stationary(session,planned[-1]['pose'],time.monotonic())
        r['step']=step;r['waiting']=True;r['deadline']=float('inf')
        print(f'Production phase {step} sampled peak actual joint speeds (deg/s): {r.get("_joint_speed_peaks")}', file=sys.stderr, flush=True)
        print(f'Production phase {step}: {len(planned)} points completed in {time.monotonic()-started:.3f} s; Lua remains running',file=sys.stderr,flush=True)
        return dict(result,production=public(session),lua_runtime=batch.public_runtime(session))
    except ProductionPlanStale:
        # No BATCH/GO was sent, and the phase counter/idle ownership is intact.
        # Re-verify live safety/stop before publishing the recoverable refusal.
        try:
            feedback = monitor(session)
            if not feedback['stopped'] or not r['waiting']:
                raise ValueError('Production is not stationary after stale-plan rejection')
        except Exception:
            abort(session)
            raise
        raise
    except Exception:abort(session);raise


def end(session,owner,production_id):
    from .worker import check
    r=getattr(session,'production',None)
    if not r or owner!=r['owner'] or production_id!=r['id'] or not r['waiting']:
        raise MoveRejected('Production exit requires the owning idle session')
    try:
        state=monitor(session)
        if not state['stopped']:raise ValueError('Wait for production TCP stop before Manual exit')
        r['channel'].send(['END',r['nonce']])
        r['channel'].expect(f'ENDED|{r["nonce"]}',lambda:session.route_feedback(r['verified'],expected_mode=0),time.monotonic()+5.)
        batch.wait_endpoint(lambda:session.route_feedback(r['verified'],expected_mode=0),state['tcp'],time.monotonic())
        check(session.robot.Mode(1),'Manual after production')
        deadline=time.monotonic()+2.
        while time.monotonic()<deadline:
            result=session.read()
            if result['mode']==1 and result['stopped'] and result['program_stopped']:
                r['channel'].close();session.production=None
                return dict(result,production=None,lua_runtime=batch.public_runtime(session))
            time.sleep(.01)
        raise ValueError('Manual restoration not confirmed')
    except Exception:abort(session);raise
