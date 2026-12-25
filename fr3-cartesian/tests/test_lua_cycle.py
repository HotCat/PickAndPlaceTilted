"""Offline Lua protocol and SDK-boundary regression tests; never connect hardware."""
import ctypes
import ctypes.util
import copy
import socket
import threading
import time
from types import SimpleNamespace
import numpy as np
import pytest
from fr3_cartesian import lua_cycle as lua


def execute_lua(text):
    """Use installed Lua runtime with mocked robot globals, no network or SDK."""
    name = ctypes.util.find_library('lua5.4')
    if not name: pytest.skip('Lua shared runtime unavailable')
    lib = ctypes.CDLL(name)
    lib.luaL_newstate.restype = ctypes.c_void_p
    lib.luaL_openlibs.argtypes = [ctypes.c_void_p]
    lib.luaL_loadstring.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
    lib.lua_pcallk.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_longlong, ctypes.c_void_p]
    lib.lua_tolstring.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(ctypes.c_size_t)]
    lib.lua_tolstring.restype = ctypes.c_char_p
    lib.lua_close.argtypes = [ctypes.c_void_p]
    state = lib.luaL_newstate()
    try:
        lib.luaL_openlibs(state)
        code = lib.luaL_loadstring(state, text.encode())
        if not code: code = lib.lua_pcallk(state, 0, 0, 0, 0, None)
        if code: raise RuntimeError(lib.lua_tolstring(state, -1, None).decode())
    finally: lib.lua_close(state)


@pytest.mark.parametrize('reuse', [False, True])
@pytest.mark.parametrize('probe,ignore,enabled', [(True,False,False),(False,False,True),(False,True,True),(False,True,False)])
def test_generated_lua_motion_io_order_and_probe(probe, ignore, enabled, reuse):
    count = 0 if probe else 3
    header = f'PLAN|123|{count}|1|{int(enabled)}|0|0|1|{int(ignore)}|0|0|1|2000|0'
    lines = [header]
    for i, action in enumerate([0,1,2][:count],1):
        lines.append('P|123|'+str(i)+'|'+'|'.join(['0']*12)+f'|9|-1|{action}')
    lines.append('GO|123')
    wire = '\\n'.join(lines)+'\\n'
    prelude = '''
local calls={}
function OpenSocketConnect(id) assert(id==0); return 1 end
function CloseSocketConnect(id) return 0 end
function SocketSend(id,data,block) assert(block==1); return 1 end
local wire="WIRE"
function SocketReceive(id,timeout,strategy)
  assert(strategy==0); local part=string.sub(wire,1,7); wire=string.sub(wire,8); return 1,part
end
function MoveL(...) local a={...}; assert(#a==33); assert(a[13]==1 and a[14]==0); assert(a[32]==100 and a[33]==0); calls[#calls+1]='M' end
function SetDO(id,level,smooth,thread) assert(id==0 and level==1 and smooth==0 and thread==0); calls[#calls+1]='O' end
function SetToolDO(...) error('wrong bank') end
function WaitDI(id,level,timeout,policy) assert(policy==0); calls[#calls+1]='I' end
function WaitToolDI(...) error('wrong bank') end
function WaitMs(ms) error('no configured dwell') end
'''.replace('WIRE', wire)
    expected = '' if probe else ('MMM' if not enabled else ('MMOM' if ignore else 'MMOIIM'))
    execute_lua(prelude+lua.source(0,'abcd',vacuum_allowed=enabled,reuse_connection=reuse)+f'\nassert(table.concat(calls)=="{expected}")')


def test_socket_transfer_fragmentation_and_unique_go():
    cfg = lua.settings({})
    cfg['host'], cfg['port'] = '127.0.0.1', 0
    ch = lua.Channel(cfg, '127.0.0.1', 'token')
    errors=[]; commands=[]
    def peer():
        try:
            with socket.create_connection(ch.server.getsockname(), timeout=2) as s:
                s.sendall(b'HELLO|1|to'); s.sendall(b'ken\n')
                f=s.makefile('rb')
                h=f.readline().decode().strip().split('|'); commands.append(h); n=h[1]
                s.sendall(f'HEADER|{n}\n'.encode())
                p=f.readline().decode().strip().split('|'); commands.append(p)
                s.sendall(f'POINT|{n}|1\nREADY|{n}\n'.encode())
                commands.append(f.readline().decode().strip().split('|'))
                s.sendall(f'DONE|{n}\n'.encode())
        except Exception as exc: errors.append(exc)
    t=threading.Thread(target=peer);t.start()
    try:
        ch.accept(lambda:None,time.monotonic()+2)
        ch.transfer(1,[dict(joints=[0]*6,pose=[0]*6,speed=9,blend=-1,action=0)],cfg['vacuum'],lambda:None)
    finally: ch.close();t.join(3)
    assert not errors and [c[0] for c in commands] == ['PLAN','P','GO']
    assert len(commands[0])==14 and len(commands[1])==18


def test_repeated_batches_share_socket_but_require_fresh_handshake_and_go():
    cfg=lua.settings({});cfg.update(host='127.0.0.1',port=0)
    ch=lua.Channel(cfg,'127.0.0.1','token')
    peer_stopped=threading.Event();errors=[];nonces=[]
    def peer():
        try:
            with socket.create_connection(ch.server.getsockname(),timeout=2) as s:
                f=s.makefile('rb')
                for _ in range(3):
                    s.sendall(b'HELLO|1|token\n')
                    header=f.readline().decode().strip().split('|');nonce=header[1]
                    nonces.append(nonce)
                    assert header[2]=='0' and header[4]=='0'
                    s.sendall(f'HEADER|{nonce}\nREADY|{nonce}\n'.encode())
                    assert f.readline()==f'GO|{nonce}\n'.encode()
                    s.sendall(f'DONE|{nonce}\n'.encode())
                assert f.read(1)==b''
                peer_stopped.set()
        except Exception as exc:errors.append(exc)
    t=threading.Thread(target=peer);t.start()
    try:
        for _ in range(3):
            ch.accept(lambda:None,time.monotonic()+2)
            timing=ch.transfer(1,[],cfg['vacuum'],lambda:None)
            assert ch.connection is not None and timing['go_to_done_s']>=0
        assert not peer_stopped.is_set()
    finally:ch.close();t.join(2)
    assert not errors and peer_stopped.is_set()
    assert len(set(nonces))==3


@pytest.mark.parametrize('reply', [b'HELLO|1|wrong\n', b'DONE|123\n', b''])
def test_retained_channel_rejects_stale_identity_or_disconnect(reply):
    cfg=lua.settings({});cfg.update(host='127.0.0.1',port=0)
    ch=lua.Channel(cfg,'127.0.0.1','token')
    ch.connection,peer=socket.socketpair()
    ch.connection.settimeout(.1)
    try:
        peer.sendall(reply);peer.shutdown(socket.SHUT_WR)
        with pytest.raises((ValueError,ConnectionError)):
            ch.accept(lambda:None,time.monotonic()+1)
        # No PLAN or GO is issued on a missing/wrong per-run HELLO.
        peer.setblocking(False)
        with pytest.raises(BlockingIOError):peer.recv(4096)
    finally:ch.close();peer.close()


@pytest.mark.parametrize('value', ['0', '-1', 'nil'])
def test_warm_receiver_never_reconnects_or_accepts_plan_after_failed_send(value):
    prelude = """
function OpenSocketConnect(...) error('Unexpected reconnect') end
function CloseSocketConnect(...) error('Unexpected close') end
function SocketSend(...) return VALUE end
function SocketReceive(...) error('Unexpected receive') end
function MoveL(...) error('Unexpected motion') end
function SetDO(...) error('Unexpected output') end
function WaitMs(...) error('Unexpected wait') end
""".replace('VALUE',value)
    execute_lua(prelude+lua.source(0,'abcd',vacuum_allowed=True,reuse_connection=True))


@pytest.mark.parametrize('operation', ['open', 'send'])
@pytest.mark.parametrize('value', ['0', '-1', 'nil'])
def test_qx_socket_success_is_exactly_one(operation, value):
    # Measured on V3.8.25-QX: open/send both return numeric 1, whereas the
    # current online manual says 0. Neither a missing return nor an error may
    # progress to plan reception. This also prevents a mock from hiding the bug.
    prelude = '''
function OpenSocketConnect(id) return OPEN end
function CloseSocketConnect(id) return 1 end
function SocketSend(...) return SEND end
function SocketReceive(...) error("Unexpected plan reception") end
function MoveL(...) error("Unexpected motion") end
function WaitMs(...) error("Unexpected wait") end
'''.replace('OPEN', value if operation=='open' else '1').replace('SEND', value if operation=='send' else '1')
    message = 'TCP connect failed' if operation=='open' else 'TCP send failed'
    if operation=='open':
        # Import-time socket stubs and a real disconnected socket must both
        # exit without ever accepting a plan, moving or writing outputs.
        execute_lua(prelude+lua.source(0, 'abcd', vacuum_allowed=False))
    else:
        with pytest.raises(RuntimeError, match=message):
            execute_lua(prelude+lua.source(0, 'abcd', vacuum_allowed=False))


def test_settings_reject_nonfinite_and_invalid_tool_channels():
    for cfg in ({'host':'127.0.0.1'}, {'vacuum':{'input_bank':1,'input_channel':2}},
                {'vacuum':{'ignore_confirmation':'yes'}}, {'vacuum':{'dwell_ms':float('nan')}}):
        with pytest.raises(ValueError): lua.settings(cfg)


def fake_session():
    state=dict(mode=1,tcp_verified=True,user=0,tool=1,tcp=[0,0,50,0,0,0],joints=[0]*6,
               workpiece_offset=[0]*6,tool_offset=[0]*6)
    cfg=lua.settings({'vacuum':{'enabled':True}})
    s=SimpleNamespace(lua_runtime=dict(config=cfg,verified=True),ready=lambda **kw:copy.deepcopy(state))
    calls=[]
    s.robot=SimpleNamespace(GetInverseKinRef=lambda *args: calls.append(args) or (0,[0]*6))
    return s,state,cfg,calls


def test_preflight_validates_all_points_before_execution_and_orientation_recheck(monkeypatch):
    s,state,cfg,calls=fake_session()
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    bounds=[[-200,200],[-200,200],[-10,200]]
    points=[dict(pose=[10,0,50,0,0,0],speed=9,blend=10),dict(pose=[20,0,50,0,0,0],speed=9,blend=-1)]
    dispatched=[]
    monkeypatch.setattr(lua,'execute',lambda *a,**kw:dispatched.append(a) or {})
    lua.sequence(s,points,plane,bounds,state['tcp'],cfg)
    assert len(calls)==2 and len(dispatched)==1
    assert dispatched[0][1][0]['blend']==2.5
    n=0
    def ready(**kw):
        nonlocal n
        n+=1; v=copy.deepcopy(state)
        if n==2:v['tcp'][5]=1
        return v
    s.ready=ready
    with pytest.raises(ValueError,match='changed during Lua preflight'):
        lua.sequence(s,points,plane,bounds,state['tcp'],cfg)
    assert len(dispatched)==1


def test_disconnect_stop_must_be_verified():
    for reply in ((0,False,500),(0,True,1000),(1,True,500)):
        s=SimpleNamespace(robot=SimpleNamespace(robot=SimpleNamespace(GetRobotStopOnComDisc=lambda _:reply)))
        with pytest.raises(ValueError):lua._assert_disconnect_stop(s)


def test_new_carrying_route_stops_rotation_corners_but_blends_middle(capsys):
    # Replay the taught poses from the 25 December 01:51 failure. This checks
    # dispatch policy, not the controller's dynamics (IK is mocked offline).
    s,state,cfg,_=fake_session()
    state['tcp']=[304.33005,333.67722,146.42756,179.98717,-.014897,-163.38475]
    poses=[
        [304.3331491,333.6760862,150.9075509,179.9871674,-.0148966,-163.3851929],
        [320.6617,319.2127,173.5892,179.9888,-.0142,-171.0349],
        [327.3975,266.5396,182.4111,179.9845,-.0093,-171.0352],
        [351.0288,199.5823,182.6069,179.9961,-.0231,-171.0347],
        [350.3508371,179.9294652,178.6087410,179.9707489,.00892639,-160.4950256],
    ]
    points=[dict(pose=p,speed=33 if i==0 else 60,blend=-1 if i in (0,4) else 10,
                 action=2 if i==0 else 0) for i,p in enumerate(poses)]
    original=copy.deepcopy(points)
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    planned=lua.prepare_points(s.robot,state,points,plane,[[-500,500]]*3,cfg,100)
    assert [p['blend'] for p in planned]==[-1,-1,10,-1,-1]
    assert points==original
    for before,after in zip(points,planned):
        for key in ('pose','speed','action'):assert before[key]==after[key]
    log=capsys.readouterr().err
    assert 'point 2 uses exact stop' in log and 'point 4 uses exact stop' in log


@pytest.mark.parametrize('orientations,expected', [
    ([0,1,1],-1),  # image-dependent incoming rotation
    ([0,0,1],-1),  # outgoing rotation into endpoint
    ([179.99,-179.99,179.99],2.5),  # Euler seam, only 0.02 deg physically
    ([0,.14,.28],2.5),  # each adjacent rotation is below the noise threshold
    ([0,.16,.16],-1),
])
def test_blend_guard_uses_both_segment_rotations(orientations,expected):
    s,state,cfg,_=fake_session()
    state['tcp'][3]=orientations[0]
    points=[dict(pose=[10*i,0,50,angle,0,0],speed=9,blend=10 if i==1 else -1)
            for i,angle in enumerate(orientations[1:],1)]
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    planned=lua.prepare_points(s.robot,state,points,plane,[[-200,200]]*3,cfg,100)
    assert planned[0]['blend']==expected
    assert planned[-1]['blend']==-1


def test_disconnect_stop_get_uses_official_sdk_array_argument():
    calls=[]
    def get(params):
        calls.append(params)
        return (0, 1, 500)
    s=SimpleNamespace(robot=SimpleNamespace(robot=SimpleNamespace(GetRobotStopOnComDisc=get)))
    lua._assert_disconnect_stop(s)
    assert calls == [[3]]


@pytest.mark.parametrize('bad_endpoint', [False, True])
def test_execute_requires_done_stationary_endpoint_and_restores_manual(monkeypatch, bad_endpoint):
    cfg=lua.settings({})
    log=[]
    state=dict(tcp=[1,0,50,0,0,0],mode=1,stopped=True,program_stopped=True)
    robot=SimpleNamespace(ip_address='192.168.58.2',robot_state_pkg=SimpleNamespace(robot_mode=1))
    robot.robot=SimpleNamespace(GetRobotStopOnComDisc=lambda port:(0,True,500))
    robot.ProgramLoad=lambda path:log.append('load') or 0
    robot.ProgramRun=lambda:log.append('run') or 0
    robot.ProgramStop=lambda:log.append('program-stop') or 0
    robot.StopMotion=lambda:log.append('motion-stop') or 0
    def mode(value):
        log.append(('mode',value));robot.robot_state_pkg.robot_mode=value;return 0
    robot.Mode=mode
    def feedback(verified,expected_mode):
        assert expected_mode==0
        return dict(state,tcp=([2,0,50,0,0,0] if bad_endpoint else state['tcp']),mode=0,feedback_received_at=time.monotonic())
    s=SimpleNamespace(robot=robot,slot=1,event_sink=None,route_feedback=feedback,
                      read=lambda:dict(state),lua_runtime=dict(config=cfg,path='/fruser/test.lua',token='abcd',versions=['QX'],verified=True))
    class Channel:
        def __init__(self,*a):log.append('listen')
        def accept(self,check,deadline):check();log.append('hello')
        def transfer(self,tool,points,io,check):check();log.append('done')
        def close(self):log.append('close')
    monkeypatch.setattr(lua,'Channel',Channel)
    if bad_endpoint:
        with pytest.raises(ValueError,match='endpoint tolerance'):
            lua.execute(s,[dict(pose=state['tcp'])],state)
        assert 'program-stop' in log and 'motion-stop' in log
        assert s.lua_runtime['verified'] is False
    else:
        result=lua.execute(s,[dict(pose=state['tcp'])],state)
        assert result['mode']==1 and result['lua_runtime']['verified']
    assert log.index('listen') < log.index('run')
    assert log[-1] == ('mode',1)
    if bad_endpoint:
        assert 'close' in log and '_channel' not in s.lua_runtime
    else:
        assert 'close' not in log and s.lua_runtime['_channel'] is not None
        assert '_channel' not in result['lua_runtime']


def test_preload_uploads_probe_with_actual_versions_and_no_vacuum(monkeypatch):
    cfg=lua.settings({'vacuum':{'enabled':True}})
    calls=[]; state=dict(mode=1,tcp_verified=True,user=0)
    r=SimpleNamespace(GetSoftwareVersion=lambda:(0,'FR3','v3.8.5.1','V3.8.25-QX'))
    r.robot=SimpleNamespace(SetRobotStopOnComDisc=lambda *a:calls.append(('disconnect',a)) or 0,
                            GetRobotStopOnComDisc=lambda _: (0,1,500))
    def upload(path):
        from pathlib import Path
        r.name=Path(path).name
        assert 'MoveL' in Path(path).read_text()
        calls.append(('upload',r.name));return 0
    r.LuaUpload=upload
    monkeypatch.setattr('fr3_cartesian.lua_transfer.upload', lambda robot, path: upload(path))
    def load(path):
        r.selected=path;calls.append(('load',path));return 0
    r.ProgramLoad=load
    r.GetLoadedProgram=lambda:(0,r.selected)
    old_channel=SimpleNamespace(close=lambda:calls.append(('old-close',)))
    s=SimpleNamespace(robot=r,ready=lambda **kw:state,sim=False,lua_runtime={'_channel':old_channel})
    probes=[]
    def execute(session,points,verified,probe=False):
        assert points==[] and probe is True
        assert session.lua_runtime['verified'] is False
        probes.append(session.lua_runtime['path'])
        session.lua_runtime['path']=session.lua_runtime['warm_path']
        return dict(state)
    monkeypatch.setattr(lua,'execute',execute)
    result=lua.preload(s,cfg)
    assert result['lua_runtime']['versions'][-1]=='V3.8.25-QX'
    assert result['lua_runtime']['verified'] is True
    assert [a[0] for a in calls]==['old-close','disconnect','upload','upload','load']
    assert calls[2][1].startswith('pickplace_')
    assert calls[1] == ('disconnect', ([3, 1, 500],))
    assert probes==['/fruser/'+calls[2][1],'/fruser/'+calls[3][1]]
    assert probes[1].endswith('_warm.lua')


@pytest.mark.parametrize('stage', ['upload', 'load', 'identity'])
def test_pre_execution_failure_is_recoverable_and_never_runs_program(monkeypatch, stage):
    from fr3_cartesian.messages import MoveRejected
    r=SimpleNamespace(GetSoftwareVersion=lambda:(0,'FR3','v4.0.2','V4.0.3-QX'))
    r.robot=SimpleNamespace(SetRobotStopOnComDisc=lambda _:0, GetRobotStopOnComDisc=lambda _:(0,1,500))
    def upload(robot,path):
        if stage=='upload': raise RuntimeError('port 20010 refused')
    monkeypatch.setattr('fr3_cartesian.lua_transfer.upload', upload)
    r.ProgramLoad=lambda _: -1 if stage=='load' else 0
    r.GetLoadedProgram=lambda:(0,'wrong.lua')
    s=SimpleNamespace(robot=r,sim=False,ready=lambda **kw:dict(mode=1,tcp_verified=True,user=0))
    monkeypatch.setattr(lua,'execute',lambda *a,**kw:pytest.fail('Must not execute on failed preparation'))
    with pytest.raises(MoveRejected,match='before execution'):
        lua.preload(s,{})
    assert s.lua_runtime is None


def test_execute_waits_for_confirmed_auto_before_program_run(monkeypatch):
    cfg=lua.settings({})
    log=[];clock=[0.];pkg=SimpleNamespace(robot_mode=1)
    def pause(delay):
        clock[0]+=delay
        if clock[0]>=.06:pkg.robot_mode=0
    monkeypatch.setattr(lua.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(lua.time,'sleep',pause)
    state=dict(tcp=[0]*6,stopped=True,program_stopped=True,mode=1)
    r=SimpleNamespace(ip_address='192.0.2.1',robot_state_pkg=pkg,
        robot=SimpleNamespace(GetRobotStopOnComDisc=lambda _:(0,1,500)),ProgramLoad=lambda _:0,
        Mode=lambda value:log.append(('mode',value)) or 0)
    def run():
        assert pkg.robot_mode==0 and clock[0]>=.06
        log.append('run');return 0
    r.ProgramRun=run
    def monitor(verified,expected_mode):
        assert pkg.robot_mode==expected_mode
        return dict(state,feedback_received_at=clock[0]+.001)
    s=SimpleNamespace(robot=r,slot=1,event_sink=None,route_feedback=monitor,read=lambda:state,
        lua_runtime=dict(config=cfg,path='/fruser/test.lua',token='test',versions=['QX'],verified=False))
    class Channel:
        def __init__(self,*a):pass
        def accept(self,*a):log.append('hello')
        def transfer(self,*a):log.append('done')
        def close(self):pass
    monkeypatch.setattr(lua,'Channel',Channel)
    lua.execute(s,[],state,probe=True)
    assert log==[('mode',0),'run','hello','done',('mode',1)]


@pytest.mark.parametrize('missing', ['SetRobotStopOnComDisc','GetRobotStopOnComDisc'])
def test_unsupported_disconnect_api_rejected_before_upload_or_program(monkeypatch,missing):
    import xmlrpc.client
    from fr3_cartesian.messages import MoveRejected
    def unavailable(*args):raise xmlrpc.client.Fault(-506,f"Method '{missing}' not defined")
    rpc=SimpleNamespace(SetRobotStopOnComDisc=unavailable if missing.startswith('Set') else lambda *a:0,
                        GetRobotStopOnComDisc=unavailable)
    robot=SimpleNamespace(robot=rpc,GetSoftwareVersion=lambda:(0,'FR3','v3.8.5.1','V3.8.25-QX'),
        LuaUpload=lambda *a:pytest.fail('No upload on unsupported firmware'),
        ProgramLoad=lambda *a:pytest.fail('No program load on unsupported firmware'))
    s=SimpleNamespace(robot=robot,sim=False,lua_runtime={'verified':True},
                      ready=lambda **kw:dict(mode=1,tcp_verified=True,user=0))
    monkeypatch.setattr(lua,'execute',lambda *a,**kw:pytest.fail('No execution on unsupported firmware'))
    with pytest.raises(MoveRejected,match=missing) as error:lua.preload(s,{})
    assert 'V3.8.25-QX' in str(error.value)
    assert s.lua_runtime is None


@pytest.mark.parametrize('error',[TimeoutError('RPC timeout'), __import__('xmlrpc.client',fromlist=['Fault']).Fault(-1,'unrelated fault')])
def test_ambiguous_preload_errors_are_not_marked_recoverable(error):
    from fr3_cartesian.messages import MoveRejected
    def fail(*args):raise error
    s=SimpleNamespace(sim=False,ready=lambda **kw:dict(mode=1,tcp_verified=True,user=0),
        robot=SimpleNamespace(GetSoftwareVersion=lambda:(0,'FR3','Web','QX'),
                              robot=SimpleNamespace(SetRobotStopOnComDisc=fail)))
    with pytest.raises(type(error)) as caught:lua.preload(s,{})
    assert not isinstance(caught.value,MoveRejected)


@pytest.mark.parametrize('stage', ['watchdog', 'load'])
def test_preparation_failure_invalidates_retained_channel_without_starting(stage):
    log=[]
    channel=SimpleNamespace(close=lambda:log.append('close'))
    robot=SimpleNamespace(robot=SimpleNamespace(GetRobotStopOnComDisc=lambda _:(0,stage!='watchdog',500)),
        ProgramLoad=lambda _: -1 if stage=='load' else 0,
        ProgramRun=lambda:pytest.fail('Must not run after preparation failure'))
    session=SimpleNamespace(robot=robot,lua_runtime=dict(config=lua.settings({}),
        path='/fruser/test.lua',verified=True,_channel=channel))
    with pytest.raises((ValueError,RuntimeError)):
        lua.execute(session,[],{},probe=True)
    assert log==['close']
    assert not session.lua_runtime['verified'] and '_channel' not in session.lua_runtime


def test_failed_warm_probe_closes_channel_and_never_verifies_runtime(monkeypatch):
    calls=[]
    state=dict(mode=1,tcp_verified=True,user=0)
    robot=SimpleNamespace(GetSoftwareVersion=lambda:(0,'FR3','v4.0.2','V4.0.3-QX'),
        robot=SimpleNamespace(SetRobotStopOnComDisc=lambda _:0,GetRobotStopOnComDisc=lambda _:(0,1,500)))
    def load(path):robot.selected=path;return 0
    robot.ProgramLoad=load
    robot.GetLoadedProgram=lambda:(0,robot.selected)
    monkeypatch.setattr('fr3_cartesian.lua_transfer.upload',lambda *a:None)
    session=SimpleNamespace(robot=robot,ready=lambda **kw:state,sim=False)
    def probe(s,points,verified,probe=False):
        assert probe and points==[] and not s.lua_runtime['verified']
        if s.lua_runtime['path'].endswith('_warm.lua'):
            raise ConnectionError('Warm HELLO missing')
        s.lua_runtime['_channel']=SimpleNamespace(close=lambda:calls.append('close'))
        s.lua_runtime['path']=s.lua_runtime['warm_path']
        return dict(state)
    monkeypatch.setattr(lua,'execute',probe)
    with pytest.raises(ConnectionError,match='Warm HELLO missing'):
        lua.preload(session,{})
    assert session.lua_runtime is None and calls==['close']


@pytest.mark.parametrize('reuse', [False,True])
@pytest.mark.parametrize('empty', ['nil','0','""'])
def test_qx_import_empty_first_receive_exits_without_motion_or_io(reuse,empty):
    prelude='''
local sends=0
function OpenSocketConnect(...) return 1 end
function CloseSocketConnect(...) error('Unexpected close') end
function SocketSend(id,data,block)
  sends=sends+1; assert(sends==1 and string.sub(data,1,6)=='HELLO|');return 1
end
function SocketReceive(...) return 1,EMPTY end
function MoveL(...) error('Unexpected motion') end
function SetDO(...) error('Unexpected output') end
function WaitMs(...) error('Unexpected wait') end
'''.replace('EMPTY',empty)
    execute_lua(prelude+lua.source(0,'abcd',vacuum_allowed=True,reuse_connection=reuse))


@pytest.mark.parametrize('count',[0,1])
def test_missing_data_after_plan_header_is_still_an_error(count):
    prelude='''
function OpenSocketConnect(...) return 1 end
function CloseSocketConnect(...) return 1 end
function SocketSend(...) return 1 end
local reads=0
function SocketReceive(...)
  reads=reads+1
  if reads==1 then return 1,'PLAN|123|COUNT|1|0|0|0|1|1|0|0|1|2000|0\\n' end
  return 1,nil
end
function MoveL(...) error('Unexpected motion') end
function SetDO(...) error('Unexpected output') end
function WaitMs(...) error('Unexpected wait') end
'''.replace('COUNT',str(count))
    with pytest.raises(RuntimeError,match='TCP receive failed'):
        execute_lua(prelude+lua.source(0,'abcd',vacuum_allowed=False,reuse_connection=True))


def endpoint_clock(monkeypatch):
    clock=[10.]
    monkeypatch.setattr(lua.time,'monotonic',lambda:clock[0])
    monkeypatch.setattr(lua.time,'sleep',lambda seconds:clock.__setitem__(0,clock[0]+seconds))
    return clock


def test_endpoint_waits_for_post_done_feedback_and_position_convergence(monkeypatch):
    clock=endpoint_clock(monkeypatch);target=[1,2,3,180,0,0];seen=[]
    def feedback():
        seen.append(clock[0])
        # An old stopped packet, then fresh but not-yet-settled feedback.
        return dict(tcp=target if clock[0]>10.03 else [0,2,3,180,0,0],
                    stopped=True,program_stopped=True,
                    feedback_received_at=9.99 if clock[0]<10.01 else clock[0])
    result=lua.wait_endpoint(feedback,target,10.)
    assert result['tcp']==target and 10.03<clock[0]<10.06
    assert len(seen)>1


@pytest.mark.parametrize('condition',['old','moving','program_running','position','angle'])
def test_endpoint_never_accepts_stale_moving_or_wrong_pose(monkeypatch,condition):
    clock=endpoint_clock(monkeypatch)
    target=[0,0,0,180,0,0]
    def feedback():
        return dict(tcp=[.11 if condition=='position' else 0,0,0,180,0,.16 if condition=='angle' else 0],
            stopped=condition!='moving',program_stopped=condition!='program_running',
            feedback_received_at=9. if condition=='old' else clock[0])
    with pytest.raises(ValueError,match='endpoint tolerance.*position error=.*orientation error='):
        lua.wait_endpoint(feedback,target,10.)
    assert 13.<=clock[0]<13.02


def test_endpoint_propagates_safety_fault_without_waiting(monkeypatch):
    clock=endpoint_clock(monkeypatch)
    def feedback():raise RuntimeError('Axis 6 speed fault')
    with pytest.raises(RuntimeError,match='Axis 6'):
        lua.wait_endpoint(feedback,[0]*6,10.)
    assert clock[0]==10.


def test_endpoint_accepts_wrapped_orientation_without_extra_dwell(monkeypatch):
    clock=endpoint_clock(monkeypatch)
    result=lua.wait_endpoint(lambda:dict(tcp=[0,0,0,-179.99,0,0],stopped=True,
        program_stopped=True,feedback_received_at=10.001),[0,0,0,179.99,0,0],10.)
    assert result['stopped'] and clock[0]==10.
