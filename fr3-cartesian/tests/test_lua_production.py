"""No-hardware tests of persistent execution, cached routes and command ownership."""
import copy
import socket
import threading
import time
from types import SimpleNamespace
import pytest
from fr3_cartesian import lua_production as prod
from fr3_cartesian import lua_cycle as batch
from test_lua_cycle import execute_lua


def point(x=1,action=0,blend=-1):
    return dict(joints=[0]*6,pose=[x,0,50,180,0,0],speed=10,blend=blend,action=action)


def run_lua(records,expected,enabled=True,cached=None,expected_blends=None):
    wire='\\n'.join(records)+'\\n'
    prelude=r'''
local calls={}
local blends={}
local opens=0
function OpenSocketConnect(id) opens=opens+1;assert(opens==1);return 1 end
function CloseSocketConnect(id) error('No per-phase socket close') end
function SocketSend(id,data,block) assert(block==1);return 1 end
local wire="WIRE"
function SocketReceive(id,timeout,strategy)
  local pos=string.find(wire,"\n",1,true)
  if not pos then error('Unexpected read') end
  local result=string.sub(wire,1,pos);wire=string.sub(wire,pos+1);return 1,result
end
function MoveL(...) local a={...};assert(#a==33 and a[13]==1 and a[14]==0);calls[#calls+1]='M';blends[#blends+1]=a[18] end
function SetDO(id,level,smooth,thread) assert(id==0 and level==1);calls[#calls+1]='O' end
function SetToolDO(...) error('Wrong output bank') end
function WaitDI(...) calls[#calls+1]='I' end
function WaitToolDI(...) error('Wrong input bank') end
function WaitMs(...) error('No dwell') end
'''.replace('WIRE',wire)
    cfg=batch.settings({'vacuum':{'enabled':enabled,'ignore_confirmation':True}})
    lua=prod.source(cfg,'token',[point()] if cached is None else cached).replace('__TOOL__','1')
    # Source returns after END. Execute inside a function so assertions can
    # inspect the runtime after its normal return.
    assertions=f'assert(table.concat(calls)=="{expected}")'
    if expected_blends is not None:
        assertions+=f'\nassert(#blends=={len(expected_blends)})'
        for i,value in enumerate(expected_blends,1):assertions+=f'\nassert(blends[{i}]=={value})'
    execute_lua(prelude+'\nlocal function receiver()\n'+lua+'\nend\nreceiver()\n'+assertions)


def dynamic(p):
    return '|'.join(map(str,['P',*p['joints'],*p['pose'],p['speed'],p['blend'],p['action']]))


def test_one_program_runs_pickup_transport_secondary_and_waits_between():
    run_lua(['BEGIN|7','BATCH|7|1|2',dynamic(point()),dynamic(point(action=1)),'GO|7|1',
             'PING|7','PING|7','BATCH|7|2|2',dynamic(point(action=2)),'C|1|-1','GO|7|2',
             'BATCH|7|3|1',dynamic(point(2)),'GO|7|3','END|7'],'MMOMMM')


def test_empty_preload_probes_never_write_output_even_when_enabled():
    run_lua(['BEGIN|7','BATCH|7|1|0','GO|7|1','END|7'],'')


@pytest.mark.parametrize('records,reason',[
    (['BEGIN|7','BATCH|7|2|1'],'Invalid production batch'),
    (['BEGIN|7','BATCH|8|1|1'],'Invalid production batch'),
    (['BEGIN|7','BATCH|7|1|1','C|2|-1'],'Invalid numeric field'),
    (['BEGIN|7','BATCH|7|1|1',dynamic(point()),'GO|7|2'],'Missing single-use'),
    (['BEGIN|7','BATCH|7|1|1',dynamic(point(blend=5))],'Endpoint/I/O'),
    (['BEGIN|7','BATCH|7|1|1','C|1|1'],'Cached blend cannot increase'),
])
def test_malformed_stale_and_partial_batches_never_move(records,reason):
    with pytest.raises(RuntimeError,match=reason):run_lua(records,'')


def test_streaming_protocol_bulk_plan_cached_index_and_unique_phase():
    cfg=batch.settings({});cfg.update(host='127.0.0.1',port=0)
    channel=prod.Channel(cfg,'127.0.0.1','token');records=[];errors=[]
    cached=[point()]
    def peer():
        try:
            with socket.create_connection(channel.server.getsockname(),timeout=2) as sock:
                sock.sendall(b'HELLO|3|token\n');f=sock.makefile('rb')
                for step in (1,2):
                    for _ in range(3):records.append(f.readline().decode().strip())
                    sock.sendall(f'READY|7|{step}\n'.encode())
                    assert f.readline()==f'GO|7|{step}\n'.encode()
                    sock.sendall(f'DONE|7|{step}\n'.encode())
        except Exception as exc:errors.append(exc)
    thread=threading.Thread(target=peer);thread.start()
    try:
        channel.accept(lambda:None,time.monotonic()+2)
        for step in (1,2):channel.transfer_plan(7,step,[point(2),point()],cached,lambda:None)
    finally:channel.close();thread.join(3)
    assert not errors
    assert records[0]=='BATCH|7|1|2' and records[2]=='C|1|-1'
    assert records[3]=='BATCH|7|2|2' and records[5]=='C|1|-1'


def test_cached_ik_is_not_substituted_for_a_different_branch():
    channel=object.__new__(prod.Channel);sent=[]
    channel.connection=SimpleNamespace(sendall=sent.append)
    channel.expect=lambda *a:None;channel.send=lambda *a:None
    cached=[point()];changed=point();changed['joints'][5]=360.
    channel.transfer_plan(7,1,[changed],cached,lambda:None)
    assert b'\nP|' in sent[0] and b'\nC|' not in sent[0]


def test_runtime_exact_stop_reaches_lua_even_when_cached_route_blends():
    channel=object.__new__(prod.Channel);sent=[]
    channel.connection=SimpleNamespace(sendall=sent.append)
    channel.expect=lambda *a:None;channel.send=lambda *a:None
    cached=[point(blend=10)]
    channel.transfer_plan(7,1,[point(),point(2)],cached,lambda:None)
    records=sent[0].decode().splitlines()
    assert records[1]=='C|1|-1'
    run_lua(['BEGIN|7',*records,'GO|7|1','END|7'],'MM',cached=cached,expected_blends=[-1,-1])


@pytest.mark.parametrize('outgoing_yaw,expected_blend',[(0,2.5),(1,-1)])
def test_preload_first_corner_preserves_orientation_guard(monkeypatch,outgoing_yaw,expected_blend):
    from fr3_cartesian import lua_transfer
    from test_lua_cycle import fake_session
    s,state,cfg,_=fake_session();s.sim=False
    s.robot.robot=SimpleNamespace(SetRobotStopOnComDisc=lambda _ :0,
                                  GetRobotStopOnComDisc=lambda _ :(0,1,500))
    s.robot.GetSoftwareVersion=lambda :(0,'test')
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    route=dict(poses=[[10,0,50,0,0,0],[20,0,50,0,0,outgoing_yaw]],speed=60,limit=100)
    captured=[]
    def source(config,token,cached):captured.extend(copy.deepcopy(cached));return '-- test'
    def upload(*args):raise ValueError('Offline test stops before upload')
    monkeypatch.setattr(prod,'source',source)
    monkeypatch.setattr(lua_transfer,'upload',upload)
    with pytest.raises(prod.MoveRejected,match='Offline test stops before upload'):
        prod.prepare(s,cfg,route,plane,[[-200,200]]*3)
    assert captured[0]['blend']==expected_blend
    assert captured[-1]['blend']==-1


def test_recipe_identity_includes_checkpoint_speed_and_limit():
    a=dict(poses=[[0]*6],speed=10,limit=100)
    for change in (dict(speed=20),dict(limit=200),dict(poses=[[1]*6])):
        assert prod.identity(prod.recipe(a))!=prod.identity(prod.recipe(dict(a,**change)))


def test_phase_rejects_wrong_owner_id_step_without_go():
    session=SimpleNamespace(production=dict(owner='a',id='b',step=2,waiting=True))
    for owner,pid,step in [('x','b',3),('a','x',3),('a','b',2),('a','b',4)]:
        with pytest.raises(prod.MoveRejected,match='identity/sequence'):
            prod.phase(session,owner,pid,step,[],[0]*6,100)


def test_preload_public_state_hides_probe_ownership():
    s=SimpleNamespace(production=dict(owner='preload-probe'))
    assert prod.public(s) is None


def test_sdk_owner_reuses_one_program_and_restores_manual_only_on_end(monkeypatch):
    from fr3_cartesian.worker import Session
    cfg=batch.settings({'vacuum':{'ignore_confirmation':True}});cfg.update(host='127.0.0.1',port=0)
    monkeypatch.setattr(batch,'settings',lambda value:copy.deepcopy(cfg))
    plane=dict(name='p',reference='robot_base',points=[[0,0,0],[100,0,0],[0,100,0]])
    bounds=[[-200,200],[-200,200],[0,200]]
    route=dict(poses=[[10,0,50,180,0,0]],speed=10.,limit=100.)
    state=dict(tcp=[0,0,50,180,0,0],joints=[0]*6,mode=1,tool=1,user=0,tool_offset=[0]*6,
               workpiece_offset=[0]*6,tcp_verified=True,stopped=True,program_stopped=True,safe=True,errors=[0,0],enabled=True)
    log=[];errors=[];threads=[];created=[]
    original_channel=prod.Channel
    class TestChannel(original_channel):
        def __init__(self,*args):super().__init__(*args);created.append(self)
    monkeypatch.setattr(prod,'Channel',TestChannel)
    s=Session();s.sim=False;s.slot=1
    s.ready=lambda **kw:copy.deepcopy(state)
    s.read=lambda:copy.deepcopy(state)
    def feedback(verified,expected_mode=0):
        assert state['mode']==expected_mode
        return dict(copy.deepcopy(state),feedback_received_at=time.monotonic())
    s.route_feedback=feedback
    robot=SimpleNamespace(ip_address='127.0.0.1',robot_state_pkg=SimpleNamespace(robot_mode=1),
        robot=SimpleNamespace(GetRobotStopOnComDisc=lambda _:(0,1,500)),
        GetInverseKinRef=lambda *a:(0,[0]*6))
    def mode(value):state['mode']=value;robot.robot_state_pkg.robot_mode=value;log.append(('mode',value));return 0
    robot.Mode=mode;robot.ProgramLoad=lambda path:log.append('load') or 0
    def run():
        log.append('run');state['program_stopped']=False
        def peer():
            try:
                with socket.create_connection(created[-1].server.getsockname(),timeout=2) as sock:
                    sock.sendall(b'HELLO|3|test\n');f=sock.makefile('rb')
                    first=f.readline().decode().strip().split('|');nonce=first[1]
                    sock.sendall(f'STARTED|{nonce}\n'.encode())
                    while True:
                        h=f.readline().decode().strip().split('|')
                        if h[0]=='PING':continue
                        if h[0]=='END':
                            state['program_stopped']=True
                            sock.sendall(f'ENDED|{nonce}\n'.encode());return
                        assert h[0]=='BATCH'
                        step,count=h[2],int(h[3]);last=None
                        for _ in range(count):
                            p=f.readline().decode().strip().split('|')
                            last=route['poses'][0] if p[0]=='C' else list(map(float,p[7:13]))
                        sock.sendall(f'READY|{nonce}|{step}\n'.encode())
                        assert f.readline()==f'GO|{nonce}|{step}\n'.encode()
                        if last:state['tcp']=last
                        sock.sendall(f'DONE|{nonce}|{step}\n'.encode())
            except Exception as exc:errors.append(exc)
        t=threading.Thread(target=peer);threads.append(t);t.start();return 0
    robot.ProgramRun=run
    robot.ProgramStop=lambda:log.append('abort') or 0
    robot.StopMotion=lambda:log.append('stop') or 0
    s.robot=robot
    runtime=dict(protocol=3,verified=True,token='test',path='/fruser/prod.lua',versions=['QX'],config=cfg,
        signature=dict(route=route,plane=plane,bounds=bounds,tool=1,tool_offset=[0]*6),recipe_id=prod.identity(route),cached=[point(10)])
    s.lua_runtime=runtime
    try:
        begun=prod.begin(s,cfg,route,plane,bounds,'owner')
        pid=begun['production']['id']
        first=prod.phase(s,'owner',pid,1,[point(10)],state['tcp'],100)
        s.production['ping_at']=0;prod.tick(s)
        second=prod.phase(s,'owner',pid,2,[point(12)],state['tcp'],100)
        assert not second['program_stopped'] and second['production']['waiting']
        result=prod.end(s,'owner',pid)
        assert result['mode']==1 and result['program_stopped'] and result['production'] is None
        assert log==['load',('mode',0),'run',('mode',1)]
        assert first['production']['step']==1 and second['production']['step']==2
    finally:
        if s.production:prod.abort(s)
        for t in threads:t.join(3)
    assert not errors


def test_resident_fault_keeps_joint_diagnostics_before_safety_exception():
    pkg=SimpleNamespace(main_code=1,sub_code=28,jt_cur_pos=[1,2,3,4,90,114],
                        tl_cur_pos=[370,196,177,180,0,-161],actual_qd=[0,0,0,0,0,-99],
                        program_state=1,robot_state=2)
    def fault(*args,**kwargs):raise ValueError('controller fault')
    session=SimpleNamespace(production={'deadline':float('inf'),'verified':{}},
                            robot=SimpleNamespace(_fr3_feedback_sample=(pkg,time.monotonic())),
                            route_feedback=fault)
    with pytest.raises(ValueError,match='controller fault'):prod.monitor(session)
    row=session.production['_motion_trace'][-1]
    assert row['errors']==[1,28] and row['joints'][-1]==114
    assert session.production['_joint_speed_peaks'][-1]==99
    pkg.jt_cur_pos[-1]=0
    assert row['joints'][-1]==114  # snapshot owns its arrays
    prod.sample_motion_diagnostics(session)
    assert len(session.production['_motion_trace'])==1  # duplicate packet
    for i in range(20):
        session.robot._fr3_feedback_sample=(pkg,time.monotonic()+i)
        prod.sample_motion_diagnostics(session)
    assert len(session.production['_motion_trace'])==12


def test_plan_log_reports_real_orientation_not_euler_wrap(capsys):
    state=dict(tcp=[0,0,50,179.99,0,0],joints=[0,0,0,0,90,113])
    p=point();p.update(pose=[1,0,50,-179.99,0,0],joints=[0,0,0,0,90,117])
    original=copy.deepcopy(p)
    prod.log_plan(2,state,[p])
    output=capsys.readouterr().err
    assert 'orientation=0.0200 deg' in output and 'segment=1.000 mm' in output
    assert 'delta_joints=[0, 0, 0, 0, 0, 4]' in output
    assert p==original


@pytest.mark.parametrize('resident',[False,True])
@pytest.mark.parametrize('bank,active',[(0,0),(0,1),(1,0),(1,1)])
@pytest.mark.parametrize('seat_fails',[False,True])
def test_release_is_after_seated_arrival_before_retract(resident,bank,active,seat_fails):
    cfg=batch.settings({'vacuum':{'enabled':True,'output_bank':bank,'active_level':active}})
    if resident:
        records=['BEGIN|7','BATCH|7|1|2',dynamic(point(action=3)),dynamic(point(2)),'GO|7|1','END|7']
        source=prod.source(cfg,'token',[]).replace('__TOOL__','1')
    else:
        records=[f'PLAN|7|2|1|1|{bank}|0|{active}|0|0|0|1|2000|0']
        for i,p in enumerate([point(action=3),point(2)],1):
            records.append('|'.join(map(str,['P',7,i,*p['joints'],*p['pose'],p['speed'],p['blend'],p['action']])))
        records+=['GO|7']
        source=batch.source(0,'token')
    wire='\\n'.join(records)+'\\n'
    prelude=r'''
local calls={}
local wire="WIRE"
function OpenSocketConnect(...) return 1 end
function CloseSocketConnect(...) return 1 end
function SocketSend(...) return 1 end
function SocketReceive(...)
 local pos=string.find(wire,"\n",1,true);assert(pos)
 local result=string.sub(wire,1,pos);wire=string.sub(wire,pos+1);return 1,result
end
function MoveL(...)
 local a={...};assert(a[18]==-1);calls[#calls+1]='M'
 if SEAT_FAIL then error('seated arrival failed') end
end
function SetDO(c,v,...) assert(BANK==0 and c==0 and v==OFF);calls[#calls+1]='R' end
function SetToolDO(c,v,...) assert(BANK==1 and c==0 and v==OFF);calls[#calls+1]='R' end
function WaitDI(...) error('Do not wait for held input after release') end
function WaitToolDI(...) error('Do not wait for held input after release') end
function WaitMs(...) error('No release dwell configured') end
'''.replace('WIRE',wire).replace('BANK',str(bank)).replace('OFF',str(1-active)).replace('SEAT_FAIL','true' if seat_fails else 'false')
    expected='M' if seat_fails else 'MRM'
    execute_lua(prelude+'\nlocal function receiver()\n'+source+'\nend\nlocal ok,err=pcall(receiver)\n'+
                f'assert(ok=={str(not seat_fails).lower()},tostring(err));assert(table.concat(calls)=="{expected}",tostring(err)..table.concat(calls))')


def test_release_rejected_for_disabled_output_even_with_confirmation_bypass():
    with pytest.raises(RuntimeError,match='Release requires enabled'):
        run_lua(['BEGIN|7','BATCH|7|1|1',dynamic(point(action=3))],'',enabled=False)


def test_old_resident_preload_refuses_release_before_controller_calls():
    session=SimpleNamespace(production=dict(owner='a',id='b',step=0,waiting=True,runtime={}))
    with pytest.raises(prod.MoveRejected,match='Preload updated'):
        prod.phase(session,'a','b',1,[point(action=3)],point()['pose'],100)


def test_release_point_requires_enabled_output_and_exact_stop_in_host_preflight():
    from test_lua_cycle import fake_session
    s,state,cfg,_=fake_session()
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    points=[dict(pose=[10,0,50,0,0,0],speed=3,blend=5,action=3),
            dict(pose=[10,0,60,0,0,0],speed=3,blend=-1,action=0)]
    with pytest.raises(ValueError,match='exact stops'):
        batch.prepare_points(s.robot,state,points,plane,[[-200,200]]*3,cfg,100)
    points[0]['blend']=-1
    cfg['vacuum'].update(enabled=False,ignore_confirmation=True)
    with pytest.raises(ValueError,match='Release requires enabled'):
        batch.prepare_points(s.robot,state,points,plane,[[-200,200]]*3,cfg,100)


@pytest.mark.parametrize('during_ik',[False,True])
def test_stopped_tcp_drift_is_rejected_before_transfer_without_aborting(monkeypatch,during_ik):
    from fr3_cartesian.messages import ProductionPlanStale
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    state=dict(mode=0,tcp_verified=True,user=0,tool=1,safe=True,errors=[0,0],enabled=True,
               stopped=True,program_stopped=False,tool_offset=[0]*6,workpiece_offset=[0]*6,
               tcp=[0,0,50,0,0,0],joints=[0]*6)
    reads=[0];transfers=[];aborts=[]
    def read():
        reads[0]+=1;v=copy.deepcopy(state)
        # Each incremental change fits .10 mm, but their sum from the capture
        # does not. The second check must use the original capture reference.
        if during_ik:v['tcp'][0]=.06 if reads[0]==1 else .11
        return v
    cfg=batch.settings({})
    r=dict(owner='a',id='b',step=0,waiting=True,verified=state,
           runtime=dict(config=cfg,signature=dict(plane=plane,bounds=[[-200,200]]*3),cached=[]),
           channel=SimpleNamespace(transfer_plan=lambda *a:transfers.append(a)))
    s=SimpleNamespace(production=r,read=read,robot=SimpleNamespace(GetInverseKinRef=lambda *a:(0,[0]*6)))
    monkeypatch.setattr(batch,'_assert_disconnect_stop',lambda s:None)
    monkeypatch.setattr(prod,'monitor',lambda s:copy.deepcopy(state))
    monkeypatch.setattr(prod,'abort',lambda s:aborts.append(True))
    expected=list(state['tcp'])
    if not during_ik:expected[0]=.11
    with pytest.raises(ProductionPlanStale) as exc:
        prod.phase(s,'a','b',1,[dict(pose=[1,0,50,0,0,0],speed=3,blend=-1,action=0)],expected,100)
    assert exc.value.message.payload()['values']['rejection_code']=='production_plan_stale'
    assert not transfers and not aborts and r['step']==0 and r['waiting']


def test_transfer_failure_is_not_recoverable_stale_plan(monkeypatch):
    from fr3_cartesian.messages import ProductionPlanStale
    state=dict(mode=0,tcp_verified=True,user=0,tool=1,safe=True,errors=[0,0],enabled=True,
               stopped=True,program_stopped=False,tool_offset=[0]*6,workpiece_offset=[0]*6,
               tcp=[0,0,50,0,0,0],joints=[0]*6)
    plane=dict(name='test',points=[[0,0,0],[10,0,0],[0,10,0]],reference='robot_base')
    aborts=[]
    def transfer(*a):raise TimeoutError('GO may have been sent')
    r=dict(owner='a',id='b',step=0,waiting=True,verified=state,nonce=7,
           runtime=dict(config=batch.settings({}),signature=dict(plane=plane,bounds=[[-200,200]]*3),cached=[]),
           channel=SimpleNamespace(transfer_plan=transfer))
    s=SimpleNamespace(production=r,read=lambda:copy.deepcopy(state),robot=SimpleNamespace(GetInverseKinRef=lambda *a:(0,[0]*6)))
    monkeypatch.setattr(batch,'_assert_disconnect_stop',lambda s:None)
    monkeypatch.setattr(prod,'monitor',lambda s:copy.deepcopy(state))
    monkeypatch.setattr(prod,'abort',lambda s:aborts.append(True))
    with pytest.raises(TimeoutError):
        prod.phase(s,'a','b',1,[dict(pose=[1,0,50,0,0,0],speed=3,blend=-1,action=0)],state['tcp'],100)
    assert aborts==[True] and not r['waiting']


@pytest.mark.parametrize('position,angle,config,accepted', [
    (.08,.12,{},True), (.11,0.,{},False), (0.,.16,{},False),
    (.19,.24,dict(planning_position_tolerance_mm=.20,planning_angle_tolerance_deg=.25),True),
    (.21,0.,dict(planning_position_tolerance_mm=.20),False),
    (.06,0.,dict(planning_position_tolerance_mm=.05),False),
])
def test_planning_budget_allows_small_settling_but_rejects_excess(position,angle,config,accepted,capsys):
    expected=[0,0,50,180,0,179.98]
    actual=[position,0,50,180,0,179.98+angle-360]
    if accepted:
        prod.check_planning_drift(expected,actual,batch.settings(config))
    else:
        with pytest.raises(prod.ProductionPlanStale):
            prod.check_planning_drift(expected,actual,batch.settings(config))
    log=capsys.readouterr().err
    assert f'position={position:.4f} mm' in log and f'orientation={angle:.4f} deg' in log
