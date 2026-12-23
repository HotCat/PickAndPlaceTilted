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


def run_lua(records,expected,enabled=True):
    wire='\\n'.join(records)+'\\n'
    prelude=r'''
local calls={}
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
function MoveL(...) local a={...};assert(#a==33 and a[13]==1 and a[14]==0);calls[#calls+1]='M' end
function SetDO(id,level,smooth,thread) assert(id==0 and level==1);calls[#calls+1]='O' end
function SetToolDO(...) error('Wrong output bank') end
function WaitDI(...) calls[#calls+1]='I' end
function WaitToolDI(...) error('Wrong input bank') end
function WaitMs(...) error('No dwell') end
'''.replace('WIRE',wire)
    cfg=batch.settings({'vacuum':{'enabled':enabled,'ignore_confirmation':True}})
    lua=prod.source(cfg,'token',[point()]).replace('__TOOL__','1')
    # Source returns after END. Execute inside a function so assertions can
    # inspect the runtime after its normal return.
    execute_lua(prelude+'\nlocal function receiver()\n'+lua+'\nend\nreceiver()\n'+f'assert(table.concat(calls)=="{expected}")')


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
