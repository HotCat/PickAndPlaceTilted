"""Delayed listener, partial acknowledgements, and non-replay boundaries."""
from types import SimpleNamespace
import hashlib
import pytest
from fr3_cartesian import lua_transfer as transfer


def fixture(tmp_path, monkeypatch, *, raw=True, replies=(b'SUC', b'CESS'), send_error=None):
    path=tmp_path/('RAW_test.lua' if raw else 'test.lua')
    path.write_text('-- harmless test\nlocal value=1\n')
    calls=[]
    class Connection:
        def __enter__(self):return self
        def __exit__(self,*args):calls.append('close')
        def settimeout(self,value):pass
        def sendall(self,data):
            calls.append(('bytes',data))
            if send_error:raise send_error
        def recv(self,size):return next(parts,b'')
    parts=iter(replies)
    robot=SimpleNamespace(ip_address='192.0.2.1',robot=SimpleNamespace(
        FileUpload=lambda *args:calls.append(('request',args)) or 0,
        LuaUpLoadUpdate=lambda *args:calls.append(('finalize',args)) or [0]))
    connection=Connection()
    attempts=[]
    def connect(address,timeout):
        attempts.append(address)
        if len(attempts)<3:raise ConnectionRefusedError('listener starting')
        return connection
    monkeypatch.setattr(transfer.socket,'create_connection',connect)
    monkeypatch.setattr(transfer.time,'sleep',lambda _:None)
    return path,robot,calls,attempts


@pytest.mark.parametrize('raw',[True,False])
def test_delayed_listener_uses_one_request_complete_frame_and_finalization(tmp_path,monkeypatch,raw):
    path,robot,calls,attempts=fixture(tmp_path,monkeypatch,raw=raw)
    assert transfer.upload(robot,path)==0
    assert attempts==[('192.0.2.1',20010)]*3
    assert len([c for c in calls if c[0]=='request'])==1
    data=path.read_bytes()
    expected=f'/f/b{len(data)+50:10d}{hashlib.md5(data).hexdigest()}'.encode()+data+b'/b/f'
    assert ('bytes',expected) in calls and 'close' in calls
    assert len([c for c in calls if c[0]=='finalize'])==1


@pytest.mark.parametrize('replies,error',[((),None),((b'FAIL',),None),((b'SUCCESS',),TimeoutError('write timed out'))])
def test_incomplete_transfer_is_never_replayed_or_finalized(tmp_path,monkeypatch,replies,error):
    path,robot,calls,attempts=fixture(tmp_path,monkeypatch,raw=False,replies=replies,send_error=error)
    with pytest.raises(RuntimeError,match='transfer'):
        transfer.upload(robot,path)
    assert len(attempts)==3 and 'close' in calls
    assert len([c for c in calls if c[0]=='bytes'])==1
    assert not any(c[0]=='finalize' for c in calls)


def test_listener_refusal_has_bounded_deadline(tmp_path,monkeypatch):
    path,robot,calls,_=fixture(tmp_path,monkeypatch)
    clock=iter([0.,1.,4.])
    monkeypatch.setattr(transfer.time,'monotonic',lambda:next(clock))
    def refused(*a,**kw):raise ConnectionRefusedError()
    monkeypatch.setattr(transfer.socket,'create_connection',refused)
    with pytest.raises(RuntimeError,match='within 3 seconds'):
        transfer.upload(robot,path)
    assert len(calls)==1 and calls[0][0]=='request'
