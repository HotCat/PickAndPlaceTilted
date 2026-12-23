"""Upload is a file operation, never evidence that a robot cycle is ready."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from fr3_cartesian.lua_upload import upload_receiver
from fr3_cartesian.lua_cycle import source
from test_lua_cycle import execute_lua


@pytest.fixture(autouse=True)
def fake_transfer(monkeypatch):
    # File framing has its own socket tests. These tests cover CLI receipts and
    # preserve the guarantee that uploading cannot select or execute a program.
    monkeypatch.setattr('fr3_cartesian.lua_upload.upload', lambda robot, path: robot.LuaUpload(path))


def fake_robot(state=1, upload_result=0, download_result=0):
    files = {}
    rpc = SimpleNamespace(GetSoftwareVersion=lambda: [0, 'FR3', 'v3.8.5.1', 'V3.8.25-QX'],
                          GetLoadedProgram=lambda: [0, '/fruser/my.lua'],
                          GetProgramState=lambda: [0, state])
    def upload(path):
        if upload_result == 0:
            files[Path(path).name] = Path(path).read_bytes()
        return upload_result
    def download(name, directory):
        if download_result == 0:
            (Path(directory)/name).write_bytes(files[name])
        return download_result
    # No methods capable of running/loading programs, setting mode or writing
    # outputs exist on this fake: attempts to use one fail the test immediately.
    return SimpleNamespace(robot=rpc, LuaUpload=upload, LuaDownLoad=download,
                           GetLuaList=lambda: [0, len(files), list(files)])


def test_upload_leaves_execution_unverified_and_disables_output(tmp_path):
    receipt = upload_receiver(fake_robot(), tmp_path)
    assert receipt['upload_accepted'] and receipt['readback_verified']
    assert not receipt['runtime_verified'] and not receipt['motion_executed']
    assert receipt['selected_program'] == '/fruser/my.lua'
    assert 'local vacuum_allowed = false' in Path(receipt['local_source']).read_text()


def test_upload_failures_are_not_reported_as_success(tmp_path):
    with pytest.raises(RuntimeError, match='stopped'):
        upload_receiver(fake_robot(state=2), tmp_path)
    with pytest.raises(RuntimeError, match='LuaUpload failed: -1'):
        upload_receiver(fake_robot(upload_result=-1), tmp_path)
    assert not list(tmp_path.glob('*.receipt.json'))


def test_download_failure_is_distinct_from_upload_acceptance(tmp_path):
    receipt = upload_receiver(fake_robot(download_result=-1), tmp_path)
    assert receipt['upload_accepted'] and not receipt['readback_verified']
    assert 'LuaDownLoad failed' in receipt['readback_error']


def test_disabled_output_build_rejects_remote_enable_before_any_motion():
    prelude = '''
function OpenSocketConnect(id) return 1 end
function CloseSocketConnect(id) return 0 end
function SocketSend(...) return 1 end
function SocketReceive(...) return 1,"PLAN|123|1|1|1|0|0|1|1|0|0|1|2000|0\\n" end
function MoveL(...) error("Unexpected motion") end
function WaitMs(...) error("Unexpected wait") end
'''
    with pytest.raises(RuntimeError, match='Vacuum output disabled in this build'):
        execute_lua(prelude+source(0, 'abcd', vacuum_allowed=False))
