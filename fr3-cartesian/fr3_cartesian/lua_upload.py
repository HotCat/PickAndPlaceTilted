"""Upload the Workbench receiver without selecting or executing a program.

This intentionally does not construct Robot.RPC normally: its constructor opens
another state stream and background reconnect thread. File transfer only needs
the SDK's file methods and a bounded XML-RPC transport. No motion, mode, output,
watchdog configuration or ProgramLoad/ProgramRun calls belong in this module.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
from pathlib import Path
import secrets
import tempfile
import xmlrpc.client

from .lua_cycle import source
from .lua_transfer import upload


class BoundedTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 5
        return connection


def success(result, operation):
    code = result[0] if isinstance(result, (tuple, list)) else result
    if code != 0:
        raise RuntimeError(f'{operation} failed: {result!r}')
    return result


def upload_receiver(robot, directory, socket_id=0):
    """Unique file, disabled vacuum, list verification; never arm execution.

    The receipt explicitly distinguishes file acceptance from runtime validation.
    Its token is a protocol identity, not a substitute for network isolation.
    """
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    versions = success(robot.robot.GetSoftwareVersion(), 'GetSoftwareVersion')
    before = success(robot.robot.GetLoadedProgram(), 'GetLoadedProgram')
    state = success(robot.robot.GetProgramState(), 'GetProgramState')
    if state[1] != 1:
        raise RuntimeError('Upload requires the foreground program to be stopped')
    token = secrets.token_hex(16)
    name = 'pp_qx_' + token[:12] + '.lua'
    listing = success(robot.GetLuaList(), 'GetLuaList')
    if name in listing[2]:
        raise RuntimeError('Refusing to overwrite an existing controller program')
    path = directory / name
    path.write_text(source(socket_id, token, vacuum_allowed=False), encoding='utf-8')
    success(upload(robot, path), 'LuaUpload')
    listing = success(robot.GetLuaList(), 'GetLuaList after upload')
    if name not in listing[2]:
        raise RuntimeError('Uploaded receiver absent from controller Lua list')
    after = success(robot.robot.GetLoadedProgram(), 'GetLoadedProgram after upload')
    if after != before:
        raise RuntimeError('Selected program changed during upload; no execution requested')
    receipt = dict(controller_versions=list(versions[1:]), path='/fruser/'+name,
                   local_source=str(path.resolve()), socket_id=socket_id,
                   upload_accepted=True, listed=True, selected_program=after[1],
                   runtime_verified=False, motion_executed=False, vacuum_allowed=False,
                   note='Dormant receiver. Execution requires commissioned connection-loss stopping.')
    # Some QX builds list programs but reject SDK FileDownload. Upload remains
    # accepted, but report that limitation rather than claiming byte verification.
    with tempfile.TemporaryDirectory(prefix='pickplace-lua-readback-') as tmp:
        try:
            result = robot.LuaDownLoad(name, tmp+'/')
            success(result, 'LuaDownLoad')
            if (Path(tmp)/name).read_bytes() != path.read_bytes():
                raise RuntimeError('Controller readback differs from uploaded source')
            receipt['readback_verified'] = True
        except Exception as exc:
            receipt['readback_verified'] = False
            receipt['readback_error'] = str(exc)
    (directory/(name+'.receipt.json')).write_text(json.dumps(receipt, indent=2)+'\n')
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', required=True, type=Path, help='Official fairino/Robot.py')
    parser.add_argument('--robot', default='192.168.58.2')
    parser.add_argument('--socket-id', type=int, choices=range(4), default=0)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location('fairino_upload_sdk', args.sdk)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    robot = module.RPC.__new__(module.RPC)
    robot.ip_address = args.robot
    with xmlrpc.client.ServerProxy('http://'+args.robot+':20003', transport=BoundedTransport()) as proxy:
        robot.robot = proxy
        print(json.dumps(upload_receiver(robot, args.output, args.socket_id), indent=2))


if __name__ == '__main__':
    main()
