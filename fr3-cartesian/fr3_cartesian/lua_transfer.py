"""Bounded implementation of FAIRINO's documented SDK Lua file transfer.

QX FileUpload returns before its port 20010 listener is ready. The vendor SDK
connects exactly once and reduces that race to error -1. Only connection refusal
before any file bytes are sent is retried here; neither the RPC, a partial file
transfer, nor LuaUpLoadUpdate is replayed. This module never runs a program.
"""
from pathlib import Path
import hashlib
import socket
import time


def _success(result, stage):
    code = result[0] if isinstance(result, (tuple, list)) else result
    if code != 0:
        raise RuntimeError(f'Lua upload {stage}: controller returned {result!r}')


def upload(robot, path):
    """Transfer a small Lua source using the SDK framing and finalize once.

    MD5 is the controller's required transfer checksum, not authentication.
    The receiver's unique name and protocol token are verified separately before
    execution. A successful return only confirms file acceptance.
    """
    path = Path(path)
    data = path.read_bytes()
    if path.suffix.lower() != '.lua' or not 0 < len(data) <= 1024*1024:
        raise ValueError('Lua upload requires a nonempty .lua source of at most 1 MiB')
    _success(robot.robot.FileUpload(0, path.name), 'request')
    deadline = time.monotonic()+3.
    while True:
        try:
            connection = socket.create_connection((robot.ip_address, 20010), timeout=2.)
            break
        except ConnectionRefusedError as exc:
            if time.monotonic() >= deadline:
                raise RuntimeError('Lua upload: controller file listener on port 20010 '
                                   'did not become ready within 3 seconds') from exc
            time.sleep(.05)
        except OSError as exc:
            raise RuntimeError(f'Lua upload connection to port 20010 failed: {exc}') from exc
    try:
        with connection:
            connection.settimeout(5.)
            header = f'/f/b{len(data)+50:10d}{hashlib.md5(data).hexdigest()}'.encode('ascii')
            # sendall handles short socket writes; the SDK's send() does not.
            connection.sendall(header+data+b'/b/f')
            reply = b''
            while len(reply) < 7:
                chunk = connection.recv(1024-len(reply))
                if not chunk:
                    break
                reply += chunk
                if not b'SUCCESS'.startswith(reply) and not reply.startswith(b'SUCCESS'):
                    break
            if not reply.startswith(b'SUCCESS'):
                raise RuntimeError(f'Lua upload transfer was not acknowledged: {reply[:100]!r}')
    except OSError as exc:
        raise RuntimeError(f'Lua upload transfer failed (not replayed): {exc}') from exc
    _success(robot.robot.LuaUpLoadUpdate(path.name), 'finalization')
    return 0
