"""No hardware: verify the manual-run listener cannot dispatch a motion plan."""
import socket
import threading
import time

import pytest

from fr3_cartesian.lua_cycle import Channel, source
from fr3_cartesian.lua_probe import exchange, receiver_identity


def test_only_exact_disabled_output_receiver_is_accepted(tmp_path):
    path = tmp_path/'test.lua'
    path.write_text(source(0, 'abcd', vacuum_allowed=False))
    assert receiver_identity(path) == (0, 'abcd')
    for text in (source(0, 'abcd'), path.read_text()+'\nMoveL()'):
        path.write_text(text)
        with pytest.raises(ValueError, match='unmodified'):
            receiver_identity(path)


def test_probe_wire_is_zero_points_and_output_disabled():
    channel = Channel(dict(host='127.0.0.1', port=0), '127.0.0.1', 'abcd')
    records, errors = [], []
    def peer():
        try:
            with socket.create_connection(channel.server.getsockname(), timeout=2) as conn:
                conn.sendall(b'HELLO|1|abcd\n')
                stream = conn.makefile('rb')
                header = stream.readline().decode().strip().split('|')
                records.append(header)
                nonce = header[1]
                conn.sendall(f'HEADER|{nonce}\nREADY|{nonce}\n'.encode())
                records.append(stream.readline().decode().strip().split('|'))
                conn.sendall(f'DONE|{nonce}\n'.encode())
        except Exception as exc:
            errors.append(exc)
    thread = threading.Thread(target=peer)
    thread.start()
    try:
        channel.accept(lambda: None, time.monotonic()+2)
        exchange(channel)
    finally:
        channel.close()
        thread.join(3)
    assert not errors and not thread.is_alive()
    assert len(records) == 2
    assert records[0][0] == 'PLAN' and records[1] == ['GO', records[0][1]]
    assert records[0][2:] == ['0','1','0','0','0','1','1','0','0','1','2000','0']
