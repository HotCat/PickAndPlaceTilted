"""PC listener for manually running the uploaded Lua receiver, without motion.

Run this first, then run the matching Lua file in WebUI. This listener sends
exactly one empty plan, with vacuum disabled and confirmation bypassed. It never
imports the robot SDK, starts a controller program, changes mode, writes outputs
or marks Studio production execution as verified.
"""
from __future__ import annotations

import argparse
import ipaddress
from pathlib import Path
import re
import secrets
import time

from .lua_cycle import Channel, settings, source


def receiver_identity(path):
    text = Path(path).read_text(encoding='utf-8')
    token = re.search(r'^local token = "([a-zA-Z0-9]+)"$', text, re.MULTILINE)
    sid = re.search(r'^local sid = ([0-3])$', text, re.MULTILINE)
    if not token or not sid or text != source(int(sid[1]), token[1], vacuum_allowed=False):
        raise ValueError('Select the unmodified Workbench receiver with vacuum disabled')
    return int(sid[1]), token[1]


def exchange(channel):
    """No caller-supplied points or I/O settings can enter this diagnostic."""
    nonce = secrets.randbelow(2147483646)+1
    deadline = time.monotonic()+10
    check = lambda: None
    # protocol, nonce, ZERO points, tool 1, output OFF, ignored input, no dwell.
    channel.send(['PLAN', nonce, 0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 2000, 0])
    channel.expect(f'HEADER|{nonce}', check, deadline)
    channel.expect(f'READY|{nonce}', check, deadline)
    channel.send(['GO', nonce])
    channel.expect(f'DONE|{nonce}', check, deadline)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--program', type=Path, required=True)
    parser.add_argument('--host', default='192.168.58.10')
    parser.add_argument('--port', default=20880, type=int)
    parser.add_argument('--robot', default='192.168.58.2')
    parser.add_argument('--wait', default=300, type=int, help='Seconds to wait for manual Run, 1–600')
    args = parser.parse_args()
    if not 1 <= args.wait <= 600:
        parser.error('--wait must be 1–600 seconds')
    sid, token = receiver_identity(args.program)
    cfg = settings(dict(host=args.host, port=args.port, socket_id=sid))
    robot_ip = str(ipaddress.IPv4Address(args.robot))
    try:
        channel = Channel(cfg, robot_ip, token)
    except OSError as exc:
        parser.exit(1, f'Listener could not bind {args.host}:{args.port}: {exc}\n')
    try:
        print(f'LISTENING {args.host}:{args.port}; Socket{sid}; waiting {args.wait}s.', flush=True)
        print(f'Now run {args.program.name} in WebUI. ZERO waypoints, vacuum OFF, input ignored.', flush=True)
        channel.accept(lambda: None, time.monotonic()+args.wait)
        print('Connected: matching receiver HELLO received.', flush=True)
        exchange(channel)
        print('PASS: HELLO → HEADER → READY → DONE. No waypoints or I/O commands sent.', flush=True)
        print('This verifies communication only; production watchdog/motion readiness is unchanged.', flush=True)
    except (OSError, ValueError, TimeoutError) as exc:
        parser.exit(1, f'Probe failed: {exc}\n')
    finally:
        channel.close()


if __name__ == '__main__':
    main()
