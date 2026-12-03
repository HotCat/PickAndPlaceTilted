"""Small localhost JSON client for FR3 Studio's private loopback bridge."""
from __future__ import annotations

import json
from pathlib import Path
import urllib.error
import urllib.request


def descriptor_path():
    import os
    return Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share'))/'pickplace-workbench/fr3-studio-link.json'


class RobotStudioLink:
    def __init__(self, path=None, timeout=.45):
        self.path = Path(path or descriptor_path())
        self.timeout = float(timeout)

    def descriptor(self):
        data = json.loads(self.path.read_text(encoding='utf-8'))
        if data.get('host') != '127.0.0.1' or not 1 <= int(data.get('port', 0)) <= 65535 or not data.get('token'):
            raise RuntimeError('Invalid FR3 Studio local-link descriptor')
        return data

    def state(self):
        descriptor = self.descriptor()
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}/v1/state",
            headers={'Accept': 'application/json'})
        try:
            with urllib.request.urlopen(request, timeout=self.timeout) as response:
                state = json.loads(response.read(65536))
        except (OSError, urllib.error.URLError) as exc:
            raise RuntimeError(f'Cannot reach FR3 Studio on localhost: {exc}') from exc
        if state.get('token') != descriptor['token'] or state.get('protocol') != 1:
            raise RuntimeError('FR3 Studio link changed; reconnect to the current session')
        return state

    def move_relative(self, state, dx_mm, dy_mm):
        descriptor = self.descriptor()
        request_data = json.dumps(dict(token=descriptor['token'],
            plane_signature=state['plane_signature'], dx_mm=float(dx_mm), dy_mm=float(dy_mm))).encode()
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}/v1/relative-move",
            data=request_data, headers={'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=4.) as response:
                result = json.loads(response.read(65536))
        except urllib.error.HTTPError as exc:
            try:
                result = json.loads(exc.read(65536))
            except Exception:
                raise RuntimeError(f'FR3 Studio rejected the move (HTTP {exc.code})') from exc
        except (OSError, urllib.error.URLError) as exc:
            raise RuntimeError(f'FR3 Studio did not accept the relative move: {exc}') from exc
        if not result.get('accepted'):
            raise RuntimeError(result.get('error', 'FR3 Studio rejected the move'))
        return result
