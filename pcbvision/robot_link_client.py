"""Small localhost JSON client for FR3 Studio's private loopback bridge."""
from __future__ import annotations

import json
from pathlib import Path
import urllib.error
import urllib.request


class MotionNotAccepted(RuntimeError):
    """Studio explicitly refused a command before queueing robot motion.

    Network failures remain ordinary RuntimeError instances because an HTTP
    timeout can happen after Studio queued the command and still needs the
    caller's conservative stop behavior.
    """


class ProductionPlanStale(MotionNotAccepted):
    """Explicit pre-dispatch TCP drift, eligible for one secondary re-image."""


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

    def stop(self):
        """Request Studio's software stop; acceptance is not physical stop confirmation."""
        descriptor = self.descriptor()
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}/v1/stop",
            data=json.dumps({'token': descriptor['token']}).encode(),
            headers={'Content-Type': 'application/json'}, method='POST')
        with urllib.request.urlopen(request, timeout=4.) as response:
            result = json.loads(response.read(65536))
        if not result.get('accepted'):
            raise RuntimeError(result.get('error', 'Stop request rejected'))
        return result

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

    def move_relative(self, state, dx_mm, dy_mm, dz_mm=0., *, expected_z_mm=None,
                      z_tolerance_mm=.5, yaw_delta_deg=0., require_capture_pose=False,
                      coordinate_frame=None, motion_kind=None):
        descriptor = self.descriptor()
        if state.get('token') is not None and descriptor['token'] != state['token']:
            raise MotionNotAccepted('FR3 Studio session changed before sending correction')
        request_data = json.dumps(dict(token=descriptor['token'],
            plane_signature=state['plane_signature'], dx_mm=float(dx_mm), dy_mm=float(dy_mm),
            dz_mm=float(dz_mm), expected_z_mm=(None if expected_z_mm is None else float(expected_z_mm)),
            z_tolerance_mm=float(z_tolerance_mm), yaw_delta_deg=float(yaw_delta_deg),
            expected_tcp=(state['tcp'] if require_capture_pose else None),
            coordinate_frame=coordinate_frame, motion_kind=motion_kind)).encode()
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
                raise MotionNotAccepted(f'FR3 Studio rejected the move (HTTP {exc.code})') from exc
        except (OSError, urllib.error.URLError) as exc:
            raise RuntimeError(f'FR3 Studio did not accept the relative move: {exc}') from exc
        if not result.get('accepted'):
            raise MotionNotAccepted(result.get('error', 'FR3 Studio rejected the move'))
        return result

    def move_to_plane(self, state, target_xyz, target_rpy=None, *, orientation_only=False,
                      return_travel_limit_mm=None):
        """Ask FR3 Studio for a reviewed absolute plane position or full TCP pose."""
        target_xyz = [float(value) for value in target_xyz]
        if len(target_xyz) != 3:
            raise ValueError('Plane target must contain X, Y and Z')
        descriptor = self.descriptor()
        payload = dict(token=descriptor['token'], plane_signature=state['plane_signature'],
                       target_plane_xyz=target_xyz)
        if return_travel_limit_mm is not None:
            payload['return_travel_limit_mm'] = float(return_travel_limit_mm)
        endpoint = '/v1/plane-move'
        if target_rpy is not None:
            if len(target_rpy) != 3:
                raise ValueError('TCP orientation must contain Rx, Ry and Rz')
            payload.update(target_rpy=[float(value) for value in target_rpy], expected_tcp=state.get('tcp'))
            if orientation_only:
                payload['orientation_only'] = True
            endpoint = '/v1/pose-move'
        request_data = json.dumps(payload).encode()
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}{endpoint}",
            data=request_data, headers={'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=4.) as response:
                result = json.loads(response.read(65536))
        except urllib.error.HTTPError as exc:
            try:
                result = json.loads(exc.read(65536))
            except Exception:
                raise MotionNotAccepted(f'FR3 Studio rejected the plane move (HTTP {exc.code})') from exc
        except (OSError, urllib.error.URLError) as exc:
            raise RuntimeError(f'FR3 Studio did not accept the plane move: {exc}') from exc
        if not result.get('accepted'):
            raise MotionNotAccepted(result.get('error', 'FR3 Studio rejected the plane move'))
        return result

    def align_orientation(self, state, target_rpy):
        """Ask Studio to align the TCP at its current XYZ without translation."""
        return self.move_to_plane(state, state['plane_xyz'], target_rpy, orientation_only=True)

    def move_blended_route(self, state, poses, speed_percent, blend_radius_mm=10., *, segment_limit_mm=100.):
        """Submit a reviewed base-TCP route to FR3 Studio's blended MoveL worker."""
        descriptor = self.descriptor()
        if state.get('token') is not None and descriptor['token'] != state['token']:
            raise MotionNotAccepted('FR3 Studio session changed before sending the transport route')
        request_data = json.dumps(dict(
            token=descriptor['token'], action='blended_route',
            plane_signature=state['plane_signature'], expected_tcp=state['tcp'],
            poses=poses, speed=float(speed_percent), blend_radius=float(blend_radius_mm),
            segment_limit_mm=float(segment_limit_mm))).encode()
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}/v1/blended-route",
            data=request_data, headers={'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=4.) as response:
                result = json.loads(response.read(65536))
        except urllib.error.HTTPError as exc:
            try:
                result = json.loads(exc.read(65536))
            except Exception:
                raise MotionNotAccepted(f'FR3 Studio rejected the transport route (HTTP {exc.code})') from exc
        except (OSError, urllib.error.URLError) as exc:
            raise RuntimeError(f'FR3 Studio did not accept the transport route: {exc}') from exc
        if not result.get('accepted'):
            raise MotionNotAccepted(result.get('error', 'FR3 Studio rejected the transport route'))
        return result

    def lua_request(self, state, action, **options):
        """Lua operations stay in Studio's SDK owner; Preview never opens robot RPC."""
        if action not in ('lua-preload', 'lua-sequence', 'lua-heartbeat','lua-begin','lua-phase','lua-end'):
            raise ValueError('Unknown Lua operation')
        descriptor = self.descriptor()
        if descriptor['token'] != state['token']:
            raise MotionNotAccepted('Studio session changed before Lua request')
        payload = dict(options, token=state['token'], plane_signature=state['plane_signature'])
        request = urllib.request.Request(
            f"http://127.0.0.1:{int(descriptor['port'])}/v1/{action}",
            data=json.dumps(payload, allow_nan=False).encode(), headers={'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=4.) as response:
                result = json.loads(response.read(65536))
        except urllib.error.HTTPError as exc:
            result = json.loads(exc.read(65536))
            # The bridge's 400 can be a Future timeout after the GUI queued
            # work. Only explicit rejection/auth/unknown-path responses prove
            # that this request did not start a command.
            error = MotionNotAccepted if exc.code in (403, 404, 409) else RuntimeError
            raise error(result.get('error', 'Lua request outcome is unknown')) from exc
        if not result.get('accepted'):
            raise MotionNotAccepted(result.get('error', 'Lua operation rejected'))
        return result
