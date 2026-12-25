"""Persisted controller settings; mirrored by the isolated Studio worker validator.

Neither process trusts the other: protocol tests check normalization parity.
"""
import ipaddress
import math

def settings(value):
    value = value or {}
    ip = str(ipaddress.IPv4Address(value.get('host', '192.168.58.3')))
    if ipaddress.ip_address(ip).is_unspecified or ipaddress.ip_address(ip).is_loopback or ipaddress.ip_address(ip).is_multicast:
        raise ValueError('Lua callback host must be the PC LAN address reachable by the controller')
    port, sid = float(value.get('port', 20880)), float(value.get('socket_id', 0))
    if not all(math.isfinite(v) and v == int(v) for v in (port, sid)):
        raise ValueError('Lua TCP port and Socket ID must be integers')
    port, sid = int(port), int(sid)
    if not 1024 <= port <= 65535 or not 0 <= sid <= 3:
        raise ValueError('Lua TCP port must be 1024–65535 and WebUI Socket ID 0–3')
    io = value.get('vacuum') or {}
    result = dict(host=ip, port=port, socket_id=sid, vacuum={})
    # Image-to-dispatch consistency budget, not the arrival tolerance or an
    # allowance for moving-camera acquisition. Both processes validate it.
    for key, default, lo, hi in [
            ('planning_position_tolerance_mm', .10, .05, .50),
            ('planning_angle_tolerance_deg', .15, .05, .50)]:
        number = float(value.get(key, default))
        if not math.isfinite(number) or not lo <= number <= hi:
            raise ValueError(f'{key} must be between {lo} and {hi}')
        result[key] = number
    for key, default, lo, hi in [('output_bank', 0, 0, 1), ('output_channel', 0, 0, 15),
                                ('active_level', 1, 0, 1), ('input_bank', 0, 0, 1),
                                ('input_channel', 0, 0, 15), ('confirmed_level', 1, 0, 1),
                                ('timeout_ms', 2000, 100, 10000), ('dwell_ms', 0, 0, 5000)]:
        number = float(io.get(key, default))
        if not math.isfinite(number) or number != int(number) or not lo <= number <= hi:
            raise ValueError(f'Invalid vacuum {key}')
        result['vacuum'][key] = int(number)
    for key in ('enabled', 'ignore_confirmation'):
        if not isinstance(io.get(key, False), bool):
            raise ValueError(f'Vacuum {key} must be a checkbox value')
        result['vacuum'][key] = io.get(key, False)
    for prefix in ('input', 'output'):
        if result['vacuum'][prefix+'_bank'] == 1 and result['vacuum'][prefix+'_channel'] > 1:
            raise ValueError('Tool DI/DO channels are 0 or 1')
    return result



def cycle_block_reason(state, config):
    """Describe readiness without guessing compatibility from a version number."""
    if not state:
        return 'Waiting for FR3 Studio Lua compatibility status.'
    if state.get('lua_preload_error'):
        return state['lua_preload_error']
    if not state.get('real_robot'):
        return 'Connect FR3 Studio and preload Lua in the current controller session.'
    if 'controller_lua_v1' not in state.get('camera_motion_capabilities', []):
        return 'Restart FR3 Studio to load controller Lua support.'
    runtime = state.get('lua_runtime') or {}
    if not runtime.get('verified'):
        return 'Preload Lua + check compatibility must succeed before Lua cycles can start.'
    if runtime.get('config') != settings(config):
        return 'Lua settings differ from the verified preload; preload again after reviewing them.'
    io = settings(config)['vacuum']
    if not io['enabled'] and not io['ignore_confirmation']:
        return 'Vacuum output is disabled. Enable confirmation bypass explicitly for supervised testing, or commission the vacuum output.'
    return None
