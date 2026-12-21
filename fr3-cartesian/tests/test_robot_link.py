"""The camera bridge stays private to localhost and cleans up its descriptor."""
import json
from urllib.request import Request, urlopen

from fr3_cartesian.robot_link import RobotLinkServer
from pcbvision.robot_link_client import RobotStudioLink


def test_state_is_loopback_and_descriptor_is_removed(monkeypatch, tmp_path):
    monkeypatch.setenv('XDG_DATA_HOME', str(tmp_path))
    server = RobotLinkServer()
    try:
        server.publish({'protocol': 1, 'available': True, 'real_robot': False,
                        'plane_signature': 'test-plane', 'tcp': [1., 2., 3.]})
        link = RobotStudioLink()
        state = link.state()
        assert state['available'] is True
        assert state['plane_signature'] == 'test-plane'
        descriptor = json.loads(link.path.read_text())
        assert descriptor['host'] == '127.0.0.1'
        bad = Request(f"http://127.0.0.1:{server.port}/v1/relative-move",
                      data=json.dumps({'token': 'wrong', 'dx_mm': 1., 'dy_mm': 0.}).encode(),
                      headers={'Content-Type': 'application/json'}, method='POST')
        try:
            urlopen(bad, timeout=1)
        except Exception as error:
            assert getattr(error, 'code', None) == 403
        else:
            raise AssertionError('Bridge accepted a request without its current session token')
    finally:
        descriptor_path = server.descriptor
        server.close()
    assert not descriptor_path.exists()


def test_capture_pose_and_stop_requests_reach_the_authenticated_bridge(monkeypatch, tmp_path):
    from PySide6.QtCore import Qt
    monkeypatch.setenv('XDG_DATA_HOME', str(tmp_path))
    server = RobotLinkServer()
    received = []
    def handle(request, future):
        received.append(request)
        future.set_result({'accepted': True})
    server.move_requested.connect(handle, Qt.DirectConnection)
    try:
        server.publish({'plane_signature': 'plane', 'tcp': [1., 2., 3., 0., 0., 0.]})
        link = RobotStudioLink()
        state = link.state()
        assert link.move_relative(state, 1., 2., expected_z_mm=3., require_capture_pose=True)['accepted']
        assert received[-1]['expected_tcp'] == state['tcp']
        assert link.move_relative(state, 28., 4., yaw_delta_deg=18., expected_z_mm=3.,
                                  require_capture_pose=True, coordinate_frame='workpiece',
                                  motion_kind='taught_nozzle_offset')['accepted']
        assert received[-1]['motion_kind'] == 'taught_nozzle_offset'
        assert received[-1]['yaw_delta_deg'] == 18.
        assert received[-1]['expected_tcp'] == state['tcp']
        poses = [[10., 20., 30., 180., 0., 0.]]
        assert link.move_blended_route(state, poses, 3., 10.)['accepted']
        assert received[-1]['action'] == 'blended_route'
        assert received[-1]['poses'] == poses
        assert received[-1]['speed'] == 3.
        assert received[-1]['blend_radius'] == 10.
        assert link.stop()['accepted']
        assert received[-1]['action'] == 'stop'
        wrong = Request(f"http://127.0.0.1:{server.port}/v1/stop",
                        data=json.dumps({'token': 'wrong'}).encode(), method='POST')
        try:
            urlopen(wrong, timeout=1.)
        except Exception as exc:
            assert getattr(exc, 'code', None) == 403
        else:
            raise AssertionError('Stop endpoint accepted an unauthenticated request')
        assert len(received) == 4
    finally:
        server.close()
