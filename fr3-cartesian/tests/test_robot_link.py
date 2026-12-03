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
