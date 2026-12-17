"""Shared station selection survives product changes without duplicating views."""
from dataclasses import asdict
import json

import cv2
import numpy as np
import pytest

from pcbvision.planar_affine import PlanarSample, fit_12_point
from pcbvision.shared_calibration import select_calibration, selected_path, selection_path, read_calibration


def make_calibration(tmp_path):
    identity = dict(backend='mindvision', serial='camera-123', native_size=[80, 60],
                    resolution_id=0, reverse_x=False, reverse_y=False)
    intrinsics = dict(schema_version=1, kind='camera_intrinsics', model='opencv_pinhole_brown5',
        identity=dict(backend='mindvision', serial='camera-123', image_size=[80, 60],
                      resolution_id=0, reverse_x=0, reverse_y=0),
        image_size=[80, 60], K=[[70., 0., 40.], [0., 70., 30.], [0., 0., 1.]],
        D=[0., 0., 0., 0., 0.], warnings=[], status='fit_complete_requires_independent_validation')
    lens = tmp_path/'intrinsics.json'; lens.write_text(json.dumps(intrinsics))
    image = tmp_path/'view.png'; cv2.imwrite(str(image), np.zeros((60, 80), np.uint8))
    pixels = np.array([[x,y] for x in (5.,40.,75.) for y in (5.,30.,55.)])
    xy = pixels @ np.array([[.2, .01], [-.02,.2]]).T
    samples = [PlanarSample(str(image), p.tolist(), r.tolist(), [0.,0.,10.], 50., 10., 'xy')
               for p,r in zip(pixels,xy)]
    for yaw in (-20.,10.,40.):
        a = np.radians(yaw-10.)
        point = [40.,30.] + np.array([[10.,2.],[-1.,8.]]) @ [np.cos(a), np.sin(a)]
        samples.append(PlanarSample(str(image), point.tolist(), xy[0].tolist(), [0.,0.,yaw], 50.,yaw,'yaw'))
    fit = fit_12_point(samples)
    data = dict(schema=3, method='opencv-12pose-xy-yaw-undistorted', plane_signature='plane',
                camera={**identity, 'backend':'MindVision'}, board_inner_corners=[11,8], square_mm=1.5,
                intrinsics_path='intrinsics.json', fit=asdict(fit.translation), calibration=asdict(fit),
                samples=[{**asdict(s), 'plane_signature':'plane', 'timestamp':'test'} for s in samples])
    path = tmp_path/'planar-affine.json'; path.write_text(json.dumps(data))
    return path, data, identity


def test_selection_persists_and_does_not_copy_or_modify_calibration(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_CONFIG_HOME', str(tmp_path/'config'))
    path, data, identity = make_calibration(tmp_path)
    original = path.read_bytes()
    assert selected_path() is None
    assert select_calibration(path, identity) == data
    assert selected_path() == path.resolve()
    assert json.loads(selection_path().read_text())['path'] == str(path)
    assert path.read_bytes() == original
    assert read_calibration(selected_path(), identity) == data
    with pytest.raises(ValueError, match='camera mode'):
        select_calibration(path, {**identity, 'reverse_x':True})
    assert selected_path() == path
    path.unlink()
    with pytest.raises(FileNotFoundError): read_calibration(selected_path(), identity)
