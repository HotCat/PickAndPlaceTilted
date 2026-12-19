import numpy as np

from pcbvision.cad import BoardModel, CircleFeature
from pcbvision.probe_registration import estimate_probe_pose


def test_profile_probe_registration_returns_center_and_contour_overlay():
    board = BoardModel(
        origin=np.zeros(2),
        outline=[np.array([[0., 0.], [10., 0.], [10., 5.], [0., 5.], [0., 0.]])],
        holes=np.empty((0, 2)), radii=np.empty((0,)), hole_handles=[],
        size=np.array([10., 5.]), units='mm',
        circle_features=[
            CircleFeature(np.array([2., 2.]), .25, 'A1', 'PADS'),
            CircleFeature(np.array([8., 2.]), .25, 'A2', 'PADS'),
        ])
    recipe = {
        'schema': 'pcbvision.probe_anchors.v1', 'units': 'mm', 'board_origin_cad_mm': [0., 0.],
        'probe_anchors': [
            {'dxf_handle': 'A1', 'layer': 'PADS', 'center_board_mm': [2., 2.], 'radius_mm': .25},
            {'dxf_handle': 'A2', 'layer': 'PADS', 'center_board_mm': [8., 2.], 'radius_mm': .25},
        ]}
    angle = .2
    scale = 6.
    matrix = np.array([[scale*np.cos(angle), scale*np.sin(angle), 40.],
                       [scale*np.sin(angle), -scale*np.cos(angle), 60.]])

    class Intrinsics:
        def undistort_image(self, image): return image.copy()

    class Reference:
        def estimate(self, _gray, _board, **_kwargs):
            return matrix, {'sift_inliers': 30, 'sift_rms_px': .4}

    result = estimate_probe_pose(np.full((120, 140), 127, np.uint8), board,
                                 Intrinsics(), Reference(), recipe)
    assert result['diagnostics']['method'] == 'saved probe pads + SIFT'
    assert result['diagnostics']['probe_pair_count'] == 2
    np.testing.assert_allclose(result['center_mm'], [5., 2.5], atol=1e-6)
    np.testing.assert_allclose(result['center_px'], [40., 60.] + matrix[:, :2] @ [5., 2.5], atol=1e-5)
    assert result['overlay'].shape == (120, 140, 3)
