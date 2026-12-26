"""Native-coordinate masked secondary matching, without camera/robot access."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from pcbvision.probe_registration import estimate_probe_pose, secondary_search_mask
from pcbvision.registration import SIFTReference, project
from pcbvision.cad import CircleFeature
from test_pcb_coarse_registration import CoarseRegistrationTests


def board_scene():
    scene = CoarseRegistrationTests()
    scene.setUp()
    board = scene.board
    board.circle_features = [CircleFeature(np.array([4., 4.]), .3, 'A', 'PADS'),
                             CircleFeature(np.array([27., 4.]), .3, 'B', 'PADS')]
    recipe = dict(schema='pcbvision.probe_anchors.v1', units='mm', board_origin_cad_mm=[0., 0.],
                  probe_anchors=[dict(dxf_handle=f.handle, layer=f.layer,
                                      center_board_mm=f.center.tolist(), radius_mm=f.radius)
                                 for f in board.circle_features])
    return scene, board, recipe


def test_mask_uses_baseline_geometry_and_cache_invalidates_on_change():
    scene, board, _ = board_scene()
    matrix = scene.matrix(center=(900., 750.))
    mask = secondary_search_mask((1944, 2592), board, matrix)
    assert mask.dtype == np.uint8 and mask.shape == (1944, 2592)
    assert mask[750, 900] and not mask[1800, 2400]
    assert np.count_nonzero(mask) < mask.size*.4
    assert mask is secondary_search_mask(mask.shape, board, matrix.copy())
    assert not mask.flags.writeable
    moved = matrix.copy(); moved[:, 2] += [300., 200.]
    assert not np.array_equal(mask, secondary_search_mask(mask.shape, board, moved))
    # A clipped PCB still has an in-frame search region.
    clipped = scene.matrix(center=(640., -50.))
    assert np.any(secondary_search_mask((1944, 2592), board, clipped)[:300])
    with pytest.raises(ValueError, match='finite'):
        secondary_search_mask(mask.shape, board, np.full((2, 3), np.nan))


def test_crop_origin_and_scale_restore_native_undistorted_coordinates(monkeypatch):
    image = np.zeros((1944, 2592), np.uint8)
    mask = image.copy(); mask[500:900, 1000:1600] = 255
    points = np.array([[1100.+i*20, 600.+(i%3)*25] for i in range(16)], np.float32)
    reference = SIFTReference(points, np.zeros((16, 128), np.float32),
                              np.array([[1., 0., 0.], [0., 1., 0.]]),
                              np.empty((0, 2)), np.array([40., 20.]))
    monkeypatch.setattr(reference, 'validate_board', lambda board: None)
    factor = 1600/2592
    small = cv2.resize(mask, (1600, 1200), interpolation=cv2.INTER_NEAREST)
    x, y, w, h = cv2.boundingRect(small)
    origin = np.array([x-32, y-32])
    def detect(search, actual_mask):
        assert search.shape[0] < 400 and search.shape[1] < 500
        assert actual_mask is not None and actual_mask.shape == search.shape
        return [SimpleNamespace(pt=tuple(p*factor-origin)) for p in points], reference.descriptors
    monkeypatch.setattr(cv2, 'SIFT_create', lambda **kw: SimpleNamespace(detectAndCompute=detect))
    pairs = [[SimpleNamespace(queryIdx=i, trainIdx=i, distance=1.),
              SimpleNamespace(queryIdx=i, trainIdx=i, distance=10.)] for i in range(16)]
    monkeypatch.setattr(cv2, 'BFMatcher', lambda: SimpleNamespace(knnMatch=lambda *a, **kw: pairs))
    def fit(source, target, **kw):
        np.testing.assert_allclose(target, points, atol=.0002)
        return np.array([[1., 0., 0.], [0., 1., 0.]]), np.ones((16, 1), np.uint8)
    monkeypatch.setattr(cv2, 'estimateAffinePartial2D', fit)
    board = SimpleNamespace(outline=[np.array([[0., 0.], [40., 20.]])])
    _, info = reference.estimate(image, board, min_coverage=0., max_dimension=1600, search_mask=mask)
    assert info['sift_search_scale'] == pytest.approx(factor)
    np.testing.assert_allclose(info['sift_roi_origin_px'], origin/factor)
    with pytest.raises(ValueError, match='no visible'):
        reference.estimate(image, board, max_dimension=1600, search_mask=np.zeros_like(mask))


@pytest.mark.parametrize('angle', [-8., 7.])
def test_real_sift_masked_crop_recovers_known_pose_with_nonzero_origin(angle):
    scene, board, _ = board_scene()
    matrix = scene.matrix()
    reference = SIFTReference.teach(scene.render(matrix, texture=True), board, matrix)
    transform = cv2.getRotationMatrix2D((640., 512.), angle, 1.03)
    transform[:, 2] += [550., 350.]
    image = cv2.warpAffine(scene.render(matrix, texture=True), transform, (2592, 1944), borderValue=185)
    expected = transform @ np.vstack((matrix, [0., 0., 1.]))
    hint = matrix.copy(); hint[:, 2] += [550., 350.]
    mask = secondary_search_mask(image.shape, board, hint)
    actual, info = reference.estimate(image, board, min_coverage=.08, max_dimension=1600, search_mask=mask)
    np.testing.assert_allclose(project(board.holes, actual), project(board.holes, expected), atol=1.)
    assert all(x > 0 for x in info['sift_roi_origin_px'])
    assert info['sift_search_size'][0]*info['sift_search_size'][1] < 1600*1200*.5


@pytest.mark.parametrize('masked_failure,full_failure', [(False, False), (True, False), (True, True)])
def test_secondary_mask_fallback_keeps_high_resolution_and_guards(monkeypatch, masked_failure, full_failure):
    scene, board, recipe = board_scene()
    matrix = scene.matrix()
    calls = []
    def estimate(image, model, **kwargs):
        calls.append(kwargs)
        if kwargs.get('search_mask') is not None and masked_failure:
            raise ValueError('SIFT match consensus is too weak: masked')
        if kwargs.get('search_mask') is None and full_failure:
            raise ValueError('SIFT match consensus is too weak: full')
        return matrix.copy(), dict(sift_inliers=30, sift_matches=40)
    reference = SimpleNamespace(estimate=estimate)
    intrinsic = SimpleNamespace(undistort_image=lambda image: image.copy())
    monkeypatch.setattr('pcbvision.probe_registration._local_circle_center', lambda *args: None)
    if full_failure:
        with pytest.raises(ValueError, match='masked search:.*full-frame search:'):
            estimate_probe_pose(scene.render(matrix), board, intrinsic, reference, recipe,
                                partial=True, baseline_matrix=matrix)
    else:
        out = estimate_probe_pose(scene.render(matrix), board, intrinsic, reference, recipe,
                                  partial=True, baseline_matrix=matrix)
        np.testing.assert_allclose(out['matrix'], matrix, atol=1e-7)
        assert ('fallback' in out['diagnostics']['sift_search_mode']) == masked_failure
    assert len(calls) == (2 if masked_failure else 1)
    assert all(c['max_dimension'] == 1600 and c['min_coverage'] == .08 for c in calls)
    assert calls[0]['search_mask'] is not None
    if masked_failure:
        assert calls[1].get('search_mask') is None


def test_teaching_uses_full_high_resolution_without_old_baseline_and_primary_stays_960():
    scene, board, recipe = board_scene()
    matrix = scene.matrix()
    calls = []
    reference = SimpleNamespace(estimate=lambda *args, **kwargs: (calls.append(kwargs) or matrix.copy(), {}))
    intrinsic = SimpleNamespace(undistort_image=lambda image: image.copy())
    image = np.full((1024, 1280), 127, np.uint8)
    estimate_probe_pose(image, board, intrinsic, reference, recipe, partial=True)
    assert calls[-1]['max_dimension'] == 1600 and calls[-1]['search_mask'] is None
    estimate_probe_pose(image, board, intrinsic, reference, recipe)
    assert calls[-1] == {'min_coverage': .2}
