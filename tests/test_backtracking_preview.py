"""Live overlays share native detector geometry, including mirrors/distortion."""
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from pcbvision.backtracking_preview import BacktrackingPreview, TEMPLATE_COLOR, RESULT_COLOR
from pcbvision.pose_estimation import pose_from_matrix


def setup_preview(mirrored=False):
    outline = np.array([[0, 0], [40, 0], [40, 20], [0, 20], [0, 0]], float)
    board = SimpleNamespace(outline=[outline])
    matrix = np.array([[2., 0., 80.], [0., -2. if mirrored else 2., 120.]])
    image = np.zeros((300, 400, 3), np.uint8)
    result = pose_from_matrix(image, board, matrix)
    template = {k: result[k] for k in ('center_px', 'angle_deg', 'scale_px_per_mm')}
    lens = SimpleNamespace(camera_matrix=[[300., 0., 200.], [0., 300., 150.], [0., 0., 1.]],
                           distortion=[.1, -.03, .001, 0., 0.])
    preview = BacktrackingPreview(board, lens, (400, 300),
                                 SimpleNamespace(cad_to_reference=matrix), template)
    return preview, result


@pytest.mark.parametrize('mirrored', [False, True])
def test_existing_template_and_exact_new_matrix_keep_handedness(mirrored):
    preview, result = setup_preview(mirrored)
    np.testing.assert_allclose(preview.template_matrix(), result['matrix'], atol=1e-12)
    preview.template['matrix'] = result['matrix'].tolist()
    np.testing.assert_allclose(preview.template_matrix(), result['matrix'])


def test_template_toggle_final_contrasting_overlay_and_native_pixels_unchanged():
    preview, result = setup_preview()
    raw = np.zeros((150, 200, 3), np.uint8)
    assert not preview.render(raw).any()
    preview.show_template = True
    template = preview.render(raw)
    center = np.rint(np.asarray(result['center_px']) / 2).astype(int)
    np.testing.assert_array_equal(template[center[1], center[0]], TEMPLATE_COLOR)
    preview.result = result
    final = preview.render(raw)
    np.testing.assert_array_equal(final[center[1], center[0]], RESULT_COLOR)
    preview.show_template = False
    preview.result = None
    assert not preview.render(raw).any()
    assert not raw.any()


def test_live_pixels_are_undistorted_with_scaled_intrinsics_and_cached_maps():
    preview, _ = setup_preview()
    raw = np.random.default_rng(5).integers(0, 256, (150, 200, 3), dtype=np.uint8)
    before = raw.copy()
    expected_k = np.diag([.5, .5, 1.]) @ np.array(preview.intrinsics.camera_matrix)
    expected = cv2.undistort(raw, expected_k, np.array(preview.intrinsics.distortion), None, expected_k)
    # OpenCV's tiled undistort uses fixed maps; cached float maps can round
    # a handful of interpolation coordinates differently on pixel boundaries.
    difference = np.abs(preview.render(raw).astype(float) - expected.astype(float))
    assert difference.mean() < .01 and difference.max() <= 8
    maps = preview._maps
    preview.render(raw)
    assert preview._maps is maps
    np.testing.assert_array_equal(raw, before)
