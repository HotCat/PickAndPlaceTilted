"""Apply a saved probe-pad recipe and SIFT seed to a fresh PCB frame."""
from __future__ import annotations

import cv2
import numpy as np

from tools.align_pcb_cad import _local_circle_center, fit_similarity

from .pose_estimation import draw_pose_overlay, pose_from_matrix


def _probe_features(board, recipe):
    """Resolve saved CAD identities against the active board before fitting."""
    if recipe.get('schema') != 'pcbvision.probe_anchors.v1':
        raise ValueError('The selected production profile has no probe-pad recipe')
    if recipe.get('units') != board.units:
        raise ValueError('Probe recipe units do not match the active CAD')
    origin = np.asarray(recipe.get('board_origin_cad_mm'), dtype=np.float64)
    if origin.shape != (2,) or not np.allclose(origin, board.origin, atol=1e-4, rtol=0):
        raise ValueError('Probe recipe origin does not match the active CAD')
    features = []
    used = set()
    for item in recipe.get('probe_anchors', []):
        matches = [index for index, feature in enumerate(board.circle_features)
                   if feature.handle == item.get('dxf_handle') and feature.layer == item.get('layer')
                   and np.allclose(feature.center, item.get('center_board_mm', []), atol=1e-4, rtol=0)
                   and abs(float(feature.radius) - float(item.get('radius_mm', 0))) < 1e-4]
        if len(matches) != 1 or matches[0] in used:
            raise ValueError('A saved probe-pad selection does not match the active CAD')
        index = matches[0]
        used.add(index)
        features.append(board.circle_features[index])
    if len(features) < 2:
        raise ValueError('The selected profile needs at least two distinct probe-pad anchors')
    return features


def estimate_probe_pose(frame, board, intrinsics, reference, recipe, *, partial=False):
    """Estimate center and angle using only saved probe pads and SIFT texture.

    Fixture holes remain visualization-only. A fresh frame is undistorted
    before SIFT and local circle refinement, matching the training workflow.
    """
    if intrinsics is None:
        raise ValueError('Select camera intrinsics in the production profile')
    if reference is None:
        raise ValueError('Teach and save a SIFT reference in the probe-pad registration window')
    features = _probe_features(board, recipe)
    image = intrinsics.undistort_image(np.asarray(frame))
    gray = image if image.ndim == 2 else cv2.cvtColor(image[:, :, :3], cv2.COLOR_BGR2GRAY)
    # Transport views may contain only a PCB patch. Keep the normal registration
    # coverage threshold for initial pickup localization; secondary fixture
    # matching accepts a smaller spatial footprint but retains SIFT's inlier,
    # consensus and distinct-feature requirements.
    matrix, sift_info = reference.estimate(gray, board, min_coverage=.08 if partial else .2)
    scale = float(np.linalg.norm(matrix[:, 0]))
    cad_points = np.asarray([feature.center for feature in features], dtype=np.float64)
    image_points = []
    for feature, cad_point in zip(features, cad_points):
        predicted = cad_point @ matrix[:, :2].T + matrix[:, 2]
        refined = _local_circle_center(gray, predicted, feature.radius * scale)
        image_points.append(predicted if refined is None else refined)
    image_points = np.asarray(image_points, dtype=np.float64)
    params, fitted = fit_similarity(cad_points, image_points)
    scale_fit, angle = params[:2]
    c, s = np.cos(angle), np.sin(angle)
    linear = scale_fit * np.array([[c, s], [s, -c]], dtype=np.float64)
    translation = fitted.mean(axis=0) - cad_points.mean(axis=0) @ linear.T
    cad_to_image = np.column_stack((linear, translation))
    residuals = np.linalg.norm(fitted - image_points, axis=1)
    diagnostics = {
        'method': 'saved probe pads + SIFT',
        'probe_pair_count': len(features),
        'probe_fit_rms_px': float(np.sqrt(np.mean(residuals ** 2))),
        **sift_info,
    }
    result = pose_from_matrix(image, board, cad_to_image, diagnostics)
    result['overlay'] = draw_pose_overlay(image, board, result)
    return result
