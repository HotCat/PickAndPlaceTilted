"""Apply a saved probe-pad recipe and SIFT seed to a fresh PCB frame."""
from __future__ import annotations

import cv2
import numpy as np
from functools import lru_cache
import time

from tools.align_pcb_cad import _local_circle_center, fit_similarity

from .pose_estimation import draw_pose_overlay, pose_from_matrix
from .registration import project


def secondary_search_mask(shape, board, baseline_matrix):
    """A speed hint, not a constraint on the valid correction workspace.

    Project the taught fixture's CAD into undistorted pixels. Expand the PCB
    hull for 3 mm translation, 10 degree rotation and 5% scale change. Larger
    displacement or a stale visual hint can still use a full-frame high-res
    fallback; robot travel and calibration guards remain downstream.
    """
    matrix = np.asarray(baseline_matrix, dtype=float)
    if matrix.shape != (2, 3) or not np.isfinite(matrix).all():
        raise ValueError('Secondary search hint must be a finite 2 by 3 matrix')
    scale = float(np.linalg.norm(matrix[:, 0]))
    if scale <= 0:
        raise ValueError('Secondary search hint has invalid scale')
    points = project(np.concatenate(board.outline), matrix)
    center = project(np.asarray([board.size / 2]), matrix)[0]
    return _cached_secondary_mask(tuple(shape), tuple(map(tuple, points)), tuple(center), scale)


@lru_cache(maxsize=4)
def _cached_secondary_mask(shape, polygon, center, scale):
    # Cache only geometry-derived masks, never camera frames or registration
    # results. A changed profile, baseline, CAD or native size gets a new key.
    points = np.asarray(polygon)
    radius = float(np.max(np.linalg.norm(points-center, axis=1)))
    margin = int(np.ceil(3.*scale + 2.*radius*np.sin(np.deg2rad(5.)) + .05*radius + 16.))
    # Fill on a padded canvas first: a partially offscreen board must retain
    # its near-frame search margin even if its nominal polygon is offscreen.
    height, width = shape
    margin = min(margin, max(width, height))
    mask = np.zeros((height+2*margin, width+2*margin), np.uint8)
    hull = cv2.convexHull(np.float32(points + margin))
    cv2.fillConvexPoly(mask, np.rint(hull).astype(np.int32), 255)
    # Distance-transform dilation avoids a huge morphology kernel at 5 MP.
    expanded = cv2.distanceTransform(255-mask, cv2.DIST_L2, 3) <= margin
    result = expanded[margin:margin+height, margin:margin+width].astype(np.uint8)*255
    result.setflags(write=False)
    return result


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


def estimate_probe_pose(frame, board, intrinsics, reference, recipe, *, partial=False, baseline_matrix=None):
    """Estimate center and angle using only saved probe pads and SIFT texture.

    Fixture holes remain visualization-only. A fresh frame is undistorted
    before SIFT and local circle refinement, matching the training workflow.
    """
    started = time.perf_counter()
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
    if partial:
        mask = secondary_search_mask(gray.shape, board, baseline_matrix) if baseline_matrix is not None else None
        try:
            matrix, sift_info = reference.estimate(gray, board, min_coverage=.08,
                                                 max_dimension=1600, search_mask=mask)
            sift_info['sift_search_mode'] = 'secondary masked 1600' if mask is not None else 'secondary full 1600'
        except ValueError as exc:
            if mask is None:
                raise
            # Do not accept a weak ROI pose or loosen its gates. Retry the same
            # native exposure with a wider search; normal capture-drift checks
            # still reject a result if processing outlives stationary feedback.
            try:
                matrix, sift_info = reference.estimate(gray, board, min_coverage=.08, max_dimension=1600)
            except ValueError as full_error:
                raise ValueError(f'Secondary high-resolution matching failed: masked search: {exc}; '
                                 f'full-frame search: {full_error}') from full_error
            sift_info.update(sift_search_mode='secondary full 1600 fallback', sift_roi_rejection=str(exc))
    else:
        matrix, sift_info = reference.estimate(gray, board, min_coverage=.2)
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
    result['diagnostics']['registration_ms'] = (time.perf_counter()-started)*1000.
    return result
