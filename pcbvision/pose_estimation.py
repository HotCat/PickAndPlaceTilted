"""CAD-referenced PCB center and in-plane angle from a camera image.

The coarse registration uses the board's four fixture holes to generate pose
hypotheses and scores those hypotheses against the visible CAD outline. The
intrinsic profile, when supplied, is applied before feature detection so the
image coordinates reported here belong to the rectified image.
"""
from __future__ import annotations

import math

import cv2
import numpy as np

from .registration import coarse_pose, project


def outline_centroid(outline):
    """Return the area centroid of the connected CAD outline in local mm."""
    pieces = [np.asarray(piece, dtype=np.float64).reshape(-1, 2) for piece in outline]
    if not pieces or any(len(piece) < 2 for piece in pieces):
        raise ValueError('The CAD board has no usable closed outline')
    polygon = pieces[0]
    for piece in pieces[1:]:
        if np.linalg.norm(polygon[-1] - piece[0]) < 1e-3:
            polygon = np.vstack((polygon, piece[1:]))
        elif np.linalg.norm(polygon[-1] - piece[-1]) < 1e-3:
            polygon = np.vstack((polygon, piece[-2::-1]))
        else:
            raise ValueError('The CAD outline is disconnected; select a single closed PCB boundary')
    if np.linalg.norm(polygon[-1] - polygon[0]) > 1e-3:
        raise ValueError('The CAD outline is open; select a closed PCB boundary')
    x, y = polygon[:-1].T
    next_x, next_y = polygon[1:].T
    cross = x * next_y - next_x * y
    twice_area = float(cross.sum())
    if abs(twice_area) < 1e-9:
        raise ValueError('The CAD board outline has zero area')
    center_x = float(((x + next_x) * cross).sum() / (3 * twice_area))
    center_y = float(((y + next_y) * cross).sum() / (3 * twice_area))
    return np.array([center_x, center_y], dtype=np.float64)


def estimate_pcb_pose(frame, board, intrinsics=None, reference=None):
    """Estimate PCB area-center pixel and CAD +X angle in image coordinates.

    Rotation is reported in degrees with image Y increasing downward, so a
    positive angle appears clockwise on the preview. Pixel center and angle
    refer to the undistorted frame when an intrinsic profile is provided.
    """
    image = np.asarray(frame)
    if image.dtype != np.uint8 or image.ndim not in (2, 3):
        raise ValueError('Expected a native 8-bit grayscale or color camera frame')
    if image.ndim == 3 and image.shape[2] not in (1, 3, 4):
        raise ValueError('Unsupported camera image channel count')
    if intrinsics is not None:
        image = intrinsics.undistort_image(image)
    gray = image if image.ndim == 2 else cv2.cvtColor(
        image[:, :, :3] if image.shape[2] == 4 else image,
        cv2.COLOR_BGR2GRAY)
    diagnostics = {}
    matrix, _candidates = coarse_pose(gray, board, reference=reference, diagnostics=diagnostics)
    return pose_from_matrix(image, board, matrix, diagnostics)


def pose_from_matrix(image, board, matrix, diagnostics=None):
    """Build the usual center/angle result from an already measured CAD pose.

    This lets the probe-pad editor share a manually verified registration with
    the preview without asking the independent fixture-hole detector to agree.
    The supplied image and matrix must use the same (native or rectified) pixels.
    """
    image = np.asarray(image)
    matrix = np.asarray(matrix, dtype=np.float64)
    if matrix.shape != (2, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError('Expected a finite 2×3 CAD-to-image transform')
    center_mm = outline_centroid(board.outline)
    center_px = project(center_mm.reshape(1, 2), matrix)[0]
    # CAD X is the first matrix column. OpenCV image Y points down, making this
    # a clockwise-positive display angle for the usual camera convention.
    angle_deg = math.degrees(math.atan2(matrix[1, 0], matrix[0, 0]))
    return {
        'image': image,
        'matrix': np.asarray(matrix, dtype=np.float64),
        'center_mm': center_mm,
        'center_px': center_px,
        'angle_deg': angle_deg,
        'scale_px_per_mm': float(np.linalg.norm(matrix[:, 0])),
        'diagnostics': dict(diagnostics or {}),
    }


def draw_pose_overlay(image, board, result):
    """Draw CAD outline and its area centroid on an owned image copy."""
    image = np.asarray(image)
    if image.ndim == 2:
        output = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 1:
        output = cv2.cvtColor(image[:, :, 0], cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 4:
        output = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    else:
        output = image[:, :, :3].copy()
    matrix = result['matrix']
    for segment in board.outline:
        points = np.rint(project(segment, matrix)).astype(np.int32)
        cv2.polylines(output, [points], False, (35, 235, 70), 2, cv2.LINE_AA)
    x, y = np.rint(result['center_px']).astype(int)
    cv2.drawMarker(output, (x, y), (0, 30, 255), cv2.MARKER_CROSS, 27, 2, cv2.LINE_AA)
    cv2.circle(output, (x, y), 7, (0, 30, 255), 2, cv2.LINE_AA)
    label = f"PCB center ({result['center_px'][0]:.1f}, {result['center_px'][1]:.1f}) px  angle {result['angle_deg']:+.2f} deg"
    cv2.rectangle(output, (8, 8), (min(output.shape[1] - 1, 8 + 760), 42), (20, 25, 30), -1)
    cv2.putText(output, label, (16, 31), cv2.FONT_HERSHEY_SIMPLEX, .62,
                (245, 245, 245), 1, cv2.LINE_AA)
    return output
