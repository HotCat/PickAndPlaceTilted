"""Robust planar pixel-to-robot mapping from a fixed chessboard fiducial.

This is an affine calibration, not a full 3-D camera/robot hand-eye solve. It
models local image displacement as planar robot displacement and is valid only
for the calibrated camera mode, working plane, lens/focus and fixed camera
orientation. Robot target motion remains the responsibility of FR3 Studio.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path

import cv2
import numpy as np


@dataclass
class PlanarSample:
    image: str
    fiducial_px: list[float]
    robot_xy_mm: list[float]
    tcp_rpy_deg: list[float]


@dataclass
class AffineFit:
    matrix: list[list[float]]
    inliers: list[bool]
    residuals_mm: list[float]
    rms_mm: float
    max_mm: float
    pixel_span: list[float]
    robot_span_mm: list[float]


@dataclass
class CameraIntrinsics:
    """Validated OpenCV pinhole/Brown model bound to a camera acquisition mode."""
    path: str
    identity: dict
    camera_matrix: list[list[float]]
    distortion: list[float]
    status: str
    warnings: list[str]

    @classmethod
    def load(cls, path, camera):
        """Load intrinsics only when camera serial/mode/flips exactly match."""
        try:
            data = json.loads(Path(path).read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ValueError(f'Cannot read intrinsic calibration: {exc}') from exc
        if data.get('schema_version') != 1 or data.get('kind') != 'camera_intrinsics' or data.get('model') != 'opencv_pinhole_brown5':
            raise ValueError('Select a supported fitted camera-intrinsics JSON profile')
        identity = data.get('identity') or {}
        checks = {
            'backend': camera.get('backend', '').lower(),
            'serial': camera.get('serial', ''),
            'image_size': list(camera.get('native_size') or []),
            'resolution_id': camera.get('resolution_id'),
            'reverse_x': int(bool(camera.get('reverse_x'))),
            'reverse_y': int(bool(camera.get('reverse_y'))),
        }
        for key, expected in checks.items():
            actual = identity.get(key)
            if key == 'backend' and isinstance(actual, str):
                actual = actual.lower()
            if key == 'image_size':
                actual = list(actual or [])
            if actual != expected:
                raise ValueError(f'Intrinsic profile {key}={actual!r} does not match the open camera {expected!r}')
        size = list(data.get('image_size') or [])
        if size != checks['image_size']:
            raise ValueError(f'Intrinsic image size {size} does not match current camera size {checks["image_size"]}')
        matrix = np.asarray(data.get('K'), dtype=np.float64)
        distortion = np.asarray(data.get('D'), dtype=np.float64).reshape(-1)
        if matrix.shape != (3, 3) or distortion.shape != (5,) or not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
            raise ValueError('Intrinsic profile has invalid K or Brown distortion coefficients')
        if matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or abs(np.linalg.det(matrix)) < 1e-12:
            raise ValueError('Intrinsic camera matrix is singular or has invalid focal lengths')
        status = data.get('status', '')
        if status not in ('needs_review', 'fit_complete_requires_independent_validation'):
            raise ValueError(f'Intrinsic profile status {status!r} is not a fitted calibration')
        if data.get('warnings'):
            # Warnings are shown to the operator, but fit output still records
            # the exact selected file so its quality is reviewable.
            warnings = list(map(str, data['warnings']))
        else:
            warnings = []
        return cls(str(Path(path).expanduser().resolve()), identity, matrix.tolist(),
                   distortion.tolist(), status, warnings)

    def undistort_image(self, image):
        image = np.asarray(image)
        if image.ndim not in (2, 3) or image.shape[1::-1] != tuple(self.identity['image_size']):
            raise ValueError('Image size changed since the selected intrinsic calibration')
        matrix = np.asarray(self.camera_matrix, dtype=np.float64)
        distortion = np.asarray(self.distortion, dtype=np.float64)
        # Keep K as the output projection so rectified coordinates retain the
        # same dimensions and the preview center remains the frame center.
        return cv2.undistort(image, matrix, distortion, None, matrix)


def chessboard_center(image, board_size):
    """Find the center-grid fiducial from the complete SB chessboard grid.

    The fiducial is defined as the geometric center of the inner-corner grid.
    For even row/column counts, this is the midpoint between the two central
    grid lines. That definition remains unambiguous across board parity and
    avoids guessing the alternating square color.
    """
    image = np.asarray(image)
    cols, rows = map(int, board_size)
    if cols < 3 or rows < 3 or image.ndim not in (2, 3) or image.dtype != np.uint8:
        raise ValueError('Invalid image or chessboard inner-corner dimensions')
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(
        gray, (cols, rows), cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if not found or corners is None or len(corners) != cols * rows:
        raise ValueError('Full fiducial chessboard not detected; keep all corners visible and focused')
    grid = corners.reshape(rows, cols, 2).astype(np.float64)
    # Bilinear interpolation at the geometric center of the detected inner
    # corner lattice; this follows the board orientation returned by OpenCV.
    x = (cols - 1) / 2
    y = (rows - 1) / 2
    x0, y0 = int(math.floor(x)), int(math.floor(y))
    x1, y1 = min(cols - 1, x0 + 1), min(rows - 1, y0 + 1)
    fx, fy = x - x0, y - y0
    top = grid[y0, x0] * (1 - fx) + grid[y0, x1] * fx
    bottom = grid[y1, x0] * (1 - fx) + grid[y1, x1] * fx
    center = top * (1 - fy) + bottom * fy
    if not np.isfinite(center).all():
        raise ValueError('Chessboard center detection returned invalid coordinates')
    return center.tolist(), corners.reshape(-1, 2).astype(float).tolist()


def fit_affine(samples, ransac_threshold_mm=2.0):
    """Fit image-pixel -> workpiece-plane XY in mm with OpenCV RANSAC.

    At least six inlier views are required by this workflow. The sample set
    must cover image X/Y and robot X/Y; repeated views at nearly one position
    cannot identify a useful two-dimensional affine mapping.
    """
    if len(samples) < 6:
        raise ValueError('Capture at least 6 image/robot pose pairs')
    if not math.isfinite(ransac_threshold_mm) or not .05 <= ransac_threshold_mm <= 20:
        raise ValueError('RANSAC threshold must be between 0.05 and 20 mm')
    pixels = np.asarray([s.fiducial_px for s in samples], dtype=np.float32)
    robot = np.asarray([s.robot_xy_mm for s in samples], dtype=np.float32)
    if pixels.shape != (len(samples), 2) or robot.shape != (len(samples), 2) or \
            not np.isfinite(pixels).all() or not np.isfinite(robot).all():
        raise ValueError('Calibration contains invalid pixel or robot coordinates')
    pixel_span = np.ptp(pixels, axis=0)
    robot_span = np.ptp(robot, axis=0)
    if np.any(pixel_span < 20) or np.any(robot_span < 2):
        raise ValueError('Views must span at least 20 pixels and 2 mm in both image and workpiece X/Y')
    matrix, inlier_mask = cv2.estimateAffine2D(
        pixels, robot, method=cv2.RANSAC, ransacReprojThreshold=ransac_threshold_mm,
        maxIters=5000, confidence=.995, refineIters=20)
    if matrix is None or inlier_mask is None or not np.isfinite(matrix).all():
        raise ValueError('OpenCV could not fit a 2-D affine mapping; collect more widely spaced views')
    inliers = inlier_mask.reshape(-1).astype(bool)
    if int(inliers.sum()) < 6:
        raise ValueError(f'Only {int(inliers.sum())} inliers; at least 6 are required')
    predicted = cv2.transform(pixels.reshape(1, -1, 2), matrix).reshape(-1, 2)
    residual = np.linalg.norm(predicted - robot, axis=1)
    good = residual[inliers]
    rms, maximum = float(np.sqrt(np.mean(good ** 2))), float(np.max(good))
    linear = matrix[:, :2]
    determinant = float(np.linalg.det(linear))
    if abs(determinant) < 1e-12 or not np.isfinite(determinant):
        raise ValueError('Fitted affine matrix is singular')
    return AffineFit(matrix.tolist(), inliers.tolist(), residual.tolist(), rms, maximum,
                     pixel_span.astype(float).tolist(), robot_span.astype(float).tolist())


def pixel_offset_to_robot(matrix, pixel_from, pixel_to):
    """Convert an image displacement into a planar robot displacement."""
    matrix = np.asarray(matrix, dtype=float)
    start, end = np.asarray(pixel_from, dtype=float), np.asarray(pixel_to, dtype=float)
    if matrix.shape != (2, 3) or start.shape != (2,) or end.shape != (2,) or \
            not np.isfinite(matrix).all() or not np.isfinite(start).all() or not np.isfinite(end).all():
        raise ValueError('Invalid affine matrix or pixel coordinates')
    return (matrix[:, :2] @ (end - start)).tolist()
