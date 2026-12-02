"""Camera-assisted workplane geometry.

The camera intrinsics determine rays in camera coordinates, not robot poses.
This module pairs robot-base TCP poses with chessboard-in-camera observations
while the board remains fixed. OpenCV's robot-world/hand-eye solve then finds
both the TCP-to-camera mounting transform and the board pose in robot base.
All transforms use column vectors and millimetres.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from .geometry import rotation, rpy, vector
from .messages import OperatorValueError


@dataclass
class BoardObservation:
    """One synchronized, stationary TCP pose and board image observation."""
    tcp_base: list
    board_camera_rvec: list
    board_camera_t: list
    reprojection_rms_px: float


@dataclass
class HandEyeResult:
    """Solved transforms, with names spelling out their source/target frames."""
    tcp_camera: list       # camera pose (xyz/rpy) expressed in TCP
    base_board: list       # board pose (xyz/rpy) expressed in robot base
    translation_rms_mm: float
    translation_max_mm: float
    rotation_rms_deg: float
    rotation_max_deg: float
    board_size: list
    square_size_mm: float
    observations: int


def transform(pose):
    p = vector(pose, 6)
    result = np.eye(4)
    result[:3, :3] = rotation(p[3:])
    result[:3, 3] = p[:3]
    return result


def pose_from_transform(value):
    value = np.asarray(value, dtype=float)
    if value.shape != (4, 4) or not np.isfinite(value).all():
        raise OperatorValueError('Invalid camera/robot transform')
    return np.r_[value[:3, 3], rpy(value[:3, :3])].tolist()


def object_grid(board_size, square_mm):
    cols, rows = board_size
    if not (3 <= int(cols) <= 40 and 3 <= int(rows) <= 40 and
            math.isfinite(float(square_mm)) and 0.01 <= float(square_mm) <= 1000):
        raise OperatorValueError('Invalid chessboard dimensions or square size')
    grid = np.zeros((int(cols) * int(rows), 3), np.float32)
    grid[:, :2] = np.mgrid[:int(cols), :int(rows)].T.reshape(-1, 2) * float(square_mm)
    return grid


def detect_board_pose(image, intrinsics):
    """Detect the configured inner-corner grid and solve its pose in camera."""
    image = np.asarray(image)
    size = tuple(int(x) for x in intrinsics['image_size'])
    if image.ndim not in (2, 3) or list(image.shape[1::-1]) != list(size):
        raise OperatorValueError('Camera image dimensions do not match the selected intrinsics')
    board_size = tuple(int(x) for x in intrinsics['board_inner_corners'])
    points = object_grid(board_size, intrinsics['square_size_mm'])
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCornersSB(
        gray, board_size, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if not found or corners is None or len(corners) != len(points):
        raise OperatorValueError('Could not see the complete configured chessboard; hold the robot still and keep all corners visible')
    camera = np.asarray(intrinsics['K'], dtype=np.float64)
    distortion = np.asarray(intrinsics['D'], dtype=np.float64)
    if camera.shape != (3, 3) or distortion.size < 4 or not np.isfinite(camera).all() or not np.isfinite(distortion).all():
        raise OperatorValueError('The selected intrinsics file has invalid K/D parameters')
    ok, rvec, tvec = cv2.solvePnP(points, corners, camera, distortion,
                                  flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise OperatorValueError('Chessboard pose could not be solved')
    projected, _ = cv2.projectPoints(points, rvec, tvec, camera, distortion)
    residual = projected.reshape(-1, 2) - corners.reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
    if not np.isfinite(rms) or rms > 2.0:
        raise OperatorValueError('Chessboard reprojection residual is {rms:.2f} px; improve focus/exposure or verify the intrinsics', rms=rms)
    return rvec.reshape(3).astype(float).tolist(), tvec.reshape(3).astype(float).tolist(), rms


def _rot_distance_deg(a, b):
    delta = a[:3, :3].T @ b[:3, :3]
    return math.degrees(math.acos(float(np.clip((np.trace(delta) - 1) / 2, -1, 1))))


def solve_hand_eye(observations, board_size, square_mm):
    """Solve fixed-board robot-world hand-eye and reject weak/inconsistent sets.

    Use the TCP as the gripper frame because every captured pose is already a
    base-frame TCP pose. Calibrating against the TCP directly makes the returned
    transform immediately usable with the user's calibrated diamond-tip tool.
    """
    if len(observations) < 8:
        raise OperatorValueError('Capture at least 8 paired poses; 12–20 varied views are recommended')
    tcp_poses = [transform(sample.tcp_base) for sample in observations]
    # A fixed-board solve is unobservable from translations alone. Require
    # meaningful rotations about more than one axis before asking OpenCV to fit.
    relative = [tcp_poses[0][:3, :3].T @ pose[:3, :3] for pose in tcp_poses[1:]]
    rotation_vectors = np.asarray([cv2.Rodrigues(r)[0].reshape(3) for r in relative])
    singular = np.linalg.svd(rotation_vectors, compute_uv=False)
    if singular.size < 2 or singular[0] < math.radians(12) or singular[1] < math.radians(5):
        raise OperatorValueError('Pose set has too little rotation diversity. Capture the fixed board at varied robot orientations, tilting about two axes')

    board_to_camera = []
    for item in observations:
        rvec = np.asarray(item.board_camera_rvec, dtype=float).reshape(3, 1)
        rmat, _ = cv2.Rodrigues(rvec)
        pose = np.eye(4)
        pose[:3, :3] = rmat
        pose[:3, 3] = vector(item.board_camera_t, 3)
        board_to_camera.append(pose)

    # OpenCV's ``world2cam`` means cam_T_world, and ``base2gripper`` means
    # TCP_T_base. Its outputs are board_T_base and camera_T_TCP; invert both to
    # get the application transforms base_T_board and TCP_T_camera.
    rbw, tbw, rgc, tgc = cv2.calibrateRobotWorldHandEye(
        [p[:3, :3] for p in board_to_camera],
        [p[:3, 3].reshape(3, 1) for p in board_to_camera],
        [np.linalg.inv(p)[:3, :3] for p in tcp_poses],
        [np.linalg.inv(p)[:3, 3].reshape(3, 1) for p in tcp_poses],
        method=cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH)
    board_base = np.eye(4)
    board_base[:3, :3], board_base[:3, 3] = rbw, np.asarray(tbw).reshape(3)
    camera_tcp = np.eye(4)
    camera_tcp[:3, :3], camera_tcp[:3, 3] = rgc, np.asarray(tgc).reshape(3)
    base_board = np.linalg.inv(board_base)
    tcp_camera = np.linalg.inv(camera_tcp)

    # Every independently observed board pose must agree with the common
    # fixed board pose. These residuals catch wrong intrinsics, moved targets,
    # unsynchronized feedback, and incorrectly paired captures.
    translation_errors, rotation_errors = [], []
    for tcp, board_cam in zip(tcp_poses, board_to_camera):
        predicted = tcp @ tcp_camera @ board_cam
        translation_errors.append(float(np.linalg.norm(predicted[:3, 3] - base_board[:3, 3])))
        rotation_errors.append(_rot_distance_deg(predicted, base_board))
    trms = float(np.sqrt(np.mean(np.square(translation_errors))))
    rrms = float(np.sqrt(np.mean(np.square(rotation_errors))))
    tmax, rmax = max(translation_errors), max(rotation_errors)
    if not np.isfinite([trms, rrms, tmax, rmax]).all():
        raise OperatorValueError('Hand-eye solve returned non-finite residuals')
    if tmax > 3.0 or rmax > 3.0:
        raise OperatorValueError('Hand-eye consistency failed (translation max {tmax:.2f} mm, rotation max {rmax:.2f}°). Keep the board fixed, recapture synchronized poses, and verify camera mode/intrinsics', tmax=tmax, rmax=rmax)
    return HandEyeResult(pose_from_transform(tcp_camera), pose_from_transform(base_board),
                         trms, tmax, rrms, rmax, list(map(int, board_size)),
                         float(square_mm), len(observations))


def plane_points_from_result(result):
    """Return origin, board +X, and board +Y points in robot base millimetres."""
    board = transform(result.base_board)
    cols, rows = result.board_size
    square = result.square_size_mm
    local = np.array([[0., 0., 0.], [cols*square, 0., 0.], [0., rows*square, 0.]])
    return [(board[:3, :3] @ point + board[:3, 3]).tolist() for point in local]
