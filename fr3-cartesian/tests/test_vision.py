import cv2
import numpy as np
import pytest

from fr3_cartesian.vision import BoardObservation, solve_hand_eye, transform


def make_observations():
    # Known TCP->camera and base->board transforms. Camera sees one fixed
    # chessboard while the robot changes orientation about two axes.
    tcp_camera = transform([38., -12., 74., 8., -13., 4.])
    base_board = transform([420., 80., 12., 2., -3., 17.])
    tcp_poses = [
        [330, -40, 300, 0, 0, 0], [350, 15, 315, 17, 4, 9],
        [370, 40, 335, -11, 21, 14], [390, -10, 360, 20, -18, -12],
        [360, 65, 330, -23, -15, 25], [340, 30, 375, 13, 24, -20],
        [400, 20, 320, -17, 8, -28], [380, -55, 345, 25, 14, 19],
        [355, -20, 390, -8, -25, 11],
    ]
    observations = []
    for pose in tcp_poses:
        base_tcp = transform(pose)
        camera_board = np.linalg.inv(base_tcp @ tcp_camera) @ base_board
        rvec, _ = cv2.Rodrigues(camera_board[:3, :3])
        observations.append(BoardObservation(pose, rvec.reshape(3).tolist(),
                                             camera_board[:3, 3].tolist(), .25))
    return observations, tcp_camera, base_board


def test_fixed_board_handeye_recovers_tcp_camera_and_base_board():
    samples, expected_tcp_camera, expected_base_board = make_observations()
    result = solve_hand_eye(samples, [11, 8], 3.)
    assert np.allclose(transform(result.tcp_camera), expected_tcp_camera, atol=1e-5)
    assert np.allclose(transform(result.base_board), expected_base_board, atol=1e-5)
    assert result.translation_max_mm < 1e-5
    assert result.rotation_max_deg < 1e-5


def test_handeye_requires_rotations_about_two_axes():
    samples, _, _ = make_observations()
    same = [BoardObservation([300+i*5, 0, 300, 0, 0, i*3], [0, 0, 0], [0, 0, 80], .2)
            for i in range(9)]
    with pytest.raises(ValueError, match='rotation diversity'):
        solve_hand_eye(same, [11, 8], 3.)


def test_handeye_rejects_a_moved_chessboard():
    samples, _, _ = make_observations()
    samples[-1].board_camera_t[0] += 12
    with pytest.raises(ValueError, match='consistency failed'):
        solve_hand_eye(samples, [11, 8], 3.)
