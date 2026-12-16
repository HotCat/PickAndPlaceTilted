"""CAD pose metrics and visualization, independent of camera hardware."""
import unittest
from unittest.mock import patch

import numpy as np

from pcbvision.cad import BoardModel
from pcbvision.pose_estimation import draw_pose_overlay, estimate_pcb_pose, outline_centroid


class PcbPoseEstimationTests(unittest.TestCase):
    def setUp(self):
        self.outline = np.array([[0., 0.], [40., 0.], [40., 20.], [20., 20.],
                                 [20., 30.], [0., 30.], [0., 0.]])
        self.board = BoardModel(np.zeros(2), [self.outline], np.array([[2., 2.], [38., 2.],
                            [2., 28.], [38., 28.]]), np.full(4, .7), ['a', 'b', 'c', 'd'],
                            np.array([40., 30.]), 'mm')

    def test_area_centroid_accounts_for_notched_outline(self):
        np.testing.assert_allclose(outline_centroid(self.board.outline), [18., 13.])

    def test_pose_is_estimated_from_undistorted_frame_and_cad_x_angle(self):
        image = np.full((240, 320), 100, np.uint8)
        undistorted = np.full_like(image, 150)

        class Intrinsics:
            called = False

            def undistort_image(self, frame):
                self.called = True
                return undistorted

        intrinsic = Intrinsics()
        angle = np.radians(27.)
        linear = 8. * np.array([[np.cos(angle), np.sin(angle)],
                                [np.sin(angle), -np.cos(angle)]])
        matrix = np.column_stack((linear, [100., 180.]))
        def fit_pose(gray, board, reference=None, diagnostics=None):
            diagnostics['method'] = 'test'
            return matrix, np.empty((0, 3))
        with patch('pcbvision.pose_estimation.coarse_pose',
                   side_effect=fit_pose) as fit:
            result = estimate_pcb_pose(image, self.board, intrinsic)
        self.assertTrue(intrinsic.called)
        np.testing.assert_array_equal(fit.call_args.args[0], undistorted)
        np.testing.assert_allclose(result['center_px'],
                                   np.array([100., 180.]) + linear @ [18., 13.])
        self.assertAlmostEqual(result['angle_deg'], 27.)
        self.assertAlmostEqual(result['scale_px_per_mm'], 8.)
        self.assertEqual(result['diagnostics']['method'], 'test')

    def test_overlay_marks_center_and_keeps_source_unchanged(self):
        image = np.zeros((300, 400), np.uint8)
        result = {'matrix': np.array([[8., 0., 50.], [0., -8., 250.]]),
                  'center_px': np.array([200., 120.]), 'angle_deg': 0.}
        overlay = draw_pose_overlay(image, self.board, result)
        self.assertEqual(overlay.shape, (300, 400, 3))
        self.assertEqual(int(image.sum()), 0)
        self.assertGreater(int(overlay[120, 200, 2]), 100)


if __name__ == '__main__':
    unittest.main()
