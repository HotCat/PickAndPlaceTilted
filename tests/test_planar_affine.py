"""Regression checks for camera-pixel to calibrated-plane affine mapping."""
import unittest
import json
import tempfile
from pathlib import Path

import numpy as np

from pcbvision.planar_affine import CameraIntrinsics, PlanarSample, fit_affine, pixel_offset_to_robot


class PlanarAffineTests(unittest.TestCase):
    def test_recovers_pixel_to_plane_mapping_and_verification_delta(self):
        matrix = np.array([[.18, -.025, 34.], [.012, .21, -18.]])
        pixels = np.array([[100, 100], [900, 100], [100, 700], [900, 700],
                           [430, 210], [250, 550], [700, 410], [560, 650]], float)
        robot = (matrix[:, :2] @ pixels.T).T + matrix[:, 2]
        samples = [PlanarSample('', p.tolist(), r.tolist(), [180, 0, 90])
                   for p, r in zip(pixels, robot)]
        fit = fit_affine(samples)
        np.testing.assert_allclose(fit.matrix, matrix, atol=1e-5)
        self.assertEqual(sum(fit.inliers), len(samples))
        self.assertLess(fit.rms_mm, 1e-4)
        # Pixel point q moving to image center c uses M_linear @ (c - q).
        delta = pixel_offset_to_robot(fit.matrix, [300, 250], [500, 400])
        np.testing.assert_allclose(delta, matrix[:, :2] @ [200, 150], atol=1e-5)

    def test_ransac_rejects_single_bad_pose(self):
        pixels = np.array([[100, 100], [900, 100], [100, 700], [900, 700],
                           [430, 210], [250, 550], [700, 410]], float)
        linear = np.array([[.2, .01], [-.02, .18]])
        robot = (linear @ pixels.T).T + [10, -20]
        robot[-1] += [100, -80]
        samples = [PlanarSample('', p.tolist(), r.tolist(), [0, 0, 0])
                   for p, r in zip(pixels, robot)]
        fit = fit_affine(samples, ransac_threshold_mm=.5)
        self.assertEqual(sum(fit.inliers), 6)
        self.assertFalse(fit.inliers[-1])

    def test_requires_six_samples_and_two_dimensional_coverage(self):
        samples = [PlanarSample('', [100+i*50, 200], [i*3., 4.], [0, 0, 0])
                   for i in range(6)]
        with self.assertRaisesRegex(ValueError, 'both image and workpiece X/Y'):
            fit_affine(samples)
        with self.assertRaisesRegex(ValueError, 'at least 6'):
            fit_affine(samples[:5])

    def test_intrinsics_are_identity_checked_and_undistort_frame(self):
        camera = {'backend': 'mindvision', 'serial': 'camera-123', 'native_size': [80, 60],
                  'resolution_id': 0, 'reverse_x': False, 'reverse_y': False}
        data = {'schema_version': 1, 'kind': 'camera_intrinsics', 'model': 'opencv_pinhole_brown5',
                'identity': {'backend': 'mindvision', 'serial': 'camera-123', 'image_size': [80, 60],
                             'resolution_id': 0, 'reverse_x': 0, 'reverse_y': 0},
                'image_size': [80, 60], 'K': [[70., 0., 40.], [0., 70., 30.], [0., 0., 1.]],
                'D': [-.1, .01, 0., 0., 0.], 'status': 'fit_complete_requires_independent_validation',
                'warnings': []}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'intrinsics.json'
            path.write_text(json.dumps(data))
            calibration = CameraIntrinsics.load(path, camera)
            frame = np.zeros((60, 80), np.uint8)
            rectified = calibration.undistort_image(frame)
            self.assertEqual(rectified.shape, frame.shape)
            with self.assertRaisesRegex(ValueError, 'serial'):
                CameraIntrinsics.load(path, {**camera, 'serial': 'other-camera'})
            with self.assertRaisesRegex(ValueError, 'Image size changed'):
                calibration.undistort_image(np.zeros((30, 40), np.uint8))


if __name__ == '__main__':
    unittest.main()
