"""Regression checks for camera-pixel to calibrated-plane affine mapping."""
import unittest
import json
import tempfile
from pathlib import Path

import numpy as np

from pcbvision.planar_affine import (CameraIntrinsics, PlanarSample, fit_12_point,
                                     fit_affine, pixel_offset_to_robot,
                                     pixel_offset_to_robot_at_yaw, yaw_to_center_image)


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

    def test_twelve_pose_fit_uses_nine_xy_and_three_yaw_views(self):
        jacobian = np.array([[.1, .015], [-.02, .12]])
        pixel_to_robot = np.column_stack([jacobian, [4., -3.]])
        pixels = np.array([[100, 100], [900, 100], [100, 700], [900, 700],
                           [300, 250], [700, 250], [300, 550], [700, 550], [500, 400]], float)
        xy = (jacobian @ pixels.T).T + pixel_to_robot[:, 2]
        samples = [PlanarSample('', p.tolist(), r.tolist(), [0, 0, 10], 50., 10., 'xy')
                   for p, r in zip(pixels, xy)]
        center = np.array([500., 400.])
        orbit = np.array([[120., 10.], [-8., 90.]])
        for yaw in (-20., 10., 40.):
            angle = np.radians(yaw-10.)
            point = center+orbit@np.array([np.cos(angle), np.sin(angle)])
            samples.append(PlanarSample('', point.tolist(), xy[0].tolist(), [0, 0, yaw], 50., yaw, 'yaw'))
        fit = fit_12_point(samples)
        np.testing.assert_allclose(fit.translation.matrix, pixel_to_robot, atol=1e-5)
        np.testing.assert_allclose(fit.rotation_center_px, center, atol=1e-5)
        np.testing.assert_allclose(fit.rotation_orbit_basis_px, orbit, atol=1e-5)
        self.assertAlmostEqual(fit.calibration_z_mm, 50.)
        delta = pixel_offset_to_robot_at_yaw(fit.translation.matrix, [400, 300], [500, 400], 30.)
        np.testing.assert_allclose(delta, np.array([[np.cos(np.pi/6), -np.sin(np.pi/6)],
                                                     [np.sin(np.pi/6), np.cos(np.pi/6)]]) @ jacobian @ [100, 100])
        yaw_move = yaw_to_center_image(center+orbit@np.array([1., 0.]),
                                       center+orbit@np.array([0., 1.]), center.tolist(), orbit.tolist())
        self.assertAlmostEqual(yaw_move, 90., places=5)

    def test_twelve_pose_fit_rejects_workpiece_z_drift(self):
        samples = [PlanarSample('', [i*100., (i % 3)*100.], [i*3., (i % 3)*4.],
                                [0, 0, 0], 20. + (1. if i == 11 else 0.), 0.,
                                'xy' if i < 9 else 'yaw') for i in range(12)]
        with self.assertRaisesRegex(ValueError, 'workpiece Z'):
            fit_12_point(samples)


if __name__ == '__main__':
    unittest.main()
