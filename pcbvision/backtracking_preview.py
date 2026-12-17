"""Display-only backtracking overlays in the detector's undistorted pixel space.

Remap the small preview using scaled intrinsics, never modify native images
used by registration. Cache maps so live repainting does not redo calibration.
"""
import cv2
import numpy as np

from .pose_estimation import outline_centroid
from .registration import project

TEMPLATE_COLOR = (255, 230, 0)  # BGR cyan
RESULT_COLOR = (0, 140, 255)    # BGR orange


class BacktrackingPreview:
    def __init__(self, board, intrinsics, native_size, reference, template=None):
        self.board, self.intrinsics = board, intrinsics
        self.native_size = np.asarray(native_size, dtype=float)
        self.reference = reference
        self.template = template
        self.result = None
        self.show_template = False
        self._size = None
        self._maps = None

    def template_matrix(self):
        if 'matrix' in self.template:
            return np.asarray(self.template['matrix'], dtype=float)
        # Earlier templates saved center/angle/scale only. Preserve the verified
        # reference's handedness (including camera mirrors), shear and aspect.
        basis = np.asarray(self.reference.cad_to_reference, dtype=float)[:, :2]
        angle = np.radians(self.template['angle_deg']) - np.arctan2(basis[1, 0], basis[0, 0])
        rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        basis = rotation @ basis * (self.template['scale_px_per_mm'] / np.linalg.norm(basis[:, 0]))
        offset = np.asarray(self.template['center_px']) - basis @ outline_centroid(self.board.outline)
        return np.column_stack((basis, offset))

    def render(self, frame):
        h, w = frame.shape[:2]
        scale = np.array([w, h]) / self.native_size
        if self._size != (w, h):
            matrix = np.diag([*scale, 1.]) @ np.asarray(self.intrinsics.camera_matrix, dtype=float)
            self._maps = cv2.initUndistortRectifyMap(
                matrix, np.asarray(self.intrinsics.distortion, dtype=float), None,
                matrix, (w, h), cv2.CV_32FC1)
            self._size = (w, h)
        output = cv2.remap(frame, *self._maps, cv2.INTER_LINEAR)
        if output.ndim == 2:
            output = cv2.cvtColor(output, cv2.COLOR_GRAY2BGR)
        if self.show_template and self.template:
            self._draw(output, self.template_matrix(), self.template['center_px'], scale,
                       TEMPLATE_COLOR, bounding_box=False)
            self._label(output, 'Template', TEMPLATE_COLOR, 22)
        if self.result is not None:
            self._draw(output, self.result['matrix'], self.result['center_px'], scale,
                       RESULT_COLOR, bounding_box=True)
            self._label(output, 'Final measurement (not live tracking)', RESULT_COLOR, 46)
        return output

    def _draw(self, image, matrix, center, scale, color, bounding_box):
        segments = [project(s, np.asarray(matrix)) * scale for s in self.board.outline]
        if bounding_box:
            points = np.concatenate(segments).astype(np.float32)
            box = cv2.boxPoints(cv2.minAreaRect(points))
            cv2.polylines(image, [np.rint(box).astype(np.int32)], True, color, 2, cv2.LINE_AA)
        else:
            for segment in segments:
                cv2.polylines(image, [np.rint(segment).astype(np.int32)], False, color, 2, cv2.LINE_AA)
        center = tuple(np.rint(np.asarray(center) * scale).astype(int))
        cv2.drawMarker(image, center, color, cv2.MARKER_CROSS, 25, 2, cv2.LINE_AA)
        cv2.circle(image, center, 8, color, 2, cv2.LINE_AA)

    @staticmethod
    def _label(image, text, color, y):
        for ink, thickness in (((0, 0, 0), 3), (color, 1)):
            cv2.putText(image, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .5, ink, thickness, cv2.LINE_AA)
