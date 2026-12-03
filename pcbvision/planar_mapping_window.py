"""Camera-to-workpiece planar affine calibration and bounded verification UI.

Each saved view pairs the detected chessboard-grid center in native camera
pixels with the stopped TCP's XY position in the selected calibrated plane.
This is intentionally a local planar mapping; it is not a 3-D hand-eye solve.
"""
from __future__ import annotations

from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget,
    QMessageBox, QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from .planar_affine import CameraIntrinsics, PlanarSample, chessboard_center, fit_affine, pixel_offset_to_robot
from .robot_link_client import RobotStudioLink


def _data_root():
    import os
    return Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share')) / 'pickplace-workbench/camera-calibration/planar-affine'


def _qimage_bgr(frame):
    """Copy an SDK-owned BGR/gray ndarray into a Qt image."""
    array = np.asarray(frame)
    if array.ndim == 2:
        return QImage(array.data, array.shape[1], array.shape[0], array.strides[0], QImage.Format_Grayscale8).copy()
    if array.ndim == 3 and array.shape[2] == 3:
        rgb = cv2.cvtColor(array, cv2.COLOR_BGR2RGB)
        return QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888).copy()
    raise ValueError('Camera snapshot must be a gray or BGR image')


class FiducialView(QWidget):
    """Aspect-fit image display that reports clicks in native pixel coordinates."""
    pixel_clicked = Signal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(520, 360)
        self.setMouseTracking(True)
        self.image = QImage()
        self.selection = None
        self.fiducial = None
        self.corners = []

    def set_frame(self, frame):
        self.image = _qimage_bgr(frame)
        self.update()

    def _rect(self):
        if self.image.isNull():
            return None
        target = self.rect().adjusted(8, 8, -8, -8)
        size = self.image.size().scaled(target.size(), Qt.KeepAspectRatio)
        from PySide6.QtCore import QRect
        return QRect(target.center().x()-size.width()//2,
                     target.center().y()-size.height()//2,
                     size.width(), size.height())

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#10171e'))
        target = self._rect()
        if target is None:
            painter.setPen(QColor('#b7c2cc'))
            painter.drawText(self.rect(), Qt.AlignCenter, 'Waiting for camera frame')
            return
        painter.drawImage(target, self.image)
        sx, sy = target.width()/self.image.width(), target.height()/self.image.height()
        def point(px):
            return (target.x()+px[0]*sx, target.y()+px[1]*sy)
        if self.corners:
            painter.setPen(QPen(QColor(50, 220, 130, 150), 2))
            for corner in self.corners:
                x, y = point(corner)
                painter.drawEllipse(round(x)-2, round(y)-2, 4, 4)
        # The red target is fixed at the image center and remains visible on
        # both live preview and captured frames. A dark under-stroke keeps it
        # legible over bright or red fiducial patterns.
        center = point([(self.image.width()-1)/2, (self.image.height()-1)/2])
        cx, cy = round(center[0]), round(center[1])
        painter.setPen(QPen(QColor('#10171e'), 5))
        painter.drawLine(cx-16, cy, cx+16, cy)
        painter.drawLine(cx, cy-16, cx, cy+16)
        painter.drawEllipse(cx-8, cy-8, 16, 16)
        painter.setPen(QPen(QColor('#ff3030'), 2))
        painter.drawLine(cx-16, cy, cx+16, cy)
        painter.drawLine(cx, cy-16, cx, cy+16)
        painter.drawEllipse(cx-8, cy-8, 16, 16)
        for px, color in ((self.fiducial, '#42ff9a'), (self.selection, '#ffcc42')):
            if px is None:
                continue
            x, y = point(px)
            painter.setPen(QPen(QColor(color), 2))
            painter.drawLine(round(x)-14, round(y), round(x)+14, round(y))
            painter.drawLine(round(x), round(y)-14, round(x), round(y)+14)
            painter.drawEllipse(round(x)-6, round(y)-6, 12, 12)

    def mousePressEvent(self, event):
        target = self._rect()
        if target and target.contains(event.position().toPoint()) and event.button() == Qt.LeftButton:
            px = (event.position().x()-target.x()) * self.image.width()/target.width()
            py = (event.position().y()-target.y()) * self.image.height()/target.height()
            self.selection = [float(px), float(py)]
            self.pixel_clicked.emit(*self.selection)
            self.update()


class PlanarMappingWindow(QDialog):
    """Collect calibration views, fit affine map and verify with a bounded move."""
    def __init__(self, camera_window, parent=None, *, link=None):
        super().__init__(parent or camera_window, Qt.Window)
        self.camera = camera_window
        self.link = link or RobotStudioLink()
        self.setWindowTitle('Planar camera-to-workpiece calibration / 平面相机标定')
        self.resize(1180, 800)
        self.samples = []
        self.fit = None
        self.profile = None
        self.pending_capture_state = None
        self.latest_frame = None
        self._last_raw_frame = None
        self.native_size = None
        self.collection_spec = None
        self.camera_metadata = None
        self.intrinsics = None
        self.latest_robot_state = None
        self.board_cols = QSpinBox(); self.board_cols.setRange(3, 40); self.board_cols.setValue(11)
        self.board_rows = QSpinBox(); self.board_rows.setRange(3, 40); self.board_rows.setValue(8)
        self.square_mm = QDoubleSpinBox(); self.square_mm.setRange(.1, 100); self.square_mm.setDecimals(3); self.square_mm.setValue(1.5); self.square_mm.setSuffix(' mm')
        self.profile_name = QLineEdit('workpiece-camera')
        self.intrinsics_button = QPushButton('Select matching intrinsics… / 选择相机内参…')
        self.intrinsics_button.clicked.connect(self.choose_intrinsics)
        self.intrinsics_label = QLabel('Intrinsics required: choose the fitted profile matching this camera and resolution.')
        self.intrinsics_label.setWordWrap(True)
        self.capture = QPushButton('Capture stopped pose + native frame / 采集')
        self.delete = QPushButton('Delete selected view / 删除视图')
        self.fit_button = QPushButton('Fit affine map / 拟合映射')
        self.save_button = QPushButton('Save profile / 保存配置')
        self.load_button = QPushButton('Load profile… / 加载配置')
        self.capture.clicked.connect(self.capture_view)
        self.delete.clicked.connect(self.delete_view)
        self.fit_button.clicked.connect(self.fit_mapping)
        self.save_button.clicked.connect(self.save_profile)
        self.load_button.clicked.connect(self.load_profile)
        self.view = FiducialView()
        self.view.pixel_clicked.connect(self.select_pixel)
        self.views = QListWidget()
        self.status = QLabel('Connect FR3 Studio, select and verify the calibrated workpiece plane, enable Cartesian motion, then collect at least six views.')
        self.status.setWordWrap(True)
        self.state_label = QLabel('FR3 link: checking…')
        self.state_label.setWordWrap(True)
        self.fit_label = QLabel('No fitted mapping')
        self.fit_label.setWordWrap(True)
        self.target_label = QLabel('Red crosshair = image center. Click the live frame to select a target pixel.')
        self.target = None
        self.move_cap = QDoubleSpinBox(); self.move_cap.setRange(.1, 10); self.move_cap.setDecimals(1); self.move_cap.setValue(2.0); self.move_cap.setSuffix(' mm max correction')
        self.move_button = QPushButton('Move selected pixel to image center… / 移动所选像素至图像中心…')
        self.move_button.clicked.connect(self.verify_move)
        self.move_button.setEnabled(False)

        form = QFormLayout()
        form.addRow('Inner corners (columns × rows) / 内角点', self._row(self.board_cols, QLabel('×'), self.board_rows))
        form.addRow('Chessboard square spacing / 棋盘格间距', self.square_mm)
        form.addRow('Profile name / 配置名', self.profile_name)
        form.addRow(self.intrinsics_button)
        form.addRow('Undistortion / 去畸变', self.intrinsics_label)
        controls = QGridLayout()
        for i, widget in enumerate((self.capture, self.delete, self.fit_button, self.save_button, self.load_button)):
            controls.addWidget(widget, i//2, i%2)
        left = QVBoxLayout(); left.addLayout(form); left.addLayout(controls); left.addWidget(QLabel('Calibration views (minimum 6 inliers) / 标定视图')); left.addWidget(self.views, 1)
        left.addWidget(self.fit_label); left.addWidget(self.state_label)
        right = QVBoxLayout(); right.addWidget(self.view, 1); right.addWidget(self.target_label); right.addWidget(self.move_cap); right.addWidget(self.move_button); right.addWidget(self.status)
        body = QHBoxLayout(); body.addLayout(left, 0); body.addLayout(right, 1)
        layout = QVBoxLayout(self); layout.addLayout(body)
        self.camera.snapshot_ready.connect(self._snapshot_ready)
        self.camera.worker.preview_ready.connect(self._live_frame)
        self._link_timer = QTimer(self); self._link_timer.setInterval(500); self._link_timer.timeout.connect(self.refresh_robot_state); self._link_timer.start()
        self.refresh_robot_state()
        self._style()

    @staticmethod
    def _row(*items):
        row = QWidget(); layout = QHBoxLayout(row); layout.setContentsMargins(0, 0, 0, 0)
        for item in items: layout.addWidget(item)
        return row

    def _style(self):
        self.setStyleSheet('''QDialog {background:#1d2630;color:#edf1f7} QLabel,QCheckBox {color:#edf1f7} QSpinBox,QDoubleSpinBox,QLineEdit,QListWidget {background:#111a22;color:#edf1f7;border:1px solid #45586c;padding:5px} QPushButton {background:#34485b;color:#edf1f7;padding:7px;border:1px solid #526c83;border-radius:3px} QPushButton:disabled {color:#82909d;background:#263441}''')

    def refresh_robot_state(self):
        try:
            state = self.link.state()
            self.latest_robot_state = state
            self.state_label.setText(self._state_summary(state))
            self.capture.setEnabled(bool(self.intrinsics and state.get('capture_ready') and self.camera._is_open and not self.camera._busy))
            # Keep the action discoverable after calibration even when the
            # controller still needs an operator readiness step. verify_move
            # repeats all safety checks and reports the missing prerequisite.
            can_calculate = bool(self.intrinsics and self.fit and self.target)
            self.move_button.setEnabled(can_calculate)
            self.move_button.setToolTip('Click to calculate and review the correction. FR3 Studio must be motion-ready before a move is accepted.'
                                        if can_calculate and not state.get('motion_ready') else '')
        except Exception as exc:
            self.latest_robot_state = None
            self.state_label.setText(f'FR3 Studio link unavailable: {exc}')
            self.capture.setEnabled(False)
            can_calculate = bool(self.intrinsics and self.fit and self.target)
            self.move_button.setEnabled(can_calculate)
            self.move_button.setToolTip('Click to calculate the correction; robot movement requires a live, motion-ready FR3 Studio connection.'
                                        if can_calculate else '')

    def _camera_identity(self):
        return {
            'backend': self.camera.camera_name.lower(),
            'serial': (self.camera._opened_device or {}).get('sn', ''),
            'native_size': list(self.camera._native_frame_size or ()),
            'resolution_id': self.camera._active_resolution_id,
            'reverse_x': self.camera.reverse_x.isChecked(),
            'reverse_y': self.camera.reverse_y.isChecked(),
        }

    def choose_intrinsics(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Select fitted camera intrinsics / 选择已拟合的相机内参',
            str(Path.home()/'.local/share/pickplace-workbench/camera-calibration'),
            'Camera intrinsics (intrinsics.json camera-intrinsics.json);;JSON (*.json)')
        if not path:
            return
        self.set_intrinsics(path)

    def set_intrinsics(self, path):
        try:
            if not self.camera._is_open:
                raise ValueError('Open the camera before selecting its intrinsic profile')
            self.intrinsics = CameraIntrinsics.load(path, self._camera_identity())
            warning = (' Review: ' + '; '.join(self.intrinsics.warnings)) if self.intrinsics.warnings else ''
            self.intrinsics_label.setText(
                f"Loaded: {self.intrinsics.path}\nStatus: {self.intrinsics.status}; "
                f"K and Brown-5 D are applied to frames before detection, fitting, preview and verification.{warning}")
            self.intrinsics_label.setToolTip(self.intrinsics_label.text())
            # Samples calibrated in raw coordinates must not be mixed with
            # undistorted coordinates. Require a new collection on change.
            if self.samples:
                self.samples.clear(); self.views.clear(); self.fit = None
                self.fit_label.setText('Intrinsics changed; recapture at least 6 views using the selected undistortion.')
            if self._last_raw_frame is not None:
                self._live_frame(self._last_raw_frame)
        except Exception as exc:
            self.intrinsics = None
            self.fit = None
            self.intrinsics_label.setText(f'Intrinsics not loaded: {exc}')
            self.refresh_robot_state()
        self.refresh_robot_state()

    def _prepare_frame(self, frame):
        if self.intrinsics is None:
            raise ValueError('Select a matching fitted intrinsic profile before capturing or fitting')
        if self._camera_identity() != {
                'backend': self.intrinsics.identity.get('backend', '').lower(),
                'serial': self.intrinsics.identity.get('serial', ''),
                'native_size': list(self.intrinsics.identity.get('image_size') or []),
                'resolution_id': self.intrinsics.identity.get('resolution_id'),
                'reverse_x': bool(self.intrinsics.identity.get('reverse_x')),
                'reverse_y': bool(self.intrinsics.identity.get('reverse_y'))}:
            raise ValueError('Camera identity, resolution or mirror mode differs from the selected intrinsic profile')
        return self.intrinsics.undistort_image(frame)

    @staticmethod
    def _state_summary(state):
        if not state.get('real_robot'):
            return 'Capture requires FR3 Studio connected to the real robot; simulator samples are disabled.'
        if not state.get('capture_ready'):
            return 'FR3 is not capture-ready: verify stopped/manual state, applied TCP, selected calibrated plane, and locked orientation.'
        if not state.get('cartesian_enabled'):
            return 'TCP and plane are ready. Switch to FR3 Studio → XYZ controls, check “Allow reviewed camera verification moves while this window is unfocused”, enable Cartesian motion, then return here.'
        if not state.get('axes_verified'):
            return 'Review and verify the selected plane directions and travel limits in FR3 Studio.'
        if not state.get('camera_focus_authorized'):
            return 'Studio disabled Cartesian motion on focus loss. In XYZ controls, check “Allow reviewed camera verification moves while this window is unfocused” before returning to this window.'
        pos = state.get('plane_xyz') or []
        return f"Ready · plane {state.get('plane_name')} · TCP plane XY {pos[:2]} mm · {state.get('camera_name','')}"

    @staticmethod
    def _orientation_difference(first, second):
        if first is None or second is None or len(first) != 3 or len(second) != 3:
            return float('inf')
        return max(abs((float(a)-float(b)+180.) % 360.-180.) for a, b in zip(first, second))

    def _camera_signature(self):
        capabilities = self.camera._capabilities
        return {
            'backend': self.camera.camera_name,
            'serial': (self.camera._opened_device or {}).get('sn', ''),
            'resolution_id': self.camera._active_resolution_id,
            'native_size': list(self.camera._native_frame_size or ()),
            'reverse_x': self.camera.reverse_x.isChecked(),
            'reverse_y': self.camera.reverse_y.isChecked(),
        }

    def capture_view(self):
        if self.intrinsics is None:
            QMessageBox.warning(self, 'Intrinsics required', 'Select the fitted intrinsic profile matching this camera, serial and resolution before collecting views.')
            return
        self.refresh_robot_state()
        state = self.latest_robot_state or {}
        if not state.get('capture_ready'):
            QMessageBox.warning(self, 'Robot not ready', self._state_summary(state)); return
        if self.samples and self.samples[0].plane_signature != state.get('plane_signature'):
            QMessageBox.warning(self, 'Plane changed', 'The selected FR3 workpiece plane changed. Start a new calibration or restore the matching plane.'); return
        spec = (self.board_cols.value(), self.board_rows.value(), self.square_mm.value())
        if self.collection_spec and spec != self.collection_spec:
            QMessageBox.warning(self, 'Board settings changed', 'Chessboard dimensions and square spacing must stay the same for all views. Start a new profile to change them.'); return
        signature = self._camera_signature()
        if self.camera_metadata and signature != self.camera_metadata:
            QMessageBox.warning(self, 'Camera mode changed', 'Camera, resolution or mirror settings changed. Start a new calibration profile for this camera mode.'); return
        if self.samples and self._orientation_difference(self.samples[0].tcp_rpy_deg, state.get('tcp_rpy')) > 0.5:
            QMessageBox.warning(self, 'Orientation changed', 'Keep the camera/TCP orientation fixed within 0.5° during this planar calibration.'); return
        self.pending_capture_state = state
        try:
            self.camera.capture_snapshot()
            self.status.setText('Capturing native-resolution frame… keep the robot stopped.')
        except Exception as exc:
            self.pending_capture_state = None
            QMessageBox.warning(self, 'Capture failed', str(exc))

    def _snapshot_ready(self, frame):
        self._last_raw_frame = np.asarray(frame).copy()
        try:
            self.latest_frame = self._prepare_frame(self._last_raw_frame)
        except Exception as exc:
            QMessageBox.warning(self, 'Undistortion failed', str(exc))
            return
        self.native_size = (int(self.latest_frame.shape[1]), int(self.latest_frame.shape[0]))
        self.view.set_frame(self.latest_frame)
        if self.pending_capture_state is None:
            return
        state, self.pending_capture_state = self.pending_capture_state, None
        try:
            current = self.link.state()
            if not current.get('capture_ready') or current.get('plane_signature') != state.get('plane_signature'):
                raise ValueError('FR3 readiness or selected workpiece plane changed during image capture')
            if np.linalg.norm(np.asarray(current['tcp'][:3])-np.asarray(state['tcp'][:3])) > .5:
                raise ValueError('TCP moved during image capture; keep the robot stopped and capture again')
            if self._orientation_difference(current['tcp_rpy'], state['tcp_rpy']) > .5:
                raise ValueError('TCP orientation changed during image capture; capture again')
            center, corners = chessboard_center(self.latest_frame, (self.board_cols.value(), self.board_rows.value()))
            sample = PlanarSample('', center, list(state['plane_xyz'][:2]), list(state['tcp_rpy']))
            sample.plane_signature = state['plane_signature']
            sample.timestamp = datetime.now(timezone.utc).isoformat()
            folder = _data_root()/self._safe_name(self.profile_name.text())/'views'
            folder.mkdir(parents=True, exist_ok=True)
            path = folder/f'view-{len(self.samples)+1:03d}.png'
            if not cv2.imwrite(str(path), self.latest_frame):
                raise RuntimeError('Could not save the native-resolution calibration image')
            sample.image = str(path)
            self.samples.append(sample)
            if len(self.samples) == 1:
                self.native_size = (int(self.latest_frame.shape[1]), int(self.latest_frame.shape[0]))
                self.collection_spec = (self.board_cols.value(), self.board_rows.value(), self.square_mm.value())
                self.camera_metadata = self._camera_signature()
            self.view.fiducial = center; self.view.corners = corners; self.view.update()
            self.views.addItem(f"{len(self.samples)} · pixel ({center[0]:.1f}, {center[1]:.1f}) → plane XY ({sample.robot_xy_mm[0]:.2f}, {sample.robot_xy_mm[1]:.2f}) mm")
            self.fit = None; self.fit_label.setText(f'{len(self.samples)} views; fit requires at least 6 valid samples.')
            self.status.setText(f'Captured view {len(self.samples)} from native {self.latest_frame.shape[1]}×{self.latest_frame.shape[0]} image.')
        except Exception as exc:
            QMessageBox.warning(self, 'Chessboard detection failed', str(exc))

    def _live_frame(self, frame):
        # Preview frames are owned by CameraWorker. Keep an owned copy so the
        # clicked target is interpreted in the exact current native image size.
        self._last_raw_frame = np.asarray(frame).copy()
        if self.intrinsics is not None:
            try:
                self.latest_frame = self._prepare_frame(self._last_raw_frame)
                self.native_size = (int(self.latest_frame.shape[1]), int(self.latest_frame.shape[0]))
            except Exception as exc:
                self.intrinsics_label.setText(f'Undistortion stopped: {exc}')
                self.latest_frame = self._last_raw_frame.copy()
        else:
            self.latest_frame = self._last_raw_frame.copy()
        self.view.set_frame(self.latest_frame)
        self.view.fiducial = None
        self.view.corners = []
        self.view.update()

    def delete_view(self):
        index = self.views.currentRow()
        if not 0 <= index < len(self.samples): return
        sample = self.samples.pop(index)
        try: Path(sample.image).unlink(missing_ok=True)
        except OSError: pass
        self.views.takeItem(index)
        for i in range(self.views.count()):
            item = self.views.item(i); item.setText(f'{i+1} · '+item.text().split(' · ', 1)[1])
        self.fit = None; self.fit_label.setText(f'{len(self.samples)} views; fit requires at least 6 valid samples.')

    def fit_mapping(self):
        try:
            if self.intrinsics is None:
                raise ValueError('Select a matching fitted intrinsic profile; affine fitting uses undistorted pixels')
            self.fit = fit_affine(self.samples)
            self.fit_label.setText('Image pixel → workpiece XY affine (RANSAC)\n'
                + np.array2string(np.asarray(self.fit.matrix), precision=7, suppress_small=True)
                + f"\nInliers: {sum(self.fit.inliers)}/{len(self.fit.inliers)} · RMS {self.fit.rms_mm:.3f} mm · max {self.fit.max_mm:.3f} mm\n"
                + f"Pixel span: {self.fit.pixel_span} · plane span: {self.fit.robot_span_mm} mm")
            self.status.setText('Fit ready. Click a target pixel in the live frame, then review the bounded correction before commanding motion.')
            self.refresh_robot_state()
        except Exception as exc:
            self.fit = None; self.fit_label.setText(str(exc)); self.status.setText('Affine fit failed.')

    def select_pixel(self, x, y):
        if self.native_size and self.latest_frame is not None:
            x *= self.native_size[0]/self.latest_frame.shape[1]
            y *= self.native_size[1]/self.latest_frame.shape[0]
        self.target = [x, y]; self.view.update()
        self.target_label.setText(f'Selected native pixel: ({x:.1f}, {y:.1f})')
        self.refresh_robot_state()

    def verify_move(self):
        try:
            if self.intrinsics is None:
                raise ValueError('Select the matching intrinsic profile; verification uses undistorted preview coordinates')
            if not self.fit or self.target is None or self.latest_frame is None:
                raise ValueError('Fit a calibration and click a target point in the live image first')
            width, height = self.native_size or (self.latest_frame.shape[1], self.latest_frame.shape[0])
            center = [(width-1)/2, (height-1)/2]
            dx, dy = pixel_offset_to_robot(self.fit.matrix, self.target, center)
            distance = float(np.hypot(dx, dy))
            state = self.link.state()
            if self.samples and state.get('plane_signature') != self.samples[0].plane_signature:
                raise ValueError('The active FR3 workpiece plane differs from the plane used to fit this mapping')
            if self.samples and self._orientation_difference(state.get('tcp_rpy'), self.samples[0].tcp_rpy_deg) > .5:
                raise ValueError('Current camera/TCP orientation differs from the calibration pose by more than 0.5°')
            if self.camera_metadata and self._camera_signature() != self.camera_metadata:
                raise ValueError('Camera serial, resolution or mirror settings differ from the fitted calibration')
            cap = min(self.move_cap.value(), float(state.get('linear_travel_limit_mm') or 0), 10.)
            if not state.get('motion_ready'):
                raise ValueError(self._state_summary(state))
            if distance < .05 or distance > cap:
                raise ValueError(f'Calculated move {distance:.2f} mm exceeds the configured verification cap {cap:.1f} mm; recapture a closer target or raise the cap carefully.')
            text = (f'Move TCP by workpiece-plane ΔX={dx:.2f} mm, ΔY={dy:.2f} mm '
                    f'(distance {distance:.2f} mm; cap {cap:.1f} mm) so selected pixel {self.target[0]:.0f},{self.target[1]:.0f} '
                    f'moves toward image center {center[0]:.0f},{center[1]:.0f}?')
            if QMessageBox.question(self, 'Confirm bounded FR3 move', text, QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.link.move_relative(state, dx, dy)
            self.status.setText(result.get('message', 'Bounded move accepted by FR3 Studio.'))
        except Exception as exc:
            QMessageBox.warning(self, 'Verification move rejected', str(exc))

    @staticmethod
    def _safe_name(name):
        value = ''.join(c for c in name.strip() if c.isalnum() or c in '-_').strip('-_')
        if not value: raise ValueError('Enter a profile name using letters, numbers, - or _')
        return value[:64]

    def save_profile(self):
        try:
            if self.fit is None: raise ValueError('Fit the affine mapping before saving')
            path = _data_root()/self._safe_name(self.profile_name.text())/'planar-affine.json'
            path.parent.mkdir(parents=True, exist_ok=True)
            samples = []
            for sample in self.samples:
                row = asdict(sample)
                row.update(plane_signature=sample.plane_signature, timestamp=sample.timestamp)
                samples.append(row)
            data = {'schema': 2, 'method': 'opencv-estimateAffine2D-ransac-undistorted', 'board_inner_corners': [self.board_cols.value(), self.board_rows.value()],
                    'square_mm': self.square_mm.value(), 'plane_signature': self.samples[0].plane_signature,
                    'camera': self.camera_metadata,
                    'intrinsics_path': self.intrinsics.path,
                    'fit': asdict(self.fit), 'samples': samples}
            temporary = path.with_suffix('.tmp'); temporary.write_text(json.dumps(data, indent=2)); temporary.replace(path)
            self.status.setText(f'Saved calibration profile: {path}')
        except Exception as exc: QMessageBox.warning(self, 'Save failed', str(exc))

    def load_profile(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Load planar calibration', str(_data_root()), 'Planar calibration (*.json)')
        if not path: return
        try:
            data = json.loads(Path(path).read_text())
            legacy_raw = data.get('schema') == 1 and data.get('method') == 'opencv-estimateAffine2D-ransac'
            current_rectified = data.get('schema') == 2 and data.get('method') == 'opencv-estimateAffine2D-ransac-undistorted'
            if not legacy_raw and not current_rectified:
                raise ValueError('Unsupported planar calibration profile format')
            if legacy_raw:
                if self.intrinsics is None:
                    raise ValueError('Select the matching intrinsic profile first. The saved raw sample images can then be undistorted and refit.')
                selected_intrinsics = self.intrinsics.path
            else:
                selected_intrinsics = data['intrinsics_path']
            self.intrinsics = CameraIntrinsics.load(selected_intrinsics, self._camera_identity())
            warning = (' Review: ' + '; '.join(self.intrinsics.warnings)) if self.intrinsics.warnings else ''
            self.intrinsics_label.setText(
                f"Loaded: {self.intrinsics.path}\nStatus: {self.intrinsics.status}; undistortion active.{warning}")
            self.board_cols.setValue(int(data['board_inner_corners'][0])); self.board_rows.setValue(int(data['board_inner_corners'][1])); self.square_mm.setValue(float(data['square_mm']))
            self.profile_name.setText(Path(path).parent.name)
            self.camera_metadata = data.get('camera')
            self.collection_spec = (self.board_cols.value(), self.board_rows.value(), self.square_mm.value())
            self.samples = [PlanarSample(**{k: sample[k] for k in ('image','fiducial_px','robot_xy_mm','tcp_rpy_deg')}) for sample in data['samples']]
            for sample, saved in zip(self.samples, data['samples']):
                sample.plane_signature = saved['plane_signature']; sample.timestamp = saved.get('timestamp')
            if legacy_raw:
                # Existing schema-1 views contain the original raw camera
                # image. Reprocess those exact images with the selected K/D;
                # their captured robot poses remain paired to those frames.
                view_dir = Path(path).parent/'views'
                view_dir.mkdir(parents=True, exist_ok=True)
                for index, sample in enumerate(self.samples, 1):
                    raw = cv2.imread(sample.image, cv2.IMREAD_UNCHANGED)
                    if raw is None:
                        raise ValueError(f'Saved raw view is missing: {sample.image}')
                    rectified = self._prepare_frame(raw)
                    center, _corners = chessboard_center(rectified, (self.board_cols.value(), self.board_rows.value()))
                    rectified_path = view_dir/f'view-{index:03d}-undistorted.png'
                    if not cv2.imwrite(str(rectified_path), rectified):
                        raise RuntimeError(f'Could not save undistorted view: {rectified_path}')
                    sample.image = str(rectified_path)
                    sample.fiducial_px = center
                self.status.setText('Legacy raw views were undistorted and their chessboard centers redetected; fitting the corrected mapping.')
            if self.samples:
                first_image = cv2.imread(self.samples[0].image, cv2.IMREAD_UNCHANGED)
                if first_image is None:
                    raise ValueError('A saved sample image is missing; move or restore the profile folder together with its views directory')
                self.native_size = (int(first_image.shape[1]), int(first_image.shape[0]))
            self.views.clear()
            for i, sample in enumerate(self.samples, 1): self.views.addItem(f'{i} · pixel ({sample.fiducial_px[0]:.1f}, {sample.fiducial_px[1]:.1f}) → plane XY ({sample.robot_xy_mm[0]:.2f}, {sample.robot_xy_mm[1]:.2f}) mm')
            self.fit_mapping()
        except Exception as exc: QMessageBox.warning(self, 'Load failed', str(exc))

    def closeEvent(self, event):
        self._link_timer.stop()
        try: self.camera.snapshot_ready.disconnect(self._snapshot_ready)
        except (RuntimeError, TypeError): pass
        try: self.camera.worker.preview_ready.disconnect(self._live_frame)
        except (RuntimeError, TypeError): pass
        super().closeEvent(event)
