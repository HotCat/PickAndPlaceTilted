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
import shutil

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox, QDialog, QDoubleSpinBox, QFileDialog, QFormLayout,
    QGridLayout, QHBoxLayout, QLabel, QLineEdit, QListWidget,
    QMessageBox, QPushButton, QSpinBox, QVBoxLayout, QWidget,
)

from .planar_affine import (CameraIntrinsics, Planar12Fit, PlanarSample, chessboard_center,
                            fit_12_point, pixel_offset_to_robot_at_yaw,
                            plane_yaw_from_pose, yaw_to_center_image)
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
        self.rotation_center = None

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
        for px, color in ((self.rotation_center, '#49c8ff'),
                          (self.fiducial, '#42ff9a'), (self.selection, '#ffcc42')):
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
    profile_saved = Signal(str)
    profile_loaded = Signal(str)

    def __init__(self, camera_window, parent=None, *, link=None,
                 profile_directory=None, profile_path=None):
        super().__init__(parent or camera_window, Qt.Window)
        self.camera = camera_window
        self.link = link or RobotStudioLink()
        self.profile_directory = Path(profile_directory).resolve() if profile_directory else None
        self.profile_path = Path(profile_path).resolve() if profile_path else None
        self.setWindowTitle('Planar camera-to-workpiece calibration / 平面相机标定')
        self.resize(1180, 800)
        self.samples = []
        self.fit = None
        self.calibration = None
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
        self.profile_name.setToolTip('Shared camera/robot calibration; applies across product profiles / 相机与机器人共用标定，适用于各产品配置')
        self.intrinsics_button = QPushButton('Select matching intrinsics… / 选择相机内参…')
        self.intrinsics_button.clicked.connect(self.choose_intrinsics)
        self.intrinsics_label = QLabel('Intrinsics required: choose the fitted profile matching this camera and resolution.')
        self.intrinsics_label.setWordWrap(True)
        self.capture_xy = QPushButton('Capture XY translation (0/9) / 采集 XY 平移点')
        self.capture_yaw = QPushButton('Capture yaw rotation (0/3) / 采集偏航点')
        self.capture_xy.clicked.connect(lambda: self.capture_view('xy'))
        self.capture_yaw.clicked.connect(lambda: self.capture_view('yaw'))
        self.goto_pivot_button = QPushButton('Move to first XY capture (yaw pivot)… / 移动到首个 XY 标定点（偏航轴心）…')
        self.goto_pivot_button.clicked.connect(self.move_to_first_xy)
        self.goto_pivot_button.setEnabled(False)
        self.delete = QPushButton('Delete selected calibration view / 删除选中的标定视图')
        self.delete.setEnabled(False)
        self.fit_button = QPushButton('Fit 12-pose calibration / 拟合 12 点标定')
        self.save_button = QPushButton('Save profile / 保存配置')
        self.load_button = QPushButton('Load profile… / 加载配置')
        self.delete.clicked.connect(self.delete_view)
        self.fit_button.clicked.connect(self.fit_mapping)
        self.save_button.clicked.connect(self.save_profile)
        # clicked emits a bool. Keep it out of load_profile(path), otherwise
        # the optional path receives False and the file picker is skipped.
        self.load_button.clicked.connect(lambda: self.load_profile())
        self.view = FiducialView()
        self.view.pixel_clicked.connect(self.select_pixel)
        self.views = QListWidget()
        self.views.setSelectionMode(QListWidget.SingleSelection)
        self.views.currentRowChanged.connect(lambda row: self.delete.setEnabled(row >= 0))
        self.views.setToolTip('Select a captured row, then use Delete selected calibration view or press Delete.')
        self.views.itemSelectionChanged.connect(self._update_delete_button)
        self.status = QLabel('Connect FR3 Studio, select and verify the calibrated workpiece plane, enable Cartesian motion, then collect at least six views.')
        self.status.setWordWrap(True)
        self.state_label = QLabel('FR3 link: checking…')
        self.state_label.setWordWrap(True)
        self.fit_label = QLabel('No fitted mapping')
        self.fit_label.setWordWrap(True)
        self.target_label = QLabel('Red crosshair = image center. Click the live frame to select a target pixel.')
        self.target = None
        self.z_tolerance = QDoubleSpinBox(); self.z_tolerance.setRange(.1, 5.); self.z_tolerance.setDecimals(1); self.z_tolerance.setValue(.5); self.z_tolerance.setSuffix(' mm Z tolerance · profile')
        self.z_tolerance.setToolTip('Saved automatically in the active production profile / 自动保存在当前生产配置中')
        self.z_status = QLabel('Calibration workpiece Z: —')
        self.z_status.setWordWrap(True)
        self.move_cap = QDoubleSpinBox(); self.move_cap.setRange(.1, 10); self.move_cap.setDecimals(1); self.move_cap.setValue(2.0); self.move_cap.setSuffix(' mm max correction · profile')
        self.move_cap.setToolTip('Saved automatically in the active production profile / 自动保存在当前生产配置中')
        self.move_button = QPushButton('Move selected pixel to image center… / 移动所选像素至图像中心…')
        self.move_button.clicked.connect(self.verify_move)
        self.move_button.setEnabled(False)
        self.rotate_button = QPushButton('Rotate selected point to image center… / 旋转所选点至图像中心…')
        self.rotate_button.clicked.connect(self.verify_yaw_move)
        self.rotate_button.setEnabled(False)
        self.restore_z_button = QPushButton('Restore workpiece Z… / 恢复工件 Z…')
        self.restore_z_button.clicked.connect(self.restore_workpiece_z)
        self.restore_z_button.setEnabled(False)

        form = QFormLayout()
        form.addRow('Inner corners (columns × rows) / 内角点', self._row(self.board_cols, QLabel('×'), self.board_rows))
        form.addRow('Chessboard square spacing / 棋盘格间距', self.square_mm)
        form.addRow('Profile name / 配置名', self.profile_name)
        form.addRow(self.intrinsics_button)
        form.addRow('Undistortion / 去畸变', self.intrinsics_label)
        controls = QGridLayout()
        for i, widget in enumerate((self.capture_xy, self.capture_yaw, self.fit_button, self.save_button, self.load_button)):
            controls.addWidget(widget, i//2, i%2)
        left = QVBoxLayout(); left.addLayout(form); left.addLayout(controls); left.addWidget(QLabel('Calibration views (9 XY + 3 yaw) / 标定视图')); left.addWidget(self.views, 1); left.addWidget(self.delete); left.addWidget(self.goto_pivot_button)
        left.addWidget(self.fit_label); left.addWidget(self.state_label)
        right = QVBoxLayout(); right.addWidget(self.view, 1); right.addWidget(self.target_label); right.addWidget(self.z_status); right.addWidget(self.z_tolerance); right.addWidget(self.move_cap); right.addWidget(self.move_button); right.addWidget(self.rotate_button); right.addWidget(self.restore_z_button); right.addWidget(self.status)
        body = QHBoxLayout(); body.addLayout(left, 0); body.addLayout(right, 1)
        layout = QVBoxLayout(self); layout.addLayout(body)
        self.camera.snapshot_ready.connect(self._snapshot_ready)
        self.camera.worker.preview_ready.connect(self._live_frame)
        self.z_tolerance.valueChanged.connect(lambda _value: self._update_z_controls(self.latest_robot_state))
        self.z_tolerance.valueChanged.connect(self._save_verification_settings)
        self.move_cap.valueChanged.connect(self._save_verification_settings)
        self._load_verification_settings()
        self._link_timer = QTimer(self); self._link_timer.setInterval(500); self._link_timer.timeout.connect(self.refresh_robot_state); self._link_timer.start()
        self.refresh_robot_state()
        self._style()
        if self.profile_path and self.profile_path.is_file():
            self.load_profile(self.profile_path)

    @staticmethod
    def _row(*items):
        row = QWidget(); layout = QHBoxLayout(row); layout.setContentsMargins(0, 0, 0, 0)
        for item in items: layout.addWidget(item)
        return row

    def _load_verification_settings(self):
        """Load limits from the active product profile; keep safe defaults otherwise."""
        name = getattr(self.camera, '_active_production_profile', '')
        if not name:
            return
        try:
            settings = self.camera._production_store().planar_verification_settings(name)
            # Signals are already connected, but loading an existing profile is
            # not a user edit and must not rewrite its manifest on open.
            self.z_tolerance.blockSignals(True)
            self.move_cap.blockSignals(True)
            self.z_tolerance.setValue(settings['z_tolerance_mm'])
            self.move_cap.setValue(settings['max_correction_mm'])
        except Exception as exc:
            self.status.setText(f'Profile-scoped verification limits unavailable; using defaults: {exc}')
        finally:
            self.z_tolerance.blockSignals(False)
            self.move_cap.blockSignals(False)

    def _save_verification_settings(self, *_args):
        """Write both controls together so each value survives app restart."""
        name = getattr(self.camera, '_active_production_profile', '')
        if not name:
            return
        try:
            self.camera._production_store().save_planar_verification_settings(
                name, self.z_tolerance.value(), self.move_cap.value())
        except Exception as exc:
            self.status.setText(f'Could not save profile-scoped planar limits: {exc}')

    def _style(self):
        self.setStyleSheet('''QDialog {background:#1d2630;color:#edf1f7} QLabel,QCheckBox {color:#edf1f7} QSpinBox,QDoubleSpinBox,QLineEdit,QListWidget {background:#111a22;color:#edf1f7;border:1px solid #45586c;padding:5px} QPushButton {background:#34485b;color:#edf1f7;padding:7px;border:1px solid #526c83;border-radius:3px} QPushButton:disabled {color:#82909d;background:#263441}''')

    def refresh_robot_state(self):
        try:
            state = self.link.state()
            self.latest_robot_state = state
            self.state_label.setText(self._state_summary(state))
            # Keep the action discoverable after calibration even when the
            # controller still needs an operator readiness step. verify_move
            # repeats all safety checks and reports the missing prerequisite.
            can_calculate = bool(self.intrinsics and self.fit and self.target)
            self.move_button.setEnabled(can_calculate)
            self.rotate_button.setEnabled(bool(self.calibration and self.target))
            self.move_button.setToolTip('Click to calculate and review the correction. FR3 Studio must be motion-ready before a move is accepted.'
                                        if can_calculate and not state.get('motion_ready') else '')
            self._update_capture_buttons(state)
            self._update_z_controls(state)
        except Exception as exc:
            self.latest_robot_state = None
            self.state_label.setText(
                f'FR3 Studio link unavailable: {exc}\n'
                'Saved profiles can still be loaded and fitted offline; robot capture and moves are unavailable.')
            self._update_capture_buttons(None)
            self._update_z_controls(None)
            can_calculate = bool(self.intrinsics and self.fit and self.target)
            self.move_button.setEnabled(can_calculate)
            self.rotate_button.setEnabled(bool(self.calibration and self.target))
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
                self.fit_label.setText('Intrinsics changed; recapture all 9 XY + 3 yaw views using the selected undistortion.')
            if self._last_raw_frame is not None:
                self._live_frame(self._last_raw_frame)
        except Exception as exc:
            self.intrinsics = None
            self.fit = None
            self.intrinsics_label.setText(f'Intrinsics not loaded: {exc}')
            self.refresh_robot_state()
        self.refresh_robot_state()

    def _prepare_frame(self, frame, intrinsics=None):
        intrinsics = intrinsics or self.intrinsics
        if intrinsics is None:
            raise ValueError('Select a matching fitted intrinsic profile before capturing or fitting')
        if self._camera_identity() != {
                'backend': intrinsics.identity.get('backend', '').lower(),
                'serial': intrinsics.identity.get('serial', ''),
                'native_size': list(intrinsics.identity.get('image_size') or []),
                'resolution_id': intrinsics.identity.get('resolution_id'),
                'reverse_x': bool(intrinsics.identity.get('reverse_x')),
                'reverse_y': bool(intrinsics.identity.get('reverse_y'))}:
            raise ValueError('Camera identity, resolution or mirror mode differs from the selected intrinsic profile')
        return intrinsics.undistort_image(frame)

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

    def _update_capture_buttons(self, state):
        ready = bool(self.intrinsics and state and state.get('capture_ready') and self.camera._is_open and not self.camera._busy)
        xy_count = sum(sample.capture_kind == 'xy' for sample in self.samples)
        yaw_count = sum(sample.capture_kind == 'yaw' for sample in self.samples)
        self.capture_xy.setText(f'Capture XY translation ({xy_count}/9) / 采集 XY 平移点')
        self.capture_yaw.setText(f'Capture yaw rotation ({yaw_count}/3) / 采集偏航点')
        self.capture_xy.setEnabled(ready and xy_count < 9)
        self.capture_yaw.setEnabled(ready and xy_count == 9 and yaw_count < 3)
        self.goto_pivot_button.setEnabled(bool(ready and state.get('motion_ready') and xy_count == 9 and yaw_count < 3))

    def _update_z_controls(self, state):
        if self.calibration is None or state is None or not state.get('plane_xyz'):
            self.z_status.setText('Calibration workpiece Z: —')
            self.restore_z_button.setEnabled(False)
            return
        current_z = float(state['plane_xyz'][2])
        saved_z = float(self.calibration.calibration_z_mm)
        difference = current_z-saved_z
        matches = abs(difference) <= self.z_tolerance.value()
        self.z_status.setText(f'Workpiece Z current {current_z:.2f} mm · calibrated {saved_z:.2f} mm · Δ {difference:+.2f} mm · '
                              + ('MATCH' if matches else 'MISMATCH — vision moves are blocked'))
        self.restore_z_button.setEnabled(bool(state.get('motion_ready') and not matches))

    def move_to_first_xy(self):
        """Return to the first translation pose so yaw captures share its pivot."""
        try:
            xy_samples = [sample for sample in self.samples if sample.capture_kind == 'xy']
            if len(xy_samples) != 9:
                raise ValueError('Capture all nine XY translation views before returning to the yaw pivot')
            state = self.link.state()
            if not state.get('motion_ready'):
                raise ValueError(self._state_summary(state))
            first = xy_samples[0]
            if state.get('plane_signature') != first.plane_signature:
                raise ValueError('The active FR3 workpiece plane differs from this calibration')
            target = [first.robot_xy_mm[0], first.robot_xy_mm[1], first.robot_z_mm]
            current = state.get('plane_xyz')
            if not current or len(current) != 3:
                raise ValueError('FR3 Studio has no fresh workpiece-plane TCP position')
            distance = float(np.linalg.norm(np.asarray(target)-np.asarray(current, dtype=float)))
            if distance < .05:
                self.status.setText('TCP is already at the first XY calibration pivot within 0.05 mm.')
                return
            if distance > 100.:
                raise ValueError(f'The pivot is {distance:.1f} mm away, beyond Studio’s 100 mm single-move limit. Reposition closer with jog controls, then retry.')
            if QMessageBox.question(self, 'Return to yaw pivot',
                    f'Move the TCP in the selected workpiece plane to the first XY capture?\n\n'
                    f'Current: X={current[0]:.2f}, Y={current[1]:.2f}, Z={current[2]:.2f} mm\n'
                    f'Target:  X={target[0]:.2f}, Y={target[1]:.2f}, Z={target[2]:.2f} mm\n'
                    f'Straight-line distance: {distance:.1f} mm (maximum 100 mm). The current locked orientation is preserved.',
                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.link.move_to_plane(state, target)
            self.status.setText(result.get('message', 'Move to first XY capture accepted by FR3 Studio. Wait for motion to finish before capturing yaw views.'))
        except Exception as exc:
            QMessageBox.warning(self, 'Yaw-pivot move rejected', str(exc))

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

    def capture_view(self, kind):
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
        xy_samples = [sample for sample in self.samples if sample.capture_kind == 'xy']
        yaw_samples = [sample for sample in self.samples if sample.capture_kind == 'yaw']
        if kind == 'xy':
            if len(xy_samples) >= 9:
                return
            if yaw_samples:
                QMessageBox.warning(self, 'XY set is closed', 'Delete the yaw views before changing the nine XY translation captures.')
                return
            if xy_samples:
                ref = xy_samples[0]
                current_yaw = plane_yaw_from_pose(state['tcp_rpy'], state['plane']['basis'])
                if abs((current_yaw-ref.plane_yaw_deg+180.) % 360.-180.) > .5:
                    QMessageBox.warning(self, 'Keep yaw fixed', 'The nine XY captures must use one TCP yaw. Restore the reference yaw before capturing this point.')
                    return
                if abs(float(state['plane_xyz'][2])-ref.robot_z_mm) > .5:
                    QMessageBox.warning(self, 'Keep workpiece Z fixed', f"XY capture Z differs from the first point by more than 0.5 mm (first {ref.robot_z_mm:.2f}, current {state['plane_xyz'][2]:.2f}).")
                    return
        elif kind == 'yaw':
            if len(xy_samples) != 9:
                QMessageBox.warning(self, 'Capture XY points first', 'Capture all nine XY translation points before the three yaw-axis points.')
                return
            if len(yaw_samples) >= 3:
                return
            ref = xy_samples[0]
            if np.linalg.norm(np.asarray(state['plane_xyz'][:2])-ref.robot_xy_mm) > .5 or abs(float(state['plane_xyz'][2])-ref.robot_z_mm) > .5:
                QMessageBox.warning(self, 'Return to rotation pivot', 'For all three yaw captures, return TCP workpiece X/Y/Z to the first XY capture within 0.5 mm.')
                return
            if self._tool_axis_difference(state['tcp_rpy'], ref.tcp_rpy_deg) > .5:
                QMessageBox.warning(self, 'Keep tool axis fixed', 'Rotate only around the selected workpiece +Z axis; keep TCP +Z perpendicular to the plane.')
                return
        else:
            raise ValueError('Unknown planar calibration capture stage')
        try:
            yaw_deg = plane_yaw_from_pose(state['tcp_rpy'], state['plane']['basis'])
        except Exception as exc:
            QMessageBox.warning(self, 'Invalid TCP orientation', str(exc)); return
        # Bind this asynchronous snapshot to the exact intrinsic profile used
        # when the operator requested it. A later UI event/window instance
        # cannot accidentally clear or replace the calibration mid-capture.
        self.pending_capture_state = {'state': state, 'kind': kind, 'yaw_deg': yaw_deg,
                                      'intrinsics': self.intrinsics}
        try:
            self.camera.capture_snapshot()
            self.status.setText(f'Capturing native-resolution {kind.upper()} frame… keep the robot stopped.')
        except Exception as exc:
            self.pending_capture_state = None
            QMessageBox.warning(self, 'Capture failed', str(exc))

    def _snapshot_ready(self, frame):
        self._last_raw_frame = np.asarray(frame).copy()
        pending = self.pending_capture_state
        # snapshot_ready is also emitted for unrelated snapshots. Only a
        # requested calibration capture requires undistortion here; live
        # preview frames are independently handled by _live_frame.
        if pending is None:
            return
        try:
            self.latest_frame = self._prepare_frame(self._last_raw_frame, pending.get('intrinsics'))
        except Exception as exc:
            QMessageBox.warning(self, 'Undistortion failed', str(exc))
            self.pending_capture_state = None
            return
        self.native_size = (int(self.latest_frame.shape[1]), int(self.latest_frame.shape[0]))
        self.view.set_frame(self.latest_frame)
        if self.pending_capture_state is None:
            return
        self.pending_capture_state = None
        state, kind = pending['state'], pending['kind']
        try:
            current = self.link.state()
            if not current.get('capture_ready') or current.get('plane_signature') != state.get('plane_signature'):
                raise ValueError('FR3 readiness or selected workpiece plane changed during image capture')
            if np.linalg.norm(np.asarray(current['tcp'][:3])-np.asarray(state['tcp'][:3])) > .5:
                raise ValueError('TCP moved during image capture; keep the robot stopped and capture again')
            if self._orientation_difference(current['tcp_rpy'], state['tcp_rpy']) > .5:
                raise ValueError('TCP orientation changed during image capture; capture again')
            center, corners = chessboard_center(self.latest_frame, (self.board_cols.value(), self.board_rows.value()))
            sample = PlanarSample('', center, list(state['plane_xyz'][:2]), list(state['tcp_rpy']),
                                  float(state['plane_xyz'][2]), float(pending['yaw_deg']), kind)
            sample.plane_signature = state['plane_signature']
            sample.timestamp = datetime.now(timezone.utc).isoformat()
            folder = ((self.profile_directory/'assets'/'planar-views') if self.profile_directory else
                      _data_root()/self._safe_name(self.profile_name.text())/'views')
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
            self.views.addItem(f"{len(self.samples)} · {kind.upper()} · pixel ({center[0]:.1f}, {center[1]:.1f}) → plane ({sample.robot_xy_mm[0]:.2f}, {sample.robot_xy_mm[1]:.2f}, {sample.robot_z_mm:.2f}) yaw {sample.plane_yaw_deg:.1f}°")
            self.fit = None; self.calibration = None
            self.fit_label.setText(f'{sum(s.capture_kind == "xy" for s in self.samples)}/9 XY + {sum(s.capture_kind == "yaw" for s in self.samples)}/3 yaw views captured.')
            self.status.setText(f'Captured {kind.upper()} view from undistorted {self.latest_frame.shape[1]}×{self.latest_frame.shape[0]} image.')
            self.refresh_robot_state()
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

    @staticmethod
    def _tool_axis_difference(first_rpy, second_rpy):
        def z_axis(rpy):
            x, y, z = np.radians(np.asarray(rpy, dtype=float))
            cx, cy, cz = np.cos([x, y, z]); sx, sy, sz = np.sin([x, y, z])
            return np.array([cz*sy*cx+sz*sx, sz*sy*cx-cz*sx, cy*cx])
        dot = float(np.clip(np.dot(z_axis(first_rpy), z_axis(second_rpy)), -1., 1.))
        return float(np.degrees(np.arccos(dot)))

    def _update_delete_button(self, *_args):
        selected = self.views.currentRow() >= 0
        self.delete.setEnabled(selected)
        self.delete.setToolTip('Delete the selected calibration capture. Removing an XY capture also clears the dependent yaw captures.'
                               if selected else 'Select a calibration view above to enable deletion.')

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_Delete and self.views.currentRow() >= 0:
            self.delete_view()
            event.accept()
            return
        super().keyPressEvent(event)

    def delete_view(self):
        index = self.views.currentRow()
        if not 0 <= index < len(self.samples):
            return
        removed = [self.samples.pop(index)]
        # Rotation-center captures depend on the translation fit. If any of
        # its nine XY observations changes, require a fresh three-point yaw set.
        if removed[0].capture_kind == 'xy':
            removed.extend(sample for sample in self.samples if sample.capture_kind == 'yaw')
            self.samples = [sample for sample in self.samples if sample.capture_kind != 'yaw']
        for sample in removed:
            try: Path(sample.image).unlink(missing_ok=True)
            except OSError: pass
        self.views.clear()
        for i, sample in enumerate(self.samples, 1):
            self.views.addItem(f"{i} · {sample.capture_kind.upper()} · pixel ({sample.fiducial_px[0]:.1f}, {sample.fiducial_px[1]:.1f}) → plane ({sample.robot_xy_mm[0]:.2f}, {sample.robot_xy_mm[1]:.2f}, {sample.robot_z_mm:.2f}) yaw {sample.plane_yaw_deg:.1f}°")
        self.views.setCurrentRow(min(index, self.views.count()-1))
        self.fit = None; self.calibration = None; self.view.rotation_center = None; self.view.update()
        self.fit_label.setText(f'{sum(s.capture_kind == "xy" for s in self.samples)}/9 XY + {sum(s.capture_kind == "yaw" for s in self.samples)}/3 yaw views captured.')
        self.refresh_robot_state()

    def fit_mapping(self):
        try:
            if self.intrinsics is None:
                raise ValueError('Select a matching fitted intrinsic profile; affine fitting uses undistorted pixels')
            self.calibration = fit_12_point(self.samples)
            self.fit = self.calibration.translation
            self.view.rotation_center = self.calibration.rotation_center_px
            self.view.update()
            self.fit_label.setText('12-pose XY/yaw fit · image → workpiece XY Jacobian at reference yaw\n'
                + np.array2string(np.asarray(self.fit.matrix), precision=7, suppress_small=True)
                + f"\nXY inliers: {sum(self.fit.inliers)}/{len(self.fit.inliers)} · RMS {self.fit.rms_mm:.3f} mm · max {self.fit.max_mm:.3f} mm\n"
                + f"Rotation-axis center: ({self.calibration.rotation_center_px[0]:.1f}, {self.calibration.rotation_center_px[1]:.1f}) px\n"
                + f"Reference yaw: {self.calibration.reference_yaw_deg:.2f}° · saved workpiece Z: {self.calibration.calibration_z_mm:.2f} mm")
            self.status.setText('12-pose fit ready. Click a target, confirm workpiece Z matches, then review the bounded XY correction.')
            self.refresh_robot_state()
        except Exception as exc:
            self.fit = None; self.calibration = None; self.view.rotation_center = None; self.view.update()
            self.fit_label.setText(str(exc)); self.status.setText('12-pose calibration fit failed.')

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
            if not self.calibration or self.target is None or self.latest_frame is None:
                raise ValueError('Complete all 9 XY + 3 yaw captures, fit the calibration, and click a target pixel first')
            width, height = self.native_size or (self.latest_frame.shape[1], self.latest_frame.shape[0])
            center = [(width-1)/2, (height-1)/2]
            state = self.link.state()
            if abs(float(state['plane_xyz'][2])-self.calibration.calibration_z_mm) > self.z_tolerance.value():
                raise ValueError(f"Workpiece Z mismatch: current {state['plane_xyz'][2]:.2f} mm, calibrated {self.calibration.calibration_z_mm:.2f} mm. Use Restore workpiece Z before vision-guided motion.")
            current_yaw = plane_yaw_from_pose(state['tcp_rpy'], state['plane']['basis'])
            yaw_delta = (current_yaw-self.calibration.reference_yaw_deg+180.) % 360.-180.
            dx, dy = pixel_offset_to_robot_at_yaw(self.fit.matrix, self.target, center, yaw_delta)
            distance = float(np.hypot(dx, dy))
            if self.samples and state.get('plane_signature') != self.samples[0].plane_signature:
                raise ValueError('The active FR3 workpiece plane differs from the plane used to fit this mapping')
            if self.camera_metadata and self._camera_signature() != self.camera_metadata:
                raise ValueError('Camera serial, resolution or mirror settings differ from the fitted calibration')
            cap = min(self.move_cap.value(), float(state.get('linear_travel_limit_mm') or 0), 10.)
            if not state.get('motion_ready'):
                raise ValueError(self._state_summary(state))
            if distance < .05 or distance > cap:
                raise ValueError(f'Calculated move {distance:.2f} mm exceeds the configured verification cap {cap:.1f} mm; recapture a closer target or raise the cap carefully.')
            text = (f'Move TCP by workpiece-plane ΔX={dx:.2f} mm, ΔY={dy:.2f} mm '
                    f'(yaw compensation {yaw_delta:+.2f}°, workpiece Z {state["plane_xyz"][2]:.2f} / {self.calibration.calibration_z_mm:.2f} mm) '
                    f'(distance {distance:.2f} mm; cap {cap:.1f} mm) so selected pixel {self.target[0]:.0f},{self.target[1]:.0f} '
                    f'moves toward image center {center[0]:.0f},{center[1]:.0f}?')
            if QMessageBox.question(self, 'Confirm bounded FR3 move', text, QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.link.move_relative(state, dx, dy, expected_z_mm=self.calibration.calibration_z_mm,
                                             z_tolerance_mm=self.z_tolerance.value())
            self.status.setText(result.get('message', 'Bounded move accepted by FR3 Studio.'))
        except Exception as exc:
            QMessageBox.warning(self, 'Verification move rejected', str(exc))

    def verify_yaw_move(self):
        try:
            if self.calibration is None or self.target is None or self.latest_frame is None:
                raise ValueError('Complete the 12-pose calibration and select a live-image pixel first')
            state = self.link.state()
            if not state.get('motion_ready'):
                raise ValueError(self._state_summary(state))
            if state.get('plane_signature') != self.samples[0].plane_signature:
                raise ValueError('The active workpiece plane differs from the calibration plane')
            current_z = float(state['plane_xyz'][2])
            if abs(current_z-self.calibration.calibration_z_mm) > self.z_tolerance.value():
                raise ValueError(f'Workpiece Z mismatch: current {current_z:.2f} mm, calibrated {self.calibration.calibration_z_mm:.2f} mm. Restore Z before the vision-guided yaw move.')
            if self.camera_metadata and self._camera_signature() != self.camera_metadata:
                raise ValueError('Camera mode differs from the calibration')
            width, height = self.native_size or (self.latest_frame.shape[1], self.latest_frame.shape[0])
            image_center = [(width-1)/2, (height-1)/2]
            yaw_delta = yaw_to_center_image(self.target, image_center,
                self.calibration.rotation_center_px, self.calibration.rotation_orbit_basis_px)
            yaw_delta = (yaw_delta+180.) % 360.-180.
            if abs(yaw_delta) < .1:
                raise ValueError('Selected point is already near image center; estimated yaw change is below 0.1°')
            if abs(yaw_delta) > min(10., float(state.get('rotation_travel_limit_deg') or 10.)):
                raise ValueError(f'Yaw correction {yaw_delta:+.2f}° exceeds the per-move angular limit')
            text = (f'Rotate TCP about the selected workpiece +Z by {yaw_delta:+.2f}° at fixed XYZ '
                    f'(Z {current_z:.2f} / {self.calibration.calibration_z_mm:.2f} mm) so the selected image point moves toward center?')
            if QMessageBox.question(self, 'Confirm bounded yaw move', text,
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.link.move_relative(state, 0., 0., yaw_delta_deg=yaw_delta,
                expected_z_mm=self.calibration.calibration_z_mm,
                z_tolerance_mm=self.z_tolerance.value())
            self.status.setText(result.get('message', 'Bounded yaw move accepted by FR3 Studio.'))
        except Exception as exc:
            QMessageBox.warning(self, 'Yaw move rejected', str(exc))

    def restore_workpiece_z(self):
        try:
            if self.calibration is None:
                raise ValueError('Fit the 12-point calibration first to establish its workpiece Z reference')
            state = self.link.state()
            if not state.get('motion_ready'):
                raise ValueError(self._state_summary(state))
            if state.get('plane_signature') != self.samples[0].plane_signature:
                raise ValueError('The active workpiece plane differs from the calibration plane')
            if self.camera_metadata and self._camera_signature() != self.camera_metadata:
                raise ValueError('Camera mode differs from the calibration; restore the saved camera mode first')
            current_z = float(state['plane_xyz'][2])
            dz = self.calibration.calibration_z_mm-current_z
            distance = abs(dz)
            cap = min(self.move_cap.value(), float(state.get('linear_travel_limit_mm') or 0), 10.)
            if distance <= self.z_tolerance.value():
                raise ValueError(f'Workpiece Z already matches the calibration ({current_z:.2f} mm)')
            if distance > cap:
                raise ValueError(f'Z correction {distance:.2f} mm exceeds the current per-move cap {cap:.1f} mm. Increase the verification cap up to 10 mm or move closer manually.')
            text = (f'Restore TCP workpiece Z from {current_z:.2f} mm to calibrated {self.calibration.calibration_z_mm:.2f} mm '
                    f'(ΔZ {dz:+.2f} mm, cap {cap:.1f} mm), preserving workpiece XY and locked orientation?')
            if QMessageBox.question(self, 'Confirm workpiece Z restore', text,
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            result = self.link.move_relative(state, 0., 0., dz,
                                             expected_z_mm=current_z,
                                             coordinate_frame='workpiece')
            self.status.setText(result.get('message', 'Workpiece Z restore move accepted by FR3 Studio.'))
        except Exception as exc:
            QMessageBox.warning(self, 'Workpiece Z restore rejected', str(exc))

    @staticmethod
    def _safe_name(name):
        value = ''.join(c for c in name.strip() if c.isalnum() or c in '-_').strip('-_')
        if not value: raise ValueError('Enter a profile name using letters, numbers, - or _')
        return value[:64]

    def save_profile(self):
        try:
            if self.fit is None: raise ValueError('Fit the affine mapping before saving')
            if self.calibration is None: raise ValueError('Fit all 9 XY + 3 yaw captures before saving')
            path = (self.profile_path or
                    ((self.profile_directory/'assets'/'camera-to-workpiece.json') if self.profile_directory else
                     _data_root()/self._safe_name(self.profile_name.text())/'planar-affine.json'))
            path.parent.mkdir(parents=True, exist_ok=True)
            samples = []
            for index, sample in enumerate(self.samples, 1):
                row = asdict(sample)
                row.update(plane_signature=sample.plane_signature, timestamp=sample.timestamp)
                image = Path(sample.image).resolve()
                if self.profile_directory:
                    views = path.parent/'planar-views'
                    views.mkdir(parents=True, exist_ok=True)
                    target = views/f'view-{index:03d}{image.suffix.lower() or ".png"}'
                    if image != target.resolve(): shutil.copy2(image, target)
                    row['image'] = str(Path('planar-views')/target.name)
                samples.append(row)
            intrinsics_path = self.intrinsics.path
            if self.profile_directory:
                try:
                    intrinsics_path = str(Path(intrinsics_path).resolve().relative_to(path.parent.resolve()))
                except ValueError:
                    pass
            data = {'schema': 3, 'method': 'opencv-12pose-xy-yaw-undistorted', 'board_inner_corners': [self.board_cols.value(), self.board_rows.value()],
                    'square_mm': self.square_mm.value(), 'plane_signature': self.samples[0].plane_signature,
                    'camera': self.camera_metadata,
                    'intrinsics_path': intrinsics_path,
                    'fit': asdict(self.fit), 'calibration': asdict(self.calibration), 'samples': samples}
            temporary = path.with_suffix('.tmp'); temporary.write_text(json.dumps(data, indent=2)); temporary.replace(path)
            self.profile_path = path
            from .shared_calibration import select_calibration
            select_calibration(path, self._camera_identity())
            self.status.setText(f'Shared planar calibration saved / 已保存全局平面标定: {path}')
            self.profile_saved.emit(str(path))
        except Exception as exc: QMessageBox.warning(self, 'Save failed', str(exc))

    def load_profile(self, path=None):
        if path is None:
            path, _ = QFileDialog.getOpenFileName(self, 'Load planar calibration', str(_data_root()), 'Planar calibration (*.json)')
            if not path: return
        path = Path(path).resolve()
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
            if data.get('schema') != 3 or data.get('method') != 'opencv-12pose-xy-yaw-undistorted':
                raise ValueError('This is not a 12-pose calibration profile. Start a fresh 9 XY + 3 yaw calibration as requested.')
            intrinsics_path = Path(data['intrinsics_path'])
            if not intrinsics_path.is_absolute(): intrinsics_path = path.parent/intrinsics_path
            self.intrinsics = CameraIntrinsics.load(str(intrinsics_path), self._camera_identity())
            warning = (' Review: ' + '; '.join(self.intrinsics.warnings)) if self.intrinsics.warnings else ''
            self.intrinsics_label.setText(
                f"Loaded: {self.intrinsics.path}\nStatus: {self.intrinsics.status}; undistortion active.{warning}")
            self.board_cols.setValue(int(data['board_inner_corners'][0])); self.board_rows.setValue(int(data['board_inner_corners'][1])); self.square_mm.setValue(float(data['square_mm']))
            self.profile_name.setText(Path(path).parent.name)
            self.profile_path = path
            self.camera_metadata = data.get('camera')
            self.collection_spec = (self.board_cols.value(), self.board_rows.value(), self.square_mm.value())
            self.samples = [PlanarSample(**{**{k: sample[k] for k in
                ('image', 'fiducial_px', 'robot_xy_mm', 'tcp_rpy_deg',
                 'robot_z_mm', 'plane_yaw_deg', 'capture_kind')},
                 'image': str((path.parent/sample['image']).resolve()) if not Path(sample['image']).is_absolute() else sample['image']})
                for sample in data['samples']]
            for sample, saved in zip(self.samples, data['samples']):
                sample.plane_signature = saved['plane_signature']; sample.timestamp = saved.get('timestamp')
            if self.samples:
                first_image = cv2.imread(self.samples[0].image, cv2.IMREAD_UNCHANGED)
                if first_image is None:
                    raise ValueError('A saved sample image is missing; move or restore the profile folder together with its views directory')
                self.native_size = (int(first_image.shape[1]), int(first_image.shape[0]))
            self.views.clear()
            for i, sample in enumerate(self.samples, 1):
                self.views.addItem(f"{i} · {sample.capture_kind.upper()} · pixel ({sample.fiducial_px[0]:.1f}, {sample.fiducial_px[1]:.1f}) → plane ({sample.robot_xy_mm[0]:.2f}, {sample.robot_xy_mm[1]:.2f}, {sample.robot_z_mm:.2f}) yaw {sample.plane_yaw_deg:.1f}°")
            calibration_data = data['calibration']
            self.calibration = Planar12Fit(
                translation=type('SavedAffineFit', (), calibration_data['translation'])(),
                rotation_center_px=calibration_data['rotation_center_px'],
                rotation_orbit_basis_px=calibration_data['rotation_orbit_basis_px'],
                reference_yaw_deg=calibration_data['reference_yaw_deg'],
                calibration_z_mm=calibration_data['calibration_z_mm'],
                yaw_samples_deg=calibration_data['yaw_samples_deg'])
            self.fit_mapping()
            if self.fit is None or self.calibration is None:
                raise ValueError(self.fit_label.text())
            from .shared_calibration import select_calibration
            select_calibration(path, self._camera_identity())
            self.status.setText(f'Shared planar calibration selected for all products / 已选择所有产品共用的平面标定: {path}')
            self.profile_loaded.emit(str(path))
        except Exception as exc: QMessageBox.warning(self, 'Load failed', str(exc))

    def closeEvent(self, event):
        self._link_timer.stop()
        try: self.camera.snapshot_ready.disconnect(self._snapshot_ready)
        except (RuntimeError, TypeError): pass
        try: self.camera.worker.preview_ready.disconnect(self._live_frame)
        except (RuntimeError, TypeError): pass
        super().closeEvent(event)
