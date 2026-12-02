"""Non-modal fixed-board hand-eye wizard for camera-derived FR3 workplanes."""
from __future__ import annotations

from dataclasses import asdict
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import uuid

import cv2
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QFileDialog, QHBoxLayout, QLabel, QLineEdit,
    QListWidget, QMessageBox, QPushButton, QVBoxLayout,
)

from .geometry import vector
from .messages import OperatorValueError
from .vision import BoardObservation, detect_board_pose, plane_points_from_result, solve_hand_eye


def default_intrinsics():
    """Find the newest successful intrinsics for the user's known GE502M."""
    root = Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share'))/'pickplace-workbench/camera-calibration'
    candidates = []
    if root.exists():
        for path in root.glob('*/intrinsics.json'):
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
                if data.get('kind') == 'camera_intrinsics' and data.get('status') == 'fit_complete_requires_independent_validation':
                    candidates.append((path.stat().st_mtime, path))
            except (OSError, ValueError):
                continue
    return max(candidates)[1] if candidates else None


class VisionPlaneCalibrationDialog(QDialog):
    """Capture matched camera/robot poses without taking ownership of robot I/O.

    Robot feedback remains owned by the parent application's SDK worker. The
    camera preview keeps ownership of the industrial-camera SDK on its own
    thread. Captures are accepted only when both independent devices report a
    stationary/healthy state, and the pose is checked again after the image
    arrives to reject a stale or moving pairing.
    """
    def __init__(self, parent):
        super().__init__(parent, Qt.Window)
        self.studio = parent
        self.setWindowTitle('Chessboard workpiece calibration / 棋盘工件平面标定')
        self.resize(760, 650)
        self.setStyleSheet('''
          QDialog, QWidget { background: #202a35; color: #edf2f7; }
          QLabel { background: transparent; }
          QLineEdit, QComboBox, QListWidget { background: #111922; color: #edf2f7; border: 1px solid #526274; padding: 5px; }
          QPushButton { background: #34495d; color: white; border: 1px solid #52687e; border-radius: 4px; padding: 8px; }
          QPushButton:disabled { color: #8996a4; background: #283540; }
        ''')
        self.camera = None
        self.intrinsics = None
        self.intrinsics_path = None
        self.pending_tcp = None
        self.pending_state_time = None
        self.observations = []
        self.result = None
        self.image_directory = None
        self._close_pending = False

        outer = QVBoxLayout(self)
        intro = QLabel(
            'Keep the chessboard fixed on the workpiece. Connect/apply the calibrated TCP, then use the main XYZ controls to move the camera through varied stopped poses. Capture at least 8 views (12–20 recommended), tilting about two axes. Every capture pairs a fresh base TCP pose with a native camera image. Capture and solve never move the robot; motion occurs only after you explicitly confirm “Create plane + align TCP +Z”.\n'
            '棋盘必须固定在工件上。连接并应用已标定 TCP，再用主窗口 XYZ 控件改变相机姿态；每个视角都先停稳再采集。至少8组（建议12–20组），并绕两个方向倾斜。本窗口不会移动机器人。')
        intro.setWordWrap(True)
        outer.addWidget(intro)
        self.status = QLabel('Load the intrinsics JSON for the exact camera resolution / 请载入当前相机分辨率对应的内参 JSON')
        self.status.setWordWrap(True)
        outer.addWidget(self.status)

        row = QHBoxLayout()
        self.intrinsics_button = QPushButton('Select camera intrinsics… / 选择相机内参…')
        self.intrinsics_button.clicked.connect(self.select_intrinsics)
        row.addWidget(self.intrinsics_button)
        self.camera_kind = QComboBox()
        self.camera_kind.addItem('MindVision', 'mindvision')
        self.camera_kind.addItem('Hikvision', 'hikvision')
        row.addWidget(self.camera_kind)
        self.open_camera_button = QPushButton('Open camera preview / 打开相机预览')
        self.open_camera_button.clicked.connect(self.open_camera)
        row.addWidget(self.open_camera_button)
        outer.addLayout(row)

        self.camera_status = QLabel('Camera closed / 相机未打开')
        self.camera_status.setWordWrap(True)
        outer.addWidget(self.camera_status)
        self.rig_confirm = QCheckBox('I confirm focus, lens, mounting and chessboard are unchanged / 确认对焦、镜头、安装和棋盘状态未改变')
        outer.addWidget(self.rig_confirm)
        self.samples = QListWidget()
        outer.addWidget(self.samples, 1)
        controls = QHBoxLayout()
        self.capture_button = QPushButton('Capture stopped pose + board / 采集机器人姿态和棋盘')
        self.capture_button.clicked.connect(self.capture)
        self.capture_button.setEnabled(False)
        controls.addWidget(self.capture_button)
        self.remove_button = QPushButton('Remove selected / 删除选中')
        self.remove_button.clicked.connect(self.remove_selected)
        controls.addWidget(self.remove_button)
        self.solve_button = QPushButton('Solve camera-to-TCP / 计算相机到TCP变换')
        self.solve_button.clicked.connect(self.solve)
        self.solve_button.setEnabled(False)
        controls.addWidget(self.solve_button)
        outer.addLayout(controls)

        self.plane_name = QLineEdit('Chessboard workplane')
        self.plane_name.setPlaceholderText('Workplane name / 工件平面名称')
        outer.addWidget(self.plane_name)
        actions = QHBoxLayout()
        self.save_button = QPushButton('Create plane only / 仅创建平面')
        self.save_button.clicked.connect(lambda: self.create_plane(False))
        self.save_button.setEnabled(False)
        actions.addWidget(self.save_button)
        self.align_button = QPushButton('Create plane + align TCP +Z… / 创建平面并对齐TCP +Z…')
        self.align_button.clicked.connect(lambda: self.create_plane(True))
        self.align_button.setEnabled(False)
        actions.addWidget(self.align_button)
        outer.addLayout(actions)
        foot = QLabel('An unmarked chessboard leaves a 180° ambiguity in +X/+Y; the plane normal and perpendicular alignment remain valid. The board must not move between captures. / 无标记棋盘的 +X/+Y 有180°方向歧义，但平面法向及垂直对齐仍有效。采集期间棋盘不可移动。')
        foot.setWordWrap(True)
        outer.addWidget(foot)

        candidate = default_intrinsics()
        if candidate:
            self.load_intrinsics(candidate)

    def select_intrinsics(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Select camera intrinsics',
            str(default_intrinsics() or Path.home()), 'Intrinsics JSON (*.json)')
        if path:
            try:
                self.load_intrinsics(Path(path))
            except Exception as exc:
                QMessageBox.warning(self, 'Invalid intrinsics', str(exc))

    def load_intrinsics(self, path):
        path = Path(path).expanduser().resolve()
        data = json.loads(path.read_text(encoding='utf-8'))
        if data.get('kind') != 'camera_intrinsics' or data.get('model') != 'opencv_pinhole_brown5':
            raise ValueError('Select a fitted OpenCV camera intrinsics JSON file')
        if data.get('status') != 'fit_complete_requires_independent_validation':
            raise ValueError('Intrinsics fit is incomplete or not independently validated')
        identity = data.get('identity', {})
        if identity.get('image_size') != data.get('image_size') or not identity.get('serial'):
            raise ValueError('Intrinsics do not identify a camera serial and native image size')
        self.intrinsics = data
        self.intrinsics_path = path
        self.image_directory = path.parent/'robot-hand-eye'/datetime.now().strftime('%Y%m%d-%H%M%S')
        self.status.setText(f"Intrinsics: {path}\nCamera {identity['serial']} · {data['image_size'][0]} × {data['image_size'][1]} · chessboard {data['board_inner_corners']} · {data['square_size_mm']} mm squares")
        self.open_camera_button.setEnabled(True)
        self.capture_button.setEnabled(self.camera is not None and self.camera._is_open)

    def open_camera(self):
        if self.intrinsics is None:
            self.status.setText('Select intrinsics first / 请先选择相机内参')
            return
        if self.camera is not None:
            self.camera.raise_()
            self.camera.activateWindow()
            return
        # This project root contains pcbvision and the bundled MindVision Python
        # wrapper. SDK library selection continues to use the launcher env.
        project_root = Path(__file__).resolve().parents[2]
        if str(project_root) not in sys.path:
            sys.path.insert(0, str(project_root))
        if self.camera_kind.currentData() == 'mindvision':
            from pcbvision.mindvision import MindVisionCamera
            factory, label = MindVisionCamera, 'MindVision'
        else:
            from pcbvision.hikvision import HikvisionCamera
            factory, label = HikvisionCamera, 'Hikvision'
        from pcbvision.camera_window import CameraWindow
        self.camera = CameraWindow(camera_factory=factory, camera_name=label,
            preview_only=True, device_serial=self.intrinsics['identity']['serial'])
        self.camera.snapshot_ready.connect(self.accept_image)
        self.camera.worker.message.connect(self.camera_status.setText)
        self.camera.closed.connect(self.camera_closed)
        self.camera.show()
        self.camera_status.setText('Select/open the matching camera in the preview window. Close other programs using the camera first. / 请在预览窗口打开匹配相机，并关闭其他占用相机的软件。')

    def camera_closed(self):
        self.camera = None
        self.capture_button.setEnabled(False)
        self.camera_status.setText('Camera closed / 相机未打开')
        if self._close_pending:
            self.close()

    def capture_gate(self):
        studio = self.studio
        state = studio.state
        if not studio.connected or state is None:
            return 'Connect to the FR3 before capturing hand-eye samples.'
        if studio.client.simulation:
            return 'Hand-eye calibration requires the real FR3 pose and the physical camera; switch to the real robot backend.'
        if studio.client.busy or studio.active_jog:
            return 'Stop the current robot motion and release all jog controls first.'
        if studio.state_time <= 0 or __import__('time').monotonic() - studio.state_time > 1:
            return 'Wait for fresh robot feedback before capturing.'
        if not studio.tool_applied or not state.get('tcp_verified'):
            return 'Apply and verify the calibrated TCP before hand-eye capture.'
        if not state.get('safe') or any(state.get('errors', [])) or not state.get('enabled'):
            return 'Robot must be enabled and free of faults before capture.'
        if not state.get('stopped') or not state.get('program_stopped') or state.get('mode') != 1:
            return 'Stop motion and the controller program, then select manual mode before capture.'
        if state.get('user') != 0:
            return 'Select base workpiece 0 before capturing robot poses.'
        return ''

    def capture(self):
        if not self.camera or not self.camera._is_open:
            self.camera_status.setText('Open the camera first / 请先打开相机')
            return
        if not self.rig_confirm.isChecked():
            self.camera_status.setText('Confirm that the calibrated lens/focus and rigid camera/board setup are unchanged first.')
            return
        reason = self.capture_gate()
        if reason:
            self.camera_status.setText(reason)
            return
        self.pending_tcp = vector(self.studio.state['tcp'], 6).tolist()
        self.pending_state_time = self.studio.state_time
        self.camera_status.setText('Capturing native frame; keep robot and board still… / 正在采集原始图像，请保持机器人与棋盘静止…')
        self.capture_button.setEnabled(False)
        try:
            self.camera.capture_snapshot()
        except Exception as exc:
            self.pending_tcp = None
            self.capture_button.setEnabled(True)
            self.camera_status.setText(str(exc))

    def accept_image(self, image):
        try:
            if self.pending_tcp is None or self.intrinsics is None:
                return
            reason = self.capture_gate()
            current = vector(self.studio.state['tcp'], 6) if self.studio.state else np.zeros(6)
            if reason or np.linalg.norm(current[:3] - self.pending_tcp[:3]) > .2 or \
                    np.linalg.norm(current[3:] - self.pending_tcp[3:]) > .2:
                raise ValueError(reason or 'Robot pose changed while the image was captured; discard it and retry after stopping.')
            serial = (self.camera._opened_device or {}).get('sn')
            if serial != self.intrinsics['identity']['serial']:
                raise ValueError(f'Camera serial mismatch: selected {serial}, intrinsics are for {self.intrinsics["identity"]["serial"]}')
            # Same pixel dimensions alone do not make a calibration portable:
            # crop/binning and hardware mirror modes change its ray geometry.
            identity = self.intrinsics['identity']
            parameters = self.camera._capabilities or {}
            for key in ('resolution_id', 'reverse_x', 'reverse_y'):
                expected = identity.get(key)
                if expected is not None and parameters.get(key) is not None and int(parameters[key]) != int(expected):
                    raise ValueError(f'Camera {key} differs from the selected intrinsics. Restore the calibrated camera mode before capture.')
            expected_geometry = identity.get('acquisition_geometry') or {}
            actual_geometry = parameters.get('acquisition_geometry') or {}
            if expected_geometry and actual_geometry and expected_geometry != actual_geometry:
                raise ValueError('Camera ROI/binning geometry differs from the selected intrinsics. Restore the calibrated camera mode before capture.')
            if list(image.shape[1::-1]) != self.intrinsics['image_size']:
                expected = self.intrinsics['image_size']
                raise ValueError(f'Image mode mismatch: got {image.shape[1]} × {image.shape[0]}, expected {expected[0]} × {expected[1]}')
            rvec, tvec, rms = detect_board_pose(image, self.intrinsics)
            observation = BoardObservation(self.pending_tcp, rvec, tvec, rms)
            self.image_directory.mkdir(parents=True, exist_ok=True)
            image_path = self.image_directory/f'view-{len(self.observations)+1:03d}-{uuid.uuid4().hex[:6]}.png'
            if not cv2.imwrite(str(image_path), image):
                raise OSError(f'Could not save hand-eye sample image: {image_path}')
            self.observations.append(observation)
            self.samples.addItem(f"{len(self.observations):02d}  TCP {np.round(self.pending_tcp[:3], 1).tolist()} mm / {np.round(self.pending_tcp[3:], 1).tolist()}° · board RMS {rms:.3f} px · {image_path.name}")
            self.camera_status.setText(f'Accepted pair {len(self.observations)}. Move the robot to a new stopped pose; rotate in two axes for a well-conditioned solve. / 已采集第{len(self.observations)}组，请移动到新姿态并绕两个方向旋转。')
            self.solve_button.setEnabled(len(self.observations) >= 8)
            self.result = None
            self.save_button.setEnabled(False)
            self.align_button.setEnabled(False)
        except Exception as exc:
            self.camera_status.setText(str(exc))
            QMessageBox.warning(self, 'Chessboard capture rejected / 棋盘采集未通过', str(exc))
        finally:
            self.pending_tcp = None
            self.pending_state_time = None
            self.capture_button.setEnabled(bool(self.camera and self.camera._is_open))

    def remove_selected(self):
        index = self.samples.currentRow()
        if index < 0 or index >= len(self.observations):
            return
        self.observations.pop(index)
        self.samples.takeItem(index)
        self.result = None
        self.solve_button.setEnabled(len(self.observations) >= 8)
        self.save_button.setEnabled(False)
        self.align_button.setEnabled(False)

    def solve(self):
        try:
            self.result = solve_hand_eye(self.observations,
                self.intrinsics['board_inner_corners'], self.intrinsics['square_size_mm'])
            self.status.setText(
                f"Solved TCP←camera {np.round(self.result.tcp_camera, 3).tolist()}\n"
                f"Base←board {np.round(self.result.base_board, 3).tolist()}\n"
                f"Fixed-board consistency: translation RMS/max {self.result.translation_rms_mm:.2f}/{self.result.translation_max_mm:.2f} mm; "
                f"rotation RMS/max {self.result.rotation_rms_deg:.2f}/{self.result.rotation_max_deg:.2f}° · {self.result.observations} views")
            self.save_button.setEnabled(True)
            self.align_button.setEnabled(True)
        except Exception as exc:
            self.result = None
            self.save_button.setEnabled(False)
            self.align_button.setEnabled(False)
            self.status.setText(str(exc))

    def create_plane(self, align):
        if self.result is None:
            return
        reason = self.capture_gate()
        if reason:
            self.camera_status.setText(reason)
            return
        name = self.plane_name.text().strip()
        if not name:
            QMessageBox.warning(self, 'Plane name required', 'Enter a workpiece plane name.')
            return
        if align:
            answer = QMessageBox.warning(self, 'Move robot to align TCP +Z?',
                'This saves the calculated plane, then rotates the TCP in place so TCP +Z is perpendicular to the chessboard. Verify clearance and press Continue to command the robot.',
                QMessageBox.Cancel | QMessageBox.Yes, QMessageBox.Cancel)
            if answer != QMessageBox.Yes:
                return
        payload = dict(result=asdict(self.result), intrinsics_path=str(self.intrinsics_path),
            camera_identity=self.intrinsics['identity'], intrinsics_rms_px=self.intrinsics['rms_px'],
            samples=[asdict(sample) for sample in self.observations],
            sample_directory=str(self.image_directory))
        self.studio.accept_vision_plane(name, plane_points_from_result(self.result), payload, align)

    def closeEvent(self, event):
        # The wizard owns this camera session. Stop the SDK worker before the
        # parent app or dialog can disappear, which also releases exclusive
        # camera access for the standalone preview.
        if self.camera is not None:
            if not self._close_pending:
                self._close_pending = True
                self.camera.close()
            event.ignore()
            return
        event.accept()
