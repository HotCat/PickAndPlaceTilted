"""Industrial camera live/capture window; all SDK access stays in one thread."""
from __future__ import annotations

import queue
import math
import threading
import time
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QSettings, QThread, QTimer, Qt, Signal, Slot
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QInputDialog, QLabel, QLineEdit, QPushButton, QScrollArea, QSizePolicy, QSlider, QVBoxLayout,
    QWidget,
)


def _make_camera():
    from .hikvision import HikvisionCamera
    return HikvisionCamera()


class _ParameterSlider(QWidget):
    """A Dear ImGui-style drag control with a precise numeric editor.

    The camera SDK ranges are often floating point and can span several orders
    of magnitude, while QSlider works with integers.  Keep the slider normalized
    to 0..1000 and map it to the parameter range; exposure uses logarithmic
    mapping so a wide microsecond range remains useful at both ends.
    """

    valueEdited = Signal(float)

    def __init__(self, key, spin, parent=None):
        super().__init__(parent)
        self.key = key
        self.spin = spin
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 1000)
        self.slider.setSingleStep(1)
        self.slider.setPageStep(50)
        self.slider.setMinimumWidth(145)
        self.slider.setToolTip('Drag to tune this camera parameter; type an exact value at right')
        self.slider.valueChanged.connect(self._slider_changed)
        self.spin.valueChanged.connect(self._spin_changed)
        self.spin.editingFinished.connect(lambda: self.valueEdited.emit(self.spin.value()))
        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        row.addWidget(self.slider, 1)
        row.addWidget(self.spin)

    def set_range(self, minimum, maximum):
        self.spin.setRange(minimum, maximum)
        self._sync_slider(self.spin.value())

    def set_value(self, value):
        self.spin.setValue(value)
        self._sync_slider(value)

    def _normalized(self, value):
        lo, hi = self.spin.minimum(), self.spin.maximum()
        if hi <= lo:
            return 0
        if self.key == 'exposure' and lo > 0 and hi / lo >= 20:
            return round(1000 * (math.log(max(lo, value)) - math.log(lo)) /
                         (math.log(hi) - math.log(lo)))
        return round(1000 * (value - lo) / (hi - lo))

    def _value(self, position):
        lo, hi = self.spin.minimum(), self.spin.maximum()
        if self.key == 'exposure' and lo > 0 and hi / lo >= 20:
            return math.exp(math.log(lo) + position / 1000 * (math.log(hi) - math.log(lo)))
        return lo + position / 1000 * (hi - lo)

    def _sync_slider(self, value):
        self.slider.blockSignals(True)
        self.slider.setValue(max(0, min(1000, self._normalized(value))))
        self.slider.blockSignals(False)

    def _slider_changed(self, position):
        self.spin.blockSignals(True)
        self.spin.setValue(self._value(position))
        self.spin.blockSignals(False)
        self.valueEdited.emit(self.spin.value())

    def _spin_changed(self, value):
        self._sync_slider(value)


class CameraWorker(QThread):
    devices_found = Signal(object)
    state_changed = Signal(bool, bool)
    parameters_ready = Signal(object)
    preview_ready = Signal(object)
    snapshot_ready = Signal(object)
    calibration_frame_ready = Signal(object)
    tuning_done = Signal(object)
    profile_finished = Signal(object)
    production_profile_loaded = Signal(object)
    message = Signal(str)
    command_done = Signal()
    command_failed = Signal(str, str)

    def __init__(self, camera_factory=_make_camera, parent=None):
        super().__init__(parent)
        self._factory = camera_factory
        self._commands = queue.Queue()
        self._stopping = threading.Event()

    def submit(self, command, value=None):
        self._commands.put((command, value))

    def shutdown(self):
        self._stopping.set()
        self._commands.put(("shutdown", None))

    def run(self):
        camera = None
        live = False
        next_preview = 0.
        try:
            while not self._stopping.is_set():
                try:
                    command, value = self._commands.get(timeout=.02 if live else .1)
                except queue.Empty:
                    command = None
                if command == "shutdown":
                    break
                if command == 'tune':
                    # Scalar SDK controls are writable during acquisition.
                    # Do not stop/start the stream for each drag event, and
                    # report completion separately from modal camera commands.
                    result = {'requested': value, 'parameters': None, 'error': ''}
                    try:
                        if camera is None or not camera.is_open:
                            raise RuntimeError('Open a camera before tuning')
                        camera.apply_parameters(value)
                        result['parameters'] = camera.parameters()
                    except Exception as exc:
                        result['error'] = str(exc)
                        self.message.emit(f'Camera tuning failed: {exc}')
                    self.tuning_done.emit(result)
                    continue
                if command is not None:
                    try:
                        if camera is None:
                            camera = self._factory()
                        if command == "scan":
                            devices = camera.enumerate_devices()
                            self.devices_found.emit(devices)
                            library = getattr(camera, "sdk_library", "")
                            detail = f" SDK: {library}." if library else ""
                            self.message.emit(f"Found {len(devices)} camera(s). Select a device and click Open.{detail}")
                        elif command == "open":
                            camera.open(value)
                            self.parameters_ready.emit(camera.parameters())
                            self.message.emit(f"Camera open: {camera.resolution[0]} × {camera.resolution[1]}. Start live view or take a snapshot.")
                        elif command == "start":
                            camera.start_live()
                            live = True
                            self.message.emit("Live view running")
                        elif command == "stop":
                            camera.stop_live()
                            live = False
                            self.message.emit("Live view stopped")
                        elif command == "snapshot":
                            frame = camera.snapshot()
                            if frame is None:
                                raise RuntimeError("Snapshot returned no image")
                            self.snapshot_ready.emit(frame.copy())
                            self.message.emit(f"Snapshot sent to registration: {frame.shape[1]} × {frame.shape[0]}")
                        elif command == "registration_snapshot":
                            # Registration is a deliberate still-image workflow:
                            # capture one fresh native frame and leave acquisition
                            # paused so the operator can review it, then resume
                            # explicitly from the main preview window.
                            camera.stop_live()
                            live = False
                            try:
                                frame = camera.snapshot()
                                if frame is None:
                                    raise RuntimeError("Snapshot returned no image")
                            finally:
                                camera.stop_live()
                            self.snapshot_ready.emit(frame.copy())
                            self.message.emit(
                                f"Registration frame captured; live preview paused: "
                                f"{frame.shape[1]} × {frame.shape[0]}"
                            )
                        elif command == 'calibration_frame':
                            # Always acquire a fresh native image on the SDK
                            # thread, never a resized/painted GUI preview.
                            frame = camera.snapshot()
                            if frame is None:
                                raise RuntimeError('Calibration snapshot returned no image')
                            metadata = dict(value, parameters=camera.parameters())
                            self.calibration_frame_ready.emit({'frame': frame.copy(), 'metadata': metadata})
                            self.message.emit(f'Intrinsic sample captured: {frame.shape[1]} × {frame.shape[0]} (native pixels)')
                        elif command == 'production_profile_load':
                            # Validate the bundled camera recipe against live SDK
                            # capabilities before changing exposure, mirrors, or
                            # resolution. Restore the former stream state even if
                            # an SDK write fails, then verify actual readback.
                            from .camera_profiles import ProfileStore
                            from .production_profiles import ProductionProfileStore
                            if not camera.is_open:
                                raise RuntimeError('Open the camera before activating a production profile')
                            ProductionProfileStore().validate(value)
                            camera_store = ProfileStore(value['camera']['backend'], value['camera']['serial'])
                            before = camera.parameters()
                            values = camera_store.values_for_camera(
                                value['camera_settings'], before, camera.resolution)
                            resume = live
                            try:
                                camera.stop_live()
                                camera.apply_parameters(values)
                            finally:
                                parameters = camera.parameters()
                                self.parameters_ready.emit(parameters)
                                if resume:
                                    camera.start_live()
                            camera_store.verify_applied(value['camera_settings'], parameters, camera.resolution)
                            self.production_profile_loaded.emit(value)
                            self.message.emit(f"Production profile ready: {value['name']}")
                        elif command == "parameters":
                            self.parameters_ready.emit(camera.parameters())
                            self.message.emit("Read current camera parameters")
                        elif command in ('profile_save', 'profile_load'):
                            from .camera_profiles import ProfileStore
                            if not camera.is_open:
                                raise RuntimeError('Open a camera before using profiles')
                            store = ProfileStore(value['backend'], value['serial'])
                            parameters = camera.parameters()
                            if command == 'profile_save':
                                data = store.save(value['name'], parameters, camera.resolution,
                                                  overwrite=value.get('overwrite', False))
                            else:
                                data = store.load(value['name'])
                                values = store.values_for_camera(data, parameters, camera.resolution)
                                resume = live
                                try:
                                    camera.stop_live()
                                    camera.apply_parameters(values)
                                finally:
                                    # A rejected/partial apply must leave the UI
                                    # showing actual camera values, and restore
                                    # the previous live state when possible.
                                    try:
                                        parameters = camera.parameters()
                                        self.parameters_ready.emit(parameters)
                                    finally:
                                        if resume:
                                            camera.start_live()
                                store.verify_applied(data, parameters, camera.resolution)
                            self.profile_finished.emit({'action': command, 'name': data['name'],
                                                        'path': str(store.path(data['name']))})
                            verb = 'saved / 已保存' if command == 'profile_save' else 'loaded / 已加载'
                            self.message.emit(f'Camera profile {verb}: {data["name"]} · {store.path(data["name"])}')
                        elif command == "apply":
                            # Some camera nodes are only writable while acquisition is stopped.
                            resume = live
                            try:
                                camera.stop_live()
                                camera.apply_parameters(value)
                                self.message.emit("Camera parameters applied")
                            finally:
                                self.parameters_ready.emit(camera.parameters())
                                if resume:
                                    camera.start_live()
                        elif command == "disconnect":
                            live = False
                            camera.close()
                            self.message.emit("Camera closed")
                    except Exception as exc:
                        if command == "open" and camera is not None:
                            try:
                                camera.close()
                            except Exception:
                                pass
                        live = bool(camera and camera.is_streaming)
                        self.message.emit(f"{command.capitalize()} failed: {exc}")
                        self.command_failed.emit(command, str(exc))
                    finally:
                        self.state_changed.emit(bool(camera and camera.is_open), live)
                        self.command_done.emit()

                if live and time.monotonic() >= next_preview and not self._stopping.is_set():
                    try:
                        frame = camera.capture_frame(timeout_ms=200)
                        if frame is not None:
                            h, w = frame.shape[:2]
                            if max(h, w) > 1280:
                                scale = 1280 / max(h, w)
                                frame = cv2.resize(frame, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
                            self.preview_ready.emit(frame)
                        next_preview = time.monotonic() + 1 / 18
                    except Exception as exc:
                        live = False
                        try:
                            camera.stop_live()
                        except Exception:
                            pass
                        self.message.emit(f"Live view failed: {exc}. Close and reopen the camera to reconnect.")
                        self.state_changed.emit(bool(camera and camera.is_open), False)
        finally:
            if camera is not None:
                try:
                    camera.close()
                except Exception as exc:
                    self.message.emit(f"Camera cleanup: {exc}")


class PcbPoseJob(QThread):
    """Run full-resolution undistortion and CAD registration off the UI thread."""
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, frame, board, intrinsics, reference=None, parent=None, anchor_recipe=None, primary_registration=None):
        super().__init__(parent)
        self.frame = frame
        self.board = board
        self.intrinsics = intrinsics
        self.reference = reference
        self.anchor_recipe = anchor_recipe
        self.primary_registration = primary_registration

    def run(self):
        try:
            if self.primary_registration is not None:
                from .silkscreen import estimate_silkscreen_pose
                result = estimate_silkscreen_pose(self.frame, self.board, self.intrinsics, self.primary_registration)
            elif self.anchor_recipe is not None:
                from .probe_registration import estimate_probe_pose
                result = estimate_probe_pose(self.frame, self.board, self.intrinsics,
                                             self.reference, self.anchor_recipe)
            else:
                from .pose_estimation import draw_pose_overlay, estimate_pcb_pose
                result = estimate_pcb_pose(self.frame, self.board, self.intrinsics, self.reference)
                result['overlay'] = draw_pose_overlay(result['image'], self.board, result)
            self.succeeded.emit(result)
        except Exception as exc:
            self.failed.emit(str(exc))


class CameraWindow(QWidget):
    snapshot_ready = Signal(object)
    closed = Signal()

    def __init__(self, parent=None, camera_factory=_make_camera, *,
                 camera_name="Hikvision", preview_only=False, device_serial="",
                 auto_preview=False, log_stdout=False, startup_profile=""):
        super().__init__(parent, Qt.Window)
        self.device_serial = device_serial
        self.startup_profile = startup_profile.strip()
        self.log_stdout = log_stdout
        self._startup_stage = 'scan' if auto_preview else None
        self._devices_received = False
        self.setWindowTitle(f"{camera_name} camera — " + ("fiducial aiming preview" if preview_only else "live view and snapshot"))
        self.resize(1100, 800 if preview_only else 720)
        self._devices = []
        self._is_open = False
        self._is_live = False
        self._busy = False
        self._closing = False
        self._preview_image = QImage()
        self.camera_name = camera_name
        self.intrinsic_window = None
        self._opened_device = None
        self._pending_tunes = {}
        self._tuning = False
        self._profile_pending = None
        self._settings = QSettings('PickPlaceVision', 'CameraPreview')
        self._pcb_board = None
        self._pcb_dxf_path = ''
        self._pcb_intrinsics = None
        self._pcb_sift_reference = None
        self._pcb_sift_path = ''
        self._pcb_anchor_recipe = None
        self._pcb_primary_registration = None
        self.silkscreen_window = None
        self._planar_profile_path = ''
        self._planar_profile_data = None
        self._active_production_profile = ''
        self.backtracking_window = None
        self._profile_assets = {}
        self._activate_profile_after_open = False
        self._start_live_after_profile = False
        self._anchor_editor_image = None
        self._pcb_pose_pending = False
        self._pcb_pose_job = None
        self._pcb_overlay_frame = None
        self._close_after_pose = False
        self._tune_timer = QTimer(self)
        self._tune_timer.setSingleShot(True)
        self._tune_timer.setInterval(100)
        self._tune_timer.timeout.connect(self._flush_tuning)

        self.preview = QLabel("Open a camera and start live view")
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumSize(500, 320)
        self.preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.preview.setStyleSheet("background: #171b20; color: #aeb7c2")
        self._active_resolution_id = None
        self._active_resolution_label = ''
        self._native_frame_size = None
        self.resolution_info = QLabel('Camera output size / 相机原始输出尺寸: not available')
        self.resolution_info.setWordWrap(True)
        self.resolution_info.setStyleSheet('color: #d9e7f5; background: #1b2530; padding: 5px;')
        self.status = QLabel("Finding cameras…")
        self.status.setWordWrap(True)
        self.device_combo = QComboBox()
        self.refresh_button = QPushButton("Find cameras")
        self.open_button = QPushButton("Open camera")
        self.disconnect_button = QPushButton("Close camera")
        self.live_button = QPushButton("Start live view")
        self.snapshot_button = QPushButton("Snapshot → registration")
        self.snapshot_button.setVisible(not preview_only)
        self.intrinsic_button = QPushButton('Intrinsic calibration / 相机内参标定…')
        self.intrinsic_button.clicked.connect(self.open_intrinsics)
        self.planar_button = QPushButton('Planar XY calibration / 平面 XY 标定…')
        self.planar_button.clicked.connect(self.open_planar_mapping)
        self.planar_window = None
        self.production_profile_group = QGroupBox('Production profile / 生产配置')
        production_form = QVBoxLayout(self.production_profile_group)
        self.production_profile_combo = QComboBox()
        self.production_profile_combo.setPlaceholderText('Select production profile / 选择生产配置')
        self.production_profile_combo.setToolTip('Selecting a profile loads its camera recipe and PCB assets into memory')
        self.production_profile_combo.currentIndexChanged.connect(self._activate_production_profile)
        profile_actions = QHBoxLayout()
        self.production_save_button = QPushButton('Save profile / 保存配置')
        self.production_save_as_button = QPushButton('Save as… / 另存为…')
        # QPushButton.clicked carries a bool; don't let it become the optional
        # profile-name argument in _save_production_profile(False).
        self.production_save_button.clicked.connect(lambda: self._save_production_profile())
        self.production_save_as_button.clicked.connect(lambda: self._save_production_profile_as())
        profile_actions.addWidget(self.production_save_button)
        profile_actions.addWidget(self.production_save_as_button)
        self.production_profile_info = QLabel('Create a production profile to bundle camera and PCB setup / 创建生产配置以打包相机与PCB设置')
        self.production_profile_info.setWordWrap(True)
        self.planar_profile_button = QPushButton('Shared planar calibration… / 全局平面标定…')
        self.planar_profile_button.clicked.connect(self.open_planar_mapping)
        self.shared_planar_info = QLabel('Shared planar calibration: not selected / 尚未选择全局平面标定')
        self.shared_planar_info.setWordWrap(True)
        production_form.addWidget(QLabel('Production profile / 生产配置'))
        production_form.addWidget(self.production_profile_combo)
        production_form.addLayout(profile_actions)
        production_form.addWidget(self.production_profile_info)
        self.pcb_group = QGroupBox('Profile setup / 配置标定')
        pcb_form = QVBoxLayout(self.pcb_group)
        self.pcb_cad_button = QPushButton('Open PCB CAD (DXF)… / 打开 PCB CAD (DXF)…')
        self.pcb_cad_button.clicked.connect(self._choose_pcb_cad)
        self.pcb_cad_info = QLabel('Load a closed PCB outline DXF / 载入闭合的 PCB 外形 DXF')
        self.pcb_cad_info.setWordWrap(True)
        # Keep the manufacturing-layer choice available for unusual drawings,
        # but present it as an advanced CAD option.
        self.pcb_layer_combo = QComboBox()
        self.pcb_layer_combo.setToolTip('Advanced: choose the DXF layer containing the closed board outline / 高级：选择闭合板框所在 DXF 图层')
        self.pcb_layer_combo.currentIndexChanged.connect(self._load_pcb_layer)
        self.pcb_advanced_group = QGroupBox('Advanced CAD source / 高级 CAD 来源')
        advanced_form = QFormLayout(self.pcb_advanced_group)
        advanced_form.addRow(QLabel('Outline layer / 板框图层'), self.pcb_layer_combo)
        self.pcb_advanced_group.setVisible(False)
        self.pcb_advanced_toggle = QPushButton('Advanced CAD source… / 高级 CAD 来源…')
        self.pcb_advanced_toggle.setCheckable(True)
        self.pcb_advanced_toggle.toggled.connect(self.pcb_advanced_group.setVisible)
        self.pcb_intrinsics_button = QPushButton('Select matching camera intrinsics… / 选择匹配的相机内参…')
        self.pcb_intrinsics_button.clicked.connect(self._choose_pcb_intrinsics)
        self.pcb_intrinsics_info = QLabel('Intrinsics required for undistortion / 需要相机内参以进行去畸变')
        self.pcb_intrinsics_info.setWordWrap(True)
        self.pcb_sift_button = QPushButton('Select PCB SIFT template… / 选择 PCB SIFT 模板…')
        self.pcb_sift_button.clicked.connect(self._choose_pcb_sift)
        self.pcb_sift_info = QLabel('Optional: improves identity when fixture holes are obscured / 可选：夹具孔被遮挡时提高识别稳定性')
        self.pcb_sift_info.setWordWrap(True)
        self.pcb_sift_button.hide()
        self.pcb_sift_info.hide()
        self.pcb_anchor_editor_button = QPushButton('Register using probe pads… / 使用探针焊盘配准…')
        self.pcb_anchor_editor_button.setToolTip(
            'Pair at least two CAD probe-pad centers with the current image. This fit does not use fixture holes.'
        )
        self.pcb_anchor_editor_button.clicked.connect(self._open_anchor_editor)
        self.pcb_anchor_editor_button.setEnabled(False)
        self.pcb_anchor_editor_button.hide()
        self.pcb_silkscreen_button = QPushButton('Select silkscreen fiducials (CPU OCR)… / 选择丝印基准…')
        self.pcb_silkscreen_button.clicked.connect(self._open_silkscreen_editor)
        self.pcb_secondary_editor_button = QPushButton('Secondary correction reference… / 二次校正参考…')
        self.pcb_secondary_editor_button.setToolTip('Maintain the existing probe-pad/SIFT reference used only by secondary correction after OCR is selected.')
        self.pcb_secondary_editor_button.clicked.connect(self._open_anchor_editor)
        self.pcb_anchor_info = QLabel(
            'Primary pickup: select FEITIAN + revision silkscreen boxes. Secondary correction keeps its existing reference. '
            '/ 首次取料使用两组丝印框；二次校正保持原参考。'
        )
        self.pcb_anchor_info.setWordWrap(True)
        self.pcb_estimate_button = QPushButton(
            'Automatic estimate (fixture circles)… / 自动估计（夹具孔）…'
        )
        self.pcb_estimate_button.clicked.connect(self._request_pcb_pose)
        # This legacy automatic path requires fixture-circle consensus. Keep
        # its implementation for existing tests/diagnostics, but expose only
        # the manually matched probe-pad path in the operator UI.
        self.pcb_estimate_button.hide()
        self.pcb_evaluate_button = QPushButton('Evaluate PCB registration / 评估 PCB 配准')
        self.pcb_evaluate_button.setToolTip('Capture a fresh undistorted frame and evaluate the selected primary detector')
        self.pcb_evaluate_button.clicked.connect(self._request_profile_registration)
        production_form.addWidget(self.pcb_evaluate_button)
        self.backtracking_button = QPushButton('Vision-guided backtracking… / 视觉回溯定位…')
        self.backtracking_button.clicked.connect(self.open_backtracking)
        production_form.addWidget(self.backtracking_button)
        self.pcb_resume_button = QPushButton('Resume live preview / 恢复实时预览')
        self.pcb_resume_button.clicked.connect(self._resume_pcb_preview)
        self.pcb_result = QLabel('Center: — · Rotation: —')
        self.pcb_result.setWordWrap(True)
        self.pcb_result.setTextInteractionFlags(Qt.TextSelectableByMouse)
        production_form.addWidget(self.pcb_resume_button)
        production_form.addWidget(self.pcb_result)
        for widget in (self.pcb_cad_button, self.pcb_cad_info, self.pcb_advanced_toggle, self.pcb_advanced_group,
                       self.pcb_intrinsics_button, self.pcb_intrinsics_info,
                       self.pcb_sift_button, self.pcb_sift_info,
                       self.pcb_silkscreen_button, self.pcb_secondary_editor_button, self.pcb_anchor_info):
            pcb_form.addWidget(widget)
        self.pcb_group.setToolTip(
            'Select two CAD silkscreen rectangles for first-stage CPU OCR. Camera-matched intrinsics are applied before detection.'
        )
        self.crosshair = QCheckBox("Center crosshair / 中心十字线")
        self.crosshair.setChecked(preview_only)
        self.crosshair.toggled.connect(self._paint_preview)
        self.read_button = QPushButton("Read parameters")
        self.apply_button = QPushButton("Apply parameters")
        self.parameters_group = QGroupBox()
        self.parameters_group.setStyleSheet('''
          QGroupBox { background: #252d38; color: #edf1f7; border: 1px solid #45586c;
            border-radius: 5px; padding: 8px; }
          QLabel, QCheckBox { color: #edf1f7; background: transparent; }
          QDoubleSpinBox, QComboBox { color: #edf1f7; background: #151d27;
            border: 1px solid #45586c; padding: 4px; }
          QDoubleSpinBox:disabled, QComboBox:disabled, QCheckBox:disabled { color: #8492a3; }
          QPushButton { color: #edf1f7; background: #34485b; padding: 6px;
            border: 1px solid #526c83; border-radius: 3px; }
          QPushButton:disabled { color: #8492a3; background: #263441; }
          QSlider::groove:horizontal { height: 12px; background: #151d27; border-radius: 4px; }
          QSlider::sub-page:horizontal { background: #285e86; border-radius: 4px; }
          QSlider::handle:horizontal { background: #69b5ed; width: 12px; margin: -3px 0; border-radius: 3px; }
          QSlider::handle:horizontal:hover { background: #a4d9ff; }
          QSlider::handle:horizontal:disabled { background: #526170; }
        ''')
        form = QFormLayout(self.parameters_group)
        form.addRow(QLabel('<b>Camera parameters / 相机参数</b>'))
        self.profile_combo = QComboBox()
        self.profile_combo.setPlaceholderText('No profiles yet / 暂无配置')
        self.profile_combo.setToolTip('Choose a named profile, then click Load / 选择配置后点击加载')
        self.profile_load_button = QPushButton('Load / 加载')
        self.profile_save_button = QPushButton('Save / 保存')
        self.profile_save_as_button = QPushButton('Save as… / 另存为…')
        self.profile_load_button.clicked.connect(self._load_profile)
        self.profile_save_button.clicked.connect(self._save_profile)
        self.profile_save_as_button.clicked.connect(self._save_profile_as)
        self.profile_combo.currentIndexChanged.connect(self._update_profile_buttons)
        # Retain these objects for compatibility with older launcher/testing
        # hooks, but do not show a second, camera-only profile workflow here.
        # Operators manage all acquisition settings in the selected production
        # profile above.
        self.profile_info = QLabel('Open a camera to save/load profiles / 打开相机后保存或加载配置')
        self.profile_info.setWordWrap(True)
        self.profile_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.profile_info.setTextInteractionFlags(Qt.TextSelectableByMouse)
        for widget in (self.profile_combo, self.profile_load_button,
                       self.profile_save_button, self.profile_save_as_button,
                       self.profile_info):
            widget.hide()
        self.auto_exposure = QCheckBox("Auto exposure")
        self.auto_exposure.toggled.connect(self._auto_exposure_changed)
        form.addRow(self.auto_exposure)
        self.manual_exposure_button = QPushButton("Manual exposure / 手动曝光")
        self.manual_exposure_button.setToolTip("Turn off auto exposure, then drag Exposure to tune live / 关闭自动曝光后拖动实时调节")
        self.manual_exposure_button.clicked.connect(self._choose_manual_exposure)
        form.addRow(self.manual_exposure_button)
        self.resolution_combo = QComboBox()
        self.resolution_combo.setToolTip("Camera acquisition preset, not display scaling; click Apply parameters")
        self.resolution_combo.currentIndexChanged.connect(self._resolution_selection_changed)
        form.addRow(QLabel("Resolution / 分辨率"))
        form.addRow(self.resolution_combo)
        self.float_controls = {}
        self.parameter_sliders = {}
        for key, label, suffix in (("exposure", "Exposure / 曝光", " µs"),
                                   ("gain", "Gain / 增益", " dB"), ("gamma", "Gamma / 伽马", ""),
                                   ("contrast", "Contrast / 对比度", "")):
            spin = QDoubleSpinBox()
            spin.setDecimals(3)
            spin.setSuffix(suffix)
            spin.setKeyboardTracking(False)
            if camera_name == "MindVision" and key in ("gain", "gamma", "contrast"):
                spin.setDecimals(0)
                spin.setSuffix(" SDK units" if key == "gain" else "")
            if camera_name == "MindVision" and key in ("gamma", "contrast"):
                spin.setToolTip("Native SDK scale (100 is neutral); edits select the gamma/contrast LUT")
            self.float_controls[key] = spin
            control = _ParameterSlider(key, spin)
            control.valueEdited.connect(lambda value, name=key: self._queue_tuning(name, value))
            self.parameter_sliders[key] = control
            form.addRow(QLabel(label))
            form.addRow(control)
        tuning_hint = QLabel('Drag to tune live; type for precision. / 拖动实时调节，也可输入精确值。')
        tuning_hint.setWordWrap(True)
        form.addRow(tuning_hint)
        self.reverse_x = QCheckBox("Mirror X")
        self.reverse_y = QCheckBox("Mirror Y")
        form.addRow(self.reverse_x)
        form.addRow(self.reverse_y)
        form.addRow(self.read_button)
        form.addRow(self.apply_button)
        self._capabilities = {}

        sidebar = QVBoxLayout()
        sidebar.addWidget(self.device_combo)
        for button in (self.refresh_button, self.open_button, self.disconnect_button,
                       self.live_button, self.snapshot_button):
            sidebar.addWidget(button)
        sidebar.addWidget(self.intrinsic_button)
        sidebar.addWidget(self.planar_button)
        sidebar.addWidget(self.shared_planar_info)
        self.planar_profile_button.hide()  # retained alias; the global Planar button is above
        sidebar.addWidget(self.production_profile_group)
        self.profile_setup_toggle = QPushButton('Profile setup and camera parameters… / 配置标定与相机参数…')
        self.profile_setup_toggle.setCheckable(True)
        self.profile_setup_panel = QWidget()
        setup_layout = QVBoxLayout(self.profile_setup_panel)
        setup_layout.setContentsMargins(0, 0, 0, 0)
        setup_layout.addWidget(self.pcb_group)
        setup_layout.addWidget(self.parameters_group)
        self.profile_setup_panel.setVisible(False)
        self.profile_setup_toggle.toggled.connect(self.profile_setup_panel.setVisible)
        sidebar.addWidget(self.profile_setup_toggle)
        sidebar.addWidget(self.profile_setup_panel)
        sidebar.addWidget(self.crosshair)
        hint = QLabel(
            "Align the fiducial with the crosshair / 十字线对准标记。"
            "Image center has an offset from TCP; use for rough aiming."
            if preview_only else
            "Snapshots use a fresh full-resolution frame and go directly to the main image area. Click Register there to apply the CAD overlay.")
        hint.setWordWrap(True)
        hint.setMaximumWidth(300)
        sidebar.addWidget(hint)
        sidebar.addStretch()
        row = QHBoxLayout()
        image_panel = QWidget()
        image_layout = QVBoxLayout(image_panel)
        image_layout.setContentsMargins(0, 0, 0, 0)
        image_layout.addWidget(self.resolution_info)
        image_layout.addWidget(self.preview, 1)
        row.addWidget(image_panel, 1)
        sidebar_widget = QWidget()
        sidebar_widget.setLayout(sidebar)
        sidebar_scroll = QScrollArea()
        sidebar_scroll.setWidgetResizable(True)
        sidebar_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        sidebar_scroll.setMinimumWidth(380)
        sidebar_scroll.setMaximumWidth(430)
        sidebar_scroll.setWidget(sidebar_widget)
        row.addWidget(sidebar_scroll)
        layout = QVBoxLayout(self)
        layout.addLayout(row, 1)
        layout.addWidget(self.status)

        self.worker = CameraWorker(camera_factory, self)
        self.worker.devices_found.connect(self._set_devices)
        self.worker.parameters_ready.connect(self._set_parameters)
        self.worker.state_changed.connect(self._set_state)
        self.worker.preview_ready.connect(self._show_preview)
        self.worker.snapshot_ready.connect(self._deliver_snapshot)
        self.snapshot_ready.connect(self._pcb_pose_snapshot)
        self.worker.calibration_frame_ready.connect(self._deliver_calibration_frame)
        self.worker.tuning_done.connect(self._tuning_done)
        self.worker.profile_finished.connect(self._profile_finished)
        self.worker.production_profile_loaded.connect(self._production_profile_loaded)
        self.worker.message.connect(self._message)
        self.worker.command_done.connect(self._command_done)
        self.worker.finished.connect(self._finish_close)
        self.refresh_button.clicked.connect(lambda: self._submit("scan"))
        self.open_button.clicked.connect(self._open_camera)
        self.disconnect_button.clicked.connect(lambda: self._submit("disconnect"))
        self.live_button.clicked.connect(lambda: self._submit("stop" if self._is_live else "start"))
        self.snapshot_button.clicked.connect(lambda: self._submit("snapshot"))
        self.read_button.clicked.connect(lambda: self._submit("parameters"))
        self.apply_button.clicked.connect(self._apply_parameters)
        self.worker.start()
        self._submit("scan")
        saved_cad = self._settings.value('pcb/dxf_path', '', type=str)
        if saved_cad and Path(saved_cad).is_file():
            try:
                self._set_pcb_cad(saved_cad, self._settings.value('pcb/layer', 'KEEPOUTLAYER', type=str))
            except Exception as exc:
                self.pcb_cad_info.setText(f'Saved CAD could not be loaded: {exc}')
        saved_sift = self._settings.value('pcb/sift_path', '', type=str)
        if saved_sift and Path(saved_sift).is_file() and self._pcb_board is not None:
            self._set_pcb_sift(saved_sift)

    def _submit(self, command, value=None):
        if self._busy or self._closing:
            return
        if command in ('disconnect', 'open', 'scan', 'apply', 'parameters'):
            self._pending_tunes.clear()
            self._tune_timer.stop()
        self._busy = True
        self.status.setText(f"{command.capitalize()}…")
        self._update_controls()
        self.worker.submit(command, value)

    def capture_snapshot(self):
        """Request a native image for another window without exposing camera SDK calls.

        The hand-eye calibration dialog uses this instead of peeking into the
        camera worker or taking a scaled preview image. The ordinary snapshot
        signal carries an owned copy after the SDK buffer has been released.
        """
        if not self._is_open:
            raise RuntimeError('Open the camera before capturing a calibration view')
        if self._busy:
            raise RuntimeError('Wait for the current camera operation to finish')
        self._submit('snapshot')

    def capture_registration_snapshot(self):
        """Capture a registration frame and keep the live preview paused."""
        if not self._is_open:
            raise RuntimeError('Open the camera before capturing a registration frame')
        if self._busy:
            raise RuntimeError('Wait for the current camera operation to finish')
        self._submit('registration_snapshot')

    @Slot()
    def _command_done(self):
        self._busy = False
        self._update_controls()
        if self._closing:
            return
        if self._profile_pending is not None:
            self._advance_profile_operation()
            return
        if self._start_live_after_profile and self._is_open and not self._is_live:
            self._start_live_after_profile = False
            self._submit('start')
            return
        if self._activate_profile_after_open:
            self._activate_profile_after_open = False
            if self._is_open:
                # Resolve on every successful open instead of relying on
                # launcher/manual UI stage state. A disconnect/reopen follows
                # this same path, and list selection alone never counts as
                # activation.
                self._refresh_production_profiles()
                selected = self._preferred_production_profile()
                index = self.production_profile_combo.findText(selected) if selected else -1
                if index >= 0:
                    self.production_profile_combo.setCurrentIndex(index)
                    self._activate_production_profile(index)
                    return
        if self._is_open and self._pending_tunes:
            self._tune_timer.start()
        if self._startup_stage == 'scan':
            if not self._devices_received:
                return  # Preserve the SDK scan error instead of hiding it.
            if 0 <= self.device_combo.currentIndex() < len(self._devices):
                self._startup_stage = 'open'
                self._open_camera()
            else:
                self._startup_stage = None
                self._message(f"Camera {self.device_serial or '(unique device)'} not selected. Find cameras and select one manually. / 未找到指定相机，请手动选择。")
        elif self._startup_stage == 'open':
            if self._is_open:
                selected = self._preferred_production_profile()
                index = self.production_profile_combo.findText(selected) if selected else -1
                if index >= 0:
                    self.production_profile_combo.setCurrentIndex(index)
                    self._activate_production_profile(index)
                elif self.startup_profile:
                    # Older launcher configurations used --profile for a
                    # camera-only parameter profile. Keep that entry point
                    # working while preferring the new bundled production
                    # profile whenever a matching name exists.
                    try:
                        self._production_store().load(self.startup_profile)
                    except Exception:
                        self._startup_stage = None
                        self._start_live_after_profile = True
                        self._start_profile_operation('profile_load', self.startup_profile)
                        return
                    self._startup_stage = None
                    self._submit('start')
                else:
                    self._startup_stage = None
                    self._submit('start')
            else:
                self._startup_stage = None
        elif self._startup_stage == 'manual_open':
            self._startup_stage = None
            if self._is_open:
                # The operator may open the camera manually after launch.
                # A profile selected while the camera was closed cannot be
                # applied from currentIndexChanged, so activate it now.
                selected = self._preferred_production_profile()
                index = self.production_profile_combo.findText(selected) if selected else -1
                if index >= 0:
                    self.production_profile_combo.setCurrentIndex(index)
                    self._activate_production_profile(index)

    @Slot(str)
    def _message(self, text):
        if self._pcb_pose_pending and text.startswith('Snapshot failed:'):
            self._pcb_pose_pending = False
            self._update_controls()
        self.status.setText(text)
        if self.log_stdout:
            print(f'{time.strftime("%H:%M:%S")}  {text}', flush=True)

    @Slot(object)
    def _set_devices(self, devices):
        self._devices_received = True
        self._devices = devices
        self.device_combo.clear()
        self.device_combo.addItems([item["name"] for item in devices])
        if self.device_serial:
            index = next((i for i, d in enumerate(devices) if d.get('sn') == self.device_serial), -1)
            self.device_combo.setCurrentIndex(index)
        elif self._startup_stage == 'scan' and len(devices) != 1:
            # Never choose an arbitrary device when several cameras are present.
            self.device_combo.setCurrentIndex(-1)

    def _open_camera(self):
        index = self.device_combo.currentIndex()
        if 0 <= index < len(self._devices):
            self._opened_device = self._devices[index]
            self._activate_profile_after_open = True
            if self._startup_stage is None:
                self._startup_stage = 'manual_open'
            self._submit("open", self._devices[index]["dev_info"])

    def open_intrinsics(self):
        if self.intrinsic_window is None:
            from .intrinsic_window import IntrinsicWindow
            self.intrinsic_window = IntrinsicWindow(self)
            self.intrinsic_window.closed.connect(self._intrinsics_closed)
        self.intrinsic_window.show()
        self.intrinsic_window.raise_()
        self.intrinsic_window.activateWindow()
        self._update_controls()

    def open_planar_mapping(self):
        if self.planar_window is None:
            from .planar_mapping_window import PlanarMappingWindow
            self._refresh_shared_planar()
            profile_path = self._planar_profile_path or None
            self.planar_window = PlanarMappingWindow(
                self, profile_path=profile_path)
            self.planar_window.finished.connect(self._planar_mapping_closed)
            self.planar_window.profile_saved.connect(self._planar_profile_saved)
            self.planar_window.profile_loaded.connect(self._planar_profile_saved)
            self._refresh_shared_planar()
        self.planar_window.show()
        self.planar_window.raise_()
        self.planar_window.activateWindow()

    def _planar_mapping_closed(self, *_args):
        self.planar_window = None

    def _planar_profile_saved(self, path):
        self._refresh_shared_planar()
        self._message(f'Shared planar calibration selected for all products / 已选择全局平面标定: {path}')

    def _refresh_shared_planar(self):
        from .shared_calibration import selected_path, read_calibration
        try:
            path = selected_path()
            if path is None:
                self.shared_planar_info.setText('Shared planar calibration: use Planar XY calibration → Load profile once / 全局平面标定：进入平面标定加载一次即可')
                return
            # Keep the path visible even when its camera mode is incompatible;
            # backtracking revalidates it and rejects motion, never substitutes.
            self._planar_profile_path = str(path)
            self._planar_profile_data = read_calibration(path)
            z = self._planar_profile_data['calibration']['calibration_z_mm']
            self.shared_planar_info.setText(f'Shared planar calibration / 全局平面标定: {path.parent.name}\nCapture Z / 拍照 Z: {z:.3f} mm\n{path}')
        except Exception as exc:
            self._planar_profile_data = None
            self.shared_planar_info.setText(f'Shared planar calibration unavailable / 全局平面标定不可用: {exc}')

    def _intrinsics_closed(self):
        self.intrinsic_window = None
        self._update_controls()

    def _choose_pcb_cad(self):
        initial = self._pcb_dxf_path or str(Path.home() / 'Downloads')
        path, _ = QFileDialog.getOpenFileName(
            self, 'Open PCB outline CAD / 打开 PCB 外形 CAD', initial,
            'ASCII DXF (*.dxf);;All files (*)',
            options=QFileDialog.DontUseNativeDialog)
        if path:
            try:
                self._set_pcb_cad(path)
            except Exception as exc:
                self._pcb_board = None
                self.pcb_cad_info.setText(f'CAD load failed: {exc}')
                self._message(f'PCB CAD load failed: {exc}')
            self._update_controls()

    def _set_pcb_cad(self, path, preferred_layer=None):
        from .cad import read_entities
        path = str(Path(path).expanduser().resolve())
        entities = read_entities(path)
        layers = sorted({entity.get(8, [''])[0] for entity in entities if entity.get(8, [''])[0]})
        if not layers:
            raise ValueError('DXF has no named entity layers')
        previous = preferred_layer or self._settings.value('pcb/layer', 'KEEPOUTLAYER', type=str)
        self._pcb_dxf_path = path
        self.pcb_layer_combo.blockSignals(True)
        self.pcb_layer_combo.clear()
        self.pcb_layer_combo.addItems(layers)
        index = self.pcb_layer_combo.findText(previous)
        if index < 0:
            index = self.pcb_layer_combo.findText('KEEPOUTLAYER')
        self.pcb_layer_combo.setCurrentIndex(index if index >= 0 else 0)
        self.pcb_layer_combo.blockSignals(False)
        self._load_pcb_layer()

    def _load_pcb_layer(self, *_):
        if not self._pcb_dxf_path or self.pcb_layer_combo.currentIndex() < 0:
            return
        layer = self.pcb_layer_combo.currentText()
        try:
            from .cad import load_board
            board = load_board(self._pcb_dxf_path, layer)
            previous_board = self._pcb_board
            self._pcb_board = board
            # Adding silkscreen rectangles need not discard a valid secondary
            # reference. Preserve it only after exact origin/outline and saved
            # pad identities have been checked against the shared new CAD.
            compatible = False
            if previous_board is not None and self._pcb_sift_reference is not None and self._pcb_anchor_recipe is not None:
                try:
                    from .probe_registration import _probe_features
                    if (not np.allclose(previous_board.origin, board.origin, atol=1e-4, rtol=0)
                            or len(previous_board.outline) != len(board.outline)
                            or any(a.shape != b.shape or not np.allclose(a, b, atol=1e-4, rtol=0)
                                   for a, b in zip(previous_board.outline, board.outline))):
                        raise ValueError('CAD outline/origin changed')
                    self._pcb_sift_reference.validate_board(board)
                    _probe_features(board, self._pcb_anchor_recipe)
                    compatible = True
                except (ValueError, TypeError, AttributeError):
                    pass
            if not compatible:
                self._pcb_sift_reference = None
                self._pcb_sift_path = ''
                self._pcb_anchor_recipe = None
            self._pcb_primary_registration = None
            self.pcb_sift_info.setText('Secondary reference verified against the shared CAD' if compatible
                                      else 'Secondary reference: teach probe pads and SIFT / 示教二次校正参考')
            self._settings.setValue('pcb/dxf_path', self._pcb_dxf_path)
            self._settings.setValue('pcb/layer', layer)
            self._pcb_overlay_frame = None
            self.pcb_result.setText('Center: — · Rotation: —')
            self.pcb_cad_info.setText(f'{Path(self._pcb_dxf_path).name} · {layer}\n'
                                      f'{board.size[0]:.3f} × {board.size[1]:.3f} mm · '
                                      f'{len(board.holes)} fixture circles · {len(board.outline)} outline segments')
            self._message(f'PCB CAD loaded: {Path(self._pcb_dxf_path).name} · {layer}')
        except Exception as exc:
            self._pcb_board = None
            self.pcb_cad_info.setText(f'Layer {layer} is not a supported PCB board outline: {exc}')
        self._update_controls()

    def _camera_intrinsic_identity(self):
        return {
            'backend': self.camera_name.lower(),
            'serial': (self._opened_device or {}).get('sn', ''),
            'native_size': list(self._native_frame_size or ()),
            'resolution_id': self._active_resolution_id,
            'reverse_x': self.reverse_x.isChecked(),
            'reverse_y': self.reverse_y.isChecked(),
        }

    def _choose_pcb_intrinsics(self):
        initial = str(Path.home() / '.local/share/pickplace-workbench/camera-calibration')
        saved = self._settings.value('pcb/intrinsics_path', '', type=str)
        if saved and Path(saved).exists():
            initial = saved
        path, _ = QFileDialog.getOpenFileName(
            self, 'Select fitted camera intrinsics / 选择已拟合的相机内参', initial,
            'Fitted intrinsics (intrinsics.json camera-intrinsics.json);;JSON (*.json)',
            options=QFileDialog.DontUseNativeDialog)
        if path:
            try:
                self._set_pcb_intrinsics(path)
            except Exception as exc:
                self._pcb_intrinsics = None
                self.pcb_intrinsics_info.setText(f'Intrinsics rejected: {exc}')
                self._message(f'PCB pose intrinsics rejected: {exc}')

    def _choose_pcb_sift(self):
        initial = self._pcb_sift_path or str(Path.home() / '.local/share/pickplace-workbench/pcb-templates')
        path, _ = QFileDialog.getOpenFileName(
            self, 'Select PCB SIFT template / 选择 PCB SIFT 模板', initial,
            'SIFT templates (*.npz);;All files (*)', options=QFileDialog.DontUseNativeDialog)
        if path:
            self._set_pcb_sift(path)

    def _set_pcb_sift(self, path):
        try:
            from .registration import SIFTReference
            if self._pcb_board is None:
                raise ValueError('Load the matching PCB CAD first')
            reference = SIFTReference.load(path, self._pcb_board)
            self._pcb_sift_reference = reference
            self._pcb_sift_path = str(Path(path).resolve())
            self._settings.setValue('pcb/sift_path', self._pcb_sift_path)
            self.pcb_sift_info.setText(f'{Path(path).name} · {len(reference.points)} PCB features')
            self._message(f'PCB SIFT template loaded: {path}')
        except Exception as exc:
            self._pcb_sift_reference = None
            self.pcb_sift_info.setText(f'SIFT template rejected: {exc}')
            self._message(f'PCB SIFT template rejected: {exc}')
        self._update_controls()

    def _open_anchor_editor(self):
        if not self._pcb_dxf_path:
            self._message('Open PCB CAD before registering probe pads')
            return
        try:
            from tools.select_pcb_holes import HoleSelector
            if self._anchor_editor_image is not None:
                self._anchor_editor_image.close()
            editor = HoleSelector(str(self._pcb_dxf_path), snapshot_callback=self.capture_registration_snapshot,
                                  intrinsics=self._pcb_intrinsics,
                                  initial_layer=self.pcb_layer_combo.currentText() or 'KEEPOUTLAYER')
            editor.setWindowTitle('PCB probe-pad registration / PCB 探针焊盘配准')
            if self._pcb_sift_reference is not None:
                editor.sift_reference = self._pcb_sift_reference
                editor.template_matrix = self._pcb_sift_reference.cad_to_reference.copy()
                editor.save_reference_button.setEnabled(True)
                editor.clear_reference_button.setEnabled(True)
                editor.reference_label.setText(
                    f'SIFT reference loaded: {len(self._pcb_sift_reference.points)} PCB features'
                )
            if self._pcb_anchor_recipe is not None and 'anchors' in self._profile_assets:
                # The bundle's recipe is revalidated against this editor's CAD
                # before its probe identities are installed.
                editor.load_anchors(self._profile_assets['anchors'])
            editor.probe_pose_ready.connect(self._pcb_probe_registration_succeeded)
            editor.sift_reference_ready.connect(self._set_pcb_sift_reference)
            self.snapshot_ready.connect(editor.load_camera_frame)
            # HoleSelector remains reusable after close, so QObject.destroyed
            # is not guaranteed to fire. Its explicit close signal tracks the
            # user-visible lifecycle and restores the main preview controls.
            editor.closed.connect(lambda: self._clear_anchor_editor(editor))
            editor.destroyed.connect(lambda *_: self._clear_anchor_editor(editor))
            editor.show()
            editor.raise_()
            editor.activateWindow()
            self._anchor_editor_image = editor
            self._update_controls()
            self.pcb_anchor_info.setText(
                'Editor open: pair at least two CAD probe-pad centers with centers in the captured image, then register. '
                '/ 编辑器已打开：至少匹配两个 CAD 探针焊盘与图像中心，然后执行配准。'
            )
        except Exception as exc:
            self._message(f'Cannot open probe-pad registration editor: {exc}')

    @Slot(object)
    def _pcb_probe_registration_succeeded(self, payload):
        """Use the editor's verified probe-only transform as the current PCB pose."""
        if self._closing or self._pcb_board is None:
            return
        if payload.get('sift_reference') is not None:
            self._pcb_sift_reference = payload['sift_reference']
        if payload.get('anchor_recipe') is not None:
            self._pcb_anchor_recipe = payload['anchor_recipe']
        try:
            from .pose_estimation import draw_pose_overlay, pose_from_matrix
            result = pose_from_matrix(payload['image'], self._pcb_board, payload['matrix'],
                                      payload.get('diagnostics'))
            result['overlay'] = draw_pose_overlay(result['image'], self._pcb_board, result)
        except Exception as exc:
            self._pcb_pose_failed(f'Probe-pad pose result could not be displayed: {exc}')
            return
        self._pcb_pose_succeeded(result)
        self.pcb_anchor_info.setText(
            f"Probe-only pose accepted: {result['diagnostics'].get('probe_pair_count', 0)} matched pads; "
            f"fit RMS {result['diagnostics'].get('probe_fit_rms_px', 0.):.2f} px. Fixture holes were not checked."
        )

    @Slot(object)
    def _set_pcb_sift_reference(self, reference):
        """Keep a taught/loaded SIFT template available to the next editor session."""
        self._pcb_sift_reference = reference
        self._pcb_sift_path = ''
        self._update_controls()

    def _clear_anchor_editor(self, editor):
        # The explicit close signal and QObject.destroyed are both connected
        # as lifecycle safeguards. Ignore the second notification instead of
        # disconnecting the same bound slot twice (PySide reports a warning).
        if self._anchor_editor_image is not editor:
            return
        try:
            self.snapshot_ready.disconnect(editor.load_camera_frame)
        except (TypeError, RuntimeError):
            pass
        self._anchor_editor_image = None
        # Closing the separate editor leaves acquisition paused after its
        # snapshot. Recompute the main-window actions immediately so the
        # operator can resume preview without changing camera settings.
        self._update_controls()

    def _set_pcb_intrinsics(self, path):
        from .planar_affine import CameraIntrinsics
        if not self._is_open:
            raise ValueError('Open a camera before selecting its intrinsic calibration')
        intrinsics = CameraIntrinsics.load(path, self._camera_intrinsic_identity())
        self._pcb_intrinsics = intrinsics
        self._settings.setValue('pcb/intrinsics_path', intrinsics.path)
        warning = ('\nReview warnings: ' + '; '.join(intrinsics.warnings)) if intrinsics.warnings else ''
        self.pcb_intrinsics_info.setText(f'{Path(intrinsics.path).name} · {intrinsics.status}{warning}')
        self.pcb_intrinsics_info.setToolTip(intrinsics.path)
        self._pcb_overlay_frame = None
        self._update_controls()
        self._message(f'PCB pose undistortion profile selected: {intrinsics.path}')

    def _restore_pcb_intrinsics(self):
        path = self._settings.value('pcb/intrinsics_path', '', type=str)
        if not path or not Path(path).is_file():
            self._pcb_intrinsics = None
            self.pcb_intrinsics_info.setText('Select matching fitted intrinsics to undistort PCB pose images')
            return
        try:
            self._set_pcb_intrinsics(path)
        except Exception as exc:
            self._pcb_intrinsics = None
            self.pcb_intrinsics_info.setText(f'Saved profile does not match this camera: {exc}')

    def _request_pcb_pose(self):
        if self._pcb_board is None:
            self._message('Load a supported closed-outline DXF first')
            return
        if not self._is_open:
            self._message('Open the camera before estimating PCB pose')
            return
        if self._pcb_intrinsics is None:
            self._message('Select matching fitted camera intrinsics before PCB pose estimation')
            return
        if self._busy or self._pcb_pose_job is not None:
            return
        try:
            # Re-check calibration identity at use time in case the operator
            # applied a different resolution or mirror mode after selection.
            from .planar_affine import CameraIntrinsics
            self._pcb_intrinsics = CameraIntrinsics.load(
                self._pcb_intrinsics.path, self._camera_intrinsic_identity())
            self._pcb_pose_pending = True
            self._update_controls()
            # Freeze acquisition on the evaluated native frame. The overlay
            # remains stable for inspection, and Resume live preview becomes
            # available as soon as the worker reports the paused state.
            self.capture_registration_snapshot()
        except Exception as exc:
            self._pcb_pose_pending = False
            self._message(f'Cannot start PCB pose estimate: {exc}')

    def _open_silkscreen_editor(self):
        if self.silkscreen_window is not None:
            self.silkscreen_window.raise_()
            return
        if self.backtracking_window or self._anchor_editor_image or self.planar_window or self.intrinsic_window:
            self._message('Close the other calibration/backtracking window before editing silkscreen fiducials')
            return
        if self._pcb_board is None or self._pcb_intrinsics is None:
            self._message('Load the PCB CAD and matching camera intrinsics first')
            return
        from .silkscreen_window import SilkscreenWindow
        self.silkscreen_window = SilkscreenWindow(self)
        self.silkscreen_window.saved.connect(self._silkscreen_saved)
        self.silkscreen_window.finished.connect(lambda _: setattr(self, 'silkscreen_window', None))
        self.silkscreen_window.show()

    def _silkscreen_saved(self, recipe, path):
        self._pcb_primary_registration = recipe
        self.pcb_anchor_info.setText('Primary: PaddleOCR CPU silkscreen. Secondary: existing probe/SIFT reference. Re-teach pickup template and nozzle target.')
        self._pcb_overlay_frame = None
        self._update_controls()
        self._message('Silkscreen primary recipe ready; first-stage evaluation uses CPU OCR and both stages share the main CAD. Re-teach pickup/nozzle records; a changed CAD also requires reviewing secondary teaching.')

    def _request_profile_registration(self):
        """Capture and evaluate a fresh frame using the active production recipe."""
        if not self._active_production_profile:
            self._message('Select a production profile before evaluating PCB registration')
            return
        if self._pcb_board is None or self._pcb_intrinsics is None:
            self._message('The production profile is missing PCB CAD or matching intrinsics')
            return
        if self._pcb_primary_registration is None:
            self._message('Select and save silkscreen fiducials for first-stage registration')
            return
        if not self._is_open or self._busy or self._pcb_pose_job is not None:
            self._message('Wait for the camera to be ready before evaluating registration')
            return
        try:
            from .planar_affine import CameraIntrinsics
            self._pcb_intrinsics = CameraIntrinsics.load(
                self._pcb_intrinsics.path, self._camera_intrinsic_identity())
            self._pcb_pose_pending = True
            self._update_controls()
            # Keep the result image stable for inspection instead of allowing
            # live acquisition to continue behind a frozen overlay.
            self.capture_registration_snapshot()
        except Exception as exc:
            self._pcb_pose_pending = False
            self._update_controls()
            self._message(f'Cannot evaluate PCB registration: {exc}')

    def open_backtracking(self):
        if self.backtracking_window is not None:
            self.backtracking_window.raise_()
            return
        if self._anchor_editor_image or self.planar_window or self.intrinsic_window:
            self._message('Close the registration/calibration editor before starting backtracking / 请先关闭配准及标定窗口')
            return
        from .backtracking_window import BacktrackingWindow
        self.backtracking_window = BacktrackingWindow(self)
        self.backtracking_window.finished.connect(self._backtracking_closed)
        self.backtracking_window.show()
        self._resume_pcb_preview()

    def _backtracking_closed(self, *_):
        window = self.backtracking_window
        self.backtracking_window = None
        if window is not None: window.deleteLater()

    @Slot(object)
    def _pcb_pose_snapshot(self, frame):
        if not self._pcb_pose_pending or self._closing:
            return
        self._pcb_pose_pending = False
        self._pcb_pose_job = PcbPoseJob(frame.copy(), self._pcb_board, self._pcb_intrinsics,
                                        self._pcb_sift_reference, self,
                                        anchor_recipe=self._pcb_anchor_recipe,
                                        primary_registration=self._pcb_primary_registration)
        self._pcb_pose_job.succeeded.connect(self._pcb_pose_succeeded)
        self._pcb_pose_job.failed.connect(self._pcb_pose_failed)
        self._pcb_pose_job.finished.connect(self._pcb_pose_finished)
        self.pcb_result.setText('Estimating CAD contour pose… / 正在估计 CAD 轮廓位姿…')
        self._update_controls()
        self._pcb_pose_job.start()

    @Slot(object)
    def _pcb_pose_succeeded(self, result):
        if self._closing:
            return
        self._pcb_overlay_frame = result['overlay'].copy()
        rgb = cv2.cvtColor(self._pcb_overlay_frame, cv2.COLOR_BGR2RGB)
        self._preview_image = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0],
                                     QImage.Format_RGB888).copy()
        self._paint_preview()
        details = result['diagnostics']
        method = details.get('method', 'CAD contour')
        lines = [
            f"CAD area center: {result['center_mm'][0]:.2f}, {result['center_mm'][1]:.2f} mm from DXF origin",
            f"Image center: {result['center_px'][0]:.1f}, {result['center_px'][1]:.1f} px",
            f"CAD +X rotation: {result['angle_deg']:+.2f}° (clockwise in image)",
            f"Scale: {result['scale_px_per_mm']:.3f} px/mm · method: {method}",
        ]
        if 'matched_text' in details:
            lines.append(f"OCR boxes: {len(details['matched_text'])} · CAD fit RMS: "
                         f"{details['fit_rms_mm']:.3f} mm · CPU registration: {details['seconds']:.3f} s")
            lines.append('Observed text: '+' | '.join(details['matched_text']))
        elif 'probe_pair_count' in details:
            lines.append(
                f"Probe pairs: {details.get('probe_pair_count', 0)} · fit RMS: "
                f"{details.get('probe_fit_rms_px', 0.):.2f} px · fixture holes not used"
            )
        else:
            lines.append(
                f"Fixture circles: {details.get('fixture_support_count', 0)} · "
                f"Contour support: {details.get('contour_support', 0.)*100:.1f}% · "
                f"visible: {details.get('contour_visible', 0.)*100:.1f}% · "
                f"fit time: {details.get('coarse_ms', 0.):.0f} ms"
            )
        self.pcb_result.setText('\n'.join(lines))
        self._message(f"PCB pose estimated from undistorted native frame: center=({result['center_px'][0]:.1f}, "
                       f"{result['center_px'][1]:.1f}) px, angle={result['angle_deg']:+.2f}°; "
                       f"{details.get('method', 'CAD contour')}")

    @Slot(str)
    def _pcb_pose_failed(self, error):
        self._pcb_overlay_frame = None
        self.pcb_result.setText(f'Pose estimate failed: {error}')
        self._message(f'PCB pose estimate failed: {error}')

    @Slot()
    def _pcb_pose_finished(self):
        job = self._pcb_pose_job
        self._pcb_pose_job = None
        if job is not None:
            job.deleteLater()
        self._update_controls()
        if self._close_after_pose:
            QTimer.singleShot(0, self.close)

    def _resume_pcb_preview(self):
        if not self._is_open:
            self._message('Open the camera before resuming live preview')
            return
        if self._busy:
            return
        self._pcb_overlay_frame = None
        if not self._is_live:
            self._submit('start')
        else:
            self._update_controls()
            self._message('Live preview resumed')

    def capture_intrinsic_frame(self):
        if self._busy or not self._is_open or not self._opened_device:
            raise RuntimeError('Open the camera and wait for it to become idle / 请先打开相机并等待')
        self._submit('calibration_frame', {'backend': self.camera_name.lower(),
                                         'serial': self._opened_device.get('sn', ''),
                                         'camera_name': self._opened_device['name']})

    @Slot(object)
    def _deliver_calibration_frame(self, payload):
        if self.intrinsic_window is not None and not self._closing:
            self.intrinsic_window.accept_capture(payload)

    @Slot(bool, bool)
    def _set_state(self, opened, live):
        changed = opened != self._is_open
        self._is_open, self._is_live = opened, live
        if not opened:
            self._preview_image = QImage()
            self.preview.clear()
            self.preview.setText("Camera closed")
            self._active_production_profile = ''
        if changed:
            self._refresh_profiles()
            self._refresh_production_profiles()
            self._refresh_shared_planar()
            self._pcb_overlay_frame = None
            if opened:
                self._restore_pcb_intrinsics()
            else:
                self._pcb_intrinsics = None
                self.pcb_intrinsics_info.setText('Open the camera to validate its intrinsic profile / 打开相机后验证内参配置')
        self._update_controls()

    def _update_controls(self):
        enabled = not self._busy and not self._closing and self._profile_pending is None
        self.device_combo.setEnabled(enabled and not self._is_open)
        self.refresh_button.setEnabled(enabled and not self._is_open)
        self.open_button.setEnabled(enabled and not self._is_open and bool(self._devices))
        for button in (self.disconnect_button, self.live_button, self.snapshot_button):
            button.setEnabled(enabled and self._is_open)
        self.parameters_group.setEnabled(enabled and self._is_open)
        self.intrinsic_button.setEnabled(enabled and self._is_open)
        self.planar_button.setEnabled(enabled and self._is_open)
        self.pcb_intrinsics_button.setEnabled(enabled and self._is_open)
        self.pcb_silkscreen_button.setEnabled(enabled and self._is_open and self._pcb_board is not None and self._pcb_intrinsics is not None)
        self.pcb_secondary_editor_button.setEnabled(enabled and self._pcb_board is not None)
        self.pcb_sift_button.setEnabled(enabled and self._pcb_board is not None)
        self.pcb_cad_button.setEnabled(enabled and not self._pcb_pose_pending and self._pcb_pose_job is None)
        self.pcb_layer_combo.setEnabled(bool(self._pcb_dxf_path) and not self._pcb_pose_pending and self._pcb_pose_job is None)
        self.pcb_estimate_button.setEnabled(bool(enabled and self._is_open and self._pcb_board is not None
                                                and self._pcb_intrinsics is not None and not self._pcb_pose_pending
                                                and self._pcb_pose_job is None))
        self.pcb_evaluate_button.setEnabled(bool(
            enabled and self._is_open and self._pcb_board is not None and self._pcb_intrinsics is not None
            and self._pcb_primary_registration is not None
            and self._anchor_editor_image is None
            and not self._pcb_pose_pending and self._pcb_pose_job is None
        ))
        self.backtracking_button.setEnabled(bool(enabled and self._is_open and self._active_production_profile
                                                 and not self._pcb_pose_pending and self._pcb_pose_job is None))
        self.pcb_resume_button.setEnabled(
            # Registration capture deliberately pauses acquisition. Keep this
            # recovery action available even while the registration editor is
            # still open so the operator can return to live framing directly.
            enabled and self._is_open and not self._is_live
        )
        if self.intrinsic_window is not None:
            self.intrinsic_window.update_capture_available(enabled and self._is_open)
        self.live_button.setText("Stop live view" if self._is_live else "Start live view")
        self._update_profile_buttons()
        self.production_profile_combo.setEnabled(enabled and self._is_open)
        settled = not self._tuning and not self._pending_tunes
        self.production_save_button.setEnabled(enabled and self._is_open and settled)
        self.production_save_as_button.setEnabled(enabled and self._is_open and settled)
        self.planar_profile_button.setEnabled(enabled and self._is_open)

    def _profile_store(self):
        from .camera_profiles import ProfileStore
        return ProfileStore(self.camera_name.lower(), (self._opened_device or {}).get('sn', ''))

    def _refresh_profiles(self, selected=None):
        selected = selected or self.profile_combo.currentText()
        self.profile_combo.clear()
        if not self._is_open:
            self.profile_info.setText('Open a camera to save/load profiles / 打开相机后保存或加载配置')
            return
        try:
            store = self._profile_store()
            names, errors = store.list_profiles()
            self.profile_combo.addItems(names)
            index = self.profile_combo.findText(selected)
            if index >= 0:
                self.profile_combo.setCurrentIndex(index)
            text = 'Profiles / 配置目录: '+str(store.directory)
            if errors:
                text += '\nUnreadable profile(s) / 无法读取的配置:\n'+'\n'.join(errors)
            self.profile_info.setText(text)
            self.profile_info.setToolTip(text)
        except Exception as exc:
            self.profile_info.setText(str(exc))
        self._update_profile_buttons()

    def _update_profile_buttons(self, *_):
        if not hasattr(self, 'profile_info'):
            return
        ready = self._is_open and not self._busy and not self._closing and self._profile_pending is None
        ready = ready and bool((self._opened_device or {}).get('sn'))
        selected = self.profile_combo.currentIndex() >= 0
        self.profile_combo.setEnabled(ready)
        self.profile_load_button.setEnabled(ready and selected)
        self.profile_save_button.setEnabled(ready and selected)
        self.profile_save_as_button.setEnabled(ready)

    def _production_store(self):
        from .production_profiles import ProductionProfileStore
        return ProductionProfileStore()

    def _preferred_production_profile(self):
        """Resolve launch, visible and remembered names against real profiles.

        The preview CLI historically defaults ``--profile`` to ``mycat``, a
        camera-only exposure profile. It must not mask a saved production
        recipe such as ``H89A`` merely because both concepts share the word
        "profile".
        """
        names = {self.production_profile_combo.itemText(i)
                 for i in range(self.production_profile_combo.count())}
        for candidate in (
                self.startup_profile,
                self.production_profile_combo.currentText(),
                self._settings.value('production/last_profile', '', type=str)):
            if candidate and candidate in names:
                return candidate
        return next(iter(names)) if len(names) == 1 else ''

    def _refresh_production_profiles(self, selected=None):
        """Refresh the one profile selector without activating during rebuild."""
        if not hasattr(self, 'production_profile_combo'):
            return
        selected = (selected or self.production_profile_combo.currentText() or
                    self._settings.value('production/last_profile', '', type=str))
        combo = self.production_profile_combo
        combo.blockSignals(True)
        combo.clear()
        try:
            names, errors = self._production_store().list_profiles()
            combo.addItems(names)
            # A single installed recipe is unambiguous, so make a fresh
            # workstation ready without requiring an operator to re-select
            # its only production profile after every launch. With multiple
            # recipes, require the remembered or an explicit operator choice.
            if not selected and len(names) == 1:
                selected = names[0]
            if selected:
                index = combo.findText(selected)
                combo.setCurrentIndex(index if index >= 0 else -1)
            else:
                # A visually selected first row would imply activation even
                # though refresh deliberately blocks its change signal.
                combo.setCurrentIndex(-1)
            if self._is_open:
                root = self._production_store().root
                status = f'Profiles stored together under {root}'
            else:
                status = 'Open the camera to load or save a production profile'
            if errors:
                status += '\nProfiles needing repair: ' + '; '.join(errors)
            self.production_profile_info.setText(status)
            self.production_profile_info.setToolTip(status)
        except Exception as exc:
            self.production_profile_info.setText(f'Cannot list production profiles: {exc}')
        finally:
            combo.blockSignals(False)
        self._update_controls()

    def _activate_production_profile(self, index):
        """Selecting a named profile validates and loads its complete bundle."""
        if index < 0 or not self._is_open or self._busy or self._tuning or self._pending_tunes:
            return
        name = self.production_profile_combo.itemText(index)
        if not name or name == self._active_production_profile:
            return
        try:
            data = self._production_store().load(name)
            expected = {'backend': self.camera_name.lower(),
                        'serial': (self._opened_device or {}).get('sn', '')}
            if data['camera'] != expected:
                raise ValueError('This production profile belongs to a different camera backend or serial number')
            # Validate static vision assets before asking the SDK to change
            # exposure, flips, or resolution. A malformed CAD/SIFT/anchor file
            # must never leave a good live camera in a half-applied profile.
            from .cad import load_board
            from .registration import SIFTReference
            from .probe_registration import _probe_features
            import json
            paths = {key: self._production_store().asset_path(name, key) for key in data['assets']}
            board = load_board(paths['cad'], data['board_layer'])
            if 'sift' in paths:
                SIFTReference.load(paths['sift'], board)
            if 'anchors' in paths:
                _probe_features(board, json.loads(paths['anchors'].read_text(encoding='utf-8')))
            from .silkscreen import load_profile_recipe
            load_profile_recipe(self._production_store(), name, data, board)
            if 'planar' in paths:
                planar = json.loads(paths['planar'].read_text(encoding='utf-8'))
                if planar.get('schema') != 3 or planar.get('method') != 'opencv-12pose-xy-yaw-undistorted':
                    raise ValueError('Bundled planar camera-to-workpiece calibration has an unsupported format')
            self._production_load_pending = name
            self._submit('production_profile_load', data)
        except Exception as exc:
            self._production_load_pending = ''
            self.production_profile_info.setText(f'Profile not loaded: {exc}')
            self._message(f'Production profile rejected: {exc}')

    @Slot(object)
    def _production_profile_loaded(self, data):
        """Install every profile asset after camera settings passed readback."""
        from .registration import SIFTReference
        import json
        store = self._production_store()
        name = data['name']
        paths = {key: store.asset_path(name, key) for key in data['assets']}
        try:
            # Load the CAD first because both anchor identities and SIFT data
            # are validated against its exact geometric features.
            self._set_pcb_cad(paths['cad'], data['board_layer'])
            self._set_pcb_intrinsics(str(paths['intrinsics']))
            reference = SIFTReference.load(paths['sift'], self._pcb_board) if 'sift' in paths else None
            recipe = json.loads(paths['anchors'].read_text()) if 'anchors' in paths else None
            from .probe_registration import _probe_features
            if recipe is not None:
                _probe_features(self._pcb_board, recipe)
            from .silkscreen import load_profile_recipe
            self._pcb_primary_registration = load_profile_recipe(store, name, data, self._pcb_board)
            planar = None
            if 'planar' in paths:
                with paths['planar'].open(encoding='utf-8') as stream:
                    planar = json.load(stream)
                if planar.get('schema') != 3 or planar.get('method') != 'opencv-12pose-xy-yaw-undistorted':
                    raise ValueError('Bundled planar camera-to-workpiece calibration has an unsupported format')
            self._pcb_sift_reference = reference
            self._pcb_sift_path = str(paths['sift']) if 'sift' in paths else ''
            self._pcb_anchor_recipe = recipe
            from .shared_calibration import selected_path
            if selected_path() is None:
                self._planar_profile_path = str(paths['planar']) if 'planar' in paths else ''
                self._planar_profile_data = planar
            self._refresh_shared_planar()
            self._profile_assets = {key: str(path) for key, path in paths.items()}
            self._active_production_profile = name
            self._startup_stage = None
            self._settings.setValue('production/last_profile', name)
            self.pcb_sift_info.setText(f'Secondary reference: {len(reference.points)} features' if reference is not None else 'Secondary reference not taught')
            self.production_profile_info.setText(
                f'{name} loaded · CAD: {paths["cad"].name} · layer: {data["board_layer"]} · ' +
                ('CPU OCR first-stage fiducials ready' if self._pcb_primary_registration else 'Select silkscreen fiducials to enable first-stage evaluation') +
                ' · planar calibration is shared across products / 平面标定全局共用'
            )
            self._start_live_after_profile = not self._is_live
            self._update_controls()
            self._message(f'Production profile loaded and verified: {name}')
        except Exception as exc:
            self._active_production_profile = ''
            self._pcb_anchor_recipe = None
            self._start_live_after_profile = not self._is_live
            self.production_profile_info.setText(f'Profile assets failed validation: {exc}')
            self._message(f'Production profile asset error: {exc}')

    def _choose_planar_profile(self):
        # Compatibility entry point: selection now happens in the shared
        # calibration editor, not through a per-product attachment dialog.
        self.open_planar_mapping()

    def _save_production_profile_as(self):
        dialog = QInputDialog(self)
        dialog.setWindowTitle('Save production profile / 保存生产配置')
        dialog.setLabelText('Production profile name / 生产配置名称')
        dialog.setInputMode(QInputDialog.TextInput)
        dialog.setStyleSheet('QDialog, QLabel { background: #252d38; color: #edf1f7; }'
                             'QLineEdit { background: #151d27; color: #edf1f7; padding: 6px; }'
                             'QPushButton { background: #34485b; color: #edf1f7; padding: 6px; }')
        if dialog.exec() == QInputDialog.Accepted:
            self._save_production_profile(dialog.textValue(), overwrite=False)

    def _save_production_profile(self, name=None, *, overwrite=True):
        if name is None:
            name = self.production_profile_combo.currentText()
            if not name:
                self._save_production_profile_as()
                return
        try:
            import tempfile
            if not self._is_open or not self._native_frame_size:
                raise ValueError('Open the camera before saving a production profile')
            if self._busy or self._tuning or self._pending_tunes:
                raise ValueError('Wait for camera tuning and SDK readback to finish before saving')
            if self._pcb_board is None or self._pcb_intrinsics is None:
                raise ValueError('Load the matching PCB CAD and camera intrinsics first')
            if self._pcb_primary_registration is None and (self._pcb_sift_reference is None or self._pcb_anchor_recipe is None):
                raise ValueError('Select and test silkscreen fiducials before saving the production profile')
            sources = {
                'cad': self._pcb_dxf_path,
                'intrinsics': self._pcb_intrinsics.path,
                # Preserve an older bundle's asset without copying the shared
                # station calibration into new product profiles.
                'planar': self._profile_assets.get('planar'),
                'sift': self._pcb_sift_path or None,
            }
            with tempfile.TemporaryDirectory(prefix='pcb-production-profile-') as temporary:
                if not sources['sift'] and self._pcb_sift_reference is not None:
                    sift_temp = Path(temporary) / 'sift-reference.npz'
                    self._pcb_sift_reference.save(sift_temp)
                    sources['sift'] = sift_temp
                identity = {'backend': self.camera_name.lower(),
                            'serial': (self._opened_device or {}).get('sn', '')}
                data = self._production_store().save(
                    name, identity, self._capabilities, self._native_frame_size,
                    self.pcb_layer_combo.currentText(), sources, self._pcb_anchor_recipe,
                    overwrite=overwrite, primary_registration=self._pcb_primary_registration,
                    backtracking=(self._production_store().load(self._active_production_profile).get('backtracking')
                                  if self._active_production_profile else None))
            self._active_production_profile = data['name']
            self._settings.setValue('production/last_profile', data['name'])
            self._refresh_production_profiles(data['name'])
            self._profile_assets = {key: str(self._production_store().asset_path(data['name'], key))
                                    for key in data['assets']}
            self._pcb_sift_path = self._profile_assets.get('sift','')
            self.production_profile_info.setText(f'{data["name"]} saved with camera settings and {len(data["assets"])} bundled assets')
            self._message(f'Production profile saved: {data["name"]}')
            return True
        except Exception as exc:
            self.production_profile_info.setText(f'Production profile not saved: {exc}')
            self._message(f'Production profile save failed: {exc}')
            return False

    def _save_profile_as(self):
        dialog = QInputDialog(self)
        dialog.setWindowTitle('Save camera profile / 保存相机配置')
        dialog.setLabelText('Profile name / 配置名称')
        dialog.setInputMode(QInputDialog.TextInput)
        dialog.setTextEchoMode(QLineEdit.Normal)
        dialog.setStyleSheet('QDialog, QLabel { background: #252d38; color: #edf1f7; }'
                            'QLineEdit { background: #151d27; color: #edf1f7; padding: 6px; }'
                            'QPushButton { background: #34485b; color: #edf1f7; padding: 6px; }')
        if dialog.exec() == QInputDialog.Accepted:
            self._start_profile_operation('profile_save', dialog.textValue(), overwrite=False)

    def _save_profile(self):
        self._start_profile_operation('profile_save', self.profile_combo.currentText(), overwrite=True)

    def _load_profile(self):
        self._start_profile_operation('profile_load', self.profile_combo.currentText())

    def _start_profile_operation(self, command, name, *, overwrite=False):
        if self._closing or self._busy or not self._is_open or self._profile_pending is not None:
            return
        try:
            from .camera_profiles import profile_name
            store = self._profile_store()
            name = profile_name(name)
            self._profile_pending = (command, dict(store.identity, name=name, overwrite=overwrite))
            if command == 'profile_load':
                # Load replaces pending edits. Any already-running write is
                # allowed to finish first, then the profile wins.
                self._pending_tunes.clear()
            self._tune_timer.stop()
            self._update_controls()
            self.status.setText('Waiting for camera tuning before profile operation… / 等待相机参数写入后处理配置…')
            self._advance_profile_operation()
        except Exception as exc:
            self._profile_pending = None
            self._update_controls()
            self._message(f'Camera profile failed / 配置操作失败: {exc}')

    def _advance_profile_operation(self):
        if self._profile_pending is None or self._closing or self._busy or self._tuning:
            return
        if not self._is_open:
            self._profile_pending = None
            self._update_controls()
            self._message('Camera profile cancelled: camera closed / 配置操作取消：相机已关闭')
            return
        if self._pending_tunes:
            self._flush_tuning()
            return
        command, value = self._profile_pending
        self._profile_pending = None
        self._submit(command, value)

    def _profile_finished(self, result):
        if self._closing:
            return
        self._refresh_profiles(result['name'])
        self.profile_info.setText(f'{result["name"]}\n{result["path"]}')
        self.profile_info.setToolTip(result['path'])

    @Slot(object)
    def _set_parameters(self, values):
        self._capabilities = values
        self._active_resolution_id = values.get('resolution_id')
        self._active_resolution_label = next(
            (p['label'] for p in values.get('resolutions', []) if p['id'] == self._active_resolution_id),
            'current/custom mode')
        self.resolution_combo.clear()
        for preset in values.get("resolutions", []):
            self.resolution_combo.addItem(preset["label"], preset["id"])
        self.resolution_combo.setCurrentIndex(self.resolution_combo.findData(values.get("resolution_id")))
        self.resolution_combo.setEnabled(bool(values.get("resolutions")))
        geometry = values.get('acquisition_geometry') or {}
        width = geometry.get('iWidth', geometry.get('Width'))
        height = geometry.get('iHeight', geometry.get('Height'))
        if width and height:
            self._native_frame_size = (int(width), int(height))
        self._update_resolution_info()
        self.manual_exposure_button.setEnabled(values.get("auto_exposure") is not None and values.get("exposure") is not None)
        for key in self.float_controls:
            node = values.get(key)
            control = self.parameter_sliders[key]
            control.setEnabled(node is not None)
            tooltip = 'Unsupported by this camera / 此相机不支持' if node is None else 'Drag to tune live; type an exact value / 拖动实时调节，或输入精确值'
            if node is not None and self.camera_name == 'MindVision' and key in ('gamma', 'contrast'):
                tooltip += '; native SDK scale, 100 neutral / SDK原生刻度，100为中性'
            control.setToolTip(tooltip)
            if node is not None:
                control.set_range(node["min"], node["max"])
                control.set_value(node["value"])
        for key, check in (("auto_exposure", self.auto_exposure),
                           ("reverse_x", self.reverse_x), ("reverse_y", self.reverse_y)):
            check.setEnabled(values.get(key) is not None)
            check.blockSignals(True)
            check.setChecked(bool(values.get(key)))
            check.blockSignals(False)
        self._update_exposure_enabled()

    def _resolution_selection_changed(self, *_):
        self._update_resolution_info()

    def _update_resolution_info(self, frame_size=None):
        current = ' × '.join(map(str, self._native_frame_size)) if self._native_frame_size else 'unknown'
        selected_id = self.resolution_combo.currentData()
        pending = self._is_open and selected_id is not None and selected_id != self._active_resolution_id
        if pending:
            selected = self.resolution_combo.currentText()
            action = f' · Selected / 已选择: {selected} — pending Apply / 待应用'
        elif self._active_resolution_label:
            action = f' · Active / 当前: {self._active_resolution_label}'
        else:
            action = ''
        self.resolution_info.setText(
            f'Camera output / 相机原始输出: {current} px{action}. '
            'The displayed preview is scaled to fit; after a mode change, compare native dimensions/FOV, not window size. '
            '预览会缩放适配窗口；分辨率切换后请比较原始尺寸和视野。')

    def _choose_manual_exposure(self):
        self.auto_exposure.setChecked(False)
        self._pending_tunes['auto_exposure'] = False
        self._tune_timer.start()
        self.float_controls["exposure"].setFocus()
        self.float_controls["exposure"].selectAll()
        self.status.setText("Manual exposure selected. Drag Exposure or type a value in µs. / 已选择手动曝光，拖动或输入微秒值。")

    def _update_exposure_enabled(self):
        self.parameter_sliders["exposure"].setEnabled(
            self._capabilities.get("exposure") is not None and not self.auto_exposure.isChecked()
        )

    def _auto_exposure_changed(self, checked):
        self._update_exposure_enabled()
        if self._is_open and not self._closing and self._capabilities.get('auto_exposure') is not None:
            self._pending_tunes['auto_exposure'] = checked
            if checked:
                self._pending_tunes.pop('exposure', None)
            self._tune_timer.start()

    def _queue_tuning(self, key, value):
        if self._closing or not self._is_open or self._capabilities.get(key) is None:
            return
        if key == 'exposure':
            if self.auto_exposure.isChecked():
                return
            self._pending_tunes['auto_exposure'] = False
        self._pending_tunes[key] = value
        # Coalesce fast mouse events without postponing every write until the
        # drag ends. Only one write/readback can be in flight at a time.
        if not self._tune_timer.isActive():
            self._tune_timer.start()

    def _flush_tuning(self):
        if self._closing or not self._is_open:
            self._pending_tunes.clear()
            return
        if self._busy or self._tuning or not self._pending_tunes:
            return
        values, self._pending_tunes = self._pending_tunes, {}
        self._tuning = True
        self._update_controls()
        self.worker.submit('tune', values)

    def _tuning_done(self, result):
        self._tuning = False
        self._update_controls()
        if self._closing:
            return
        parameters = result['parameters']
        if parameters is not None:
            # Save only the last SDK-confirmed camera values in a production
            # profile, not the first-open capability snapshot.
            self._capabilities = parameters
            if not result['error'] and self._active_production_profile:
                try:
                    self._production_store().update_camera_settings(
                        self._active_production_profile, parameters, self._native_frame_size)
                    self._message(f'Camera settings saved to production profile: {self._active_production_profile}')
                except Exception as exc:
                    self._message(f'Camera setting is live but production profile save failed: {exc}')
            # Never let an older SDK readback jump the handle back underneath
            # an ongoing drag or overwrite the next coalesced user edit.
            for key in result['requested']:
                if key not in self.parameter_sliders or key in self._pending_tunes or self._busy:
                    continue
                control = self.parameter_sliders[key]
                node = parameters.get(key)
                if node is not None and not control.slider.isSliderDown() and not control.spin.hasFocus():
                    control.set_value(node['value'])
        if result['error']:
            self._pending_tunes.clear()
            if self._profile_pending is not None:
                self._profile_pending = None
                self._update_controls()
                self._message('Profile operation cancelled: camera tuning failed / 配置操作取消：相机参数写入失败')
        elif self._profile_pending is not None:
            self._advance_profile_operation()
        elif self._pending_tunes:
            self._tune_timer.start()

    def _apply_parameters(self):
        values = {key: spin.value() for key, spin in self.float_controls.items()
                  if self._capabilities.get(key) is not None}
        for key, check in (("auto_exposure", self.auto_exposure),
                           ("reverse_x", self.reverse_x), ("reverse_y", self.reverse_y)):
            if self._capabilities.get(key) is not None:
                values[key] = check.isChecked()
        selected = self.resolution_combo.currentData()
        if selected is not None and selected != self._capabilities.get("resolution_id"):
            values["resolution_id"] = selected
        self._submit("apply", values)

    @Slot(object)
    def _show_preview(self, frame):
        if self._closing:
            return
        if self.backtracking_window is not None:
            frame = self.backtracking_window.render_preview(frame)
        # Keep the CAD overlay visible until the operator explicitly resumes
        # live video; otherwise the next 18 Hz camera frame would hide results.
        if self._pcb_overlay_frame is not None and self.backtracking_window is None:
            return
        if frame.ndim == 2:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        self._preview_image = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888).copy()
        self._paint_preview()

    def _paint_preview(self):
        if not self._preview_image.isNull():
            pixmap = QPixmap.fromImage(self._preview_image).scaled(
                self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            if self.crosshair.isChecked():
                # Paint on the display pixmap, never on image/snapshot pixels.
                painter = QPainter(pixmap)
                x, y = pixmap.width() // 2, pixmap.height() // 2
                for color, width in ((QColor("black"), 3), (QColor("#00ff70"), 1)):
                    painter.setPen(QPen(color, width))
                    painter.drawLine(x - 35, y, x + 35, y)
                    painter.drawLine(x, y - 35, x, y + 35)
                    painter.drawEllipse(x - 10, y - 10, 20, 20)
                painter.end()
            self.preview.setPixmap(pixmap)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "preview"):
            self._paint_preview()

    @Slot(object)
    def _deliver_snapshot(self, frame):
        if not self._closing:
            self.snapshot_ready.emit(frame.copy())

    @Slot()
    def _finish_close(self):
        # QThread.finished may be delivered just before Qt reports
        # isRunning()==False. Retrying on the GUI loop avoids closeEvent
        # ignoring the close a second time after the only finished signal.
        if self.worker.isRunning():
            QTimer.singleShot(25, self._finish_close)
            return
        self.close()

    def closeEvent(self, event):
        if self.silkscreen_window is not None:
            self.silkscreen_window.close()
            if self.silkscreen_window is not None:
                QTimer.singleShot(100, self.close)
                event.ignore()
                return
        if self.backtracking_window is not None:
            self.backtracking_window.close()
            if self.backtracking_window is not None:
                QTimer.singleShot(100, self.close)
                event.ignore()
                return
        self._tune_timer.stop()
        self._pending_tunes.clear()
        self._profile_pending = None
        if self._pcb_pose_job is not None and self._pcb_pose_job.isRunning():
            self._close_after_pose = True
            event.ignore()
            return
        if self._anchor_editor_image is not None:
            # The editor is a top-level child window and would otherwise stay
            # visible after the camera window begins its asynchronous shutdown.
            self._anchor_editor_image.close()
        if self.planar_window is not None:
            self.planar_window.close()
            self.planar_window = None
        if self.intrinsic_window is not None:
            self.intrinsic_window.close()
            if self.intrinsic_window is not None:
                # Detection/fitting must finish before its QThread/UI is freed.
                QTimer.singleShot(100, self.close)
                event.ignore()
                return
        if self.worker.isRunning():
            self._closing = True
            self.status.setText("Closing camera…")
            self._update_controls()
            self.worker.shutdown()
            event.ignore()
            return
        self.closed.emit()
        event.accept()
