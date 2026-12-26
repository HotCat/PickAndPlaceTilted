"""Small supervised stress-test UI; calibration remains in the existing tools."""
import threading
import time
import uuid
import os
from pathlib import Path

import cv2
from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtGui import QImage, QPixmap, QShortcut, QKeySequence
from PySide6.QtWidgets import (QWidget, QLabel, QPushButton, QComboBox, QVBoxLayout,
                               QHBoxLayout, QPlainTextEdit, QSizePolicy)

from .camera_window import CameraWorker
from .production_profiles import ProductionProfileStore
from .robot_link_client import RobotStudioLink
from .resident_cycle import ProductionLease
from .stress_cycle import StressCycleRunner


class StressJob(QThread):
    progress = Signal(str)
    capture_requested = Signal(str)
    succeeded = Signal(object)
    failed = Signal(object)

    def __init__(self, operation, *, context=None, owner=None, profile=None, identity=None, parameters=None):
        super().__init__()
        self.operation, self.context, self.owner = operation, context, owner
        self.profile, self.identity, self.parameters = profile, identity, parameters
        self.cancel = threading.Event()
        self.frame_ready = threading.Event()
        self.capture_id = None
        self.frame = None
        self.frame_error = ''
        self.frame_metadata = None

    def capture(self):
        self.frame_ready.clear()
        self.frame = None
        self.frame_error = ''
        self.frame_metadata = None
        self.capture_id = uuid.uuid4().hex
        self.capture_requested.emit(self.capture_id)
        deadline = time.monotonic()+15.
        try:
            while not self.frame_ready.wait(.05):
                if self.cancel.is_set():
                    raise ValueError('Stress test cancelled')
                if time.monotonic() > deadline:
                    raise ValueError('Fresh camera capture timed out')
            if self.cancel.is_set():
                raise ValueError('Stress test cancelled')
            if self.frame_error:
                raise ValueError(self.frame_error)
            return self.frame
        finally:
            self.capture_id = None

    def accept_frame(self, capture_id, frame=None, error='', metadata=None):
        # A late exposure from a cancelled attempt must not satisfy a new one.
        if capture_id == self.capture_id and self.capture_id is not None:
            self.frame = frame.copy() if frame is not None else None
            self.frame_error = error
            self.frame_metadata = metadata
            self.frame_ready.set()

    def report(self, measurement):
        diagnostics = measurement.get('diagnostics') or {}
        suffix = (f" · SIFT inliers={diagnostics['sift_inliers']}/{diagnostics['sift_matches']}"
                  if 'sift_inliers' in diagnostics and 'sift_matches' in diagnostics else '')
        if 'sift_search_mode' in diagnostics:
            suffix += (f" · {diagnostics['sift_search_mode']}"
                       f" · search={diagnostics['sift_search_size']} px"
                       f" · SIFT={diagnostics['sift_ms']:.1f} ms")
        self.progress.emit(f"{measurement.get('label', 'Vision')}: center error "
                           f"{measurement['center_error_mm']:.4f} mm, yaw error "
                           f"{measurement['angle_error_deg']:.4f}°{suffix}")

    def run(self):
        runner = None
        try:
            if self.operation == 'context':
                from .backtracking import load_context, validate_pickup_offset, validate_secondary_baseline
                from .controller_cycle import placement_settings
                context = load_context(ProductionProfileStore(), self.profile, self.identity, self.parameters)
                validate_pickup_offset(context['pickup_offset'], context['template'])
                if context['pickup_offset']['fingerprint'] != context['fingerprint']:
                    raise ValueError('Saved nozzle offset does not match current production assets')
                validate_secondary_baseline(context['secondary_vision'], context)
                cycle = context['cycle_settings']
                placement_settings(context, cycle['lua'], cycle['placement_checkpoint'])
                if cycle['pickup_descent_mm'] is None:
                    raise ValueError('Teach pickup contact Z in Camera Preview before starting')
                self.succeeded.emit(context)
                return
            runner = StressCycleRunner(self.context, RobotStudioLink(), self.capture,
                owner=self.owner, cancel=self.cancel, stage_report=self.progress.emit, report=self.report)
            if self.operation == 'prepare':
                result = runner.prepare()
            elif self.operation == 'full':
                result = runner.full_cycle()
            elif self.operation == 'end':
                state = runner.link.state()
                production = state.get('production') or {}
                if production.get('owner') != self.owner:
                    raise ValueError('No production session owned by this window')
                runner.request('lua-end', production_id=production['id'])
                result = dict(message='Manual mode restored; vacuum unchanged')
            else:
                raise ValueError('Unknown stress-test operation')
            self.succeeded.emit(result)
        except Exception as exc:
            # Keep the actual rejected native exposure, not a later live frame
            # after return-home. Evidence failure cannot change recovery policy.
            if runner and runner.vision_stage in ('primary', 'secondary') and self.frame is not None:
                try:
                    from .vision_evidence import save_failure
                    path = save_failure(self.frame, dict(
                        profile=self.profile or self.context.get('name'), stage=runner.vision_stage,
                        error=str(exc), capture_metadata=self.frame_metadata,
                        fingerprint=self.context.get('fingerprint'),
                        secondary_fingerprint=self.context.get('secondary_fingerprint'),
                        recovered_home=runner.recovered_home))
                    self.progress.emit(f'Rejected vision frame and diagnostics saved: {path}')
                except Exception as diagnostic_error:
                    self.progress.emit(f'Could not save rejected vision evidence: {diagnostic_error}')
            self.failed.emit(dict(error=str(exc), recovered_home=bool(runner and runner.recovered_home),
                                  pcb_may_be_held=bool(runner and runner.pcb_may_be_held)))


class ProductionWindow(QWidget):
    def __init__(self, robot_options, *, profile='H89A', smoke=False):
        super().__init__()
        self.setWindowTitle('PCB Production Stress Test / PCB 连续循环测试')
        self.resize(1160, 820)
        self.robot_options, self.smoke = robot_options, smoke
        self.robot = self.camera = self.job = self.lease = None
        self.context = None
        self.owner = uuid.uuid4().hex
        self.parameters = {}
        self.data = None
        self.ready = self.held = self.initializing = self.closing = False
        self.manual = True
        self.successes = self.failures = 0
        self.camera_stage = None
        self.native_size = None
        self.last_frame = None
        self.last_preview = 0.
        self.session_log = None
        if not smoke:
            directory = Path(os.environ.get('XDG_STATE_HOME', Path.home()/'.local/state'))/'pickplace-workbench/production-stress'
            directory.mkdir(parents=True, exist_ok=True)
            self.session_log = (directory/f'{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}.log').open('a', encoding='utf-8')
        layout = QVBoxLayout(self)
        row = QHBoxLayout()
        row.addWidget(QLabel('Production profile'))
        self.profiles = QComboBox()
        names, errors = ProductionProfileStore().list_profiles()
        self.profiles.addItems(names)
        self.profiles.setCurrentIndex(self.profiles.findText(profile))
        row.addWidget(self.profiles, 1)
        self.counts = QLabel('Completed 0 · Failed 0')
        row.addWidget(self.counts)
        layout.addLayout(row)
        self.notice = QLabel('Supervised stress test · Startup moves the robot automatically. '
                            'Clear the cell; keep the physical stop accessible. Return follows carrying waypoints in reverse.')
        self.notice.setWordWrap(True)
        layout.addWidget(self.notice)
        self.preview = QLabel('Camera preview · H89A')
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setMinimumSize(640, 360)
        self.preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)
        self.preview.setStyleSheet('background:#111820;color:#a9b9c8;border:1px solid #354350')
        layout.addWidget(self.preview, 1)
        row = QHBoxLayout()
        self.initialize_button = QPushButton('Initialize / reconnect')
        self.run_button = QPushButton('Full cycle → return home')
        self.empty_button = QPushButton('PCB removed / nozzle empty')
        self.end_button = QPushButton('End → Manual')
        self.stop_button = QPushButton('STOP · Esc')
        self.stop_button.setStyleSheet('background:#ac293a;color:white;font-weight:bold')
        self.run_button.setStyleSheet('font-weight:bold;padding:12px')
        for button in (self.initialize_button, self.run_button, self.empty_button, self.end_button, self.stop_button):
            row.addWidget(button)
        layout.addLayout(row)
        self.status = QLabel('Not initialized')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.logs = QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(600)
        self.logs.setMaximumHeight(125)
        layout.addWidget(self.logs)
        self.initialize_button.clicked.connect(self.initialize)
        self.run_button.clicked.connect(lambda: self.start_job('full'))
        self.empty_button.clicked.connect(self.acknowledge_empty)
        self.end_button.clicked.connect(lambda: self.start_job('end'))
        self.stop_button.clicked.connect(lambda: self.stop(source='STOP button activation'))
        QShortcut(QKeySequence('Escape'), self,
                  activated=lambda: self.stop(source='Escape shortcut'))
        self.profiles.currentIndexChanged.connect(lambda: self.initialize())
        self.poll_timer = QTimer(self)
        self.poll_timer.setInterval(250)
        self.poll_timer.timeout.connect(self.refresh)
        self.poll_timer.start()
        self.startup_timer = QTimer(self)
        self.startup_timer.setSingleShot(True)
        self.startup_timer.timeout.connect(lambda: self.fail('Initialization timed out; inspect camera/controller logs'))
        if errors:
            self.log('; '.join(errors))
        if self.session_log:
            self.log(f'Session log: {self.session_log.name}')
        self.refresh()
        if not smoke:
            QTimer.singleShot(0, self.initialize)

    def log(self, message):
        line = f'{time.strftime("%H:%M:%S")}  {message}'
        self.logs.appendPlainText(line)
        print(line, flush=True)
        if self.session_log:
            self.session_log.write(line+'\n')
            self.session_log.flush()

    def stage(self, text):
        self.status.setText(text)
        self.log(text)

    def refresh(self):
        state = self.robot.robot_link_snapshot() if self.robot else {}
        production = (state.get('production') or {}) if getattr(self.robot, 'connected', True) else {}
        busy = self.job is not None or self.initializing or self.closing
        owned_ready = bool(production.get('owner') == self.owner and state.get('production_ready')
                           and state.get('cartesian_enabled') and state.get('axes_verified'))
        self.run_button.setEnabled(not busy and self.ready and not self.held and owned_ready
                                   and self.camera is not None and time.monotonic()-self.last_preview < 2.)
        self.initialize_button.setEnabled(not busy and not production)
        self.profiles.setEnabled(not busy and not production)
        self.end_button.setEnabled(not busy and owned_ready)
        self.empty_button.setEnabled(not busy and self.ready and self.held and owned_ready)
        self.counts.setText(f'Completed {self.successes} · Failed {self.failures}')

    def initialize(self):
        if self.smoke or self.job or self.initializing or self.closing:
            return
        if self.robot and (self.robot.client.busy or self.robot.connected and (self.robot.state or {}).get('production')):
            self.stage('End production before changing or reloading a profile')
            return
        try:
            self.ready = False
            self.data = ProductionProfileStore().load(self.profiles.currentText())
            self.context = None
            self.initializing = True
            self.startup_timer.start(120000)
            self.stage(f"Loading shared production profile {self.data['name']}")
            if self.camera:
                self.camera.shutdown()
                if not self.camera.wait(3000):
                    raise ValueError('Camera is still shutting down; wait before retrying')
                self.camera.deleteLater()
            if self.data['camera']['backend'] == 'mindvision':
                from .mindvision import MindVisionCamera
                factory = MindVisionCamera
            else:
                from .hikvision import HikvisionCamera
                factory = HikvisionCamera
            self.camera = CameraWorker(camera_factory=factory)
            self.camera.devices_found.connect(self.devices)
            self.camera.parameters_ready.connect(self.got_parameters)
            self.camera.production_profile_loaded.connect(self.profile_loaded)
            self.camera.preview_ready.connect(self.show_frame)
            self.camera.calibration_frame_ready.connect(self.got_capture)
            self.camera.command_done.connect(self.camera_done)
            self.camera.command_failed.connect(self.camera_failed)
            self.camera.message.connect(self.log)
            self.camera_stage = 'scan'
            self.camera.start()
            self.camera.submit('scan')
        except Exception as exc:
            self.fail(str(exc))
        self.refresh()

    def devices(self, devices):
        matches = [d for d in devices if d['sn'] == self.data['camera']['serial']]
        if len(matches) != 1:
            self.fail('The exact profile camera serial is not available; close Camera Preview and check the cable')
            return
        self.device = matches[0]

    def camera_done(self):
        if not self.initializing:
            return
        if self.camera_stage == 'scan' and hasattr(self, 'device'):
            self.camera_stage = 'open'
            self.camera.submit('open', self.device['dev_info'])
        elif self.camera_stage == 'open':
            self.camera_stage = 'profile'
            self.camera.submit('production_profile_load', self.data)

    def got_parameters(self, parameters):
        self.parameters = parameters

    def profile_loaded(self, data):
        if not self.initializing:
            return
        self.camera_stage = 'context'
        self.camera.submit('start')
        self.camera.submit('calibration_frame', {'stress_capture_id': 'initial-context'})

    def camera_failed(self, command, error):
        if self.job and self.job.capture_id:
            self.job.accept_frame(self.job.capture_id, error=error)
        elif self.initializing:
            self.fail(f'Camera {command}: {error}')

    def got_capture(self, payload):
        meta = payload['metadata']
        capture_id = meta.get('stress_capture_id')
        frame = payload['frame']
        self.parameters = meta['parameters']
        if capture_id == 'initial-context' and self.initializing and self.job is None:
            self.native_size = [frame.shape[1], frame.shape[0]]
            identity = dict(self.data['camera'], native_size=self.native_size,
                            resolution_id=self.parameters.get('resolution_id'),
                            reverse_x=bool(self.parameters.get('reverse_x', False)),
                            reverse_y=bool(self.parameters.get('reverse_y', False)))
            self.start_job('context', identity=identity, parameters=self.parameters)
        elif self.job and capture_id == self.job.capture_id:
            try:
                from .camera_profiles import ProfileStore
                ProfileStore(**self.data['camera']).verify_applied(self.data['camera_settings'], self.parameters,
                                                                  [frame.shape[1], frame.shape[0]])
                self.job.accept_frame(capture_id, frame, metadata=meta)
            except Exception as exc:
                self.job.accept_frame(capture_id, error=str(exc))

    def show_frame(self, frame):
        self.last_preview = time.monotonic()
        self.last_frame = frame
        rgb = cv2.cvtColor(frame, cv2.COLOR_GRAY2RGB if frame.ndim == 2 else cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888).copy()
        self.preview.setPixmap(QPixmap.fromImage(image).scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def start_job(self, operation, **kwargs):
        if self.job is not None or self.closing:
            return
        if operation == 'full' and not self.run_button.isEnabled():
            return
        if operation in ('prepare', 'full') and self.lease is None:
            self.lease = ProductionLease(self.owner)
        self.job = StressJob(operation, context=self.context, owner=self.owner,
                             profile=self.profiles.currentText(), **kwargs)
        self.job.progress.connect(self.stage)
        self.job.capture_requested.connect(lambda identity: self.camera.submit('calibration_frame', {'stress_capture_id': identity}))
        self.job.succeeded.connect(self.job_succeeded)
        self.job.failed.connect(self.job_failed)
        self.job.finished.connect(self.job_finished)
        self.next_action = None
        self.job.start()
        self.refresh()

    def job_succeeded(self, result):
        if self.closing or self.job.cancel.is_set():
            return
        operation = self.job.operation
        if operation == 'context':
            self.context = result
            self.next_action = self.initialize_robot
        elif operation == 'prepare':
            self.initializing = False
            self.startup_timer.stop()
            self.ready = True
            self.stage(result['message'])
        elif operation == 'full':
            self.successes += 1
            self.held = False
            self.stage(result['message'])
        elif operation == 'end':
            self.ready = False
            self.stage(result['message'])
            self.close_lease()

    def initialize_robot(self):
        if self.closing or not self.initializing:
            return
        try:
            if self.robot is None:
                from .production_robot import ProductionRobot
                self.robot = ProductionRobot(**self.robot_options)
                self.robot.progress.connect(self.log)
                self.robot.startup_failed.connect(self.fail)
                self.robot.ready.connect(lambda: self.start_job('prepare'))
            self.stage('Connecting robot → saved TCP → base workpiece 0 → plane-normal TCP alignment')
            self.robot.initialize(self.context)
        except Exception as exc:
            self.fail(str(exc))

    def job_failed(self, result):
        self.failures += 1
        self.initializing = False
        self.startup_timer.stop()
        self.ready = result['recovered_home']
        self.held = self.held or result['pcb_may_be_held']
        self.stage(result['error'])

    def job_finished(self):
        job, self.job = self.job, None
        job.deleteLater()
        action, self.next_action = self.next_action, None
        if self.closing:
            QTimer.singleShot(0, self.close)
        elif action:
            QTimer.singleShot(0, action)
        self.refresh()

    def acknowledge_empty(self):
        if self.empty_button.isEnabled():
            self.held = False
            self.stage('Operator confirmed nozzle empty and PCB cleared; ready for another cycle. Vacuum output unchanged.')
            self.refresh()

    def fail(self, message):
        self.initializing = self.ready = False
        self.startup_timer.stop()
        if self.job:
            self.job.cancel.set()
            if self.job.operation == 'full':
                self.held = True  # An interrupted batch may already hold a PCB.
            if self.robot and self.job.operation != 'context':
                self.robot.stop(reason='Stress-test initialization/camera failure')
        if self.robot and self.robot.initializing:
            self.robot.initializing = False
            self.robot.init_timeout.stop()
            self.robot.stop(reason='Stress-test initialization failed')
        self.stage(message)
        self.refresh()

    def stop(self, *, source='programmatic request'):
        self.initializing = self.ready = False
        self.startup_timer.stop()
        if self.job:
            self.job.cancel.set()
            if self.job.operation == 'full':
                self.held = True
        if self.robot:
            self.robot.initializing = False
            self.robot.init_timeout.stop()
            # Keep the stop immediate; identify its caller in the existing
            # reason log instead of conflating UI requests with controller faults.
            self.robot.stop(reason=f'Stress-test STOP ({source})')
        self.stage('STOP requested. No automatic home return. Inspect the cell before reinitializing; vacuum unchanged by this app.')
        self.refresh()

    def close_lease(self):
        if self.lease:
            # This GUI thread also owns Studio's local HTTP dispatcher. Do not
            # synchronously POST STOP back into the same thread (deadlock until
            # HTTP timeout). End already verified Manual, or robot.close below
            # invokes Studio's direct independent stop path.
            self.lease.done.set()
            self.lease = None

    def closeEvent(self, event):
        self.closing = True
        if self.job:
            self.stop(source='window close while job active')
            event.ignore()
            return
        self.poll_timer.stop()
        self.startup_timer.stop()
        self.close_lease()
        if self.robot:
            self.robot.close()
            self.robot.deleteLater()
            self.robot = None
        if self.camera:
            self.camera.shutdown()
            if not self.camera.wait(3000):
                self.stage('Waiting for camera SDK shutdown…')
                QTimer.singleShot(250, self.close)
                event.ignore()
                return
            self.camera.deleteLater()
            self.camera = None
        if self.session_log:
            self.session_log.close()
            self.session_log = None
        event.accept()
