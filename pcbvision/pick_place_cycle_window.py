"""Supervised pickup/transport/final-alignment cycle in Camera Preview.

The camera window owns live acquisition. Robot commands still pass through the
authenticated FR3 Studio loopback link, and the controller worker performs the
blended route's sequential IK preflight and MoveL corner blending.
"""
from __future__ import annotations

import threading
import time

from PySide6.QtCore import QThread, QTimer, Qt, Signal
from PySide6.QtWidgets import (QDialog, QDoubleSpinBox, QHBoxLayout, QLabel,
                               QMessageBox, QPushButton, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QCheckBox)

from .backtracking import (AlignmentRunner, load_context, build_placement_checkpoint,
                           validate_placement_checkpoint)
from .robot_link_client import RobotStudioLink


class CycleJob(QThread):
    capture_requested = Signal()
    progress = Signal(object)
    stage_changed = Signal(str)
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, context, mode, descent_mm, route, speed, parent=None,
                 transport_segment_limit_mm=100., placement_checkpoint=None):
        super().__init__(parent)
        self.context, self.mode = context, mode
        self.descent_mm, self.route, self.speed = descent_mm, route, speed
        self.transport_segment_limit_mm = transport_segment_limit_mm
        self.placement_checkpoint = placement_checkpoint
        self.cancel = threading.Event()
        self.frame_ready = threading.Event()
        self.frame = None
        self.frame_error = ''
        self.awaiting_frame = False

    def capture(self):
        self.frame = None
        self.frame_error = ''
        self.frame_ready.clear()
        self.awaiting_frame = True
        self.capture_requested.emit()
        deadline = time.monotonic()+15.
        try:
            while not self.frame_ready.wait(.05):
                if self.cancel.is_set():
                    raise ValueError('Pick/place cycle cancelled')
                if time.monotonic() > deadline:
                    raise ValueError('Camera capture timed out during pick/place cycle')
            if self.cancel.is_set():
                raise ValueError('Pick/place cycle cancelled')
            if self.frame_error:
                raise ValueError(self.frame_error)
            return self.frame
        finally:
            self.awaiting_frame = False

    def accept_frame(self, frame=None, error=''):
        if self.awaiting_frame:
            self.frame = None if frame is None else frame.copy()
            self.frame_error = error
            self.frame_ready.set()

    def run(self):
        link = RobotStudioLink()
        try:
            # Refuse an absent/stale endpoint before any orientation, descent
            # or ascent command, not after arriving at the last transit point.
            checkpoint = validate_placement_checkpoint(self.placement_checkpoint, self.context)
            runner = AlignmentRunner(self.context, link, self.capture,
                                     report=self.progress.emit, cancel=self.cancel,
                                     xy_tolerance=.2, yaw_tolerance=.3,
                                     stage_report=self.stage_changed.emit)
            if self.mode == 'pickup':
                self.run_stage('Plane alignment and return to vision pose', runner.align_and_return_to_vision)
                aligned = self.run_stage('Combined PCB alignment and nozzle offset',
                                         runner.align_and_apply_pickup_offset, self.context.get('pickup_offset'))
                descent = self.run_stage('Relative pickup descent', runner.move_relative_z, self.descent_mm)
                payload = dict(aligned=aligned, descent=descent,
                               status='touch position reached; operator must verify PCB retention')
            else:
                ascent = self.run_stage('Relative ascent to vision Z', runner.move_relative_z, -self.descent_mm)
                correction = runner.transport_to_fixture(
                    self.context.get('secondary_vision'), self.route, self.speed,
                    segment_limit_mm=self.transport_segment_limit_mm,
                    placement_checkpoint=checkpoint)
                payload = dict(ascent=ascent, correction=correction,
                               status='fixture approach reached; final descent is manual')
            self.succeeded.emit(payload)
        except Exception as exc:
            self.failed.emit(str(exc))

    def run_stage(self, label, operation, *args):
        """Expose motion boundaries and elapsed time without inserting waits."""
        self.stage_changed.emit(label + ': started')
        started = time.monotonic()
        result = operation(*args)
        self.stage_changed.emit(f'{label}: completed in {time.monotonic()-started:.2f} s')
        return result


class PickPlaceCycleWindow(QDialog):
    """Profile-scoped, operator-supervised cycle controls for a single PCB."""
    def __init__(self, camera):
        super().__init__(camera, Qt.Window)
        self.camera = camera
        self.job = None
        self.context = None
        self.placement_checkpoint = None
        self.pickup_ready = False
        self._closed_pending = False
        self.setWindowTitle('Supervised PCB pick/place cycle / 受监督 PCB 取放循环')
        self.setWindowModality(Qt.ApplicationModal)
        self.resize(780, 760)
        layout = QVBoxLayout(self)
        intro = QLabel(
            'Pickup stage: align TCP +Z, return to the saved vision pose, run 3 + 5 once, then descend by the taught relative workpiece-Z distance. Pause for manual confirmation that the PCB is held.\n'
            'Transport stage: ascend by the inverse relative distance, follow the controller-blended base-TCP route, apply one secondary fixture correction, then stop for manual final descent. No gripper I/O is issued.\n'
            '取料阶段先对齐 TCP +Z 并返回标定拍照位置，执行一次 3 + 5，再按示教的工件 Z 相对距离下降。操作员确认 PCB 已吸取后继续。运输阶段反向上升，执行控制器平滑基坐标路点，应用一次夹具二次校正，然后停止，由操作员手动完成最终下降。本流程不控制夹爪或真空。')
        intro.setWordWrap(True)
        layout.addWidget(intro)
        self.descent = QDoubleSpinBox()
        self.descent.setRange(-100., 100.)
        self.descent.setDecimals(2)
        self.descent.setSingleStep(.5)
        self.descent.setSuffix(' mm relative workpiece Z')
        self.descent.setToolTip('Signed difference: taught nozzle-touch workpiece Z minus saved vision snapshot Z. Runtime uses relative Z moves only.')
        self.capture_descent = QPushButton('Record current TCP as nozzle-touch Z / 记录当前 TCP 为吸嘴接触 Z')
        self.capture_descent.clicked.connect(self.record_descent)
        descent_row = QHBoxLayout()
        descent_row.addWidget(self.descent, 1)
        descent_row.addWidget(self.capture_descent)
        layout.addLayout(descent_row)
        self.speed = QDoubleSpinBox()
        self.speed.setRange(1., 100.)
        self.speed.setDecimals(0)
        self.speed.setValue(1.)
        self.speed.setSuffix(' % blended MoveL speed')
        layout.addWidget(self.speed)
        self.segment_limit = QDoubleSpinBox()
        self.segment_limit.setRange(1., 1000.)
        self.segment_limit.setDecimals(1)
        self.segment_limit.setValue(100.)
        self.segment_limit.setPrefix('Transport segment travel limit / 运输单段行程上限: ')
        self.segment_limit.setSuffix(' mm · profile')
        self.segment_limit.setToolTip('Maximum distance from current TCP to the first route point, between route points, and to the fixture endpoint. Saved in the production profile; separate from the return-to-vision limit.')
        layout.addWidget(self.segment_limit)
        route_help = QLabel('Base TCP transit waypoints → taught placement checkpoint (exact stop) → secondary fixture correction. Each segment must fit the transport limit above. / 基坐标中转路点 → 示教放置检查点（精确停止）→ 夹具二次校正。')
        route_help.setWordWrap(True)
        layout.addWidget(route_help)
        self.routes = QTableWidget(0, 6)
        self.routes.setHorizontalHeaderLabels(['Base X mm', 'Base Y mm', 'Base Z mm', 'RX °', 'RY °', 'RZ °'])
        self.routes.horizontalHeader().setStretchLastSection(True)
        self.routes.setMaximumHeight(230)
        layout.addWidget(self.routes)
        self.destination = QLabel('Placement checkpoint: not taught / 放置检查点：未示教')
        self.destination.setWordWrap(True)
        layout.addWidget(self.destination)
        self.capture_checkpoint = QPushButton('Record current TCP as placement checkpoint / 记录当前 TCP 为放置检查点')
        self.capture_checkpoint.setToolTip('Jog to the desired approach pose above the fixture, then record. Saves full base XYZ/RX/RY/RZ in this production profile. After stopping here, the existing secondary correction holds this Z and targets the saved fixture baseline XY/yaw. Final descent remains manual.')
        self.capture_checkpoint.clicked.connect(self.record_checkpoint)
        layout.addWidget(self.capture_checkpoint)
        route_buttons = QHBoxLayout()
        self.add_route = QPushButton('Add current TCP waypoint / 添加当前 TCP 路点')
        self.remove_route = QPushButton('Remove selected / 删除选中')
        self.add_route.clicked.connect(self.capture_waypoint)
        self.remove_route.clicked.connect(self.remove_waypoint)
        route_buttons.addWidget(self.add_route)
        route_buttons.addWidget(self.remove_route)
        layout.addLayout(route_buttons)
        self.review = QCheckBox('I reviewed the route, blend path, pickup touch and fixture clearance / 已检查路点、接触位置和夹具间隙')
        layout.addWidget(self.review)
        buttons = QHBoxLayout()
        self.start_pickup = QPushButton('1 Start pickup stage / 开始取料阶段')
        self.continue_transport = QPushButton('2 PCB held: ascend, transport and correct / 已吸取 PCB：上升、运输并校正')
        self.cancel = QPushButton('Cancel / 停止')
        self.continue_transport.setEnabled(False)
        self.cancel.setEnabled(False)
        self.start_pickup.clicked.connect(self.run_pickup)
        self.continue_transport.clicked.connect(self.run_transport)
        self.cancel.clicked.connect(self.cancel_job)
        buttons.addWidget(self.start_pickup)
        buttons.addWidget(self.continue_transport)
        buttons.addWidget(self.cancel)
        layout.addLayout(buttons)
        self.status = QLabel('Select a production profile with saved pickup template, nozzle target and destination fixture baseline. / 请选择已保存取料模板、吸嘴目标和夹具基准的生产配置。')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self._load_profile_settings()
        self.descent.valueChanged.connect(self.save_settings)
        self.descent.valueChanged.connect(self.refresh_controls)
        self.speed.valueChanged.connect(self.save_settings)
        self.segment_limit.valueChanged.connect(self.save_settings)
        self.segment_limit.valueChanged.connect(lambda _value: self.review.setChecked(False))
        self.routes.itemChanged.connect(self.save_settings)
        self.routes.itemSelectionChanged.connect(self.refresh_controls)
        self.review.toggled.connect(self.refresh_controls)
        self.camera.snapshot_ready.connect(self.accept_frame)
        self.camera.worker.message.connect(self.camera_message)
        self.setStyleSheet('QDialog {background:#252d38;color:#edf1f7} QLabel,QCheckBox {color:#edf1f7} QDoubleSpinBox,QTableWidget {background:#151d27;color:#edf1f7} QPushButton {background:#34485b;color:#edf1f7;padding:8px} QPushButton:disabled {color:#82909d;background:#263441}')

    def _profile_name(self):
        return getattr(self.camera, '_active_production_profile', '')

    def _load_profile_settings(self):
        name = self._profile_name()
        if not name:
            return
        try:
            store = self.camera._production_store()
            settings = store.pick_place_cycle_settings(name)
            self.placement_checkpoint = settings.get('placement_checkpoint')
            self.speed.setValue(settings['speed_percent'])
            self.segment_limit.setValue(settings.get('transport_segment_limit_mm', 100.))
            if settings['pickup_descent_mm'] is not None:
                self.descent.setValue(settings['pickup_descent_mm'])
            self.routes.blockSignals(True)
            for pose in settings['route_poses_base']:
                row = self.routes.rowCount()
                self.routes.insertRow(row)
                for column, value in enumerate(pose):
                    self.routes.setItem(row, column, QTableWidgetItem(f'{value:.4f}'))
            self.routes.blockSignals(False)
            self._refresh_context()
        except Exception as exc:
            self.status.setText(f'Could not load cycle profile: {exc}')

    def _refresh_context(self):
        if not self._profile_name():
            self.context = None
            self.refresh_controls()
            return
        try:
            context = load_context(self.camera._production_store(), self._profile_name(),
                                   self.camera._camera_intrinsic_identity(), self.camera._capabilities)
            self.context = context
            self.show_checkpoint()
            self.status.setText(f"Active production profile: {context['name']}. Pickup template, nozzle target and destination fixture baseline are checked before motion.")
        except Exception as exc:
            self.context = None
            self.status.setText(f'Production profile is not motion-ready: {exc}')
        self.refresh_controls()

    def refresh_controls(self):
        available = bool(self.context and self.context.get('template') and
                         self.context.get('pickup_offset') and self.context.get('secondary_vision'))
        calibrated = abs(self.descent.value()) >= .05
        try:
            validate_placement_checkpoint(self.placement_checkpoint, self.context or {})
        except (ValueError, KeyError):
            available = False
        idle = self.job is None
        self.start_pickup.setEnabled(available and calibrated and self.review.isChecked() and idle and not self.pickup_ready)
        self.continue_transport.setEnabled(available and self.pickup_ready and self.review.isChecked() and idle)
        self.capture_descent.setEnabled(idle and bool(self.context and self.context.get('template')))
        self.capture_checkpoint.setEnabled(idle and bool(self.context and self.context.get('template')))
        self.add_route.setEnabled(idle and bool(self.context))
        self.remove_route.setEnabled(idle and self.routes.currentRow() >= 0)
        for widget in (self.descent, self.speed, self.segment_limit, self.routes, self.review):
            widget.setEnabled(idle)

    def save_settings(self, *_args):
        name = self._profile_name()
        if not name:
            return
        poses = []
        try:
            for row in range(self.routes.rowCount()):
                pose = [float(self.routes.item(row, column).text()) for column in range(6)]
                poses.append(pose)
            settings = {'pickup_descent_mm': self.descent.value() if abs(self.descent.value()) >= .05 else None,
                        'speed_percent': self.speed.value(), 'route_poses_base': poses,
                        'transport_segment_limit_mm': self.segment_limit.value(),
                        'placement_checkpoint': self.placement_checkpoint}
            self.camera._production_store().save_pick_place_cycle_settings(name, settings)
            return True
        except Exception as exc:
            self.status.setText(f'Cycle profile save failed: {exc}')
            return False

    def show_checkpoint(self):
        if not self.placement_checkpoint:
            self.destination.setText('Placement checkpoint: not taught. Jog above the fixture and record current TCP before starting. / 请点动至夹具上方并记录放置检查点。')
            return
        try:
            checkpoint = validate_placement_checkpoint(self.placement_checkpoint, self.context)
            pose, xyz = checkpoint['tcp_base'], checkpoint['plane_xyz']
            self.destination.setText(
                'Placement checkpoint / 放置检查点: base XYZ=[' + ', '.join(f'{v:.3f}' for v in pose[:3]) +
                '] mm; RX/RY/RZ=[' + ', '.join(f'{v:.3f}' for v in pose[3:]) +
                ']°; workpiece XYZ=[' + ', '.join(f'{v:.3f}' for v in xyz) + '] mm.\n'
                'Exact stop here, then run Secondary fixture correction using its existing baseline; hold checkpoint Z. Final descent is manual.')
        except (ValueError, KeyError) as exc:
            self.destination.setText(str(exc))

    def record_checkpoint(self):
        if self.job is not None:
            return
        try:
            if not self.context or not self.context.get('template'):
                raise ValueError('Save the primary PCB template first')
            checkpoint = build_placement_checkpoint(self.context, RobotStudioLink().state())
            previous = self.placement_checkpoint
            self.placement_checkpoint = checkpoint
            if not self.save_settings():
                self.placement_checkpoint = previous
                raise ValueError(self.status.text())
            self.review.setChecked(False)
            self.show_checkpoint()
            self.refresh_controls()
            self.status.setText('Placement checkpoint saved to current production profile. Review the last waypoint → checkpoint segment and fixture clearance before starting.')
            self.camera._message(self.status.text() + ' ' + self.destination.text())
        except Exception as exc:
            QMessageBox.warning(self, 'Placement checkpoint calibration failed', str(exc))

    def record_descent(self):
        try:
            if not self.context or not self.context.get('template'):
                raise ValueError('Save the primary PCB template first')
            state = RobotStudioLink().state()
            if not state.get('motion_ready'):
                raise ValueError('Enable reviewed Cartesian motion in FR3 Studio before recording nozzle-touch Z')
            if state.get('plane_signature') != self.context['planar']['plane_signature']:
                raise ValueError('Select the same workpiece plane used by this PCB calibration')
            vision_z = float(self.context['template']['capture_xyz'][2])
            touch_z = float(state['plane_xyz'][2])
            delta = touch_z-vision_z
            if not .05 <= abs(delta) <= 100.:
                raise ValueError(f'Recorded relative descent {delta:+.3f} mm is outside 0.05–100 mm')
            self.descent.setValue(delta)
            self.status.setText(f'Recorded relative pickup descent ΔZ={delta:+.3f} mm (touch {touch_z:.3f}, vision {vision_z:.3f}). Saved to the active production profile.')
        except Exception as exc:
            QMessageBox.warning(self, 'Pickup Z calibration failed', str(exc))

    def capture_waypoint(self):
        try:
            state = RobotStudioLink().state()
            if not state.get('motion_ready'):
                raise ValueError('Enable reviewed Cartesian motion in FR3 Studio before capturing a route waypoint')
            if state.get('plane_signature') != self.context['planar']['plane_signature']:
                raise ValueError('Select the calibrated workpiece plane before capturing route waypoints')
            pose = state['tcp']
            if len(pose) != 6:
                raise ValueError('FR3 Studio did not publish a complete base TCP pose')
            row = self.routes.rowCount()
            self.routes.insertRow(row)
            for column, value in enumerate(pose):
                self.routes.setItem(row, column, QTableWidgetItem(f'{float(value):.4f}'))
            self.save_settings()
            self.refresh_controls()
        except Exception as exc:
            QMessageBox.warning(self, 'Waypoint capture failed', str(exc))

    def remove_waypoint(self):
        row = self.routes.currentRow()
        if row >= 0:
            self.routes.removeRow(row)
            self.save_settings()
            self.refresh_controls()

    def _get_context(self):
        if (not self.camera._is_open or self.camera._busy or self.camera._tuning or
                self.camera._pending_tunes or not self._profile_name()):
            raise ValueError('Keep the camera open and activate a production profile before starting the cycle')
        context = load_context(self.camera._production_store(), self._profile_name(),
                               self.camera._camera_intrinsic_identity(), self.camera._capabilities)
        if not context.get('pickup_offset') or not context.get('secondary_vision'):
            raise ValueError('Teach both the pickup nozzle target and destination fixture baseline first')
        if not context.get('template'):
            raise ValueError('Save the primary PCB vision template first')
        store_settings = self.camera._production_store().pick_place_cycle_settings(self._profile_name())
        if store_settings['pickup_descent_mm'] is None:
            raise ValueError('Record the nozzle-touch Z relative to the saved vision pose first')
        validate_placement_checkpoint(store_settings.get('placement_checkpoint'), context)
        return context, store_settings

    def run_pickup(self):
        if self.job is not None:
            return
        if QMessageBox.question(self, 'Review supervised pickup',
                'The robot will align TCP +Z to the taught plane orientation, return to the calibrated vision pose, run the one-shot 3 + 5 pickup alignment and descend by the saved relative workpiece-Z distance. It will then pause. No vacuum/gripper I/O is sent. Check the nozzle and direct path. Continue?',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        try:
            context, settings = self._get_context()
            self._start_job(context, 'pickup', settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Cycle cannot start', str(exc))

    def run_transport(self):
        if self.job is not None:
            return
        answer = QMessageBox.question(self, 'Confirm PCB retention',
                'Confirm that the PCB is securely held by the nozzle. The robot will ascend, follow the reviewed blended route to the taught placement checkpoint (including its Z and orientation), stop, and apply the existing secondary fixture correction at that Z. Manually jog down to complete placement. Continue?\n\n' + self.destination.text(),
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        try:
            context, settings = self._get_context()
            self._start_job(context, 'transport', settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Transport cannot start', str(exc))

    def _start_job(self, context, mode, settings):
        if mode == 'transport':
            # Once ascent starts, a failed or cancelled route must not be
            # restartable as though the robot were still at pickup touch Z.
            self.pickup_ready = False
        route = settings['route_poses_base']
        job = CycleJob(context, mode, settings['pickup_descent_mm'], route,
                       settings['speed_percent'], self,
                       transport_segment_limit_mm=settings.get('transport_segment_limit_mm', 100.),
                       placement_checkpoint=settings.get('placement_checkpoint'))
        self.job = job
        self.refresh_controls()
        job.capture_requested.connect(self.capture)
        job.progress.connect(self.progress)
        job.stage_changed.connect(self.stage_changed)
        job.succeeded.connect(self.success)
        job.failed.connect(self.failure)
        job.finished.connect(self.finished_job)
        self.start_pickup.setEnabled(False)
        self.continue_transport.setEnabled(False)
        self.capture_descent.setEnabled(False)
        self.add_route.setEnabled(False)
        self.remove_route.setEnabled(False)
        self.cancel.setEnabled(True)
        self.status.setText('Cycle running: '+('TCP alignment → vision pose → pickup alignment → relative descent…' if mode == 'pickup' else 'Relative ascent → blended transport → secondary fixture correction…'))
        self.job.start()

    def capture(self):
        if self.job is None or self.job.cancel.is_set():
            return
        try:
            self.camera.capture_snapshot()
        except Exception as exc:
            self.job.accept_frame(error=str(exc))

    def accept_frame(self, frame):
        if self.job:
            self.job.accept_frame(frame)

    def camera_message(self, message):
        if self.job and message.startswith(('Snapshot failed:', 'Live view failed:')):
            self.job.accept_frame(error=message)

    def stage_changed(self, message):
        text = 'Pick/place cycle: ' + message
        self.status.setText(text)
        self.camera._message(text)

    def progress(self, payload):
        result = payload['result']
        text = (f"Cycle vision measurement: center error {payload['center_error_mm']:.3f} mm, "
                f"yaw error {payload['angle_error_deg']:.3f}°, observed center="
                f"({result['center_px'][0]:.1f}, {result['center_px'][1]:.1f}) px, "
                f"observed yaw={result['angle_deg']:.3f}°; {payload.get('label', 'vision correction')}")
        self.status.setText(text)
        self.camera._message(text)

    def success(self, payload):
        if self.job is None or self.job.cancel.is_set():
            return
        if self.job.mode == 'pickup':
            self.pickup_ready = True
            self.status.setText('Pickup touch pose reached. Confirm the PCB is retained manually, then click “2 PCB held: ascend, transport and correct”. No vacuum signal was sent.')
        else:
            self.pickup_ready = False
            self.status.setText('Transport and secondary correction completed at the fixture approach. Final descent is manual; no release signal or final image check was sent.')
        self.camera._message(self.status.text())
        self.refresh_controls()

    def failure(self, message):
        self.status.setText('Pick/place cycle stopped: '+message)
        self.camera._message(self.status.text())
        self.refresh_controls()

    def finished_job(self):
        job = self.job
        self.job = None
        if job:
            job.deleteLater()
        self.cancel.setEnabled(False)
        self.refresh_controls()
        if self._closed_pending:
            QTimer.singleShot(0, self.close)

    def cancel_job(self):
        if self.job:
            self.job.cancel.set()
            self.status.setText('Cancel requested; no further cycle motion will be sent.')

    def reject(self):
        if self.job:
            self._closed_pending = True
            self.cancel_job()
            return
        self.disconnect_camera()
        super().reject()

    def disconnect_camera(self):
        try:
            self.camera.snapshot_ready.disconnect(self.accept_frame)
        except (RuntimeError, TypeError):
            pass
        try:
            self.camera.worker.message.disconnect(self.camera_message)
        except (RuntimeError, TypeError):
            pass

    def closeEvent(self, event):
        if self.job:
            self._closed_pending = True
            self.cancel_job()
            event.ignore()
            return
        self.disconnect_camera()
        super().closeEvent(event)
