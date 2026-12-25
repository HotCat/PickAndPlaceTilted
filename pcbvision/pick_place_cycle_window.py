"""Supervised pickup/transport/final-alignment cycle in Camera Preview.

The camera window owns live acquisition. Robot commands still pass through the
authenticated FR3 Studio loopback link, and the controller worker performs the
blended route's sequential IK preflight and MoveL corner blending.
"""
from __future__ import annotations

import uuid
import threading
import time

from PySide6.QtCore import QThread, QTimer, Qt, Signal
from PySide6.QtWidgets import (QDialog, QDoubleSpinBox, QHBoxLayout, QLabel,
                               QMessageBox, QPushButton, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QCheckBox, QScrollArea, QWidget, QGroupBox)

from .backtracking import (AlignmentRunner, load_context, build_placement_checkpoint,
                           validate_placement_checkpoint)
from .robot_link_client import RobotStudioLink


class LuaStatusJob(QThread):
    """Read the local bridge off the UI thread; never connect to the robot SDK."""
    received = Signal(object)

    def run(self):
        try:
            self.received.emit(RobotStudioLink().state())
        except Exception as exc:
            self.received.emit(dict(lua_preload_error='FR3 Studio link unavailable: ' + str(exc)))


class CycleJob(QThread):
    capture_requested = Signal()
    progress = Signal(object)
    stage_changed = Signal(str)
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, context, mode, descent_mm, route, speed, parent=None,
                 transport_segment_limit_mm=100., placement_checkpoint=None, execution_mode='client', lua_config=None, production_owner=None):
        super().__init__(parent)
        self.context, self.mode = context, mode
        self.descent_mm, self.route, self.speed = descent_mm, route, speed
        self.transport_segment_limit_mm = transport_segment_limit_mm
        self.placement_checkpoint = placement_checkpoint
        self.execution_mode, self.lua_config = execution_mode, lua_config
        self.production_owner = production_owner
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
        started = time.monotonic()
        try:
            if self.execution_mode == 'lua':
                from .resident_cycle import ResidentCycleRunner
                runner = ResidentCycleRunner(self.context, link, self.capture, owner=self.production_owner, report=self.progress.emit,
                    cancel=self.cancel, stage_report=self.stage_changed.emit)
                result = runner.run_cycle(self.mode, self.lua_config, self.descent_mm, self.route,
                    self.speed, self.transport_segment_limit_mm, self.placement_checkpoint)
                self.succeeded.emit(result)
                return
            if self.mode not in ('pickup', 'transport', 'combined'):
                raise ValueError('Unknown pick/place cycle mode')
            # Refuse an absent/stale endpoint before any orientation, descent
            # or ascent command, not after arriving at the last transit point.
            checkpoint = validate_placement_checkpoint(self.placement_checkpoint, self.context)
            runner = AlignmentRunner(self.context, link, self.capture,
                                     report=self.progress.emit, cancel=self.cancel,
                                     xy_tolerance=.2, yaw_tolerance=.3,
                                     stage_report=self.stage_changed.emit)
            payload = {}
            if self.mode == 'combined':
                self.stage_changed.emit('Combined pickup + transport: started; no retention pause or programmed dwell')
            if self.mode in ('pickup', 'combined'):
                self.run_stage('Plane alignment and return to vision pose', runner.align_and_return_to_vision)
                aligned = self.run_stage('Combined PCB alignment and nozzle offset',
                                         runner.align_and_apply_pickup_offset, self.context.get('pickup_offset'))
                descent = self.run_stage('Relative pickup descent', runner.move_relative_z, self.descent_mm)
                payload.update(aligned=aligned, descent=descent,
                               status='touch position reached; operator must verify PCB retention')
            if self.mode in ('transport', 'combined'):
                # The continuous mode uses the same confirmed endpoints and
                # stop/cancel checks, but never emits intermediate success or
                # waits for the two-stage UI's manual retention confirmation.
                ascent = self.run_stage('Relative ascent to vision Z', runner.move_relative_z, -self.descent_mm)
                correction = self.run_stage('Transport and secondary correction', runner.transport_to_fixture,
                    self.context.get('secondary_vision'), self.route, self.speed,
                    segment_limit_mm=self.transport_segment_limit_mm,
                    placement_checkpoint=checkpoint)
                payload.update(ascent=ascent, correction=correction,
                               status='fixture approach reached; final descent is manual')
            payload['elapsed_seconds'] = time.monotonic()-started
            if self.mode == 'combined':
                self.stage_changed.emit(f'Combined pickup + transport: completed in {payload["elapsed_seconds"]:.2f} s total')
            self.succeeded.emit(payload)
        except Exception as exc:
            if self.mode == 'combined':
                self.stage_changed.emit(f'Combined pickup + transport: stopped after {time.monotonic()-started:.2f} s')
            self.failed.emit(str(exc))

    def run_stage(self, label, operation, *args, **kwargs):
        """Expose motion boundaries and elapsed time without inserting waits."""
        if self.cancel.is_set():
            raise ValueError('Pick/place cycle cancelled')
        self.stage_changed.emit(label + ': started')
        started = time.monotonic()
        result = operation(*args, **kwargs)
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
        self.production_owner = uuid.uuid4().hex
        self.production_lease = None
        self._lua_status = None
        self._lua_status_job = None
        self.setWindowTitle('Supervised PCB pick/place cycle / 受监督 PCB 取放循环')
        self.setWindowModality(Qt.ApplicationModal)
        self.resize(960, 850)
        outer = QVBoxLayout(self)
        scroll = QScrollArea(); scroll.setWidgetResizable(True)
        content = QWidget(); layout = QVBoxLayout(content)
        scroll.setWidget(content); outer.addWidget(scroll)
        intro = QLabel(
            'Pickup stage: align TCP +Z, return to the saved vision pose, run 3 + 5 once, then descend by the taught relative workpiece-Z distance. Pause for manual confirmation that the PCB is held.\n'
            'Transport stage: ascend by the inverse relative distance, follow the controller-blended base-TCP route, apply one secondary fixture correction, then stop for manual final descent. Client debug mode sends no gripper I/O; Lua mode uses the configured vacuum output and confirmation input.\n'
            '取料阶段先对齐 TCP +Z 并返回标定拍照位置，执行一次 3 + 5，再按示教的工件 Z 相对距离下降。操作员确认 PCB 已吸取后继续。运输阶段反向上升，执行控制器平滑基坐标路点，应用一次夹具二次校正，然后停止，由操作员手动完成最终下降。Lua 模式按配置控制真空并等待确认，客户端调试模式不控制真空。')
        intro.setWordWrap(True)
        layout.addWidget(intro)
        from .controller_cycle_controls import ControllerCycleControls
        self.controller = ControllerCycleControls()
        mode_row = QHBoxLayout()
        mode_row.addWidget(QLabel('Execution mode'))
        mode_row.addWidget(self.controller.mode, 1)
        layout.addLayout(mode_row)
        self.lua_availability = QLabel()
        self.lua_availability.setWordWrap(True)
        layout.addWidget(self.lua_availability)
        group = QGroupBox('Lua network / vacuum configuration (expand)')
        group.setCheckable(True); group.setChecked(False)
        QVBoxLayout(group).addWidget(self.controller)
        self.controller.setVisible(False)
        group.toggled.connect(self.controller.setVisible)
        layout.addWidget(group)
        self.controller.preload.clicked.connect(self.preload_lua)
        self.descent = QDoubleSpinBox()
        self.descent.setRange(-100., 100.)
        self.descent.setDecimals(2)
        self.descent.setSingleStep(.5)
        self.descent.setSuffix(' mm relative workpiece Z')
        self.descent.setToolTip('Signed difference: taught nozzle-touch workpiece Z minus saved vision snapshot Z. Runtime uses relative Z moves only.')
        self.capture_descent = QPushButton('Record current TCP as nozzle-touch Z / 记录当前 TCP 为吸嘴接触 Z')
        self.capture_descent.clicked.connect(self.record_descent)
        descent_row = QVBoxLayout()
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
        self.continue_transport = QPushButton('2 PCB held: ascend, transport and correct\n已吸取 PCB：上升、运输并校正')
        self.cancel = QPushButton('Cancel / 停止')
        self.continue_transport.setEnabled(False)
        self.cancel.setEnabled(False)
        self.start_pickup.clicked.connect(self.run_pickup)
        self.continue_transport.clicked.connect(self.run_transport)
        self.cancel.clicked.connect(self.cancel_job)
        buttons.addWidget(self.start_pickup)
        buttons.addWidget(self.continue_transport)
        buttons.addWidget(self.cancel)
        outer.addLayout(buttons)
        self.start_combined = QPushButton('1 + 2 Run continuous cycle (latency test) / 连续取料与运输（耗时测试）')
        self.start_combined.setToolTip('Runs both stages without the manual PCB-held pause. Lua mode uses the configured vacuum output, confirmation and dwell; client debug mode requires external retention. Stops after secondary correction; final descent remains manual. Total time excludes the initial confirmation dialog.')
        self.start_combined.clicked.connect(self.run_combined)
        outer.addWidget(self.start_combined)
        self.start_full = QPushButton('Full cycle: 1 + 2 → seat → release → retract / 完整循环：放置、释放并抬升')
        self.start_full.clicked.connect(self.run_full)
        outer.addWidget(self.start_full)
        self.end_production = QPushButton('End production → Manual mode / 结束生产并返回手动模式')
        self.end_production.clicked.connect(self.finish_production)
        outer.addWidget(self.end_production)
        self.status = QLabel('Select a production profile with saved pickup template, nozzle target and destination fixture baseline. / 请选择已保存取料模板、吸嘴目标和夹具基准的生产配置。')
        self.status.setWordWrap(True)
        outer.addWidget(self.status)
        self._load_profile_settings()
        self.controller.changed.connect(self.controller_changed)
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
        self._camera_signals_connected = True
        self.lua_status_timer = QTimer(self)
        self.lua_status_timer.setInterval(1500)
        self.lua_status_timer.timeout.connect(self.request_lua_status)
        self.lua_status_timer.start()
        self.setStyleSheet('QWidget {background:#252d38;color:#edf1f7} QLabel,QCheckBox,QGroupBox {color:#edf1f7} QDoubleSpinBox,QSpinBox,QLineEdit,QComboBox,QTableWidget {background:#151d27;color:#edf1f7} QPushButton {background:#34485b;color:#edf1f7;padding:8px} QPushButton:disabled {color:#82909d;background:#263441}')

    def _profile_name(self):
        return getattr(self.camera, '_active_production_profile', '')

    def _load_profile_settings(self):
        name = self._profile_name()
        if not name:
            return
        try:
            store = self.camera._production_store()
            settings = store.pick_place_cycle_settings(name)
            self.controller.load(settings)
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

    def request_lua_status(self):
        if (self._closed_pending or self.job or self._lua_status_job or
                self.controller.mode.currentData() != 'lua'):
            return
        status_job = LuaStatusJob(self)
        self._lua_status_job = status_job
        status_job.received.connect(self.lua_status_received)
        status_job.finished.connect(self.lua_status_finished)
        status_job.start()

    def lua_status_received(self, state):
        if self.job or self._closed_pending:
            return
        self._lua_status = state
        self.refresh_controls()

    def lua_status_finished(self):
        job, self._lua_status_job = self._lua_status_job, None
        if job:
            job.deleteLater()
        if self._closed_pending and not self.job:
            QTimer.singleShot(0, self.close)

    def lua_block_reason(self):
        if self.controller.mode.currentData() != 'lua':
            return None
        from .controller_settings import cycle_block_reason
        try:
            reason = cycle_block_reason(self._lua_status, self.controller.config())
            if reason:return reason
            runtime=(self._lua_status or {}).get('lua_runtime') or {}
            if runtime.get('protocol')!=3:return 'Preload the persistent production program and current route.'
            from .resident_cycle import route_recipe,recipe_id
            poses=[[float(self.routes.item(row,col).text()) for col in range(6)] for row in range(self.routes.rowCount())]
            if not self.placement_checkpoint:return 'Teach the placement checkpoint before preload.'
            if runtime.get('recipe_id')!=recipe_id(route_recipe(poses,self.speed.value(),self.segment_limit.value(),self.placement_checkpoint)):
                return 'Route/checkpoint/speed changed: preload the current production route.'
            r=(self._lua_status or {}).get('production') or {}
            if r and r.get('owner')!=self.production_owner:return 'Production is owned by another camera window.'
            return None
        except ValueError as exc:
            return str(exc)

    def refresh_controls(self):
        available = bool(self.context and self.context.get('template') and
                         self.context.get('pickup_offset') and self.context.get('secondary_vision'))
        lua_reason = self.lua_block_reason()
        self.lua_availability.setVisible(self.controller.mode.currentData() == 'lua')
        self.lua_availability.setText(('Lua unavailable: ' + lua_reason) if lua_reason else 'Lua preload verified for this session and configuration.')
        for button in (self.start_pickup, self.start_combined, self.continue_transport):
            button.setToolTip(lua_reason or '')
        available = available and lua_reason is None
        calibrated = abs(self.descent.value()) >= .05
        try:
            validate_placement_checkpoint(self.placement_checkpoint, self.context or {})
        except (ValueError, KeyError):
            available = False
        idle = self.job is None
        resident = bool((self._lua_status or {}).get('production'))
        editable = idle and not resident
        self.end_production.setEnabled(idle and resident)
        self.cancel.setEnabled(not idle or resident)
        self.controller.setEnabled(editable)
        self.controller.mode.setEnabled(editable)
        self.controller.preload.setEnabled(editable and bool(self.context))
        self.start_pickup.setEnabled(available and calibrated and self.review.isChecked() and idle and not self.pickup_ready)
        self.start_combined.setEnabled(self.start_pickup.isEnabled())
        full_reason = self.full_cycle_block_reason()
        self.start_full.setEnabled(self.start_combined.isEnabled() and full_reason is None)
        self.start_full.setToolTip(full_reason or 'Includes final descent to taught fixture Z, vacuum OFF, and vertical retract at corrected XY/yaw. Uses fixture teaching speed. No automatic repeat.')
        self.continue_transport.setEnabled(available and self.pickup_ready and self.review.isChecked() and idle)
        self.capture_descent.setEnabled(editable and bool(self.context and self.context.get('template')))
        self.capture_checkpoint.setEnabled(editable and bool(self.context and self.context.get('template')))
        self.add_route.setEnabled(editable and bool(self.context))
        self.remove_route.setEnabled(editable and self.routes.currentRow() >= 0)
        for widget in (self.descent, self.speed, self.segment_limit, self.routes, self.review):
            widget.setEnabled(editable)

    def full_cycle_block_reason(self):
        try:
            if self.controller.mode.currentData() != 'lua':
                return 'Full placement requires Controller Lua mode with configured vacuum output.'
            from .controller_cycle import placement_settings
            placement_settings(self.context or {}, self.controller.config(), self.placement_checkpoint)
            if not ((self._lua_status or {}).get('lua_runtime') or {}).get('vacuum_release'):
                return 'Preload updated production Lua + route for vacuum release.'
            return None
        except (ValueError, KeyError, TypeError) as exc:
            return str(exc)

    def save_settings(self, *_args):
        name = self._profile_name()
        if not name:
            return
        poses = []
        try:
            for row in range(self.routes.rowCount()):
                pose = [float(self.routes.item(row, column).text()) for column in range(6)]
                poses.append(pose)
            settings = {'execution_mode': self.controller.mode.currentData(),
                        'lua': self.controller.config(), 'pickup_descent_mm': self.descent.value() if abs(self.descent.value()) >= .05 else None,
                        'speed_percent': self.speed.value(), 'route_poses_base': poses,
                        'transport_segment_limit_mm': self.segment_limit.value(),
                        'placement_checkpoint': self.placement_checkpoint}
            self.camera._production_store().save_pick_place_cycle_settings(name, settings)
            self.refresh_controls()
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
        if self.controller.mode.currentData() == 'lua':
            # Recheck at action time; cached UI status is only a convenience.
            self._lua_status = RobotStudioLink().state()
            reason = self.lua_block_reason()
            if reason:
                self.refresh_controls()
                raise ValueError(reason)
        if (not self.camera._is_open or self.camera._busy or self.camera._tuning or
                self.camera._pending_tunes or not self._profile_name()):
            raise ValueError('Keep the camera open and activate a production profile before starting the cycle')
        context = load_context(self.camera._production_store(), self._profile_name(),
                               self.camera._camera_intrinsic_identity(), self.camera._capabilities)
        if not context.get('pickup_offset') or not context.get('secondary_vision'):
            raise ValueError('Teach both the pickup nozzle target and destination fixture baseline first')
        if not context.get('template'):
            raise ValueError('Save the primary PCB vision template first')
        if not self.save_settings():
            raise ValueError(self.status.text())
        store_settings = self.camera._production_store().pick_place_cycle_settings(self._profile_name())
        if store_settings['pickup_descent_mm'] is None:
            raise ValueError('Record the nozzle-touch Z relative to the saved vision pose first')
        validate_placement_checkpoint(store_settings.get('placement_checkpoint'), context)
        return context, store_settings

    def controller_changed(self):
        self.review.setChecked(False)
        self.save_settings()
        self.refresh_controls()

    def preload_lua(self):
        if self.job is not None or not self.context:
            return
        if QMessageBox.question(self, 'Preload controller Lua',
                'Upload/load the receiver, enable the persistent controller 20004 disconnect-stop at 500 ms, switch to Auto for an empty no-motion/no-I/O probe, then restore Manual? Configure WebUI Socket first. No cycle starts automatically.',
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        try:
            validate_placement_checkpoint(self.placement_checkpoint,self.context)
            if not self.save_settings():raise ValueError(self.status.text())
            settings=self.camera._production_store().pick_place_cycle_settings(self._profile_name())
            self._start_job(self.context,'preload',settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Lua preload failed', str(exc))

    def execution_notice(self):
        if self.controller.mode.currentData() != 'lua':
            return 'Client DEBUG mode: no vacuum/gripper I/O. Arrange retention externally; continuous mode lifts immediately.'
        cfg = self.controller.config()['vacuum']
        return ('Controller LUA mode: one program stays in Auto across vision and button waits. End production returns to Manual for jogging. Vacuum output is ' +
                ('enabled' if cfg['enabled'] else 'DISABLED (supervised testing only)' if cfg['ignore_confirmation'] else 'DISABLED (cycle will refuse)') +
                '; confirmation is ' + ('BYPASSED' if cfg['ignore_confirmation'] else 'required') +
                f"; pickup dwell {cfg['dwell_ms']} ms. Final descent/release remain manual.")

    def run_pickup(self):
        if self.job is not None:
            return
        if QMessageBox.question(self, 'Review supervised pickup',
                'The robot will align TCP +Z to the taught plane orientation, return to the calibrated vision pose, run the one-shot 3 + 5 pickup alignment and descend by the saved relative workpiece-Z distance. It will then pause. Check the nozzle and direct path. Continue?\n\n' + self.execution_notice(),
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
                'Confirm that the PCB is securely held by the nozzle. The robot will ascend, follow the reviewed blended route to the taught placement checkpoint (including its Z and orientation), stop, and apply the existing secondary fixture correction at that Z. Manually jog down to complete placement. Continue?\n\n' + self.execution_notice() + '\n\n' + self.destination.text(),
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        try:
            context, settings = self._get_context()
            self._start_job(context, 'transport', settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Transport cannot start', str(exc))

    def run_combined(self):
        if self.job is not None or self.pickup_ready or not self.review.isChecked():
            return
        answer = QMessageBox.question(self, 'Review continuous latency test',
                'Run pickup alignment → relative descent → ascent → reviewed route → placement checkpoint → secondary correction, without the manual “PCB held” pause? Lua mode uses the configured confirmation and dwell.\n\n'
                'Vacuum behavior follows the selected execution mode below. Final descent remains manual.\n\n'
                'The launcher log will show stage durations and total elapsed time, excluding this confirmation.\n\n' + self.execution_notice() + '\n\n' + self.destination.text(),
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        try:
            context, settings = self._get_context()
            self._start_job(context, 'combined', settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Continuous cycle cannot start', str(exc))

    def run_full(self):
        if self.job is not None or self.pickup_ready or not self.review.isChecked():
            return
        try:
            context, settings = self._get_context()
            if settings.get('execution_mode') != 'lua':
                raise ValueError('Full placement requires Controller Lua sequencing')
            from .controller_cycle import placement_settings
            placement = placement_settings(context, settings['lua'], settings['placement_checkpoint'])
            if not ((self._lua_status or {}).get('lua_runtime') or {}).get('vacuum_release'):
                raise ValueError('Preload updated production Lua + route for vacuum release')
            io = settings['lua']['vacuum']
            prompt = ('Run the continuous pickup/transport/secondary correction, then complete placement?\n\n'
                      f"Descend to seated workpiece Z {placement['seated_z_mm']:.3f} mm.\n"
                      f"Release {'control box' if io['output_bank']==0 else 'tool'} DO {io['output_channel']} "
                      f"with logical value {1-io['active_level']}.\n"
                      f"Retract vertically to checkpoint Z {placement['checkpoint_z_mm']:.3f} mm.\n"
                      f"Placement/retraction speed: {placement['speed_percent']:g}%.\n\n"
                      'Corrected XY/yaw is preserved. Verify the fixture is empty and both vertical paths are clear. '
                      'Release is the inverse of the configured vacuum ON level; no separate blow-off output, '
                      'release sensor check or release dwell is added. Vacuum OFF is commanded only after seated arrival. '
                      'There is no automatic repeat. Cancellation does not change the output.\n\n'
                      '完整循环包含最终下降、关闭真空和抬升。请确认夹具为空、放置高度与路径正确。')
            if QMessageBox.question(self, 'Review full placement cycle / 确认完整放置循环', prompt,
                                    QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                return
            self._start_job(context, 'full', settings)
        except Exception as exc:
            QMessageBox.warning(self, 'Full placement cannot start', str(exc))

    def finish_production(self):
        if self.job is not None:return
        settings=self.camera._production_store().pick_place_cycle_settings(self._profile_name())
        self._start_job(self.context,'end',settings)

    def _start_job(self, context, mode, settings):
        if settings.get('execution_mode')=='lua' and self.production_lease is not None:
            state=RobotStudioLink().state()
            if self.production_lease.token is not None and self.production_lease.token!=state['token']:
                self.production_lease.close();self.production_lease=None
        if settings.get('execution_mode')=='lua' and self.production_lease is None:
            from .resident_cycle import ProductionLease
            self.production_lease=ProductionLease(self.production_owner)
        if mode in ('transport', 'combined', 'full'):
            # Once ascent starts, a failed or cancelled route must not be
            # restartable as though the robot were still at pickup touch Z.
            self.pickup_ready = False
        route = settings['route_poses_base']
        job = CycleJob(context, mode, settings['pickup_descent_mm'], route,
                       settings['speed_percent'], self,
                       transport_segment_limit_mm=settings.get('transport_segment_limit_mm', 100.),
                       placement_checkpoint=settings.get('placement_checkpoint'),
                       execution_mode=settings.get('execution_mode', 'client'), lua_config=settings.get('lua'),production_owner=self.production_owner)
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
        description = ('Pickup → transport → secondary correction → seat → release → retract…' if mode == 'full' else 'Upload → empty no-motion/no-I/O compatibility probe → Manual mode' if mode == 'preload' else 'Pickup → vacuum handling → ascent → transport → secondary correction (continuous latency test)…'
                       if mode == 'combined' else 'TCP alignment → vision pose → pickup alignment → relative descent…'
                       if mode == 'pickup' else 'Relative ascent → blended transport → secondary fixture correction…')
        self.status.setText(('Lua preload running: ' if mode == 'preload' else 'Cycle running: ') + description)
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
        if self.job.mode == 'preload':
            runtime = payload.get('lua_runtime') or {}
            text = ('Production Lua + '+str(runtime.get('cached_route_points',0))+' fixed route points verified: '
                    if runtime.get('protocol')==3 else 'Lua compatibility probe passed: ') + ' / '.join(runtime.get('versions', []))
            self.controller.runtime.setText(text)
            self.status.setText(text)
        elif self.job.mode == 'end':
            self.pickup_ready=False
            self.status.setText('Production ended; Manual mode restored. Jogging is available. Vacuum output was not changed.')
            self._lua_status=payload
        elif self.job.mode == 'full':
            self.pickup_ready = False
            placement = payload['placement']
            self.status.setText(f"Full cycle completed in {payload['elapsed_seconds']:.2f} s. "
                f"Vacuum OFF commanded at seated Z {placement['seated_z_mm']:.3f} mm; "
                f"retracted to checkpoint Z {placement['checkpoint_z_mm']:.3f} mm at corrected XY/yaw. "
                'Physical release is not sensor-verified. Lua remains active; End production → Manual mode before jogging.')
        elif self.job.mode == 'pickup':
            self.pickup_ready = True
            output_enabled = self.job.execution_mode == 'lua' and self.job.lua_config['vacuum']['enabled']
            self.status.setText('Pickup touch pose reached. Confirm the PCB is retained manually, then click “2 PCB held: ascend, transport and correct”. ' + ('Configured vacuum output was sent; confirmation '+('bypassed.' if self.job.lua_config['vacuum']['ignore_confirmation'] else 'verified.') if output_enabled else 'No vacuum signal was sent.'))
        else:
            self.pickup_ready = False
            timing = (f'Continuous cycle completed in {payload["elapsed_seconds"]:.2f} s total. '
                      if self.job.mode == 'combined' else '')
            self.status.setText(timing + 'Transport and secondary correction completed at the fixture approach. In Lua mode, click End production → Manual mode before final manual descent. No release signal or final image check was sent.')
        if self.job.execution_mode=='lua':
            try:self._lua_status=RobotStudioLink().state()
            except Exception:pass
        self.camera._message(self.status.text())
        self.refresh_controls()

    def failure(self, message):
        self.pickup_ready = False
        if self.job and self.job.execution_mode == 'lua':
            try:self._lua_status = RobotStudioLink().state()
            except Exception:pass
        if self.job and self.job.mode == 'preload':
            self.controller.runtime.setText('Lua compatibility check did not pass: ' + message)
            self._lua_status = dict(lua_preload_error=message)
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
        else:
            try:
                link=RobotStudioLink();state=link.state()
                if (state.get('production') or {}).get('owner')==self.production_owner:
                    link.stop()
                    self._lua_status=None
                    self.pickup_ready=False
                    self.status.setText('Production stopped. Reconnect and preload before restarting.')
                    self.refresh_controls()
            except Exception as exc:self.status.setText('Production stop failed: '+str(exc))

    def reject(self):
        if self.job or self._lua_status_job:
            self._closed_pending = True
            self.cancel_job()
            return
        self.disconnect_camera()
        super().reject()

    def disconnect_camera(self):
        if self.production_lease:
            self.production_lease.close();self.production_lease=None
        self.lua_status_timer.stop()
        if not getattr(self, '_camera_signals_connected', False):
            return
        self._camera_signals_connected = False
        try:
            self.camera.snapshot_ready.disconnect(self.accept_frame)
        except (RuntimeError, TypeError):
            pass
        try:
            self.camera.worker.message.disconnect(self.camera_message)
        except (RuntimeError, TypeError):
            pass

    def closeEvent(self, event):
        if self.job or self._lua_status_job:
            self._closed_pending = True
            self.cancel_job()
            event.ignore()
            return
        self.disconnect_camera()
        super().closeEvent(event)
