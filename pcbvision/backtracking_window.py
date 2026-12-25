"""Teach and run bounded PCB backtracking using the saved production bundle."""
from __future__ import annotations

import threading
import time

from PySide6.QtCore import QThread, QTimer, Qt, Signal
from PySide6.QtWidgets import QCheckBox, QDialog, QLabel, QPushButton, QDoubleSpinBox, QVBoxLayout, QMessageBox, QGroupBox, QScrollArea, QWidget

from .backtracking import (AlignmentRunner, load_context,
                           yaw_pivot_pose, build_pickup_offset, template_identity,
                           validate_pickup_offset, validate_secondary_baseline)
from .robot_link_client import RobotStudioLink


class BacktrackingJob(QThread):
    capture_requested = Signal()
    progress = Signal(object)
    stage = Signal(str)
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, context, mode, vision_reference=None,
                 xy_tolerance=.2, yaw_tolerance=.3, parent=None):
        super().__init__(parent)
        self.context, self.mode, self.vision_reference = context, mode, vision_reference
        self.xy_tolerance, self.yaw_tolerance = xy_tolerance, yaw_tolerance
        self.cancel = threading.Event()
        self.frame_ready = threading.Event()
        self.awaiting_frame = False
        self.frame = None
        self.frame_error = ''

    def capture(self):
        self.frame_ready.clear()
        self.frame = None
        self.frame_error = ''
        self.awaiting_frame = True
        self.capture_requested.emit()
        deadline = time.monotonic()+15.
        try:
            while not self.frame_ready.wait(.05):
                if self.cancel.is_set(): raise ValueError('Backtracking cancelled')
                if time.monotonic() > deadline: raise ValueError('Camera capture timed out')
            if self.cancel.is_set(): raise ValueError('Backtracking cancelled')
            if self.frame_error: raise ValueError(self.frame_error)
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
            from .fixture_teaching import FixtureTeachingRunner
            runner_type = FixtureTeachingRunner if self.mode == 'fixture_auto' else AlignmentRunner
            runner = runner_type(self.context, link, self.capture, self.progress.emit,
                                 self.cancel, self.xy_tolerance, self.yaw_tolerance,
                                 stage_report=self.stage.emit)
            if self.mode == 'fixture_auto':
                payload = runner.run_fixture_teaching()
            elif self.mode == 'reference':
                payload = runner.record_vision_reference()
            elif self.mode == 'target':
                payload = dict(pickup_offset=build_pickup_offset(
                    self.context.get('template'), link.state(), self.context['fingerprint'],
                    self.context['planar']))
            elif self.mode == 'teach':
                template, result = runner.teach(self.vision_reference)
                payload = dict(template=template, result=result)
            elif self.mode == 'return':
                payload = runner.return_to_yaw_pivot()
            elif self.mode == 'apply_offset':
                payload = runner.apply_pickup_offset(self.context.get('pickup_offset'))
            elif self.mode == 'combined':
                payload = runner.align_and_apply_pickup_offset(self.context.get('pickup_offset'))
            elif self.mode == 'secondary_teach':
                baseline, result = runner.record_secondary_baseline()
                payload = dict(secondary_vision=baseline, result=result)
            elif self.mode == 'secondary_correct':
                payload = runner.correct_secondary_fixture(self.context.get('secondary_vision'))
            else:
                payload = runner.align()
            self.succeeded.emit(payload)
        except Exception as exc:
            self.failed.emit(str(exc))


class BacktrackingWindow(QDialog):
    def __init__(self, camera):
        super().__init__(camera, Qt.Window)
        self.camera = camera
        self.job = None
        self.vision_reference = None
        self.saved_pickup_offset = None
        self.saved_secondary = None
        self._target_error = ''
        self._secondary_error = ''
        self._yaw_pivot_available = False
        self.saved_template = None
        self.close_pending = False
        self.preview = None
        self._last_preview_frame = None
        self.setWindowTitle('PCB backtracking / PCB 回溯定位')
        # Protect the frozen camera recipe from edits while this workflow is
        # active. FR3 Studio is a separate process and retains its stop controls.
        self.setWindowModality(Qt.ApplicationModal)
        self.resize(760, 890)
        outer = QVBoxLayout(self)
        scroll = QScrollArea(self)
        scroll.setWidgetResizable(True)
        content = QWidget()
        layout = QVBoxLayout(content)
        scroll.setWidget(content)
        outer.addWidget(scroll)
        intro = QLabel(
            'Teach: 4 → place PCB in view → 1 → 2. Keep the PCB fixed, jog the nozzle '
            'to its target, then Record nozzle target.\n'
            'Run: 4 → 3 → 5. Button 5 applies XY/yaw at vision Z; descend manually.\n'
            'Fixture: seat PCB fully, align nozzle at its target and Record fixture baseline. '
            'With PCB latched, use Secondary fixture correction near destination.\n'
            '示教：4 → 放入 PCB → 1 → 2。保持 PCB 不动，点动吸嘴到目标后记录吸嘴目标。\n'
            '运行：4 → 3 → 5。第 5 步保持拍照高度，请手动下降。\n'
            '夹具：将 PCB 完全放入夹具，记录吸嘴与 PCB 的基准关系；夹持 PCB 到目的地附近后执行二次视觉校正。')
        intro.setWordWrap(True)
        # Preserve all setup instructions when Qt computes the dialog minimum;
        # a wrapped QLabel can otherwise shrink and clip its first/last lines.
        intro.setMinimumHeight(intro.heightForWidth(598))
        layout.addWidget(intro)
        self.record = QPushButton('1 Record initial vision position / 记录初始拍照位置')
        self.teach = QPushButton('2 Capture and save backtracking template / 拍照并保存回溯模板')
        self.align = QPushButton('3 Align PCB to template… / 将 PCB 对齐模板…')
        self.target_record = QPushButton('Record nozzle target (absolute workpiece XYZ) / 记录吸嘴目标（绝对工件 XYZ）')
        self.target_record.setToolTip('Jog XY and yaw to the desired nozzle pose before recording. '
                                      'Saves target minus vision reference, including yaw (±20°). '
                                      'Button 5 applies XY/yaw together in one MoveL at vision Z.')
        self.apply_offset = QPushButton('5 Apply saved nozzle offset at vision Z… / 在拍照高度应用吸嘴偏移…')
        self.combined = QPushButton('3 + 5 Combined move (no image recheck)… / 合并运动（不复拍）…')
        self.combined.setToolTip('Capture once, combine vision correction and nozzle XY/yaw offset in one MoveL. '
                                 'Keep vision Z. Robot arrival is checked; final visual alignment is not measured.')
        self.secondary_teach = QPushButton('Record destination fixture baseline… / 记录目的地夹具基准…')
        self.fixture_group = QGroupBox('Single destination auto teaching / 单夹具自动示教')
        fixture_layout = QVBoxLayout(self.fixture_group)
        self.fixture_settings = {}
        self.fixture_seated = QPushButton('Teach seated nozzle Z from current TCP / 记录接触 PCB 时吸嘴 Z')
        self.fixture_checkpoint = QPushButton('Teach lifted checkpoint Z from current TCP / 记录抬升检查点 Z')
        self.fixture_heights = QLabel('Seated Z and checkpoint Z: not taught / 尚未示教')
        self.fixture_heights.setWordWrap(True)
        self.fixture_speed = QDoubleSpinBox()
        self.fixture_speed.setRange(1., 100.)
        self.fixture_speed.setValue(3.)
        self.fixture_speed.setSuffix(' % · fixture teaching speed / 夹具示教速度')
        self.fixture_auto = QPushButton('Auto teach destination: align → vacuum → lift → record… / 自动示教目的地…')
        self.fixture_auto.setToolTip('Use current capture Z without matching pickup Z; image scale must still match. '
            'Uses the saved cycle vacuum settings. Ends at the taught lifted Z with vacuum retained. '
            'Both manual record buttons remain available.')
        for widget in (self.fixture_seated, self.fixture_checkpoint, self.fixture_heights,
                       self.fixture_speed, self.fixture_auto):
            fixture_layout.addWidget(widget)
        self.fixture_seated.clicked.connect(lambda: self.record_fixture_height('seated'))
        self.fixture_checkpoint.clicked.connect(lambda: self.record_fixture_height('checkpoint'))
        self.fixture_auto.clicked.connect(lambda: self.start('fixture_auto'))
        self.secondary_correct = QPushButton('Secondary fixture correction (carrying PCB)… / 二次夹具视觉校正（夹持 PCB）…')
        self.cycle_button = QPushButton('Supervised pick/place cycle… / 受监督取放循环…')
        self.cycle_button.clicked.connect(self.open_pick_place_cycle)
        self.cycle_dialog = None
        self.return_yaw_pivot = QPushButton('4 Return to initial vision position… / 返回初始拍照位置…')
        self.return_yaw_pivot.setToolTip('First planar XY capture / 平面标定的首个 XY 位姿')
        self.return_yaw_pivot.clicked.connect(lambda: self.start('return'))
        self.return_limit = QDoubleSpinBox()
        self.return_limit.setRange(1., 1000.)
        self.return_limit.setDecimals(1)
        self.return_limit.setValue(100.)
        self.return_limit.setPrefix('Return-to-vision travel limit / 返回拍照位置行程上限: ')
        self.return_limit.setSuffix(' mm · profile')
        self.return_limit.setToolTip('Saved automatically in this production profile. Applies to button 4 and the cycle return only. Review clearance along the entire straight path; plane bounds and the 20° orientation limit still apply.')
        self.offset_summary = QLabel('No nozzle target taught for this template. / 当前模板尚未示教吸嘴目标。')
        self.offset_summary.setWordWrap(True)
        self.template_overlay = QCheckBox('Show template contour and center (cyan) / 显示模板轮廓与中心（青色）')
        self.template_overlay.toggled.connect(self.toggle_template_overlay)
        legend = QLabel('Main window: live video. Orange box/center appears only after alignment.\n'
                        '主窗口显示实时画面；定位完成后以橙色显示最终测量框与中心。')
        legend.setWordWrap(True)
        self.xy_tolerance = QDoubleSpinBox(); self.xy_tolerance.setRange(.05, 2.); self.xy_tolerance.setDecimals(2)
        self.xy_tolerance.setValue(.2); self.xy_tolerance.setSuffix(' mm XY tolerance / XY 容差')
        self.yaw_tolerance = QDoubleSpinBox(); self.yaw_tolerance.setRange(.1, 2.); self.yaw_tolerance.setDecimals(2)
        self.yaw_tolerance.setValue(.3); self.yaw_tolerance.setSuffix(' ° yaw tolerance / 偏航容差')
        self.cancel = QPushButton('Cancel / 取消（运动中请求停止）'); self.cancel.setEnabled(False)
        self.status = QLabel('Select a production profile; load the shared planar calibration once in Planar XY calibration.\n选择生产配置，并在平面标定中加载一次全局标定。')
        self.status.setWordWrap(True)
        try:
            profile = camera._production_store().load(camera._active_production_profile)
            self.return_limit.setValue(float(profile.get('return_travel_limit_mm', 100.)))
            self.fixture_settings = profile.get('fixture_auto_calibration', {})
            self.fixture_speed.setValue(self.fixture_settings.get('speed_percent', 3.))
            template = profile.get('backtracking')
            if template:
                self.saved_template = template
                self.xy_tolerance.setValue(template.get('xy_tolerance_mm', .2))
                self.yaw_tolerance.setValue(template.get('yaw_tolerance_deg', .3))
                self.status.setText(
                    f"Saved image target: center {template['center_px']}, angle {template['angle_deg']:.3f}°")
            offset = profile.get('pickup_offset')
            if offset:
                try:
                    validate_pickup_offset(offset, template)
                    self.saved_pickup_offset = offset
                except ValueError as exc:
                    self._target_error = str(exc)
            self.saved_secondary = profile.get('secondary_vision')
        except Exception:
            pass  # start() reports any missing profile/calibration on use
        self.record.clicked.connect(lambda: self.start('reference'))
        self.teach.clicked.connect(lambda: self.start('teach'))
        self.align.clicked.connect(lambda: self.start('align'))
        self.target_record.clicked.connect(lambda: self.start('target'))
        self.apply_offset.clicked.connect(lambda: self.start('apply_offset'))
        self.combined.clicked.connect(lambda: self.start('combined'))
        self.secondary_teach.clicked.connect(lambda: self.start('secondary_teach'))
        self.secondary_correct.clicked.connect(lambda: self.start('secondary_correct'))
        self.cancel.clicked.connect(self.cancel_job)
        self.return_limit.valueChanged.connect(self.save_return_limit)
        self.fixture_speed.valueChanged.connect(self.save_fixture_speed)
        self.show_fixture_heights()
        for widget in (self.return_limit, self.return_yaw_pivot, self.record, self.teach, self.target_record,
                       self.offset_summary, self.template_overlay, legend, self.xy_tolerance,
                       self.yaw_tolerance, self.align, self.apply_offset, self.combined,
                       self.secondary_teach, self.fixture_group, self.secondary_correct, self.cycle_button):
            layout.addWidget(widget)
        # Keep cancellation and progress visible even when setup controls scroll.
        outer.addWidget(self.cancel)
        outer.addWidget(self.status)
        self.teach.setEnabled(False)
        self.update_target_controls()
        self.return_yaw_pivot.setEnabled(False)
        self.camera.snapshot_ready.connect(self.accept_frame)
        self.camera.worker.message.connect(self.camera_message)
        try:
            context = load_context(camera._production_store(), camera._active_production_profile,
                                   camera._camera_intrinsic_identity(), camera._capabilities)
            self.configure_preview(context)
            self.saved_secondary = context.get('secondary_vision')
            if self.saved_secondary is not None:
                try:
                    validate_secondary_baseline(self.saved_secondary, context)
                except ValueError as exc:
                    self._secondary_error = str(exc)
                    self.saved_secondary = None
                else:
                    self._secondary_error = ''
            self.update_target_controls()
            yaw_pivot_pose(context['planar'])
            self._yaw_pivot_available = True
            self.return_yaw_pivot.setEnabled(True)
        except Exception as exc:
            self.template_overlay.setEnabled(False)
            self.template_overlay.setToolTip(str(exc))
        self.setStyleSheet('QDialog,QScrollArea,QScrollArea > QWidget > QWidget {background:#252d38;color:#edf1f7} QLabel,QCheckBox,QGroupBox {color:#edf1f7} '
                           'QDoubleSpinBox {background:#151d27;color:#edf1f7} '
                           'QPushButton {background:#34485b;color:#edf1f7;padding:8px} '
                           'QPushButton:disabled {color:#82909d;background:#263441}')

    def show_fixture_heights(self):
        texts = []
        for key, label in (('seated', 'Seated nozzle Z / 接触 Z'), ('checkpoint', 'Lifted checkpoint Z / 抬升 Z')):
            record = self.fixture_settings.get(key)
            texts.append(f"{label}: {record['plane_xyz'][2]:.3f} mm" if record else f'{label}: not taught / 未示教')
        self.fixture_heights.setText(' · '.join(texts))

    def save_fixture_speed(self, value):
        try:
            updated = dict(self.fixture_settings, speed_percent=float(value))
            data = self.camera._production_store().save_fixture_teaching_settings(
                self.camera._active_production_profile, updated)
            self.fixture_settings = data['fixture_auto_calibration']
        except Exception as exc:
            self.failure(str(exc))

    def record_fixture_height(self, key):
        if self.job is not None:
            return
        try:
            from .backtracking import build_placement_checkpoint
            context = load_context(self.camera._production_store(), self.camera._active_production_profile,
                                   self.camera._camera_intrinsic_identity(), self.camera._capabilities)
            record = build_placement_checkpoint(context, RobotStudioLink().state())
            updated = dict(context.get('fixture_auto_calibration', {}), speed_percent=self.fixture_speed.value())
            updated[key] = record
            data = self.camera._production_store().save_fixture_teaching_settings(context['name'], updated)
            self.fixture_settings = data['fixture_auto_calibration']
            self.show_fixture_heights()
            self.update_target_controls()
            self.status.setText(f"Fixture {key} Z recorded: {record['plane_xyz'][2]:.3f} mm. No motion sent. "
                                'Before auto teaching, jog to a clear camera view above the seated PCB.')
            self.camera._message(self.status.text())
        except Exception as exc:
            self.failure(str(exc))

    def save_return_limit(self, value):
        try:
            self.camera._production_store().save_return_travel_limit(
                self.camera._active_production_profile, value)
        except Exception as exc:
            self.status.setText(f'Return travel limit was not saved: {exc}')

    def update_target_controls(self):
        self.return_limit.setEnabled(self.job is None)
        self.fixture_group.setEnabled(self.job is None)
        self.fixture_auto.setEnabled(self.job is None and self.saved_pickup_offset is not None and
            bool(self.fixture_settings.get('seated') and self.fixture_settings.get('checkpoint')))
        try:
            template_identity(self.saved_template)
            ready = True
        except ValueError:
            ready = False
        self.target_record.setEnabled(ready and self.job is None)
        self.apply_offset.setEnabled(self.saved_pickup_offset is not None and self.job is None)
        self.combined.setEnabled(self.saved_pickup_offset is not None and self.job is None)
        self.secondary_teach.setEnabled(bool(self.saved_template) and self.job is None)
        self.secondary_correct.setEnabled(self.saved_secondary is not None and self.job is None)
        self.cycle_button.setEnabled(self.job is None and bool(self.saved_template))
        if self.saved_secondary:
            self.secondary_teach.setToolTip('Replace the stored fixture baseline using the current live frame and TCP pose.')
            self.secondary_correct.setToolTip('Capture a partial-board frame and correct destination workpiece X/Y/yaw once.')
        else:
            self.secondary_correct.setToolTip('Teach a destination fixture baseline first.')
        self.secondary_teach.setToolTip(self._secondary_error or
            'Seat a correctly aligned PCB in the destination fixture, put the nozzle at its desired placement pose, then capture.')
        reason = ('Wait for the current operation to finish.' if self.job is not None else
                  self._target_error or 'No nozzle target saved. Jog to the target and click Record nozzle target.')
        self.apply_offset.setToolTip('Apply the saved XY/yaw offset at vision Z.'
                                    if self.apply_offset.isEnabled() else reason)
        if self.saved_pickup_offset:
            offset = self.saved_pickup_offset
            def xyz(values):
                return ', '.join(f'{v:.3f}' for v in values)
            self.offset_summary.setText(
                f"Vision reference XYZ: [{xyz(offset['from_xyz'])}] mm\n"
                f"Nozzle target XYZ: [{xyz(offset['target_xyz'])}] mm\n"
                f"Target − reference: ΔX {offset['dx_mm']:+.3f}, ΔY {offset['dy_mm']:+.3f}, "
                f"ΔZ {offset['dz_mm']:+.3f} mm; Δyaw {offset['yaw_delta_deg']:+.3f}°.\n"
                'Target Z is recorded only. Button 5 holds current vision Z. / 目标 Z 仅记录，第 5 步保持拍照高度。')
        else:
            self.offset_summary.setText('Button 5 unavailable: ' + (self._target_error or
                'No nozzle target saved. Jog to the target and click Record nozzle target.') +
                '\n第 5 步不可用：吸嘴目标尚未成功保存，请确认记录结果。')

    def configure_preview(self, context):
        from .backtracking_preview import BacktrackingPreview
        if context['board'] is None or context['intrinsics'] is None:
            return
        self.preview = BacktrackingPreview(context['board'], context['intrinsics'],
                                           self.camera._native_frame_size, context['reference'],
                                           context['template'])
        self.preview.show_template = self.template_overlay.isChecked()
        self.template_overlay.setEnabled(bool(context['template']))
        self.template_overlay.setToolTip('')

    def toggle_template_overlay(self, checked):
        if self.preview:
            self.preview.show_template = checked
        self.refresh_preview()

    def open_pick_place_cycle(self):
        if self.cycle_dialog is None:
            from .pick_place_cycle_window import PickPlaceCycleWindow
            self.cycle_dialog = PickPlaceCycleWindow(self.camera)
            self.cycle_dialog.finished.connect(self._pick_place_cycle_closed)
        self.cycle_dialog.show()
        self.cycle_dialog.raise_()
        self.cycle_dialog.activateWindow()

    def _pick_place_cycle_closed(self, *_args):
        if self.cycle_dialog is not None:
            self.cycle_dialog.deleteLater()
            self.cycle_dialog = None

    def refresh_preview(self):
        if self._last_preview_frame is not None:
            self.camera._show_preview(self._last_preview_frame)

    def render_preview(self, frame):
        # Retain raw preview pixels so toggles repaint immediately even between
        # frames. This is display-only; the detector receives fresh native data.
        self._last_preview_frame = frame
        return self.preview.render(frame) if self.preview else frame

    def start(self, mode):
        if self.job is not None: return
        try:
            if (self.camera._busy or self.camera._tuning or self.camera._pending_tunes or
                    not self.camera._is_open or not self.camera._active_production_profile):
                raise ValueError('Open the camera and activate a saved production profile; wait for tuning to finish')
            context = load_context(self.camera._production_store(), self.camera._active_production_profile,
                                   self.camera._camera_intrinsic_identity(), self.camera._capabilities)
            self.saved_template = context.get('template')
            self.saved_secondary = context.get('secondary_vision')
            if self.saved_secondary is not None:
                try:
                    validate_secondary_baseline(self.saved_secondary, context)
                    self._secondary_error = ''
                except ValueError as exc:
                    self._secondary_error = str(exc)
                    self.saved_secondary = None
            try:
                self.saved_pickup_offset = validate_pickup_offset(context.get('pickup_offset'), self.saved_template)
            except ValueError as exc:
                self.saved_pickup_offset = None
                if context.get('pickup_offset') is not None:
                    self._target_error = str(exc)
            yaw_pivot_pose(context['planar'])
            self._yaw_pivot_available = True
            self.return_yaw_pivot.setEnabled(True)
            if mode == 'teach' and (not self.vision_reference or
                    self.vision_reference['fingerprint'] != context['fingerprint']):
                raise ValueError('Record initial vision position with button 1 before capturing the template')
            if mode == 'target':
                template_identity(context.get('template'))
            if mode == 'fixture_auto':
                from .fixture_teaching import validate_teaching
                from .backtracking import validate_state
                state = RobotStudioLink().state()
                validate_state(state, context['planar'], capture_height=False, motion=True,
                               tool=context['template']['tool_signature'])
                settings, config = validate_teaching(context, state)
                io = config['vacuum']
                prompt = (f"Capture Z: {state['plane_xyz'][2]:.3f} mm (pickup absolute Z check omitted).\n"
                          f"Seated nozzle Z: {settings['seated']['plane_xyz'][2]:.3f} mm.\n"
                          f"Lifted checkpoint Z: {settings['checkpoint']['plane_xyz'][2]:.3f} mm.\n"
                          f"Teaching speed: {settings['speed_percent']:g}%.\n"
                          f"Vacuum: {'control box' if io['output_bank']==0 else 'tool'} DO {io['output_channel']}, "
                          f"ON={io['active_level']}; confirmation {'IGNORED' if io['ignore_confirmation'] else 'required'}, "
                          f"dwell {io['dwell_ms']} ms.\n\n"
                          'Seat the PCB fully in the fixture. Keep camera distance approximately equal to pickup. '
                          'Review clearance for one XY/yaw alignment, straight descent and straight lift. '
                          'The app checks image scale (5%) but cannot infer contact height. '
                          'Vacuum stays ON at completion or cancellation; no automatic release. '
                          'On success, replace both placement checkpoint and fixture baseline. '
                          'This prepares a teaching Lua receiver; preload the production route again afterwards.\n\n'
                          '请将 PCB 完全放入夹具，确认接触高度和升降路径。自动定位、下降、吸真空、抬升后保存基准，不自动释放。')
                if QMessageBox.question(self, 'Review automatic fixture teaching / 确认夹具自动示教', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'secondary_teach':
                if not context.get('template') or context['template'].get('fingerprint') != context['fingerprint']:
                    raise ValueError('Teach the primary PCB image template for the current production profile first')
                prompt = ('Seat the PCB completely in the tight-fit fixture. Jog the TCP/nozzle to the intended '
                          'placement pose and ensure the live camera sees enough PCB texture. Record the current '
                          'camera-to-PCB relation and TCP destination pose as this profile baseline. No robot motion is sent.\n\n'
                          '请先将 PCB 完全放入紧配夹具，将吸嘴点动至目标放置位姿，并确认相机能看到足够纹理。')
                if QMessageBox.question(self, 'Record fixture baseline / 记录夹具基准', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'secondary_correct':
                baseline = validate_secondary_baseline(context.get('secondary_vision'), context)
                prompt = ('The robot must be carrying the PCB near its destination, with the board visible to the camera. '
                          'This captures one partial-board image and sends one straight XY/yaw MoveL toward the saved '
                          'fixture pose. Z stays at its current value. There is no post-move image check or retry. '
                          'The move is limited to 10 mm / ±10° and the current shared Studio travel caps; it may still leave residual error. Check gripper retention '
                          'and the direct path into the fixture. This does not lower the PCB or release the gripper.\n\n'
                          f"Saved fixture TCP: {baseline['capture_xyz']} mm; yaw {baseline['capture_yaw_deg']:.2f}°.\n"
                          '机器人需夹持 PCB 并位于目的地附近；只采集一次图像并执行一次 XY/偏航直线校正，不复拍、不下降、不松夹爪。')
                if QMessageBox.question(self, 'Review secondary correction / 确认二次校正', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'combined':
                offset = validate_pickup_offset(context.get('pickup_offset'), context.get('template'))
                if offset['fingerprint'] != context['fingerprint']:
                    raise ValueError('Teach a nozzle target for the current production calibration first')
                prompt = ('Capture the PCB once and move directly to the predicted nozzle target?\n'
                          'Vision correction and saved nozzle XY/yaw offset are composed into ONE straight MoveL. '
                          'There is no intermediate alignment stop, post-move image check or correction retry.\n'
                          'The combined move must stay within 100 mm XY / ±20° yaw and Studio plane bounds. '
                          'Vision Z is preserved; no descent or vacuum action. Check the direct path clearance.\n'
                          'Final visual error is unmeasured; secondary vision correction is a separate action.\n\n'
                          '拍照一次，直接以一条 MoveL 到达预测吸嘴目标？保持拍照 Z，不复拍验证，不执行二次校正。'
                          '请检查直线路径；二次视觉校正为独立操作。')
                if QMessageBox.question(self, 'Review combined move / 确认合并运动', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'apply_offset':
                offset = validate_pickup_offset(context.get('pickup_offset'), context.get('template'))
                if offset['fingerprint'] != context['fingerprint']:
                    raise ValueError('Teach a nozzle target for the current production calibration first')
                prompt = (f"Apply saved nozzle offset from the aligned TCP pose?\n"
                          f"Reference XYZ: {offset['from_xyz']} mm\n"
                          f"Recorded target XYZ: {offset['target_xyz']} mm\n"
                          f"ΔX={offset['dx_mm']:+.3f} mm, ΔY={offset['dy_mm']:+.3f} mm, "
                          f"Δyaw={offset['yaw_delta_deg']:+.3f}°.\n"
                          "Taught offset limit: 100 mm total XY / ±20° yaw; "
                          "one straight MoveL combines XY and yaw; Studio plane bounds still apply.\n"
                          "The XY vector follows the alignment yaw. Current vision Z remains fixed; "
                          "the recorded surface Z is not commanded. Check path clearance.\n\n"
                          "从已对齐位姿应用吸嘴 XY/偏航偏移？保持当前拍照高度，不下降至记录的目标表面 Z。")
                if QMessageBox.question(self, 'Review nozzle offset / 确认吸嘴偏移', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'align':
                if not context['template'] or context['template']['fingerprint'] != context['fingerprint']:
                    raise ValueError('Teach a template for the current saved calibration first')
                prompt = ('Run coordinated camera-guided XY/yaw alignment at the saved capture Z?\n'
                          'Allowed range: ±20 mm on each axis, ±20° yaw; each move obeys Studio jog limits '
                          'and the existing 10 mm / 10° camera cap. XY and yaw share one MoveL target. Re-image after every move, up to 16 corrections.\n'
                          'Review clearance for the nozzle and camera throughout the correction area.\n'
                          'No descent or vacuum action.\n\n在拍照高度同步执行闭环 XY/偏航定位？请检查整个校正区域的运动空间。')
                if QMessageBox.question(self, 'Review alignment / 确认定位', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            if mode == 'return':
                pivot_xyz, pivot_rpy = yaw_pivot_pose(context['planar'])
                prompt = ('Return to the first XY capture in the shared planar calibration, where its three yaw captures were taken?\n'
                          f'Workpiece XYZ: {pivot_xyz[0]:.2f}, {pivot_xyz[1]:.2f}, {pivot_xyz[2]:.2f} mm; '
                          f'base TCP RPY: {pivot_rpy[0]:.2f}, {pivot_rpy[1]:.2f}, {pivot_rpy[2]:.2f} degrees.\n'
                          f"This is a real robot move. Check nozzle, board and path clearance. One MoveL is limited to {context.get('return_travel_limit_mm', 100.):g} mm and 20°; "
                          'the target must be inside Studio plane bounds. Vacuum is not operated.\n\n'
                          '返回全局平面标定中首个 XY 位姿（即三个偏航采样的轴心）？这是真实运动，请确认吸嘴、工件及运动空间。')
                if QMessageBox.question(self, 'Review yaw-pivot return / 确认返回偏航轴心', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            self.configure_preview(context)
            if self.preview:
                self.preview.result = None
            self.refresh_preview()
            job = BacktrackingJob(context, mode, self.vision_reference,
                                  self.xy_tolerance.value(), self.yaw_tolerance.value(), self)
            self.job = job
            job.capture_requested.connect(self.capture)
            job.progress.connect(self.progress)
            job.stage.connect(self.stage_message)
            job.succeeded.connect(self.success)
            job.failed.connect(self.failure)
            job.finished.connect(self.finished_job)
            for w in (self.target_record, self.apply_offset, self.combined,
                      self.secondary_teach, self.secondary_correct, self.record,
                      self.teach, self.align, self.return_yaw_pivot,
                      self.xy_tolerance, self.yaw_tolerance, self.return_limit): w.setEnabled(False)
            self.fixture_group.setEnabled(False)
            self.cycle_button.setEnabled(False)
            self.cancel.setEnabled(True)
            self.status.setText('Working… / 正在处理…')
            job.start()
        except Exception as exc:
            self.failure(str(exc))

    def capture(self):
        job = self.job
        if job is None or job.cancel.is_set(): return
        try:
            # The SDK snapshot is fresh/native but restores live acquisition.
            # Registration_snapshot deliberately pauses video and must not be
            # used while the operator is watching an alignment move.
            self.camera.capture_snapshot()
        except Exception as exc:
            job.accept_frame(error=str(exc))

    def accept_frame(self, frame):
        if self.job: self.job.accept_frame(frame)

    def camera_message(self, message):
        if self.job and message.startswith(('Snapshot failed:', 'Live view failed:')):
            self.job.accept_frame(error=message)

    def stage_message(self, text):
        self.status.setText(text)
        self.camera._message(text)

    def progress(self, payload):
        # Intermediate detections drive the control loop only. Painting them
        # would freeze/obscure the video exactly while the robot is moving.
        # Number measurements from one (the initial image), not corrections
        # from zero. This is sent through CameraWindow._message so the same
        # per-step feedback appears in both the app status and launcher log.
        step = int(payload['iteration']) + 1
        result = payload['result']
        template = self.job.context['template'] if self.job else {}
        target = (self.job.context.get('secondary_vision') or {}
                  if self.job and self.job.mode == 'secondary_correct' else template)
        target_label = 'fixture baseline' if self.job and self.job.mode == 'secondary_correct' else 'template'
        label = ('Combined move initial measurement' if self.job and self.job.mode == 'combined'
                 else 'Secondary partial-board measurement' if self.job and self.job.mode == 'secondary_correct'
                 else f'Alignment measurement {step}')
        text = (f"{label}: measured center error "
                f"{payload['center_error_mm']:.3f} mm, measured yaw error "
                f"{payload['angle_error_deg']:.3f}°; observed center="
                f"({result['center_px'][0]:.1f}, {result['center_px'][1]:.1f}) px, "
                f"observed yaw={result['angle_deg']:.3f}°, {target_label} center="
                f"({target.get('center_px', [0, 0])[0]:.1f}, "
                f"{target.get('center_px', [0, 0])[1]:.1f}) px, "
                f"{target_label} yaw={target.get('angle_deg', 0.):.3f}°")
        self.status.setText(text + ' / 当前测量误差')
        self.camera._message(text)

    def success(self, payload):
        if self.job is None or self.job.cancel.is_set(): return
        try:
            if self.job.mode == 'fixture_auto':
                self.camera._production_store().save_secondary_vision(
                    self.job.context['name'], payload['secondary_vision'],
                    checkpoint=payload['placement_checkpoint'], teaching_record=payload['teaching_record'])
                self.saved_secondary = payload['secondary_vision']
                self._secondary_error = ''
                if self.preview:
                    self.preview.result = payload['result']
                self.status.setText('Fixture baseline and placement checkpoint saved together. '
                    'Robot remains at lifted checkpoint Z with vacuum ON. '
                    'Preload the production Lua route again before running a cycle. / '
                    '夹具基准与放置检查点已保存，真空保持开启，请重新预加载生产路线。')
            elif self.job.mode == 'reference':
                self.vision_reference = payload
                self.status.setText(f"Initial vision position recorded: {payload['xyz']}, yaw {payload['yaw_deg']:.3f}°. "
                                    'Keep robot and PCB still; click 2 to capture template. / 保持机器人和 PCB 不动，点击 2 保存模板。')
            elif self.job.mode == 'target':
                offset = payload['pickup_offset']
                self.camera._production_store().save_pickup_offset(self.job.context['name'], offset)
                self.saved_pickup_offset = offset
                self._target_error = ''
                self.update_target_controls()
                self.status.setText(
                    f"Nozzle target saved to {self.job.context['name']}: {offset['target_xyz']} mm. "
                    f"Target − vision reference: ΔX {offset['dx_mm']:+.3f}, ΔY {offset['dy_mm']:+.3f}, "
                    f"ΔZ {offset['dz_mm']:+.3f} mm; yaw {offset['yaw_delta_deg']:+.3f}°. "
                    'Run 4 → 3 → 5. Target Z is recorded only. / 运行 4 → 3 → 5，目标 Z 仅记录。')
            elif self.job.mode == 'teach':
                self.camera._production_store().save_backtracking(self.job.context['name'], payload['template'])
                self.saved_template = payload['template']
                self.saved_pickup_offset = None
                self._target_error = 'New template saved; jog to the nozzle target and record it again.'
                self.offset_summary.setText('New vision template saved. Jog the nozzle to the target on this PCB, then Record nozzle target. / 新模板已保存，请点动吸嘴到该 PCB 目标后记录。')
                if self.preview:
                    self.preview.template = payload['template']
                    self.template_overlay.setEnabled(True)
                    self.template_overlay.setChecked(True)
                self.status.setText('Vision template saved. Keep PCB fixed, jog nozzle to target and click Record nozzle target. / 模板已保存；保持 PCB 不动，点动吸嘴到目标并记录。')
            elif self.job.mode == 'return':
                self.status.setText(f"Returned to first planar XY yaw pivot: {payload['pivot_xyz']} · "
                                    f"{payload['distance_mm']:.2f} mm travelled. / 已返回平面标定偏航轴心")
            elif self.job.mode == 'combined':
                # The only detected pose is from BEFORE the move. Never paint
                # it as a final measurement or claim tolerance was achieved.
                if self.preview:
                    self.preview.result = None
                outcome = ('No command needed; combined displacement is effectively zero.'
                           if payload.get('skipped') else 'Combined nozzle target reached in one MoveL.')
                self.status.setText(
                    f"{outcome} XY Δ={payload['applied_xy_mm']}, yaw Δ={payload['applied_yaw_deg']:+.3f}°. "
                    f"Vision Z held at {payload['held_z_mm']:.3f} mm. "
                    'No post-move image check; final visual error is unmeasured. / '
                    '合并运动结束，保持拍照高度；未复拍，最终视觉误差未经测量。')
            elif self.job.mode == 'secondary_teach':
                baseline = payload['secondary_vision']
                self.camera._production_store().save_secondary_vision(
                    self.job.context['name'], baseline)
                self.saved_secondary = baseline
                self._secondary_error = ''
                diagnostics = baseline.get('diagnostics') or {}
                self.status.setText(
                    f"Destination fixture baseline saved: TCP {baseline['capture_xyz']} mm, "
                    f"yaw {baseline['capture_yaw_deg']:.3f}°, scale {baseline['scale_px_per_mm']:.3f} px/mm, "
                    f"SIFT inliers {diagnostics.get('sift_inliers', 'n/a')}. "
                    'Re-teach after changing CAD, intrinsics, plane, or TCP. / 目的地夹具基准已保存。')
            elif self.job.mode == 'secondary_correct':
                if self.preview:
                    self.preview.result = None
                if payload.get('skipped'):
                    self.status.setText('Secondary correction is below the motion threshold; no command sent. / 二次校正低于运动阈值，未发送指令。')
                else:
                    self.status.setText(
                        f"Secondary correction reached target in one MoveL: initial image error "
                        f"{payload['center_error_mm']:.3f} mm / {payload['yaw_error_deg']:.3f}°, "
                        f"applied ΔXY={payload['applied_xy_mm']}, Δyaw={payload['applied_yaw_deg']:+.3f}°. "
                        f"Z held at {payload['held_z_mm']:.3f} mm. No post-move image check; final residual is unknown. / "
                        '二次校正到达机器人目标；未复拍，最终残余视觉误差未知。')
            elif self.job.mode == 'apply_offset':
                if payload.get('skipped'):
                    self.status.setText(
                        f"No movement needed: saved pickup offset is effectively zero "
                        f"(XY {payload['offset_distance_mm']:.6f} mm, yaw {payload['offset_yaw_deg']:+.6f}°). "
                        "No robot command was sent. If a different target is expected, jog the nozzle there and Record nozzle target again. / "
                        "保存的 XY/偏航偏移接近零，未发送运动。若目标有误，请点动吸嘴到目标后重新记录。")
                else:
                    self.status.setText(
                        f"Nozzle XY/yaw offset applied in one MoveL: workpiece Z stayed at "
                        f"{payload['held_z_mm']:.3f} mm. Manually descend to verify pickup. / "
                        "已用一条 MoveL 应用 XY/偏航偏移，工件 Z 保持不变；请手动下降验证。")
            else:
                if self.preview:
                    self.preview.result = payload['result']
                self.status.setText(f"Aligned: measured center error {payload['center_error_mm']:.3f} mm, "
                                    f"yaw error {payload['angle_error_deg']:.3f}°. TCP remains at capture Z.\n"
                                    '对齐完成，TCP 保持拍照高度。')
            self.refresh_preview()
            self.camera._message(self.status.text())
        except Exception as exc:
            self.failure(str(exc))

    def failure(self, message):
        if self.job is not None and self.job.mode == 'target':
            self._target_error = message
            self.update_target_controls()
        self.status.setText('Backtracking stopped / 回溯定位停止: ' + message)
        self.camera._message(self.status.text())

    def cancel_job(self):
        if self.job:
            self.job.cancel.set()
            self.status.setText('Cancelling; no further correction will be sent. / 正在取消，不再发送后续校正。')

    def finished_job(self):
        job = self.job
        self.job = None
        if job: job.deleteLater()
        for w in (self.record, self.align, self.xy_tolerance, self.yaw_tolerance): w.setEnabled(True)
        self.update_target_controls()
        self.return_yaw_pivot.setEnabled(self._yaw_pivot_available)
        self.teach.setEnabled(self.vision_reference is not None)
        self.cancel.setEnabled(False)
        if self.close_pending: QTimer.singleShot(0, self.close)

    def reject(self):
        # Escape follows the same asynchronous cancellation as the titlebar X.
        if self.job is not None:
            self.close_pending = True
            self.cancel_job()
            return
        self.disconnect_camera()
        super().reject()

    def disconnect_camera(self):
        if getattr(self, '_disconnected', False): return
        self._disconnected = True
        try: self.camera.snapshot_ready.disconnect(self.accept_frame)
        except (RuntimeError, TypeError): pass
        try: self.camera.worker.message.disconnect(self.camera_message)
        except (RuntimeError, TypeError): pass

    def closeEvent(self, event):
        if self.job is not None:
            self.close_pending = True
            self.cancel_job()
            event.ignore()
            return
        self.disconnect_camera()
        super().closeEvent(event)
