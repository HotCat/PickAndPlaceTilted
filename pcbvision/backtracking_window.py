"""Teach and run bounded PCB backtracking using the saved production bundle."""
from __future__ import annotations

import threading
import time

from PySide6.QtCore import QThread, QTimer, Qt, Signal
from PySide6.QtWidgets import QCheckBox, QDialog, QLabel, QPushButton, QDoubleSpinBox, QVBoxLayout, QMessageBox

from .backtracking import AlignmentRunner, load_context, validate_state, robot_pose
from .robot_link_client import RobotStudioLink


class BacktrackingJob(QThread):
    capture_requested = Signal()
    progress = Signal(object)
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, context, mode, pickup=None, xy_tolerance=.2, yaw_tolerance=.3, parent=None):
        super().__init__(parent)
        self.context, self.mode, self.pickup = context, mode, pickup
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
            if self.mode == 'pickup':
                state = link.state()
                xyz, yaw = validate_state(state, self.context['planar'], capture_height=False)
                payload = dict(xyz=xyz.tolist(), yaw_deg=yaw, token=state['token'],
                               tool_signature=state['tool_signature'],
                               fingerprint=self.context['fingerprint'])
            else:
                runner = AlignmentRunner(self.context, link, self.capture, self.progress.emit,
                                         self.cancel, self.xy_tolerance, self.yaw_tolerance)
                if self.mode == 'teach':
                    template, result = runner.teach(self.pickup)
                    payload = dict(template=template, result=result)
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
        self.pickup = None
        self.close_pending = False
        self.preview = None
        self._last_preview_frame = None
        self.setWindowTitle('PCB backtracking / PCB 回溯定位')
        # Protect the frozen camera recipe from edits while this workflow is
        # active. FR3 Studio is a separate process and retains its stop controls.
        self.setWindowModality(Qt.ApplicationModal)
        self.resize(620, 460)
        layout = QVBoxLayout(self)
        intro = QLabel('1. Jog the nozzle onto the correct PCB pickup position, then record pickup.\n'
                       '2. Lift ONLY workpiece Z to the calibrated capture height; teach the image template.\n'
                       '3. For a new PCB, start at capture Z and align. Only XY/yaw moves are executed.\n\n'
                       '1. 手动将吸嘴对准取料位置，记录取料位姿。\n'
                       '2. 仅沿工件 Z 抬升至标定拍照高度，采集并保存模板。\n'
                       '3. 新工件在拍照高度执行定位；只校正 XY/偏航，不下降、不控制真空。')
        intro.setWordWrap(True); layout.addWidget(intro)
        self.record = QPushButton('1 Record current pickup pose / 记录当前取料位姿')
        self.teach = QPushButton('2 Capture and save backtracking template / 拍照并保存回溯模板')
        self.align = QPushButton('3 Align PCB to template… / 将 PCB 对齐模板…')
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
            template = camera._production_store().load(camera._active_production_profile).get('backtracking')
            if template:
                self.xy_tolerance.setValue(template.get('xy_tolerance_mm', .2))
                self.yaw_tolerance.setValue(template.get('yaw_tolerance_deg', .3))
                self.status.setText(
                    f"Saved target: center {template['center_px']}, angle {template['angle_deg']:.3f}°, "
                    f"capture Z {template['capture_z_mm']:.3f} mm. / 已加载回溯模板")
        except Exception:
            # start() provides the full actionable error on use; do not let
            # a missing/old optional template prevent teaching its replacement.
            pass
        self.record.clicked.connect(lambda: self.start('pickup'))
        self.teach.clicked.connect(lambda: self.start('teach'))
        self.align.clicked.connect(lambda: self.start('align'))
        self.cancel.clicked.connect(self.cancel_job)
        for widget in (self.record, self.teach, self.template_overlay, legend, self.xy_tolerance, self.yaw_tolerance, self.align, self.cancel, self.status):
            layout.addWidget(widget)
        self.teach.setEnabled(False)
        self.camera.snapshot_ready.connect(self.accept_frame)
        self.camera.worker.message.connect(self.camera_message)
        try:
            context = load_context(camera._production_store(), camera._active_production_profile,
                                   camera._camera_intrinsic_identity(), camera._capabilities)
            self.configure_preview(context)
        except Exception as exc:
            self.template_overlay.setEnabled(False)
            self.template_overlay.setToolTip(str(exc))
        self.setStyleSheet('QDialog {background:#252d38;color:#edf1f7} QLabel,QCheckBox {color:#edf1f7} '
                           'QDoubleSpinBox {background:#151d27;color:#edf1f7} '
                           'QPushButton {background:#34485b;color:#edf1f7;padding:8px} '
                           'QPushButton:disabled {color:#82909d;background:#263441}')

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
            if mode == 'teach' and (not self.pickup or self.pickup['fingerprint'] != context['fingerprint']):
                raise ValueError('Record pickup again after changing production calibration')
            if mode == 'align':
                if not context['template'] or context['template']['fingerprint'] != context['fingerprint']:
                    raise ValueError('Teach a template for the current saved calibration first')
                prompt = ('Run camera-guided XY/yaw alignment at the saved capture Z?\n'
                          'Allowed range: ±20 mm on each axis, ±20° yaw; each move obeys Studio jog limits '
                          'and the existing 10 mm / 10° camera cap. Re-image after every move, up to 16 corrections.\n'
                          'Review clearance for the nozzle and camera throughout the correction area.\n'
                          'No descent or vacuum action.\n\n在拍照高度执行闭环 XY/偏航定位？请检查整个校正区域的运动空间。')
                if QMessageBox.question(self, 'Review alignment / 确认定位', prompt,
                                        QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
                    return
            self.configure_preview(context)
            if self.preview:
                self.preview.result = None
            self.refresh_preview()
            job = BacktrackingJob(context, mode, self.pickup, self.xy_tolerance.value(),
                                  self.yaw_tolerance.value(), self)
            self.job = job
            job.capture_requested.connect(self.capture)
            job.progress.connect(self.progress)
            job.succeeded.connect(self.success)
            job.failed.connect(self.failure)
            job.finished.connect(self.finished_job)
            for w in (self.record, self.teach, self.align, self.xy_tolerance, self.yaw_tolerance): w.setEnabled(False)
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

    def progress(self, payload):
        # Intermediate detections drive the control loop only. Painting them
        # would freeze/obscure the video exactly while the robot is moving.
        self.status.setText(f"Correction {payload['iteration']}: center error {payload['center_error_mm']:.3f} mm, "
                            f"yaw error {payload['angle_error_deg']:.3f}° / 当前定位误差")
        self.camera._message('Backtracking: ' + self.status.text())

    def success(self, payload):
        if self.job is None or self.job.cancel.is_set(): return
        try:
            if self.job.mode == 'pickup':
                self.pickup = payload
                self.status.setText(f"Pickup recorded: {payload['xyz']}, yaw {payload['yaw_deg']:.3f}°. "
                                    'Lift only workpiece Z to the saved capture height. / 已记录取料位姿，请仅抬升工件 Z。')
            elif self.job.mode == 'teach':
                self.camera._production_store().save_backtracking(self.job.context['name'], payload['template'])
                if self.preview:
                    self.preview.template = payload['template']
                    self.template_overlay.setEnabled(True)
                    self.template_overlay.setChecked(True)
                self.status.setText('Backtracking template saved in production profile. / 回溯模板已保存到生产配置。')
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
        self.teach.setEnabled(self.pickup is not None)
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
