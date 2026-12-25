"""Hidden Studio owner: reuse its verified SDK worker and local bridge verbatim.

The stress UI has no editable copy of calibration. Startup reads Studio's
session, selects the profile-bound plane and applies only that saved TCP.
"""
from dataclasses import asdict
import hashlib
import json

from PySide6.QtCore import QTimer, Signal
from fr3_cartesian.app import MainWindow


class ProductionRobot(MainWindow):
    ready = Signal()
    startup_failed = Signal(str)
    progress = Signal(str)

    def __init__(self, **kwargs):
        self.initializing = False
        super().__init__(**kwargs)
        self.init_timeout = QTimer(self)
        self.init_timeout.setSingleShot(True)
        self.init_timeout.timeout.connect(lambda: self._fail('Robot initialization timed out; inspect controller status'))
        self.client.completed.connect(self._completed)
        self.client.failed.connect(lambda message: self._fail(message.english()))
        self.client.rejected.connect(lambda message: self._fail(message.english()))

    def schedule_autosave(self, *_):
        pass  # Production must never rewrite calibration from hidden controls.

    def autosave(self):
        pass

    def log(self, source, **values):
        super().log(source, **values)
        if hasattr(self, 'progress'):
            self.progress.emit(self.tr(source, **values))

    def initialize(self, context):
        if self.client.busy or self.connected and self.state and self.state.get('production'):
            raise ValueError('End production before reinitializing')
        if not self.tool_result or self.source != 'robot':
            raise ValueError('The shared Studio session has no saved real-robot TCP calibration')
        tool = hashlib.sha256(json.dumps(dict(slot=self.slot.value(), tool=self.tool_result['tool']), sort_keys=True).encode()).hexdigest()
        if tool != context['secondary_vision']['tool_signature'] or tool != context['pickup_offset']['tool_signature']:
            raise ValueError('Studio saved TCP differs from the production profile; recalibrate in the existing tools')
        matches = [i for i, plane in enumerate(self.planes) if hashlib.sha256(
            json.dumps(asdict(plane), sort_keys=True, separators=(',', ':')).encode()).hexdigest() == context['planar']['plane_signature']]
        if len(matches) != 1:
            raise ValueError('Cannot find the profile’s calibrated plane in the shared Studio session')
        self.plane_combo.setCurrentIndex(matches[0])
        self.camera_unfocused_motion.setChecked(True)
        self.initializing = True
        self.init_timeout.start(60000)
        if self.connected:
            self.verify_saved_tcp()
        else:
            self.connect_robot()

    def _completed(self, method, state):
        if not self.initializing:
            return
        # MainWindow's connected slot has already validated/published feedback.
        if method == 'verify_tool':
            if self.tool_applied:
                QTimer.singleShot(0, self.select_base_frame)
            else:
                QTimer.singleShot(0, self.apply_tool)
        elif method == 'apply_tool':
            QTimer.singleShot(0, self.select_base_frame)
        elif method == 'select_base_frame':
            QTimer.singleShot(0, self._align)
        elif method == 'move' and self.orientation is not None:
            QTimer.singleShot(0, self._authorize)

    def _align(self):
        if not self.initializing:
            return
        reason = self.orientation_lock_block_reason()
        if reason:
            self._fail(reason)
            return
        self.align_orientation_to_plane()
        if not self.orientation_alignment_pending:
            self._fail('TCP alignment was not accepted; see the Studio diagnostic log')

    def _authorize(self):
        if not self.initializing:
            return
        # The user's production-start action authorizes the saved, signature-
        # matched plane. No new directions, bounds, or transforms are inferred.
        self.axes_verified.setChecked(True)
        self.arm.setChecked(True)
        if not self.robot_link_snapshot()['motion_ready']:
            self._fail('Saved robot setup is not motion-ready after alignment')
            return
        self.initializing = False
        self.init_timeout.stop()
        self.ready.emit()

    def _fail(self, message):
        if self.initializing:
            self.initializing = False
            self.init_timeout.stop()
            if self.client.busy:
                self.stop(reason='Stress-test startup did not finish; stop before operator recovery')
            self.startup_failed.emit(str(message))
