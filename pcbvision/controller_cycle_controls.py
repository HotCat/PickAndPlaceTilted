"""Profile-scoped commissioning controls; no I/O is written by this widget."""
from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QWidget, QFormLayout, QComboBox, QCheckBox,
                               QSpinBox, QDoubleSpinBox, QLineEdit, QLabel, QPushButton)
from .controller_settings import settings


class ControllerCycleControls(QWidget):
    changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        form = QFormLayout(self)
        self.mode = QComboBox()
        self.mode.addItem('Client sequencing (debug)', 'client')
        self.mode.addItem('Controller Lua sequencing (production)', 'lua')
        # The mode selector is placed outside the collapsible settings panel.

        self.host = QLineEdit('192.168.58.3')
        self.port = self.number(1024, 65535, 20880)
        self.socket_id = self.number(0, 3, 0)
        form.addRow('PC LAN IP (controller connects here)', self.host)
        form.addRow('TCP listen port', self.port)
        form.addRow('WebUI configured Socket ID', self.socket_id)
        help_text = QLabel('WebUI → Teach Program → Program Editing → Socket Network Debugging: TCP client, ASCII, custom framing OFF. Set this PC IP and port. Preload switches to Auto for an empty probe, restores Manual, and enables controller 20004 link-loss stop (500 ms). No motion or I/O is commanded by the probe.')
        help_text.setWordWrap(True)
        form.addRow(help_text)
        self.planning_position_tolerance_mm = self.tolerance(.10)
        self.planning_angle_tolerance_deg = self.tolerance(.15)
        form.addRow('Pre-motion TCP drift tolerance (mm)', self.planning_position_tolerance_mm)
        form.addRow('Pre-motion orientation drift tolerance (°)', self.planning_angle_tolerance_deg)
        drift_help = QLabel('Allowed pose change from image planning to dispatch in resident Lua production. '
                            'Saved in this production profile; preload after changing. Larger values can add '
                            'alignment error. Fresh stationary capture and final arrival checks remain unchanged.')
        drift_help.setWordWrap(True)
        form.addRow(drift_help)
        self.enabled = QCheckBox('Enable configured vacuum output (wiring commissioned)')
        self.output_bank, self.input_bank = self.bank(), self.bank()
        self.output_channel, self.input_channel = self.number(0, 15, 0), self.number(0, 15, 0)
        self.active_level, self.confirmed_level = self.level(), self.level()
        self.ignore_confirmation = QCheckBox('Ignore vacuum confirmation input / 忽略真空确认输入')
        self.timeout_ms, self.dwell_ms = self.number(100, 10000, 2000), self.number(0, 5000, 0)
        for label, widget in [('', self.enabled), ('Vacuum output bank', self.output_bank),
                              ('Output SDK channel', self.output_channel), ('Vacuum ON logical value', self.active_level),
                              ('Confirmation input bank', self.input_bank), ('Input SDK channel', self.input_channel),
                              ('Vacuum held logical value', self.confirmed_level), ('', self.ignore_confirmation),
                              ('Confirmation timeout (ms)', self.timeout_ms), ('Pickup dwell (ms)', self.dwell_ms)]:
            form.addRow(label, widget)
        io_help = QLabel('Control box: 0–7 = DO0–DO7 / DI0–DI7; 8–15 = CO0–CO7 / CI0–CI7. Tool: 0–1. Prefer ordinary DO/DI. Match logical values to WebUI polarity and measured sensor state. Output disabled + confirmation ignored allows supervised motion testing without any vacuum I/O; secure the PCB manually. Ignoring confirmation alone does not disable output or add a wait. Only the separate Full cycle button commands vacuum OFF at seated arrival, using the inverse ON level. Other cycles, cancellation and Manual exit do not release vacuum; commission controller reset/stop output behavior separately.')
        io_help.setWordWrap(True)
        form.addRow(io_help)
        self.preload = QPushButton('Preload production Lua + route (no motion/I/O)')
        form.addRow(self.preload)
        self.runtime = QLabel('Not preloaded in this Studio session. Exact QX firmware compatibility requires the probe.')
        self.runtime.setWordWrap(True)
        form.addRow(self.runtime)
        self._loading = False
        for w in (self.mode, self.output_bank, self.input_bank, self.active_level, self.confirmed_level):
            w.currentIndexChanged.connect(self._changed)
        for w in (self.port, self.socket_id, self.output_channel, self.input_channel, self.timeout_ms, self.dwell_ms,
                  self.planning_position_tolerance_mm, self.planning_angle_tolerance_deg):
            w.valueChanged.connect(self._changed)
        for w in (self.enabled, self.ignore_confirmation):
            w.toggled.connect(self._changed)
        self.host.editingFinished.connect(self._changed)

    @staticmethod
    def tolerance(value):
        w = QDoubleSpinBox(); w.setDecimals(2); w.setRange(.05, .50); w.setSingleStep(.01); w.setValue(value)
        return w

    @staticmethod
    def number(lo, hi, value):
        w = QSpinBox(); w.setRange(lo, hi); w.setValue(value)
        return w

    @staticmethod
    def bank():
        w = QComboBox(); w.addItems(['Control box', 'Tool']); return w

    @staticmethod
    def level():
        w = QComboBox(); w.addItems(['0 (logical OFF)', '1 (logical ON)']); w.setCurrentIndex(1); return w

    def _changed(self, *_):
        self.output_channel.setMaximum(1 if self.output_bank.currentIndex() else 15)
        self.input_channel.setMaximum(1 if self.input_bank.currentIndex() else 15)
        if not self._loading:
            self.runtime.setText('Settings changed: preload/check compatibility before Lua execution.')
            self.changed.emit()

    def config(self):
        io = {k: getattr(self, k).value() for k in ('output_channel', 'input_channel', 'timeout_ms', 'dwell_ms')}
        io.update({k: getattr(self, k).currentIndex() for k in ('output_bank', 'input_bank', 'active_level', 'confirmed_level')})
        io.update(enabled=self.enabled.isChecked(), ignore_confirmation=self.ignore_confirmation.isChecked())
        return settings(dict(host=self.host.text().strip(), port=self.port.value(), socket_id=self.socket_id.value(), vacuum=io,
                             planning_position_tolerance_mm=self.planning_position_tolerance_mm.value(),
                             planning_angle_tolerance_deg=self.planning_angle_tolerance_deg.value()))

    def load(self, data):
        self._loading = True
        try:
            cfg = settings(data.get('lua'))
            self.mode.setCurrentIndex(1 if data.get('execution_mode') == 'lua' else 0)
            self.host.setText(cfg['host']); self.port.setValue(cfg['port']); self.socket_id.setValue(cfg['socket_id'])
            self.planning_position_tolerance_mm.setValue(cfg['planning_position_tolerance_mm'])
            self.planning_angle_tolerance_deg.setValue(cfg['planning_angle_tolerance_deg'])
            for k, v in cfg['vacuum'].items():
                w = getattr(self, k)
                if isinstance(w, QCheckBox): w.setChecked(v)
                elif isinstance(w, QComboBox): w.setCurrentIndex(v)
                else: w.setValue(v)
        finally:
            self._loading = False
