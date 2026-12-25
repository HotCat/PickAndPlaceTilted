"""Teach two OCR/CAD regions without sending robot commands."""

import copy
from difflib import SequenceMatcher
import hashlib
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import Qt, QThread, Signal, QTimer
from PySide6.QtGui import QColor, QImage, QPixmap, QPen, QPolygonF
from PySide6.QtCore import QPointF
from PySide6.QtWidgets import (
    QDialog,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QLabel,
    QFormLayout,
    QComboBox,
    QLineEdit,
    QDoubleSpinBox,
    QGraphicsView,
    QGraphicsScene,
    QSplitter,
    QMessageBox,
    QCheckBox,
)

from .silkscreen import (
    rectangles,
    normalized,
    recognize,
    estimate_silkscreen_pose,
    validate_recipe,
    SCHEMA,
    DEFAULT_REVISION,
)


class OcrJob(QThread):
    succeeded = Signal(object)
    failed = Signal(str)

    def __init__(self, frame, intrinsics, board, recipe, evaluate, parent=None):
        super().__init__(parent)
        self.frame, self.intrinsics, self.board = frame, intrinsics, board
        self.recipe, self.evaluate = copy.deepcopy(recipe), evaluate

    def run(self):
        try:
            result = None
            if self.evaluate:
                # Test exactly the detector used in production, including its
                # geometric checks; never approve a weaker editor fit.
                result = estimate_silkscreen_pose(
                    self.frame, self.board, self.intrinsics, self.recipe, ocr=recognize
                )
                lines = result['diagnostics']['ocr_lines']
                image = result['overlay']
            else:
                image = self.intrinsics.undistort_image(self.frame)
                lines = recognize(image)
            if image.ndim == 2:
                image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            else:
                image = image.copy()
            for i, line in enumerate(lines):
                q = np.rint(line['box']).astype('int32')
                cv2.polylines(image, [q], True, (0, 220, 255), 2)
                cv2.putText(
                    image,
                    str(i + 1),
                    tuple(q[0]),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 220, 255),
                    2,
                )
            self.succeeded.emit(dict(image=image, lines=lines, result=result))
        except Exception as exc:
            self.failed.emit(str(exc))


class SilkscreenWindow(QDialog):
    saved = Signal(object, str)

    def __init__(self, camera):
        super().__init__(camera, Qt.Window)
        self.camera = camera
        self.board = camera._pcb_board
        self.path = ''
        self.regions = []
        self.frame = None
        self.job = None
        self.pending = False
        self.closing = False
        self.verified = None
        self.lines = []
        self.setWindowTitle(
            'Primary silkscreen fiducials · PaddleOCR CPU / 首次定位丝印基准'
        )
        self.setWindowModality(Qt.ApplicationModal)
        self.resize(1180, 850)
        layout = QVBoxLayout(self)
        intro = QLabel(
            'Select the FEITIAN and revision rectangles in CAD. Capture calculates the PCB center and rotation; inspect the overlay and click Save. '
            'Full-frame geometry matching ignores unreadable text and recognition confidence by default. No robot motion. '
            'Changing this recipe requires a new pickup template and nozzle target. Secondary correction stays unchanged.\n'
            '选择两个丝印矩形，采集后自动计算中心及角度；检查叠加图后保存。默认仅匹配框的几何关系，不要求文字可读。首次取料模板及吸嘴目标需重新示教。'
        )
        intro.setWordWrap(True)
        layout.addWidget(intro)
        self.path_label = QLabel(
            'Both vision stages use the main production CAD / 两阶段共用生产 CAD'
        )
        layout.addWidget(self.path_label)
        panels = QSplitter()
        self.scene = QGraphicsScene(self)
        self.cad_view = QGraphicsView(self.scene)
        self.cad_view.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.cad_view.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        panels.addWidget(self.cad_view)
        self.image = QLabel('Capture a native frame / 采集原始图像')
        self.image.setAlignment(Qt.AlignCenter)
        self.image.setMinimumSize(500, 320)
        panels.addWidget(self.image)
        layout.addWidget(panels, 1)
        form = QFormLayout()
        self.regions_combo = []
        self.hints = []
        self.detected = []
        self.use_buttons = []
        for name, default in [
            ('FEITIAN', 'FEITIAN'),
            ('Revision / 版本', DEFAULT_REVISION),
        ]:
            line = QHBoxLayout()
            combo = QComboBox()
            hint = QLineEdit(default)
            detected = QComboBox()
            detected.setMinimumWidth(220)
            use = QPushButton('Use OCR text')
            use.clicked.connect(
                lambda _=False, h=hint, d=detected: h.setText(
                    d.currentData() or h.text()
                )
            )
            line.addWidget(combo)
            line.addWidget(hint, 1)
            line.addWidget(detected)
            line.addWidget(use)
            form.addRow(name, line)
            self.regions_combo.append(combo)
            self.hints.append(hint)
            self.detected.append(detected)
            self.use_buttons.append(use)
            combo.currentIndexChanged.connect(self.invalidate)
            hint.textChanged.connect(self.invalidate)
        self.require_text = QCheckBox(
            'Require FEITIAN text match (optional) / 要求标志文字匹配（可选）'
        )
        self.require_text.setToolTip(
            'Leave unchecked for glare/blur: match both CAD regions by geometry over the full FOV.'
        )
        self.require_text.toggled.connect(self.invalidate)
        form.addRow(self.require_text)
        self.confidence = QDoubleSpinBox()
        self.confidence.setRange(0.1, 1.0)
        self.confidence.setSingleStep(0.05)
        self.confidence.setValue(0.45)
        self.similarity = QDoubleSpinBox()
        self.similarity.setRange(0.2, 1.0)
        self.similarity.setSingleStep(0.05)
        self.similarity.setValue(0.45)
        self.fit = QDoubleSpinBox()
        self.fit.setRange(0.05, 2.0)
        self.fit.setSingleStep(0.05)
        self.fit.setValue(0.6)
        self.fit.setSuffix(' mm')
        form.addRow('FEITIAN OCR confidence / 标志置信度', self.confidence)
        form.addRow('FEITIAN text similarity / 标志文字相似度', self.similarity)
        form.addRow('Maximum coarse CAD fit RMS / 粗定位拟合误差', self.fit)
        for widget in (self.confidence, self.similarity, self.fit):
            widget.valueChanged.connect(self.invalidate)
        layout.addLayout(form)
        self.save_hint = QLabel(
            'Capture to calculate a pose, then inspect the overlay and save. / 采集计算后，检查叠加图并保存。'
        )
        self.save_hint.setWordWrap(True)
        layout.addWidget(self.save_hint)
        buttons = QHBoxLayout()
        self.capture = QPushButton('Capture + locate PCB / 采集并定位 PCB')
        self.evaluate = QPushButton('Test coarse registration / 测试粗定位')
        self.save = QPushButton(
            'Save to current production profile / 保存到当前生产配置'
        )
        self.capture.clicked.connect(self.capture_frame)
        self.evaluate.clicked.connect(self.test)
        self.save.clicked.connect(self.save_recipe)
        for w in (self.capture, self.evaluate, self.save):
            buttons.addWidget(w)
        layout.addLayout(buttons)
        self.status = QLabel('CPU service: tcp://127.0.0.1:5555')
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.setStyleSheet(
            'QWidget{background:#252d38;color:#edf1f7} QLineEdit,QComboBox,QDoubleSpinBox{background:#151d27;color:#edf1f7;padding:4px} QPushButton{background:#34485b;color:#edf1f7;padding:7px} QPushButton:disabled{color:#82909d} QGraphicsView{background:#151d27}'
        )
        camera.snapshot_ready.connect(self.accept_frame)
        camera.worker.message.connect(self.camera_message)
        existing = getattr(camera, '_pcb_primary_registration', None)
        path = camera._pcb_dxf_path
        if path:
            try:
                self.load_dxf(path, existing)
            except Exception as exc:
                self.status.setText(
                    str(exc)
                    + ' — choose the PCB DXF containing the silkscreen rectangles in main-window Profile setup.'
                )
        self.refresh()

    def invalidate(self, *_):
        self.verified = None
        self.refresh()

    def refresh(self, *_):
        idle = self.job is None and not self.pending
        self.capture.setEnabled(idle and self.camera._is_open and not self.camera._busy)
        self.evaluate.setEnabled(idle and self.frame is not None and bool(self.regions))
        ready = idle and self.verified is not None
        self.save.setEnabled(ready)
        reason = (
            'Busy capturing/calculating; save becomes available when the pose is ready.'
            if not idle
            else (
                'Pose ready. Inspect the overlay, then click Save.'
                if ready
                else 'Save unavailable: capture or test a successful pose after changing the recipe.'
            )
        )
        self.save_hint.setText(reason)
        self.save.setToolTip(reason)
        for w in [
            *self.regions_combo,
            *self.hints,
            *self.use_buttons,
            self.require_text,
            self.fit,
        ]:
            w.setEnabled(idle)
        self.confidence.setEnabled(idle and self.require_text.isChecked())
        self.similarity.setEnabled(idle and self.require_text.isChecked())

    def load_dxf(self, path, existing=None):
        regions = rectangles(
            path, self.board, self.camera.pcb_layer_combo.currentText()
        )
        self.path = str(path)
        self.regions = regions
        self.path_label.setText('Shared production CAD: ' + str(path))
        self.scene.clear()
        pen = QPen(QColor('#8b9bad'))
        pen.setWidthF(0.05)
        for piece in self.board.outline:
            self.scene.addPolygon(
                QPolygonF([QPointF(float(x), float(-y)) for x, y in piece]), pen
            )
        for i, r in enumerate(regions):
            q = np.asarray(r['quad_mm'])
            p = QPen(QColor('#ffd24a'))
            p.setWidthF(0.07)
            self.scene.addPolygon(
                QPolygonF([QPointF(float(x), float(-y)) for x, y in q]), p
            )
            t = self.scene.addText(f'R{i+1}')
            t.setDefaultTextColor(QColor('#ffd24a'))
            t.setScale(0.06)
            t.setPos(float(q[0, 0]), float(-q[0, 1] - 1))
        self.fit_cad_view()
        indices = sorted(range(len(regions)), key=lambda i: regions[i]['width_mm'])
        for i, combo in enumerate(self.regions_combo):
            combo.clear()
            for j, r in enumerate(regions):
                combo.addItem(
                    f'R{j+1}: {r["width_mm"]:.2f} × {r["height_mm"]:.2f} mm', j
                )
            combo.setCurrentIndex(indices[i])
            if existing:
                saved = existing['fiducials'][i]
                for j, r in enumerate(regions):
                    if r['handle'] == saved['handle'] and r['layer'] == saved['layer']:
                        combo.setCurrentIndex(j)
                self.hints[i].setText(saved['text'])
        if existing:
            self.require_text.setChecked(
                existing['fiducials'][0].get('match_text', False)
            )
            self.confidence.setValue(existing.get('min_confidence', 0.45))
            self.similarity.setValue(existing.get('text_similarity', 0.45))
            self.fit.setValue(existing.get('max_fit_mm', 0.6))
        self.invalidate()

    def fit_cad_view(self):
        self.cad_view.fitInView(self.scene.itemsBoundingRect(), Qt.KeepAspectRatio)

    def showEvent(self, event):
        super().showEvent(event)
        QTimer.singleShot(0, self.fit_cad_view)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.fit_cad_view()

    def recipe(self):
        selected = [
            dict(
                self.regions[c.currentIndex()],
                text=h.text(),
                match_text=(i == 0 and self.require_text.isChecked()),
            )
            for i, (c, h) in enumerate(zip(self.regions_combo, self.hints))
        ]
        recipe = dict(
            schema=SCHEMA,
            board_origin_mm=self.board.origin.tolist(),
            fiducials=selected,
            endpoint='tcp://127.0.0.1:5555',
            dispatch='cpu',
            min_confidence=self.confidence.value(),
            text_similarity=self.similarity.value(),
            max_fit_mm=self.fit.value(),
            timeout_ms=8000,
            cad_sha256=hashlib.sha256(Path(self.path).read_bytes()).hexdigest(),
        )
        return validate_recipe(recipe, self.board)

    def capture_frame(self):
        self.pending = True
        self.invalidate()
        self.status.setText('Capturing a fresh native frame…')
        self.refresh()
        try:
            self.camera.capture_snapshot()
        except Exception as exc:
            self.pending = False
            self.status.setText(str(exc))
            self.refresh()

    def accept_frame(self, frame):
        if not self.pending:
            return
        self.pending = False
        self.frame = frame.copy()
        self.start(bool(self.regions))

    def camera_message(self, message):
        if self.pending and message.startswith('Snapshot failed:'):
            self.pending = False
            self.status.setText(message)
            self.refresh()

    def test(self):
        self.start(True)

    def start(self, evaluate):
        try:
            if self.job:
                return
            self.verified = None
            recipe = self.recipe() if evaluate else None
            from .planar_affine import CameraIntrinsics

            intrinsics = CameraIntrinsics.load(
                self.camera._pcb_intrinsics.path,
                self.camera._camera_intrinsic_identity(),
            )
            self.job = OcrJob(
                self.frame, intrinsics, self.board, recipe, evaluate, self
            )
            self.job.succeeded.connect(self.success)
            self.job.failed.connect(self.failure)
            self.job.finished.connect(self.finished_job)
            self.status.setText('Running PaddleOCR on CPU…')
            self.refresh()
            self.job.start()
        except Exception as exc:
            self.status.setText(str(exc))
            self.refresh()

    def success(self, payload):
        self.lines = payload['lines']
        for index, combo in enumerate(self.detected):
            combo.clear()
            for i, line in enumerate(self.lines):
                combo.addItem(
                    f'{i+1}: {line["text"]} ({line["score"]:.2f})', line['text']
                )
            matched = (
                (payload.get('result') or {})
                .get('diagnostics', {})
                .get('matched_text', [])
            )
            target = (
                matched[index] if len(matched) > index else self.hints[index].text()
            )
            if self.lines:
                best = max(
                    range(len(self.lines)),
                    key=lambda i: SequenceMatcher(
                        None, normalized(target), normalized(self.lines[i]['text'])
                    ).ratio(),
                )
                combo.setCurrentIndex(best)
        image = payload['image']
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        q = QImage(
            rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888
        ).copy()
        self.image.setPixmap(
            QPixmap.fromImage(q).scaled(
                640, 430, Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
        )
        if payload['result']:
            self.verified = copy.deepcopy(self.job.recipe)
            r = payload['result']
            self.status.setText(
                f'Coarse fit ({r["diagnostics"]["matching_mode"]}): RMS {r["diagnostics"]["fit_rms_mm"]:.3f} mm; center {r["center_px"]}; angle {r["angle_deg"]:.2f}°. Inspect overlay, then Save.'
            )
        else:
            self.status.setText(
                'Detected text: ' + ' | '.join(x['text'] for x in self.lines)
            )

    def failure(self, error):
        self.verified = None
        self.status.setText('OCR registration failed: ' + error)

    def finished_job(self):
        job, self.job = self.job, None
        job.deleteLater()
        self.refresh()
        if self.closing:
            self.close()

    def save_recipe(self):
        try:
            recipe = self.recipe()
            if self.job is not None or recipe != self.verified:
                raise ValueError(
                    'Capture or test this recipe successfully, inspect the overlay, then save'
                )
            name = self.camera._active_production_profile
            if name:
                previous = self.camera._pcb_primary_registration
                self.camera._pcb_primary_registration = recipe
                if not self.camera._save_production_profile(name):
                    self.camera._pcb_primary_registration = previous
                    raise ValueError(self.camera.production_profile_info.text())
                path = str(self.camera._production_store().asset_path(name, 'cad'))
            else:
                path = self.path
            self.saved.emit(recipe, path)
            message = (
                'Saved to ' + name
                if name
                else 'Recipe ready; use Save as… in the main window to create a production profile'
            )
            self.status.setText(
                message
                + '. Re-teach pickup template and nozzle target. A changed CAD also requires reviewing/reteaching the secondary baseline and placement checkpoint.'
            )
        except Exception as exc:
            QMessageBox.warning(self, 'Silkscreen save failed', str(exc))

    def cleanup(self):
        if getattr(self, 'disconnected', False):
            return
        self.disconnected = True
        self.camera.snapshot_ready.disconnect(self.accept_frame)
        self.camera.worker.message.disconnect(self.camera_message)

    def reject(self):
        if self.job:
            self.closing = True
            return
        self.cleanup()
        super().reject()

    def closeEvent(self, event):
        if self.job:
            self.closing = True
            event.ignore()
            return
        self.cleanup()
        super().closeEvent(event)
