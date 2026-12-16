"""Select fixture holes and matched CAD/image probe-pad anchors."""

from __future__ import annotations

import json
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np
import cv2
from PySide6.QtCore import QPointF, QRectF, Qt, Signal, QTimer
from PySide6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSplitter,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from pcbvision.cad import BoardModel, load_board
from pcbvision.registration import SIFTReference, pose_matrix
from tools.align_pcb_cad import detect_anchor_centers, fit_similarity, _local_circle_center


DEFAULT_DXF = "/home/hotcat/Downloads/uploadPCB/H98_simple.dxf"
DEFAULT_IMAGE = "/home/hotcat/Downloads/uploadPCB/Image_20261109165458976.bmp"
SLOT_NAMES = ("A1", "A2", "A3", "A4")
SLOT_COLORS = ("#e4572e", "#2e86de", "#2a9d65", "#b04acb")
REGISTRATION_RECIPE = (
    "Probe-pad registration: pair at least two distinct CAD probe-pad centers with "
    "their centers in this image. The fit uses only those probe pairs; fixture holes "
    "are predictions for visual reference and never gate or adjust the fit."
)


def default_template_path(cad_path: Path, suffix: str) -> Path:
    """Return a CAD-specific default location for reusable vision templates."""
    data_home = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local/share"))
    safe_stem = re.sub(r"[^A-Za-z0-9_.-]+", "-", cad_path.stem).strip("-.") or "board"
    directory = data_home / "pickplace-workbench" / "pcb-templates"
    directory.mkdir(parents=True, exist_ok=True)
    return directory / f"{safe_stem}{suffix}"


class CADCanvas(QWidget):
    feature_clicked = Signal(int)
    assignments_changed = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(560, 420)
        self.setMouseTracking(True)
        self.setToolTip("Use Pair a probe pad, then click CAD and image centers")
        self.board: BoardModel | None = None
        self.assignments: dict[int, int] = {}
        self.active_slot = 0
        self.scale = 1.0
        self.center = np.zeros(2)
        self._panning = False
        self._last_pos = QPointF()
        self.selecting_feature = False
        self.pending_feature: int | None = None
        self.extra_anchors = []

    def set_board(self, board: BoardModel):
        self.board = board
        self.assignments.clear()
        self.fit_board()
        self.update()

    def fit_board(self):
        if self.board is None:
            return
        w, h = max(self.width(), 1), max(self.height(), 1)
        sx = (w - 70) / max(float(self.board.size[0]), 1e-6)
        sy = (h - 70) / max(float(self.board.size[1]), 1e-6)
        self.scale = min(sx, sy)
        self.center = self.board.size / 2.0
        self.update()

    def world_to_screen(self, point):
        x = (float(point[0]) - self.center[0]) * self.scale + self.width() / 2
        y = -(float(point[1]) - self.center[1]) * self.scale + self.height() / 2
        return QPointF(x, y)

    def screen_to_world(self, point):
        x = (point.x() - self.width() / 2) / self.scale + self.center[0]
        y = -(point.y() - self.height() / 2) / self.scale + self.center[1]
        return np.array([x, y])

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor("#171b20"))
        if self.board is None:
            painter.setPen(QColor("#aeb7c2"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Open an H98 DXF to begin")
            return

        outline_pen = QPen(QColor("#d7dce2"), 1.6)
        painter.setPen(outline_pen)
        painter.setBrush(Qt.NoBrush)
        path = QPainterPath()
        first = True
        for segment in self.board.outline:
            for point in segment:
                qpoint = self.world_to_screen(point)
                if first:
                    path.moveTo(qpoint)
                    first = False
                else:
                    path.lineTo(qpoint)
        painter.drawPath(path)

        assigned_holes = {hole_idx: slot for slot, hole_idx in self.assignments.items()}
        for index, (center, radius) in enumerate(zip(self.board.holes, self.board.radii)):
            screen = self.world_to_screen(center)
            radius_px = max(float(radius) * self.scale, 5.0)
            slot = assigned_holes.get(index)
            color = QColor(SLOT_COLORS[slot]) if slot is not None else QColor("#f2c14e")
            painter.setPen(QPen(color, 2.3 if slot is not None else 1.8))
            painter.setBrush(QColor(color.red(), color.green(), color.blue(), 35))
            painter.drawEllipse(screen, radius_px, radius_px)
            painter.setBrush(color)
            painter.drawEllipse(screen, 2.8, 2.8)
            label = SLOT_NAMES[slot] if slot is not None else f"H{index + 1}"
            painter.setPen(QPen(color, 1))
            painter.drawText(screen + QPointF(10, -8), label)

        used_features = {item["feature_index"] for item in self.extra_anchors}
        for index, feature in enumerate(self.board.circle_features):
            screen = self.world_to_screen(feature.center)
            color = QColor("#f06cae") if index in used_features else QColor("#57c7c2")
            if index == self.pending_feature:
                color = QColor("#ffe66d")
            painter.setPen(QPen(color, 1.4))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(screen, max(float(feature.radius) * self.scale, 3),
                               max(float(feature.radius) * self.scale, 3))
            painter.setBrush(color)
            painter.drawEllipse(screen, 2.2, 2.2)
            painter.setPen(QPen(color, 1))
            painter.drawText(screen + QPointF(5, 12), f"C{index + 1}")

        for anchor_index, anchor in enumerate(self.extra_anchors):
            screen = self.world_to_screen(anchor["cad_center"])
            color = QColor(SLOT_COLORS[anchor_index % len(SLOT_COLORS)])
            painter.setPen(QPen(color, 2))
            painter.drawLine(screen + QPointF(-5, 0), screen + QPointF(5, 0))
            painter.drawLine(screen + QPointF(0, -5), screen + QPointF(0, 5))

        painter.setPen(QColor("#aeb7c2"))
        painter.drawText(12, 22, f"{self.board.size[0]:.3f} x {self.board.size[1]:.3f} mm")

    def mousePressEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = True
            self._last_pos = event.position()
            return
        if event.button() != Qt.LeftButton or self.board is None:
            return
        point = event.position()
        feature_points = [self.world_to_screen(feature.center)
                          for feature in self.board.circle_features]
        feature_distances = [np.hypot(p.x() - point.x(), p.y() - point.y())
                             for p in feature_points]
        candidates = [self.world_to_screen(center) for center in self.board.holes]
        distances = [np.hypot(p.x() - point.x(), p.y() - point.y()) for p in candidates]
        if feature_distances:
            index = int(np.argmin(feature_distances))
            if feature_distances[index] <= 18 and (
                self.selecting_feature or feature_distances[index] < min(distances)
            ):
                self.feature_clicked.emit(index)
                return
        if self.selecting_feature:
            return
        index = int(np.argmin(distances))
        if distances[index] <= 22:
            for slot, old_index in tuple(self.assignments.items()):
                if old_index == index:
                    del self.assignments[slot]
            self.assignments[self.active_slot] = index
            self.update()
            self.assignments_changed.emit()

    def mouseMoveEvent(self, event):
        if self._panning:
            pos = event.position()
            delta = pos - self._last_pos
            self.center[0] -= delta.x() / self.scale
            self.center[1] += delta.y() / self.scale
            self._last_pos = pos
            self.update()

    def mouseReleaseEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = False

    def wheelEvent(self, event):
        if self.board is None:
            return
        before = self.screen_to_world(event.position())
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        self.scale = min(max(self.scale * factor, 1.0), 100000.0)
        after = self.screen_to_world(event.position())
        self.center += before - after
        self.update()

    def resizeEvent(self, event):
        if self.board is not None and self.scale <= 1:
            self.fit_board()
        super().resizeEvent(event)


class CameraImageCanvas(QWidget):
    point_clicked = Signal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(420, 360)
        self.setToolTip("Wheel to zoom, right or middle drag to pan, left-click an image point")
        self.image = QImage()
        self.zoom = 1.0
        self.pan = QPointF()
        self._panning = False
        self._last_pos = QPointF()

    def set_bgr_image(self, image):
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        self.image = QImage(rgb.data, w, h, rgb.strides[0], QImage.Format_RGB888).copy()
        self.update()

    def image_rect(self):
        if self.image.isNull():
            return QRectF()
        bounds = self.rect().adjusted(12, 12, -12, -12)
        fit = min(bounds.width() / self.image.width(), bounds.height() / self.image.height())
        width = self.image.width() * fit * self.zoom
        height = self.image.height() * fit * self.zoom
        return QRectF((self.width() - width) / 2 + self.pan.x(),
                      (self.height() - height) / 2 + self.pan.y(), width, height)

    def mousePressEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = True
            self._last_pos = event.position()
        elif event.button() == Qt.LeftButton and not self.image.isNull():
            rect = self.image_rect()
            if rect.contains(event.position()):
                x = (event.position().x() - rect.left()) / rect.width() * self.image.width()
                y = (event.position().y() - rect.top()) / rect.height() * self.image.height()
                self.point_clicked.emit(x, y)

    def mouseMoveEvent(self, event):
        if self._panning:
            pos = event.position()
            self.pan += pos - self._last_pos
            self._last_pos = pos
            self.update()

    def mouseReleaseEvent(self, event):
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self._panning = False

    def wheelEvent(self, event):
        if self.image.isNull():
            return
        pos = event.position()
        old_rect = self.image_rect()
        image_x = (pos.x() - old_rect.left()) / old_rect.width()
        image_y = (pos.y() - old_rect.top()) / old_rect.height()
        self.zoom = min(max(self.zoom * (1.2 if event.angleDelta().y() > 0 else 1 / 1.2), 1.0), 16.0)
        new_rect = self.image_rect()
        target_left = pos.x() - image_x * new_rect.width()
        target_top = pos.y() - image_y * new_rect.height()
        self.pan += QPointF(target_left - new_rect.left(), target_top - new_rect.top())
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor("#171b20"))
        if self.image.isNull():
            painter.setPen(QColor("#aeb7c2"))
            painter.drawText(self.rect(), Qt.AlignCenter, "Open a camera image")
            return
        painter.drawImage(self.image_rect(), self.image)


class HoleSelector(QMainWindow):
    closed = Signal()
    probe_pose_ready = Signal(object)
    sift_reference_ready = Signal(object)
    anchor_recipe_ready = Signal(object)

    def __init__(self, initial_path: str | None = None, initial_image: str | None = None,
                 snapshot_callback=None, intrinsics=None, initial_layer="KEEPOUTLAYER"):
        super().__init__()
        self.setWindowTitle("PCB Fixture Hole Selector")
        self.resize(1500, 780)
        self.board: BoardModel | None = None
        self.cad_path: Path | None = None
        self.image_path: Path | None = None
        self.image_source = ""
        self.gray_image: np.ndarray | None = None
        self.source_bgr_image: np.ndarray | None = None
        self.camera_window = None
        self._closing_after_camera = False
        self.snapshot_callback = snapshot_callback
        self.intrinsics = intrinsics
        self.initial_layer = initial_layer
        self.sift_reference = None
        self.last_registration_matrix = None
        # The last verified CAD-to-image transform is a reusable seed for a
        # subsequent camera frame. It is intentionally kept when the image is
        # replaced; only the per-frame measurements are cleared.
        self.template_matrix = None
        self.extra_anchors = []
        self.pending_feature: int | None = None
        self.canvas = CADCanvas(self)
        self.image_canvas = CameraImageCanvas(self)
        self.canvas.feature_clicked.connect(self._on_cad_feature_clicked)
        self.canvas.assignments_changed.connect(self.update_assignments)
        self.image_canvas.point_clicked.connect(self._on_image_point_clicked)
        self.slot_combo = QComboBox()
        self.slot_combo.addItems(SLOT_NAMES)
        self.slot_combo.currentIndexChanged.connect(self._set_active_slot)
        self.assignment_list = QListWidget()
        self.assignment_list.setMinimumWidth(275)
        self.open_button = QPushButton("Open DXF…")
        self.open_button.clicked.connect(self.open_dialog)
        self.fit_button = QPushButton("Fit drawing")
        self.fit_button.clicked.connect(self.canvas.fit_board)
        self.clear_button = QPushButton("Clear active")
        self.clear_button.clicked.connect(self.clear_active)
        self.clear_all_button = QPushButton("Clear all")
        self.clear_all_button.clicked.connect(self.clear_all)
        self.save_button = QPushButton("Save anchor recipe…")
        self.save_button.setEnabled(False)
        self.save_button.clicked.connect(self.save_dialog)
        self.load_recipe_button = QPushButton("Load anchor recipe…")
        self.load_recipe_button.clicked.connect(self.load_recipe_dialog)
        self.open_image_button = QPushButton("Open camera image…")
        self.open_image_button.clicked.connect(self.open_image_dialog)
        self.capture_camera_button = QPushButton("Capture current camera frame")
        self.capture_camera_button.clicked.connect(self._capture_camera_frame)
        self.capture_camera_button.setVisible(snapshot_callback is not None)
        self.camera_button = QPushButton("Hikvision camera…")
        self.camera_button.clicked.connect(self.show_camera_window)
        self.register_button = QPushButton("Register CAD to image")
        self.register_button.setEnabled(False)
        self.register_button.clicked.connect(self.run_registration)
        self.runtime_label = QLabel("Vision algorithm: —")
        self.recipe_label = QLabel(REGISTRATION_RECIPE)
        self.recipe_label.setWordWrap(True)
        self.recipe_label.setMaximumWidth(330)
        self.reference_label = QLabel("SIFT reference: none. Register first, then Teach to create one in memory.")
        self.reference_label.setWordWrap(True)
        self.reference_label.setMaximumWidth(330)
        self.teach_reference_button = QPushButton("Teach SIFT from verified overlay (create in memory)")
        self.teach_reference_button.setToolTip(
            "Creates the SIFT template in memory from the current verified overlay; it does not create a file."
        )
        self.teach_reference_button.setEnabled(False)
        self.teach_reference_button.clicked.connect(self.teach_sift_reference)
        self.save_reference_button = QPushButton("Save SIFT reference .npz…")
        self.save_reference_button.setToolTip(
            "Writes the in-memory SIFT template to an .npz file. Teach first."
        )
        self.save_reference_button.setEnabled(False)
        self.save_reference_button.clicked.connect(self.save_sift_dialog)
        self.load_reference_button = QPushButton("Load SIFT reference .npz…")
        self.load_reference_button.setToolTip(
            "Reads a previously saved .npz SIFT template and restores its reference pose."
        )
        self.load_reference_button.clicked.connect(self.load_sift_dialog)
        self.clear_reference_button = QPushButton("Clear SIFT reference (keep probe recipe)")
        self.clear_reference_button.setToolTip(
            "Removes the SIFT template from memory. CAD probe-pad selections and the verified overlay remain."
        )
        self.clear_reference_button.setEnabled(False)
        self.clear_reference_button.clicked.connect(self.clear_sift_reference)
        self.selection_help = QLabel(
            "Pair at least two distinct CAD probe pads with their centers in the image, then register."
        )
        self.selection_help.setWordWrap(True)
        self.selection_help.setMaximumWidth(330)
        self.add_extra_button = QPushButton("Pair a probe pad")
        self.add_extra_button.setCheckable(True)
        self.add_extra_button.toggled.connect(self._toggle_extra_selection)
        self.extra_anchor_list = QListWidget()
        self.extra_anchor_list.setMaximumHeight(145)
        self.remove_extra_button = QPushButton("Remove selected pair")
        self.remove_extra_button.clicked.connect(self.remove_extra_anchor)

        # The four fixture-hole slots remain hidden. Probe selections and SIFT
        # references are the reusable template controls for this workflow.
        self.save_button.setText("Save anchor recipe…")
        self.load_recipe_button.setText("Load anchor recipe…")
        for widget in (self.slot_combo, self.assignment_list, self.clear_button):
            widget.hide()

        controls = QVBoxLayout()
        controls.addWidget(self.open_button)
        controls.addWidget(self.open_image_button)
        controls.addWidget(self.capture_camera_button)
        controls.addWidget(self.camera_button)
        controls.addWidget(self.register_button)
        controls.addWidget(self.runtime_label)
        controls.addWidget(self.recipe_label)
        controls.addWidget(self.reference_label)
        controls.addWidget(self.teach_reference_button)
        reference_buttons = QHBoxLayout()
        reference_buttons.addWidget(self.save_reference_button)
        reference_buttons.addWidget(self.load_reference_button)
        controls.addLayout(reference_buttons)
        controls.addWidget(self.clear_reference_button)
        self.sift_workflow_info = QLabel(
            "SIFT workflow: 1) Register CAD to image → 2) Teach creates an in-memory template → "
            "3) Save writes the .npz file. Load restores a saved .npz on a later session."
        )
        self.sift_workflow_info.setWordWrap(True)
        controls.addWidget(self.sift_workflow_info)
        recipe_buttons = QHBoxLayout()
        recipe_buttons.addWidget(self.save_button)
        recipe_buttons.addWidget(self.load_recipe_button)
        controls.addLayout(recipe_buttons)
        self.template_storage_info = QLabel(
            "Anchor recipe saves CAD probe-pad identities. SIFT reference saves image features + the verified pose. "
            "Defaults: ~/.local/share/pickplace-workbench/pcb-templates/"
        )
        self.template_storage_info.setWordWrap(True)
        controls.addWidget(self.template_storage_info)
        controls.addWidget(QLabel("Probe-pad pairs (at least two)"))
        controls.addWidget(self.add_extra_button)
        controls.addWidget(self.selection_help)
        controls.addWidget(self.extra_anchor_list)
        controls.addWidget(self.remove_extra_button)
        controls.addWidget(self.fit_button)
        controls.addWidget(self.clear_all_button)

        views = QSplitter(Qt.Horizontal)
        views.addWidget(self.canvas)
        views.addWidget(self.image_canvas)
        views.setStretchFactor(0, 1)
        views.setStretchFactor(1, 1)

        root = QHBoxLayout()
        root.addWidget(views, 1)
        controls_widget = QWidget()
        controls_widget.setLayout(controls)
        controls_scroll = QScrollArea()
        controls_scroll.setWidgetResizable(True)
        controls_scroll.setWidget(controls_widget)
        controls_scroll.setMinimumWidth(355)
        controls_scroll.setMaximumWidth(430)
        root.addWidget(controls_scroll)
        container = QWidget()
        container.setLayout(root)
        self.setCentralWidget(container)
        self.statusBar().showMessage("No CAD loaded")
        if initial_path:
            self.load_path(initial_path, self.initial_layer)
        if initial_image:
            self.load_image(initial_image)

    def _set_active_slot(self, index):
        self.canvas.active_slot = index

    def open_dialog(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open H98 DXF", "", "DXF files (*.dxf);;All files (*)")
        if path:
            self.load_path(path)

    def open_image_dialog(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Open camera image", "", "Images (*.bmp *.png *.jpg *.jpeg *.tif *.tiff);;All files (*)"
        )
        if path:
            self.load_image(path)

    def _capture_camera_frame(self):
        if self.snapshot_callback is None:
            return
        try:
            self.snapshot_callback()
            self.selection_help.setText('Capturing a fresh native camera frame…')
        except Exception as exc:
            self.selection_help.setText(f'Camera capture unavailable: {exc}')

    def load_image(self, path):
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            QMessageBox.critical(self, "Could not load image", f"Could not read image: {path}")
            return
        self._set_source_image(image, Path(path).name, Path(path))

    def load_camera_frame(self, frame):
        self._set_source_image(frame, f"Hikvision snapshot {datetime.now():%H:%M:%S.%f}")

    def _set_source_image(self, image, source, path=None):
        if image.dtype != np.uint8 or image.ndim not in (2, 3) or (image.ndim == 3 and image.shape[2] != 3):
            raise ValueError("Expected an 8-bit monochrome or BGR camera image")
        if self.intrinsics is not None:
            image = self.intrinsics.undistort_image(image)
        self.source_bgr_image = (cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy())
        self.gray_image = cv2.cvtColor(self.source_bgr_image, cv2.COLOR_BGR2GRAY)
        self.image_path = path
        self.image_source = source
        for anchor in self.extra_anchors:
            anchor["clicked_image_px"] = None
            anchor["image_center_px"] = None
            anchor["refined"] = False
            anchor["status"] = "awaiting detection"
            anchor.pop("residual_px", None)
        self.pending_feature = None
        self.canvas.pending_feature = None
        self.canvas.extra_anchors = self.extra_anchors
        self.add_extra_button.setChecked(False)
        self.update_extra_anchor_list()
        self.image_canvas.zoom = 1.0
        self.image_canvas.pan = QPointF()
        self.image_canvas.set_bgr_image(self.source_bgr_image)
        self.invalidate_registration()
        self.selection_help.setText(
            f"Kept {len(self.extra_anchors)} CAD probe selections and the verified template. "
            "Click Register to locate them in this image."
        )
        self.canvas.update()
        self.statusBar().showMessage(f"Loaded {source} | click Register CAD to image when ready")

    def show_camera_window(self):
        if self.camera_window is None:
            from pcbvision.camera_window import CameraWindow
            self.camera_window = CameraWindow(self)
            self.camera_window.snapshot_ready.connect(self.load_camera_frame)
            self.camera_window.closed.connect(self._camera_closed)
        self.camera_window.show()
        self.camera_window.raise_()
        self.camera_window.activateWindow()

    def _camera_closed(self):
        window = self.camera_window
        self.camera_window = None
        if window is not None:
            window.deleteLater()
        if self._closing_after_camera:
            QTimer.singleShot(0, self.close)

    def closeEvent(self, event):
        if self.camera_window is not None:
            self._closing_after_camera = True
            event.ignore()
            self.camera_window.close()
            return
        event.accept()
        # A Qt top-level window can be hidden by close() without being
        # destroyed. Notify owners from the close lifecycle itself so they do
        # not have to rely on QObject.destroyed (which may never fire).
        self.closed.emit()

    def load_path(self, path, layer="KEEPOUTLAYER"):
        try:
            board = load_board(path, layer)
        except Exception as exc:
            QMessageBox.critical(self, "Could not load CAD", str(exc))
            return
        self.board = board
        self.cad_path = Path(path)
        self.template_matrix = None
        self.clear_sift_reference()
        self.extra_anchors.clear()
        self.pending_feature = None
        self.canvas.pending_feature = None
        self.canvas.extra_anchors = self.extra_anchors
        self.extra_anchor_list.clear()
        self.add_extra_button.setChecked(False)
        self.canvas.set_board(board)
        self.update_assignments()
        self.statusBar().showMessage(f"Loaded {self.cad_path.name} · {layer} | 0/4 anchors")

    def invalidate_registration(self):
        self.last_registration_matrix = None
        self.teach_reference_button.setEnabled(False)
        self._update_registration_button_state()
        self.runtime_label.setText("Vision algorithm: — (click Register)")
        self.recipe_label.setText(REGISTRATION_RECIPE)
        if self.gray_image is not None:
            preview = self.source_bgr_image.copy()
            for i, anchor in enumerate(self.extra_anchors):
                if anchor["clicked_image_px"] is None:
                    continue
                center = tuple(np.round(anchor["clicked_image_px"]).astype(int))
                cv2.drawMarker(preview, center, (255, 255, 0), cv2.MARKER_TILTED_CROSS, 18, 2)
                cv2.putText(preview, f"P{i + 1}", (center[0] + 8, center[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2, cv2.LINE_AA)
            self.image_canvas.set_bgr_image(preview)

    def run_registration(self):
        """Fit CAD pose from probe pairs, using manual clicks or saved templates.

        A saved SIFT reference relocates the prior pose on a new frame. If that
        cannot be taught or matched, the last verified matrix still seeds local
        probe-circle refinement. Fixture holes never gate or adjust this fit.
        """
        if self.board is None or self.gray_image is None:
            return
        manual = [anchor for anchor in self.extra_anchors
                  if anchor.get("clicked_image_px") is not None]
        paired = list(self.extra_anchors) if len(manual) < 2 else manual
        if len(paired) < 2:
            self.selection_help.setText(
                "Pair at least two distinct probe pads in CAD and image. Fixture-hole assignments are not used."
            )
            return

        started = time.perf_counter()
        try:
            cad_points = np.asarray([anchor["cad_center"] for anchor in paired], dtype=np.float64)
            if len(manual) >= 2:
                seed_points = np.asarray([anchor["clicked_image_px"] for anchor in paired], dtype=np.float64)
                initial_params, _ = fit_similarity(cad_points, seed_points)
                seed_matrix = pose_matrix(initial_params)
                seed_source = "manual probe clicks"
            elif self.sift_reference is not None:
                try:
                    seed_matrix, sift_info = self.sift_reference.estimate(self.gray_image, self.board)
                    seed_source = f"saved SIFT template ({sift_info.get('sift_inliers', 0)} inliers)"
                except (ValueError, cv2.error) as exc:
                    if self.template_matrix is None:
                        raise ValueError(f"Saved probe template could not match this frame: {exc}") from exc
                    seed_matrix = np.asarray(self.template_matrix, dtype=np.float64)
                    seed_source = f"last verified pose (SIFT unavailable: {exc})"
            elif self.template_matrix is not None:
                seed_matrix = np.asarray(self.template_matrix, dtype=np.float64)
                seed_source = "last verified pose"
            else:
                raise ValueError("Pair at least two probe pads in the first image before capturing a new frame")
            scale = float(np.linalg.norm(seed_matrix[:, 0]))

            image_points = []
            for anchor in paired:
                feature = self.board.circle_features[anchor["feature_index"]]
                clicked = anchor.get("clicked_image_px")
                predicted = np.asarray(anchor["cad_center"], dtype=np.float64) @ seed_matrix[:, :2].T + seed_matrix[:, 2]
                seed = predicted if clicked is None else np.asarray(clicked, dtype=np.float64)
                inside = (0 <= seed[0] < self.gray_image.shape[1]
                          and 0 <= seed[1] < self.gray_image.shape[0])
                refined = (_local_circle_center(self.gray_image, seed, feature.radius * scale)
                           if inside else None)
                point = (np.asarray(clicked, dtype=np.float64) if clicked is not None
                         else (np.asarray(refined, dtype=np.float64) if refined is not None else predicted))
                anchor.pop("residual_px", None)
                anchor["image_center_px"] = point.copy()
                anchor["refined"] = refined is not None
                anchor["status"] = ("probe pad detected" if refined is not None else
                                     ("manual probe-pad center" if clicked is not None else
                                      "template prediction"))
                image_points.append(point)

            image_points = np.asarray(image_points, dtype=np.float64)
            params, fitted = fit_similarity(cad_points, image_points)
            scale, angle = params[:2]
            c, s = np.cos(angle), np.sin(angle)
            matrix = scale * np.array([[c, s], [s, -c]])
            translation = fitted.mean(axis=0) - cad_points.mean(axis=0) @ matrix.T
            projected_holes = self.board.holes @ matrix.T + translation
            projected_probe_centers = cad_points @ matrix.T + translation
            fit_residuals = np.linalg.norm(fitted - image_points, axis=1)
            for anchor, residual in zip(paired, fit_residuals):
                anchor["residual_px"] = float(residual)
            elapsed_ms = (time.perf_counter() - started) * 1000.0
        except Exception as exc:
            self.last_registration_matrix = None
            self.teach_reference_button.setEnabled(False)
            elapsed_ms = (time.perf_counter() - started) * 1000.0
            self.image_canvas.set_bgr_image(self.source_bgr_image)
            self.runtime_label.setText(f"Vision algorithm: {elapsed_ms:.1f} ms (failed)")
            self.statusBar().showMessage(f"Registration failed after {elapsed_ms:.1f} ms: {exc}")
            QMessageBox.warning(self, "Registration failed", str(exc))
            return

        overlay = self.source_bgr_image.copy()
        for segment in self.board.outline:
            points = (segment @ matrix.T + translation).round().astype(np.int32)
            cv2.polylines(overlay, [points], False, (30, 230, 55), 2, cv2.LINE_AA)
        # Fixture holes are shown as CAD predictions only; they are not measured
        # and are never used as a consistency check or fitting constraint.
        for i, (point, radius) in enumerate(zip(projected_holes, self.board.radii)):
            center = tuple(np.round(point).astype(int))
            cv2.circle(overlay, center, max(2, round(radius * scale)), (255, 160, 0), 2, cv2.LINE_AA)
            cv2.drawMarker(overlay, center, (0, 0, 255), cv2.MARKER_CROSS, 10, 1)
            cv2.putText(overlay, f"H{i + 1}*", (center[0] + 6, center[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, .42, (0, 0, 255), 1, cv2.LINE_AA)
        for index, (anchor, predicted, observed_point) in enumerate(
                zip(paired, projected_probe_centers, image_points)):
            predicted_center = tuple(np.round(predicted).astype(int))
            observed_center = tuple(np.round(observed_point).astype(int))
            cv2.circle(overlay, predicted_center, 7, (0, 255, 255), 1, cv2.LINE_AA)
            cv2.drawMarker(overlay, observed_center, (255, 255, 0), cv2.MARKER_TILTED_CROSS, 18, 2)
            cv2.line(overlay, predicted_center, observed_center, (255, 255, 0), 1, cv2.LINE_AA)
            cv2.putText(overlay, f"P{index + 1}", (observed_center[0] + 8, observed_center[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 0), 2, cv2.LINE_AA)
        self.image_canvas.set_bgr_image(overlay)
        self.last_registration_matrix = pose_matrix(params)
        self.template_matrix = self.last_registration_matrix.copy()
        self.teach_reference_button.setEnabled(True)
        self.update_extra_anchor_list()
        self.canvas.update()
        self.runtime_label.setText(f"Vision algorithm: {elapsed_ms:.1f} ms")
        rms = float(np.sqrt(np.mean(fit_residuals ** 2)))
        self.recipe_label.setText(
            f"Probe-pad fit: {len(paired)} pairs using {seed_source}; fixture-hole detections were not used. "
            f"Hole centers marked * are predictions. "
            f"Scale {scale:.3f} px/mm; angle {np.degrees(angle):.4f}°; pair-fit RMS {rms:.2f} px."
        )
        self.statusBar().showMessage(
            f"Registered {self.cad_path.name} to {self.image_source} | probe-only fit using "
            f"{len(paired)} pairs ({sum(bool(a.get('refined')) for a in paired)} locally refined) | "
            f"pair-fit RMS {rms:.2f} px"
        )
        self.probe_pose_ready.emit({
            "matrix": self.last_registration_matrix.copy(),
            "image": self.source_bgr_image.copy(),
            "sift_reference": self.sift_reference,
            "anchor_recipe": self.anchor_recipe_data(),
            "diagnostics": {
                "method": "manual probe-pad pairs",
                "probe_pair_count": len(paired),
                "probe_fit_rms_px": rms,
            },
        })

    def teach_sift_reference(self):
        if self.last_registration_matrix is None:
            return
        try:
            reference = SIFTReference.teach(self.gray_image, self.board, self.last_registration_matrix)
        except (ValueError, cv2.error) as exc:
            QMessageBox.warning(self, "Could not teach SIFT reference", str(exc))
            return
        self.sift_reference = reference
        self.template_matrix = self.last_registration_matrix.copy()
        self.save_reference_button.setEnabled(True)
        self.clear_reference_button.setEnabled(True)
        self.reference_label.setText(f"SIFT reference taught: {len(reference.points)} PCB features. Retained across images.")
        self.sift_reference_ready.emit(reference)
        self.statusBar().showMessage("SIFT reference taught from this overlay. Verify the overlay before teaching.")

    def clear_sift_reference(self):
        had_overlay = self.last_registration_matrix is not None
        self.sift_reference = None
        self.save_reference_button.setEnabled(False)
        self.clear_reference_button.setEnabled(False)
        self.reference_label.setText(
            "SIFT reference cleared. Teach is available from the current verified overlay; probe recipe is unchanged."
            if had_overlay or self.template_matrix is not None
            else "SIFT reference: none. Register first, then Teach to create one in memory."
        )
        # Clearing SIFT must not discard the verified overlay or disable Teach.
        # The last pose remains a non-SIFT fallback for a nearby camera frame.
        self.teach_reference_button.setEnabled(had_overlay)
        self._update_registration_button_state()
        self.sift_reference_ready.emit(None)

    def _update_registration_button_state(self):
        """Enable registration when probe CAD identities and a usable seed exist."""
        paired_probe_count = len(self.extra_anchors)
        has_template = self.template_matrix is not None or self.sift_reference is not None
        self.register_button.setEnabled(
            self.board is not None and self.gray_image is not None and paired_probe_count >= 2
            and (has_template or sum(anchor.get("clicked_image_px") is not None
                                     for anchor in self.extra_anchors) >= 2)
        )

    def save_sift_dialog(self):
        if self.sift_reference is None:
            return
        default = default_template_path(self.cad_path, "_sift.npz")
        path, _ = QFileDialog.getSaveFileName(
            self, "Save SIFT reference", str(default), "SIFT reference (*.npz)"
        )
        if path:
            try:
                self.sift_reference.save(path)
                self.statusBar().showMessage(f"Saved SIFT reference to {path}")
            except OSError as exc:
                QMessageBox.warning(self, "Could not save SIFT reference", str(exc))

    def load_sift_dialog(self):
        if self.board is None:
            self.selection_help.setText("Open the matching CAD first")
            return
        path, _ = QFileDialog.getOpenFileName(self, "Load SIFT reference", "", "SIFT reference (*.npz)")
        if path:
            try:
                self.sift_reference = SIFTReference.load(path, self.board)
                self.template_matrix = self.sift_reference.cad_to_reference.copy()
                self.save_reference_button.setEnabled(True)
                self.clear_reference_button.setEnabled(True)
                self.reference_label.setText(f"SIFT reference loaded: {len(self.sift_reference.points)} PCB features")
                self.invalidate_registration()
                self.sift_reference_ready.emit(self.sift_reference)
            except (OSError, ValueError, KeyError, cv2.error) as exc:
                QMessageBox.warning(self, "Could not load SIFT reference", str(exc))

    def _toggle_extra_selection(self, enabled):
        self.canvas.selecting_feature = enabled
        if enabled:
            self.canvas.setToolTip("Click a CAD probe-pad center to start a pair")
            if self.pending_feature is not None:
                self.selection_help.setText(
                    f"C{self.pending_feature + 1} selected. Click its matching center in the camera image."
                )
            else:
                self.selection_help.setText("Click a CAD probe-pad center, then the matching center in the image.")
        else:
            self.canvas.pending_feature = None
            self.pending_feature = None
            self.canvas.setToolTip("Left-click a hole to assign it to the active anchor slot")
            self.selection_help.setText("Click a CAD probe pad, then Pair a probe pad and its image center.")
        self.statusBar().showMessage(self.selection_help.text())
        self.canvas.update()

    def _on_cad_feature_clicked(self, feature_index):
        self.pending_feature = feature_index
        self.canvas.pending_feature = feature_index
        self.canvas.update()
        feature = self.board.circle_features[feature_index]
        next_step = ("Click its matching center in the camera image." if self.add_extra_button.isChecked()
                     else "Click Pair a probe pad, then its matching center in the camera image.")
        self.selection_help.setText(f"C{feature_index + 1}: {feature.handle} ({feature.layer}) selected. {next_step}")
        self.statusBar().showMessage(self.selection_help.text())

    def _on_image_point_clicked(self, x, y):
        if not self.add_extra_button.isChecked() or self.pending_feature is None:
            return
        feature = self.board.circle_features[self.pending_feature]
        pair = {
            "feature_index": self.pending_feature,
            "cad_center": feature.center.copy(),
            "clicked_image_px": np.array([x, y], dtype=np.float64),
            "image_center_px": np.array([x, y], dtype=np.float64),
            "refined": False,
            "status": "manual click",
        }
        existing = next((a for a in self.extra_anchors if a["feature_index"] == self.pending_feature), None)
        if existing is None:
            self.extra_anchors.append(pair)
        else:
            existing.clear()
            existing.update(pair)
        self.pending_feature = None
        self.canvas.pending_feature = None
        self.canvas.extra_anchors = self.extra_anchors
        self.canvas.update()
        self.update_extra_anchor_list()
        self.invalidate_registration()
        self.selection_help.setText(
            "Probe pad paired. Pair another CAD pad, then register using only these probe pairs."
        )
        self.statusBar().showMessage(self.selection_help.text())

    def update_extra_anchor_list(self):
        self.extra_anchor_list.clear()
        if self.board is None:
            self.save_button.setEnabled(False)
            return
        for index, anchor in enumerate(self.extra_anchors):
            feature = self.board.circle_features[anchor["feature_index"]]
            point = anchor["image_center_px"]
            position = f"({point[0]:.1f}, {point[1]:.1f}) px" if point is not None else "no image center"
            source = anchor.get("status", "manual click")
            residual = f" residual {anchor['residual_px']:.2f} px" if "residual_px" in anchor else ""
            self.extra_anchor_list.addItem(
                f"P{index + 1} C{anchor['feature_index'] + 1} {feature.handle} {feature.layer} -> "
                f"{position} [{source}]{residual}"
            )
        self.save_button.setEnabled(
            len(self.extra_anchors) >= 2 or len(self.canvas.assignments) == 4
        )

    def remove_extra_anchor(self):
        index = self.extra_anchor_list.currentRow()
        if index < 0 or index >= len(self.extra_anchors):
            return
        self.extra_anchors.pop(index)
        self.canvas.extra_anchors = self.extra_anchors
        self.canvas.update()
        self.update_extra_anchor_list()
        self.invalidate_registration()

    def update_assignments(self):
        self.assignment_list.clear()
        if self.board is None:
            self.save_button.setEnabled(False)
            return
        for slot, name in enumerate(SLOT_NAMES):
            index = self.canvas.assignments.get(slot)
            if index is None:
                text = f"{name}: not selected"
            else:
                xy = self.board.holes[index]
                cad_xy = self.board.origin + xy
                handle = self.board.hole_handles[index]
                text = f"{name}: {handle}  ({cad_xy[0]:.3f}, {cad_xy[1]:.3f}) mm"
            item = QListWidgetItem(text)
            item.setForeground(QColor(SLOT_COLORS[slot]))
            self.assignment_list.addItem(item)
        self.save_button.setEnabled(
            len(self.canvas.assignments) == 4 or len(self.extra_anchors) >= 2
        )
        self.invalidate_registration()
        self.statusBar().showMessage(
            f"Loaded {self.cad_path.name} | {len(self.canvas.assignments)}/4 anchors"
        )

    def clear_active(self):
        self.canvas.assignments.pop(self.slot_combo.currentIndex(), None)
        self.canvas.update()
        self.update_assignments()

    def clear_all(self):
        self.canvas.assignments.clear()
        self.extra_anchors.clear()
        self.pending_feature = None
        self.canvas.pending_feature = None
        self.canvas.extra_anchors = self.extra_anchors
        self.add_extra_button.setChecked(False)
        self.canvas.update()
        self.update_extra_anchor_list()
        self.update_assignments()

    def save_dialog(self):
        if self.board is None or (len(self.canvas.assignments) != 4 and len(self.extra_anchors) < 2):
            return
        default = default_template_path(self.cad_path, "_probe-anchors.json")
        path, _ = QFileDialog.getSaveFileName(self, "Save anchor recipe", str(default), "JSON files (*.json)")
        if path:
            self.save_anchors(path)

    def save_anchors(self, path):
        payload = self.anchor_recipe_data()
        if payload is None:
            return
        try:
            Path(path).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            QMessageBox.critical(self, "Could not save anchors", str(exc))
            return
        description = (f"Saved A1–A4 and {len(self.extra_anchors)} probe selections"
                       if payload['anchors'] else f"Saved {len(self.extra_anchors)} probe-pad selections")
        self.statusBar().showMessage(f"{description} to {path}")

    def anchor_recipe_data(self):
        """Return a validated-geometry recipe suitable for a profile bundle."""
        if self.board is None or (len(self.canvas.assignments) != 4 and len(self.extra_anchors) < 2):
            return None
        anchors = []
        if len(self.canvas.assignments) == 4:
            for slot, name in enumerate(SLOT_NAMES):
                index = self.canvas.assignments[slot]
                local = self.board.holes[index]
                cad = self.board.origin + local
                anchors.append({
                    "name": name,
                    "dxf_handle": self.board.hole_handles[index],
                    "center_cad_mm": [float(v) for v in cad],
                    "center_board_mm": [float(v) for v in local],
                    "radius_mm": float(self.board.radii[index]),
                })
        # Production pose evaluation is driven by the manually paired probe
        # pads. Fixture-hole selections may be present for the legacy editor,
        # but they are not part of the active pose fit and must not change the
        # recipe schema when a valid probe-pad set exists.
        schema = ("pcbvision.probe_anchors.v1" if len(self.extra_anchors) >= 2
                  else "pcbvision.fixture_anchors.v2")
        return {
            "schema": schema,
            "cad_file": str(self.cad_path.resolve()),
            "units": self.board.units,
            "board_origin_cad_mm": [float(v) for v in self.board.origin],
            "anchors": anchors,
            "probe_anchors": [
                {
                    "dxf_handle": self.board.circle_features[a["feature_index"]].handle,
                    "layer": self.board.circle_features[a["feature_index"]].layer,
                    "center_board_mm": a["cad_center"].tolist(),
                    "radius_mm": float(self.board.circle_features[a["feature_index"]].radius),
                }
                for a in self.extra_anchors
            ],
        }

    def load_recipe_dialog(self):
        if self.board is None:
            self.selection_help.setText("Open the matching CAD drawing before loading an anchor recipe.")
            return
        path, _ = QFileDialog.getOpenFileName(self, "Load anchor recipe", "", "JSON files (*.json)")
        if path:
            try:
                self.load_anchors(path)
            except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
                QMessageBox.warning(self, "Could not load anchor recipe", str(exc))

    def load_anchors(self, path):
        """Validate recipe geometry against the open CAD before changing selections."""
        if self.board is None:
            raise ValueError("Open the matching CAD drawing first")
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
        schema = payload.get("schema")
        if schema not in ("pcbvision.fixture_anchors.v1", "pcbvision.fixture_anchors.v2",
                          "pcbvision.probe_anchors.v1"):
            raise ValueError("Unsupported anchor recipe format")
        if payload.get("units") != self.board.units:
            raise ValueError("Recipe units do not match the open CAD")
        origin = np.asarray(payload["board_origin_cad_mm"], dtype=np.float64)
        if origin.shape != (2,) or not np.allclose(origin, self.board.origin, atol=1e-4, rtol=0):
            raise ValueError("Recipe origin does not match the open CAD")

        def same_geometry(entry, center, radius):
            point = np.asarray(entry["center_board_mm"], dtype=np.float64)
            return (point.shape == (2,) and np.allclose(point, center, atol=1e-4, rtol=0)
                    and abs(float(entry["radius_mm"]) - radius) < 1e-4)

        assignments = {}
        entries = payload.get("anchors", [])
        if schema == "pcbvision.probe_anchors.v1":
            if entries:
                raise ValueError("Probe-only recipe must not include fixture-hole assignments")
        elif len(entries) != 4:
            raise ValueError("Recipe must contain four fixture assignments")
        for entry in entries:
            slot = SLOT_NAMES.index(entry["name"])
            if slot in assignments:
                raise ValueError("Recipe has duplicate fixture slot names")
            matches = [i for i, handle in enumerate(self.board.hole_handles)
                       if handle == entry["dxf_handle"]
                       and same_geometry(entry, self.board.holes[i], self.board.radii[i])]
            if len(matches) != 1 or matches[0] in assignments.values():
                raise ValueError("Recipe fixture holes do not match the open CAD")
            assignments[slot] = matches[0]
        probes = []
        used = set()
        for entry in payload.get("probe_anchors", []):
            matches = [i for i, feature in enumerate(self.board.circle_features)
                       if feature.handle == entry["dxf_handle"] and feature.layer == entry["layer"]
                       and same_geometry(entry, feature.center, feature.radius)]
            if len(matches) != 1 or matches[0] in used:
                raise ValueError("Recipe probe selections do not match the open CAD")
            index = matches[0]
            used.add(index)
            probes.append({
                "feature_index": index,
                "cad_center": self.board.circle_features[index].center.copy(),
                "clicked_image_px": None,
                "image_center_px": None,
                "refined": False,
                "status": "awaiting detection",
            })
        if schema == "pcbvision.probe_anchors.v1" and len(probes) < 2:
            raise ValueError("Probe-only recipe must contain at least two matched CAD pads")
        self.canvas.assignments = assignments
        self.extra_anchors[:] = probes
        self.canvas.extra_anchors = self.extra_anchors
        self.pending_feature = None
        self.canvas.pending_feature = None
        self.add_extra_button.setChecked(False)
        self.update_assignments()
        self.update_extra_anchor_list()
        self.canvas.update()
        self.selection_help.setText(
            (f"Loaded {len(probes)} probe-pad selections. Load the matching SIFT reference or pair image "
             "centers in this frame, then register." if schema == "pcbvision.probe_anchors.v1" else
             f"Loaded A1–A4 and {len(probes)} probe selections. Click Register to detect fresh image centers.")
        )
        self.statusBar().showMessage(self.selection_help.text())


def main():
    app = QApplication(sys.argv)
    initial_path = sys.argv[1] if len(sys.argv) > 1 else (DEFAULT_DXF if Path(DEFAULT_DXF).exists() else None)
    initial_image = sys.argv[2] if len(sys.argv) > 2 else (DEFAULT_IMAGE if Path(DEFAULT_IMAGE).exists() else None)
    window = HoleSelector(initial_path, initial_image)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
