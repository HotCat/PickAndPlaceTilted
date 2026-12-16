"""Run with a PySide6 environment; Qt renders without opening a desktop window."""
import os
import sys
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np

try:
    from PySide6.QtCore import QPointF, Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication
except ImportError:
    QApplication = None
else:
    from pcbvision.cad import BoardModel, CircleFeature
    from tools import select_pcb_holes as selector


@unittest.skipIf(QApplication is None, "PySide6 is not installed")
class SelectorInteractionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ["QT_QPA_PLATFORM"] = "offscreen"
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.qt_errors = []
        self.old_excepthook = sys.excepthook
        sys.excepthook = lambda *args: self.qt_errors.append(args)
        holes = np.array([[1., 15.], [33., 15.], [1., 2.], [33., 2.]])
        features = [CircleFeature(np.array([8. + i * 3, 8.]), .4, f"c{i}", "TOPSOLDER")
                    for i in range(6)]
        self.board = BoardModel(
            np.zeros(2), [np.array([[0., 0.], [34., 0.], [34., 21.], [0., 21.], [0., 0.]])],
            holes, np.full(4, .6), ["h1", "h2", "h3", "h4"], np.array([34., 21.]), "mm", features,
        )
        self.image = np.full((1024, 1280), 150, np.uint8)
        self.observed = holes @ np.diag([18., -18.]) + [220., 700.]
        detector = (self.observed[:3], list(self.observed), [True] * 4,
                    [False, False, False, True], [0.] * 4, 4)
        patches = [
            patch.object(selector, "load_board", return_value=self.board),
            patch.object(selector.cv2, "imread", return_value=self.image),
            patch.object(selector, "detect_anchor_centers", return_value=detector),
            patch.object(selector, "_local_circle_center", return_value=None),
        ]
        self.mocks = [p.start() for p in patches]
        for p in patches:
            self.addCleanup(p.stop)
        self.window = selector.HoleSelector("board.dxf", "camera.bmp")
        self.window.show()
        self.app.processEvents()
        self.window.canvas.fit_board()

    def tearDown(self):
        self.window.close()
        self.app.processEvents()
        sys.excepthook = self.old_excepthook
        self.assertEqual(self.qt_errors, [])

    def click_cad(self, point):
        QTest.mouseClick(self.window.canvas, Qt.LeftButton, Qt.NoModifier,
                        self.window.canvas.world_to_screen(point).toPoint())
        self.app.processEvents()

    def assign_all(self, order=(0, 1, 2, 3)):
        for slot, hole in enumerate(order):
            self.window.slot_combo.setCurrentIndex(slot)
            self.click_cad(self.board.holes[hole])

    def click_image(self, point):
        rect = self.window.image_canvas.image_rect()
        screen = QPointF(rect.left() + point[0] / 1280 * rect.width(),
                         rect.top() + point[1] / 1024 * rect.height())
        QTest.mouseClick(self.window.image_canvas, Qt.LeftButton, Qt.NoModifier, screen.toPoint())
        self.app.processEvents()

    def test_register_requires_two_paired_probe_pads_not_fixture_holes(self):
        detector = self.mocks[2]
        detector.assert_not_called()
        self.assertFalse(self.window.register_button.isEnabled())
        self.assign_all()
        detector.assert_not_called()
        self.assertFalse(self.window.register_button.isEnabled())
        self.stage_probe(0)
        self.assertFalse(self.window.register_button.isEnabled())
        self.stage_probe(1)
        self.assertTrue(self.window.register_button.isEnabled())
        self.window.register_button.click()
        detector.assert_not_called()
        self.assertIn("Probe-pad fit", self.window.recipe_label.text())
        self.assertIn("predictions", self.window.recipe_label.text())
        self.assertIn("ms", self.window.runtime_label.text())
        self.window.load_image("other.bmp")
        self.window.load_path("other.dxf")
        detector.assert_not_called()
        self.assertFalse(self.window.register_button.isEnabled())
        self.assertNotIn("ms", self.window.runtime_label.text())

    def test_load_path_uses_the_selected_clean_cad_layer(self):
        with patch.object(selector, "load_board", return_value=self.board) as loader:
            self.window.load_path("alternate.dxf", "TOPSOLDER")
        loader.assert_called_once_with("alternate.dxf", "TOPSOLDER")

    def test_circle_first_then_add_button_preserves_selection_and_only_stages_pair(self):
        self.click_cad(self.board.circle_features[5].center)
        self.assertEqual(self.window.pending_feature, 5)
        self.assertIn("C6", self.window.selection_help.text())
        self.assertIn("Pair a probe pad", self.window.selection_help.text())
        self.window.add_extra_button.click()
        self.assertEqual(self.window.pending_feature, 5)
        self.assertIn("matching center", self.window.selection_help.text())
        self.click_image([600., 550.])
        self.assertEqual(len(self.window.extra_anchors), 1)
        self.assertIn("C6", self.window.extra_anchor_list.item(0).text())
        self.assertIsNone(self.window.pending_feature)
        self.mocks[2].assert_not_called()
        self.window.extra_anchor_list.setCurrentRow(0)
        self.window.remove_extra_button.click()
        self.assertEqual(self.window.extra_anchors, [])
        self.mocks[2].assert_not_called()

    def test_add_button_first_then_circle_stages_pair(self):
        self.window.add_extra_button.click()
        self.assertIn("Click a CAD probe-pad center", self.window.selection_help.text())
        self.click_cad(self.board.circle_features[0].center)
        self.click_image([360., 550.])
        self.assertEqual(self.window.extra_anchors[0]["feature_index"], 0)
        self.mocks[2].assert_not_called()

    def test_fit_uses_only_probe_pairs_and_ignores_fixture_assignments(self):
        self.assign_all(order=(1, 0, 3, 2))
        self.stage_probe(0)
        self.stage_probe(1)
        self.mocks[2].assert_not_called()
        emitted = []
        self.window.probe_pose_ready.connect(emitted.append)
        with patch.object(selector, "fit_similarity", wraps=selector.fit_similarity) as fit:
            self.window.register_button.click()
        fitted_cad, fitted_image = fit.call_args_list[-1].args
        np.testing.assert_allclose(fitted_cad, [self.board.circle_features[i].center for i in (0, 1)])
        np.testing.assert_allclose(
            fitted_image, [self.window.extra_anchors[i]["clicked_image_px"] for i in range(2)]
        )
        self.assertIn("2 pairs using manual probe clicks", self.window.recipe_label.text())
        self.assertIn("not used", self.window.recipe_label.text())
        self.mocks[2].assert_not_called()
        self.assertEqual(len(emitted), 1)
        self.assertEqual(emitted[0]["diagnostics"]["probe_pair_count"], 2)
        self.assertEqual(emitted[0]["matrix"].shape, (2, 3))

    def stage_probe(self, index=0):
        self.window.add_extra_button.setChecked(True)
        self.click_cad(self.board.circle_features[index].center)
        feature = self.board.circle_features[index]
        self.click_image(feature.center * [18., -18.] + [220., 700.])

    def test_new_image_keeps_probe_template_and_enables_registration(self):
        self.stage_probe()
        self.stage_probe(1)
        self.window.register_button.click()
        taught_matrix = self.window.template_matrix.copy()
        self.window.load_image("moved.bmp")
        anchor = self.window.extra_anchors[0]
        self.assertEqual(anchor["feature_index"], 0)
        self.assertIsNone(anchor["clicked_image_px"])
        self.assertIsNone(anchor["image_center_px"])
        self.assertIn("awaiting detection", self.window.extra_anchor_list.item(0).text())
        np.testing.assert_allclose(self.window.template_matrix, taught_matrix)
        self.assertTrue(self.window.register_button.isEnabled())
        self.mocks[2].assert_not_called()
        self.window.register_button.click()
        self.mocks[2].assert_not_called()
        self.assertEqual(anchor["status"], "template prediction")
        self.assertIsNotNone(anchor["image_center_px"])
        self.assertTrue(self.window.register_button.isEnabled())

    def test_new_frame_uses_saved_sift_match_to_relocate_probe_template(self):
        self.stage_probe(0)
        self.stage_probe(1)
        self.window.register_button.click()
        shifted = selector.pose_matrix([22., 0.12, 370., 620.])
        reference = type("Reference", (), {
            "estimate": lambda _self, _image, _board: (shifted, {"sift_inliers": 42})
        })()
        self.window.sift_reference = reference
        self.window.load_image("camera-moved.bmp")

        self.window.register_button.click()

        predicted = self.board.circle_features[0].center @ shifted[:, :2].T + shifted[:, 2]
        np.testing.assert_allclose(self.window.extra_anchors[0]["image_center_px"], predicted, atol=1e-5)
        self.assertEqual(self.window.extra_anchors[0]["status"], "template prediction")
        self.assertIn("saved SIFT template (42 inliers)", self.window.recipe_label.text())

    def test_missing_probe_pair_does_not_fall_back_to_fixture_holes(self):
        self.stage_probe()
        self.window.register_button.click()
        self.assertFalse(self.window.register_button.isEnabled())
        self.mocks[2].assert_not_called()

    def test_recipe_restores_slots_and_probes_without_old_image_coordinates(self):
        self.assign_all(order=(1, 0, 3, 2))
        self.stage_probe(5)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "anchors.json"
            self.window.save_anchors(path)
            payload = json.loads(path.read_text())
            self.assertEqual(payload["schema"], "pcbvision.fixture_anchors.v2")
            self.assertEqual(payload["probe_anchors"][0]["dxf_handle"], "c5")
            self.assertNotIn("clicked_image_px", payload["probe_anchors"][0])
            self.window.clear_all()
            self.window.load_anchors(path)
        self.assertEqual(self.window.canvas.assignments, {0: 1, 1: 0, 2: 3, 3: 2})
        self.assertEqual(self.window.extra_anchors[0]["feature_index"], 5)
        self.assertIsNone(self.window.extra_anchors[0]["image_center_px"])
        self.assertIn("awaiting detection", self.window.extra_anchor_list.item(0).text())
        self.mocks[2].assert_not_called()

    def test_probe_only_anchor_recipe_saves_and_restores_pad_template(self):
        self.stage_probe(2)
        self.stage_probe(4)
        self.assertTrue(self.window.save_button.isEnabled())
        self.assertFalse(self.window.save_button.isHidden())
        self.assertFalse(self.window.load_recipe_button.isHidden())
        self.assertFalse(self.window.teach_reference_button.isHidden())
        self.assertFalse(self.window.save_reference_button.isHidden())
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "probe-template.json"
            self.window.save_anchors(path)
            payload = json.loads(path.read_text())
            self.assertEqual(payload["schema"], "pcbvision.probe_anchors.v1")
            self.assertEqual(payload["anchors"], [])
            self.assertEqual(len(payload["probe_anchors"]), 2)
            self.window.clear_all()
            self.window.load_anchors(path)
        self.assertEqual([anchor["feature_index"] for anchor in self.window.extra_anchors], [2, 4])
        self.assertTrue(all(anchor["clicked_image_px"] is None for anchor in self.window.extra_anchors))
        self.assertIn("Load the matching SIFT reference", self.window.selection_help.text())

    def test_probe_recipe_schema_wins_when_legacy_fixture_holes_are_also_selected(self):
        self.assign_all()
        self.stage_probe(2)
        self.stage_probe(4)
        recipe = self.window.anchor_recipe_data()
        self.assertEqual(recipe["schema"], "pcbvision.probe_anchors.v1")
        self.assertEqual(len(recipe["anchors"]), 4)  # editor round-trip, not used by pose fitting
        self.assertEqual(len(recipe["probe_anchors"]), 2)

    def test_loading_sift_reference_restores_template_seed(self):
        reference = type("Reference", (), {
            "points": np.zeros((20, 2)),
            "descriptors": np.zeros((20, 128)),
            "cad_to_reference": np.array([[18., 0., 220.], [0., -18., 700.]]),
            "save": lambda self, path: Path(path).write_bytes(b"template"),
        })()
        self.stage_probe(0)
        self.stage_probe(1)
        self.window.register_button.click()
        self.window.sift_reference = reference
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "template.npz"
            reference.save(path)
            self.window.sift_reference = None
            self.window.template_matrix = None
            with patch.object(selector.QFileDialog, "getOpenFileName", return_value=(str(path), "")), \
                    patch.object(selector.SIFTReference, "load", return_value=reference):
                self.window.load_reference_button.click()
        np.testing.assert_allclose(self.window.template_matrix, reference.cad_to_reference)

    def test_clear_sift_keeps_verified_overlay_teachable_and_probe_recipe(self):
        self.stage_probe(0)
        self.stage_probe(1)
        self.window.register_button.click()
        matrix = self.window.last_registration_matrix.copy()
        reference = type("Reference", (), {"points": np.zeros((20, 2))})()
        self.window.sift_reference = reference
        self.window.clear_reference_button.setEnabled(True)

        self.window.clear_sift_reference()

        self.assertIsNone(self.window.sift_reference)
        self.assertEqual(len(self.window.extra_anchors), 2)
        self.assertIsNotNone(self.window.last_registration_matrix)
        self.assertTrue(self.window.teach_reference_button.isEnabled())
        self.assertFalse(self.window.save_reference_button.isEnabled())
        self.assertIn("Teach is available", self.window.reference_label.text())
        np.testing.assert_allclose(self.window.last_registration_matrix, matrix)

        taught = type("Reference", (), {"points": np.zeros((24, 2))})()
        with patch.object(selector.SIFTReference, "teach", return_value=taught):
            self.window.teach_sift_reference()
        self.assertIs(self.window.sift_reference, taught)
        self.assertTrue(self.window.save_reference_button.isEnabled())
        self.assertTrue(self.window.clear_reference_button.isEnabled())

    def test_bad_recipe_keeps_existing_selections_and_legacy_file_loads(self):
        self.assign_all()
        self.stage_probe()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "anchors.json"
            self.window.save_anchors(path)
            payload = json.loads(path.read_text())
            payload["probe_anchors"][0]["center_board_mm"] = [999., 999.]
            path.write_text(json.dumps(payload))
            with self.assertRaises(ValueError):
                self.window.load_anchors(path)
            self.assertEqual(len(self.window.extra_anchors), 1)
            self.assertEqual(len(self.window.canvas.assignments), 4)
            payload["schema"] = "pcbvision.fixture_anchors.v1"
            payload.pop("probe_anchors")
            path.write_text(json.dumps(payload))
            self.window.load_anchors(path)
        self.assertEqual(self.window.extra_anchors, [])
        self.assertEqual(len(self.window.canvas.assignments), 4)

    def test_existing_probe_can_be_repicked_without_creating_duplicate(self):
        self.stage_probe(5)
        self.click_cad(self.board.circle_features[5].center)
        self.click_image([400., 500.])
        self.assertEqual(len(self.window.extra_anchors), 1)
        np.testing.assert_allclose(self.window.extra_anchors[0]["clicked_image_px"], [400., 500.], atol=2.)

    def test_sift_does_not_participate_in_probe_only_registration(self):
        self.stage_probe()
        self.stage_probe(1)
        self.window.register_button.click()
        self.mocks[2].assert_not_called()
        self.assertIn("fixture-hole detections were not used", self.window.recipe_label.text())
        self.assertIsNotNone(self.window.template_matrix)


if __name__ == "__main__":
    unittest.main()
