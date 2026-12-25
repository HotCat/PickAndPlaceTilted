"""Coarse OCR pose, CPU transport and primary/secondary isolation regressions."""

import copy
import json
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from pcbvision.silkscreen import (
    SCHEMA,
    DEFAULT_REVISION,
    fit_boxes,
    recognize,
    estimate_silkscreen_pose,
    validate_recipe,
)


def scene():
    outline = np.array([[0, 0], [32, 0], [32, 20], [0, 20], [0, 0]], dtype=float)
    board = SimpleNamespace(
        origin=np.array([0.0, 0.0]), size=np.array([32.0, 20.0]), outline=[outline]
    )

    def rect(x, y, w, h, handle, text):
        return dict(
            handle=handle,
            layer='0',
            text=text,
            quad_mm=[[x, y + h], [x + w, y + h], [x + w, y], [x, y]],
        )

    recipe = dict(
        schema=SCHEMA,
        board_origin_mm=[0.0, 0.0],
        fiducials=[
            rect(13.3, 2.1, 7.1, 1.3, '1', 'FEITIAN'),
            rect(7.9, 4.1, 16.1, 1.05, '2', DEFAULT_REVISION),
        ],
    )
    return board, recipe


def detections(recipe, angle=0, shift=(600, 1400), scale=47):
    a = math.radians(angle)
    m = scale * np.array([[math.cos(a), math.sin(a)], [math.sin(a), -math.cos(a)]])
    matrix = np.column_stack([m, shift])
    lines = []
    for i, r in enumerate(recipe['fiducials']):
        q = np.asarray(r['quad_mm']) @ m.T + shift
        # OCR's starting vertex depends on page orientation, not CAD identity.
        lines.append(
            dict(
                text=r['text'] if i == 0 else 'Pi304-E9_H98A-LCD_QD02_UL.1',
                score=0.88,
                box=np.roll(q, i + 1, axis=0).tolist(),
            )
        )
    return matrix, lines


@pytest.mark.parametrize('angle', [-178, -100, -22, 0, 20, 89, 179])
def test_two_labels_resolve_pose_with_nonexact_revision(angle):
    board, recipe = scene()
    matrix, lines = detections(recipe, angle)
    actual, info = fit_boxes(board, recipe, lines)
    np.testing.assert_allclose(actual, matrix, atol=1e-7)
    assert info['fit_rms_mm'] < 1e-8


@pytest.mark.parametrize('failure', ['missing', 'duplicate', 'inconsistent', 'clipped'])
def test_bad_or_ambiguous_text_cannot_supply_pose(failure):
    board, recipe = scene()
    matrix, lines = detections(recipe)
    if failure == 'missing':
        lines.pop()
    elif failure == 'duplicate':
        lines += [
            dict(x, box=(np.asarray(x['box']) + [400, 100]).tolist()) for x in lines
        ]
    elif failure == 'inconsistent':
        lines[1]['box'] = (np.asarray(lines[1]['box']) + [0, 200]).tolist()
    elif failure == 'clipped':
        q = np.asarray(lines[1]['box'])
        lines[1]['box'] = (q.mean(0) + (q - q.mean(0)) * 0.4).tolist()
    with pytest.raises(ValueError):
        fit_boxes(board, recipe, lines)


def test_intrinsics_are_applied_before_cpu_ocr():
    board, recipe = scene()
    _, lines = detections(recipe, shift=(200, 1000), scale=35)
    raw = np.zeros((1200, 1600, 3), dtype=np.uint8)
    rectified = raw + 23
    calls = []
    intr = SimpleNamespace(
        undistort_image=lambda frame: calls.append('undistort') or rectified
    )

    def ocr(frame, **kwargs):
        assert frame is rectified
        calls.append('ocr')
        return lines

    result = estimate_silkscreen_pose(raw, board, intr, recipe, ocr=ocr)
    assert calls == ['undistort', 'ocr'] and result['overlay'].shape == raw.shape
    assert result['diagnostics']['method'].startswith('PaddleOCR CPU')


def test_ocr_request_uses_cpu_and_discards_timedout_socket(monkeypatch):
    import zmq

    sent = []

    class Socket:
        def setsockopt(self, *args):
            pass

        def connect(self, address):
            assert address == 'tcp://127.0.0.1:5555'

        def send_multipart(self, frames):
            sent.append(frames)

        def poll(self, timeout):
            return 0

        def close(self):
            sent.append('closed')

    monkeypatch.setattr(
        zmq.Context, 'instance', lambda: SimpleNamespace(socket=lambda _: Socket())
    )
    with pytest.raises(ValueError, match='timed out'):
        recognize(np.zeros((20, 60, 3), dtype='uint8'), timeout_ms=500)
    header = json.loads(sent[0][0])
    assert header['dispatch'] == 'cpu' and header['op'] == 'recognize_json'
    assert header['use_angle_cls'] is True and sent[1] == 'closed'


def test_first_stage_uses_ocr_but_secondary_keeps_existing_detector(monkeypatch):
    from test_backtracking import Scene

    s = Scene()
    r = s.runner(monkeypatch)
    s.context['primary_registration'] = {'recipe': 'new'}
    calls = []
    monkeypatch.setattr(
        'pcbvision.silkscreen.estimate_silkscreen_pose',
        lambda *a: calls.append('ocr') or s.image(),
    )
    monkeypatch.setattr(
        'pcbvision.probe_registration.estimate_probe_pose',
        lambda *a, **kw: calls.append(('probe', kw['partial'])) or s.image(),
    )
    r.observe()
    r.observe(partial=True, capture_height=False)
    assert calls == ['ocr', ('probe', True)] and not s.commands


def test_primary_reteach_preserves_secondary_and_checkpoint_identity():
    from test_backtracking import Scene, secondary_baseline, placement_checkpoint
    from pcbvision.backtracking import (
        validate_secondary_baseline,
        validate_placement_checkpoint,
    )

    s = Scene()
    baseline = secondary_baseline(s)
    checkpoint = placement_checkpoint(s)
    s.context['secondary_fingerprint'] = s.context['fingerprint']
    s.context['fingerprint'] = 'new-primary'
    s.context['primary_registration'] = {'schema': SCHEMA}
    # Even before re-teaching pickup, the secondary reference still has its
    # own CAD/calibration identity; OCR edits alone do not invalidate it.
    assert validate_secondary_baseline(baseline, s.context) == baseline
    assert validate_placement_checkpoint(checkpoint, s.context) == checkpoint
    s.context['secondary_fingerprint'] = 'changed-calibration'
    with pytest.raises(ValueError):
        validate_secondary_baseline(baseline, s.context)
    with pytest.raises(ValueError):
        validate_placement_checkpoint(checkpoint, s.context)


def test_revision_uses_geometry_even_when_text_is_unreadable():
    board, recipe = scene()
    matrix, lines = detections(recipe, 20)
    lines[1].update(text='???', score=0.01)
    actual, _ = fit_boxes(board, recipe, lines)
    np.testing.assert_allclose(actual, matrix, atol=1e-7)


def cad_fixture(tmp_path):
    """A real minimal millimetre DXF, including two manufacturing rectangles."""
    pairs = [
        (0, 'SECTION'),
        (2, 'HEADER'),
        (9, '$INSUNITS'),
        (70, 4),
        (0, 'ENDSEC'),
        (0, 'SECTION'),
        (2, 'ENTITIES'),
    ]
    for i, (a, b) in enumerate(
        zip([(0, 0), (32, 0), (32, 20), (0, 20)], [(32, 0), (32, 20), (0, 20), (0, 0)])
    ):
        pairs += [
            (0, 'LINE'),
            (5, f'B{i}'),
            (8, 'BOARD'),
            (10, a[0]),
            (20, a[1]),
            (11, b[0]),
            (21, b[1]),
        ]
    for handle, layer, x, y, w, h in [
        ('1', 'SILK', 13.3, 2.1, 7.1, 1.3),
        ('2', 'SILK', 7.9, 4.1, 16.1, 1.05),
    ]:
        pairs += [(0, 'LWPOLYLINE'), (5, handle), (8, layer), (90, 4), (70, 1)]
        for px, py in [(x, y), (x + w, y), (x + w, y + h), (x, y + h)]:
            pairs += [(10, px), (20, py)]
    for i, (x, y) in enumerate([(1, 1), (31, 1), (1, 19), (31, 19)]):
        pairs += [
            (0, 'CIRCLE'),
            (5, f'H{i}'),
            (8, 'BOARD'),
            (10, x),
            (20, y),
            (40, 0.5),
        ]
    pairs += [(0, 'ENDSEC'), (0, 'EOF')]
    path = tmp_path / 'shared-board.dxf'
    path.write_text(''.join(f'{key}\n{value}\n' for key, value in pairs))
    from pcbvision.cad import load_board
    from pcbvision.silkscreen import rectangles
    import hashlib

    board = load_board(path, 'BOARD')
    regions = sorted(rectangles(path, board, 'BOARD'), key=lambda r: r['width_mm'])
    recipe = dict(
        schema=SCHEMA,
        board_origin_mm=board.origin.tolist(),
        cad_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        fiducials=[
            dict(regions[0], text='FEITIAN'),
            dict(regions[1], text=DEFAULT_REVISION),
        ],
    )
    return path, board, recipe


def test_one_cad_profile_roundtrip_and_rejection(tmp_path):
    from pcbvision.production_profiles import ProductionProfileStore
    from pcbvision.silkscreen import load_profile_recipe
    from test_production_profiles import camera_parameters

    path, board, recipe = cad_fixture(tmp_path)
    lens = tmp_path / 'lens.json'
    lens.write_text('{}')
    store = ProductionProfileStore(tmp_path / 'profiles')
    kwargs = dict(
        camera_identity={'backend': 'mindvision', 'serial': 'SN'},
        parameters=camera_parameters(),
        image_size=(1600, 1200),
        board_layer='BOARD',
        sources={'cad': path, 'intrinsics': lens},
        anchor_recipe=None,
        primary_registration=recipe,
    )
    data = store.save('OCR only', **kwargs)
    assert set(data['assets']) == {'cad', 'intrinsics'}
    assert load_profile_recipe(store, 'OCR only', data, board) == recipe
    edited = dict(recipe, max_fit_mm=0.4)
    data = store.save_silkscreen('OCR only', edited, path)
    assert store.load('OCR only')['primary_registration'] == edited
    other = tmp_path / 'other.dxf'
    other.write_bytes(path.read_bytes() + b'999\nchanged\n')
    manifest = store.manifest_path('OCR only').read_bytes()
    with pytest.raises(ValueError, match='same CAD'):
        store.save_silkscreen('OCR only', recipe, other)
    assert store.manifest_path('OCR only').read_bytes() == manifest
    with pytest.raises(ValueError, match='Main PCB CAD changed'):
        store.save(
            'OCR only',
            **dict(kwargs, sources={'cad': other, 'intrinsics': lens}),
            overwrite=True,
        )
    assert store.asset_path('OCR only', 'cad').read_bytes() == path.read_bytes()
    bad = copy.deepcopy(edited)
    bad['fiducials'][1]['handle'] = 'missing'
    with pytest.raises(ValueError, match='does not match'):
        store.save_silkscreen('OCR only', bad, path)
    sources = {key: store.asset_path('OCR only', key) for key in data['assets']}
    clone = store.save(
        'Clone', **dict(kwargs, sources=sources, primary_registration=edited)
    )
    assert load_profile_recipe(store, 'Clone', clone, board) == edited


def test_silkscreen_editor_uses_main_cad_and_waits_for_ocr_on_close(
    tmp_path, monkeypatch
):
    import threading
    import time
    from PySide6.QtCore import Signal
    from PySide6.QtWidgets import QApplication, QWidget, QComboBox
    from PySide6.QtTest import QTest
    from pcbvision.silkscreen_window import SilkscreenWindow

    app = QApplication.instance() or QApplication([])
    path, board, recipe = cad_fixture(tmp_path)

    class Camera(QWidget):
        snapshot_ready = Signal(object)
        message = Signal(str)

        def __init__(self):
            super().__init__()
            self._pcb_board = board
            self._pcb_dxf_path = str(path)
            self._pcb_primary_registration = recipe
            self._is_open, self._busy = True, False
            self.worker = self
            self._pcb_intrinsics = SimpleNamespace(path='lens.json')
            self.pcb_layer_combo = QComboBox()
            self.pcb_layer_combo.addItem('BOARD')

        def _camera_intrinsic_identity(self):
            return {}

        def capture_snapshot(self):
            self.snapshot_ready.emit(np.zeros((1200, 1600, 3), dtype='uint8'))

    from pcbvision.production_profiles import ProductionProfileStore
    from test_production_profiles import camera_parameters

    store = ProductionProfileStore(tmp_path / 'profiles')
    lens = tmp_path / 'lens.json'
    lens.write_text('{}')

    def save_profile(name):
        store.save(
            name,
            {'backend': 'mindvision', 'serial': 'SN'},
            camera_parameters(),
            (1600, 1200),
            'BOARD',
            {'cad': path, 'intrinsics': lens},
            None,
            primary_registration=camera._pcb_primary_registration,
            overwrite=True,
        )
        return True

    camera = Camera()
    camera._active_production_profile = 'H89A'
    camera._save_production_profile = save_profile
    camera._production_store = lambda: store
    intr = SimpleNamespace(undistort_image=lambda im: im)
    monkeypatch.setattr(
        'pcbvision.planar_affine.CameraIntrinsics.load', lambda *a: intr
    )
    release, entered = threading.Event(), threading.Event()
    _, lines = detections(recipe, shift=(200, 1000), scale=35)

    def ocr(*a, **kw):
        entered.set()
        assert release.wait(3)
        return lines

    monkeypatch.setattr('pcbvision.silkscreen_window.recognize', ocr)
    window = SilkscreenWindow(camera)
    window.show()

    def until(predicate):
        deadline = time.monotonic() + 4
        while not predicate() and time.monotonic() < deadline:
            QTest.qWait(10)
        assert predicate()

    try:
        assert window.path == str(path)
        assert not hasattr(window, 'choose')  # no independent DXF selector
        window.capture.click()
        until(entered.is_set)
        assert not window.save.isEnabled()
        window.close()
        assert window.isVisible() and window.closing
        release.set()
        until(lambda: window.job is None and not window.isVisible())
        assert window.disconnected
        # A fresh editor can evaluate/review the same saved recipe.
        window = SilkscreenWindow(camera)
        window.show()
        window.capture.click()
        until(lambda: window.job is None and window.frame is not None)
        assert window.verified is not None  # Capture itself now calculates pose
        assert window.save.isEnabled()  # no hidden second test/review gate
        assert not window.require_text.isChecked()
        assert not window.confidence.isEnabled()
        assert not window.similarity.isEnabled()
        assert 'Pose ready' in window.save_hint.text()
        saved = []
        window.saved.connect(lambda recipe, path: saved.append((recipe, path)))
        window.save.click()
        assert len(saved) == 1
        assert all(not item['match_text'] for item in saved[0][0]['fiducials'])
        assert store.load('H89A')['primary_registration'] == saved[0][0]
        window.require_text.setChecked(True)
        assert window.confidence.isEnabled() and window.similarity.isEnabled()
        assert not window.save.isEnabled()
        window.require_text.setChecked(False)
        window.hints[0].setText('DIFFERENT')
        assert not window.save.isEnabled() and window.verified is None
    finally:
        release.set()
        until(lambda: window.job is None)
        window.close()
        camera.close()
        app.processEvents()


@pytest.mark.parametrize('angle', [-179.0, -20.0, 0.0, 90.0, 179.0])
def test_geometry_only_accepts_wrong_empty_and_low_confidence_text(angle):
    board, recipe = scene()
    matrix, lines = detections(recipe, angle)
    lines[0].update(text='NVHE-T', score=0.01)
    lines[1].update(text='', score=0.0)
    actual, details = fit_boxes(board, recipe, lines)
    np.testing.assert_allclose(actual, matrix, atol=1e-7)
    assert details['matching_mode'] == 'geometry-only'
    # Strict checks remain explicit/profile-scoped, never silently bypassed.
    recipe['fiducials'][0]['match_text'] = True
    with pytest.raises(ValueError, match='Two matching'):
        fit_boxes(board, recipe, lines)


def test_current_glare_frame_box_regression():
    board, recipe = scene()
    # Approximate test CAD below is within 0.03 mm of the real rectangles.
    # Actual 24-Dec camera output: FEITIAN exists as a rectangle but is NVHE-T.
    lines = [
        dict(
            text='T13U3-T3',
            score=0.90,
            box=[[1357, 664], [1639, 643], [1643, 699], [1361, 720]],
        ),
        dict(
            text='UBAT',
            score=0.99,
            box=[[454, 743], [574, 730], [580, 781], [460, 794]],
        ),
        dict(
            text='Pi304-E9_H98A-LCD_Q002_UL.L',
            score=0.91,
            box=[[650, 1261], [1442, 1209], [1446, 1261], [653, 1314]],
        ),
        dict(
            text='NVHE-T',
            score=0.55,
            box=[[922, 1325], [1298, 1298], [1303, 1372], [927, 1399]],
        ),
    ]
    matrix, details = fit_boxes(board, recipe, lines)
    assert details['matched_text'] == ['NVHE-T', 'Pi304-E9_H98A-LCD_Q002_UL.L']
    assert details['fit_rms_mm'] < 0.3
    assert -4.2 < np.degrees(np.arctan2(matrix[1, 0], matrix[0, 0])) < -3.9


@pytest.mark.parametrize('corner', [(0, 0), (1, 0), (0, 1), (1, 1)])
def test_full_fov_boxes_at_border_with_board_partly_outside(corner):
    board, recipe = scene()
    matrix, lines = detections(recipe, scale=15, shift=(0, 0))
    points = np.concatenate([line['box'] for line in lines])
    low, high = points.min(0), points.max(0)
    width, height = 800, 600
    shift = np.array(
        [
            width - 1 - high[0] if corner[0] else -low[0],
            height - 1 - high[1] if corner[1] else -low[1],
        ]
    )
    for line in lines:
        line.update(box=(np.asarray(line['box']) + shift).tolist(), text='', score=0.0)
    raw = np.zeros((height, width, 3), dtype='uint8')
    result = estimate_silkscreen_pose(
        raw,
        board,
        SimpleNamespace(undistort_image=lambda im: im),
        recipe,
        ocr=lambda *a, **kw: lines,
    )
    matrix[:, 2] += shift
    np.testing.assert_allclose(result['matrix'], matrix, atol=1e-7)
    outline = board.outline[0] @ matrix[:, :2].T + matrix[:, 2]
    assert np.any(outline < 0) or np.any(outline > [width - 1, height - 1])
