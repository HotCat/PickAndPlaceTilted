"""CPU PaddleOCR fiducials for coarse pickup; never a secondary detector fallback.

All geometry is in undistorted native pixels and board-local CAD millimetres.
Two detected text-region boxes plus CAD layout, size and fit checks determine
the pose; recognition spelling/confidence are optional strict-mode gates. A
missing or ambiguous geometric pair never produces a move.
"""

from __future__ import annotations

from difflib import SequenceMatcher
import hashlib
import itertools
import json
import math
from pathlib import Path
import re
import time

import cv2
import numpy as np

from .cad import read_entities, vertices, load_board
from .pose_estimation import pose_from_matrix, draw_pose_overlay

SCHEMA = 'pcbvision.silkscreen.v1'
DEFAULT_REVISION = 'P1304-E9_H98A-LCD_QD02_V1.1'


def normalized(text):
    return re.sub(r'[^A-Z0-9]', '', str(text).upper())


def rectangles(path, board, layer):
    """List silkscreen rectangles from the shared production CAD model."""
    other = load_board(path, layer)
    if (
        not np.allclose(board.origin, other.origin, atol=1e-4, rtol=0)
        or not np.allclose(board.size, other.size, atol=1e-4, rtol=0)
        or len(board.outline) != len(other.outline)
        or any(
            a.shape != b.shape or not np.allclose(a, b, atol=1e-4, rtol=0)
            for a, b in zip(board.outline, other.outline)
        )
    ):
        raise ValueError(
            'Fiducial DXF outline/origin differs from the production board'
        )
    found = []
    for e in read_entities(path):
        if e['type'] != 'LWPOLYLINE' or not int(e.get(70, ['0'])[0]) & 1:
            continue
        v = vertices(e)
        if v.shape != (4, 3) or np.any(np.abs(v[:, 2]) > 1e-8):
            continue
        q = v[:, :2] - board.origin
        edges = np.roll(q, -1, axis=0) - q
        lengths = np.linalg.norm(edges, axis=1)
        if min(lengths) < 0.1 or not np.allclose(edges[0], -edges[2], atol=1e-4):
            continue
        if not np.allclose(edges[1], -edges[3], atol=1e-4):
            continue
        if abs(np.dot(edges[0], edges[1])) > 1e-4 * lengths[0] * lengths[1]:
            continue
        if np.any(q < -0.01) or np.any(q > board.size + 0.01):
            continue
        # Board-local top-left -> top-right -> bottom-right -> bottom-left.
        # The supplied CAD rectangles are axis-aligned; rotated ones are kept
        # in an equivalent right-handed long-edge basis for the same matcher.
        i = int(np.argmax(lengths))
        u = edges[i] / lengths[i]
        if u[0] < 0:
            u = -u
        vaxis = np.array([-u[1], u[0]])
        center = q.mean(axis=0)
        w = max(lengths)
        h = min(lengths)
        ordered = np.array(
            [
                center - u * w / 2 + vaxis * h / 2,
                center + u * w / 2 + vaxis * h / 2,
                center + u * w / 2 - vaxis * h / 2,
                center - u * w / 2 - vaxis * h / 2,
            ]
        )
        found.append(
            dict(
                handle=e[5][0],
                layer=e.get(8, [''])[0],
                quad_mm=ordered.tolist(),
                width_mm=float(w),
                height_mm=float(h),
            )
        )
    if len(found) < 2:
        raise ValueError('DXF needs at least two closed rectangular silkscreen regions')
    return found


def validate_recipe(recipe, board):
    if not isinstance(recipe, dict) or recipe.get('schema') != SCHEMA:
        raise ValueError('Select and save two silkscreen fiducials first')
    origin = np.asarray(recipe.get('board_origin_mm', []), dtype=float)
    if origin.shape != (2,) or not np.allclose(origin, board.origin, atol=1e-4, rtol=0):
        raise ValueError('Silkscreen origin differs from the PCB CAD')
    items = recipe.get('fiducials', [])
    if len(items) != 2 or len({(x['layer'], x['handle']) for x in items}) != 2:
        raise ValueError('Select two different CAD rectangles')
    for index, item in enumerate(items):
        q = np.asarray(item['quad_mm'], dtype=float)
        if (
            q.shape != (4, 2)
            or not np.isfinite(q).all()
            or abs(cv2.contourArea(q.astype('float32'))) < 0.01
        ):
            raise ValueError('Invalid silkscreen rectangle geometry')
        if item.get('match_text', False) and len(normalized(item.get('text', ''))) < 3:
            raise ValueError(
                'Enter a text identity hint for each fiducial (at least 3 characters)'
            )
    if (
        np.linalg.norm(
            np.mean(items[0]['quad_mm'], axis=0) - np.mean(items[1]['quad_mm'], axis=0)
        )
        < 0.3
    ):
        raise ValueError('Silkscreen centers are too close to distinguish orientation')
    for key, default, lo, hi in [
        ('min_confidence', 0.45, 0.1, 1.0),
        ('text_similarity', 0.45, 0.2, 1.0),
        ('max_fit_mm', 0.6, 0.05, 2.0),
        ('timeout_ms', 8000, 500, 15000),
    ]:
        val = float(recipe.get(key, default))
        if not math.isfinite(val) or not lo <= val <= hi:
            raise ValueError('Invalid silkscreen ' + key)
    # This station uses a local service, not an arbitrary image-upload endpoint.
    if recipe.get('endpoint', 'tcp://127.0.0.1:5555') != 'tcp://127.0.0.1:5555':
        raise ValueError(
            'Use the deployed local PaddleOCR service at tcp://127.0.0.1:5555'
        )
    return recipe


def recognize(image, *, timeout_ms=8000):
    """One REQ socket per call/thread; bounded timeout, CPU only, no model downloads."""
    import zmq

    ok, encoded = cv2.imencode('.png', image)
    if not ok:
        raise ValueError('Could not encode the undistorted frame for OCR')
    context = zmq.Context.instance()
    socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.SNDTIMEO, int(timeout_ms))
    socket.connect('tcp://127.0.0.1:5555')
    try:
        socket.send_multipart(
            [
                json.dumps(
                    dict(
                        op='recognize_json',
                        encoding='png',
                        profile='legacy_en',
                        dispatch='cpu',
                        use_angle_cls=True,
                    )
                ).encode(),
                encoded.tobytes(),
            ]
        )
        if not socket.poll(int(timeout_ms)):
            raise ValueError('PaddleOCR CPU service timed out; no registration result')
        reply = socket.recv()
        if reply.startswith(b'ERROR:'):
            raise ValueError(reply.decode(errors='replace'))
        data = json.loads(reply)
        lines = []
        for line in data['lines']:
            box = np.asarray(line['box'], dtype=float)
            score = float(line['score'])
            if (
                box.shape != (4, 2)
                or not np.isfinite(box).all()
                or not math.isfinite(score)
            ):
                continue
            if not 0 <= score <= 1 or abs(cv2.contourArea(box.astype('float32'))) < 4:
                continue
            lines.append(dict(text=str(line['text']), score=score, box=box.tolist()))
        return lines
    except zmq.ZMQError as exc:
        raise ValueError('PaddleOCR CPU service unavailable: ' + str(exc)) from exc
    finally:
        socket.close()


def _image_quad(box):
    # Paddle boxes are cyclic, but their starting edge changes near vertical.
    # Select the long edge and make a cyclic four-corner ordering. Both possible
    # reading directions are tested below; the two-region CAD layout resolves 180°.
    q = np.asarray(box, dtype=float)
    i = int(np.argmax(np.linalg.norm(np.roll(q, -1, axis=0) - q, axis=1)))
    q = np.roll(q, -i, axis=0)
    if cv2.contourArea(q.astype('float32'), oriented=True) < 0:
        q = q[[1, 0, 3, 2]]
    return q


def fit_boxes(board, recipe, lines):
    validate_recipe(recipe, board)
    choices = []
    for index, item in enumerate(recipe['fiducials']):
        hint = normalized(item.get('text', ''))
        matches = []
        for i, line in enumerate(lines):
            text = normalized(line['text'])
            similarity = SequenceMatcher(None, hint, text).ratio()
            # Recognition confidence describes the decoded characters, not
            # confidence in the detected rectangle. In controlled-product mode
            # both regions are selected by geometry across the FULL image;
            # unreadable/inverted FEITIAN is still a usable location fiducial.
            # Keep explicit text checks only for profiles opting into them.
            require_text = item.get('match_text', False)
            if not require_text or (
                float(line['score']) >= recipe.get('min_confidence', 0.45)
                and similarity >= recipe.get('text_similarity', 0.45)
            ):
                matches.append((i, line, similarity))
        choices.append(matches)
    if not all(choices):
        raise ValueError(
            'Two matching silkscreen regions are required; found: '
            + ', '.join(x['text'] for x in lines)
        )
    cad = np.concatenate([x['quad_mm'] for x in recipe['fiducials']])
    candidates = []
    for first, second in itertools.product(*choices):
        if first[0] == second[0]:
            continue
        a, b = _image_quad(first[1]['box']), _image_quad(second[1]['box'])
        for flip_a, flip_b in itertools.product((0, 2), repeat=2):
            image = np.concatenate(
                [np.roll(a, flip_a, axis=0), np.roll(b, flip_b, axis=0)]
            )
            # CAD Y-up -> image Y-down reflected similarity. Fit all long-edge
            # endpoints, not the short noisy center-to-center vector alone.
            x, y = cad.T
            system = np.empty((len(cad) * 2, 4))
            system[0::2] = np.column_stack([x, y, np.ones(len(x)), np.zeros(len(x))])
            system[1::2] = np.column_stack([-y, x, np.zeros(len(x)), np.ones(len(x))])
            aa, bb, tx, ty = np.linalg.lstsq(system, image.reshape(-1), rcond=None)[0]
            matrix = np.array([[aa, bb, tx], [bb, -aa, ty]])
            scale = math.hypot(aa, bb)
            if not 1 < scale < 1000:
                continue
            fitted = cad @ matrix[:, :2].T + matrix[:, 2]
            residual = np.linalg.norm(fitted - image, axis=1)
            rms = float(np.sqrt(np.mean(residual**2)) / scale)
            max_error = float(residual.max() / scale)
            # Similar width scale and small fit residual reject unrelated text,
            # clipped lines and large perspective errors. This is deliberately
            # coarse; the destination still uses its established fine detector.
            widths = [np.linalg.norm(q[1] - q[0]) for q in (a, b)]
            scales = [
                w / np.linalg.norm(np.asarray(item['quad_mm'])[1] - item['quad_mm'][0])
                for w, item in zip(widths, recipe['fiducials'])
            ]
            if max(scales) / min(scales) > 1.4:
                continue
            if rms > recipe.get('max_fit_mm', 0.6) or max_error > 2 * recipe.get(
                'max_fit_mm', 0.6
            ):
                continue
            candidates.append(
                (rms, matrix, [first[1], second[1]], (first[0], second[0]))
            )
    if not candidates:
        raise ValueError(
            'OCR boxes do not agree with the selected CAD layout; inspect glare, clipping or rectangle selection'
        )
    candidates.sort(key=lambda x: x[0])
    best = candidates[0]
    if any(c[3] != best[3] and c[0] <= best[0] + 0.15 for c in candidates[1:]):
        raise ValueError(
            'Ambiguous silkscreen pair: more than one PCB/text layout matches'
        )
    return best[1], dict(
        method='PaddleOCR CPU silkscreen (coarse)',
        matching_mode=(
            'text-and-geometry'
            if any(x.get('match_text', False) for x in recipe['fiducials'])
            else 'geometry-only'
        ),
        fit_rms_mm=best[0],
        matched_text=[x['text'] for x in best[2]],
        matched_boxes=[x['box'] for x in best[2]],
    )


def estimate_silkscreen_pose(frame, board, intrinsics, recipe, *, ocr=recognize):
    validate_recipe(recipe, board)
    if intrinsics is None:
        raise ValueError('Matching camera intrinsics are required')
    started = time.monotonic()
    image = intrinsics.undistort_image(np.asarray(frame))
    lines = ocr(image, timeout_ms=int(recipe.get('timeout_ms', 8000)))
    # Search all native pixels, without a center ROI or border exclusion.
    # Unreadable text is usable; incomplete boxes still need valid CAD geometry.
    matrix, diagnostics = fit_boxes(board, recipe, lines)
    diagnostics['seconds'] = time.monotonic() - started
    diagnostics['ocr_lines'] = lines
    result = pose_from_matrix(image, board, matrix, diagnostics)
    overlay = draw_pose_overlay(image, board, result)
    for q in diagnostics['matched_boxes']:
        cv2.polylines(overlay, [np.rint(q).astype('int32')], True, (0, 220, 255), 2)
    result['overlay'] = overlay
    return result


def validate_cad_recipe(recipe, path, board, layer):
    """Bind OCR and secondary registration to identical CAD bytes and geometry."""
    validate_recipe(recipe, board)
    if hashlib.sha256(Path(path).read_bytes()).hexdigest() != recipe.get('cad_sha256'):
        raise ValueError(
            'Main PCB CAD changed; select and save silkscreen fiducials again'
        )
    available = {(x['layer'], x['handle']): x for x in rectangles(path, board, layer)}
    for item in recipe['fiducials']:
        actual = available.get((item['layer'], item['handle']))
        if actual is None or not np.allclose(
            item['quad_mm'], actual['quad_mm'], atol=1e-5, rtol=0
        ):
            raise ValueError('Saved silkscreen region does not match the main PCB CAD')
    return recipe


def load_profile_recipe(store, name, data, board):
    recipe = data.get('primary_registration')
    if recipe is None:
        return None
    return validate_cad_recipe(
        recipe, store.asset_path(name, 'cad'), board, data['board_layer']
    )
