"""Station-wide planar calibration selection, independent of PCB recipes.

Keep one persistent reference to the operator's original calibration folder.
Do not duplicate its sample images in every product or silently substitute a
product's old mapping when the shared selection is missing/incompatible.
"""
import json
import os
from pathlib import Path

import numpy as np

from launcher.config import atomic_json
from .planar_affine import CameraIntrinsics


def selection_path():
    return Path(os.environ.get('XDG_CONFIG_HOME', Path.home()/'.config')) / \
        'pickplace-workbench/shared-planar-calibration.json'


def selected_path():
    manifest = selection_path()
    if not manifest.exists():
        return None
    data = json.loads(manifest.read_text(encoding='utf-8'))
    if data.get('schema') != 1 or not isinstance(data.get('path'), str) or not data['path']:
        raise ValueError('Invalid shared planar calibration selection; load the calibration again')
    return Path(data['path']).expanduser().resolve()


def read_calibration(path, camera_identity=None):
    path = Path(path).expanduser().resolve()
    data = json.loads(path.read_text(encoding='utf-8'))
    if (data.get('schema') != 3 or data.get('method') != 'opencv-12pose-xy-yaw-undistorted'
            or len(data.get('samples', [])) != 12 or not data.get('plane_signature')):
        raise ValueError('Select a fitted 9 XY + 3 yaw planar calibration')
    calibration = data['calibration']
    for key, shape in (('rotation_center_px', (2,)), ('rotation_orbit_basis_px', (2, 2))):
        values = np.asarray(calibration[key], dtype=float)
        if values.shape != shape or not np.isfinite(values).all():
            raise ValueError(f'Invalid planar calibration {key}')
    matrix = np.asarray(calibration['translation']['matrix'], dtype=float)
    if matrix.shape != (2, 3) or not np.isfinite(matrix).all() or abs(np.linalg.det(matrix[:, :2])) < 1e-10:
        raise ValueError('Invalid planar XY mapping')
    if abs(np.linalg.det(calibration['rotation_orbit_basis_px'])) < 1e-6:
        raise ValueError('Invalid planar yaw mapping')
    if not np.isfinite([calibration['reference_yaw_deg'], calibration['calibration_z_mm']]).all():
        raise ValueError('Invalid planar capture yaw/Z')
    metadata = dict(data['camera'])
    metadata['backend'] = metadata['backend'].lower()
    if camera_identity is not None and metadata != camera_identity:
        raise ValueError('Shared planar calibration camera mode differs from the open camera')
    intrinsics = Path(data['intrinsics_path']).expanduser()
    if not intrinsics.is_absolute():
        intrinsics = path.parent / intrinsics
    CameraIntrinsics.load(intrinsics, metadata)
    return data


def select_calibration(path, camera_identity=None):
    path = Path(path).expanduser().resolve()
    data = read_calibration(path, camera_identity)
    atomic_json(selection_path(), {'schema': 1, 'path': str(path)})
    return data
