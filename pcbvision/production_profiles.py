"""Self-contained operator profiles for repeatable PCB camera setup.

Each named production profile keeps its CAD, camera calibration, planar
calibration, probe recipe and SIFT template together with the verified camera
settings that were active when the profile was saved. The manifest references
only profile-local assets, so moving a profile directory preserves its setup.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import re
import shutil
import unicodedata

from launcher.config import atomic_json

from .camera_profiles import ProfileStore


ASSETS = {
    'cad': ('board.dxf', '.dxf'),
    'intrinsics': ('camera-intrinsics.json', '.json'),
    'planar': ('camera-to-workpiece.json', '.json'),
    'sift': ('pcb-sift-reference.npz', '.npz'),
}


def profile_root():
    return Path(os.environ.get('XDG_DATA_HOME', Path.home()/'.local/share')) / \
        'pickplace-workbench/production-profiles'


def _normalized_name(name):
    value = unicodedata.normalize('NFC', name.strip()) if isinstance(name, str) else ''
    if (not value or len(value) > 80 or any(ord(char) < 32 or char in '/\\' for char in value)):
        raise ValueError('Use a profile name of 1–80 characters without slashes')
    return value


def _directory_key(name):
    readable = re.sub(r'[^\w.-]+', '-', name, flags=re.UNICODE).strip('.-')[:40] or 'profile'
    import hashlib
    return f'{readable}-{hashlib.sha256(name.encode("utf-8")).hexdigest()[:16]}'


class ProductionProfileStore:
    """Persist validated, portable production setups under one profile root."""

    def __init__(self, root=None):
        self.root = Path(root if root is not None else profile_root()).expanduser().resolve()

    def directory(self, name):
        return self.root / _directory_key(_normalized_name(name))

    def manifest_path(self, name):
        return self.directory(name) / 'profile.json'

    def _camera_store(self, camera):
        if not isinstance(camera, dict):
            raise ValueError('Camera identity is missing from this production profile')
        return ProfileStore(camera.get('backend', ''), camera.get('serial', ''))

    def validate(self, data, *, check_assets=True):
        if (not isinstance(data, dict) or data.get('schema_version') != 1 or
                data.get('kind') != 'pcb_production_profile'):
            raise ValueError('Unsupported production profile format')
        if _normalized_name(data.get('name')) != data['name']:
            raise ValueError('Production profile name is invalid')
        if not isinstance(data.get('board_layer'), str) or not data['board_layer']:
            raise ValueError('Production profile must select a CAD outline layer')
        camera_store = self._camera_store(data.get('camera'))
        camera_store.validate(data.get('camera_settings'))
        assets = data.get('assets')
        if not isinstance(assets, dict) or set(assets) - set((*ASSETS, 'anchors')):
            raise ValueError('Invalid production profile asset map')
        for key, relative in assets.items():
            if not isinstance(relative, str) or not relative:
                raise ValueError(f'Invalid {key} asset reference')
            path = (self.directory(data['name']) / relative).resolve()
            try:
                path.relative_to(self.directory(data['name']).resolve())
            except ValueError as exc:
                raise ValueError(f'{key} asset must stay inside its production profile') from exc
            if check_assets and not path.is_file():
                raise ValueError(f'Missing {key} asset in production profile: {path.name}')
        if not {'cad', 'intrinsics'} <= assets.keys() or (not data.get('primary_registration') and not {'anchors','sift'} <= assets.keys()):
            raise ValueError('Production profile needs CAD, matching intrinsics, probe anchors and a SIFT reference')
        if 'planar_verification' in data:
            settings = data['planar_verification']
            if not isinstance(settings, dict):
                raise ValueError('Invalid planar verification settings in production profile')
            self._validate_planar_verification(settings.get('z_tolerance_mm', .5),
                                               settings.get('max_correction_mm', 2.))
        if 'fixture_auto_calibration' in data:
            from .fixture_teaching import validate_settings
            validate_settings(data['fixture_auto_calibration'])
        if 'pick_place_cycle' in data:
            self._validate_pick_place_cycle(data['pick_place_cycle'])
        self.validate_return_travel_limit(data.get('return_travel_limit_mm', 100.))
        if data.get('primary_registration'):
            primary = data['primary_registration']
            if (not isinstance(primary, dict) or primary.get('schema') != 'pcbvision.silkscreen.v1'
                    or not re.fullmatch(r'[0-9a-f]{64}', str(primary.get('cad_sha256', '')))):
                raise ValueError('Production profile needs a silkscreen recipe bound to its main CAD')
            if check_assets:
                from .cad import load_board
                from .silkscreen import validate_cad_recipe
                cad_path = self.directory(data['name']) / assets['cad']
                validate_cad_recipe(primary, cad_path, load_board(cad_path, data['board_layer']), data['board_layer'])
        if check_assets:
            if 'anchors' in assets:
                anchor_path = self.directory(data['name']) / assets['anchors']
                recipe = json.loads(anchor_path.read_text(encoding='utf-8'))
                if recipe.get('schema') != 'pcbvision.probe_anchors.v1' or len(recipe.get('probe_anchors', [])) < 2:
                    raise ValueError('Production profile needs at least two saved probe-pad anchors')
            if 'planar' in assets:
                planar_path = self.directory(data['name']) / assets['planar']
                planar = json.loads(planar_path.read_text(encoding='utf-8'))
                if (planar.get('schema') != 3 or
                        planar.get('method') != 'opencv-12pose-xy-yaw-undistorted' or
                        len(planar.get('samples', [])) != 12 or
                        not isinstance(planar.get('calibration'), dict) or
                        'calibration_z_mm' not in planar['calibration']):
                    raise ValueError('Planar asset must contain the fitted 9 XY + 3 yaw calibration and saved Z')
        return data

    def list_profiles(self):
        names, errors = [], []
        if not self.root.exists():
            return names, errors
        for manifest in sorted(self.root.glob('*/profile.json')):
            try:
                data = json.loads(manifest.read_text(encoding='utf-8'))
                if manifest != self.manifest_path(data.get('name')):
                    raise ValueError('Manifest folder does not match its profile name')
                self.validate(data)
                names.append(data['name'])
            except Exception as exc:
                errors.append(f'{manifest.parent.name}: {exc}')
        return sorted(names, key=str.casefold), errors

    def load(self, name):
        path = self.manifest_path(name)
        data = json.loads(path.read_text(encoding='utf-8'))
        self.validate(data)
        if data['name'] != _normalized_name(name):
            raise ValueError('Production profile name does not match its manifest')
        return data

    def asset_path(self, name, key):
        if key not in ASSETS and key != 'anchors':
            raise ValueError(f'Unknown profile asset: {key}')
        data = self.load(name)
        return self.directory(name) / data['assets'][key]

    def update_camera_settings(self, name, parameters, image_size):
        """Persist live SDK readback in the selected production profile.

        Exposure/gain/LUT edits are part of a production recipe, not a separate
        per-camera profile. Update only the manifest's camera recipe so trained
        CAD, intrinsics, anchors, SIFT and backtracking assets remain untouched.
        """
        data = self.load(name)
        camera_store = self._camera_store(data['camera'])
        updated = camera_store.build(name, parameters, image_size, overwrite=True)
        # Preserve the production recipe's creation timestamp even if a legacy
        # camera-only profile happens to use the same display name.
        updated['created_at'] = data['camera_settings']['created_at']
        data['camera_settings'] = updated
        self.validate(data)
        atomic_json(self.manifest_path(name), data)
        return data

    def planar_verification_settings(self, name):
        """Return saved per-product Z and correction limits, with legacy defaults."""
        data = self.load(name)
        settings = data.get('planar_verification', {})
        if not isinstance(settings, dict):
            raise ValueError('Invalid planar verification settings in production profile')
        z_tolerance = settings.get('z_tolerance_mm', .5)
        max_correction = settings.get('max_correction_mm', 2.)
        self._validate_planar_verification(z_tolerance, max_correction)
        return {'z_tolerance_mm': float(z_tolerance),
                'max_correction_mm': float(max_correction)}

    @staticmethod
    def validate_return_travel_limit(value):
        import math
        value = float(value)
        if not math.isfinite(value) or not 1. <= value <= 1000.:
            raise ValueError('Return-to-vision travel limit must be between 1 and 1000 mm')
        return value

    def save_return_travel_limit(self, name, value):
        value = self.validate_return_travel_limit(value)
        data = self.load(name)
        data['return_travel_limit_mm'] = value
        atomic_json(self.manifest_path(name), data)

    @staticmethod
    def _validate_planar_verification(z_tolerance_mm, max_correction_mm):
        import math
        values = (float(z_tolerance_mm), float(max_correction_mm))
        if (not all(math.isfinite(value) for value in values) or
                not .1 <= values[0] <= 5. or not .1 <= values[1] <= 10.):
            raise ValueError('Planar verification settings are outside supported limits')
        return values

    def save_planar_verification_settings(self, name, z_tolerance_mm, max_correction_mm):
        """Persist the planar-page safety controls under one product profile."""
        z_tolerance, max_correction = self._validate_planar_verification(
            z_tolerance_mm, max_correction_mm)
        data = self.load(name)
        data['planar_verification'] = {
            'z_tolerance_mm': z_tolerance,
            'max_correction_mm': max_correction,
        }
        atomic_json(self.manifest_path(name), data)
        return data

    @staticmethod
    def _validate_pick_place_cycle(settings):
        import math
        if not isinstance(settings, dict):
            raise ValueError('Invalid pick/place cycle settings in production profile')
        from .controller_settings import settings as lua_settings
        execution_mode = settings.get('execution_mode', 'client')
        if execution_mode not in ('client', 'lua'):
            raise ValueError('Unknown cycle execution mode')
        lua = lua_settings(settings.get('lua'))
        descent = settings.get('pickup_descent_mm')
        speed = settings.get('speed_percent', 1.)
        segment_limit = ProductionProfileStore.validate_transport_segment_limit(
            settings.get('transport_segment_limit_mm', 100.))
        poses = settings.get('route_poses_base', [])
        if (descent is not None and (not math.isfinite(float(descent)) or
                                     not .05 <= abs(float(descent)) <= 100.)):
            raise ValueError('Pickup descent must be a relative Z distance from 0.05 to 100 mm')
        if not math.isfinite(float(speed)) or not 0. < float(speed) <= 100.:
            raise ValueError('Pick/place cycle speed must be in (0, 100]%')
        if not isinstance(poses, list) or len(poses) > 48:
            raise ValueError('Pick/place cycle route must contain at most 48 base TCP poses')
        for pose in poses:
            values = [float(value) for value in pose]
            if len(values) != 6 or not all(math.isfinite(value) for value in values):
                raise ValueError('Each pick/place route waypoint must have six finite base TCP values')
        checkpoint = settings.get('placement_checkpoint')
        if checkpoint is not None:
            checkpoint = ProductionProfileStore.validate_placement_checkpoint(checkpoint)
        return {'execution_mode': execution_mode, 'lua': lua,
                'pickup_descent_mm': None if descent is None else float(descent),
                'speed_percent': float(speed),
                'transport_segment_limit_mm': segment_limit,
                'route_poses_base': [[float(value) for value in pose] for pose in poses],
                'placement_checkpoint': checkpoint}

    @staticmethod
    def validate_placement_checkpoint(checkpoint):
        """A taught approach endpoint, separate from the secondary image baseline."""
        import math
        if not isinstance(checkpoint, dict):
            raise ValueError('Record a placement checkpoint before starting the cycle')
        result = {}
        for key, count in [('tcp_base', 6), ('plane_xyz', 3)]:
            values = checkpoint.get(key)
            if not isinstance(values, (list, tuple)) or len(values) != count:
                raise ValueError('Placement checkpoint must contain a complete base TCP and workpiece XYZ pose')
            values = [float(value) for value in values]
            if not all(math.isfinite(value) for value in values):
                raise ValueError('Placement checkpoint pose must be finite')
            result[key] = values
        for key in ('fingerprint', 'plane_signature', 'tool_signature'):
            if not isinstance(checkpoint.get(key), str) or not checkpoint[key]:
                raise ValueError('Placement checkpoint calibration identity is missing')
            result[key] = checkpoint[key]
        return result

    @staticmethod
    def validate_transport_segment_limit(value):
        import math
        value = float(value)
        if not math.isfinite(value) or not 1. <= value <= 1000.:
            raise ValueError('Transport segment travel limit must be between 1 and 1000 mm')
        return value

    def pick_place_cycle_settings(self, name):
        data = self.load(name)
        return self._validate_pick_place_cycle(data.get('pick_place_cycle', {
            'pickup_descent_mm': None, 'speed_percent': 1., 'route_poses_base': []}))

    def save_pick_place_cycle_settings(self, name, settings):
        normalized = self._validate_pick_place_cycle(settings)
        data = self.load(name)
        data['pick_place_cycle'] = normalized
        atomic_json(self.manifest_path(name), data)
        return data

    def save(self, name, camera_identity, parameters, image_size, board_layer, sources,
             anchor_recipe, *, overwrite=False, backtracking=None, primary_registration=None):
        """Copy current validated setup into profile-local files and manifest."""
        name = _normalized_name(name)
        target = self.directory(name)
        manifest = target / 'profile.json'
        if manifest.exists() and not overwrite:
            raise ValueError('Production profile already exists; select it and use Save')
        existing_profile = self.load(name) if manifest.exists() else {}
        if backtracking is None and manifest.exists():
            backtracking = existing_profile.get('backtracking')
            pickup_offset = existing_profile.get('pickup_offset')
            secondary_vision = existing_profile.get('secondary_vision')
        else:
            pickup_offset = existing_profile.get('pickup_offset')
            secondary_vision = existing_profile.get('secondary_vision')
        if primary_registration is not None:
            from .cad import load_board
            from .silkscreen import validate_cad_recipe
            source_cad = (sources or {}).get('cad')
            if not source_cad:
                raise ValueError('Select the main PCB CAD before saving OCR fiducials')
            validate_cad_recipe(primary_registration, source_cad,
                                load_board(source_cad, board_layer), board_layer)
        target.mkdir(parents=True, exist_ok=True)

        camera_store = self._camera_store(camera_identity)
        camera_settings = camera_store.build(name, parameters, image_size, overwrite=overwrite)
        asset_map = {}
        sources = sources or {}
        for key, (filename, _expected_suffix) in ASSETS.items():
            source = sources.get(key)
            if source:
                source = Path(source).expanduser().resolve()
                if not source.is_file():
                    raise ValueError(f'Cannot find {key} source file: {source}')
                # Keep recognizable, stable filenames inside the profile bundle.
                asset_path = target / 'assets' / filename
                asset_path.parent.mkdir(parents=True, exist_ok=True)
                if key == 'planar':
                    # Planar calibration manifests point at training images and
                    # intrinsics. Bundle those files too and use relative paths
                    # so moving the production profile preserves the fit.
                    planar = json.loads(source.read_text(encoding='utf-8'))
                    if planar.get('schema') != 3 or planar.get('method') != 'opencv-12pose-xy-yaw-undistorted':
                        raise ValueError('Unsupported planar camera-to-workpiece calibration')
                    if (len(planar.get('samples', [])) != 12 or
                            not isinstance(planar.get('calibration'), dict) or
                            'calibration_z_mm' not in planar['calibration']):
                        raise ValueError('Planar profile must include the fitted 9 XY + 3 yaw calibration and saved Z')
                    views = asset_path.parent / 'planar-views'
                    views.mkdir(parents=True, exist_ok=True)
                    for index, sample in enumerate(planar.get('samples', []), 1):
                        image_source = Path(sample['image']).expanduser()
                        if not image_source.is_absolute():
                            image_source = source.parent / image_source
                        if not image_source.is_file():
                            raise ValueError(f'Planar calibration sample image is missing: {image_source}')
                        image_name = f'view-{index:03d}{image_source.suffix.lower() or ".png"}'
                        image_target = views / image_name
                        if image_source.resolve() != image_target.resolve():
                            shutil.copy2(image_source, image_target)
                        sample['image'] = f'planar-views/{image_name}'
                    planar['intrinsics_path'] = 'camera-intrinsics.json'
                    atomic_json(asset_path, planar)
                elif source != asset_path.resolve():
                    shutil.copy2(source, asset_path)
                asset_map[key] = str(asset_path.relative_to(target))
        if anchor_recipe:
            anchor_path = target / 'assets' / 'probe-anchor-recipe.json'
            anchor_path.parent.mkdir(parents=True, exist_ok=True)
            bundled_recipe = dict(anchor_recipe)
            if 'cad' in asset_map:
                bundled_recipe['cad_file'] = asset_map['cad']
            atomic_json(anchor_path, bundled_recipe)
            asset_map['anchors'] = str(anchor_path.relative_to(target))

        if not {'cad', 'intrinsics'} <= asset_map.keys() or (not primary_registration and not {'sift','anchors'} <= asset_map.keys()):
            raise ValueError('Save matching CAD, camera intrinsics, SIFT reference and at least two probe anchors first')
        data = {
            'schema_version': 1,
            'kind': 'pcb_production_profile',
            'name': name,
            'board_layer': str(board_layer),
            'camera': dict(camera_store.identity),
            'camera_settings': camera_settings,
            'assets': asset_map,
        }
        if primary_registration is not None:
            data['primary_registration'] = primary_registration
        if backtracking is not None:
            # Geometry fingerprints are checked before teaching/alignment;
            # changed calibration keeps the record but requires reteaching.
            data['backtracking'] = backtracking
        if pickup_offset is not None:
            data['pickup_offset'] = pickup_offset
        if secondary_vision is not None:
            data['secondary_vision'] = secondary_vision
        if 'planar_verification' in existing_profile:
            data['planar_verification'] = existing_profile['planar_verification']
        if 'pick_place_cycle' in existing_profile:
            data['pick_place_cycle'] = existing_profile['pick_place_cycle']
        for key in ('fixture_auto_calibration', 'fixture_teaching_record'):
            if key in existing_profile:
                data[key] = existing_profile[key]
        if 'return_travel_limit_mm' in existing_profile:
            data['return_travel_limit_mm'] = existing_profile['return_travel_limit_mm']
        self.validate(data, check_assets=False)
        atomic_json(manifest, data)
        self.validate(data)
        return data

    def save_silkscreen(self, name, recipe, source):
        """Save fiducial selections against the ONE production CAD asset.

        A second DXF with a matching outline is insufficient: the secondary
        detector also resolves exact pad handles/geometry on this same board.
        Change the main CAD in production setup before teaching its fiducials.
        """
        from .cad import load_board
        from .silkscreen import validate_cad_recipe
        import hashlib
        data = self.load(name)
        cad_path = self.asset_path(name, 'cad')
        if hashlib.sha256(Path(source).read_bytes()).digest() != hashlib.sha256(cad_path.read_bytes()).digest():
            raise ValueError('Save the selected main PCB CAD to the production profile first; both vision stages use that same CAD')
        board = load_board(cad_path, data['board_layer'])
        validate_cad_recipe(recipe, cad_path, board, data['board_layer'])
        data['primary_registration'] = recipe
        # Keep secondary teaching records. Their independent fingerprint still
        # checks CAD, intrinsics, planar calibration, camera settings and assets.
        # Primary templates/offsets are retained but fail their fingerprint
        # check until explicitly retaught with this new detector.
        atomic_json(self.manifest_path(name), data)
        return data

    def save_backtracking(self, name, template):
        """Atomically store the taught image pose in its existing product manifest."""
        from .backtracking import finite
        data = self.load(name)
        if template.get('schema') != 1 or not template.get('fingerprint'):
            raise ValueError('Invalid backtracking template')
        finite(template['center_px'], (2,))
        if template.get('workflow') == 'vision-first':
            from .backtracking import template_identity
            template_identity(template)
            finite(template['capture_tcp_base'], (6,))
        else:
            finite(template['pickup_xyz'], (3,))
        finite(template['capture_xyz'], (3,))
        if 'pickup_tcp_base' in template:
            finite(template['pickup_tcp_base'], (6,))
        finite([template['angle_deg'], template['capture_yaw_deg'], template['capture_z_mm'],
                template['scale_px_per_mm']], (4,))
        data['backtracking'] = template
        # A new image target may be a different PCB placement even if the
        # camera/robot calibration is identical. Never reuse its nozzle offset.
        data.pop('pickup_offset', None)
        atomic_json(self.manifest_path(name), data)

    def save_pickup_offset(self, name, offset):
        """Store the reviewed workpiece-frame vision-to-pickup offset."""
        from .backtracking import finite, validate_pickup_offset
        data = self.load(name)
        validate_pickup_offset(offset, data.get('backtracking'))
        finite(offset['from_xyz'], (3,))
        finite(offset['target_xyz'], (3,))
        finite([offset['from_yaw_deg'], offset['target_yaw_deg'], offset['dx_mm'],
                offset['dy_mm'], offset['dz_mm'], offset['yaw_delta_deg'], offset['capture_z_mm']], (7,))
        data['pickup_offset'] = offset
        atomic_json(self.manifest_path(name), data)
        return data

    def save_fixture_teaching_settings(self, name, settings):
        from .fixture_teaching import validate_settings
        data = self.load(name)
        data['fixture_auto_calibration'] = validate_settings(settings)
        atomic_json(self.manifest_path(name), data)
        return data

    def save_secondary_vision(self, name, baseline, *, checkpoint=None, teaching_record=None):
        """Persist the PCB-in-fixture pose relative to the verified camera TCP."""
        from .backtracking import finite, validate_secondary_baseline
        data = self.load(name)
        from .cad import load_board
        board = load_board(self.asset_path(name, 'cad'), data['board_layer'])
        context = {'fingerprint': (data.get('backtracking') or {}).get('fingerprint'),
                   'secondary_fingerprint': baseline.get('fingerprint'),
                   'planar': {'plane_signature': baseline.get('plane_signature')},
                   'template': data.get('backtracking'), 'board': board}
        validate_secondary_baseline(baseline, context)
        finite(baseline['matrix'], (2, 3))
        finite(baseline['center_px'], (2,))
        finite(baseline['capture_xyz'], (3,))
        finite(baseline['capture_tcp_base'], (6,))
        finite([baseline['capture_yaw_deg'], baseline['scale_px_per_mm'],
                baseline['capture_z_mm'], baseline['angle_deg']], (4,))
        if checkpoint is not None:
            from .backtracking import validate_placement_checkpoint
            validate_placement_checkpoint(checkpoint, context)
            import numpy as np
            if not np.allclose(checkpoint['tcp_base'], baseline['capture_tcp_base'], atol=1e-6, rtol=0):
                raise ValueError('Automatic checkpoint and baseline must share the same measured TCP')
            cycle = self._validate_pick_place_cycle(data.get('pick_place_cycle', {}))
            cycle['placement_checkpoint'] = checkpoint
            data['pick_place_cycle'] = cycle
            data['fixture_teaching_record'] = teaching_record
        data['secondary_vision'] = baseline
        # Commit the paired checkpoint and baseline in ONE atomic manifest write.
        # A detection/save failure never replaces only half the previous pair.
        atomic_json(self.manifest_path(name), data)
        return data
