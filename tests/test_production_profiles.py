import json
import copy

import pytest

from pcbvision.production_profiles import ProductionProfileStore, profile_root


def camera_parameters():
    size = (1600, 1200)
    return {
        'exposure': {'value': 4358.876, 'min': 100., 'max': 100000.},
        'gain': {'value': 1, 'min': 1, 'max': 16},
        'gamma': {'value': 100, 'min': 0, 'max': 200},
        'contrast': {'value': 150, 'min': 0, 'max': 200},
        'auto_exposure': False, 'reverse_x': True, 'reverse_y': False,
        'resolution_id': 3,
        'resolutions': [{'id': 3, 'label': '1600 × 1200'}],
        'acquisition_geometry': {'Width': size[0], 'Height': size[1]},
    }


def anchor_recipe():
    return {'schema': 'pcbvision.probe_anchors.v1', 'cad_file': 'old/path/board.dxf',
            'units': 'mm', 'board_origin_cad_mm': [0., 0.],
            'anchors': [], 'probe_anchors': [
                {'dxf_handle': 'A1', 'layer': 'PADS', 'center_board_mm': [1., 2.], 'radius_mm': .3},
                {'dxf_handle': 'A2', 'layer': 'PADS', 'center_board_mm': [4., 2.], 'radius_mm': .3}]}


def test_production_profile_bundles_setup_and_camera_values(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_DATA_HOME', str(tmp_path))
    store = ProductionProfileStore()
    assert profile_root() == tmp_path/'pickplace-workbench/production-profiles'
    sources = {}
    planar_view = tmp_path/'planar-view.png'
    planar_view.write_bytes(b'calibration image')
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('planar', '.json'), ('sift', '.npz')]:
        source = tmp_path/f'source-{key}{suffix}'
        if key == 'planar':
            samples = [{'image': str(planar_view)} for _ in range(12)]
            source.write_text(json.dumps({'schema': 3, 'method': 'opencv-12pose-xy-yaw-undistorted',
                                          'samples': samples,
                                          'calibration': {'calibration_z_mm': 25.},
                                          'intrinsics_path': '/old/intrinsics.json'}))
        else:
            source.write_bytes(key.encode())
        sources[key] = source
    profile = store.save('H89二代key', {'backend': 'mindvision', 'serial': 'SN-1'},
                         camera_parameters(), (1600, 1200), 'KEEPOUTLAYER', sources,
                         anchor_recipe())
    assert store.load(profile['name']) == profile
    assert store.list_profiles() == (['H89二代key'], [])
    assert profile['camera_settings']['settings'] == {
        'exposure': 4358.876, 'gain': 1, 'gamma': 100, 'contrast': 150,
        'auto_exposure': False, 'reverse_x': True, 'reverse_y': False}
    for key in sources:
        bundled = store.asset_path(profile['name'], key)
        if key == 'planar':
            planar = json.loads(bundled.read_text())
            assert planar['intrinsics_path'] == 'camera-intrinsics.json'
            assert planar['samples'][0]['image'] == 'planar-views/view-001.png'
            assert (bundled.parent/planar['samples'][0]['image']).read_bytes() == planar_view.read_bytes()
        else:
            assert bundled.read_bytes() == sources[key].read_bytes()
    recipe = json.loads(store.asset_path(profile['name'], 'anchors').read_text())
    assert len(recipe['probe_anchors']) == 2
    with pytest.raises(ValueError, match='already exists'):
        store.save('H89二代key', {'backend': 'mindvision', 'serial': 'SN-1'},
                   camera_parameters(), (1600, 1200), 'KEEPOUTLAYER', sources,
                   anchor_recipe())


def test_production_profile_rejects_missing_assets_and_wrong_camera(tmp_path):
    store = ProductionProfileStore(tmp_path)
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        source = tmp_path/f'{key}{suffix}'; source.write_bytes(b'x'); sources[key] = source
    profile = store.save('line-a', {'backend': 'mindvision', 'serial': 'SN-2'},
                         camera_parameters(), (1600, 1200), 'BOARD', sources, anchor_recipe())
    wrong_camera = copy.deepcopy(profile)
    wrong_camera['camera']['serial'] = 'SN-other'
    with pytest.raises(ValueError, match='serial'):
        store.validate(wrong_camera)
    missing_sift = copy.deepcopy(profile)
    del missing_sift['assets']['sift']
    with pytest.raises(ValueError, match='SIFT'):
        store.validate(missing_sift)


def test_backtracking_template_survives_profile_save_and_save_as(tmp_path):
    from test_backtracking import Scene
    store = ProductionProfileStore(tmp_path/'bundles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'; path.write_bytes(b'fixture'); sources[key] = path
    kwargs = dict(camera_identity={'backend': 'mindvision', 'serial': 'SN'},
                  parameters=camera_parameters(), image_size=(1600, 1200), board_layer='BOARD',
                  sources=sources, anchor_recipe=anchor_recipe())
    store.save('A', **kwargs)
    scene = Scene()
    template = dict(scene.template, pickup_xyz=[1., 2., 3.], capture_xyz=[1., 2., 50.],
                    capture_yaw_deg=17.)
    store.save_backtracking('A', template)
    assert store.load('A')['backtracking'] == template
    store.save('A', **kwargs, overwrite=True)
    assert store.load('A')['backtracking'] == template
    store.save('B', **kwargs, backtracking=template)
    assert store.load('B')['backtracking'] == template
