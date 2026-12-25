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


def test_live_camera_tuning_updates_only_active_production_settings(tmp_path):
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'
        path.write_bytes(key.encode())
        sources[key] = path
    initial = camera_parameters()
    store.save('H89A', {'backend': 'mindvision', 'serial': 'SN-1'}, initial,
               (1600, 1200), 'BOARD', sources, anchor_recipe())
    updated = copy.deepcopy(initial)
    updated['exposure']['value'] = 3949.810
    updated['gamma']['value'] = 70
    profile = store.update_camera_settings('H89A', updated, (1600, 1200))
    assert profile['camera_settings']['settings']['exposure'] == 3949.810
    assert profile['camera_settings']['settings']['gamma'] == 70
    assert profile['camera_settings']['settings']['contrast'] == 150
    assert profile['camera_settings']['created_at'] == store.load('H89A')['camera_settings']['created_at']
    store._camera_store(profile['camera']).verify_applied(
        profile['camera_settings'], updated, (1600, 1200))
    assert store.asset_path('H89A', 'cad').read_bytes() == b'cad'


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
    template = dict(scene.template)
    store.save_backtracking('A', template)
    assert store.load('A')['backtracking'] == template
    from test_backtracking import make_offset
    offset = make_offset(scene, [1., 2., 12.], 17.)
    store.save_pickup_offset('A', offset)
    assert store.load('A')['pickup_offset'] == offset
    store.save('A', **kwargs, overwrite=True)
    assert store.load('A')['backtracking'] == template
    assert store.load('A')['pickup_offset'] == offset
    store.save('B', **kwargs, backtracking=template)
    assert store.load('B')['backtracking'] == template
    # Reopening the application/store retains both absolute poses and delta.
    reopened = ProductionProfileStore(tmp_path/'bundles')
    assert reopened.load('A')['pickup_offset']['target_xyz'] == [1., 2., 12.]
    assert reopened.load('A')['pickup_offset']['from_xyz'] == [0., 0., 50.]
    # A newly captured image invalidates the old nozzle target atomically.
    updated = dict(template, template_id='new-capture')
    reopened.save_backtracking('A', updated)
    assert 'pickup_offset' not in reopened.load('A')
    with pytest.raises(ValueError, match='Record nozzle target'):
        reopened.save_pickup_offset('A', offset)


def test_planar_verification_limits_are_validated_and_survive_profile_resave(tmp_path):
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'; path.write_bytes(b'fixture'); sources[key] = path
    kwargs = dict(camera_identity={'backend': 'mindvision', 'serial': 'SN'},
                  parameters=camera_parameters(), image_size=(1600, 1200),
                  board_layer='BOARD', sources=sources, anchor_recipe=anchor_recipe())
    store.save('limits', **kwargs)
    store.save_planar_verification_settings('limits', 1.3, 4.7)
    assert store.planar_verification_settings('limits') == {
        'z_tolerance_mm': 1.3, 'max_correction_mm': 4.7}
    store.save('limits', **kwargs, overwrite=True)
    reopened = ProductionProfileStore(tmp_path/'profiles')
    assert reopened.planar_verification_settings('limits') == {
        'z_tolerance_mm': 1.3, 'max_correction_mm': 4.7}
    with pytest.raises(ValueError, match='supported limits'):
        reopened.save_planar_verification_settings('limits', .05, 4.7)


def test_pick_place_cycle_settings_are_profile_scoped_and_preserved_on_save(tmp_path):
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'; path.write_bytes(b'fixture'); sources[key] = path
    kwargs = dict(camera_identity={'backend': 'mindvision', 'serial': 'SN'},
                  parameters=camera_parameters(), image_size=(1600, 1200),
                  board_layer='BOARD', sources=sources, anchor_recipe=anchor_recipe())
    store.save('cycle', **kwargs)
    assert store.pick_place_cycle_settings('cycle')['transport_segment_limit_mm'] == 100.
    assert store.pick_place_cycle_settings('cycle')['placement_checkpoint'] is None
    settings = {'pickup_descent_mm': -18.5, 'speed_percent': 4.,
                'transport_segment_limit_mm': 400.,
                'route_poses_base': [[300., 0., 220., 180., 0., 0.]]}
    from test_backtracking import Scene, placement_checkpoint
    settings['placement_checkpoint'] = placement_checkpoint(Scene())
    store.save_pick_place_cycle_settings('cycle', settings)
    store.save_return_travel_limit('cycle', 350.)
    store.save('cycle', **kwargs, overwrite=True)
    reopened = ProductionProfileStore(tmp_path/'profiles')
    loaded = reopened.pick_place_cycle_settings('cycle')
    assert loaded['execution_mode'] == 'client'
    assert loaded['lua']['vacuum']['enabled'] is False
    assert {k: loaded[k] for k in settings} == settings
    assert reopened.load('cycle')['return_travel_limit_mm'] == 350.
    for value in [0, 1001, float('nan'), float('inf')]:
        with pytest.raises(ValueError, match='between 1 and 1000'):
            reopened.save_return_travel_limit('cycle', value)
        with pytest.raises(ValueError, match='Transport segment'):
            reopened.save_pick_place_cycle_settings('cycle', dict(settings, transport_segment_limit_mm=value))
    with pytest.raises(ValueError, match='relative Z'):
        reopened.save_pick_place_cycle_settings('cycle', {**settings, 'pickup_descent_mm': 0.})
    for field, value in [('tcp_base', [1., 2.]), ('plane_xyz', [0., 0., float('nan')]),
                         ('tool_signature', '')]:
        bad = dict(settings['placement_checkpoint'], **{field: value})
        with pytest.raises(ValueError, match='Placement checkpoint'):
            reopened.save_pick_place_cycle_settings('cycle', dict(settings, placement_checkpoint=bad))


def test_secondary_fixture_baseline_survives_profile_overwrite(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import numpy as np
    from test_backtracking import Scene, secondary_baseline
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key, suffix in [('cad', '.dxf'), ('intrinsics', '.json'), ('sift', '.npz')]:
        path = tmp_path/f'{key}{suffix}'; path.write_bytes(b'fixture'); sources[key] = path
    kwargs = dict(camera_identity={'backend': 'mindvision', 'serial': 'SN'},
                  parameters=camera_parameters(), image_size=(1600, 1200),
                  board_layer='BOARD', sources=sources, anchor_recipe=anchor_recipe())
    store.save('Fixture', **kwargs)
    scene = Scene()
    template = dict(scene.template)
    store.save_backtracking('Fixture', template)
    outline = [np.array([[-5., -5.], [5., -5.], [5., 5.], [-5., 5.], [-5., -5.]])]
    monkeypatch.setattr('pcbvision.cad.load_board', lambda *_args, **_kwargs: SimpleNamespace(outline=outline))
    baseline = secondary_baseline(scene)
    store.save_secondary_vision('Fixture', baseline)
    assert store.load('Fixture')['secondary_vision'] == baseline
    store.save('Fixture', **kwargs, overwrite=True)
    reopened = ProductionProfileStore(tmp_path/'profiles')
    assert reopened.load('Fixture')['secondary_vision'] == baseline
    assert reopened.load('Fixture')['backtracking'] == template


def test_auto_fixture_checkpoint_and_baseline_are_atomic_and_preserved(tmp_path, monkeypatch):
    from test_backtracking import Scene, secondary_baseline, placement_checkpoint
    store = ProductionProfileStore(tmp_path/'profiles')
    sources = {}
    for key,suffix in [('cad','.dxf'),('intrinsics','.json'),('sift','.npz')]:
        path=tmp_path/f'{key}{suffix}';path.write_bytes(b'fixture');sources[key]=path
    kwargs=dict(camera_identity={'backend':'mindvision','serial':'SN'}, parameters=camera_parameters(),
                image_size=(1600,1200),board_layer='BOARD',sources=sources,anchor_recipe=anchor_recipe())
    store.save('Fixture',**kwargs)
    scene=Scene();baseline=secondary_baseline(scene);checkpoint=placement_checkpoint(scene)
    store.save_backtracking('Fixture',scene.template)
    monkeypatch.setattr('pcbvision.cad.load_board',lambda *a,**kw:scene.context['board'])
    heights=dict(seated=checkpoint,checkpoint=checkpoint,speed_percent=3.)
    store.save_fixture_teaching_settings('Fixture',heights)
    store.save_secondary_vision('Fixture',baseline,checkpoint=checkpoint,teaching_record={'tested':True})
    before=store.manifest_path('Fixture').read_bytes()
    bad=copy.deepcopy(checkpoint);bad['tcp_base'][0]+=1.
    with pytest.raises(ValueError,match='same measured TCP'):
        store.save_secondary_vision('Fixture',baseline,checkpoint=bad)
    assert store.manifest_path('Fixture').read_bytes()==before
    store.save('Fixture',**kwargs,overwrite=True)
    data=ProductionProfileStore(store.root).load('Fixture')
    assert data['fixture_auto_calibration']==heights
    assert data['pick_place_cycle']['placement_checkpoint']==checkpoint
    assert data['secondary_vision']==baseline
    assert data['fixture_teaching_record']=={'tested':True}
