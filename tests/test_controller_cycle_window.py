import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from unittest.mock import patch
from PySide6.QtWidgets import QApplication, QGroupBox
from pcbvision.controller_cycle_controls import ControllerCycleControls
from pcbvision.pick_place_cycle_window import PickPlaceCycleWindow, CycleJob
from test_backtracking_window import Camera
from test_backtracking import Scene, placement_checkpoint, secondary_baseline, make_offset


def test_controller_fields_roundtrip_and_tool_channels():
    app=QApplication.instance() or QApplication([])
    w=ControllerCycleControls()
    try:
        w.load(dict(execution_mode='lua',lua=dict(host='192.168.58.10',vacuum=dict(enabled=True,ignore_confirmation=True,output_bank=1,output_channel=1,dwell_ms=80))))
        assert w.mode.currentData()=='lua'
        assert w.config()['vacuum']['ignore_confirmation'] is True
        assert w.config()['vacuum']['dwell_ms']==80
        assert w.output_channel.maximum()==1
        w.input_bank.setCurrentIndex(1)
        assert w.input_channel.maximum()==1
        w.ignore_confirmation.setChecked(False)
        assert w.config()['vacuum']['ignore_confirmation'] is False
    finally:w.close();app.processEvents()


def test_lua_job_selects_controller_backend_without_calling_debug_runner():
    app=QApplication.instance() or QApplication([])
    scene=Scene(); job=CycleJob(scene.context,'combined',-12,[],30,execution_mode='lua',lua_config={})
    result=[];job.succeeded.connect(result.append)
    try:
        with patch('pcbvision.resident_cycle.ResidentCycleRunner') as runner, patch('pcbvision.pick_place_cycle_window.AlignmentRunner') as debug:
            runner.return_value.run_cycle.return_value={'elapsed_seconds':1.2}
            job.run()
            assert result==[{'elapsed_seconds':1.2}]
            debug.assert_not_called()
            assert runner.return_value.run_cycle.call_args.args[0]=='combined'
    finally:job.deleteLater();app.processEvents()


def test_mode_visible_config_scoped_and_cancel_remains_outside_scroll():
    from PySide6.QtWidgets import QScrollArea
    app=QApplication.instance() or QApplication([]);camera=Camera();s=camera.scene
    context=dict(s.context,name='test',pickup_offset=make_offset(s),secondary_vision=secondary_baseline(s))
    camera._production_store().pick_place_cycle_settings.return_value=dict(speed_percent=10,pickup_descent_mm=-12,route_poses_base=[],placement_checkpoint=placement_checkpoint(s))
    with patch('pcbvision.pick_place_cycle_window.load_context',return_value=context):
        w=PickPlaceCycleWindow(camera);w.show();app.processEvents()
    try:
        assert w.controller.mode.isVisible()
        assert not w.controller.isVisible()
        w.controller.mode.setCurrentIndex(1)
        w.controller.ignore_confirmation.setChecked(True)
        data=camera._production_store().save_pick_place_cycle_settings.call_args.args[1]
        assert data['execution_mode']=='lua' and data['lua']['vacuum']['ignore_confirmation']
        scroll=w.findChild(QScrollArea)
        assert not scroll.widget().isAncestorOf(w.cancel)
        assert not w.review.isChecked()
    finally:w.close();camera.close();app.processEvents()


def test_firmware_blocker_disables_all_lua_starts_and_client_remains_available():
    app=QApplication.instance() or QApplication([]);camera=Camera();s=camera.scene
    context=dict(s.context,name='test',pickup_offset=make_offset(s),secondary_vision=secondary_baseline(s))
    camera._production_store().pick_place_cycle_settings.return_value=dict(speed_percent=10,pickup_descent_mm=-12,route_poses_base=[],placement_checkpoint=placement_checkpoint(s),execution_mode='lua')
    with patch('pcbvision.pick_place_cycle_window.load_context',return_value=context):
        w=PickPlaceCycleWindow(camera)
    try:
        w.lua_status_timer.stop()
        w.review.setChecked(True)
        assert not w.start_pickup.isEnabled()
        reason='Controller V3.8.25-QX does not implement SetRobotStopOnComDisc'
        w.lua_status_received(dict(real_robot=True,lua_preload_error=reason))
        assert reason in w.lua_availability.text()
        assert not w.start_pickup.isEnabled() and not w.start_combined.isEnabled()
        w.pickup_ready=True;w.refresh_controls()
        assert not w.continue_transport.isEnabled()
        assert reason in w.continue_transport.toolTip()
        # Switching is explicit; the failure never changes the chosen mode.
        assert w.controller.mode.currentData()=='lua'
        w.pickup_ready=False;w.controller.mode.setCurrentIndex(0);w.review.setChecked(True)
        assert w.start_pickup.isEnabled() and w.start_combined.isEnabled()
        assert w.controller.enabled.isChecked() is False
    finally:w.close();camera.close();app.processEvents()


def test_lua_readiness_requires_verified_session_and_output_or_explicit_bypass():
    from pcbvision.controller_settings import cycle_block_reason,settings
    cfg=settings({})
    state=dict(real_robot=True,camera_motion_capabilities=['controller_lua_v1'])
    assert 'must succeed' in cycle_block_reason(state,cfg)
    state['lua_runtime']=dict(verified=True,config=cfg)
    assert 'Vacuum output is disabled' in cycle_block_reason(state,cfg)
    dry=settings({'vacuum':{'enabled':False,'ignore_confirmation':True}})
    dry_state=dict(state,lua_runtime=dict(verified=True,config=dry))
    assert cycle_block_reason(dry_state,dry) is None
    cfg=settings({'vacuum':{'enabled':True}})
    assert 'settings differ' in cycle_block_reason(state,cfg)
    state['lua_runtime']['config']=cfg
    assert cycle_block_reason(state,cfg) is None
    state['lua_preload_error']='unsupported firmware'
    assert cycle_block_reason(state,cfg)=='unsupported firmware'


def test_resident_controls_lock_recipe_and_expose_manual_exit():
    from pcbvision.resident_cycle import route_recipe,recipe_id
    from pcbvision.controller_settings import settings
    app=QApplication.instance() or QApplication([]);camera=Camera();s=camera.scene
    checkpoint=placement_checkpoint(s)
    context=dict(s.context,name='test',pickup_offset=make_offset(s),secondary_vision=secondary_baseline(s))
    cfg=settings({'vacuum':{'ignore_confirmation':True}})
    camera._production_store().pick_place_cycle_settings.return_value=dict(speed_percent=10,pickup_descent_mm=-12,route_poses_base=[],placement_checkpoint=checkpoint,execution_mode='lua',lua=cfg)
    with patch('pcbvision.pick_place_cycle_window.load_context',return_value=context):w=PickPlaceCycleWindow(camera)
    try:
        w.lua_status_timer.stop();w.review.setChecked(True)
        runtime=dict(verified=True,protocol=3,config=cfg,recipe_id=recipe_id(route_recipe([],10,100,checkpoint)))
        state=dict(real_robot=True,camera_motion_capabilities=['controller_lua_v1','controller_lua_resident_v3'],lua_runtime=runtime)
        w.lua_status_received(state)
        assert w.start_pickup.isEnabled() and w.controller.preload.isEnabled()
        state=dict(state,production=dict(owner=w.production_owner,id='p',waiting=True,step=1))
        w.lua_status_received(state);w.pickup_ready=True;w.refresh_controls()
        assert w.continue_transport.isEnabled() and w.end_production.isEnabled() and w.cancel.isEnabled()
        assert not w.controller.preload.isEnabled() and not w.speed.isEnabled() and not w.routes.isEnabled()
        assert not w.controller.mode.isEnabled()
        # External profile edits still invalidate the cached route signature.
        w.speed.setValue(11)
        assert not w.continue_transport.isEnabled() and 'preload' in w.lua_block_reason().lower()
    finally:w.close();camera.close();app.processEvents()
