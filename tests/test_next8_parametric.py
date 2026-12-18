"""NEXT8 opt-in foundation; legacy fixtures must remain independent."""
import math
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.core.clock import SimulationClock
from marine_sat_sim.visualization.solar_time import earth_sun
from marine_sat_sim.parametric.assembly import from_project,compile_configuration,hot_swap,compatibility,component_checks
from marine_sat_sim.parametric.models import SimulationConfiguration,canonical
from marine_sat_sim.parametric.runs import run_configuration,compare_runs,verify_run,save_configuration,load_configuration


@pytest.fixture(scope='module')
def config():
    p=new_project();p.duration_s=.02
    return from_project(p)


def test_configuration_round_trip(config,tmp_path):
    save_configuration(config,tmp_path/'config.json')
    loaded=load_configuration(tmp_path/'config.json')
    assert canonical(loaded)==canonical(config)
    assert loaded.scientific_fingerprint==config.scientific_fingerprint
    with pytest.raises(FileExistsError):save_configuration(config,tmp_path/'config.json')


def test_legacy_exact(config):
    old=SimulationEngine(.002,.02).run(build_scenario(config.project))
    new=SimulationEngine(.002,.02).run(compile_configuration(config))
    assert new==old


def test_motor_swap(config):
    candidate=generic_catalog().definitions['generic.motor.higher_k']
    updated=hot_swap(config,'az_motor',candidate)
    assert config.components['az_motor'].parameter_set.values()['Kt']==.2
    scenario=compile_configuration(updated)
    assert scenario.axes[0].motor.parameters.kt_Nm_A==.3
    assert scenario.axes[1].motor.parameters.kt_Nm_A==.2


def test_separate_gearboxes(config):
    updated=hot_swap(config,'el_gearbox',generic_catalog().definitions['generic.gearbox.12'])
    scenario=compile_configuration(updated)
    assert [a.gearbox.ratio for a in scenario.axes]==[10,12]
    assert scenario.initial_state[17]/12==pytest.approx(config.initial_state[17]/10)


def test_sensor_swap(config):
    updated=hot_swap(config,'imu',generic_catalog().definitions['generic.imu.lower_noise'])
    scenario=compile_configuration(updated)
    assert scenario.imu.parameters.gyro_noise_std==.00005
    assert scenario.imu.parameters.seed==config.sensors.imu_seed


def test_visual_fingerprint(config):
    other=config.model_copy(deep=True)
    other.components['az_motor'].visual_asset_id='visual.generic.motor.alternate'
    assert other.configuration_hash!=config.configuration_hash
    assert other.scientific_fingerprint==config.scientific_fingerprint


def test_reject_unimplemented(config):
    other=config.model_copy(deep=True)
    other.components['az_motor'].physics_model='invented motor'
    assert compatibility(other).state=='FAIL'
    other=config.model_copy(deep=True)
    other.components['imu'].optional_physics.latency_s=.01
    assert compatibility(other).state=='FAIL'


def test_unknown_not_pass(config):
    other=config.components['az_motor'].model_copy(deep=True)
    other.interfaces=[]
    assert component_checks(config,'az_motor',other).state=='UNKNOWN'
    assert component_checks(config,'az_motor',config.components['az_motor']).state=='PASS'
    assert compatibility(config).state=='WARNING'


def test_provenance_and_satellite_roundtrip(config):
    data=config.model_dump(mode='json')
    data['components']['az_motor']['parameter_provenance'].pop('Kt')
    with pytest.raises(ValueError,match='provenance'):SimulationConfiguration.model_validate(data)
    data=config.model_dump(mode='json')
    data['components']['az_motor']['parameter_provenance']['Kt']['classification']='UNKNOWN'
    with pytest.raises(ValueError,match='UNKNOWN'):SimulationConfiguration.model_validate(data)
    other=config.model_copy(deep=True)
    other.satellite_composition.bus='metadata.example.bus'
    assert SimulationConfiguration.model_validate_json(other.model_dump_json()).satellite_composition.bus=='metadata.example.bus'
    assert other.scientific_fingerprint==config.scientific_fingerprint


def test_clock_and_sun():
    c=SimulationClock('2026-03-20T12:00:00Z')
    assert c.at_tick(500,.002)==c.at(1)
    with pytest.raises(ValueError):SimulationClock('2026-03-20T12:00:00')
    noon=earth_sun(c.epoch_utc,0);night=earth_sun(c.epoch_utc,43200)
    assert abs(noon['subsolar_latitude_deg'])<1
    assert abs(noon['subsolar_longitude_deg'])<3
    assert sum(x*y for x,y in zip(noon['sun_direction_ecef'],night['sun_direction_ecef']))<-.99
    assert math.isclose(sum(x*x for x in noon['sun_direction_ecef']),1)
    assert earth_sun(c.epoch_utc,0)==noon


def test_visual_binding_and_schema(config):
    from marine_sat_sim.parametric.presentation import bridge_message,visual_bindings
    from marine_sat_sim.application.render_scene_state import validate_bridge_message
    row=SimulationEngine(.002,.02).run(compile_configuration(config))[0]
    message=bridge_message(config,row)
    assert validate_bridge_message(message)==message
    modified=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    assert visual_bindings(modified)['az_motor']['color']!=visual_bindings(config)['az_motor']['color']
    assert visual_bindings(modified)['az_motor']['status']=='GENERIC_VISUAL'
    modified.components['az_motor'].visual_asset_id='unknown.asset'
    assert visual_bindings(modified)['az_motor']['status']=='NO_SPECIFIC_VISUAL'


def test_identity_motor_and_gear_variants(config):
    from marine_sat_sim.parametric.presentation import visual_bindings
    from marine_sat_sim.visualization.component_identity import selection_event,selection_role
    a=visual_bindings(config)
    motor=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    gear=hot_swap(config,'az_gearbox',generic_catalog().definitions['generic.gearbox.12'])
    assert a['az_motor']['component_id']=='component.az_motor'
    assert a['az_motor']['generic']['scale']!=visual_bindings(motor)['az_motor']['generic']['scale']
    assert a['az_gearbox']['generic']['scale']!=visual_bindings(gear)['az_gearbox']['generic']['scale']
    assert selection_role(selection_event('component.el_gearbox'))=='el_gearbox'
    with pytest.raises(ValueError):selection_event('actor guessing')


def test_split_geometry_has_stable_roles():
    from marine_sat_sim.visualization.antenna_geometry import build_assembly
    old=build_assembly();split=build_assembly(component_parts=True)
    assert sum(len(m.triangles) for m in old.meshes.values())==sum(len(m.triangles) for m in split.meshes.values())+sum(len(m.triangles) for m in split.components.values())
    assert {role for role,group,material in split.components}=={'az_motor','el_motor','az_gearbox','el_gearbox','encoder'}


def test_vessel_display_independent(config):
    from marine_sat_sim.application.vessel_visual_selection import set_visual
    other=config.model_copy(deep=True)
    set_visual(other.project,'visual.vessel.generic-high-detail-offshore-unreal-v3')
    assert other.scientific_fingerprint==config.scientific_fingerprint
    assert other.system.hydrodynamics==config.system.hydrodynamics


def test_science_bridge_listener_coupling(config):
    import socket
    import time
    from marine_sat_sim.visualization.runtime_transport import RuntimeListener,handshake
    from marine_sat_sim.visualization.unreal_bridge import encode_message
    from marine_sat_sim.parametric.presentation import bridge_message
    modified=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    a=SimulationEngine(.002,.02).run(compile_configuration(config))[-1]
    b=SimulationEngine(.002,.02).run(compile_configuration(modified))[-1]
    assert a['antenna_azimuth_rad']!=b['antenna_azimuth_rad']
    received=[];listener=RuntimeListener(received.append,port=0).start()
    try:
        with socket.create_connection(('127.0.0.1',listener.port),timeout=1) as sock:
            handshake(sock);sock.sendall(encode_message(bridge_message(modified,b)))
        deadline=time.monotonic()+2
        while not received and time.monotonic()<deadline:time.sleep(.01)
        assert received[0]['antenna']['azimuth_rad']==b['antenna_azimuth_rad']
        assert received[0]['component_visual_bindings']['az_motor']['component_id']=='component.az_motor'
    finally:listener.close()


def test_sun_backend_updates_existing_instances():
    from types import SimpleNamespace
    from marine_sat_sim.visualization.satellite_unreal import UnrealSatelliteBackend
    from marine_sat_sim.visualization.earth_visual import PRESENTATION_SUN
    class Material:
        def set_vector_parameter_value(self,key,value):self.last=value
    m=Material();backend=UnrealSatelliteBackend(SimpleNamespace(LinearColor=lambda *x:x))
    backend.clock_materials={'EARTH':m}
    sun=earth_sun('2026-06-21T12:00:00Z',0)
    backend._apply_simulation_sun(sun)
    assert m.last[:3]==tuple(sun['sun_direction_render'])
    backend._apply_simulation_sun(None)
    assert m.last[:3]==PRESENTATION_SUN


def test_gui_configuration_workflow(config,monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtWidgets import QApplication,QWidget
    from marine_sat_sim.gui.parametric import ParametricDialog
    app=QApplication.instance() or QApplication([])
    host=QWidget();host.project=config.project
    dialog=ParametricDialog(host)
    dialog.role.setCurrentText('az_motor')
    dialog.candidate.setCurrentIndex(dialog.candidate.findData('generic.motor.higher_k'))
    dialog.replace()
    assert dialog.config.components['az_motor'].parameter_set.values()['Kt']==.3
    assert 'NOT PHYSICALLY VALIDATED' in dialog.text.toPlainText()
    dialog.reject();host.close()


def test_run_compare_and_tamper(config,tmp_path):
    baseline=run_configuration(config,tmp_path/'baseline')
    updated=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    modified=run_configuration(updated,tmp_path/'modified')
    assert baseline!=modified
    result=compare_runs(tmp_path/'baseline',tmp_path/'modified')
    assert result['configuration_diff']
    assert any(v['maximum_absolute_difference']>0 for v in result['metrics'].values())
    assert verify_run(tmp_path/'baseline')['state']=='COMPLETED'
    with (tmp_path/'baseline'/'results.csv').open('a') as stream:stream.write('tampered')
    with pytest.raises(ValueError,match='integrity'):verify_run(tmp_path/'baseline')


def test_gui_results_baseline_candidate(config,tmp_path,monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtWidgets import QApplication,QWidget
    from marine_sat_sim.gui.parametric import ParametricDialog
    app=QApplication.instance() or QApplication([])
    host=QWidget();host.project=config.project
    dialog=ParametricDialog(host)
    try:
        run_configuration(config,tmp_path/'baseline')
        dialog.last_run=tmp_path/'baseline';dialog.show_results();dialog.set_baseline()
        assert 'VERIFIED' in dialog.run_metadata.toPlainText()
        candidate=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
        run_configuration(candidate,tmp_path/'candidate')
        dialog.last_run=tmp_path/'candidate';dialog.show_results();dialog.compare_last()
        assert dialog.tabs.currentIndex()==2
        assert dialog.comparison.topLevelItem(0).childCount()>0
        assert dialog.comparison.topLevelItem(1).childCount()>0
        assert dialog.channels.findText('pointing_error_deg')>=0
        from types import SimpleNamespace
        dialog.worker=SimpleNamespace(isRunning=lambda:True)
        with pytest.raises(ValueError,match='active run'):dialog.run_config()
        dialog.worker=None
    finally:
        dialog.close();host.close()
