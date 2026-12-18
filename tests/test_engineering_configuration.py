"""Phase 1 configuration, compiler, frame, and single-run contracts."""
import inspect
from pathlib import Path

import pytest

from marine_sat_sim.application.project import new_project, load_project
from marine_sat_sim.application.service import SimulationController, build_scenario
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.models import ComponentParameter
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.engineering.compiler import compile_scenario
from marine_sat_sim.engineering.diagnostics import science_may_run, system_health, watch_findings
from marine_sat_sim.engineering.errors import ConfigurationError
from marine_sat_sim.engineering.frame import accept_live_frame, frame_from_row, frames_from_rows
from marine_sat_sim.engineering.importer import (
    import_project, import_simulation_configuration, load_engineering_configuration,
    set_ocean_seed, set_role_override, with_presentation)
from marine_sat_sim.engineering.models import EngineeringConfiguration
from marine_sat_sim.parametric.assembly import compile_configuration, from_project

ROOT = Path(__file__).resolve().parents[1]


def _short():
    project = new_project()
    project.duration_s = 0.2
    return project


def _rows(scenario, project):
    return SimulationEngine(project.dt_s, project.duration_s).run(scenario)


def _sample_row(**overrides):
    row = dict(
        time_s=0.0, vessel_surge_m=1.0, vessel_sway_m=0.2, vessel_heave_m=-0.1,
        vessel_roll_rad=0.01, vessel_pitch_rad=0.02, vessel_yaw_rad=0.4,
        vessel_u_m_s=1.5, vessel_v_m_s=-0.3, vessel_w_m_s=0.05,
        vessel_p_rad_s=0.01, vessel_q_rad_s=0.0, vessel_r_rad_s=0.02,
        antenna_azimuth_rad=0.3, antenna_elevation_rad=0.7,
        pointing_error_rad=0.01, satellite_visible=True,
    )
    row.update(overrides)
    return row


def test_frozen_and_template_compile_match_historical_solver():
    project = _short()
    compiled = _rows(compile_scenario(import_project(project)), project)
    historical = _rows(build_scenario(project), project)
    assert compiled == historical
    frozen = load_project(ROOT / 'outputs/gui_milestone_0_4_1/physics_reference.msatproj')
    assert _rows(compile_scenario(import_project(frozen)), frozen) == _rows(build_scenario(frozen), frozen)


def test_visual_camera_overlay_and_radome_do_not_change_fingerprint():
    config = import_project(_short())
    changed = with_presentation(
        config, visual_vessel_id='visual.vessel.generic-high-detail-offshore-unreal-v3',
        camera_mode='ANTENNA', overlays=False, radome_visible=False)
    assert changed.scientific_fingerprint == config.scientific_fingerprint
    assert changed.configuration_hash != config.configuration_hash


def test_motor_controller_and_seed_change_fingerprint_and_seed_changes_rows():
    project = _short()
    config = import_project(project)
    motor = set_role_override(config, 'az_motor', {'R': 4.0})
    gain = set_role_override(config, 'controller', {'kp': 10.0})
    seeded = set_ocean_seed(config, 99)
    assert motor.scientific_fingerprint != config.scientific_fingerprint
    assert gain.scientific_fingerprint != config.scientific_fingerprint
    assert seeded.scientific_fingerprint != config.scientific_fingerprint
    assert _rows(compile_scenario(seeded), project) != _rows(compile_scenario(config), project)
    assert _rows(compile_scenario(motor), project) != _rows(compile_scenario(config), project)


def test_save_reload_and_simulation_configuration_round_trip():
    config = import_project(_short())
    loaded = EngineeringConfiguration.model_validate_json(config.model_dump_json())
    assert loaded.scientific_fingerprint == config.scientific_fingerprint
    assert loaded.configuration_hash == config.configuration_hash
    source = from_project(_short())
    imported = import_simulation_configuration(source)
    assert _rows(compile_scenario(imported), source.project) == _rows(compile_configuration(source), source.project)


def test_old_project_unknown_active_field_and_missing_motor_fail_closed():
    project = _short()
    imported = import_project(project)
    assert imported.binding == 'PROJECT_NATIVE'
    broken = _short()
    broken.engineering = assembly_for(broken)
    definition = broken.engineering.definitions['generic.motor.baseline']
    definition.parameter_set.parameters.append(ComponentParameter(
        key='invented_torque', value=1.0, unit='N m', effect='PHYSICS-ACTIVE',
        binding='MOTOR.invented_torque', description='unmapped'))
    with pytest.raises(ConfigurationError, match='invented_torque'):
        import_project(broken)
    missing = _short()
    missing.graph.components = [component for component in missing.graph.components if component.type != 'az_motor']
    with pytest.raises(ConfigurationError):
        import_project(missing)


def test_reference_only_unknown_nan_and_wrong_unit_do_not_run():
    config = import_project(_short())
    data = config.model_dump(mode='json')
    data['roles']['az_motor']['classification'] = 'REFERENCE_ONLY'
    reference = EngineeringConfiguration.model_validate(data)
    assert any(item.field == 'classification' for item in __import__(
        'marine_sat_sim.engineering.validation', fromlist=['validate_configuration']).validate_configuration(reference))
    data = config.model_dump(mode='json')
    data['roles']['controller']['physics_implementation'] = 'UNKNOWN'
    unknown = EngineeringConfiguration.model_validate(data)
    from marine_sat_sim.engineering.validation import validate_configuration
    assert any(item.status == 'FAIL' and 'UNKNOWN' in item.reason for item in validate_configuration(unknown))
    data = config.model_dump(mode='json')
    data['roles']['az_motor']['parameters']['R']['unit'] = 'deg'
    wrong = EngineeringConfiguration.model_validate(data)
    assert any(item.field == 'R' and item.status == 'FAIL' for item in validate_configuration(wrong))
    data = config.model_dump(mode='json')
    data['roles']['az_motor']['parameters']['R']['value'] = float('nan')
    with pytest.raises(ConfigurationError, match='Non-finite'):
        load_engineering_configuration(data)
    controller = SimulationController(ROOT / 'outputs' / 'professional_migration' / 'r1' / 'rejected')
    with pytest.raises(ConfigurationError):
        controller.start_configuration(reference)
    assert controller.state == 'READY'
    assert controller.thread is None


def test_missing_and_unknown_visual_do_not_change_science_or_substitute_v1():
    config = import_project(_short())
    bare = with_presentation(config, visual_vessel_id=None)
    unknown = with_presentation(config, visual_vessel_id='visual.vessel.not-in-catalog')
    assert bare.scientific_fingerprint == config.scientific_fingerprint
    assert unknown.presentation.visual_vessel_id == 'visual.vessel.not-in-catalog'
    assert 'generic-research-unreal-v1' not in (unknown.presentation.visual_vessel_id or '')
    assert watch_findings(unknown)[0].status == 'FAIL'
    assert science_may_run(unknown)
    assert _rows(compile_scenario(unknown), _short()) == _rows(compile_scenario(config), _short())


def test_frame_keeps_body_velocity_and_replay_does_not_integrate(monkeypatch):
    row = _sample_row()
    frame = frame_from_row(row, 0, 'fp', 'hash')
    assert frame['schema'] == 'marinesat.frame' and frame['schema_version'] == 2
    assert frame['vessel']['motion']['linear_velocity_body_m_s'] == [1.5, -0.3, 0.05]
    assert frame['vessel']['pose']['orientation_rad'][2] == 0.4
    assert 'linear_velocity_ned_m_s' not in frame['vessel']['motion']
    assert frame['antenna']['drives'] == 'actual_plant'
    monkeypatch.setattr(SimulationEngine, 'run', lambda *args, **kwargs: (_ for _ in ()).throw(AssertionError('replay integrated')))
    frames = frames_from_rows([row, _sample_row(time_s=0.002)], 'fp', 'hash')
    assert [item['sequence'] for item in frames] == [0, 1]
    assert accept_live_frame(1, frames[0]) is False
    assert accept_live_frame(0, frames[1]) is True
    health = system_health(import_project(_short()), frames)
    assert any(item.component == 'frame' and item.status == 'PASS' for item in health)
    assert all(item.status != 'UNKNOWN' for item in health)


def test_single_run_entrypoints_do_not_launch_unreal():
    from marine_sat_sim.gui import main as gui_main
    from marine_sat_sim.gui import parametric as parametric_gui
    from marine_sat_sim.application import service as service_module
    run_source = inspect.getsource(gui_main.MainWindow.run)
    assert '_launch_high_fidelity' not in run_source
    assert 'start_configuration' in inspect.getsource(gui_main.MainWindow._start_science)
    assert 'execute_parametric_run' in inspect.getsource(parametric_gui.RunWorker.run)
    assert 'connect_visualizer_for_replay' not in inspect.getsource(gui_main.MainWindow._select_visualization)
    assert 'start_configuration' in inspect.getsource(service_module.SimulationController.start)
    assert 'EngineeringConfiguration only' in inspect.getsource(service_module._process_worker)
