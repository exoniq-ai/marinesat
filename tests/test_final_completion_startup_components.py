"""Startup rest frame and executable component binding. Not a full regression."""
import inspect
import math

import numpy as np
import pytest

from marine_sat_sim.antenna.moving_base import BaseMotion
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import assembly_for, generic_catalog
from marine_sat_sim.components.compatibility import ranked_candidates
from marine_sat_sim.components.library import install, load_library
from marine_sat_sim.components.service import apply_executable_parameters, replace
from marine_sat_sim.control_study.product_fingerprint import DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
from marine_sat_sim.engineering.compiler import compile_scenario
from marine_sat_sim.engineering.errors import ConfigurationError
from marine_sat_sim.engineering.importer import import_project, set_role_override
from marine_sat_sim.gui.components import ComponentsWorkspace, inspector
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.viewport import Viewport
from marine_sat_sim.visualization.research_vessel_mesh import VISUAL_ID
from marine_sat_sim.visualization.startup_view import startup_rest_frame

FINGERPRINT = DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT
ANCHORS = {
    'ANTENNA_MOUNT_01': (0.0, 8.0, 0.0),
    'CAMERA_FOLLOW': (16.0, 11.0, 20.0),
    'CAMERA_BOW': (26.0, 8.0, 7.0),
    'CAMERA_STERN': (-18.0, 14.0, -16.0),
    'CAMERA_ANTENNA': (5.5, 10.8, -4.5),
    'CAMERA_ENGINEERING': (22.0, 16.0, 26.0),
}


def _compiled(project):
    project = project.model_copy(deep=True)
    project.duration_s = 0.04
    return compile_scenario(import_project(project))


def _rest(**overrides):
    fields = dict(
        visual_id=VISUAL_ID, mesh_ok=True, camera='FOLLOW', anchors=ANCHORS,
        hs_m=1.0, tp_s=7.0, wave_heading_rad=0.0, vessel_yaw_rad=0.0,
    )
    fields.update(overrides)
    return startup_rest_frame(**fields)


def _plant(scenario, current=1.0):
    state = np.zeros(6)
    state[0] = current
    return scenario.plant.solve(state, np.zeros(2), BaseMotion.fixed())


def _quantize(angle, counts, noise, seed):
    draw = float(np.random.default_rng(seed).normal(0.0, noise))
    step = 2.0 * math.pi / counts
    return float(np.rint((angle + draw) / step) * step)


def test_startup_presentation_leaves_the_default_fingerprint():
    project = new_project()
    before = project.model_dump()
    frame = _rest()
    assert frame['time_s'] == 0.0
    assert frame['rest_frame'] is True
    assert project.model_dump() == before
    assert import_project(new_project()).scientific_fingerprint == FINGERPRINT
    assert import_project(project).scientific_fingerprint == FINGERPRINT
    assert import_project(project).roles['az_motor'].component_id == 'az_motor'


def test_rest_frame_shows_the_vessel_without_a_solver(monkeypatch):
    def called(*_args, **_kwargs):
        raise AssertionError('solver called')

    import marine_sat_sim.application.service as service
    import marine_sat_sim.core.simulation_engine as engine
    import marine_sat_sim.hydrodynamics.radiation as radiation
    import marine_sat_sim.scenarios.hydrodynamic_demo as hydro

    monkeypatch.setattr(service, 'build_scenario', called)
    monkeypatch.setattr(radiation, 'CumminsSolver', called)
    monkeypatch.setattr(engine.SimulationEngine, 'run', called)
    monkeypatch.setattr(hydro.HydroMotion, 'sample', called)
    frame = _rest()
    hidden = _rest(mesh_ok=False)
    follow = frame
    fit = _rest(camera='Fit Vessel')
    assert frame['use_real_vessel'] is True
    assert frame['legacy_procedural'] is False
    assert frame['position'] == [0.0, 0.0, 0.0]
    assert frame['vessel_rotation'] == [1.0, 0.0, 0.0, 0.0]
    assert frame['azimuth_deg'] == 0.0 and frame['elevation_deg'] == 0.0
    assert 'NOT MATCHED' in frame['identity_banner']
    assert 'NOT MATCHED' in frame['hud_text']
    assert 'READY' in frame['hud_text'] and '0.00' in frame['hud_text']
    assert hidden['use_real_vessel'] is False and hidden['legacy_procedural'] is False
    assert follow['camera'] == 'FOLLOW' and fit['camera'] == 'ENGINEERING'
    assert follow['product_camera'] is True and fit['product_camera'] is True
    assert follow['apply_orbit_seed'] is True and fit['apply_orbit_seed'] is True
    assert all(math.isfinite(value) for value in follow['camera_focus'] + fit['camera_focus'])
    assert (follow['orbit_distance'], follow['orbit_yaw']) != (fit['orbit_distance'], fit['orbit_yaw'])
    assert 'publish_startup_rest' in inspect.getsource(Viewport.ready_preview)
    assert 'publish_startup_rest' in inspect.getsource(Viewport.set_camera)
    assert 'ready_preview' in inspect.getsource(MainWindow.install_project)
    assert 'ready_preview' in inspect.getsource(MainWindow.reset)
    assert 'ready_preview' in inspect.getsource(MainWindow.initialize_engineering_layout)
    assert 'CumminsSolver' not in inspect.getsource(startup_rest_frame)
    assert 'build_scenario' not in inspect.getsource(startup_rest_frame)


def test_visual_only_reference_only_and_unsupported_choices():
    project = new_project()
    project.engineering = assembly_for(project)
    before = import_project(project).scientific_fingerprint
    colored = project.model_copy(deep=True)
    visual = colored.engineering.definitions['generic.motor.baseline'].visual
    visual.color = '#abcdef'
    visual.display_size_m = (0.4, 0.3, 0.3)
    assert import_project(colored).scientific_fingerprint == before
    assert import_project(new_project()).scientific_fingerprint == FINGERPRINT
    records = load_library(generic_catalog())
    reference = next(
        record for record in records.values()
        if not record.executable_definition_id and record.parameters
        and all(parameter.physics_effect == 'REFERENCE_ONLY' for parameter in record.parameters.values()))
    assert reference.physics_model_status != 'EXISTING_ADAPTER'
    with pytest.raises(ValueError, match='REFERENCE ONLY'):
        install(None, 'az_motor', reference, generic_catalog())
    with pytest.raises(ConfigurationError, match='REFERENCE_ONLY'):
        set_role_override(import_project(new_project()), 'rf', {'gain': 1.0})
    untouched = new_project()
    datasheet_key = next(iter(reference.parameters))
    with pytest.raises(ValueError, match='not executable'):
        apply_executable_parameters(untouched, 'az_motor', {datasheet_key: 1.0})
    with pytest.raises(ValueError, match='not executable'):
        apply_executable_parameters(untouched, 'encoder', {'sample_rate_hz': 50})
    with pytest.raises(ValueError, match='not executable'):
        apply_executable_parameters(untouched, 'az_motor', {'invented_torque': 1.0})
    with pytest.raises(ValueError, match='Gear ratio'):
        apply_executable_parameters(untouched, 'gearbox', {'ratio': 100})
    assert untouched.engineering is None


def test_motor_resistance_changes_the_executable_plant():
    baseline_project = new_project()
    edited = apply_executable_parameters(baseline_project, 'az_motor', {'R': 4.0})
    assert baseline_project.engineering is None
    assert edited.engineering.instances['az_motor'].definition_id.startswith('user.')
    assert import_project(edited).scientific_fingerprint != import_project(baseline_project).scientific_fingerprint
    assert import_project(edited).roles['az_motor'].parameters['R'].value == 4.0
    assert import_project(new_project()).scientific_fingerprint == FINGERPRINT
    baseline = _compiled(baseline_project)
    changed = _compiled(edited)
    assert baseline.axes[0].motor.parameters.resistance_ohm == 2.0
    assert changed.axes[0].motor.parameters.resistance_ohm == 4.0
    assert changed.axes[1].motor.parameters.resistance_ohm == 2.0
    current = 1.0
    base_rate = -baseline.axes[0].motor.parameters.resistance_ohm * current / baseline.axes[0].motor.parameters.inductance_H
    new_rate = -changed.axes[0].motor.parameters.resistance_ohm * current / changed.axes[0].motor.parameters.inductance_H
    assert new_rate < base_rate
    assert not np.allclose(_plant(baseline)['derivative'], _plant(changed)['derivative'])


def test_gear_ratio_changes_the_plant_ratio_and_dynamics():
    project = new_project()
    updated = replace(project, 'gearbox', generic_catalog().definitions['generic.gearbox.12'])
    baseline = _compiled(project)
    changed = _compiled(updated)
    assert list(baseline.plant.ratios) == [10.0, 10.0]
    assert list(changed.plant.ratios) == [12.0, 12.0]
    assert changed.mechanism.bodies[4].coordinate_multiplier == 12
    assert changed.mechanism.bodies[5].coordinate_multiplier == 12
    base = _plant(baseline)
    new = _plant(changed)
    assert base['drive'][0] == pytest.approx(0.2 * 1.0 * 10.0)
    assert new['drive'][0] == pytest.approx(0.2 * 1.0 * 12.0)
    assert new['drive'][0] > base['drive'][0]
    assert not np.allclose(base['derivative'], new['derivative'])


def test_encoder_resolution_or_noise_changes_the_sensor_output():
    fine = _compiled(apply_executable_parameters(new_project(), 'encoder', {
        'counts_per_revolution': 65536, 'noise_std_rad': 0.0}))
    coarse = _compiled(apply_executable_parameters(new_project(), 'encoder', {
        'counts_per_revolution': 16384, 'noise_std_rad': 0.0}))
    loud = _compiled(apply_executable_parameters(new_project(), 'encoder', {
        'counts_per_revolution': 65536, 'noise_std_rad': 0.2}))
    angle = 0.001
    fine_sample = fine.encoders[0].sample(0.0, angle)
    coarse_sample = coarse.encoders[0].sample(0.0, angle)
    loud_sample = loud.encoders[0].sample(0.0, angle)
    assert fine.encoders[0].parameters.counts_per_revolution == 65536
    assert coarse.encoders[0].parameters.counts_per_revolution == 16384
    assert fine.encoders[1].parameters.counts_per_revolution == 65536
    assert fine_sample.measured_value == pytest.approx(_quantize(
        angle, 65536, 0.0, fine.encoders[0].parameters.seed))
    assert coarse_sample.measured_value == pytest.approx(_quantize(
        angle, 16384, 0.0, coarse.encoders[0].parameters.seed))
    assert fine_sample.measured_value != coarse_sample.measured_value
    assert loud.encoders[0].parameters.noise_std_rad == pytest.approx(0.2)
    assert loud_sample.measured_value == pytest.approx(_quantize(
        angle, 65536, 0.2, loud.encoders[0].parameters.seed))
    assert loud_sample.measured_value != fine_sample.measured_value


@pytest.mark.parametrize('instance_id,definition_id', [
    ('az_motor', 'generic.motor.higher_k'),
    ('el_motor', 'generic.motor.lower_inertia'),
    ('gearbox', 'generic.gearbox.12'),
    ('encoder', 'generic.encoder.16384'),
])
def test_catalog_swaps_reach_solver_inputs(instance_id, definition_id):
    project = new_project()
    assembly = assembly_for(project)
    slot = assembly.slots[instance_id + '.slot']
    alternatives = ranked_candidates(generic_catalog(), slot, compatible_only=True)
    assert definition_id in {definition.id for definition, _result in alternatives}
    assert all(result.state != 'INCOMPATIBLE' for _definition, result in alternatives)
    definition = generic_catalog().definitions[definition_id]
    updated = replace(project, instance_id, definition)
    assert project.engineering is None
    assert updated.engineering.instances[instance_id].definition_id == definition_id
    assert len(updated.engineering.history) == 1
    config = import_project(updated)
    assert config.scientific_fingerprint != import_project(project).scientific_fingerprint
    scenario = _compiled(updated)
    if instance_id == 'az_motor':
        assert scenario.axes[0].motor.parameters.kt_Nm_A == pytest.approx(0.3)
        assert scenario.axes[1].motor.parameters.kt_Nm_A == pytest.approx(0.2)
        assert config.roles['az_motor'].component_id == definition_id
        assert config.result_metadata()['component_ids']['az_motor']['id'] == definition_id
    elif instance_id == 'el_motor':
        assert scenario.mechanism.bodies[5].inertia_com_kg_m2[1][1] == pytest.approx(0.001)
        assert scenario.mechanism.bodies[4].inertia_com_kg_m2[2][2] == pytest.approx(0.002)
        assert config.roles['el_motor'].component_id == definition_id
    elif instance_id == 'gearbox':
        assert list(scenario.plant.ratios) == [12.0, 12.0]
        assert config.roles['az_gearbox'].component_id == definition_id
        assert config.roles['el_gearbox'].parameters['ratio'].value == 12.0
    else:
        assert scenario.encoders[0].parameters.counts_per_revolution == 16384
        assert scenario.encoders[1].parameters.counts_per_revolution == 16384
        assert config.roles['encoder'].component_id == definition_id
        assert config.roles['encoder'].parameters['counts_per_revolution'].value == 16384
    assert 'replace(' in inspect.getsource(ComponentsWorkspace.commit_replacement)
    assert 'apply_project' in inspect.getsource(ComponentsWorkspace.commit_replacement)
    assert 'mark_dirty' in inspect.getsource(ComponentsWorkspace.apply_project)
    assert 'commit_replacement' in inspect.getsource(ComponentsWorkspace.replace_selected)
    assert 'apply_executable_parameters' in inspect.getsource(inspector)
