"""WP1 legacy characterization and versioned identity contracts."""
import json
from pathlib import Path
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.engineering.importer import import_project, import_simulation_configuration, set_role_override
from marine_sat_sim.parametric.assembly import from_project, compile_configuration

ROOT = Path(__file__).resolve().parents[1]
LEGACY = '69e93f51b23581cfcf06b3cd553890630eaf9dc956b77611aaa093281dcd3b4a'


def project(assembly=False):
    p = new_project(); p.duration_s = .04
    if assembly: p.engineering = assembly_for(p)
    return p


def rows(p):
    return SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))


def test_legacy_default_is_frozen():
    assert import_project(new_project()).scientific_fingerprint == LEGACY


def test_legacy_visual_coordinate_behavior_is_preserved():
    p = project(True); q = p.model_copy(deep=True)
    q.engineering.instances['az_motor'].installation.position_m = (4., 5., 6.)
    assert import_project(p).scientific_fingerprint != import_project(q).scientific_fingerprint
    assert rows(p) == rows(q)


def test_legacy_output_selection_behavior_is_preserved():
    a = from_project(project()); b = a.model_copy(deep=True); b.output_channels = ['time_s']
    assert a.scientific_fingerprint != b.scientific_fingerprint
    assert SimulationEngine(.002, .04).run(compile_configuration(a)) == SimulationEngine(.002, .04).run(compile_configuration(b))


@pytest.mark.parametrize('instance', ['az_motor', 'el_motor', 'gearbox', 'encoder', 'antenna', 'mount'])
def test_visual_installation_is_not_physics(instance):
    p = project(True); q = p.model_copy(deep=True)
    q.engineering.instances[instance].installation.position_m = (8., 9., 10.)
    q.engineering.instances[instance].installation.orientation_rpy_rad = (.1, .2, .3)
    a, b = import_project(p), import_project(q)
    assert a.physics_identity == b.physics_identity
    assert a.identity_metadata()['presentation_identity'] != b.identity_metadata()['presentation_identity']


@pytest.mark.parametrize('field,value', [('position_m', (1., 0., -2.)), ('orientation_rpy_rad', (.1, 0., 0.))])
def test_imu_mount_is_physics_even_if_effect_label_is_wrong(field, value):
    p = project(True); q = p.model_copy(deep=True)
    setattr(q.engineering.instances['imu'].installation, field, value)
    q.engineering.instances['imu'].installation.effect = 'METADATA-ONLY'
    assert import_project(p).physics_identity != import_project(q).physics_identity


@pytest.mark.parametrize('kind,key,value', [('az_motor', 'Kt', .3), ('az_motor', 'J_rotor', .003), ('gearbox', 'ratio', 12.), ('encoder', 'counts_per_revolution', 8192)])
def test_catalog_physics_changes_identity(kind, key, value):
    p = project(True); q = p.model_copy(deep=True)
    d = q.engineering.definitions[q.engineering.instances[kind].definition_id]
    parameter = next(v for v in d.parameter_set.parameters if v.key == key)
    assert parameter.value != value
    parameter.value = value
    if key == 'Kt': next(v for v in d.parameter_set.parameters if v.key == 'Ke').value = value
    assert import_project(p).physics_identity != import_project(q).physics_identity


@pytest.mark.parametrize('kind,key,value', [('ocean', 'hs_m', 1.5), ('ocean', 'tp_s', 8.), ('ocean', 'seed', 77), ('wind', 'speed', 7.), ('satellite', 'longitude_deg', 43.)])
def test_environment_target_changes_identity(kind, key, value):
    p = project(); q = p.model_copy(deep=True)
    parameters = next(c for c in q.graph.components if c.type == kind).parameters
    assert parameters[key] != value
    parameters[key] = value
    assert import_project(p).physics_identity != import_project(q).physics_identity


def test_controller_override_and_duration_are_physics():
    a = import_project(project()); b = set_role_override(a, 'controller', {'kp': 10.})
    assert a.physics_identity != b.physics_identity
    p = project(); p.duration_s = .06
    assert a.physics_identity != import_project(p).physics_identity


def test_next8_output_is_separate_for_both_interfaces():
    a = from_project(project()); b = a.model_copy(deep=True); b.output_channels = ['time_s']
    for x, y in [(a, b), (import_simulation_configuration(a), import_simulation_configuration(b))]:
        assert x.physics_identity == y.physics_identity
        assert x.identity_metadata()['output_identity'] != y.identity_metadata()['output_identity']
        assert x.identity_metadata()['experiment_identity'] == y.identity_metadata()['experiment_identity']


def test_next8_seeds_initial_state_and_motor_are_physics():
    a = from_project(project()); changes = []
    b = a.model_copy(deep=True); b.sensors.imu_seed += 1; changes.append(b)
    b = a.model_copy(deep=True); b.initial_state[12] += .01; changes.append(b)
    b = a.model_copy(deep=True)
    next(p for p in b.components['az_motor'].parameter_set.parameters if p.key == 'R').value = 3.; changes.append(b)
    assert all(a.physics_identity != b.physics_identity for b in changes)


def test_presentation_provenance_revision_are_not_physics():
    a = import_project(project(True)); b = a.model_copy(deep=True)
    b.presentation.camera_mode = 'ANTENNA'; b.revision += 1; b.geometry_match_status = 'MATCH_DECLARED'
    b.project_payload['name'] = 'Renamed'
    b.project_payload['graph']['components'][0]['position'] = [99., 99.]
    next(iter(b.project_payload['engineering']['definitions'].values()))['description'] = 'Documentation only'
    assert a.physics_identity == b.physics_identity
    assert a.identity_metadata()['presentation_identity'] != b.identity_metadata()['presentation_identity']


def test_identity_is_pure_and_serialization_stays_legacy(monkeypatch):
    import marine_sat_sim.application.service as service
    a = import_project(project()); dump = a.model_dump_json(); old_hash = a.configuration_hash
    monkeypatch.setattr(service, 'build_scenario', lambda *_: pytest.fail('Identity must not compile/integrate'))
    m = a.identity_metadata()
    assert m['schema'] == 'marinesat.identity' and m['version'] == 2
    assert m['legacy']['scientific_fingerprint'] == a.scientific_fingerprint
    assert a.model_dump_json() == dump and a.configuration_hash == old_hash
    assert a.result_metadata()['identities'] == m
    assert type(a).model_validate_json(dump).physics_identity == a.physics_identity


def test_experiment_semantics_and_output_are_separate():
    from marine_sat_sim.experiments.models import ExperimentDefinition, ScenarioDefinition, compile_runs
    e = ExperimentDefinition(scenarios=[ScenarioDefinition(duration_s=.04)])
    a = compile_runs(e)[0]
    changed = e.model_copy(deep=True); changed.output_channels = ['time_s']; b = compile_runs(changed)[0]
    ma, mb = a.scientific_manifest['identities'], b.scientific_manifest['identities']
    assert ma['physics_identity'] == mb['physics_identity'] and ma['output_identity'] != mb['output_identity']
    assert ma['experiment_identity'] == mb['experiment_identity'] and a.input_hash == b.input_hash
    changed = e.model_copy(deep=True); changed.analysis_window.start_s = .02; c = compile_runs(changed)[0]
    assert ma['physics_identity'] == c.scientific_manifest['identities']['physics_identity']
    assert ma['experiment_identity'] != c.scientific_manifest['identities']['experiment_identity']


def test_historical_records_read_without_migration():
    from marine_sat_sim.experiments.store import Store
    store = Store(ROOT/'outputs/geo_tracking/experiments/cd0c98ab-e01e-4743-bd0b-91953619444d')
    records = store.records(); assert len(records) >= 2
    assert all('identities' not in r.scientific_manifest for r in records)
    for r in records: store.verify(r)


def test_missing_or_future_identity_is_not_silently_equal():
    from marine_sat_sim.engineering.identity import compare_identities
    m = import_project(project()).identity_metadata()
    assert compare_identities({'identities': m}, {'identities': m})['physics_equal'] is True
    assert compare_identities({'scientific_fingerprint': 'old'}, {'identities': m})['physics_equal'] is None
    assert compare_identities({'identities': dict(m, version=999)}, {'identities': m})['physics_equal'] is None
    for malformed in (None, {}, dict(m, physics_identity='bad')):
        assert compare_identities({'identities': malformed}, {'identities': m})['status'] == 'UNAVAILABLE_OR_UNSUPPORTED'


def test_next8_persisted_run_replay_and_comparison(tmp_path):
    from marine_sat_sim.parametric.runs import run_configuration, verify_run, compare_runs
    from marine_sat_sim.application.replay import Replay
    a = from_project(project()); b = a.model_copy(deep=True); b.output_channels = ['time_s']
    assert run_configuration(a, tmp_path/'a') == run_configuration(b, tmp_path/'b')
    assert verify_run(tmp_path/'a')['identities'] == a.identity_metadata()
    assert Replay.load(tmp_path/'a/results.csv').metadata['identities'] == a.identity_metadata()
    result = compare_runs(tmp_path/'a', tmp_path/'b')['identity_comparison']
    assert result['physics_equal'] is True and result['output_equal'] is False


def test_historical_retry_and_transition_preserve_original_payload(tmp_path):
    import shutil
    from marine_sat_sim.experiments.store import Store
    source = ROOT/'outputs/geo_tracking/experiments/cd0c98ab-e01e-4743-bd0b-91953619444d'
    shutil.copytree(source, tmp_path/'historical')
    store = Store(tmp_path/'historical'); old = store.records()[0]
    original = json.loads(store.record_path(old.run_id).read_text(encoding='utf-8'))['project']
    assert 'simulation_start_utc' not in original['asset_composition']
    retry = store.retry(old.run_id, reproduce=True)
    store.transition(retry, 'PREPARING')
    assert store.get(retry.run_id).input_hash == old.input_hash
    assert json.loads(store.record_path(retry.run_id).read_text(encoding='utf-8'))['project'] == original
    data = json.loads(store.record_path(retry.run_id).read_text(encoding='utf-8'))
    data['project']['duration_s'] += 1
    store.record_path(retry.run_id).write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError, match='scientific input hash'):
        store.get(retry.run_id)


@pytest.mark.parametrize('corruption', [None, {}, {'version': 999}])
def test_new_experiment_identity_is_persisted_and_checked(tmp_path, corruption):
    from marine_sat_sim.experiments.models import ExperimentDefinition, ScenarioDefinition
    from marine_sat_sim.experiments.store import Store
    store = Store.create(tmp_path, ExperimentDefinition(scenarios=[ScenarioDefinition(duration_s=.04)]))
    record = store.records()[0]
    assert record.scientific_manifest['identities']['version'] == 2
    path = store.record_path(record.run_id); data = json.loads(path.read_text(encoding='utf-8'))
    data['scientific_manifest']['identities'] = corruption
    path.write_text(json.dumps(data), encoding='utf-8')
    with pytest.raises(ValueError, match='identity metadata'):
        store.get(record.run_id)


def test_stored_report_comparison_does_not_reintegrate(tmp_path, monkeypatch):
    from marine_sat_sim.parametric.runs import run_configuration
    from marine_sat_sim.engineering.report import write_run_report, compare_stored_runs
    config = from_project(project()); run_configuration(config, tmp_path/'new')
    import shutil
    shutil.copytree(tmp_path/'new', tmp_path/'old')
    metadata_path = tmp_path/'old/metadata.json'
    metadata = json.loads(metadata_path.read_text(encoding='utf-8')); metadata.pop('identities')
    metadata_path.write_text(json.dumps(metadata), encoding='utf-8')
    monkeypatch.setattr(SimulationEngine, 'run', lambda *a, **kw: pytest.fail('Stored analysis reintegrated'))
    assert config.physics_identity in write_run_report(tmp_path/'new').read_text(encoding='utf-8')
    assert 'UNAVAILABLE (historical record)' in write_run_report(tmp_path/'old').read_text(encoding='utf-8')
    assert compare_stored_runs(tmp_path/'new', tmp_path/'old')['identity_comparison']['physics_equal'] is None
