"""U8a / G-050 / G-051 / G-052: every identity of an existing record is unchanged (golden values written BEFORE the change).

tests/data/manifest_golden_u8a.json holds, per representative configuration (historical, ADVANCED, ADVANCED + wind override, ADVANCED aided + wind,
DRIVE DESIGN record), the full manifest dump, manifest_id, display lines, the run metadata the start path writes (without running), the finalized
record, the effective identity, the legacy and ADVANCED fingerprints; and three real stored side files (outputs/). After the change:
  * build() gives the same manifest_id and the same fields for every configuration without a wind override; the only new key is `provenance`;
  * a configuration with a wind override gets the four environment.wind fields (a new id: DESIGN §6), and its pre-change record still
    recomputes its own id and still verifies;
  * finalize() of a pre-change record adds only run.inputs and run.resolved.<axis>.controller_law;
  * the effective identity, the legacy and ADVANCED fingerprints and every v1 comparison verdict are unchanged.
"""
import json
from copy import deepcopy
from pathlib import Path

import pytest

from marine_sat_sim.advanced import fingerprint as fp
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application.project import new_project
from marine_sat_sim.parametric.models import digest

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = json.loads((ROOT / 'tests' / 'data' / 'manifest_golden_u8a.json').read_text(encoding='utf-8'))
WIND_CASES = {'advanced_wind_override', 'advanced_wind_aided'}
CASES = sorted(GOLDEN['cases'])


def project_for(case):
    p = new_project()
    p.display = dict(p.display, **deepcopy(case['input']['display']))
    return p


def without_additions(final):
    """A finalized record minus what this change adds outside the hash (run.inputs, run.resolved.<axis>.controller_law, provenance)."""
    data = deepcopy(final)
    data.pop('provenance', None)
    run = data.get('run') or {}
    run.pop('inputs', None)
    for axis in ('az', 'el'):
        if isinstance((run.get('resolved') or {}).get(axis), dict):
            run['resolved'][axis].pop('controller_law', None)
    return data


def test_the_golden_file_covers_every_representative_record():
    assert set(GOLDEN['cases']) == {'historical', 'advanced', 'advanced_wind_override', 'advanced_wind_aided', 'drive_design'}
    assert set(GOLDEN['real_records']) == {'real_historical_baseline', 'real_historical_drive_design', 'real_advanced_drive_design'}
    lab = json.loads((ROOT / 'tests' / 'data' / 'lab_golden.json').read_text(encoding='utf-8'))['manifest_ids']
    assert GOLDEN['cases']['historical']['manifest_id'] == lab['historical_new_project']['value']          # the two golden files agree
    assert GOLDEN['cases']['advanced']['manifest_id'] == lab['advanced_phase2_aided_cf']['value']


@pytest.mark.parametrize('name', sorted(set(CASES) - WIND_CASES))
def test_build_keeps_the_id_and_every_field_of_a_record_without_a_wind_override(name):
    case = GOLDEN['cases'][name]
    manifest = rm.build(project_for(case))
    data = manifest.to_dict()
    assert manifest.manifest_id == case['manifest_id']
    assert set(data) - set(case['manifest']) == {'provenance'}
    assert {key: value for key, value in data.items() if key != 'provenance'} == case['manifest']
    assert rm.summary_line(manifest) == case['summary_line'] and rm.conditions_label(manifest) == case['conditions_label']


@pytest.mark.parametrize('name', sorted(WIND_CASES))
def test_a_wind_override_adds_only_the_four_environment_fields(name):
    case = GOLDEN['cases'][name]
    data = rm.build(project_for(case)).to_dict()
    old = case['manifest']
    assert data['manifest_id'] != case['manifest_id']                                    # new content in the hash (DESIGN §6)
    for key in rm.ID_FIELDS:
        if key != 'environment':
            assert data[key] == old[key], key
    wind = data['environment']['wind']
    assert set(wind) - set(old['environment']['wind']) == set(rm.WIND_OVERRIDE_KEYS)
    assert {key: wind[key] for key in old['environment']['wind']} == old['environment']['wind']
    assert {k: v for k, v in data['environment'].items() if k != 'wind'} == {k: v for k, v in old['environment'].items() if k != 'wind'}
    assert {k: v for k, v in data.items() if k not in ('manifest_id', 'environment', 'provenance', 'conditions')} == \
        {k: v for k, v in old.items() if k not in ('manifest_id', 'environment', 'conditions')}
    assert set(data['conditions']) - set(old['conditions']) == {rm.WIND_LABELS_KEY}                     # the prose, outside the hash
    assert {k: v for k, v in data['conditions'].items() if k != rm.WIND_LABELS_KEY} == old['conditions']


@pytest.mark.parametrize('name', CASES)
def test_a_stored_pre_change_record_still_recomputes_its_id_and_verifies(name, tmp_path):
    case = GOLDEN['cases'][name]
    assert rm._manifest_id(case['manifest']) == case['manifest_id'] == case['finalized']['manifest_id']
    assert rm.run_record_problem(case['finalized']) is None and rm.run_record_problem(case['manifest']) is None
    path = rm.write_sidecar(case['finalized'], tmp_path / 'record.json')
    assert rm.read_sidecar(path) == case['finalized']
    assert rm.summary_line(case['manifest']) == case['summary_line'] and rm.conditions_label(case['manifest']) == case['conditions_label']


@pytest.mark.parametrize('name', CASES)
def test_finalize_of_a_pre_change_record_adds_only_fields_outside_the_hash(name):
    case = GOLDEN['cases'][name]
    final = rm.finalize(case['manifest'], case['run_info'], run_folder='runs/RUN-GOLDEN')
    assert final['manifest_id'] == case['manifest_id'] == rm._manifest_id(final)
    assert without_additions(final) == case['finalized']
    assert final['run']['inputs']['schema'] == rm.RUN_INPUTS_SCHEMA
    assert all('controller_law' in final['run']['resolved'][axis] for axis in ('az', 'el'))


@pytest.mark.parametrize('name', sorted(set(CASES) - WIND_CASES))
def test_finalize_of_a_new_build_differs_from_the_golden_record_only_outside_the_hash(name):
    case = GOLDEN['cases'][name]
    final = rm.finalize(rm.build(project_for(case)), case['run_info'], run_folder='runs/RUN-GOLDEN')
    assert final['provenance']['schema'] == 'marinesat.provenance.v1'
    assert without_additions(final) == case['finalized']


@pytest.mark.parametrize('name', CASES)
def test_effective_identity_and_its_schema_are_unchanged(name):
    case = GOLDEN['cases'][name]
    info = case['run_info']
    assert fp.effective_identity(info) == case['effective_identity']
    assert digest(fp.identity_schema(info)) == case['identity_schema_digest']
    from marine_sat_sim.application.provenance import current
    stamped = dict(info, provenance=current())                       # what merge_metadata now adds to an ADVANCED run's metadata
    assert fp.effective_identity(stamped) == case['effective_identity'] and fp.identity_schema(stamped) == fp.identity_schema(info)


@pytest.mark.parametrize('name', CASES)
def test_legacy_and_advanced_fingerprints_are_unchanged(name):
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.fingerprint import advanced_identity
    from marine_sat_sim.advanced.mode import resolve
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project
    case = GOLDEN['cases'][name]
    p = project_for(case)
    config = configure(import_project(p), p)
    assert config.scientific_fingerprint == case['legacy_scientific_fingerprint']
    manifest = rm.build(p)
    if manifest.model_mode != rm.ADVANCED:
        assert case['advanced_fingerprint'] is None
        return
    scenario = compile_scenario(config)
    resolved = resolve(manifest.advanced_spec, config.solver['dt_s'])
    apply_advanced(scenario, resolved, config.solver['dt_s'])
    assert advanced_identity(config, scenario, resolved)['fingerprint'] == case['advanced_fingerprint']


@pytest.mark.parametrize('name', sorted(WIND_CASES))
def test_wind_override_identities_after_the_numbers_only_fix_are_pinned(name):
    """S2-4 changed the wind-override ids once (labels left the hash); after_wind_identity_fix pins the new values."""
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.mode import resolve
    from marine_sat_sim.drive_design.apply import configure
    from marine_sat_sim.engineering.compiler import compile_scenario
    from marine_sat_sim.engineering.importer import import_project
    case = GOLDEN['cases'][name]
    pinned = case['after_wind_identity_fix']
    p = project_for(case)
    manifest = rm.build(p)
    assert manifest.manifest_id == pinned['manifest_id'] and manifest.environment['wind'] == pinned['environment_wind']
    config = configure(import_project(p), p)
    scenario = compile_scenario(config)
    apply_advanced(scenario, resolve(manifest.advanced_spec, config.solver['dt_s']), config.solver['dt_s'])
    assert json.loads(json.dumps(fp._jsonable(scenario.configuration()['wind']))) == pinned['configuration_wind']
    assert pinned['advanced_fingerprint'] == case['advanced_fingerprint']


@pytest.mark.parametrize('name', sorted(GOLDEN['real_records']))
def test_real_stored_side_files_keep_their_id_and_their_reading(name, tmp_path):
    entry = GOLDEN['real_records'][name]
    record = entry['record']
    assert rm._manifest_id(record) == record['manifest_id'] == entry['recomputed_id']
    assert rm.run_record_problem(record) == entry['problem']
    assert rm.summary_line(record) == entry['summary_line'] and rm.conditions_label(record) == entry['conditions_label']
    assert rm.read_sidecar(rm.write_sidecar(record, tmp_path / 'side.json')) == record
    on_disk = ROOT / entry['path']
    if on_disk.exists():                                                  # the file itself is unchanged too
        assert json.loads(on_disk.read_text(encoding='utf-8')) == record


def test_v1_comparison_verdicts_are_unchanged_and_v2_reads_the_duration():
    steady = GOLDEN['cases']['advanced']['run_info']
    gust = GOLDEN['cases']['advanced_wind_aided']['run_info']
    pairs = dict(steady_vs_gust=(steady, gust), steady_vs_longer=(steady, dict(steady, duration_s=40.0)), steady_vs_steady=(steady, steady))
    for name, (a, b) in pairs.items():
        result = fp.compare_effective_identity(a, b)
        assert dict(verdict=result['verdict'], note=result['note']) == GOLDEN['effective_comparison'][name], name
    assert fp.compare_effective_identity(*pairs['steady_vs_gust'])['comparison'] == fp.NOT_COMPARABLE
    assert fp.compare_effective_identity(*pairs['steady_vs_longer'])['comparison'] == fp.DIFFERENT_DURATION
    assert fp.compare_effective_identity(*pairs['steady_vs_steady'])['comparison'] == fp.EQUAL
