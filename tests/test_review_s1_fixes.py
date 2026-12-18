"""Regression tests for the independent review of U8b (failure classes): S1-1 manifest dialog, S1-2 the step that separates a servo loss and its
IDEAL_UPPER_BOUND partner, S2-3 no drive offered for a servo / unknown loss, S2-6 legacy attachment labels, S3-7 capability vocabulary in the catalog,
S3-8 an unsealed legacy result. Qt offscreen; no window opens."""
import json
from copy import deepcopy
from types import SimpleNamespace

import pytest

from marine_sat_sim.application import failure_class as fc
from marine_sat_sim.application import run_manifest as rm
from marine_sat_sim.application import run_verdict as rv
from test_failure_class import ideal_record, lab_manifest, rows_with, strip_host, violating, write_rows
from test_redteam1_a import do_run, manifest, project_of, qt, recorded      # noqa: F401 (qt is a fixture)

KBMS, PLE5 = 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5'


def side_record(tmp_path, record, run_id, rows=None, seal=True):
    """A run record written where run_gate looks for it: <runs>/_run_manifests/<run_id>.json, its run folder holding results.csv."""
    from marine_sat_sim.gui import run_gate
    folder = tmp_path/'runs'/run_id; folder.mkdir(parents=True, exist_ok=True)
    if rows:
        write_rows(folder/'results.csv', rows)
    data = dict(rm.finalize(record, dict(run_id=run_id, run_state='COMPLETED'), run_folder=folder), result=record['result'])
    data = rm.seal_result(data) if seal else data
    rm.write_sidecar(data, run_gate.sidecar_path(folder, run_id))
    return folder, data


def replay(host, folder, run_id):
    from marine_sat_sim.gui import run_gate
    host.replay = SimpleNamespace(rows=run_gate.stored_rows(folder/'results.csv'), metadata={})
    run_gate.replay_loaded(host, folder/'results.csv', dict(run_id=run_id))


# ================================================================ S1-1 the manifest dialog shows what every surface shows
def test_the_manifest_dialog_of_a_replay_never_prints_the_sealed_met_of_a_violating_run(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel, strip, views = strip_host(qt, tmp_path)
    folder = do_run(host, tmp_path, recorded(14))                                       # sealed MET of these samples
    write_rows(folder/'results.csv', violating(recorded(14), 'speed'))
    replay(host, folder, folder.name)
    text = run_gate.manifest_text(host)
    assert host.active_run.result['status'] == rv.NOT_MET and 'REQUIREMENT 5° NOT MET' in text and 'REQUIREMENT 5° MET' not in text.replace('"', '')
    assert rv.detail_text(host.active_run.result) in text


def test_the_manifest_dialog_applies_the_numerical_rule_and_the_servo_class(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    from test_redteam3 import invalid_project
    host, panel, strip, views = strip_host(qt, tmp_path)
    record = rm.build(invalid_project()).to_dict()
    record['result'] = rv.evaluate(recorded(14), rm.build(project_of(30.)), dict(run_state='COMPLETED'))
    assert record['result']['status'] == rv.MET
    folder, data = side_record(tmp_path, record, 'OLD-INV', recorded(14))
    replay(host, folder, 'OLD-INV')
    text = run_gate.manifest_text(host)
    assert rm.verified_result(data)['status'] == rv.MET and 'NOT EVALUATED — NUMERICALLY INVALID' in text
    host2, panel2, strip2, views2 = strip_host(qt, tmp_path/'servo', 2.)
    do_run(host2, tmp_path/'servo', recorded(14))
    text = run_gate.manifest_text(host2)
    assert f'NEXT: {fc.servo_next("HISTORICAL")}' in text and 'NEXT: FIND SUITABLE DRIVE' not in text


# ================================================================ S1-2 the step that separates a servo loss, and its partner
@pytest.mark.parametrize('installed', [False, True])
def test_the_servo_step_follows_the_registry_and_the_mode(monkeypatch, installed):
    from marine_sat_sim.advanced import controllers
    monkeypatch.setattr(controllers, 'executable', lambda name: installed and name == fc.IDEAL_FAMILY)
    if installed:
        assert fc.servo_next('ADVANCED') == fc.RUN_IDEAL and fc.servo_next('HISTORICAL') == fc.RERUN_ADVANCED == 'RE-RUN IN ADVANCED, THEN IDEAL UPPER BOUND'
    else:
        assert fc.servo_next('ADVANCED') == fc.servo_next('HISTORICAL') == fc.IDEAL_NOT_INSTALLED
        assert fc.IDEAL_NOT_INSTALLED == 'SERVO ERROR — CAUSE NOT SEPARATED · IDEAL UPPER BOUND NOT INSTALLED (controller vs actuator not separable yet)'
    rows, record = recorded(14), manifest(2.)
    shown = rv.display_result(rv.evaluate(rows, record), rows, record)
    assert rv.shown_next_step(shown) == fc.servo_next('HISTORICAL') and rv.result_line(shown).endswith(f'NEXT: {fc.servo_next("HISTORICAL")}')
    lab = rv.evaluate(rows, lab_manifest(2.))                       # sealed with the step of its time: shown with the step of now
    assert rv.shown_next_step(lab) == fc.servo_next('ADVANCED') and fc.next_of(lab['failure_class']) == fc.servo_next('ADVANCED')


def test_the_registry_says_ideal_upper_bound_is_not_executable_today_or_the_step_runs_it():
    from marine_sat_sim.advanced import controllers
    assert fc.ideal_installed() == controllers.executable(fc.IDEAL_FAMILY)
    assert fc.servo_next('ADVANCED') == (fc.RUN_IDEAL if fc.ideal_installed() else fc.IDEAL_NOT_INSTALLED)


@pytest.mark.parametrize('status, name', [(rv.MET, fc.CONTROL), (rv.NOT_MET, fc.ACTUATOR_AUTHORITY)])
def test_a_sealed_lab_class_is_separated_by_a_partner_found_later(status, name):
    main = lab_manifest(2.)
    stored = rv.evaluate(recorded(14), main)
    assert stored['failure_class']['name'] == fc.SERVO_NOT_SEPARATED
    assert rv.display_result(stored, None, main) is stored and rv.display_result(stored, None, main, partners=[]) is stored
    for partners in ([ideal_record(main, status)], lambda: [ideal_record(main, status)]):
        shown = rv.display_result(stored, None, main, partners=partners)
        assert shown['failure_class']['name'] == name and shown['failure_class']['derived'] == rv.PARTNER_LATER and stored['failure_class']['name'] == fc.SERVO_NOT_SEPARATED


def test_partners_for_reads_the_side_files_of_the_run_folders(tmp_path):
    from marine_sat_sim.gui import run_gate
    main = lab_manifest(2.)
    side = tmp_path/'runs'/run_gate.MANIFEST_DIR; side.mkdir(parents=True)
    ideal = ideal_record(main, rv.MET, run_id='IDEAL-9')
    rm.write_sidecar(ideal, side/'IDEAL-9.json')
    rm.write_sidecar(ideal_record(main, rv.MET, run_id='OTHER', family='PASSTHROUGH_PID'), side/'OTHER.json')
    (side/'broken.json').write_text('{not json', encoding='utf-8')
    found = run_gate.partners_for(main, [tmp_path/'runs'])
    assert [r['run']['run_id'] for r in found] == ['IDEAL-9'] and run_gate.partners_for(main, [side]) == found
    assert run_gate.partners_for(manifest(2.), [tmp_path/'runs']) == []                 # a HISTORICAL record can never match an ADVANCED partner
    assert run_gate.partners_for(main, [tmp_path/'nowhere']) == []


def test_the_strip_of_a_lab_run_shows_the_class_its_partner_run_separates(qt, tmp_path):
    from marine_sat_sim.gui import run_gate
    host, panel, strip, views = strip_host(qt, tmp_path, 2.)
    host.project.display = dict(host.project.display, advanced_mode=dict(mode='ADVANCED', spec=lab_spec_passthrough()))
    folder = do_run(host, tmp_path, recorded(14)); strip.refresh()
    record = host.project.display[run_gate.LAST_RUN_KEY]
    assert rm.verified_result(record)['failure_class']['name'] == fc.SERVO_NOT_SEPARATED
    assert strip.next.text() == f'NEXT: {fc.servo_next("ADVANCED")}'
    partner = ideal_record({k: v for k, v in record.items() if k not in ('result', 'result_hash', 'sidecar_path')}, rv.MET, run_id='IDEAL-1')
    rm.write_sidecar(partner, run_gate.sidecar_path(folder, 'IDEAL-1'))
    strip.refresh()
    assert run_gate._last_run(host)['result']['failure_class']['name'] == fc.CONTROL and strip.next.text() == f'NEXT: {fc.REVIEW_CONTROLLER}'
    assert rm.verified_result(record)['failure_class']['name'] == fc.SERVO_NOT_SEPARATED          # the sealed class is unchanged


def lab_spec_passthrough():
    law = dict(kind='LAB', law=dict(family='PASSTHROUGH_PID'))
    return dict(az=dict(controller=law), el=dict(controller=law))


# ================================================================ S2-3 no drive is offered for a servo or an unknown loss
def test_no_rows_derive_the_servo_class_from_the_stored_split_and_keep_an_actuator_loss():
    servo = rv.evaluate(recorded(14), manifest(2.))
    shown = rv.display_result(servo, None, manifest(2.))
    assert shown['failure_class']['name'] == fc.SERVO_NOT_SEPARATED and shown['failure_class']['derived'] == rv.FROM_SPLIT and rv.shown_next_step(shown) != rv.FIND_DRIVE
    current = rv.evaluate(recorded(15), manifest(.25))
    assert current['primary_reason'].startswith('ACTUATOR SATURATION') and rv.display_result(current, None, manifest(.25)) is current


def test_an_unknown_loss_with_evidence_columns_is_kept_and_offers_no_drive():
    level = dict(target_azimuth_rad=.5, target_elevation_rad=.3, command_target_azimuth_rad=.5, command_target_elevation_rad=.3,
                 antenna_azimuth_rad=.5, antenna_elevation_rad=.3, az_current_limit_active=False)
    rows, record = rows_with(error=1., **level), manifest(.25)
    stored = rv.evaluate(rows, record)
    assert stored['next_step'] == rv.FIND_DRIVE and stored['decomposition']['dominant'] is None
    shown = rv.display_result(stored, rows, record)
    assert shown['failure_class']['name'] == fc.UNKNOWN and rv.shown_next_step(shown) == rv.ANALYSE_RUN
    bare = rows_with(error=1.)                                       # pointing error only: tests/test_run_gate.py pins FIND for such a record
    assert rv.display_result(rv.evaluate(bare, record), bare, record).get('failure_class') is None


def test_find_offers_no_drive_where_the_drive_is_not_shown_to_be_the_cause(qt, tmp_path):
    from test_master_drive_design_gui import DEMAND
    host, panel, strip, views = strip_host(qt, tmp_path, 2.)
    do_run(host, tmp_path, recorded(14))
    boxes = panel._box_ids()
    panel.find_drive(); panel.demands[:] = [DEMAND]; panel._find_drive()
    find = host.messages[-1][1]
    assert panel.best_set and panel._box_ids() == boxes and not panel.pending_edits()
    assert 'THE DRIVE IS NOT SHOWN TO BE THE CAUSE' in find and 'NOTHING SELECTED' in find and 'APPLY DESIGN installs it' not in find


# ================================================================ S2-6 a legacy design record never prints a bare SEMANTICALLY ATTACHED
def test_a_legacy_record_reads_the_assumed_attachment():
    from marine_sat_sim.drive_design import apply as da, mechanical_fit as mf
    rec = da.design_record(KBMS, KBMS, PLE5, 1.0, None)
    legacy = deepcopy(rec)
    for axis in ('az', 'el'):
        legacy['mechanical_fit'][axis].update(states=[mf.SEMANTICALLY_ATTACHED, mf.FIT_UNKNOWN], semantically_attached_source=None)
    for record in (rec, legacy):
        line = da.mechanical_fit_line(record)
        assert line.startswith(mf.ATTACHMENT_ASSUMED_STATE) and not line.startswith(mf.SEMANTICALLY_ATTACHED + ' ·')
    assert legacy['mechanical_fit']['az']['states'][0] == mf.SEMANTICALLY_ATTACHED                  # the stored record is not changed
    motors, gears = da.catalogue()
    graph = mf.assess(motors[KBMS], gears[PLE5], semantically_attached=True, attachment_source='GRAPH EDGE az_motor — gearbox + installed definitions')
    assert mf.short_label(graph).startswith(mf.SEMANTICALLY_ATTACHED + ' ·') and mf.project_label(dict(graph, attachment_state=None)).startswith(mf.SEMANTICALLY_ATTACHED + ' (')


# ================================================================ S3-7 the catalog speaks the capability vocabulary
def test_the_catalog_words_are_capability_states():
    from marine_sat_sim.application.component_extension import real_definitions
    from marine_sat_sim.components.catalog import generic_catalog
    from marine_sat_sim.drive_design.capability import STATES, capability as part
    from marine_sat_sim.gui import replacement_capability as rc
    gear = real_definitions()['real.reference.neugart.ple080-i-10']
    state = part('reference.neugart.ple080-i-10')['state']
    assert rc.executable(gear) and rc.binding_state(gear) == state in STATES and rc.capability(gear).startswith(f'INSTALLABLE · {state}')
    assert 'REPLACEABLE' not in rc.capability(gear) and rc.GEAR_NOTE in rc.capability(gear)
    defs = generic_catalog().definitions
    motor = defs['generic.motor.higher_k']
    assert rc.executable(motor) and rc.capability_state(motor) == ('EXECUTABLE', rc.SYNTHETIC_NOTE) and 'REPLACEABLE' not in rc.capability(motor)
    other = next(d for d in defs.values() if d.category not in rc.EXECUTABLE_CATEGORIES)
    assert not rc.executable(other) and rc.capability(other).startswith('REFERENCE ONLY') and rc.binding_state(other) == 'REFERENCE ONLY'


def test_the_catalog_card_binding_is_the_capability_state(qt):
    from marine_sat_sim.application.component_extension import real_definitions
    from marine_sat_sim.components.compatibility import compatibility
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.gui.integrated_catalog import definition_card_html
    from marine_sat_sim.gui import replacement_capability as rc
    project = project_of(.25)
    gear = real_definitions()['real.reference.neugart.ple080-i-10']
    a = assembly_for(project); instance = next(i for i in a.instances.values() if 'GEARBOX' in a.slots[i.slot_id].allowed_categories)
    card = definition_card_html(gear, compatibility(gear, a.slots[instance.slot_id]), False)
    assert 'MODEL-BOUND (executable)' not in card and f'{rc.binding_state(gear)} (drive_design.capability)' in card


# ================================================================ S3-8 an unsealed legacy result passes the same rules
def test_an_unsealed_legacy_result_of_an_invalid_solution_is_not_a_met_in_the_report(tmp_path):
    from marine_sat_sim.gui import run_gate
    from test_redteam3 import invalid_project
    record = rm.build(invalid_project()).to_dict()
    record['result'] = rv.evaluate(recorded(14), rm.build(project_of(30.)), dict(run_state='COMPLETED'))
    folder, data = side_record(tmp_path, record, 'OLD-UNSEALED', recorded(14), seal=False)
    assert 'result_hash' not in data and data['result']['status'] == rv.MET
    text = run_gate.write_result_report(folder).read_text(encoding='utf-8')
    assert 'UNSEALED' in text and 'NOT EVALUATED — NUMERICALLY INVALID' in text and 'REQUIREMENT 30° MET' not in text
