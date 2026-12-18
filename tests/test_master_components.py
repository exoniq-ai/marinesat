"""Master audit follow-up (A4): honest provenance of real-product bindings, reciprocity, interfaces,
real-product mating, operator-edited copies. Pure python (no Qt)."""
import pytest

from marine_sat_sim.application.component_extension import (
    MECHANICAL_ASSUMPTION, binding_inputs, eligibility, interface_notes, library_summary, model_bound_definition,
    real_definitions, real_records, reciprocity_delta, reciprocity_note, range_violations)
from marine_sat_sim.application.project import Project, new_project
from marine_sat_sim.components.bench import compatibility
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.service import apply_executable_parameters, replace

PI = 3.141592653589793


@pytest.fixture(scope='module')
def records():
    return real_records()


@pytest.fixture(scope='module')
def definitions(records):
    return real_definitions(records)


def test_eligibility_counts_unchanged(records):
    assert library_summary(records)['counts'] == {'A': 11, 'B': 11, 'C': 18, 'D': 6}


# ------------------------------------------------------------------ A4-02 reciprocity Ke = Kt
def test_dc_motor_binds_ke_equal_kt_and_keeps_the_datasheet_speed_constant(records):
    record = records['manufacturer.maxon.148877']
    inputs = binding_inputs(record)
    assert inputs['Kt']['value'] == pytest.approx(.0603) and inputs['Ke']['value'] == pytest.approx(60/(2*PI*158))
    delta = reciprocity_delta(inputs)
    assert delta == pytest.approx((.0603 - 60/(2*PI*158))/(60/(2*PI*158)))
    note = reciprocity_note(inputs)
    assert 'Ke bound = Kt' in note and 'Δ = ' in note and '%' in note and 'Speed constant' in note
    d = model_bound_definition(record)
    params = {p.key: p for p in d.parameter_set.parameters}
    ke, kt = params['Ke'], params['Kt']
    assert ke.value == kt.value == .0603 and ke.effect == 'PHYSICS-ACTIVE'
    assert ke.provenance.origin == 'IDENTIFIED' and ke.provenance.source.startswith('DERIVED FROM MANUFACTURER DATA: Ke = Kt')
    assert 'Δ = ' in ke.provenance.source and 'ds_speed_constant' in ke.provenance.source
    assert kt.provenance.origin == 'MANUFACTURER SPECIFIED'
    ds = params['ds_speed_constant']
    assert ds.value == 158 and ds.unit == 'rpm/V' and ds.effect == 'METADATA-ONLY' and ds.provenance.origin == 'MANUFACTURER SPECIFIED'
    # the model's own reciprocity check accepts the bound pair
    from marine_sat_sim.components.binding import motor_parameters
    motor_parameters(d.parameter_set.values())
    # the range message names the bound Ke, not the datasheet row
    assert any(v.startswith('Ke = 0.0603') and 'bound = Kt by reciprocity' in v for v in range_violations(record, inputs))


def test_reciprocity_failure_is_named_in_the_eligibility_reason(records, monkeypatch):
    import marine_sat_sim.application.component_extension as ce
    import marine_sat_sim.components.binding as binding
    record = records['manufacturer.maxon.148877']
    monkeypatch.setattr(ce, 'MOTOR_RANGE', {k: (0, 1e9, u) for k, (_, _, u) in ce.MOTOR_RANGE.items()})

    def reject(d):
        raise ValueError('Kt must equal Ke in SI (reciprocity)')
    monkeypatch.setattr(binding, 'validate_definition', reject)
    info = eligibility(record)
    assert info['cls'] == 'C' and 'reciprocity failure' in info['reason'] and 'Kt = Ke' in info['reason']
    assert 'Ke bound = Kt' in info['reciprocity']


# ------------------------------------------------------------------ A4-04 / A4-05 statuses
def test_kollmorgen_three_phase_rows_are_derived_not_verified(records):
    inputs = binding_inputs(records['reference.kollmorgen.kbms-35x01-a'])
    for key in ('R', 'L', 'Kt', 'Ke'):
        assert inputs[key]['status'] == 'DERIVED' and inputs[key]['formula'] and inputs[key]['inputs'], key
    assert 'line-to-line' in inputs['R']['note'] and 'line-to-line' in inputs['L']['note']
    assert '√3' in inputs['Kt']['note'] and 'Kt = Ke' in inputs['Kt']['note']
    assert inputs['R']['value'] == 4.13 and inputs['L']['value'] == pytest.approx(.032) and inputs['Kt']['value'] == 2.37
    assert inputs['J_rotor']['status'] == 'VERIFIED'
    assert reciprocity_delta(inputs) == pytest.approx(2.37/(144/1000*60/(2*PI)) - 1)        # the √3 issue, recorded not hidden
    info = eligibility(records['reference.kollmorgen.kbms-35x01-a'])
    assert info['cls'] == 'B' and set(info['derived']) >= {'R', 'L', 'Kt', 'Ke'}


def test_maxon_dc_rows_stay_verified_and_speed_limit_is_a_model_setting(records):
    inputs = binding_inputs(records['reference.maxon.608148'])
    assert inputs['R']['status'] == inputs['L']['status'] == inputs['Kt']['status'] == 'VERIFIED'
    assert inputs['speed_limit']['status'] == 'MODEL SETTING' and inputs['speed_limit']['value'] == pytest.approx(10000*2*PI/60)
    assert 'drive governor set-point taken as datasheet max speed' in inputs['speed_limit']['note'] and inputs['speed_limit']['inputs']
    d = model_bound_definition(records['reference.maxon.608148'])
    speed = next(p for p in d.parameter_set.parameters if p.key == 'speed_limit')
    assert speed.provenance.origin == 'IDENTIFIED' and speed.provenance.source.startswith('MARINESAT MODEL SETTING') and 'inputs:' in speed.provenance.source
    assert 'MODEL SETTING' in d.description and 'speed_limit=' in d.description


def test_current_sensor_bias_sign_and_encoder_noise_class_are_stated(records):
    cur = binding_inputs(records['reference.allegro-microsyste.acs724llctr-20ab'])
    assert cur['bias_A']['formula'] == 'bias = VOE / S' and 'ASSUMED positive sign' in cur['bias_A']['note']
    enc = binding_inputs(records['reference.heidenhain.768295-03'])
    assert 'noise_std_rad' not in enc                       # accuracy not in the readable source: stays UNKNOWN
    from types import SimpleNamespace
    fake = SimpleNamespace(component_type='ENCODER', parameters={
        'ppr': SimpleNamespace(label='Positions per revolution', value=8192, unit='counts/rev'),
        'acc': SimpleNamespace(label='System accuracy', value=20, unit='arcsec')})
    enc = binding_inputs(fake)
    assert enc['noise_std_rad']['status'] == 'DERIVED' and 'systematic accuracy band treated as white noise' in enc['noise_std_rad']['note']
    assert 'different error class' in enc['noise_std_rad']['note']


# ------------------------------------------------------------------ A4-03 interfaces
def test_real_motor_electrical_interface_comes_from_the_datasheet_or_is_unknown(records):
    d = model_bound_definition(records['manufacturer.maxon.148877'])
    electrical = next(i for i in d.interfaces if i.kind == 'ELECTRICAL')
    assert (electrical.minimum_voltage_V, electrical.maximum_voltage_V, electrical.required_current_A) == (0., 48., 3.17)
    a = assembly_for(new_project()); slot = next(a.slots[i.slot_id] for i in a.instances.values() if i.id == 'az_motor')
    result = compatibility(d, slot)
    assert result.checks['voltage'] == 'COMPATIBLE' and 'accepted range 0.0–48.0 V' in ' '.join(result.reasons)
    assert result.checks['current'] == 'INCOMPATIBLE'                 # 3.17 A > 3 A drive capability: told, not hidden
    # Kollmorgen: no verified voltage row -> UNKNOWN, never inferred compatible
    k = model_bound_definition(records['reference.kollmorgen.kbms-35x01-a'])
    electrical = next(i for i in k.interfaces if i.kind == 'ELECTRICAL')
    assert electrical.semantics is None and electrical.maximum_voltage_V is None
    assert compatibility(k, slot).checks['ELECTRICAL:armature'] == 'UNKNOWN'
    assert any('UNKNOWN' in line and line.startswith('ELECTRICAL:') for line in interface_notes(k))


def test_class_a_products_record_the_mechanical_assumption_and_stay_compatible(definitions):
    a = assembly_for(new_project())
    slots = {a.definitions[i.definition_id].category: a.slots[i.slot_id] for i in a.instances.values()}
    for d in definitions.values():
        status = next(p for p in d.parameter_set.parameters if p.key == 'mechanical_interface_status')
        assert status.value == MECHANICAL_ASSUMPTION and status.effect == 'METADATA-ONLY' and status.provenance.origin == 'SYNTHETIC'
        lines = interface_notes(d)
        assert any(line.startswith('MECHANICAL:') and 'ASSUMED compatible with fixture seat' in line for line in lines)
        if d.category != 'GEARBOX':
            assert any(line.startswith('SIGNAL:') and 'MODEL INTERFACE' in line for line in lines)
        assert MECHANICAL_ASSUMPTION in d.description
        assert compatibility(d, slots[d.category]).state == 'COMPATIBLE'       # the envelope gate still decides class A
    assert interface_notes(a.definitions['generic.motor.baseline']) == []


# ------------------------------------------------------------------ A4-11 real class-A products stay mated
ROLE = {'GEARBOX': 'gearbox', 'IMU': 'imu', 'CURRENT SENSOR': 'current_sensor', 'ENCODER': 'encoder', 'MOTOR': 'az_motor'}


@pytest.mark.parametrize('definition_id', sorted(real_definitions()))
def test_every_class_a_real_product_is_mated_and_round_trips(definition_id):
    from marine_sat_sim.visualization import attachments as at
    from marine_sat_sim.visualization.bench_components import component_nodes
    from marine_sat_sim.visualization.service_sequence import offset_nodes
    d = real_definitions()[definition_id]; role = ROLE[d.category]
    project = replace(new_project(), role, d, 'Real product install')
    nodes = offset_nodes(component_nodes(project, [2., 8.55, 3.], .4, 0), 'NORMAL', .4, None, None)
    report = at.attachment_report(nodes, at.cable_states(nodes))
    assert len(report) == 53 and not [c for c in report if not c['passed']], [c for c in report if not c['passed']]
    assert any(c['pair'].startswith(role + '.') for c in report)
    reopened = Project.model_validate_json(project.model_dump_json())
    assert reopened == project
    assert assembly_for(reopened).instances[role].definition_id == d.id
    reopened.validate_project(True)
