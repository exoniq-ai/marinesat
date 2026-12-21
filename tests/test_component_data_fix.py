"""G-033 / G-036: KBMS bus voltage basis, KBMS speed label on both paths, maxon 608148 inductance, GP 42 C 203113 / 203119 fields,
encoder UNKNOWN reasons, USER bus voltage as the only way to EXECUTABLE. Pure python (no Qt)."""
import json
import math
from pathlib import Path

import pytest

from marine_sat_sim.locations import resource_root
from marine_sat_sim.advanced import motor_models as mm
from marine_sat_sim.application import component_extension as ce
from marine_sat_sim.drive_design import capability as C, products

KBMS35, KBMS43 = 'reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-43x02-a'
MAXON = 'reference.maxon.608148'
GB3, GB26 = 'manufacturer.maxon.203113', 'manufacturer.maxon.203119'
KBMS_TABLE = {KBMS35: dict(K=2.37, R=1.5*4.13, L=1.5*.032, J=2.17e-3, I_cont=5.41, I_peak=21.9, T_cont=12.6, T_peak=40.9, mass_kg=5.17, rpm=2700),
              KBMS43: dict(K=2.31, R=1.5*3.55, L=1.5*.012, J=3.73e-3, I_cont=5.10, I_peak=18.0, T_cont=11.6, T_peak=34.6, mass_kg=3.89, rpm=3000)}


@pytest.fixture(scope='module')
def library():
    motors, gearboxes = products.library_candidates()
    return {m.id: m for m in motors}, {g.id: g for g in gearboxes}


@pytest.mark.parametrize('rid', sorted(KBMS_TABLE))
def test_kbms_record_matches_the_selection_guide_and_bus_is_the_dc_equivalent(rid, library):
    m = library[0][rid]; t = KBMS_TABLE[rid]
    for key in ('K', 'R', 'L', 'J', 'I_cont', 'I_peak', 'T_cont', 'T_peak', 'mass_kg'):
        assert getattr(m, key) == pytest.approx(t[key]), key
    assert m.speed_max == pytest.approx(t['rpm']*2*math.pi/60)
    assert m.V_bus == products.pmsm_equivalent_bus(480.) == pytest.approx(math.sqrt(3)*480.)      # RT6-01: one conversion (was √2·480, G-074)
    cap = C.capability(m)
    assert cap['fields']['V_bus']['provenance'] == C.ASSUMED and '√3' in cap['fields']['V_bus']['note'] and 'KM_SG_00073 RevH p.32/38' in cap['fields']['V_bus']['note']
    assert cap['fields']['speed_max']['provenance'] == C.ASSUMED and 'max speed not in KM_SG_00073 RevH' in cap['fields']['speed_max']['note']
    assert cap['state'] == C.MODEL_BOUND


@pytest.mark.parametrize('rid', sorted(KBMS_TABLE))
def test_advanced_path_reads_the_same_speed_label(rid, library):
    values = mm.adapt(rid).values
    cap = C.capability(library[0][rid])['fields']['speed_max']
    assert values['speed_max']['status'] == cap['provenance'] == 'ASSUMED'
    assert values['speed_max']['note'] == cap['note'] and values['speed_max']['value'] == cap['value']
    assert values['V_bus']['status'] == 'UNKNOWN'                       # ADVANCED: the bus is a USER INPUT, never defaulted


def test_maxon_608148_inductance_is_recorded_with_its_provisional_page(library):
    record = ce.real_records()[MAXON]
    p = record.parameters['terminal_inductance_phase_to_phase']
    assert p.value == 0.301 and p.unit == 'mH' and 'catalogue p.301' in p.evidence.notes and 'provisional' in p.evidence.notes
    assert library[0][MAXON].L == pytest.approx(0.301e-3) and library[0][MAXON].status['L'] == 'MODELLED'


@pytest.mark.parametrize('rid,tc,ti,eff,mass_g', [(GB3, 3.0, 4.5, .90, 260), (GB26, 7.5, 11.3, .81, 360)])
def test_gp42c_fields_are_filled_but_stay_reference_only(rid, tc, ti, eff, mass_g, library):
    g = library[1][rid]
    assert (g.T_cont, g.T_peak, g.efficiency) == (tc, ti, pytest.approx(eff)) and g.mass_kg == pytest.approx(mass_g*1e-3)
    assert g.backlash in ('0.6 deg', '0.8 deg')
    cap = C.capability(g)
    assert cap['state'] == C.REFERENCE_ONLY and 'outside the protected binding range' in cap['reasons'][0]
    assert not g.executable


@pytest.mark.parametrize('rid', ['manufacturer.renishaw.tonic', 'manufacturer.renishaw.resolute'])
def test_encoders_keep_counts_and_accuracy_unknown_with_a_reason(rid):
    data = json.loads((resource_root()/'component_library'/'component_verification_20261029.json').read_text(encoding='utf8'))
    assert 'counts/rev and accuracy depend on the ordered scale ring' in data['not_found'][rid]
    record = ce.real_records()[rid]
    assert not any(k for k in record.parameters if 'count' in k or 'accuracy' in k or 'resolution' in k)


@pytest.mark.parametrize('rid', [KBMS35, MAXON, 'manufacturer.maxon.148877'])
def test_default_bus_stays_assumed_and_a_user_bus_is_the_only_way_to_executable(rid, library):
    m = library[0][rid]
    default = C.capability(m)
    assert default['fields']['V_bus']['provenance'] == C.ASSUMED and 'V_bus' in default['assumed'] and default['state'] != C.EXECUTABLE
    user = products.with_user_bus(m, 48.)
    cap = C.capability(user)
    assert cap['fields']['V_bus']['provenance'] == C.USER and cap['fields']['V_bus']['value'] == 48.
    assert 'V_bus' not in cap['assumed'] and not any(r.startswith('V_bus') for r in cap['reasons'])
    if rid == KBMS35:                                                    # speed_max stays ASSUMED -> still MODEL-BOUND
        assert cap['state'] == C.MODEL_BOUND and 'speed_max' in cap['assumed']
    elif cap['numerics']['valid'] is not False:
        assert cap['state'] == C.EXECUTABLE and cap['reasons'] == []
    else:
        assert cap['state'] == C.MODEL_BOUND and all('V_bus' not in r for r in cap['reasons'])
    assert C.capability(m)['fields']['V_bus']['provenance'] == C.ASSUMED          # the library record is untouched


def test_a_user_bus_cannot_be_forged_by_a_changed_value_alone(library):
    import dataclasses
    forged = dataclasses.replace(library[0][KBMS35], V_bus=400.)
    assert C.capability(forged)['fields']['V_bus']['provenance'] == C.ASSUMED
    with pytest.raises(ValueError):
        products.with_user_bus(library[0][KBMS35], 0)
