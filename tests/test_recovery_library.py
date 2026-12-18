"""Unified real-product library: eligibility against the actual executable model, binding, GUI visibility."""
import json
from types import SimpleNamespace

import pytest

from marine_sat_sim.application.component_extension import (
    eligibility, library_summary, model_bound_definition, real_definitions, real_records, verified_inputs)
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.binding import validate_definition
from marine_sat_sim.components.bench import compatibility
from marine_sat_sim.components.catalog import assembly_for, MOTOR, ENCODER, IMU, CURRENT
from marine_sat_sim.components.service import replace

BOUND_GEARBOXES = {'manufacturer.maxon.203115', 'reference.neugart.ple080-i-5', 'reference.neugart.ple080-i-10'}
BOUND_IMUS = {'manufacturer.adi.adis16470', 'manufacturer.vectornav.vn-100', 'manufacturer.vectornav.vn-200', 'manufacturer.vectornav.vn-300',
              'reference.movella.mti-630', 'reference.movella.mti-680g', 'reference.analog-devices.adis16505-2'}
BOUND_CURRENT = {'reference.allegro-microsyste.acs724llctr-20ab'}      # the others have no readable official envelope (slot check UNKNOWN)
BOUND = BOUND_GEARBOXES | BOUND_IMUS | BOUND_CURRENT


@pytest.fixture(scope='module')
def records():
    return real_records()


def test_every_real_product_is_classified_against_the_actual_model(records):
    assert len(records) == 46
    classes = {k: eligibility(r)['cls'] for k, r in records.items()}
    assert {k for k, c in classes.items() if c == 'A'} == BOUND
    for key, record in records.items():
        info = eligibility(record)
        assert info['cls'] in 'ABCD' and info['reason']
        if record.component_type == 'MOTOR':
            # No real motor fits the protected executable binding range; fully specified ones say exactly which inputs fall outside.
            assert info['cls'] in 'BC' and set(info['required']) == set(MOTOR)
            if info['cls'] == 'C': assert info['range_violations'] and 'safe binding range' in info['reason']
            else: assert info['missing']
        if record.component_type == 'ENCODER': assert set(info['required']) == set(ENCODER) and info['cls'] in 'BC'
        if record.component_type == 'IMU': assert set(info['required']) == set(IMU) and info['cls'] == 'A' and 'tilt_filter_time_s' in info['model_settings']
        if record.component_type == 'CURRENT SENSOR':
            assert set(info['required']) == set(CURRENT) and not info['missing'] and info['cls'] in 'AB'
            if info['cls'] == 'B': assert any('envelope' in m for m in info['mechanical'])
        if record.component_type in ('WIND SENSOR', 'INCLINOMETER'): assert info['cls'] == 'D'
        if record.component_type == 'ANTENNA': assert info['cls'] == 'C' and 'no RF simulation' in info['reason']
    assert 'ratio = 100 1 outside' in eligibility(records['reference.harmonic-drive-llc.csg-20-100-2uh'])['reason']
    assert eligibility(records['reference.maxon.223081'])['verified']['ratio'][0] == pytest.approx(13/3)
    assert library_summary(records)['counts'] == {'A': 11, 'B': 11, 'C': 18, 'D': 6}


def test_verified_inputs_are_datasheet_values_or_labelled_derivations(records):
    from marine_sat_sim.application.component_extension import binding_inputs
    maxon = binding_inputs(records['reference.maxon.608148'])
    assert maxon['R']['value'] == .573 and maxon['Kt']['value'] == pytest.approx(.0404) and maxon['J_rotor']['value'] == pytest.approx(181e-7)
    assert maxon['Ke']['value'] == pytest.approx(60/(2*3.141592653589793*236)) and maxon['Ke']['status'] == 'VERIFIED'
    assert maxon['L']['value'] == pytest.approx(.301e-3) and maxon['L']['status'] == 'VERIFIED'          # 2026-10-29 official catalog value
    assert maxon['speed_limit']['value'] == pytest.approx(10000*2*3.141592653589793/60)
    assert maxon['B']['status'] == 'DERIVED' and maxon['B']['formula'] == 'B = Kt · I0 / ω0'
    assert maxon['B']['value'] == pytest.approx(.0404*.277/(5600*2*3.141592653589793/60))
    assert 'DERIVED: B = Kt · I0 / ω0' in verified_inputs(records['reference.maxon.608148'])['B'][1]
    assert verified_inputs(records['reference.heidenhain.768295-03']) == {'counts_per_revolution': (8192., 'Positions per revolution')}
    imu = binding_inputs(records['manufacturer.adi.adis16470'])
    assert imu['gyro_noise_std']['status'] == 'DERIVED' and imu['gyro_noise_std']['formula'] == 'σ = N · √(fs/2), fs = 100 Hz'
    assert imu['gyro_noise_std']['value'] == pytest.approx(.008*3.141592653589793/180*50**.5)
    assert imu['accelerometer_noise_std']['value'] == pytest.approx(100e-6*9.80665*50**.5)
    assert imu['tilt_filter_time_s']['status'] == 'MODEL SETTING' and imu['tilt_filter_time_s']['value'] == .5
    adis = binding_inputs(records['reference.analog-devices.adis16505-2'])
    assert adis['gyro_noise_std']['value'] == pytest.approx(.0043*3.141592653589793/180*50**.5)       # worst axis
    cur = binding_inputs(records['reference.allegro-microsyste.acs724llctr-20ab'])
    assert cur['noise_std_A'] == dict(cur['noise_std_A'], value=.025, status='VERIFIED') and cur['bias_A']['value'] == pytest.approx(.05)
    assert cur['bias_A']['formula'] == 'bias = VOE / S' and cur['range_A']['value'] == 20.
    lem = binding_inputs(records['manufacturer.lem.hass-50-s'])
    assert lem['bias_A']['value'] == pytest.approx(.015/.625*50) and lem['noise_std_A']['formula'] == 'σ = Vpp / (6 · S)'
    # nothing fabricated: every A product only uses VERIFIED / DERIVED / MODEL SETTING inputs with a stated origin
    for key in BOUND:
        for entry in binding_inputs(records[key]).values():
            assert entry['status'] in ('VERIFIED', 'DERIVED', 'MODEL SETTING')
            if entry['status'] == 'DERIVED': assert entry['formula'] and entry['inputs']


def test_model_bound_real_products_validate_and_carry_provenance(records):
    defs = real_definitions(records)
    assert set(defs) == {'real.'+k for k in BOUND}
    a = assembly_for(new_project())
    slots = {a.definitions[i.definition_id].category: a.slots[i.slot_id] for i in a.instances.values()}
    ratios = {}
    for d in defs.values():
        validate_definition(d)
        active = [p for p in d.parameter_set.parameters if p.effect == 'PHYSICS-ACTIVE']
        for p in active:
            assert p.provenance.origin in ('MANUFACTURER SPECIFIED', 'IDENTIFIED', 'SYNTHETIC')
            if p.provenance.origin == 'IDENTIFIED': assert p.provenance.source.startswith('DERIVED FROM MANUFACTURER DATA: ') and 'inputs:' in p.provenance.source
            if p.provenance.origin == 'SYNTHETIC': assert p.key == 'tilt_filter_time_s' and 'MODEL SETTING' in p.provenance.source
        assert d.provenance.source_url_or_reference.startswith('https://') and 'real-world' in d.tags
        assert 'NOT OEM CAD' in d.visual.source and compatibility(d, slots[d.category]).state == 'COMPATIBLE'
        if d.category == 'GEARBOX':
            assert [p.key for p in active] == ['ratio'] and active[0].provenance.origin == 'MANUFACTURER SPECIFIED'; ratios[d.id] = active[0].value
    assert ratios == {'real.manufacturer.maxon.203115': 12.25, 'real.reference.neugart.ple080-i-5': 5., 'real.reference.neugart.ple080-i-10': 10.}
    assert defs['real.reference.neugart.ple080-i-5'].envelope_m == (.08, .08, .1335)
    assert defs['real.reference.movella.mti-630'].visual.display_size_m[2] < defs['real.reference.movella.mti-630'].visual.display_size_m[1]   # 28 × 31.5 × 13 mm proportions
    assert 'proportions from the official envelope' in defs['real.reference.movella.mti-630'].visual.source


def test_installed_real_gearbox_binds_the_executable_ratio_and_round_trips(records):
    from marine_sat_sim.parametric.assembly import from_project, compile_configuration
    from marine_sat_sim.application.project import Project
    project = new_project(); a = assembly_for(project)
    gearbox = next(k for k, i in a.instances.items() if a.definitions[i.definition_id].category == 'GEARBOX')
    d = real_definitions(records)['real.reference.neugart.ple080-i-10']
    updated = replace(project, gearbox, d, 'Real product install')
    config = from_project(updated); compile_configuration(config)
    bound = [c for c in config.components.values() if c.id == d.id]
    assert bound and all(c.parameter_set.values()['ratio'] == 10. for c in bound)
    reopened = Project.model_validate_json(updated.model_dump_json())
    assert assembly_for(reopened).instances[gearbox].definition_id == d.id
    assert assembly_for(reopened).definitions[d.id].provenance.source_url_or_reference.startswith('https://cdn.neugart.com')


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _catalog(qt):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    from marine_sat_sim.gui.integrated_catalog import IntegratedCatalog
    main = SimpleNamespace(project=new_project(), locked=False)
    workspace = ComponentsWorkspace(main); main.select_component = workspace.select
    return workspace, IntegratedCatalog(workspace)


def _texts(catalog):
    from PySide6.QtCore import Qt
    return [(catalog.cards.item(n).text(), str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole))) for n in range(catalog.cards.count())]


def test_real_products_are_visible_in_the_normal_catalog_and_searchable(qt):
    workspace, catalog = _catalog(qt)
    catalog.categories.setCurrentRow(0)                                       # All components, default filters
    items = _texts(catalog)
    # Target is the AZ motor: every real reference card is listed; the model-bound gearboxes appear for a gearbox target.
    assert sum(t.startswith('REAL') for t, _ in items) >= 40 and catalog.manufacturer.currentText() == 'All sources'
    first = [t for t, _ in items if 'INSTALLED' not in t][:6]
    assert first and all(t.startswith('REAL') for t in first)                 # default view leads with real products
    assert 'real-world reference' in catalog.empty.text() and 'synthetic research variants' in catalog.empty.text()
    for query, expect in (('Neugart', 'PLE080'), ('Thies', 'First Class'), ('Kollmorgen KBMS', 'KBMS'), ('Intellian', 'v100NX'),
                          ('HEIDENHAIN', 'ECN 1313'), ('Harmonic Drive', 'CSG-20')):
        catalog.search.setText(query)
        assert any(expect in t for t, _ in _texts(catalog)), query
    catalog.search.setText('Neugart'); catalog.categories.setCurrentRow(2)     # Gearboxes -> target becomes the gearbox
    assert workspace.selected_id == 'gearbox'
    keys = [k for _, k in _texts(catalog)]
    assert {'real.reference.neugart.ple080-i-5', 'real.reference.neugart.ple080-i-10'} <= set(keys)   # model-bound, installable
    catalog.categories.setCurrentRow(0)
    catalog.search.clear(); catalog.manufacturer.setCurrentText('Synthetic / research variants')
    assert all(not t.startswith('REAL') for t, _ in _texts(catalog)) and _texts(catalog)
    catalog.manufacturer.setCurrentText('Real-world verified')
    assert all(t.startswith('REAL') for t, _ in _texts(catalog))
    catalog.close(); workspace.close()


def test_reference_card_shows_product_and_blocks_install(qt):
    from PySide6.QtCore import Qt
    workspace, catalog = _catalog(qt)
    catalog.categories.setCurrentRow(0); catalog.search.setText('Kollmorgen KBMS-35X01')
    item = next(catalog.cards.item(n) for n in range(catalog.cards.count()) if str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('ref:'))
    catalog.cards.setCurrentItem(item); qt.processEvents()
    card = catalog.comparison.card.text()
    assert 'Kollmorgen' in card and 'KBMS-35X01-A' in card and 'NOT INSTALLABLE' in card and 'B · PARTIALLY VERIFIED' in card
    assert 'Missing executable parameters:' in card and '– voltage_limit' in card and '– speed_limit' in card and '– B' in card
    assert not catalog.comparison.install.isEnabled() and 'Missing executable parameters' in catalog.comparison.reason.toolTip()
    assert catalog.state_name() == 'REFERENCE_ONLY' and 'Reference-only component cannot be installed' in catalog.comparison.install.toolTip()
    catalog.search.setText('Neugart'); catalog.categories.setCurrentRow(2)
    workspace.choose_candidate('real.reference.neugart.ple080-i-10'); qt.processEvents()
    card = catalog.comparison.card.text()
    assert 'MODEL-BOUND' in card and 'REAL-WORLD VERIFIED' in card and 'ratio = 10' in card
    assert catalog.comparison.install.isEnabled() and catalog.state_name() == 'INSTALL_READY'
    catalog.close(); workspace.close()


def test_installable_now_filter_summary_and_change_component_entry(qt):
    from PySide6.QtCore import Qt
    workspace, catalog = _catalog(qt)
    catalog.open_for('imu'); qt.processEvents()
    assert workspace.selected_id == 'imu' and catalog.manufacturer.currentText() == 'Installable now'
    assert catalog.categories.currentItem().data(Qt.ItemDataRole.UserRole) == 'IMU'
    keys = [k for _, k in _texts(catalog)]
    assert keys and not any(k.startswith('ref:') for k in keys)                      # only installable candidates
    assert {'real.manufacturer.adi.adis16470', 'real.reference.movella.mti-630', 'real.manufacturer.vectornav.vn-100'} <= set(keys)
    assert all('INCOMPATIBLE' not in t for t, _ in _texts(catalog))
    assert 'REAL MODEL-BOUND 11' in catalog.summary.text() and 'REAL PARTIALLY VERIFIED 11' in catalog.summary.text()
    catalog.open_for('current_sensor'); qt.processEvents()
    keys = [k for _, k in _texts(catalog)]
    assert 'real.reference.allegro-microsyste.acs724llctr-20ab' in keys and not any('hass' in k for k in keys)
    catalog.open_for('az_motor'); qt.processEvents()
    keys = [k for _, k in _texts(catalog)]
    assert keys and all(k.startswith('generic.') or k.startswith('user.') for k in keys)   # no real motor is installable (range)
    catalog.manufacturer.setCurrentText('All sources'); qt.processEvents()
    ref = next((k for _, k in _texts(catalog) if k == 'ref:reference.maxon.608148'), None)
    assert ref
    item = next(catalog.cards.item(n) for n in range(catalog.cards.count()) if str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)) == ref)
    catalog.cards.setCurrentItem(item)
    for _ in range(6):
        qt.processEvents()
    if catalog.reference_id != ref[4:]:                 # deferred (next event-loop pass) card handling under offscreen pumping
        catalog._pending_click = ref; catalog._apply_card(ref); qt.processEvents()
    card = catalog.comparison.card.text()
    import re
    plain = re.sub('<[^>]+>', ' ', card)
    diag = dict(reference_id=catalog.reference_id, ref=getattr(catalog.comparison, 'reference', None) and catalog.comparison.reference[1].get('range_violations'),
                state=catalog.state_name(), plain=plain[:1200])
    assert 'Outside the executable model range' in card, diag
    assert 'R = 0.573 ohm outside' in card and 'Derived (not manufacturer-stated):  B' in plain, diag   # tag stripped between label and list
    catalog.close(); workspace.close()
