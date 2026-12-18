"""Official-datasheet product extension: provenance, no fabrication, no physics binding."""
import json
from urllib.parse import urlparse

import pytest

from marine_sat_sim.application.component_extension import (
    ALL_CATEGORIES, PATH, ReferenceProduct, load_extension, representation)
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.components.library import load_library

OFFICIAL = ('maxongroup.com', 'kollmorgen.com', 'harmonicdrive.net', 'neugart.com', 'rls.si', 'heidenhain.com',
            'netzerprecision.com', 'xsens.com', 'analog.com', 'murata.com', 'allegromicro.com', 'lem.com', 'youngusa.com',
            'thiesclima.com', 'shopify.com', 'gillinstruments.com', 'viasat.com', 'intelliantech.com', 'kpp-public.s3.amazonaws.com')


@pytest.fixture(scope='module')
def records():
    base = load_library(generic_catalog())
    return base, load_extension(base)


def test_extension_is_additive_and_original_library_unchanged(records):
    base, ext = records
    assert len([r for r in base.values() if r.collection == 'MANUFACTURER COMPONENTS']) == 15
    assert not set(base) & set(ext) and len(ext) >= 30
    assert {'MOTOR', 'GEARBOX', 'ENCODER', 'IMU', 'INCLINOMETER', 'CURRENT SENSOR', 'WIND SENSOR', 'ANTENNA'} <= \
        {r.component_type for r in ext.values()} <= set(ALL_CATEGORIES)


def test_every_record_has_official_traceable_provenance(records):
    for r in records[1].values():
        host = urlparse(r.provenance.source_url_or_reference).hostname.lower()
        assert r.provenance.source_url_or_reference.startswith('https://')
        assert any(host == o or host.endswith('.' + o) for o in OFFICIAL), host
        assert r.manufacturer and r.model and r.provenance.retrieved_date == '2026-10-28'
        for p in r.parameters.values():
            assert p.availability == 'KNOWN' and p.value not in (None, '') and p.evidence.notes.startswith('Datasheet text:')
            assert p.evidence.source_url_or_reference == r.provenance.source_url_or_reference
            assert p.physics_effect == 'REFERENCE_ONLY'


def test_no_physics_binding_and_no_cad_claims(records):
    for r in records[1].values():
        assert r.executable_definition_id is None and r.physics_model_status == 'REFERENCE_ONLY'
        assert r.cad_reference is None and r.visual_status not in ('EXACT_MANUFACTURER_CAD', 'DIMENSIONALLY_DERIVED_VISUAL')
        assert representation(r) in ('VISUAL-REFERENCE ONLY', 'REFERENCE ONLY · UNSUPPORTED VISUAL')
        assert 'OEM' not in (r.visual_source or '') or 'NOT OEM' in r.visual_source
    # Wind sensors whose principle differs from the drawn cup anemometer are not given that visual.
    ext = records[1]
    assert representation(ext['reference.gill-instruments.windsonic-m']).endswith('UNSUPPORTED VISUAL')
    assert representation(ext['reference.r-m-young-company.05106']).endswith('UNSUPPORTED VISUAL')


def test_spot_checked_values_match_the_datasheets(records):
    ext = records[1]
    young = {p.label: p.value for p in ext['reference.r-m-young-company.05106'].parameters.values()}
    assert young['Distance constant'] == 2.7 and young['Wind speed threshold'] == 1.1 and young['Vane damping ratio'] == .25
    csg = {p.label: p.value for p in ext['reference.harmonic-drive-llc.csg-20-100-2uh'].parameters.values()}
    assert csg['Rated torque L10'] == 52 and csg['Mass'] == .98
    scl = {p.label: p.value for p in ext['reference.murata.scl3300-d01'].parameters.values()}
    assert scl['Angle resolution'] == .0055


@pytest.mark.parametrize('change', ['category', 'no_url', 'http', 'adapter', 'cad', 'unknown_value', 'binding', 'collection'])
def test_invalid_extension_records_are_rejected(change):
    item = json.loads(PATH.read_text(encoding='utf-8'))['components'][0]
    key = next(iter(item['parameters']))
    if change == 'category': item['component_type'] = 'TOASTER'
    if change == 'no_url': item['provenance']['source_url_or_reference'] = None
    if change == 'http': item['parameters'][key]['evidence']['source_url_or_reference'] = 'http://example.com/x.pdf'
    if change == 'adapter': item.update(physics_model_status='EXISTING_ADAPTER', executable_definition_id='generic.motor.baseline')
    if change == 'cad': item.update(visual_status='EXACT_MANUFACTURER_CAD', cad_reference='x.step')
    if change == 'unknown_value': item['parameters'][key]['availability'] = 'UNKNOWN'
    if change == 'binding': item['binding_class'] = 'REFERENCE ONLY · UNSUPPORTED VISUAL'
    if change == 'collection': item['collection'] = 'USER COMPONENTS'
    with pytest.raises(ValueError):
        ReferenceProduct.model_validate(item)
