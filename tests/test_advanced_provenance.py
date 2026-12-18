"""Provenance-preserving executable parameter edits (DESIGN §5.3, T10): only edited keys become USER PROVIDED with a
'USER OVERRIDE of …' source; unedited keys keep their origin (MANUFACTURER SPECIFIED stays); the edited copy installs through the
unchanged components.service.replace and reaches the role records via the unchanged importer; the REAL badge logic of
gui/product_assets (is_real reads provenance.origin) does not show the edited copy as real."""
import ast
import math
from pathlib import Path
import pytest

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.component_extension import real_definitions
from marine_sat_sim.components import service
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.engineering.importer import import_project
from marine_sat_sim.advanced.provenance import edited_definition, apply_executable_parameters_preserving


def _badge_logic():
    """gui/product_assets.is_real / is_edited_real, the REAL functions: imported when PySide6 exists, else compiled from the
    module source (the module imports PySide6 at top level; the two functions themselves are pure)."""
    try:
        from marine_sat_sim.gui import product_assets
        return product_assets.is_real, product_assets.is_edited_real
    except ImportError:
        import marine_sat_sim
        path = Path(marine_sat_sim.__file__).parent/'gui'/'product_assets.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        funcs = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in ('is_real', 'is_edited_real')]
        assert len(funcs) == 2
        ns = {}
        exec(compile(ast.Module(body=funcs, type_ignores=[]), str(path), 'exec'), ns)
        return ns['is_real'], ns['is_edited_real']


@pytest.fixture(scope='module')
def installed():
    p = new_project()
    gear = next(d for d in real_definitions().values() if 'ple080-i-10' in d.id)
    return service.replace(p, 'gearbox', gear, 'install real gearbox', acknowledge=True), gear


def test_T10_real_gearbox_edit_keeps_manufacturer_provenance_of_unedited_keys(installed):
    p, gear = installed
    p2, edits = apply_executable_parameters_preserving(p, 'gearbox', {'ratio': 5.}, reason='ratio sensitivity')
    a = assembly_for(p2); d = a.definitions[a.instances['gearbox'].definition_id]
    assert set(edits) == {'ratio'} and edits['ratio']['old'] == 10. and d.id.startswith(gear.id + '.override.')
    by = {q.key: q for q in d.parameter_set.parameters}
    assert by['ratio'].value == 5. and by['ratio'].provenance.origin == 'USER PROVIDED'
    assert by['ratio'].provenance.source.startswith('USER OVERRIDE of MANUFACTURER SPECIFIED value 10.0') and 'ratio sensitivity' in by['ratio'].provenance.source
    original = {q.key: q.provenance for q in gear.parameter_set.parameters}
    for key, q in by.items():
        if key != 'ratio':
            assert q.provenance == original[key], key
    assert sum(q.provenance.origin == 'MANUFACTURER SPECIFIED' for q in by.values()) >= 20
    assert d.parameter_set.revision.endswith('+override') and d.manufacturer == gear.manufacturer and d.documentation == gear.documentation
    is_real, is_edited_real = _badge_logic()
    assert is_real(gear) and not is_real(d) and is_edited_real(d)
    before = import_project(p).roles['az_gearbox'].parameters['ratio']
    after = import_project(p2).roles['az_gearbox'].parameters['ratio']
    assert (before.value, before.provenance) == (10., 'MANUFACTURER SPECIFIED') and (after.value, after.provenance) == (5., 'USER PROVIDED')


def test_T10_fixture_motor_edit_marks_only_the_edited_key_and_core_marks_all():
    p = new_project(); a = assembly_for(p); t = a.definitions[a.instances['az_motor'].definition_id]
    mine, edits = edited_definition(t, {'B': 0.001}, 'sensitivity study')
    origins = {q.key: q.provenance.origin for q in mine.parameter_set.parameters}
    assert origins['B'] == 'USER PROVIDED' and all(o == t.parameter_set.parameters[i].provenance.origin
                                                   for i, (k, o) in enumerate(origins.items()) if k != 'B')
    core = service.custom_definition(t, t.name, {'B': 0.001}, 'Operator executable parameter edit')
    assert all(q.provenance.origin == 'USER PROVIDED' for q in core.parameter_set.parameters)     # the core re-stamps everything
    p2, _ = apply_executable_parameters_preserving(p, 'az_motor', {'B': 0.001}, reason='sensitivity study')
    assert assembly_for(p2).instances['az_motor'].definition_id == assembly_for(p2).definitions[assembly_for(p2).instances['az_motor'].definition_id].id


def test_refusals_match_the_core_contract(installed):
    p, _ = installed
    with pytest.raises(ValueError):
        apply_executable_parameters_preserving(p, 'gearbox', {'nonexistent': 1.})
    with pytest.raises(ValueError):
        apply_executable_parameters_preserving(p, 'gearbox', {'ds_efficiency': 97})          # METADATA-ONLY
    with pytest.raises(ValueError):
        apply_executable_parameters_preserving(p, 'gearbox', {'ratio': math.inf})
    with pytest.raises(ValueError):                                                         # protected binding range still applies
        apply_executable_parameters_preserving(p, 'gearbox', {'ratio': 26.})
    same, edits = apply_executable_parameters_preserving(p, 'gearbox', {'ratio': 10.})
    assert same is p and edits == {}
