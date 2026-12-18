"""Master audit follow-up (A4), Qt parts: real badge only for manufacturer-specified definitions, operator-edited
copies labelled, docked Install independent of the hidden old tab, disabled toolbar buttons carry reasons,
real-library failure visible, DERIVED / MODEL SETTING shown on cards."""
import re
from types import SimpleNamespace

import pytest

from marine_sat_sim.application.component_extension import real_definitions, interface_notes
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.components.service import apply_executable_parameters, replace


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _catalog(qt, project=None):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    from marine_sat_sim.gui.integrated_catalog import IntegratedCatalog
    main = SimpleNamespace(project=project or new_project(), locked=False)
    workspace = ComponentsWorkspace(main); main.select_component = workspace.select
    return workspace, IntegratedCatalog(workspace)


def _plain(html):
    return re.sub('<[^>]+>', ' ', html)


def test_edited_real_product_is_user_provided_not_real(qt):
    from marine_sat_sim.gui.product_assets import is_real, is_edited_real, datasheet_envelope, parameter_status, visual_label
    from marine_sat_sim.gui.integrated_catalog import definition_card_html
    from marine_sat_sim.components.bench import compatibility
    project = new_project(); a = assembly_for(project)
    real = real_definitions()['real.manufacturer.vectornav.vn-100']
    assert is_real(real) and not is_edited_real(real) and datasheet_envelope(real)
    assert visual_label(real).startswith('REPRESENTATIVE VISUAL')
    statuses = {p.key: parameter_status(p) for p in real.parameter_set.parameters if p.effect == 'PHYSICS-ACTIVE'}
    assert statuses == {'gyro_noise_std': 'DERIVED', 'accelerometer_noise_std': 'DERIVED', 'tilt_filter_time_s': 'MODEL SETTING'}
    slot = a.slots[a.instances['imu'].slot_id]
    card = definition_card_html(real, compatibility(real, slot), False)
    assert 'REAL-WORLD VERIFIED' in card and '(DERIVED)' in card and '(MODEL SETTING)' in card and 'ASSUMED compatible with fixture seat' in card
    assert 'REPRESENTATIVE VISUAL (proportions from datasheet envelope)' in card and 'GENERIC VISUAL' not in card
    installed = replace(project, 'imu', real, 'install real IMU')
    edited = apply_executable_parameters(installed, 'imu', {'gyro_noise_std': .001})
    d = assembly_for(edited).definitions[assembly_for(edited).instances['imu'].definition_id]
    assert d.provenance.origin == 'USER PROVIDED' and 'real-world' in d.tags       # core keeps the tag (documented limitation)
    assert not is_real(d) and is_edited_real(d) and datasheet_envelope(d) and interface_notes(d)
    card = definition_card_html(d, compatibility(d, slot), True)
    assert 'USER PROVIDED' in card and 'REAL-WORLD VERIFIED' not in card and 'None · None' not in card
    assert 'Operator-edited copy of' in card and 'parameter provenance reset by the catalog service (core limitation)' in card
    assert visual_label(a.definitions['generic.motor.baseline']) == 'GENERIC VISUAL'
    assert parameter_status(next(p for p in a.definitions['generic.motor.baseline'].parameter_set.parameters)) == 'synthetic'


def test_inspector_and_detail_label_envelopes_and_edited_copies(qt):
    from marine_sat_sim.gui.components import DefinitionDetail, envelope_text, inspector
    real = real_definitions()['real.reference.neugart.ple080-i-5']
    project = replace(new_project(), 'gearbox', real, 'install')
    workspace, catalog = _catalog(qt, project)
    a = assembly_for(project)
    assert envelope_text(real).startswith('Datasheet envelope: (0.08, 0.08, 0.1335)')
    assert envelope_text(a.definitions['generic.motor.baseline']).startswith('Synthetic envelope')
    from PySide6.QtWidgets import QLabel
    detail = DefinitionDetail(real)
    joined = '\n'.join(w.text() for w in detail.findChildren(QLabel))
    assert 'REPRESENTATIVE VISUAL' in joined and 'GENERIC VISUAL' not in joined and 'Datasheet envelope' in joined
    edited = apply_executable_parameters(project, 'gearbox', {'ratio': 6.})
    workspace.main.project = edited; workspace.main.components_workspace = workspace
    frame = inspector(workspace.main, SimpleNamespace(id='gearbox', label='Gearbox'))
    labels = '\n'.join(w.text() for w in frame.findChildren(QLabel))
    assert 'Operator-edited copy of' in labels and 'core limitation' in labels and 'Datasheet envelope' in labels
    catalog.close(); workspace.close()


def test_docked_install_uses_the_chosen_candidate_independent_of_the_old_tab(qt, monkeypatch):
    from PySide6.QtWidgets import QDialog
    from marine_sat_sim.gui import components as gui
    workspace, catalog = _catalog(qt)
    workspace.search.setText('zzz-nothing-matches')                   # the hidden old tab's list is now empty
    assert workspace.list.count() == 0
    catalog.open_for('gearbox'); qt.processEvents()
    workspace.choose_candidate('real.reference.neugart.ple080-i-10'); qt.processEvents()
    seen = {}

    class FakeDialog:
        def __init__(self, installed, candidate, slot, parent=None):
            seen['candidate'] = candidate.id; self.reason = SimpleNamespace(text=lambda: 'r'); self.ack = SimpleNamespace(isChecked=lambda: True)
        def exec(self): return QDialog.DialogCode.Rejected
    monkeypatch.setattr(gui, 'ReplacementDialog', FakeDialog)
    workspace.main.require_editable = lambda: None; workspace.main.experiments = SimpleNamespace(active=False)
    workspace.main.controller = SimpleNamespace(thread=None)
    catalog.comparison.install_candidate()
    assert seen['candidate'] == 'real.reference.neugart.ple080-i-10'
    with pytest.raises(ValueError, match='Select a candidate'):
        workspace.replace_selected()                                  # old-tab path still requires its own selection
    catalog.close(); workspace.close()


def test_toolbar_buttons_disabled_with_reason_and_install_tooltip(qt):
    from marine_sat_sim.gui.components import ReplacementDialog
    workspace, catalog = _catalog(qt)
    workspace.select('az_motor')
    assert not workspace.installation_button.isEnabled() and workspace.installation_button.toolTip().startswith('Disabled:')
    assert 'NOT YET MODELED' in workspace.installation_button.toolTip()
    assert workspace.custom_button.isEnabled()
    workspace.select('imu'); assert workspace.installation_button.isEnabled()
    workspace.select('gearbox')
    assert not workspace.custom_button.isEnabled() and 'Disabled:' in workspace.custom_button.toolTip() and 'GEARBOX' in workspace.custom_button.toolTip()
    a = assembly_for(workspace.main.project)
    motor_slot = a.slots[a.instances['az_motor'].slot_id]
    dialog = ReplacementDialog(a.definitions['generic.motor.baseline'], a.definitions['generic.gearbox.10'], motor_slot)
    from PySide6.QtWidgets import QDialogButtonBox
    ok = dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok)
    assert not ok.isEnabled() and ok.toolTip().startswith('Disabled: INCOMPATIBLE')
    assert catalog.compare_candidates.toolTip().startswith('Disabled:')
    dialog.close(); catalog.close(); workspace.close()


def test_real_library_failure_is_visible_in_the_catalog(qt, monkeypatch):
    from marine_sat_sim.gui import product_assets, integrated_catalog
    def broken():
        raise ValueError('component_sources_extension.json: Expecting value')
    monkeypatch.setattr(product_assets, 'real_product_definitions', broken)
    monkeypatch.setattr(product_assets, 'real_product_records', broken)
    monkeypatch.setattr(integrated_catalog, 'library_totals', lambda: {c: None for c in 'ABCD'})
    workspace, catalog = _catalog(qt)
    assert product_assets.real_library_error() and 'Expecting value' in product_assets.real_library_error()
    assert 'real library unavailable' in catalog.summary.text() and 'Expecting value' in catalog.summary.text()
    assert catalog.cards.count()                                      # synthetic catalog still usable
    catalog.close(); workspace.close()
    product_assets.REAL_LIBRARY_ERROR = None
