"""Central component-workflow state machine: every control's enabled state and reason."""
from types import SimpleNamespace

import pytest

from marine_sat_sim.gui.component_workflow import CONTROLS, STATES, Context, evaluate, matrix
from marine_sat_sim.application.project import new_project


def _ctx(**kw):
    base = dict(target_id='gearbox', target_category='GEARBOX', installed_id='generic.gearbox.baseline')
    base.update(kw); return Context(**base)


def test_matrix_documents_every_control():
    assert set(matrix()) == set(CONTROLS)
    for when_enabled, when_disabled, why in matrix().values():
        assert when_enabled and when_disabled and why


def test_states_and_reasons():
    d = evaluate(_ctx())
    assert d.state == 'NO_SELECTION' and not d.enabled('INSTALL') and d.reason('INSTALL') == 'Select a candidate first.'
    assert not d.enabled('CHECK_COMPATIBILITY') and not d.enabled('PIN_CANDIDATE_A')
    d = evaluate(_ctx(candidate_id='generic.gearbox.baseline', candidate_executable=True, compatibility='COMPATIBLE'))
    assert d.state == 'INSTALLED_SELECTED' and not d.enabled('INSTALL') and 'installed component' in d.reason('INSTALL')
    assert d.enabled('CHECK_COMPATIBILITY') and d.enabled('PIN_CANDIDATE_A') and not d.enabled('CANCEL_ROLLBACK')
    d = evaluate(_ctx(candidate_id='real.reference.neugart.ple080-i-10', candidate_executable=True, candidate_real=True, compatibility='COMPATIBLE'))
    assert d.state == 'INSTALL_READY' and d.enabled('INSTALL') and 'MODEL-BOUND' in d.reason('INSTALL') and d.enabled('RUN_EXPERIMENT')
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='INCOMPATIBLE', compatibility_reasons=('role mismatch',)))
    assert d.state == 'INCOMPATIBLE' and not d.enabled('INSTALL') and 'incompatible with the current target: role mismatch' in d.reason('INSTALL')
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='UNKNOWN'))
    assert d.state == 'COMPATIBILITY_UNKNOWN' and 'Compatibility has not been checked' in d.reason('INSTALL')
    d = evaluate(_ctx(reference=True, reference_label='B · PARTIALLY VERIFIED', reference_missing=('L', 'B')))
    assert d.state == 'REFERENCE_ONLY' and not d.enabled('INSTALL') and 'Required model parameters are missing: L, B' in d.reason('INSTALL')
    assert d.enabled('CHECK_COMPATIBILITY') and not d.enabled('PIN_CANDIDATE_A') and d.enabled('CANCEL_ROLLBACK')
    d = evaluate(_ctx(candidate_id='generic.antenna.baseline', candidate_executable=False, capability='REFERENCE ONLY / MODEL NOT EXECUTABLE', compatibility='COMPATIBLE'))
    assert d.state == 'REFERENCE_ONLY' and 'MODEL NOT EXECUTABLE' in d.reason('INSTALL')
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE', locked=True, lock_reason='Installation is locked while simulation / replay is running.'))
    assert d.state == 'COMPATIBLE' and not d.enabled('INSTALL') and 'locked while simulation' in d.reason('INSTALL')
    assert d.enabled('CHECK_COMPATIBILITY') and d.enabled('PIN_CANDIDATE_A') and not d.enabled('UNDO_LAST') and not d.enabled('ADD_CUSTOM_COMPONENT')
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE', installing=True))
    assert d.state == 'INSTALLING' and not d.enabled('INSTALL') and d.enabled('CANCEL_ROLLBACK') and 'Abort' in d.reason('CANCEL_ROLLBACK')
    assert not d.enabled('SAVE_CONFIGURATION')
    d = evaluate(_ctx(candidate_id='generic.gearbox.baseline', candidate_executable=True, compatibility='COMPATIBLE', outcome='INSTALLED', outcome_text='gearbox committed'))
    assert d.state == 'INSTALLED' and 'gearbox committed' in d.summary
    d = evaluate(_ctx(outcome='CANCELLED')); assert d.state == 'CANCELLED'
    d = evaluate(_ctx(outcome='ERROR', outcome_text='boom')); assert d.state == 'ERROR' and 'boom' in d.summary
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE', can_undo=True, pinned_id='y'))
    assert d.enabled('UNDO_LAST') and not d.enabled('REDO_LAST') and d.enabled('COMPARE_AB')
    d = evaluate(_ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE', pinned_id='x'))
    assert not d.enabled('COMPARE_AB') and 'pinned candidate A' in d.reason('COMPARE_AB')
    d = evaluate(_ctx(target_category='ANTENNA'))
    assert not d.enabled('ADD_CUSTOM_COMPONENT') and 'ANTENNA' in d.reason('ADD_CUSTOM_COMPONENT')
    assert evaluate(_ctx(busy=True)).reason('SAVE_CONFIGURATION').startswith('Wait')


def test_every_state_reachable_and_every_control_decided():
    seen = set()
    for ctx in (_ctx(), _ctx(candidate_id='generic.gearbox.baseline', candidate_executable=True, compatibility='COMPATIBLE'),
                _ctx(candidate_id='x', candidate_executable=True, compatibility=None), _ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE', locked=True),
                _ctx(candidate_id='x', candidate_executable=True, compatibility='INCOMPATIBLE'), _ctx(reference=True),
                _ctx(candidate_id='x', candidate_executable=True, candidate_real=True, compatibility='COMPATIBLE', read_only=True),
                _ctx(candidate_id='x', candidate_executable=True, compatibility='COMPATIBLE'), _ctx(installing=True),
                _ctx(outcome='INSTALLED'), _ctx(outcome='CANCELLED'), _ctx(outcome='ERROR')):
        d = evaluate(ctx); seen.add(d.state)
        assert set(d.controls) == set(CONTROLS)
        for enabled, reason in d.controls.values():
            assert isinstance(enabled, bool) and reason
    assert seen == set(STATES) - {'CANDIDATE_SELECTED'}      # CANDIDATE_SELECTED is the transient pre-evaluation state


@pytest.fixture()
def qt(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _catalog(qt):
    from marine_sat_sim.gui.components import ComponentsWorkspace
    from marine_sat_sim.gui.integrated_catalog import IntegratedCatalog
    main = SimpleNamespace(project=new_project(), locked=False, dirty=False)
    workspace = ComponentsWorkspace(main); main.select_component = workspace.select
    catalog = IntegratedCatalog(workspace); catalog.resize(1300, 700); catalog.show(); qt.processEvents()
    return workspace, catalog


def _click(qt, catalog, key):
    from PySide6.QtCore import Qt
    from PySide6.QtTest import QTest
    item = next(catalog.cards.item(n) for n in range(catalog.cards.count()) if str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)) == key)
    catalog.cards.scrollToItem(item); qt.processEvents()
    QTest.mouseClick(catalog.cards.viewport(), Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, catalog.cards.visualItemRect(item).center())
    for _ in range(4):
        qt.processEvents()
    return str(catalog.cards.currentItem().data(Qt.ItemDataRole.UserRole))


def test_mouse_click_path_selects_the_clicked_card_and_derives_controls(qt):
    from PySide6.QtCore import Qt
    workspace, catalog = _catalog(qt)
    catalog.categories.setCurrentRow(0); catalog.search.clear(); qt.processEvents()
    assert catalog.state_name() == 'INSTALLED_SELECTED'
    # Clicking a model-bound gearbox card in the All view: the target becomes the gearbox, the clicked card stays selected.
    assert _click(qt, catalog, 'real.reference.neugart.ple080-i-10') == 'real.reference.neugart.ple080-i-10'
    assert workspace.selected_id == 'gearbox' and workspace.candidate_id == 'real.reference.neugart.ple080-i-10'
    assert catalog.categories.currentRow() == 0                                   # a card click keeps the All view
    assert catalog.state_name() == 'INSTALL_READY' and catalog.comparison.install.isEnabled() and catalog.pin_button.isEnabled()
    # A reference card: install disabled with a reason, nothing else locked.
    ref = next(str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(catalog.cards.count()) if str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('ref:'))
    assert _click(qt, catalog, ref) == ref
    assert catalog.state_name() == 'REFERENCE_ONLY' and not catalog.comparison.install.isEnabled()
    assert catalog.comparison.install.toolTip().startswith('Disabled: Reference-only component cannot be installed')
    assert catalog.comparison.check.isEnabled() and catalog.comparison.cancel_button.isEnabled()
    # Back to the model-bound card: workflow returns to normal.
    assert _click(qt, catalog, 'real.reference.neugart.ple080-i-10') == 'real.reference.neugart.ple080-i-10'
    assert catalog.state_name() == 'INSTALL_READY' and catalog.comparison.install.isEnabled()
    # Synthetic gearbox candidate still installable.
    catalog.categories.setCurrentRow(2); qt.processEvents()
    synthetic = next(str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)) for n in range(catalog.cards.count())
                     if str(catalog.cards.item(n).data(Qt.ItemDataRole.UserRole)).startswith('generic.gearbox') and 'INSTALLED' not in catalog.cards.item(n).text())
    assert _click(qt, catalog, synthetic) == synthetic and catalog.comparison.install.isEnabled()
    # Cancel returns to the installed component; target change resets the candidate.
    from marine_sat_sim.components.catalog import assembly_for
    installed = assembly_for(workspace.main.project).instances['gearbox'].definition_id
    catalog.comparison.cancel(); qt.processEvents()
    assert workspace.candidate_id == installed and catalog.state_name() == 'INSTALLED_SELECTED'
    catalog.target.setCurrentIndex(catalog.target.findData('encoder')); qt.processEvents()
    assert workspace.selected_id == 'encoder' and catalog.state_name() == 'INSTALLED_SELECTED' and catalog.reference_id is None
    # Lock: install/undo disabled with the lock reason; check and pin stay usable.
    main = workspace.main; main.locked = True; catalog.sync_controls()
    assert 'locked while simulation' in catalog.comparison.undo_button.toolTip() and catalog.comparison.check.isEnabled()
    assert catalog.state_name() == 'INSTALLED_SELECTED'
    main.locked = False; catalog.sync_controls()
    catalog.close(); workspace.close()
