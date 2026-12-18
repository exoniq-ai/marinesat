"""S3 acceptance fixes: ADVANCED ACTIVE run id, Component Inspector low-resolution overlap."""
import pytest


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_active_summary_keeps_same_day_run_ids_distinguishable():
    from marine_sat_sim.gui import advanced as ga
    a = ga.active_summary(dict(run=dict(run_id='RUN-20261112-0001-abcdef'), model_mode='HISTORICAL'))
    b = ga.active_summary(dict(run=dict(run_id='RUN-20261112-0002-123456'), model_mode='HISTORICAL'))
    assert 'RUN-20261112-0001-abcdef' in a and 'RUN-20261112-0002-123456' in b and a != b


def test_component_inspector_never_overlaps_controls_at_1100x650(qt):
    from types import SimpleNamespace
    from PySide6.QtWidgets import QScrollArea, QPushButton
    from PySide6.QtCore import QRect
    from test_master_components_gui import _catalog
    from marine_sat_sim.gui.components import inspector
    workspace, catalog = _catalog(qt)
    workspace.main.components_workspace = workspace
    frame = inspector(workspace.main, SimpleNamespace(id='az_motor', label='AZ Motor'))
    host = QScrollArea(); host.setWidgetResizable(True); host.setWidget(frame)
    host.resize(350, 180); host.show()
    from PySide6.QtTest import QTest
    QTest.qWait(150)
    body = frame.findChild(QScrollArea)
    rects = [('body', QRect(body.mapTo(frame, body.rect().topLeft()), body.size()))]
    for b in frame.findChildren(QPushButton):
        if b.isVisible():
            rects.append((b.text(), QRect(b.mapTo(frame, b.rect().topLeft()), b.size())))
    assert len(rects) >= 3
    for i, (n1, r1) in enumerate(rects):
        for n2, r2 in rects[i + 1:]:
            assert not r1.intersects(r2), (n1, r1, n2, r2)
    host.close(); catalog.close(); workspace.close()


def test_user_bus_field_makes_an_assumed_bus_user_through_capability(qt, tmp_path):
    from test_master_drive_design_gui import DEMAND, _host
    from marine_sat_sim.drive_design.capability import capability
    from marine_sat_sim.drive_design.products import USER_BUS_STATUS
    host, panel = _host(qt)
    kbms = 'reference.kollmorgen.kbms-35x01-a'
    panel.demands.append(DEMAND); panel.find_drive()
    before = next(e for e in panel.ranking['az'] if e['motor'] == kbms)
    assert 'speed_margin' in before['assumed_dependent'] and 'stall_bound_Nm' in before['assumed_dependent']
    assert 'ASSUMED' in panel.user_bus_label.text() and 'USER' not in panel.user_bus_label.text()
    panel.user_bus.setValue(600.)
    motor = next(m for m in panel._candidates()[0] if m.id == kbms)
    assert motor.V_bus == 600. and motor.status['V_bus'] == USER_BUS_STATUS
    assert capability(motor)['fields']['V_bus']['provenance'] == 'USER'
    assert 'USER' in panel.user_bus_label.text() and '600' in panel.user_bus_label.text()
    panel.find_drive()
    after = next(e for e in panel.ranking['az'] if e['motor'] == kbms)
    assert 'stall_bound_Nm' not in after['assumed_dependent'] and 'torque_margin' not in after['assumed_dependent']
    panel.user_bus.setValue(0.)
    assert next(m for m in panel._candidates()[0] if m.id == kbms).status['V_bus'] != USER_BUS_STATUS


def _layout_main(display):
    from unittest.mock import MagicMock
    from PySide6.QtCore import QByteArray
    main = MagicMock(); main.responsive = None; main.workspaces = None
    main.project.display = display; main.saveState.return_value = QByteArray(b'dock-state')
    return main


def test_saved_workspace_layout_carries_the_dock_state_version(qt):
    from marine_sat_sim.gui import workstation as ws
    from marine_sat_sim.gui.workspace import DOCK_STATE_VERSION
    main = _layout_main({})
    ws.save_layout(main)
    saved = main.project.display['workspace_layout']
    assert saved.startswith(f'v{DOCK_STATE_VERSION}:') and saved.isascii()
    main2 = _layout_main({'workspace_layout': saved})
    ws.restore_layout(main2)
    main2.restoreState.assert_called_once()
    assert bytes(main2.restoreState.call_args[0][0]) == b'dock-state'


@pytest.mark.parametrize('stored', ['QUJD', 'v0:QUJD', 'v99:QUJD', 'v1:', '', None])
def test_unversioned_or_older_workspace_layout_is_ignored_and_the_project_still_loads(qt, stored):
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui import workstation as ws
    from marine_sat_sim.gui.project_check import check_display
    project = new_project(); project.display = dict(project.display, workspace_layout=stored) if stored is not None else dict(project.display)
    check_display(project)                                        # the old project file is still accepted
    main = _layout_main(project.display)
    ws.restore_layout(main)
    main.restoreState.assert_not_called()                         # layout ignored, defaults applied
    main.tabs.setCurrentIndex.assert_called()
