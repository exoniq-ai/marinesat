"""DRIVE DESIGN panel: recommendation never installs; APPLY DESIGN / REVERT are explicit user actions;
the pointing requirement is user-defined (0 = NOT DEFINED)."""
import pytest
from types import SimpleNamespace


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _host(qt):
    from PySide6.QtWidgets import QMainWindow
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.gui.drive_design import DriveDesignPanel
    host = QMainWindow(); host.project = new_project().validate_project(True); host.project_path = None; host.messages = []
    host.message = lambda level, text: host.messages.append((level, text)); host.mark_dirty = lambda: None; host.safe = lambda fn: fn()
    host.require_editable = lambda: None; host.data_model = SimpleNamespace(rows=[]); host.controller = SimpleNamespace(run_folder=None)
    host.viewport = SimpleNamespace(install_components=lambda project: None)
    def install_project(project, path=None):
        host.project = project
    host.install_project = install_project
    panel = DriveDesignPanel(host); host.drive_design = panel
    return host, panel


DEMAND = {'az': dict(wind_peak_Nm=20.8, inertial_peak_Nm=.5, base_disturbance_peak_Nm=.03, gravity_peak_Nm=.02, other_peak_Nm=.6, required_peak_Nm=20.8,
                     required_rms_Nm=19.8, joint_speed_peak_rad_s=.25, current_peak_A=3., effective_inertia_kg_m2=.91, current_limit_fraction=.99,
                     travel_limit_fraction=.9, travel_limit_events=1, saturation_events=1),
          'el': dict(wind_peak_Nm=28.2, inertial_peak_Nm=.6, base_disturbance_peak_Nm=.04, gravity_peak_Nm=1.6, other_peak_Nm=2.2, required_peak_Nm=29.7,
                     required_rms_Nm=28., joint_speed_peak_rad_s=.35, current_peak_A=3., effective_inertia_kg_m2=.81, current_limit_fraction=.99,
                     travel_limit_fraction=.9, travel_limit_events=1, saturation_events=1)}


def test_find_suitable_drive_recommends_but_never_installs(qt):
    from marine_sat_sim.drive_design import apply as da
    host, panel = _host(qt)
    panel.demands.append(DEMAND); panel.find_drive()
    assert panel.table.rowCount() > 10 and panel.table.item(0, 1).text() == 'PASS'
    assert da.active_record(host.project) is None                                # recommendation only
    assert 'kbms' in panel.az_motor.currentData() and 'kbms' in panel.el_motor.currentData() and 'ple080' in panel.gearbox.currentData()
    assert host.messages[-1][1].startswith('FIND SUITABLE DRIVE · recommendation only')


def test_apply_design_is_explicit_and_revert_restores_the_baseline(qt):
    from marine_sat_sim.drive_design import apply as da
    from marine_sat_sim.components.catalog import assembly_for
    host, panel = _host(qt)
    panel.demands.append(DEMAND); panel.find_drive(); panel.apply_design()
    rec = da.active_record(host.project)
    assert rec and rec['gearbox'] == panel.gearbox.currentData() and host.project.experiment_overrides['gearbox.ratio'] == 5.
    assert assembly_for(host.project).instances['gearbox'].definition_id == 'real.reference.neugart.ple080-i-5'   # real model-bound gearbox
    assert 'ACTIVE DRIVE: AZ Kollmorgen' in panel.active.text() and panel.revert.isEnabled()
    panel.revert_design()
    assert da.active_record(host.project) is None and 'gearbox.ratio' not in host.project.experiment_overrides
    assert assembly_for(host.project).instances['gearbox'].definition_id == 'generic.gearbox.10'
    assert 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION' in panel.active.text()


def test_pointing_requirement_is_user_defined_and_optional(qt):
    host, panel = _host(qt)
    assert host.project.display.get('pointing_requirement_deg') is None and panel.requirement.specialValueText() == 'NOT DEFINED'
    panel.requirement.setValue(1.5)
    assert host.project.display['pointing_requirement_deg'] == 1.5
    panel.requirement.setValue(0.)
    assert 'pointing_requirement_deg' not in host.project.display


def test_analyse_without_a_run_explains_instead_of_guessing(qt):
    host, panel = _host(qt)
    with pytest.raises(ValueError):
        panel.analyse_last_run()
