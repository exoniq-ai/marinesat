import json
from pathlib import Path
import pytest
from marine_sat_sim.locations import resource_root
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.components.library import load_library,validate_import,import_component,install,LibraryRecord,ROOT
from marine_sat_sim.parametric.assembly import from_project,compile_configuration
from marine_sat_sim.application.project import new_project
from marine_sat_sim.parametric.presentation import bridge_message,visual_bindings
from marine_sat_sim.parametric.runs import run_configuration,compare_runs,verify_run


@pytest.fixture(scope='module')
def setup():
    project=new_project();project.duration_s=.04
    config=from_project(project);catalog=generic_catalog()
    catalog.definitions.update({d.id:d for d in config.components.values()})
    return config,catalog,load_library(catalog)


def template():
    return json.loads((resource_root()/'component_library/import_template.json').read_text())


def test_traceable_manufacturer_records(setup):
    records=setup[2];real=[r for r in records.values() if r.collection=='MANUFACTURER COMPONENTS']
    assert len(real)==15
    assert all(r.provenance.source_url_or_reference.startswith('https://') for r in real)
    assert all(r.physics_model_status=='NOT_IMPLEMENTED' and not r.executable_definition_id for r in real)
    assert all(r.visual_status=='NO_SPECIFIC_VISUAL' for r in real)
    assert records['manufacturer.maxon.203115'].parameters['ratio'].value==12.25
    assert records['manufacturer.vectornav.vn-100'].part_number is None


@pytest.mark.parametrize('change',[ 'unit','availability','origin','negative','adapter','duplicate','exact_cad'])
def test_reject_invalid_import(change,setup):
    data=template();existing=setup[2]
    if change=='unit':data['parameters']['nominal_voltage']['unit']='bananas'
    if change=='availability':data['parameters']['nominal_voltage']['availability']='KNOWN'
    if change=='origin':data['parameters']['nominal_voltage'].update(value=24,availability='KNOWN')
    if change=='negative':
        data['parameters']['nominal_voltage'].update(value=-24,availability='KNOWN',evidence={'source_classification':'USER_DEFINED','source_name':'user'})
    if change=='adapter':data.update(physics_model_status='EXISTING_ADAPTER',executable_definition_id='generic.motor.baseline')
    if change=='duplicate':data['component_id']='generic.motor.baseline'
    if change=='exact_cad':data['visual_status']='EXACT_MANUFACTURER_CAD'
    with pytest.raises(ValueError):validate_import(json.dumps(data),existing)


def test_reference_import_persistence_and_no_execution(setup,tmp_path):
    record=validate_import(json.dumps(template()),setup[2])
    path=tmp_path/'source.json';path.write_text(record.model_dump_json())
    result=import_component(path,setup[2],tmp_path/'library')
    assert result.parameters['nominal_voltage'].value is None
    with pytest.raises(FileExistsError):import_component(path,setup[2],tmp_path/'library')
    with pytest.raises(ValueError,match='MODEL NOT IMPLEMENTED'):install(setup[0],'az_motor',result,setup[1])


@pytest.mark.parametrize('role,candidate',[
    ('az_motor','generic.motor.higher_k'),('az_gearbox','generic.gearbox.12'),('imu','generic.imu.lower_noise')])
def test_install_run_bridge_compare(setup,tmp_path,role,candidate):
    config,catalog,records=setup
    updated=install(config,role,records[candidate],catalog)
    assert updated.components[role].id==candidate and config.components[role].id!=candidate
    assert updated.configuration_hash!=config.configuration_hash
    assert updated.scientific_fingerprint!=config.scientific_fingerprint
    scenario=compile_configuration(updated)
    if role=='az_motor':assert scenario.axes[0].motor.parameters.kt_Nm_A==.3
    if role=='az_gearbox':
        assert scenario.axes[0].gearbox.ratio==12
        assert scenario.initial_state[14]/12==pytest.approx(config.initial_state[14]/10)
        assert scenario.initial_state[13]/12==pytest.approx(config.initial_state[13]/10)
    if role=='imu':assert scenario.imu.parameters.gyro_noise_std==.00005
    a=run_configuration(config,tmp_path/'a');b=run_configuration(updated,tmp_path/'b')
    assert a!=b and b==run_configuration(updated,tmp_path/'repeat')
    assert verify_run(tmp_path/'b')['components'][role]['id']==candidate
    assert compare_runs(tmp_path/'a',tmp_path/'b')['configuration_diff']
    message=bridge_message(updated,b[-1])
    assert message['component_visual_bindings'][role]['definition_id']==candidate
    if role!='imu':assert visual_bindings(config)[role]['generic']!=visual_bindings(updated)[role]['generic']


def test_gui_install_updates_assembly_and_inspector(setup,monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtWidgets import QApplication,QWidget,QTreeWidgetItemIterator
    from marine_sat_sim.gui.parametric import ParametricDialog
    app=QApplication.instance() or QApplication([])
    host=QWidget();host.project=setup[0].project;dialog=ParametricDialog(host)
    try:
        library=dialog.library
        for role,candidate in [('az_motor','generic.motor.higher_k'),('az_gearbox','generic.gearbox.12'),('imu','generic.imu.lower_noise')]:
            library.role=role;library.category=str(dialog.config.components[role].category)
            library.selected_id=candidate;library.populate();library.install_selected()
            assert dialog.config.components[role].id==candidate
            assert 'INSTALLED: '+candidate in library.pages['Overview'].toPlainText()
            iterator=QTreeWidgetItemIterator(library.assembly);ids=[]
            while iterator.value():ids.append(iterator.value().text(1));iterator+=1
            assert candidate in ids
            assert dialog.authoritative and dialog.configuration_dirty
        library.category='MOTOR';library.selected_id='manufacturer.maxon.148867';library.populate()
        assert not library.install_button.isEnabled()
    finally:dialog.close();host.close()


def test_main_run_routes_to_authoritative_configuration():
    from types import SimpleNamespace
    from marine_sat_sim.gui.main import MainWindow
    calls=[]
    dialog=SimpleNamespace(authoritative=True,show=lambda:calls.append('show'),raise_=lambda:None,
        safe=lambda f:f(),run_config=lambda:calls.append('configuration_run'))
    host=SimpleNamespace(components_workspace=SimpleNamespace(comparison_job=None),
        experiments=SimpleNamespace(active=False),_parametric_dialog=dialog)
    MainWindow.run(host)
    assert calls==['show','configuration_run']


def test_project_edit_cannot_silently_run_stale_configuration(setup,monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    from PySide6.QtWidgets import QApplication,QWidget
    from marine_sat_sim.gui.parametric import ParametricDialog
    app=QApplication.instance() or QApplication([])
    host=QWidget();host.project=setup[0].project.model_copy(deep=True)
    dialog=ParametricDialog(host)
    try:
        dialog.assert_host_unchanged()
        host.project.duration_s=.08
        with pytest.raises(ValueError,match='Project science changed'):dialog.run_config()
    finally:dialog.close();host.close()
