"""Replacement targeting and presentation contracts, independent of scientific core."""
import math
from types import SimpleNamespace
import pytest
from PySide6.QtWidgets import QApplication
from marine_sat_sim.application.project import new_project
from marine_sat_sim.components.catalog import assembly_for, generic_catalog
from marine_sat_sim.gui.replacement_capability import executable, capability, target_for_candidate
from marine_sat_sim.visualization.service_sequence import ServiceSequence, DURATION, tracking_readout

@pytest.mark.parametrize('role,key', [('az_motor','generic.motor.higher_k'),('el_motor','generic.motor.lower_inertia'),
    ('gearbox','generic.gearbox.12'),('encoder','generic.encoder.16384'),('imu','generic.imu.lower_noise'),
    ('current_sensor','generic.current_sensor.lower_noise')])
def test_executable_targets_and_sequence(role,key):
    a=assembly_for(new_project());d=generic_catalog().definitions[key]
    assert executable(d)
    assert target_for_candidate(a,role,d)==role
    sequence=ServiceSequence(role);sequence.advance(4)
    assert sequence.frame()['phase']=='REMOVE'
    sequence.paused=True;sequence.advance(100);assert sequence.elapsed==4
    sequence.paused=False;sequence.advance(DURATION);assert sequence.done
    assert sequence.frame()['offset']==[0,0,0]
    assert all(b['travel']==0 for b in sequence.frame()['bolts'])

def test_encoder_does_not_target_motor():
    a=assembly_for(new_project());d=a.definitions['generic.encoder.16384']
    assert target_for_candidate(a,'az_motor',d)=='encoder'
    for d in a.definitions.values():
        if d.category in ('DRIVE','CONTROLLER','DATA LOGGER','VESSEL','ANTENNA','MOUNT','PAYLOAD'):
            assert not executable(d) and 'REFERENCE ONLY' in capability(d)

def test_tracking_requires_recorded_criterion_and_visibility():
    row={'pointing_error_deg':.1}
    assert not tracking_readout(row)['locked']
    row['tracking_tolerance_rad']=math.radians(1)
    assert not tracking_readout(row)['locked']
    row.update(visible_count=1,tracking_available=True)
    assert tracking_readout(row)['locked']
    row['pointing_error_deg']=2
    assert 'OUT OF TOLERANCE' in tracking_readout(row)['state']
    row['visible_count']=0
    assert 'LOST' in tracking_readout(row)['state']

def test_real_catalog_category_routes_encoder_and_type_parameters(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM','offscreen')
    app=QApplication.instance() or QApplication([])
    from marine_sat_sim.gui.components import ComponentsWorkspace
    from marine_sat_sim.gui.integrated_catalog import IntegratedCatalog
    main=SimpleNamespace(project=new_project(),locked=False)
    workspace=ComponentsWorkspace(main)
    main.select_component=workspace.select
    catalog=IntegratedCatalog(workspace)
    catalog.categories.setCurrentRow(3)
    assert workspace.selected_id=='encoder'
    workspace.choose_candidate('generic.encoder.16384')
    pane=catalog.comparison
    assert pane.install.isEnabled()
    keys=[pane.table.item(n,0).text() for n in range(pane.table.rowCount())]
    assert 'counts_per_revolution' in keys and 'current_limit' not in keys
    assert all(pane.table.item(n,2).text()!='N/A' for n in range(pane.table.rowCount()))
    catalog.categories.setCurrentRow(8)
    workspace.choose_candidate('generic.drive.baseline')
    assert 'REFERENCE ONLY' in pane.reason.text() and not pane.install.isEnabled()
    catalog.close();workspace.close()
