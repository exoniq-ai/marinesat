"""Integration and baseline preservation, not merely unit-level matrix checks."""
import json
import numpy as np
import pytest
from marine_sat_sim.scenarios.moving_base_demo import MovingBaseDemo
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import baseline_hashes,write_csv,write_report,read_rows

def test_engine_report_and_baseline_preservation(tmp_path):
    baseline=tmp_path/'baseline'; baseline.mkdir()
    legacy=SimulationEngine(.002,.02).run(SyntheticIntegrationDemo())
    write_csv(baseline/'results.csv',legacy)
    hashes=baseline_hashes(baseline)
    scenario=MovingBaseDemo()
    rows=SimulationEngine(.002,.02).run(scenario)
    report=write_report(tmp_path/'new',rows,scenario,.02,baseline,hashes)
    assert report['coupling_mode']=='one_way_coupling'
    assert None not in report['column_units'].values()
    assert report['rigid_body_parameter_source']=='synthetic'
    assert read_rows(tmp_path/'new'/'results.csv')==rows
    comparison=json.loads((tmp_path/'new'/'comparison_with_v0_1.json').read_text())
    assert comparison['baseline_preserved']
    assert baseline_hashes(baseline)==hashes
    assert rows[-1]['el_gravity_torque_Nm']!=0
    assert rows[-1]['reaction_force_z_N']>0
    with pytest.raises(ValueError): write_report(baseline,rows,scenario,.02,baseline,hashes)

def test_ablation_keeps_demand_and_vessel_state():
    on=SimulationEngine(.002,.05).run(MovingBaseDemo())
    off=SimulationEngine(.002,.05).run(MovingBaseDemo(moving_base_enabled=False))
    for a,b in zip(on,off):
        for key in ('ship_roll_rad','ship_pitch_rad','ship_yaw_rad','command_target_azimuth_rad','command_target_elevation_rad'):
            assert a[key]==b[key]
        assert b['az_base_disturbance_torque_Nm']==pytest.approx(0,abs=1e-12)
        assert b['el_base_disturbance_torque_Nm']==pytest.approx(0,abs=1e-12)
    assert not np.isclose(on[-1]['el_motor_current_A'],off[-1]['el_motor_current_A'],atol=1e-6)
