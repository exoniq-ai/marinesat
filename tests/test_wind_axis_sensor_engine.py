import numpy as np
import pytest
from marine_sat_sim.environment.wind.steady import DragLoad
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.core.scheduler import ticks_for
from marine_sat_sim.core.solver import rk4
from marine_sat_sim.sensors.current_sensor import CurrentSensor,CurrentSensorParameters
from marine_sat_sim.data.logger import write_results

def test_wind():
    load=DragLoad(cd=1,area_m2=2,application_point_m=(0,1,0))
    zero=[0,0,0]
    np.testing.assert_array_equal(load.wrench(zero,zero,zero,1),np.zeros(6))
    np.testing.assert_allclose(load.wrench([2,0,0],zero,zero,1),[4,0,0,0,0,-4])
    np.testing.assert_allclose(load.wrench([-4,0,0],zero,zero,1),[-16,0,0,0,0,16])

def test_current_measurement():
    sensor=CurrentSensor(CurrentSensorParameters(bias_A=1,range_A=3))
    sample=sensor.sample(0,4)
    assert sample.true_value==4 and sample.measured_value==3 and sample.saturated

def test_axis_limits_and_coupled_inertia():
    axis=SyntheticIntegrationDemo().axes[1]
    state=np.array([0,0,axis.parameters.maximum_rad*10])
    for k in range(100):
        state,hit=axis.project_limits(rk4(lambda t,y:axis.derivatives(t,y,24),k*.002,state,.002))
        assert state[2]<=axis.parameters.maximum_rad*10
    assert state[0]>1
    assert state[1]==0
    assert axis.inertia==pytest.approx(.002+.6/100)

def test_short_integration_reproducible_and_logger(tmp_path):
    a=SyntheticIntegrationDemo()
    rows=SimulationEngine(.002,.1).run(a)
    assert rows==SimulationEngine(.002,.1).run(SyntheticIntegrationDemo())
    assert len(rows)==51 and rows[-1]['time_s']==.1
    assert rows[-1]['az_motor_current_A']!=0
    metadata=write_results(tmp_path,rows,a,.1)
    assert (tmp_path/'results.csv').exists()
    assert metadata['parameter_provenance']=='synthetic'
    assert 'unknown' not in metadata['column_units'].values()
    with pytest.raises(ValueError): ticks_for(.01,.003)
