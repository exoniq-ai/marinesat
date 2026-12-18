import numpy as np
import pytest
from scipy.linalg import expm
from marine_sat_sim.motors.dc_motor import DCMotor,MotorParameters
from marine_sat_sim.core.solver import rk4

def motor():
    return DCMotor(MotorParameters(resistance_ohm=2,inductance_H=.04,kt_Nm_A=.2,ke_V_s_rad=.2,
        inertia_kg_m2=.01,damping_Nm_s=.02,voltage_limit_V=24))

def integrate(m,voltage,duration,state=None,locked=False):
    y=np.zeros(3) if state is None else state.copy()
    dt=.001
    for k in range(round(duration/dt)):
        y=rk4(lambda t,x:m.derivatives(t,x,voltage,locked_rotor=locked),k*dt,y,dt)
    return y

def test_locked_rotor():
    result=integrate(motor(),8,.5,locked=True)
    assert result[0]==pytest.approx(4,rel=1e-9)
    np.testing.assert_array_equal(result[1:],0)

def test_no_load_analytical_and_transient():
    m=motor(); p=m.parameters
    result=integrate(m,8,5)
    expected=p.kt_Nm_A*8/(p.kt_Nm_A*p.ke_V_s_rad+p.resistance_ohm*p.damping_Nm_s)
    assert result[1]==pytest.approx(expected,rel=1e-7)
    a=np.array([[-50,-5],[20,-2]])
    steady=np.linalg.solve(a,-np.array([200,0]))
    analytical=steady-expm(a*.2)@steady
    np.testing.assert_allclose(integrate(m,8,.2)[:2],analytical,rtol=2e-7)

def test_zero_voltage_energy_and_power():
    m=motor(); p=m.parameters
    state=np.array([2.,5.,0.])
    def energy(y): return .5*p.inductance_H*y[0]**2+.5*p.inertia_kg_m2*y[1]**2
    for k in range(1000):
        next_state=rk4(lambda t,y:m.derivatives(t,y,0),k*.001,state,.001)
        assert energy(next_state)<=energy(state)+1e-14
        state=next_state
    y=np.array([2.,5.,0.]); dy=m.derivatives(0,y,6)
    assert p.inductance_H*y[0]*dy[0]+p.inertia_kg_m2*y[1]*dy[1] == pytest.approx(6*y[0]-p.resistance_ohm*y[0]**2-p.damping_Nm_s*y[1]**2)

def test_voltage_saturation_and_invalid_constants():
    assert motor().outputs([0,0,0],100)['voltage_V']==24
    with pytest.raises(ValueError):
        MotorParameters(resistance_ohm=0,inductance_H=.1,kt_Nm_A=.2,ke_V_s_rad=.2,inertia_kg_m2=.1)
