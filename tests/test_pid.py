import pytest
from marine_sat_sim.control.pid import PID,PIDParameters

def test_tracking_and_reset():
    pid=PID(PIDParameters(kp=2,ki=2,kd=0,sample_time_s=.01,lower=-5,upper=5))
    y=0
    for _ in range(2000):
        u=pid.update(1,y)
        y+=.01*(-y+u)
    assert y==pytest.approx(1,abs=1e-5)
    pid.reset()
    assert pid.integral==0 and pid.previous is None

def test_antiwindup_and_wrap():
    pid=PID(PIDParameters(kp=2,ki=1,kd=0,sample_time_s=.01,lower=-1,upper=1))
    for _ in range(1000): assert pid.update(10,0)==1
    assert pid.integral==0
    assert pid.update(-10,0)==-1
    wrapped=PID(PIDParameters(kp=1,ki=0,kd=0,sample_time_s=.01,lower=-1,upper=1,angular=True))
    assert wrapped.update(-3.13,3.13)==pytest.approx(.023185307179586,abs=1e-12)
