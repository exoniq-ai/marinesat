import numpy as np
import pytest
from marine_sat_sim.sensors.imu import IMU,IMUParameters

def test_static_specific_force_and_tilt():
    imu=IMU(IMUParameters())
    sample=imu.sample(0,[.2,-.1,0],[0,0,0],[0,0,0])
    assert sample.roll==pytest.approx(.2)
    assert sample.pitch==pytest.approx(-.1)
    assert np.linalg.norm(sample.true_specific_force)==pytest.approx(9.80665)

def test_reproducibility_and_noise():
    p=IMUParameters(seed=45,gyro_noise_std=.01,accelerometer_noise_std=.03)
    a,b=IMU(p),IMU(p)
    records=[]
    for k in range(1000):
        x=a.sample(k*.01,[0,0,0],[0,0,0],[0,0,0])
        assert x==b.sample(k*.01,[0,0,0],[0,0,0],[0,0,0])
        records.append(x.measured_gyro)
    assert np.std(records)==pytest.approx(.01,rel=.06)
