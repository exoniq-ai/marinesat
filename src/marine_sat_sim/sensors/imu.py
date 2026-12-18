"""IMU at body origin: gyro and specific-force channels, approximate tilt observer."""
from dataclasses import dataclass
import numpy as np
from pydantic import Field
from marine_sat_sim.math.rotations import euler_rotation, euler_rate_matrix
from marine_sat_sim.core.validation import array
from .base import SensorParameters, SampleClock

class IMUParameters(SensorParameters):
    """White noise per sample; identity sensor/body alignment in 0.1."""
    gyro_noise_std: float = Field(default=0, ge=0)
    accelerometer_noise_std: float = Field(default=0, ge=0)
    gyro_bias: tuple[float,float,float] = (0,0,0)
    accelerometer_bias: tuple[float,float,float] = (0,0,0)
    tilt_filter_time_s: float = Field(default=0.5, gt=0)

@dataclass(frozen=True)
class IMUMeasurement:
    """Raw measurements and derived tilt; tilt is NOT direct attitude truth."""
    time_s: float
    true_gyro: tuple[float,float,float]
    measured_gyro: tuple[float,float,float]
    true_specific_force: tuple[float,float,float]
    measured_specific_force: tuple[float,float,float]
    true_roll: float
    true_pitch: float
    roll: float
    pitch: float

class IMU:
    """Complementary roll/pitch observer; translational acceleration biases tilt."""
    def __init__(self, parameters: IMUParameters):
        self.parameters = parameters
        self.rng = np.random.default_rng(parameters.seed)
        self.clock = SampleClock(1/parameters.sample_rate_hz)
        self.measurement = None

    def sample(self, t: float, attitude, omega, inertial_acceleration_body) -> IMUMeasurement:
        """a_body is inertial acceleration expressed in body, not body velocity derivative."""
        attitude, omega = array(attitude,(3,)), array(omega,(3,))
        accel = array(inertial_acceleration_body,(3,))
        if self.clock.due(t):
            p = self.parameters
            specific = accel-euler_rotation(*attitude).T@np.array([0,0,9.80665])
            gyro = omega+np.array(p.gyro_bias)+self.rng.normal(0,p.gyro_noise_std,3)
            measured = specific+np.array(p.accelerometer_bias)+self.rng.normal(0,p.accelerometer_noise_std,3)
            fx, fy, fz = measured
            tilt = np.array([np.arctan2(-fy,-fz), np.arctan2(fx,np.hypot(fy,fz))])
            if self.measurement is not None:
                dt = t-self.measurement.time_s
                previous = np.array([self.measurement.roll,self.measurement.pitch])
                prediction = previous+dt*(euler_rate_matrix(*previous)@gyro)[:2]
                alpha = p.tilt_filter_time_s/(p.tilt_filter_time_s+dt)
                residual = (tilt-prediction+np.pi)%(2*np.pi)-np.pi
                tilt = prediction+(1-alpha)*residual
            self.measurement = IMUMeasurement(t,tuple(omega),tuple(gyro),tuple(specific),tuple(measured),
                                              float(attitude[0]),float(attitude[1]),float(tilt[0]),float(tilt[1]))
        return self.measurement
