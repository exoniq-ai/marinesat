"""Continuous voltage governor; never clips the electrical or speed state."""
import numpy as np
from pydantic import Field
from marine_sat_sim.core.validation import Parameters,array
from .dc_motor import MotorParameters

class LimitParameters(Parameters):
    """Optional current barrier and soft speed governor, synthetic tuning recorded."""
    enabled: bool = True
    current_limit_A: float | None = Field(default=3.0,gt=0)
    speed_limit_rad_s: float | None = Field(default=30.0,gt=0)
    response_time_s: float = Field(default=.01,gt=0)
    speed_band_fraction: float = Field(default=.1,gt=0,lt=1)

class CurrentSpeedLimiter:
    """Current derivative barrier, feasible only within available bus voltage.

    Speed governor suppresses drive/brakes overspeed; external forcing may exceed
    its authority. Bus saturation remains in DCMotor.applied_voltage.
    """
    def __init__(self,parameters: LimitParameters,motor: MotorParameters):
        self.parameters,self.motor=parameters,motor

    def evaluate(self,command: float,current: float,speed: float) -> tuple[float,bool,bool]:
        """Return requested voltage, current-policy and speed-policy activity."""
        array([command,current,speed],(3,))
        p,m=self.parameters,self.motor
        if not p.enabled:
            return float(command),False,False
        voltage=float(command); speed_active=False; current_active=False
        if p.speed_limit_rad_s is not None:
            limit=p.speed_limit_rad_s
            available=p.current_limit_A or m.voltage_limit_V/m.resistance_ohm
            gain=available/(p.speed_band_fraction*limit)
            upper=m.ke_V_s_rad*speed+m.resistance_ohm*gain*(limit-speed)
            lower=m.ke_V_s_rad*speed-m.resistance_ohm*gain*(limit+speed)
            governed=float(np.clip(voltage,lower,upper))
            speed_active=governed!=voltage; voltage=governed
        if p.current_limit_A is not None:
            center=m.resistance_ohm*current+m.ke_V_s_rad*speed
            lower=center+m.inductance_H*(-p.current_limit_A-current)/p.response_time_s
            upper=center+m.inductance_H*(p.current_limit_A-current)/p.response_time_s
            governed=float(np.clip(voltage,lower,upper))
            current_active=governed!=voltage; voltage=governed
        return voltage,current_active,speed_active

    def voltage(self,command: float,current: float,speed: float) -> float:
        """DCMotor DriveLimiter protocol."""
        return self.evaluate(command,current,speed)[0]
