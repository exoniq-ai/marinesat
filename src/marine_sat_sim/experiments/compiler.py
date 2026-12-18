"""Bind approved inputs to existing component classes; no alternative equations."""
import numpy as np
from marine_sat_sim.application.project import Project


def validate_overrides(values):
    from .models import validate_parameter
    for key,value in values.items():
        if key.startswith('scenario.maneuver.'):
            from marine_sat_sim.application.maneuvers import validate_key
            validate_key(key,value);continue
        validate_parameter(key,value)
        if key.startswith('scenario.') and key not in ('scenario.heading_rad','scenario.wind_heading_rad'):
            raise ValueError('Environment values must be stored in scenario/project fields')


def compile_project(configuration,scenario,seed,overrides):
    if configuration.installations:
        raise ValueError('Sensor installations are metadata-only and cannot yet be executed')
    project=Project.model_validate(configuration.project.model_dump())
    project.duration_s=scenario.duration_s
    by_type={c.type:c for c in project.graph.components}
    by_type['ocean'].parameters.update(hs_m=scenario.hs_m,tp_s=scenario.tp_s,gamma=scenario.gamma,seed=seed)
    by_type['wind'].parameters['speed']=scenario.wind_speed_m_s
    by_type['satellite'].parameters['longitude_deg']=scenario.satellite_longitude_deg
    project.experiment_overrides=dict(overrides)
    if scenario.heading_rad: project.experiment_overrides['scenario.heading_rad']=scenario.heading_rad
    if scenario.wind_heading_rad!=np.pi/4: project.experiment_overrides['scenario.wind_heading_rad']=scenario.wind_heading_rad
    return project.validate_project(True)


def apply_system_overrides(scenario,values):
    if not values: return
    from marine_sat_sim.control.pid import PID,PIDParameters
    from marine_sat_sim.motors.dc_motor import MotorParameters
    from marine_sat_sim.motors.limits import CurrentSpeedLimiter
    from marine_sat_sim.antenna.gearbox import IdealGearbox
    from marine_sat_sim.antenna.moving_base import MovingBaseMechanism,RigidBodyParameters
    from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
    from marine_sat_sim.scenarios.moving_base_demo import synthetic_bodies
    validate_overrides(values)
    for i in range(2):
        p=scenario.controllers[i].parameters.model_dump()
        for key in ('Kp','Ki','Kd'):
            if 'pid.'+key in values: p[key.lower()]=values['pid.'+key]
        scenario.controllers[i]=PID(PIDParameters(**p))
    mapping={'R':'resistance_ohm','L':'inductance_H','B':'damping_Nm_s'}
    for name,axis in zip(('az','el'),scenario.axes):
        p=axis.motor.parameters.model_dump()
        for key,field in mapping.items():
            if f'{name}_motor.{key}' in values: p[field]=values[f'{name}_motor.{key}']
        if f'{name}_motor.K' in values:
            p['kt_Nm_A']=p['ke_V_s_rad']=values[f'{name}_motor.K']
        axis.motor.parameters=MotorParameters(**p)
        axis.motor.limiter=CurrentSpeedLimiter(axis.motor.limiter.parameters,axis.motor.parameters)
    if 'gearbox.ratio' in values:
        ratio=values['gearbox.ratio']
        bodies=[]
        for body in scenario.mechanism.bodies:
            data=body.model_dump()
            if body.name.endswith('_rotor'): data['coordinate_multiplier']=ratio
            bodies.append(RigidBodyParameters(**data))
        scenario.mechanism=MovingBaseMechanism(tuple(bodies))
        for axis in scenario.axes: axis.gearbox=IdealGearbox(ratio=ratio)
        scenario.initial_state[[14,17]]=np.asarray(scenario.target)*ratio
    scenario.plant=CoupledAntennaPlant(scenario.mechanism,tuple(a.motor for a in scenario.axes),
        tuple(a.gearbox for a in scenario.axes),tuple(a.parameters for a in scenario.axes))
