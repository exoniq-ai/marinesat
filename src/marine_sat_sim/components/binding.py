"""Existing-model bindings, with sensor mount kinematics instead of visual-only offsets."""
import numpy as np
from scipy.spatial.transform import Rotation
from dataclasses import replace as replace_measurement
from .models import Category
from .catalog import MOTOR,ENCODER,IMU,CURRENT,assembly_for


def validate_definition(d):
    from marine_sat_sim.motors.dc_motor import MotorParameters
    from marine_sat_sim.motors.limits import LimitParameters
    from marine_sat_sim.sensors.imu import IMUParameters
    from marine_sat_sim.sensors.encoder import EncoderParameters
    from marine_sat_sim.sensors.current_sensor import CurrentSensorParameters
    required={Category.MOTOR:MOTOR,Category.GEARBOX:{'ratio':None},Category.IMU:IMU,Category.ENCODER:ENCODER,Category.CURRENT_SENSOR:CURRENT}.get(d.category,{})
    values=d.parameter_set.values()
    if not set(required)<=set(values):raise ValueError('Missing required executable parameters')
    active={p.key for p in d.parameter_set.parameters if p.effect=='PHYSICS-ACTIVE'}
    if active!=set(required):raise ValueError('Active parameter classification must match supported binding exactly')
    if any(not isinstance(values[k],(int,float)) or isinstance(values[k],bool) or not np.isfinite(values[k]) for k in active):raise ValueError('Active values must be finite numbers')
    if values.get('sample_rate_hz',100)!=100:raise ValueError('Only fixed 100 Hz sensor scheduling supported')
    if d.category==Category.MOTOR:
        motor_parameters(values);LimitParameters(current_limit_A=values['current_limit'],speed_limit_rad_s=values['speed_limit'])
        bounds={'R':(1,10),'L':(.02,.2),'Kt':(.1,.4),'Ke':(.1,.4),'J_rotor':(.0005,.004),'B':(0,.02),'voltage_limit':(12,48),'current_limit':(.5,6),'speed_limit':(10,60)}
        for k,(lo,hi) in bounds.items():
            if not lo<=values[k]<=hi:raise ValueError(f'{k} outside initial safe fixture binding range {lo}–{hi}')
    elif d.category==Category.GEARBOX:
        if not 5<=values['ratio']<=20:raise ValueError('Gear ratio requires 5–20')
    elif d.category==Category.IMU:IMUParameters(**{k:values[k] for k in IMU})
    elif d.category==Category.ENCODER:EncoderParameters(**{k:values[k] for k in ENCODER})
    elif d.category==Category.CURRENT_SENSOR:CurrentSensorParameters(**{k:values[k] for k in CURRENT})


def motor_parameters(v):
    from marine_sat_sim.motors.dc_motor import MotorParameters
    return MotorParameters(resistance_ohm=v['R'],inductance_H=v['L'],kt_Nm_A=v['Kt'],ke_V_s_rad=v['Ke'],
        inertia_kg_m2=v['J_rotor'],damping_Nm_s=v['B'],voltage_limit_V=v['voltage_limit'])


class InstalledIMU:
    """Body-fixed sensor: rigid-point acceleration and rotated measurement axes.

    Existing complementary observer runs in sensor axes; its tilt is transformed
    back to body for the existing controller, using the existing ideal yaw aid.
    """
    def __init__(self,sensor,installation):
        from marine_sat_sim.math.rotations import euler_rotation
        self.sensor=sensor;self.installation=installation;self.rotation=euler_rotation(*installation.orientation_rpy_rad);self.latest=None
    def sample(self,t,state,rhs):
        from marine_sat_sim.math.rotations import euler_rotation
        r=self.rotation;body=euler_rotation(*state[3:6]);omega=state[9:12];offset=np.asarray(self.installation.position_m)
        acceleration=rhs[6:9]+np.cross(omega,state[6:9])+np.cross(rhs[9:12],offset)+np.cross(omega,np.cross(omega,offset))
        attitude=Rotation.from_matrix(body@r).as_euler('xyz')
        measured=self.sensor.sample(t,attitude,r.T@omega,r.T@acceleration);self.latest=measured
        estimated_sensor=euler_rotation(measured.roll,measured.pitch,attitude[2])
        estimate=Rotation.from_matrix(estimated_sensor@r.T).as_euler('xyz')
        return replace_measurement(measured,true_roll=float(state[3]),true_pitch=float(state[4]),roll=float(estimate[0]),pitch=float(estimate[1]))


def apply_components(scenario,project):
    if project.engineering is None:return
    from marine_sat_sim.motors.limits import CurrentSpeedLimiter,LimitParameters
    from marine_sat_sim.sensors.imu import IMU as IMUSensor,IMUParameters
    from marine_sat_sim.sensors.encoder import Encoder,EncoderParameters
    from marine_sat_sim.sensors.current_sensor import CurrentSensor,CurrentSensorParameters
    from marine_sat_sim.antenna.gearbox import IdealGearbox
    from marine_sat_sim.antenna.moving_base import MovingBaseMechanism,RigidBodyParameters
    from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
    a=project.engineering;types={c.type:c.id for c in project.graph.components}
    def values(kind):return a.definitions[a.instances[types[kind]].definition_id].parameter_set.values()
    bodies=[b.model_dump() for b in scenario.mechanism.bodies]
    ratio=values('gearbox')['ratio']
    for j,name in enumerate(('az_motor','el_motor')):
        v=values(name);m=scenario.axes[j].motor;m.parameters=motor_parameters(v)
        m.limiter=CurrentSpeedLimiter(LimitParameters(current_limit_A=v['current_limit'],speed_limit_rad_s=v['speed_limit']),m.parameters)
        scenario.axes[j].gearbox=IdealGearbox(ratio=ratio)
        rotor=bodies[4+j];inertia=v['J_rotor'];principal=[inertia/2]*3;principal[2 if j==0 else 1]=inertia
        rotor['inertia_com_kg_m2']=tuple(tuple(row) for row in np.diag(principal));rotor['coordinate_multiplier']=ratio
    scenario.mechanism=MovingBaseMechanism(tuple(RigidBodyParameters(**b) for b in bodies))
    scenario.plant=CoupledAntennaPlant(scenario.mechanism,tuple(ax.motor for ax in scenario.axes),tuple(ax.gearbox for ax in scenario.axes),tuple(ax.parameters for ax in scenario.axes))
    scenario.initial_state[[14,17]]=np.asarray(scenario.target)*ratio
    v=values('imu');params=scenario.imu.parameters.model_dump();params.update({k:v[k] for k in IMU});scenario.imu=IMUSensor(IMUParameters(**params))
    for j in range(2):
        v=values('encoder');params=scenario.encoders[j].parameters.model_dump();params.update({k:v[k] for k in ENCODER});scenario.encoders[j]=Encoder(EncoderParameters(**params))
        v=values('current_sensor');params=scenario.current_sensors[j].parameters.model_dump();params.update({k:v[k] for k in CURRENT});scenario.current_sensors[j]=CurrentSensor(CurrentSensorParameters(**params))
    installation=a.instances[types['imu']].installation
    if any(installation.position_m) or any(installation.orientation_rpy_rad):scenario.installed_imu=InstalledIMU(scenario.imu,installation)
