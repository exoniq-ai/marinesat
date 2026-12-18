"""Synthetic component composition; all numerical fixtures are declared here."""
import numpy as np
from marine_sat_sim.core.scheduler import ticks_for
from marine_sat_sim.vessel.vessel_parameters import VesselParameters
from marine_sat_sim.vessel.six_dof import SixDOFVessel
from marine_sat_sim.environment.waves.jonswap import JONSWAP,JONSWAPParameters
from marine_sat_sim.environment.waves.base import SyntheticWaveLoadModel
from marine_sat_sim.environment.wind.steady import SteadyWind,DragLoad
from marine_sat_sim.motors.dc_motor import DCMotor,MotorParameters
from marine_sat_sim.antenna.axis import DynamicAxis,AxisParameters
from marine_sat_sim.antenna.gearbox import IdealGearbox
from marine_sat_sim.antenna.pedestal import Pedestal
from marine_sat_sim.satellite.geo import GEOSatellite,az_el
from marine_sat_sim.satellite.pointing import pointing_error
from marine_sat_sim.math.rotations import euler_rotation
from marine_sat_sim.control.pid import PID,PIDParameters
from marine_sat_sim.sensors.imu import IMU,IMUParameters
from marine_sat_sim.sensors.encoder import Encoder,EncoderParameters
from marine_sat_sim.sensors.current_sensor import CurrentSensor,CurrentSensorParameters

class SyntheticIntegrationDemo:
    """One-way vessel-to-pedestal coupling; balanced independent axes, no base inertial torque."""
    def __init__(self, dt_s: float = 0.002, noise: bool = True):
        self.dt_s = dt_s
        self.sensor_ticks = ticks_for(0.01,dt_s)
        self.latitude, self.longitude, self.altitude = np.deg2rad(36),np.deg2rad(30),0.0
        def matrix(diagonal):
            return tuple(tuple(row) for row in np.diag(diagonal))
        vp = VesselParameters(rigid_body=matrix([1e5,1e5,1e5,2e5,8e5,9e5]),
            added_mass=matrix([1e4,2e4,5e4,5e4,1e5,1e5]),
            damping=matrix([2e4,3e4,6e4,1e5,3e5,2e5]),
            restoring=matrix([0,0,3e5,3e5,1.2e6,0]))
        self.vessel = SixDOFVessel(vp)
        self.waves = JONSWAP(JONSWAPParameters(hs_m=1.5,tp_s=7,seed=42,direction_rad=np.pi/3))
        self.loads = SyntheticWaveLoadModel([0,0,12000,24000,45000,1500],
                                           [0,0,0.9,0.8,0.65,0.4],[0,0,0.3,0,0.7,0])
        self.wind = SteadyWind(speed_mps=6,direction_rad=np.pi/4)
        self.vessel_drag = DragLoad(cd=0.8,area_m2=20,application_point_m=(0,0,-3))
        self.radome_drag = DragLoad(cd=0.6,area_m2=1,application_point_m=(0.1,0,-0.2))
        self.satellite = GEOSatellite(longitude_rad=np.deg2rad(42))
        self.pedestal = Pedestal(np.eye(3),[0,0,-5])
        mp = MotorParameters(resistance_ohm=2,inductance_H=0.04,kt_Nm_A=0.2,ke_V_s_rad=0.2,
                             inertia_kg_m2=0.002,damping_Nm_s=0.002,voltage_limit_V=24)
        self.axes = [DynamicAxis(DCMotor(mp),IdealGearbox(ratio=10),AxisParameters(
            inertia_kg_m2=j,damping_Nm_s=0.2,coulomb_Nm=0.01,minimum_rad=low,maximum_rad=high))
            for j,low,high in [(0.8,-np.pi,np.pi),(0.6,0,np.pi/2)]]
        self.controllers = [PID(PIDParameters(kp=60,ki=12,kd=12,sample_time_s=0.01,lower=-24,upper=24)) for _ in range(2)]
        self.imu = IMU(IMUParameters(seed=101,gyro_noise_std=0.0002 if noise else 0,
                       accelerometer_noise_std=0.002 if noise else 0))
        self.encoders = [Encoder(EncoderParameters(seed=s,noise_std_rad=1e-5 if noise else 0)) for s in (102,103)]
        self.current_sensors = [CurrentSensor(CurrentSensorParameters(seed=s,noise_std_A=0.005 if noise else 0,
                                bias_A=0.001 if noise else 0)) for s in (104,105)]
        self.initial_state = np.zeros(18)
        los,_ = self.satellite.line_of_sight(self.latitude,self.longitude,self.altitude)
        target = az_el(los)
        # Already acquired initial alignment; initial motor speed/current remain zero.
        self.initial_state[14],self.initial_state[17] = np.array(target)*10
        self.commands = np.zeros(2)
        self.target = target
        self.limit_hits = [False,False]

    def geometry(self, state, t=None):
        """LOS at translated pedestal origin, in NED and pedestal frames."""
        r = euler_rotation(*state[3:6])
        offset = state[:3]+r@self.pedestal.position
        satellite = self.satellite
        if hasattr(satellite, 'observe'):
            observation = satellite.observe(self.latitude, self.longitude, self.altitude, offset, t_s=t)
            los, visible = observation['los_ned'], observation['visible']
        else:
            los, visible = satellite.line_of_sight(self.latitude, self.longitude, self.altitude, offset)
        return los, self.pedestal.rotation.T@r.T@los, visible

    def vessel_rhs(self,t,state):
        """Harmonic synthetic wrench plus separate relative-wind wrench."""
        r = euler_rotation(*state[3:6])
        air = r.T@self.wind.velocity(t,state[:3])
        load = self.loads.load(t,state[:6],state[6:12])+self.vessel_drag.wrench(air,state[6:9],state[9:12],self.wind.rho_air)
        return self.vessel.derivatives(t,state[:12],load)

    def sample_and_control(self,tick,t,state):
        """100 Hz measurements and PID; exact heading input is an explicit ideal aid."""
        if tick % self.sensor_ticks:
            return
        rhs = self.vessel_rhs(t,state)
        inertial_accel = rhs[6:9]+np.cross(state[9:12],state[6:9])
        self.imu_sample = (self.installed_imu.sample(t,state,rhs) if hasattr(self,'installed_imu')
                           else self.imu.sample(t,state[3:6],state[9:12],inertial_accel))
        self.encoder_samples = [s.sample(t,state[14+3*k]/self.axes[k].gearbox.ratio) for k,s in enumerate(self.encoders)]
        self.current_samples = [s.sample(t,state[12+3*k]) for k,s in enumerate(self.current_sensors)]
        los,_,visible = self.geometry(state, t)
        measured_r = euler_rotation(self.imu_sample.roll,self.imu_sample.pitch,state[5])
        self.target = az_el(self.pedestal.rotation.T@measured_r.T@los)
        self.commands = np.array([pid.update(self.target[k],self.encoder_samples[k].measured_value)
                                  if visible else 0 for k,pid in enumerate(self.controllers)])

    def derivatives(self,t,state):
        """Consistent stage state; commands held between control ticks."""
        result = np.zeros(18)
        result[:12] = self.vessel_rhs(t,state)
        r = euler_rotation(*state[3:6])
        air = self.pedestal.rotation.T@r.T@self.wind.velocity(t,state[:3])
        mount_velocity = self.pedestal.rotation.T@(state[6:9]+np.cross(state[9:12],self.pedestal.position))
        wrench = self.radome_drag.wrench(air,mount_velocity,self.pedestal.rotation.T@state[9:12],self.wind.rho_air)
        az = state[14]/self.axes[0].gearbox.ratio
        wind_torques = [wrench[5],np.dot(wrench[3:],[-np.sin(az),np.cos(az),0])]
        for k,axis in enumerate(self.axes):
            sl = slice(12+3*k,15+3*k)
            result[sl] = axis.derivatives(t,state[sl],self.commands[k],-wind_torques[k])
        return result

    def project(self,state):
        """Apply unilateral axis limits after each accepted base step."""
        result = state.copy()
        for k,axis in enumerate(self.axes):
            sl = slice(12+3*k,15+3*k)
            result[sl],self.limit_hits[k] = axis.project_limits(result[sl])
        return result

    def observe(self,t,state):
        """Truth and held measurements share a row but remain separate columns."""
        los,los_p,visible = self.geometry(state, t)
        az,el = state[14]/self.axes[0].gearbox.ratio,state[17]/self.axes[1].gearbox.ratio
        target = az_el(los_p)
        error = pointing_error(euler_rotation(*state[3:6])@self.pedestal.boresight_body(az,el),los)
        row = dict(time_s=t,wave_elevation_m=self.waves.elevation(t),wind_speed_mps=self.wind.speed_mps,
            ship_roll_rad=state[3],ship_pitch_rad=state[4],ship_yaw_rad=state[5],
            target_azimuth_rad=target[0],target_elevation_rad=target[1],
            command_target_azimuth_rad=self.target[0],command_target_elevation_rad=self.target[1],
            antenna_azimuth_rad=az,antenna_elevation_rad=el,pointing_error_rad=error,
            pointing_error_deg=np.rad2deg(error),imu_roll_measurement=self.imu_sample.roll,
            imu_pitch_measurement=self.imu_sample.pitch,encoder_az_measurement=self.encoder_samples[0].measured_value,
            encoder_el_measurement=self.encoder_samples[1].measured_value,satellite_visible=visible,
            sensor_sample_time_s=self.imu_sample.time_s)
        for k,name in enumerate(('az','el')):
            outputs = self.axes[k].motor.outputs(state[12+3*k:15+3*k],self.commands[k])
            for key,value in outputs.items():
                row[f'{name}_motor_{key}'] = value
            row[f'{name}_current_measurement_A'] = self.current_samples[k].measured_value
            row[f'{name}_current_sensor_saturated'] = self.current_samples[k].saturated
            row[f'{name}_limit_hit'] = self.limit_hits[k]
        return row

    def configuration(self) -> dict:
        """Complete numeric fixture and provenance for reproducibility."""
        return dict(scenario_name='synthetic_integration_demo',source='synthetic',
            vessel=self.vessel.parameters.model_dump(),waves=self.waves.parameters.model_dump(),
            wind=self.wind.model_dump(),vessel_drag=self.vessel_drag.model_dump(),radome_drag=self.radome_drag.model_dump(),
            satellite=(self.satellite.model_dump() if hasattr(self.satellite,'model_dump')
                       else dict(kind=type(self.satellite).__name__, sgp4=True)),
            geodetic_rad_rad_m=[self.latitude,self.longitude,self.altitude],
            mount_rotation=self.pedestal.rotation.tolist(),mount_position_m=self.pedestal.position.tolist(),
            excitation=dict(source='synthetic',model='independent_harmonic_test_wrench_NOT_JONSWAP_transfer',
                amplitudes=self.loads.amplitudes.tolist(),frequencies=self.loads.frequencies.tolist(),phases=self.loads.phases.tolist()),
            axes=[dict(load=a.parameters.model_dump(),motor=a.motor.parameters.model_dump(),gearbox=a.gearbox.model_dump()) for a in self.axes],
            pid=[c.parameters.model_dump() for c in self.controllers],imu=self.imu.parameters.model_dump(),
            encoders=[e.parameters.model_dump() for e in self.encoders],current_sensors=[s.parameters.model_dump() for s in self.current_sensors],
            initial_state=self.initial_state.tolist())
