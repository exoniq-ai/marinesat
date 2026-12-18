"""Existing closed-loop plant with a registered nominal target and extra telemetry."""
import numpy as np
from .hydrodynamic_demo import HydrodynamicDemo
from marine_sat_sim.math.rotations import euler_rotation, principal_delta, principal_rate
from marine_sat_sim.rf.free_space import analytical_rf


def _relative_los_rates(scenario, state, observation):
    """Stationary ECEF slot: logged rate is the derivative of range as the vessel moves.

    A propagated observer already supplies satellite velocity. That rate is kept.
    """
    if 'velocity_pef_m_s' in observation:
        return float(observation.get('range_rate_m_s', 0.)), float(observation.get('los_rate_rad_s', 0.))
    rotation = euler_rotation(*state[3:6])
    velocity = rotation @ (np.asarray(state[6:9], float) + np.cross(state[9:12], scenario.pedestal.position))
    los = np.asarray(observation['los_ned'], float)
    relative = -velocity
    distance = float(observation['range_m'])
    return float(np.dot(los, relative)), float(np.linalg.norm(np.cross(los, relative)) / distance)


class ModularTrackingDemo(HydrodynamicDemo):
    def observe(self,t,state):
        row=super().observe(t,state)
        rotation=euler_rotation(*state[3:6])
        observation=self.satellite.observe(self.latitude,self.longitude,self.altitude,
            state[:3]+rotation@self.pedestal.position, t_s=t)
        rf=analytical_rf(observation['range_m'], pointing_error_rad=row['pointing_error_rad'])
        range_rate, los_rate = _relative_los_rates(self, state, observation)
        row.update(satellite_range_m=observation['range_m'],
            satellite_azimuth_rad=observation['azimuth_rad'],satellite_elevation_rad=observation['elevation_rad'],
            satellite_range_rate_m_s=range_rate,
            satellite_los_rate_rad_s=los_rate)
        for axis,value in zip(('north','east','down'),observation['los_ned']):row['satellite_los_'+axis]=float(value)
        row['azimuth_error_rad']=float(np.arctan2(np.sin(row['target_azimuth_rad']-row['antenna_azimuth_rad']),
            np.cos(row['target_azimuth_rad']-row['antenna_azimuth_rad'])))
        row['elevation_error_rad']=row['target_elevation_rad']-row['antenna_elevation_rad']
        row['tracking_event']=float(observation.get('tracking_event',0))
        row['active_norad_id']=float(observation.get('active_norad_id', observation.get('norad_cat_id', 0)))
        previous=getattr(self,'_rate_sample',None)
        if previous is None or t<=previous[0]:
            az_rate=el_rate=target_az_rate=target_el_rate=0.
            naive_az=naive_target_az=0.
            wrap_az=wrap_target=False
            target_switch=False
            unwrapped_az=row['antenna_azimuth_rad']
            unwrapped_target=row['target_azimuth_rad']
            continuous_target_az=0.
        else:
            dt=t-previous[0]
            naive_az=(row['antenna_azimuth_rad']-previous[1])/dt
            naive_target_az=(row['target_azimuth_rad']-previous[3])/dt
            az_rate=principal_rate(row['antenna_azimuth_rad'],previous[1],dt)
            el_rate=(row['antenna_elevation_rad']-previous[2])/dt
            target_az_rate=principal_rate(row['target_azimuth_rad'],previous[3],dt)
            target_el_rate=(row['target_elevation_rad']-previous[4])/dt
            wrap_az=abs(naive_az-az_rate)>1e-9
            wrap_target=abs(naive_target_az-target_az_rate)>1e-9
            target_switch=int(row['tracking_event'])==3 or (
                previous[7] not in (0., row['active_norad_id']) and row['active_norad_id']!=0.)
            unwrapped_az=previous[5]+principal_delta(row['antenna_azimuth_rad'],previous[1])
            if target_switch:
                unwrapped_target=row['target_azimuth_rad']
                continuous_target_az=0.
            else:
                unwrapped_target=previous[6]+principal_delta(row['target_azimuth_rad'],previous[3])
                continuous_target_az=target_az_rate
        self._rate_sample=(t,row['antenna_azimuth_rad'],row['antenna_elevation_rad'],
            row['target_azimuth_rad'],row['target_elevation_rad'],unwrapped_az,unwrapped_target,
            row['active_norad_id'])
        row.update(antenna_azimuth_rate_rad_s=float(az_rate),antenna_elevation_rate_rad_s=float(el_rate),
            required_azimuth_rate_rad_s=float(target_az_rate),required_elevation_rate_rad_s=float(target_el_rate),
            required_azimuth_rate_naive_rad_s=float(naive_target_az),
            antenna_azimuth_rate_naive_rad_s=float(naive_az),
            required_azimuth_rate_continuous_rad_s=float(continuous_target_az),
            target_azimuth_unwrapped_rad=float(unwrapped_target),
            antenna_azimuth_unwrapped_rad=float(unwrapped_az),
            azimuth_wrap_discontinuity=bool(wrap_az or wrap_target),
            target_switch_discontinuity=bool(target_switch))
        speed_hit=bool(row.get('az_speed_limit_active') or row.get('el_speed_limit_active'))
        voltage_hit=bool(row.get('az_voltage_saturated') or row.get('el_voltage_saturated'))
        row['rate_limit_violation']=speed_hit
        row['controller_az_command_V']=float(self.commands[0])
        row['controller_el_command_V']=float(self.commands[1])
        row['controller_saturation']=voltage_hit
        row['tracking_available']=bool(observation['visible'] and row['pointing_error_rad']<=self.tracking_tolerance_rad)
        row['tracking_tolerance_rad']=self.tracking_tolerance_rad
        row['rf_pointing_error_rad']=row['pointing_error_rad']
        if rf['frequency_hz'] is not None:
            row['rf_frequency_hz']=float(rf['frequency_hz'])
            row['rf_wavelength_m']=float(rf['wavelength_m'])
            row['rf_free_space_loss_db']=float(rf['free_space_loss_db'])
        row['rf_pointing_loss_unknown']=True if rf['pointing_loss_status']=='UNKNOWN' else False
        if 'position_teme_m' in observation:
            for i,axis in enumerate(('x','y','z')):
                row[f'satellite_teme_{axis}_m']=float(observation['position_teme_m'][i])
                row[f'satellite_teme_v{axis}_m_s']=float(observation['velocity_teme_m_s'][i])
                row[f'satellite_pef_{axis}_m']=float(observation['position_pef_m'][i])
                row[f'satellite_pef_v{axis}_m_s']=float(observation['velocity_pef_m_s'][i])
            row['norad_cat_id']=float(observation['norad_cat_id'])
            row['seconds_from_element_epoch_s']=float(observation['seconds_from_element_epoch_s'])
            row['gmst_rad']=float(observation['gmst_rad'])
        row['visible_count']=float(observation.get('visible_count', 1 if observation['visible'] else 0))
        row['candidate_count']=float(observation.get('candidate_count', 1))
        return row

    def configuration(self):
        result=super().configuration()
        result['modular_composition']=self.composition_snapshot
        result['scientific_composition']=self.scientific_composition
        result['tracking_availability_policy']=dict(pointing_tolerance_rad=self.tracking_tolerance_rad,
            criterion='visible AND angular error <= tolerance; not RF link closure')
        result['rf_pointing_interface']=dict(input_channel='rf_pointing_error_rad',
            pointing_loss_db=None,status='UNKNOWN_ANTENNA_PATTERN',link_closed=None,
            frequency='UNKNOWN_CARRIER_FREQUENCY',pattern='NOT_SUPPLIED')
        result['antenna_limits_represented']=dict(voltage='EXECUTABLE', current='EXECUTABLE if limiter present',
            shaft_speed='EXECUTABLE if limiter present', acceleration='NOT_REPRESENTED')
        result['orbit_frame_conventions']='docs/ORBIT_FRAME_CONVENTIONS.md'
        if hasattr(self.satellite, 'provider'):
            result['orbit_element_epoch_utc']=self.satellite.provider.epoch_utc.isoformat()
            result['orbit_simulation_start_utc']=self.satellite.epoch0_utc.isoformat()
            result['orbit_provider']='sgp4==2.25'
        if getattr(self.satellite, 'last_decision', None) is not None:
            result['constellation_policy']='KEEP_WHILE_VISIBLE_ELSE_HIGHEST'
        # GEO payload dump is typed; SGP4 observers are not pydantic models.
        if hasattr(self.satellite, 'model_dump'):
            result['satellite']=self.satellite.model_dump()
        else:
            result['satellite']=dict(kind='SGP4_OR_CONSTELLATION_OBSERVER',
                simulation_start_utc=getattr(self.satellite,'epoch0_utc', None) and self.satellite.epoch0_utc.isoformat())
        return result
