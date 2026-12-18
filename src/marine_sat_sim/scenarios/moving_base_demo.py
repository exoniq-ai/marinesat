"""v0.2 fixture retaining v0.1 vessel/environment/PID/seeds; one-way coupling."""
import numpy as np
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.antenna.moving_base import RigidBodyParameters,MovingBaseMechanism,BaseMotion,mount_motion,cross
from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
from marine_sat_sim.motors.limits import CurrentSpeedLimiter,LimitParameters
from marine_sat_sim.math.rotations import euler_rotation

def synthetic_bodies(balanced: bool=False) -> tuple[RigidBodyParameters,...]:
    """Explicit small pedestal geometry; inertia tensors about each body's COM.

    Balanced fixture places all payload COMs on intersecting joint axes, without
    disabling gravity in the equations. Rotor spin inertia matches v0.1 Jm.
    """
    def body(name,parent,mass,com,inertia,joint=None,origin=(0,0,0),axis=(0,0,1),scale=1):
        return RigidBodyParameters(name=name,parent=parent,mass_kg=mass,center_of_mass_m=com,
            inertia_com_kg_m2=tuple(tuple(row) for row in np.diag(inertia)),joint_index=joint,
            joint_origin_m=origin,joint_axis=axis,coordinate_multiplier=scale)
    el_origin=(0,0,0) if balanced else (0,0,-.15)
    return (body('mount',-1,.5,(0,0,0),(.02,.02,.02)),
            body('azimuth',0,2,(0,0,0),(.12,.12,.2),0),
            body('elevation',1,1,(0,0,0),(.1,.15,.1),1,el_origin,(0,1,0)),
            body('dish',2,4,(0,0,0) if balanced else (.04,.015,0),(.12,.45,.4)),
            body('az_rotor',0,.1,(0,0,0),(.001,.001,.002),0,axis=(0,0,1),scale=10),
            body('el_rotor',1,.1,(0,0,0),(.001,.002,.001),1,el_origin,(0,1,0),10))

class MovingBaseDemo(SyntheticIntegrationDemo):
    """Switch affects physical base kinematics only; same pointing demands/ship remain.

    moving_base_enabled=False is an intentional diagnostic ablation, not a physically
    consistent moving ship. It keeps attitude/gravity/wind inputs identical so the
    inertial base effect can be isolated from different pointing demands.
    """
    def __init__(self,dt_s: float=.002,noise: bool=True,moving_base_enabled: bool=True,
                 limits_enabled: bool=True,balanced: bool=False):
        super().__init__(dt_s,noise)
        self.moving_base_enabled=moving_base_enabled; self.balanced=balanced
        self.mechanism=MovingBaseMechanism(synthetic_bodies(balanced))
        self.limit_parameters=LimitParameters(enabled=limits_enabled)
        for axis in self.axes:
            axis.motor.limiter=CurrentSpeedLimiter(self.limit_parameters,axis.motor.parameters)
        self.plant=CoupledAntennaPlant(self.mechanism,tuple(a.motor for a in self.axes),
                                     tuple(a.gearbox for a in self.axes),tuple(a.parameters for a in self.axes))
        self.dish_index=3

    def base_motion(self,state: np.ndarray,vessel_derivative: np.ndarray) -> BaseMotion:
        """Noise-free vessel acceleration directly from derivatives, same RK stage."""
        base=mount_motion(state[6:9],state[9:12],vessel_derivative[6:9],vessel_derivative[9:12],
                          self.pedestal.position,euler_rotation(*state[3:6]),self.pedestal.rotation)
        if not self.moving_base_enabled:
            return BaseMotion.fixed(base.gravity)
        return base

    def wind_load(self,t: float,state: np.ndarray,kin) -> tuple[np.ndarray,np.ndarray,np.ndarray]:
        """Dish-fixed application point, actual moving point velocity and virtual work."""
        r=euler_rotation(*state[3:6])
        air=self.pedestal.rotation.T@r.T@self.wind.velocity(t,state[:3])
        # Keep external wind identical in the inertial ON/OFF diagnostic.
        if not self.moving_base_enabled:
            real_base=mount_motion(state[6:9],state[9:12],np.zeros(3),np.zeros(3),
                self.pedestal.position,r,self.pedestal.rotation)
            q,qd,_=self.plant.coordinates(state[12:])
            kin=self.mechanism.kinematics(q,qd,real_base)
        k=kin[self.dish_index]
        local=np.array(self.radome_drag.application_point_m)
        relative=air-(k.velocity_origin+cross(k.omega,k.orientation@local))
        force=.5*self.wind.rho_air*self.radome_drag.cd*self.radome_drag.area_m2*np.linalg.norm(relative)*relative
        torque,moment=self.mechanism.point_load(kin,self.dish_index,local,force)
        return torque,force,moment

    def solve_antenna(self,t: float,state: np.ndarray,vessel_derivative: np.ndarray) -> tuple[BaseMotion,dict]:
        """Shared stage solve and diagnostic port."""
        base=self.base_motion(state,vessel_derivative)
        solved=self.plant.solve(state[12:],self.commands,base,lambda kin:self.wind_load(t,state,kin))
        return base,solved

    def derivatives(self,t: float,state: np.ndarray) -> np.ndarray:
        """v0.1 vessel RHS unchanged; full coupled AZ/EL electromechanics."""
        dv=self.vessel_rhs(t,state)
        _,solved=self.solve_antenna(t,state,dv)
        return np.r_[dv,solved['derivative']]

    def project(self,state: np.ndarray) -> np.ndarray:
        """Mass-metric coupled contact projection."""
        result=state.copy()
        result[12:],self.limit_hits=self.plant.project(result[12:])
        return result

    def observe(self,t: float,state: np.ndarray) -> dict:
        """Inherited columns plus dynamics decomposition, limiter and reaction diagnostics."""
        row=super().observe(t,state)
        dv=self.vessel_rhs(t,state)
        base,s=self.solve_antenna(t,state,dv)
        q,qd,i=self.plant.coordinates(state[12:])
        parts=self.mechanism.components(q,qd,base)
        force,moment=self.mechanism.reaction(s['kin'],s['qdd'],base,s['wind_force'],s['wind_moment'])
        force_body=self.pedestal.rotation@force
        moment_body=self.pedestal.rotation@moment+cross(self.pedestal.position,force_body)
        for j,axis in enumerate(('x','y','z')):
            row[f'mount_accel_{axis}_m_s2']=float(base.acceleration[j])
            row[f'reaction_force_{axis}_N']=float(force_body[j])
            row[f'reaction_moment_{axis}_Nm']=float(moment_body[j])
        for j,name in enumerate(('p','q','r')):
            row[f'ship_{name}_rad_s']=float(state[9+j])
            row[f'ship_{name}_dot_rad_s2']=float(dv[9+j])
        for j,name in enumerate(('az','el')):
            m=self.axes[j].motor
            _,current_active,speed_active=m.limiter.evaluate(self.commands[j],i[j],qd[j]*self.plant.ratios[j])
            row[f'{name}_base_disturbance_torque_Nm']=float(parts['base_disturbance'][j])
            row[f'{name}_gravity_torque_Nm']=float(-parts['gravity'][j]) # applied gravity RHS
            row[f'{name}_wind_torque_Nm']=float(s['wind'][j])
            row[f'{name}_joint_required_torque_Nm']=float((s['mass']@s['qdd']+s['bias']+s['friction']-s['wind'])[j])
            row[f'{name}_effective_inertia_kg_m2']=float(s['mass'][j,j])
            row[f'{name}_current_limit_active']=bool(current_active)
            row[f'{name}_speed_limit_active']=bool(speed_active)
            row[f'{name}_voltage_saturated']=bool(abs(s['voltage'][j])>=m.parameters.voltage_limit_V-1e-10)
        kinetic,potential=self.mechanism.energy(q,qd,base)
        row['mechanical_energy_J']=kinetic+potential
        return row

    def configuration(self) -> dict:
        """Keep original fixture plus explicit v0.2 geometric provenance."""
        config=super().configuration()
        config.update(scenario_name='moving_base_demo',coupling_mode='one_way_coupling',
            moving_base_enabled=self.moving_base_enabled,reaction_coupling='logged_not_fed_to_vessel',
            gravity_model='uniform_NED_g_projected_at_each_COM',wind_load_model='dish_point_isotropic_drag_Jacobian',
            rigid_body_parameter_source='synthetic',balanced=self.balanced,
            rigid_bodies=[b.model_dump() for b in self.mechanism.bodies],actuator_limits=self.limit_parameters.model_dump(),
            rotor_model='explicit_geared_axisymmetric_bodies_no_duplicate_reflected_inertia',
            legacy_axis_scalar_inertias='unused_in_v0_2; body geometry supplies inertia',
            feed_forward='none; unchanged_v0_1_PID',model_version='0.2.0')
        return config
