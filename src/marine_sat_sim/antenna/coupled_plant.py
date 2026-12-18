"""Coupled electromechanical plant with rigid lossless gears and multibody loads."""
from itertools import product
import numpy as np
from .moving_base import MovingBaseMechanism,BaseMotion,BodyKinematics
from .axis import AxisParameters
from .gearbox import IdealGearbox
from marine_sat_sim.motors.dc_motor import DCMotor
from marine_sat_sim.core.validation import array

class CoupledAntennaPlant:
    """Motor state layout unchanged: [i_az,w_az,theta_az,i_el,w_el,theta_el].

    Rotor inertias are actual rigid bodies inside the mechanism, not reflected twice.
    """
    def __init__(self,mechanism: MovingBaseMechanism,motors: tuple[DCMotor,DCMotor],
                 gears: tuple[IdealGearbox,IdealGearbox],axes: tuple[AxisParameters,AxisParameters]):
        if any(g.efficiency!=1 for g in gears):
            raise ValueError('Dynamic power-flow losses deferred: coupled gears require efficiency=1')
        self.mechanism,self.motors,self.gears,self.axes=mechanism,motors,gears,axes
        self.ratios=np.array([g.ratio for g in gears])
        self.lower=np.array([a.minimum_rad for a in axes]); self.upper=np.array([a.maximum_rad for a in axes])

    def coordinates(self,state: np.ndarray) -> tuple[np.ndarray,np.ndarray,np.ndarray]:
        """Extract joint position/rate and true electrical current."""
        y=array(state,(6,))
        return y[[2,5]]/self.ratios,y[[1,4]]/self.ratios,y[[0,3]]

    def friction(self,qd: np.ndarray) -> np.ndarray:
        """Load friction plus motor viscous losses, all in joint generalized units."""
        return np.array([(a.damping_Nm_s+m.parameters.damping_Nm_s*n*n)*v+
                         a.coulomb_Nm*np.tanh(v/a.friction_transition_rad_s)
                         for a,m,n,v in zip(self.axes,self.motors,self.ratios,qd)])

    def _constrained_acceleration(self,mass: np.ndarray,rhs: np.ndarray,q: np.ndarray,qd: np.ndarray) -> np.ndarray:
        """Two-axis unilateral acceleration complementarity; coupled reaction included."""
        signs=np.where((q<=self.lower+1e-12)&(qd<=0),1,
                       np.where((q>=self.upper-1e-12)&(qd>=0),-1,0))
        candidates=np.flatnonzero(signs)
        for active_flags in product((False,True),repeat=len(candidates)):
            active=candidates[np.array(active_flags,dtype=bool)]
            free=np.array([i for i in range(2) if i not in active],dtype=int)
            accel=np.zeros(2)
            if free.size:
                accel[free]=np.linalg.solve(mass[np.ix_(free,free)],rhs[free])
            reaction=mass@accel-rhs
            if all(signs[j]*reaction[j]>=-1e-10 for j in active) and all(
                signs[j]*accel[j]>=-1e-10 for j in candidates if j not in active):
                return accel
        raise RuntimeError('Contact acceleration solve failed')

    def solve(self,state: np.ndarray,commands: np.ndarray,base: BaseMotion,
              wind_callback=None) -> dict:
        """Stage-consistent M qdd+h+f=tau_em+tau_wind; electrical current integrated."""
        q,qd,current=self.coordinates(state)
        mass,bias,kin=self.mechanism.terms(q,qd,base)
        wind,force,moment=(np.zeros(2),np.zeros(3),np.zeros(3)) if wind_callback is None else wind_callback(kin)
        torque=np.array([m.parameters.kt_Nm_A*i*n for m,i,n in zip(self.motors,current,self.ratios)])
        friction=self.friction(qd)
        qdd=self._constrained_acceleration(mass,torque+wind-bias-friction,q,qd)
        derivative=np.zeros(6); volts=np.zeros(2)
        for j,m in enumerate(self.motors):
            volts[j]=m.applied_voltage(commands[j],state[3*j:3*j+3])
            p=m.parameters
            derivative[3*j]=(volts[j]-p.resistance_ohm*current[j]-p.ke_V_s_rad*qd[j]*self.ratios[j])/p.inductance_H
            derivative[3*j+1]=qdd[j]*self.ratios[j]
            derivative[3*j+2]=qd[j]*self.ratios[j]
        return dict(derivative=derivative,qdd=qdd,mass=mass,bias=bias,kin=kin,wind=wind,
                    wind_force=force,wind_moment=moment,drive=torque,friction=friction,voltage=volts)

    def project(self,state: np.ndarray) -> tuple[np.ndarray,list[bool]]:
        """Inelastic velocity projection in M metric; avoids artificial impact energy."""
        result=state.copy(); q,qd,_=self.coordinates(result)
        clipped=np.clip(q,self.lower,self.upper)
        hit=(q<=self.lower)|(q>=self.upper)
        normals=np.where(q<=self.lower,1,np.where(q>=self.upper,-1,0))
        if np.any(normals*qd<0):
            mass=self.mechanism.mass_matrix(clipped)
            candidates=np.flatnonzero(hit)
            for flags in product((False,True),repeat=len(candidates)):
                active=candidates[np.array(flags,dtype=bool)]
                projected=qd.copy()
                if active.size:
                    a=np.eye(2)[active]
                    minv_at=np.linalg.solve(mass,a.T)
                    impulse=-np.linalg.solve(a@minv_at,a@qd)
                    projected=qd+minv_at@impulse
                    if np.any(normals[active]*impulse < -1e-10):
                        continue
                if np.all(normals*projected>=-1e-10):
                    qd=projected
                    break
            else:
                raise RuntimeError('Contact impulse solve failed')
        result[[2,5]]=clipped*self.ratios
        result[[1,4]]=qd*self.ratios
        return result,[bool(v) for v in hit]
