"""Jacobian/virtual-work multibody dynamics; see docs/MOVING_BASE_ANTENNA_DYNAMICS.md.

Inertial vector derivatives are expressed in the instantaneous mount frame.
No finite differences or empirical disturbance coefficients enter the dynamics.
"""
from dataclasses import dataclass
from typing import Literal
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.core.validation import Parameters, array, symmetric
from marine_sat_sim.math.rotations import skew
from marine_sat_sim.math.transforms import rotation

Vec3 = tuple[float, float, float]
Tensor3 = tuple[Vec3, Vec3, Vec3]

def cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Three-vector cross product, avoiding general broadcasting overhead."""
    return np.array([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]])

class RigidBodyParameters(Parameters):
    """COM/inertia in child frame; origin and joint axis in parent frame.

    parent=-1 denotes the mount reference. Fixed bodies have joint_index=None.
    Coordinate multiplier permits ideal geared axisymmetric motor rotors.
    """
    name: str
    parent: int = Field(ge=-1)
    mass_kg: float = Field(gt=0)
    center_of_mass_m: Vec3
    inertia_com_kg_m2: Tensor3
    joint_origin_m: Vec3 = (0, 0, 0)
    joint_axis: Vec3 = (0, 0, 1)
    joint_index: Literal[0, 1] | None = None
    coordinate_multiplier: float = Field(default=1, gt=0)

    @model_validator(mode='after')
    def physical(self):
        """SPD inertia plus principal-moment triangle inequality."""
        inertia = symmetric(self.inertia_com_kg_m2, 3, True)
        moments = np.linalg.eigvalsh(inertia)
        if moments[-1] > moments[0]+moments[1]+1e-12:
            raise ValueError('Inertia violates rigid-body triangle inequality')
        if not np.isclose(np.linalg.norm(self.joint_axis), 1, atol=1e-12):
            raise ValueError('Joint axis must have unit length')
        return self

@dataclass(frozen=True)
class BaseMotion:
    """Mount inertial velocity/acceleration, angular rates, gravity; all in mount frame."""
    velocity: np.ndarray
    acceleration: np.ndarray
    omega: np.ndarray
    alpha: np.ndarray
    gravity: np.ndarray

    def __post_init__(self):
        for name in ('velocity','acceleration','omega','alpha','gravity'):
            value = array(getattr(self,name),(3,)).copy()
            value.setflags(write=False)
            object.__setattr__(self,name,value)

    @classmethod
    def fixed(cls, gravity=(0,0,9.80665)) -> 'BaseMotion':
        """Stationary mount, optionally gravity-free."""
        return cls(np.zeros(3),np.zeros(3),np.zeros(3),np.zeros(3),np.asarray(gravity,dtype=float))

def mount_motion(velocity_body: np.ndarray, omega_body: np.ndarray,
                 velocity_dot_body: np.ndarray, alpha_body: np.ndarray,
                 mount_position_body: np.ndarray, r_ned_body: np.ndarray,
                 r_body_mount: np.ndarray) -> BaseMotion:
    """a_CG in body = v_dot_body + omega x v; alpha_body=pqr_dot exactly.

    Body angular velocity's transport term omega x omega is zero.
    Mount is fixed to ship: a=a_CG+alpha x r+omega x (omega x r).
    """
    v,w,dv,alpha,r = [array(x,(3,)) for x in
                       (velocity_body,omega_body,velocity_dot_body,alpha_body,mount_position_body)]
    transform = rotation(r_body_mount).T
    acceleration = dv+cross(w,v)+cross(alpha,r)+cross(w,cross(w,r))
    return BaseMotion(transform@(v+cross(w,r)),transform@acceleration,
                      transform@w,transform@alpha,transform@rotation(r_ned_body).T@np.array([0,0,9.80665]))

@dataclass
class BodyKinematics:
    """COM and origin kinematics, Jacobians, world-oriented COM inertia."""
    orientation: np.ndarray
    origin: np.ndarray
    position: np.ndarray
    velocity_origin: np.ndarray
    acceleration_origin: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    omega: np.ndarray
    alpha: np.ndarray
    jv_origin: np.ndarray
    jv: np.ndarray
    jw: np.ndarray
    inertia: np.ndarray

class MovingBaseMechanism:
    """Topologically ordered rigid-body tree with two generalized coordinates."""
    def __init__(self, bodies: tuple[RigidBodyParameters, ...]):
        if not bodies or len({b.name for b in bodies}) != len(bodies):
            raise ValueError('Bodies must be nonempty with unique names')
        for index, body in enumerate(bodies):
            if body.parent >= index:
                raise ValueError('Parent must precede child')
            parent=body.parent
            while parent >= 0:
                if body.joint_index is not None and bodies[parent].joint_index==body.joint_index:
                    raise ValueError('Repeated coordinate along one branch not supported')
                parent=bodies[parent].parent
        self.bodies=bodies
        self._data=[(np.array(b.joint_origin_m),np.array(b.center_of_mass_m),np.array(b.joint_axis),
                     np.array(b.inertia_com_kg_m2),skew(b.joint_axis)) for b in bodies]
        self.mass_matrix(np.zeros(2))  # reject unsupported/degenerate joint geometry

    def kinematics(self, q: np.ndarray, qd: np.ndarray, base: BaseMotion,
                   qdd: np.ndarray | None = None) -> list[BodyKinematics]:
        """Analytic forward recursion of inertial derivatives and joint Jacobians."""
        q,qd = array(q,(2,)),array(qd,(2,))
        qdd=np.zeros(2) if qdd is None else array(qdd,(2,))
        states=[]
        for b,(offset,com,axis,inertia,s) in zip(self.bodies,self._data):
            if b.parent < 0:
                rp=np.eye(3); op=np.zeros(3); vp=base.velocity; ap=base.acceleration
                wp=base.omega; alp=base.alpha; jvp=np.zeros((3,2)); jwp=np.zeros((3,2))
            else:
                p=states[b.parent]
                rp,op,vp,ap,wp,alp,jvp,jwp=(p.orientation,p.origin,p.velocity_origin,p.acceleration_origin,
                                         p.omega,p.alpha,p.jv_origin,p.jw)
            delta=rp@offset
            origin=op+delta
            vo=vp+cross(wp,delta)
            ao=ap+cross(alp,delta)+cross(wp,cross(wp,delta))
            jvo=jvp-skew(delta)@jwp
            jw=jwp.copy()
            if b.joint_index is None:
                r=rp; w=wp; alpha=alp
            else:
                j=b.joint_index; scale=b.coordinate_multiplier
                angle=q[j]*scale
                r=rp@(np.eye(3)+np.sin(angle)*s+(1-np.cos(angle))*(s@s))
                direction=rp@axis*scale
                w=wp+direction*qd[j]
                alpha=alp+direction*qdd[j]+cross(wp,direction)*qd[j]
                jw[:,j]+=direction
            rc=r@com
            position=origin+rc
            velocity=vo+cross(w,rc)
            acceleration=ao+cross(alpha,rc)+cross(w,cross(w,rc))
            jv=jvo-skew(rc)@jw
            states.append(BodyKinematics(r,origin,position,vo,ao,velocity,acceleration,w,alpha,jvo,jv,jw,r@inertia@r.T))
        return states

    def terms(self, q: np.ndarray, qd: np.ndarray, base: BaseMotion) -> tuple[np.ndarray,np.ndarray,list[BodyKinematics]]:
        """Return M and bias h, where M qdd+h = applied joint torque."""
        states=self.kinematics(q,qd,base)
        mass=np.zeros((2,2)); bias=np.zeros(2)
        for b,k in zip(self.bodies,states):
            mass+=b.mass_kg*k.jv.T@k.jv+k.jw.T@k.inertia@k.jw
            bias+=k.jv.T@(b.mass_kg*(k.acceleration-base.gravity))
            bias+=k.jw.T@(k.inertia@k.alpha+cross(k.omega,k.inertia@k.omega))
        return mass,bias,states

    def mass_matrix(self,q: np.ndarray) -> np.ndarray:
        """Configuration-dependent SPD inertia, including any configured geared rotors."""
        mass,_,_=self.terms(q,np.zeros(2),BaseMotion.fixed((0,0,0)))
        return symmetric(mass,2,True)

    def components(self,q: np.ndarray,qd: np.ndarray,base: BaseMotion) -> dict[str,np.ndarray]:
        """Separate Cqd, resisting gravity g and signed RHS base disturbance."""
        m,h,states=self.terms(q,qd,base)
        _,c,_=self.terms(q,qd,BaseMotion.fixed((0,0,0)))
        g=-sum((k.jv.T@(b.mass_kg*base.gravity) for b,k in zip(self.bodies,states)),start=np.zeros(2))
        return dict(mass=m,coriolis=c,gravity=g,base_disturbance=-(h-c-g))

    def energy(self,q: np.ndarray,qd: np.ndarray,base: BaseMotion) -> tuple[float,float]:
        """Total rigid-body kinetic and gravitational potential energy at mount origin."""
        states=self.kinematics(q,qd,base)
        kinetic=sum(.5*b.mass_kg*(k.velocity@k.velocity)+.5*k.omega@k.inertia@k.omega
                    for b,k in zip(self.bodies,states))
        potential=-sum(b.mass_kg*base.gravity@k.position for b,k in zip(self.bodies,states))
        return float(kinetic),float(potential)

    def reaction(self,states: list[BodyKinematics],qdd: np.ndarray,base: BaseMotion,
                 external_force: np.ndarray,external_moment: np.ndarray) -> tuple[np.ndarray,np.ndarray]:
        """Assembly-on-mount wrench about mount, not yet applied to vessel.

        For states evaluated at qdd=0, accelerations gain J*qdd.
        Internal joint/motor torques cancel across the complete assembly.
        """
        force=array(external_force,(3,)).copy(); moment=array(external_moment,(3,)).copy()
        for b,k in zip(self.bodies,states):
            f=b.mass_kg*(k.acceleration+k.jv@qdd-base.gravity)
            n=k.inertia@(k.alpha+k.jw@qdd)+cross(k.omega,k.inertia@k.omega)
            force-=f; moment-=n+cross(k.position,f)
        return force,moment

    def point_load(self,states: list[BodyKinematics],body_index: int,point_local: np.ndarray,
                   force_mount: np.ndarray) -> tuple[np.ndarray,np.ndarray]:
        """Point force -> generalized torque and mount-origin moment by virtual work."""
        k=states[body_index]; r=k.orientation@array(point_local,(3,))
        j=k.jv_origin-skew(r)@k.jw
        force=array(force_mount,(3,))
        return j.T@force,cross(k.origin+r,force)
