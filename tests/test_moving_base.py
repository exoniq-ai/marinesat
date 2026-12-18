"""Independent known cases for moving-base multibody dynamics (no empirical loads)."""
import numpy as np
import pytest
from marine_sat_sim.antenna.moving_base import MovingBaseMechanism,RigidBodyParameters,BaseMotion,mount_motion
from marine_sat_sim.scenarios.moving_base_demo import synthetic_bodies,MovingBaseDemo
from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.math.rotations import Rx,Ry,Rz
from marine_sat_sim.core.solver import rk4
from marine_sat_sim.motors.dc_motor import DCMotor,MotorParameters
from marine_sat_sim.motors.limits import LimitParameters,CurrentSpeedLimiter

def body(name,parent,inertia,joint=None,com=(0,0,0),mass=1,axis=(0,0,1),scale=1):
    return RigidBodyParameters(name=name,parent=parent,mass_kg=mass,center_of_mass_m=com,
        inertia_com_kg_m2=np.diag(inertia).tolist(),joint_index=joint,joint_axis=axis,coordinate_multiplier=scale)

def simple_mechanism():
    return MovingBaseMechanism((body('az',-1,(.1,.1,.2),0),
                               body('el',0,(.6,.6,.6),1,axis=(0,1,0))))

def test_fixed_base_regression_exact_v01():
    # Load inertia .8/.6 plus explicit rotors .2/.2 reflected; EL transverse .001
    # is subtracted from synthetic AZ body to match the v0.1 scalars exactly.
    mech=MovingBaseMechanism((body('az',-1,(.1,.1,.199),0),body('el',0,(.6,.6,.6),1,axis=(0,1,0)),
        body('az_rotor',-1,(.001,.001,.002),0,scale=10),
        body('el_rotor',0,(.001,.002,.001),1,axis=(0,1,0),scale=10)))
    old=SyntheticIntegrationDemo()
    plant=CoupledAntennaPlant(mech,tuple(a.motor for a in old.axes),tuple(a.gearbox for a in old.axes),tuple(a.parameters for a in old.axes))
    state=np.array([.3,1.,3.,-.2,-.8,6.])
    coupled=plant.solve(state,np.array([2.,-3.]),BaseMotion.fixed())['derivative']
    separate=np.r_[old.axes[0].derivatives(0,state[:3],2),old.axes[1].derivatives(0,state[3:],-3)]
    np.testing.assert_allclose(coupled,separate,atol=1e-12)

@pytest.mark.parametrize('axis',[0,1,2])
def test_pure_base_angular_acceleration(axis):
    mech=MovingBaseMechanism(synthetic_bodies())
    alpha=np.eye(3)[axis]*.2
    base=BaseMotion(np.zeros(3),np.zeros(3),np.zeros(3),alpha,np.zeros(3))
    disturbance=mech.components(np.array([.3,.4]),np.zeros(2),base)['base_disturbance']
    assert np.linalg.norm(disturbance)>1e-3

def test_yaw_and_pitch_known_inertia_signs():
    mech=simple_mechanism(); q=np.zeros(2)
    yaw=BaseMotion(np.zeros(3),np.zeros(3),np.zeros(3),np.array([0,0,.2]),np.zeros(3))
    pitch=BaseMotion(np.zeros(3),np.zeros(3),np.zeros(3),np.array([0,.2,0]),np.zeros(3))
    np.testing.assert_allclose(mech.components(q,q,yaw)['base_disturbance'],[-.8*.2,0],atol=1e-14)
    np.testing.assert_allclose(mech.components(q,q,pitch)['base_disturbance'],[0,-.6*.2],atol=1e-14)

def test_mount_offset_and_transport_acceleration():
    zero=np.zeros(3); w=np.array([.3,0,0]); alpha=np.array([.2,0,0]); v=np.array([0,2.,0])
    a=mount_motion(v,w,zero,alpha,zero,np.eye(3),np.eye(3))
    b=mount_motion(v,w,zero,alpha,np.array([0,0,-5]),np.eye(3),np.eye(3))
    np.testing.assert_allclose(a.acceleration,[0,0,.6])
    np.testing.assert_allclose(b.acceleration-a.acceleration,[0,1,.45])

def test_analytical_gravity_and_translation():
    mech=MovingBaseMechanism((body('az',-1,(.1,.1,.2),0),
        body('payload',0,(.2,.2,.2),1,com=(.3,0,0),mass=2,axis=(0,1,0))))
    el=.4; q=np.array([.2,el]); z=np.zeros(2)
    parts=mech.components(q,z,BaseMotion.fixed())
    # V=mg*l*sin(el); g_el = +mg*l*cos(el) resists positive elevation.
    assert parts['gravity'][1]==pytest.approx(2*9.80665*.3*np.cos(el))
    up=BaseMotion(np.zeros(3),np.array([0,0,-1.]),np.zeros(3),np.zeros(3),np.zeros(3))
    assert mech.components(q,z,up)['base_disturbance'][1]==pytest.approx(-2*.3*np.cos(el))
    balanced=MovingBaseMechanism(synthetic_bodies(True))
    np.testing.assert_allclose(balanced.components(q,z,BaseMotion.fixed([2,3,8]))['gravity'],0,atol=1e-14)

def test_configuration_inertia_centrifugal_and_off_diagonal():
    mech=MovingBaseMechanism(synthetic_bodies())
    assert abs(mech.mass_matrix(np.array([0,0]))[0,0]-mech.mass_matrix(np.array([0,1.]))[0,0])>.1
    q=np.array([.2,.5]); qd=np.array([1.3,0])
    eps=1e-5
    derivative=(mech.mass_matrix(q+[0,eps])[0,0]-mech.mass_matrix(q-[0,eps])[0,0])/(2*eps)
    c=mech.components(q,qd,BaseMotion.fixed((0,0,0)))['coriolis']
    assert c[1]==pytest.approx(-.5*derivative*qd[0]**2,abs=1e-9)
    assert abs(mech.mass_matrix(q)[0,1])>1e-5

def test_wind_scaling_and_orientation():
    demo=MovingBaseDemo(); y=demo.initial_state.copy(); q,qd,_=demo.plant.coordinates(y[12:])
    kin=demo.mechanism.kinematics(q,qd,BaseMotion.fixed())
    first=demo.wind_load(0,y,kin)[0]
    demo.wind=demo.wind.model_copy(update={'speed_mps':12})
    second=demo.wind_load(0,y,kin)[0]
    np.testing.assert_allclose(second,4*first,atol=1e-12)

def test_frame_covariance_and_virtual_work():
    mech=MovingBaseMechanism(synthetic_bodies()); q=np.array([.4,.6]); qd=np.array([.2,-.3])
    base=BaseMotion(np.array([1,2,3]),np.array([.3,-.2,.1]),np.array([.1,.2,-.1]),np.array([.2,.1,.1]),np.array([0,0,9.80665]))
    kin=mech.kinematics(q,qd,base)
    # Rotate every vector and tensor in the assembled virtual-work sums.
    r=Rx(.8)@Ry(-.3)
    m=np.zeros((2,2)); h=np.zeros(2); kinetic=0
    for b,k in zip(mech.bodies,kin):
        jv,jw=r@k.jv,r@k.jw; inertia=r@k.inertia@r.T
        m+=b.mass_kg*jv.T@jv+jw.T@inertia@jw
        h+=jv.T@(b.mass_kg*(r@(k.acceleration-base.gravity)))+jw.T@(inertia@(r@k.alpha)+np.cross(r@k.omega,inertia@(r@k.omega)))
        kinetic+=.5*b.mass_kg*np.linalg.norm(r@k.velocity)**2+.5*(r@k.omega)@inertia@(r@k.omega)
    expected_m,expected_h,_=mech.terms(q,qd,base)
    np.testing.assert_allclose(m,expected_m,atol=1e-12); np.testing.assert_allclose(h,expected_h,atol=1e-12)
    assert kinetic==pytest.approx(mech.energy(q,qd,base)[0])

def test_reaction_static_weight():
    mech=MovingBaseMechanism(synthetic_bodies()); base=BaseMotion.fixed()
    kin=mech.kinematics(np.array([0,.4]),np.zeros(2),base)
    force,moment=mech.reaction(kin,np.zeros(2),base,np.zeros(3),np.zeros(3))
    np.testing.assert_allclose(force,[0,0,sum(b.mass_kg for b in mech.bodies)*9.80665])
    expected=sum((np.cross(k.position,b.mass_kg*base.gravity) for b,k in zip(mech.bodies,kin)),start=np.zeros(3))
    np.testing.assert_allclose(moment,expected)

def test_conservative_energy():
    mech=MovingBaseMechanism(synthetic_bodies()); base=BaseMotion.fixed(); y=np.array([.3,.6,.4,-.2])
    def rhs(t,state):
        m,h,_=mech.terms(state[:2],state[2:],base)
        return np.r_[state[2:],np.linalg.solve(m,-h)]
    initial=sum(mech.energy(y[:2],y[2:],base)); drift=[]
    for k in range(1000):
        y=rk4(rhs,k*.001,y,.001)
        drift.append(abs(sum(mech.energy(y[:2],y[2:],base))-initial))
    assert max(drift)<1e-8

def test_current_limiter_state_not_output_clip():
    old=SyntheticIntegrationDemo().axes[0].motor
    old.limiter=CurrentSpeedLimiter(LimitParameters(current_limit_A=.5,speed_limit_rad_s=None),old.parameters)
    state=np.zeros(3)
    for k in range(400):
        state=rk4(lambda t,y:old.derivatives(t,y,24,locked_rotor=True),k*.001,state,.001)
        assert state[0]<=.5+1e-12
    assert state[0]==pytest.approx(.5,abs=1e-10)
    assert old.outputs(state,24)['voltage_V']==pytest.approx(1,abs=1e-9)
    old.limiter=CurrentSpeedLimiter(LimitParameters(enabled=False),old.parameters)
    assert old.applied_voltage(24,state)==24

def test_speed_governor_and_invalid_parameters():
    m=SyntheticIntegrationDemo().axes[0].motor
    limiter=CurrentSpeedLimiter(LimitParameters(speed_limit_rad_s=2,current_limit_A=None),m.parameters)
    value,_,active=limiter.evaluate(24,0,3)
    assert active and value<m.parameters.ke_V_s_rad*3
    with pytest.raises(ValueError): LimitParameters(current_limit_A=0)
    with pytest.raises(ValueError): body('bad',-1,(1,1,3),0)
    with pytest.raises(ValueError): MovingBaseMechanism((body('bad',0,(1,1,1),0),))

def test_motor_active_energy_balance():
    demo=MovingBaseDemo(limits_enabled=False)
    base=BaseMotion.fixed(); plant=demo.plant
    y=demo.initial_state[12:].copy(); y[[1,4]]=[.2,-.1]; y[[0,3]]=[.1,.2]
    # Pointwise balance independently differentiated energy along the solved RHS.
    s=plant.solve(y,np.array([2.,3.]),base)
    def energy(state):
        q,qd,i=plant.coordinates(state)
        return sum(demo.mechanism.energy(q,qd,base))+.5*sum(m.parameters.inductance_H*x*x for m,x in zip(plant.motors,i))
    eps=1e-6
    derivative=(energy(y+eps*s['derivative'])-energy(y-eps*s['derivative']))/(2*eps)
    q,qd,i=plant.coordinates(y)
    expected=s['voltage']@i-sum(m.parameters.resistance_ohm*x*x for m,x in zip(plant.motors,i))-plant.friction(qd)@qd
    assert derivative==pytest.approx(expected,abs=2e-8)

def test_coupled_stop_projection_energy():
    demo=MovingBaseDemo(); y=demo.initial_state[12:].copy()
    y[[2,5]]=[np.pi*10+.01,.4*10]; y[[1,4]]=[2.,-1.]
    q,qd,_=demo.plant.coordinates(y); mass=demo.mechanism.mass_matrix(np.clip(q,demo.plant.lower,demo.plant.upper))
    result,hits=demo.plant.project(y); q2,v2,_=demo.plant.coordinates(result)
    assert hits[0] and q2[0]<=np.pi and v2[0]<=1e-10
    assert v2@mass@v2<=qd@mass@qd+1e-12

def test_same_demand_base_on_off_current_response():
    """Two identical constant joint demands; only prescribed base inertia differs."""
    from marine_sat_sim.control.pid import PID,PIDParameters
    records=[]
    for moving in (False,True):
        demo=MovingBaseDemo(limits_enabled=False)
        y=np.array([0,0,3.,0,0,5.],dtype=float)
        controllers=[PID(PIDParameters(kp=60,ki=12,kd=12,sample_time_s=.01,lower=-24,upper=24)) for _ in range(2)]
        currents=[]; command=np.zeros(2)
        def rhs(t,state):
            w=np.array([0,.1*np.cos(2*t),0]) if moving else np.zeros(3)
            a=np.array([0,-.2*np.sin(2*t),0]) if moving else np.zeros(3)
            base=BaseMotion(np.zeros(3),np.zeros(3),w,a,np.zeros(3))
            return demo.plant.solve(state,command,base)['derivative']
        for k in range(500):
            if k%5==0:
                q,_,_=demo.plant.coordinates(y)
                command=np.array([p.update(target,measured) for p,target,measured in zip(controllers,[.3,.5],q)])
            y=rk4(rhs,k*.002,y,.002)
            currents.append(y[[0,3]].copy())
        records.append(np.array(currents))
    assert np.max(np.abs(records[1]-records[0]))>1e-3

def test_joint_bias_power_identity():
    """Mdot-2C identity checked via independent finite differences of kinetic energy."""
    mech=MovingBaseMechanism(synthetic_bodies()); q=np.array([.4,.6]); qd=np.array([.7,-.5])
    eps=1e-6
    mdot=(mech.mass_matrix(q+eps*qd)-mech.mass_matrix(q-eps*qd))/(2*eps)
    c=mech.components(q,qd,BaseMotion.fixed((0,0,0)))['coriolis']
    assert qd@c==pytest.approx(.5*qd@mdot@qd,abs=1e-10)
