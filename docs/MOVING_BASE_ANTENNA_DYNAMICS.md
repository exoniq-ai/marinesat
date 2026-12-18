# Moving-base antenna dynamics - Milestone 0.2

This document specifies the implemented rigid-body calculation. All fixture geometry
is synthetic; numerical verification is not experimental validation.

## 1. Audit of the preserved 0.1 conventions

- Stored shaft states are `[i_AZ, omega_motor_AZ, theta_motor_AZ, i_EL, omega_motor_EL, theta_motor_EL]`.
- Generalized coordinates are `q=[theta_motor_AZ/N_AZ, theta_motor_EL/N_EL]`; angles are unwrapped radians.
- `R_n_b=Rz(yaw) Ry(pitch) Rx(roll)` and `R_p_a=Rz(AZ) Ry(EL)` are preserved.
- AZ is right-handed about pedestal +z (down). EL is right-handed about post-AZ +y, lifting +x boresight toward -z.
- `R_b_p` is the fixed mount orientation. The fixture uses identity.
- `r_b_mount=[0,0,-5] m`, measured from the ship CG/body origin, places the mount five metres above the CG.
- Ship `nu=[u,v,w,p,q,r]` is expressed in body coordinates. True angular acceleration is `nu_dot[3:6]` from the vessel RHS, not a differentiated sensor record.
- Old load inertias 0.8 and 0.6 kg m² describe scalar load-axis inertias, not complete 3D COM tensors. They remain in v0.1; v0.2 obtains inertia from geometry.
- Reduction is `omega_motor=N omega_joint`, `theta_motor=N q`; positive generalized drive is `N Kt i` for the supported lossless dynamic gearbox.

## 2. Rigid-body tree and parameter definitions

`RigidBodyParameters` stores name, parent index, mass, COM, COM inertia tensor,
parent-frame joint origin and unit axis, joint coordinate index, and optional
coordinate multiplier. Parameters are immutable and carry provenance. The inertia
tensor must be SPD and satisfy principal-moment triangle inequalities. Parent
indices precede children. The current tree supports fixed bodies and revolute
joints driven by either of the two coordinates; another joint count would require
generalizing the array dimensions.

The default tree is mount -> azimuth -> elevation -> dish, plus an AZ rotor on
the mount and an EL rotor on the azimuth body. Rotors use coordinate multiplier
N=10. Their spin inertia equals the existing motor J=0.002 kg m²; transverse
inertias are explicitly synthetic. No extra `J_motor*N²` is added on top.

Masses are 0.5, 2, 1, 4, 0.1 and 0.1 kg respectively. Elevation origin is
`[0,0,-0.15] m` in the AZ frame. Dish COM is `[0.04,0.015,0] m` in the dish
frame. All full tensors and origins are saved in metadata, not inferred from
the old scalar inertias. `balanced=True` sets the elevation origin and payload
COMs on intersecting axes; the gravity calculation itself remains enabled.

## 3. Mount motion and frame transport

All following vectors are inertial velocities/accelerations expressed in the
instantaneous mount frame. They are not component derivatives in a rotating frame.
For body-origin velocity v and body angular velocity omega:

`a_CG_b = v_dot_b + omega_b cross v_b`

`alpha_b = omega_dot_b`, because the transport term `omega_b cross omega_b` is zero.

`v_mount_b = v_b + omega_b cross r_b_mount`

`a_mount_b = a_CG_b + alpha_b cross r_b_mount + omega_b cross (omega_b cross r_b_mount)`.

Apply `R_b_p.T` to these vectors and to omega/alpha. Gravity is
`g_p=R_b_p.T R_n_b.T [0,0,9.80665]`. Every RK4 stage obtains all of these from
the same true vessel state and RHS. Surge, sway and heave acceleration are
included through a_CG; no translation term is silently dropped.

## 4. Analytic forward kinematics

For a child joint origin offset d=R_parent*origin, first compute

`p_origin = p_parent + d`

`v_origin = v_parent + omega_parent cross d`

`a_origin = a_parent + alpha_parent cross d + omega_parent cross (omega_parent cross d)`.

For a revolute joint of unit parent-frame axis a and multiplier s:

`R_child = R_parent Exp(S(a)*s*q_j)`

`h = R_parent a s`

`omega_child = omega_parent + h qdot_j`

`alpha_child = alpha_parent + h qddot_j + omega_parent cross h qdot_j`.

For fixed bodies use the parent orientation/angular motion. With COM offset c=R_child*c_local:

`p_COM=p_origin+c`

`v_COM=v_origin+omega_child cross c`

`a_COM=a_origin+alpha_child cross c+omega_child cross (omega_child cross c)`.

This analytic recursion includes moving-base Coriolis, centrifugal, angular-rate
and angular-acceleration effects. There are no numerical derivatives of recorded
motion or empirical acceleration-to-torque gains.

## 5. Jacobians, kinetic and potential energy

Jacobians map joint rates into inertial velocity contributions:

`Jv_origin = Jv_parent - S(d) Jw_parent`

`Jw_child = Jw_parent + h e_j.T`

`Jv_COM = Jv_origin - S(c) Jw_child`.

The base velocity is also present in v_COM and omega; it is not included as an
extra joint degree of freedom. COM inertia in mount coordinates is `I=R I_COM R.T`.

`T = 0.5 sum_i (m_i v_i.T v_i + omega_i.T I_i omega_i)`

`V = -sum_i m_i g_p.T p_i` (relative to the mount potential reference).

For fixed base, `T=0.5 qdot.T M(q) qdot` and

`M(q)=sum_i (m_i Jv_i.T Jv_i + Jw_i.T I_i Jw_i)`.

Neither diagonal structure nor constant AZ inertia is assumed. The fixture has
configuration-dependent AZ inertia and generally nonzero off-diagonal coupling.

## 6. Dynamics by Newton-Euler virtual work

Lagrange's equations for `L=T-V` are equivalent to projecting COM Newton-Euler
wrenches by the above velocity Jacobians (references below):

`tau_required = sum_i [Jv_i.T m_i(a_i-g_p) + Jw_i.T (I_i alpha_i + omega_i cross I_i omega_i)]`.

The acceleration recursion is affine in qdd. Evaluating it with qdd=0 gives h;
the remaining acceleration coefficients give M exactly:

`M(q) qdd + h(q,qdot,base,g) + f(qdot) = tau_drive + tau_wind`.

For logging define:

- `c=C(q,qdot)qdot = h(q,qdot,fixed_base,gravity=0)`;
- `g_resisting = -sum Jv.T m g_p`;
- `tau_base = -(h-c-g_resisting)`.

Thus the requested form is `M qdd + c + g_resisting + f = tau_drive + tau_wind + tau_base`.
Only the unique velocity-product vector Cqdot is implemented; constructing an
arbitrary nonunique C matrix is unnecessary. Tests check `qdot.T c = 0.5 qdot.T Mdot qdot`.
CSV gravity columns use the **applied RHS sign**, `-g_resisting`, explicitly.

## 7. Wind force and reaction port

The scalar Cd*A approximation remains synthetic. The force application point is
now dish-fixed: `p_force=p_dish_origin+R_dish*r_local`. Relative wind includes
mount velocity, base angular velocity and joint motion at this point.

`F=0.5 rho Cd A |v_air-v_point| (v_air-v_point)`

`tau_wind=Jv_point.T F`.

In a static geometry doubling wind speed quadruples force/torque. During motion,
relative airspeed rather than absolute configured wind speed controls the load.

Assembly-on-mount reaction is obtained by total momentum balance after solving qdd:

`F_reaction=F_external - sum m_i(a_i-g_p)`

`N_reaction=N_external - sum [I_i alpha_i+omega_i cross I_i omega_i+p_i cross m_i(a_i-g_p)]`.

The logged body-frame CG moment is `R_b_p N_reaction + r_b_mount cross (R_b_p F_reaction)`.
Internal motor/joint actions cancel across the complete assembly. The mount body's
weight is included. These loads are **logged but not fed to the vessel**;
metadata states `coupling_mode=one_way_coupling` and `reaction_coupling=logged_not_fed_to_vessel`.
Contact-impulse peak reactions are not resolved as finite forces.

## 8. Motor/gear mapping and limit policies

Motor electrical equations remain

`L di/dt = V_applied - R i - Ke N qdot`, `tau_electromagnetic=Kt i`.

Ideal virtual work gives `tau_drive=N Kt i`. Geared rotor bodies already supply
their complete inertial and gyroscopic terms. Mechanical dissipation is
`f_j=(B_load+B_motor N²)qdot_j + Tc tanh(qdot_j/omega_transition)`.
Current is a dynamic state; no disturbance is converted directly into current.
The joint-required torque columns include rotor generalized inertia and are the
required **generalized drive**, not an independently measured gearbox-output torque.

The coupled implementation currently accepts eta=1 only. v0.1's standalone
gearbox still supports explicitly selected motoring/backdriving efficiency. A
lossy coupled gearbox requires a separate bidirectional transmission loss model;
using eta to multiply current or only one inertia term is not permitted.

Optional current limiting modifies the voltage command so that
`(-Imax-i)/tau <= di/dt <= (Imax-i)/tau`, using the electrical equation.
This gives an inward continuous derivative barrier; neither current state nor
CSV is clipped. The speed governor narrows the requested voltage near its limit
and requests braking above it. The bus still saturates at +/-24 V. These policies
have finite control authority: external forcing/back-EMF can exceed achievable
limits, especially speed, and no kinematic speed clamp is claimed. Policies may
be disabled. All gains, thresholds and provenance are recorded.

No base feed-forward or PID retuning is introduced. The existing controller
interface remains an actuator-command interface suitable for a future optional
feed-forward contribution.

## 9. Mechanical contact and energy evidence

Joint stops solve the two-coordinate unilateral acceleration condition and project
impact velocities in the M metric, not separately by scalar clipping. The projection
cannot increase kinetic energy. Contact time remains resolved only to a base step.

Conservative energy tests use fixed base, no applied joint drive, no friction/wind,
gravity active, and disconnected electrical circuits. With connected zero-voltage
resistive motors, back-EMF produces dissipation; mechanical energy conservation
would then be the wrong assertion.

For powered fixed-base tests include magnetic storage `E_L=0.5 sum L i²`:

`Delta(T+V+E_L)=integral(V_applied*i - R*i² - f.T*qdot)dt`.

Also check `Delta(T+V)=integral(tau_drive.T*qdot-f.T*qdot)dt`.
Moving-base mechanical energy need not be conserved because the prescribed base
does work; reported moving-base energy is diagnostic, not a conservation assertion.

## 10. References and limitations

Observed fixture behavior: over 60 s the mean applied EL gravity torque is
-1.07292 Nm and mean wind torque is +1.19960 Nm. Their opposition explains much
of the lower EL current relative to the gravity-free v0.1 baseline. This is a
geometry-dependent load cancellation, not controller improvement. The separate
10 s inertial ON/OFF experiment preserves target demands exactly and yields
AZ/EL current waveform RMS differences of 0.0277566/0.0310358 A. It isolates base
inertial terms more closely than the broad v0.1/v0.2 comparison.

- Kevin M. Lynch and Frank C. Park, *Modern Robotics*, Cambridge University Press,
  2017, Chapter 8: [Lagrange and Newton-Euler dynamics](https://modernrobotics.northwestern.edu/chapters/chapter8/)
  and [inverse dynamics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-3-newton-euler-inverse-dynamics/).
- Russ Tedrake, *Underactuated Robotics*, [Multi-Body Dynamics](https://underactuated.mit.edu/multibody.html):
  manipulator equations and energy-based formulation.

The recursion and projections above are this implementation's derivation in the
existing MarineSat frames. No third-party robot parameter set was adopted.

Limitations: synthetic body/rotor/COM geometry; one-way vessel coupling; two joint
coordinates; rigid lossless transmission; smoothed Coulomb friction without stiction;
point isotropic wind rather than a pressure field; finite-step contact impulses;
soft speed governor with bounded bus authority; ideal heading/geodetic aiding;
no added vessel hydrodynamic identification or JONSWAP force conversion. The ON/OFF
comparison is a diagnostic inertial-term ablation while preserving ship/pointing
demands; it is not a separate physically stationary ship case.
