# Mathematical Model Specification

## Milestone 0.3 addition

The new scenario replaces the old constant-coefficient vessel RHS with
`(M+A_inf) xi_ddot + integral K xi_dot + C xi = F_exc`, with
`K=(2/pi) integral B(w) cos(wt) dw` and complex component excitation from the same
JONSWAP phases. FD impedance is `C-w_e²(M+A)+i w_e B`. No old synthetic harmonic
vessel load or old nonlinear vessel Coriolis term is added a second time.
Full derivation, frequency/frame conventions, numerical endpoints and the exact
synthetic exponential-kernel pair are in [HYDRODYNAMIC_SEAKEEPING.md](HYDRODYNAMIC_SEAKEEPING.md).
This is small-motion linear seakeeping; it does not add missing hull data.

## Milestone 0.2 extension

The preserved 0.1 model below remains a baseline. The new `moving_base_demo` uses
the full derivation in [MOVING_BASE_ANTENNA_DYNAMICS.md](MOVING_BASE_ANTENNA_DYNAMICS.md).
For each rigid body it computes COM linear/angular velocities and accelerations
from true vessel RHS values and joint Jacobians. Inertia is
`M=sum(m Jv.T Jv + Jw.T I Jw)`. Bias follows Newton-Euler virtual work at qdd=0.
This adds configuration-dependent AZ/EL coupling, translational/angular moving-base
loads, geometric gravity and orientation-dependent wind application. Current still
integrates `L di/dt=V-Ri-Ke N qdot`.

Motor rotors are explicit geared bodies; scalar rotor inertia is not added twice.
The coupled mechanism accepts lossless gears only. Optional voltage governors
bound current derivatives and reduce drive near speed limits, subject to bus
authority. Reaction wrench is computed but not returned to the vessel. These are
implemented synthetic mechanics, not experimentally validated parameters.

This is the model contract and implementation record for Milestone 0.1. Equations marked **deferred** must not be represented by fabricated coefficients. The implementation details below supersede initial planning alternatives.

## Implemented 0.1 equations and boundaries

- Rotations: active `Rz Ry Rx`, body/NED transforms, quaternion-to-rotation seam; Euler integration rejects `abs(cos(pitch)) < 1e-6`.
- Vessel: constant full `M_RB + M_A`; momentum `h=M nu`, `C=[[0,-S(h_linear)],[-S(h_linear),-S(h_angular)]]`. This is skew-symmetric. Current is zero; nonzero-current dynamics remain deferred.
- Restoring: `U=0.5 delta_eta.T K delta_eta`, `g_body=J.T K delta_eta`; consequently `nu.T g = dU/dt`. This is a small-pose synthetic potential, not hull-derived hydrostatics. Damping is a full constant positive-semidefinite matrix.
- JONSWAP: midpoint frequency bins, `m0=sum(S_i Delta_omega_i)`, amplitudes `sqrt(2 S_i Delta_omega_i)`. Spectrum and realization use identical quadrature. Deep-water spatial phase is `omega t - (omega²/g) distance + phase`. Hs normalization is over the finite configured band; finite-record Hs is recorded separately. Unidirectional propagation only; spreading and PM implementation deferred.
- Synthetic excitation: six independent harmonics in body forces/moments, configured without reading JONSWAP outputs. This is a test wrench, not a hydrodynamic model.
- Wind: lumped isotropic drag `F=0.5 rho Cd A |v_rel| v_rel`; `v_rel=v_air-v_origin-omega cross r`; moment `r cross F`. Separate vessel/radome objects. Direction means toward; directional aerodynamic coefficients remain missing.
- Coupled axis: `J_eq=J_motor+J_axis/N²`, `omega_load=omega_motor/N`; `J_eq omega_dot=Kt i-B_motor omega-(B_axis omega/N+friction+T_external)/N`. Electrical state integrates concurrently. This coupled model requires gear efficiency exactly one.
- Standalone gearbox: motoring `T_out=eta N T_in`; backdriving `T_out=N T_in/eta` when torque variables denote transmitted opposing shaft torques. Backdrive mode must be explicit. Zero efficiency is rejected because backdriving is undefined.
- Coulomb approximation: `T_c tanh(omega_load/omega_transition)`; dissipative but not true stiction. Hard stops project overshoot and remove outward speed. Contact timing is base-step accurate; current continues integrating at a blocked shaft.
- PID: derivative on measurement with first-order filtering; conditional integration freezes integral when saturation/error push in the same direction. Output is held voltage. Bounded demo uses unwrapped mechanical angles; optional angular wrapping exists.
- DC motor: SI `Kt=Ke` is enforced for energy reciprocity. Shaft electromagnetic power precedes friction/gear losses. DriveLimiter voltage-policy protocol exists; active current/speed limiting is not enabled.
- IMU: `f_body=a_inertial_body-R_n_b.T [0,0,g]`. At body origin `a_inertial_body=nu_dot_linear+omega cross v_body`. Noise SD is per sample. Roll/pitch derive from accelerometer tilt and gyro prediction. Ideal heading and geodetic aiding are explicit simplifications.
- GEO: WGS84 ECEF ground position plus local NED displacement and mount lever arm; fixed local tangent horizon approximation. Pointing uses truth; guidance uses measured tilt.

Axes omit base angular-acceleration torque, cross-axis inertia coupling, imbalance/gravity load, and reaction forces on the vessel. Balanced axes and one-way kinematic base motion are the declared approximation. These omissions prevent high-fidelity physical validation.

## 1. Vessel kinematics and dynamics

The baseline nonlinear model is

`eta_dot = J(eta) nu`

`M nu_dot + C(nu_r) nu_r + D(nu_r) nu_r + g(eta) = tau_prop + tau_wave + tau_wind + tau_external`.

Here `M = M_RB + M_A`; `nu_r` is velocity relative to an irrotational current. Current implementation must follow the full selected formulation consistently, including current acceleration terms when the current is time/spatially varying. It must not both alter relative velocity and add an equivalent drag force twice.

Required matrix properties and checks:

- `M_RB` and physically valid `M` are symmetric positive definite.
- Coriolis construction preserves the expected skew-symmetry/energy property.
- Hydrostatic restoring is zero at the declared equilibrium pose.
- Damping dissipates rather than creates energy in its validity region.

Milestone 0.1 may use diagonal added mass and linear/quadratic damping, but the schema stores full 6x6 matrices and reference-point metadata. Products of inertia and center offsets are not discarded.

## 2. Hydrostatics

Weight and buoyancy are applied at configured centers of gravity and buoyancy. A small-angle restoring approximation may use metacentric parameters for roll/pitch only within a documented angle range. Large-angle hydrostatics require hull geometry or restoring curves and are **deferred**.

Displacement terminology must be unambiguous: use `displaced_volume_m3` for volume and `displacement_mass_kg` for mass. Consistency with density and vessel mass is validated.

## 3. Wave spectra and realization

The one-sided angular-frequency spectrum has units `m^2 s/rad`. A JONSWAP shape is

`S(omega) = alpha g^2 omega^-5 exp[-5/4 (omega_p/omega)^4] gamma^r`

with

`r = exp[-(omega - omega_p)^2 / (2 sigma^2 omega_p^2)]`,

`sigma = 0.07` below the peak and `0.09` above it, unless configured from a cited convention. The initial `Hs, Tp, gamma` interface shall numerically normalize the spectrum so that

`m0 = integral S(omega) d omega = Hs^2 / 16`.

This avoids silently mixing empirical `alpha` parameterizations. `omega_p = 2 pi / Tp`. The PM model is the declared fully developed-sea limit/convention, not merely “JONSWAP with any arbitrary gamma.”

A deterministic discrete realization uses independent seeded phases:

`zeta(t) = sum sqrt(2 S(omega_k) Delta_omega_k) cos(omega_k t + phase_k)`.

Directional spreading must integrate to one over direction. Frequency bounds, resolution, seed, ramp/transient treatment, and finite-record achieved `Hs` are logged.

### Wave loads

Surface elevation cannot be multiplied by an invented six-vector. A physical linear load model needs complex excitation transfer functions `H_tau(omega, beta)`:

`tau_wave(t) = Re sum H_tau(omega_k, beta_k) A_k exp(i(omega_k t + phase_k))`.

These coefficients normally come from potential-flow analysis, model tests, or identification. Until supplied, Milestone 0.1 may validate the spectrum independently and either:

- run vessel equilibrium with `tau_wave = 0`, or
- use an explicitly named synthetic test transfer function solely for software integration tests.

The latter is not a vessel prediction. RAO motion data must not be confused with force excitation coefficients. Cummins radiation-memory dynamics are deferred behind a load-model interface.

## 4. Wind

For each resolved direction/load component, use relative air velocity. A scalar drag magnitude is

`F = 0.5 rho_air C_D A_ref |V_rel|^2`.

The six-axis generalized load needs signed aerodynamic coefficient functions, projected areas, and centers of pressure:

`tau_wind = 0.5 rho_air |V_rel|^2 [C_X A_X, C_Y A_Y, C_Z A_Z, C_K A_K L, C_M A_M L, C_N A_N L]^T`.

A single `Cd*A` can support a deliberately one-directional test but not a general vessel/radome load. Gust is an additive deterministic or seeded stochastic component. Kaimal/von Karman turbulence is deferred.

## 5. Antenna axis, motor, and transmission

For an antenna/load axis,

`J_load theta_ddot + B_load theta_dot + tau_friction + tau_gravity + tau_wind + tau_external = tau_gear_out`.

For a brushed DC motor,

`L di/dt = v_applied - R i - K_e omega_m`

`J_m domega_m/dt = K_t i - B_m omega_m - tau_reaction_m`

`tau_m = K_t i`.

Reported power is `P_e = v_applied i` and `P_m = tau_m omega_m`; losses and signs must be tested. Locked-rotor steady current is `v/R` only when back-EMF is zero and no current limit/drive drop modifies the circuit.

For a rigid ideal gearbox with reduction `N = omega_m / theta_dot`, efficiency and direction-dependent loss need an explicit convention. A safe initial strategy is to reflect load inertia and torque to one coordinate and integrate one mechanical speed, avoiding duplicate inertia states. Backlash and shaft compliance require separate coordinates and are deferred.

Drive voltage and current limits are part of the plant. The PID outputs a voltage command (or a documented cascaded-loop command), never an angle assignment.

## 6. PID control

For error `e`, the conceptual continuous controller is

`u = Kp e + Ki integral(e dt) + Kd d(e)/dt`.

The implementation must specify discrete form, sample time, derivative-on-measurement or derivative-on-error, derivative filtering, angular error wrapping, output saturation, and anti-windup. Initialization must be bumpless where practical. A cascaded position/velocity topology is a future-compatible option and must be chosen before tuning.

## 7. Sensors

Truth is sampled first; imperfections are then applied in a fixed, documented order. A generic measurement may be represented as

`y_k = Q(sat((I + S) R_misalign x(t_k - delay) + b_k + n_k))`,

where `Q` is quantization. Bias evolution may include deterministic drift and random walk, with noise parameters defined per sample or per square-root hertz, never ambiguously. Dropout returns validity/status metadata rather than a plausible numeric sample.

Encoder quantization step is derived from counts per revolution and any quadrature convention. IMU gyro and accelerometer include frame/location metadata; accelerometer truth is specific force, not simply translational acceleration. Lever-arm rotational acceleration must be supported later.

## 8. GEO geometry and pointing

GEO line-of-sight uses the ECEF/NED chain in `COORDINATE_SYSTEMS.md`. The satellite provider declares longitude, orbital radius, and Earth model. The initial stationary-GEO approximation neglects station keeping and light time; these are documented limitations.

With unit boresight and satellite vectors in a common frame,

`theta = acos(clip(u_ant dot u_sat, -1, 1))`.

For sampled values `theta_k`, report maximum directly and RMS as `sqrt(mean(theta_k^2))`, with time interval, sampling rule, and transient exclusion stated.

## 9. RF placeholder boundary

An axisymmetric small-angle antenna pattern may later map pointing error to gain loss, but no universal coefficient exists without beamwidth/pattern data. Free-space path loss is

`FSPL_dB = 20 log10(4 pi R / lambda)`.

Atmospheric/rain/scintillation losses require frequency, location, elevation, availability objective, and applicable ITU-R methods. Lock/unlock requires thresholds, hysteresis, and dwell times. These are deferred from 0.1 unless the missing inputs are supplied.

## 10. Numerical acceptance

Each model must expose valid parameter ranges and reject non-finite/nonphysical configuration. Convergence is demonstrated by comparing at least three time steps; a visually smooth plot is not validation. Conservation/dissipation, limiting cases, dimensional checks, and independent calculations precede coupled scenario acceptance.
