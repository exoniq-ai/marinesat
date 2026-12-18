# Hydrodynamic seakeeping engine — Milestone 0.3

This is executable simulator infrastructure, not a paper or a calibrated ship model.
The shipped case is **SYNTHETIC / SOFTWARE VERIFIED**, subject to acceptance.json.
No public hull coefficients were imported. Physical validation remains pending.

## Run and inspect

From the project root:

```powershell
.\.venv\Scripts\python.exe -X utf8 examples/hydrodynamic_seakeeping_demo.py
.\.venv\Scripts\python.exe -X utf8 -m pytest -q --cov=marine_sat_sim --cov-report=json:outputs/hydrodynamic_seakeeping_demo/coverage.json --junitxml=outputs/hydrodynamic_seakeeping_demo/pytest.xml
.\.venv\Scripts\python.exe -X utf8 examples/verify_hydrodynamic_outputs.py
```

The first command generates three 20 s coupled cases and independent 300 s regular,
2048 s irregular and 60 s convergence runs. `--verification-only` omits antenna and
plot generation and DOES NOT complete acceptance. Old output folders are hashed
before/after; neither old scenario nor old physics source is modified.

## Coefficients and governing equations

DOFs are surge, sway, heave, roll, pitch, yaw. Coordinates are SI m/rad at a stated
reference point in the equilibrium forward/starboard/down frame. Force/moment
units are N/N m. Rotations and translations have different generalized units;
cross blocks must retain their dimensional SI values, not be normalized together.

For wave elevation positive upward and temporal convention exp(+i omega t), solve

`[C - omega_e² (M_RB + A(omega_e)) + i omega_e B(omega_e)] Xi = X_exc a`.

`rao()` returns Xi/a and the impedance condition number; translation units m/m,
rotation units rad/m. No explicit inverse is taken. Condition number >1e12 fails;
this is a raw SI matrix diagnostic, sensitive to mixed-coordinate scaling and is
not a scale-independent resonance certification. No frequency extrapolation is allowed.
Heading interpolation wraps only if the dataset explicitly declares periodicity.
Complex excitation is interpolated in real/imaginary coordinates.

## Encounter frequency and direction

Existing JONSWAP phase is `omega t - k (north cos beta + east sin beta) + phi`.
Along a vessel reference path moving at speed U and heading psi, phase derivative
is `omega_e = omega - k U cos(beta-psi)`, with k=omega²/g in deep water.
Headings mean propagation TOWARD, not waves coming FROM. Relative beta is clockwise
from forward. North and body forward coincide in the shipped zero-heading demo.
Wave-facing APIs take `vessel_heading_rad` and subtract it from the JONSWAP absolute
propagation direction; the lower-level coefficient/RAO APIs take relative heading.
Zero or negative encounter frequency is rejected, never silently folded with abs.
Finite-depth dispersion `omega²=g k tanh(kh)` has an explicit unsupported branch.

The canonical FD coefficient axis is encounter frequency, INCLUDING excitation.
Source solvers with intrinsic excitation axes require an adapter before this model
can be used at speed. `wave_transfer` requires speed to match dataset metadata.
The standalone encounter function is a kinematic interface, NOT a forward-speed
radiation/diffraction solver. Cummins currently rejects nonzero dataset speed.

## Spectra and forcing

For one long-crested heading, `S_xi_i = |H_i|² S_eta`. Integration uses the same
intrinsic-frequency midpoint weights as the discrete JONSWAP realization.
Moments m0/m1/m2 use omega_e^j; RMS=sqrt(m0), significant single amplitude=2 RMS,
significant double amplitude=4 RMS. At speed, returned density stays on the
intrinsic-frequency grid; it is NOT an encounter-density rebin without a Jacobian.
Cross spectra `H_i conj(H_j) S_eta` are available. A directional-density protocol
is reserved for future spreading and multi-direction component aggregation.

`F_exc(t) = Re sum X_exc(omega_e,k,beta) a_k exp[i(omega_e,k t + phi_k)]`.
It uses the existing wave amplitudes and phases exactly. There is no additional
wave-to-force gain. NPZ contains the full test transfer and provenance. For the
synthetic oscillator ONLY, X is the explicitly defined test-input low-pass transfer
1/(1+i*0.3*omega) N/m or N m/m. This is NOT a wave-load model of a ship. Real-system
use requires imported, traceable hull excitation; changing Hs does not create it.

## Cummins and radiation memory

`(M_RB + A_inf) xi_ddot + integral_0^t K(t-tau) xi_dot(tau) d tau + C xi = F_exc + F_other`.

`K(t) = (2/pi) integral_0^infinity B(omega) cos(omega t) d omega`.
A_inf must be explicitly supplied. Missing A_inf fails; the last finite A value
is never substituted. A/B symmetry, B/C semidefiniteness, M and M+A definiteness
are checked. These sanity checks do NOT establish causal consistency of imported
A/B/A_inf: users must additionally verify FD versus TD with their real dataset.

Numerical transform uses composite trapezoidal frequency quadrature over the
supplied band, including explicit B(0). B is set to zero beyond the band **only for
the transform**, not exposed as extrapolated coefficients. A hard time cutoff
is configurable. The fixture uses [0,80] rad/s at 0.02 spacing and 12 s cutoff.
Finite-band ringing and missing high-frequency tail remain approximation errors.
The transform rejects temporal Nyquist violation; it does not automatically prove
frequency-grid resolution or an appropriate memory cutoff for arbitrary datasets.

Time integration is average-acceleration Newmark (beta=1/4,gamma=1/2) with the
current-velocity trapezoid endpoint solved implicitly. Cholesky factors of the
constant effective matrix are reused. Prehistory is zero. Known history uses
`dt [sum K_j v_(n-j) - .5 K_m v_(n-m)]`, plus `.5 dt K_0 v_n` implicitly.
The solver stores motion and velocity histories; complexity is
O(N min(N,Ncut) 36), approaching O(N²) without a fixed cutoff, O(N Ncut) after it.
`profile` records actual integration wall time, step count and cutoff. Kernel
construction and excitation generation are not included in that wall time.
The `RadiationMemory` protocol defines a future implicit Jacobian/commit port;
Prony, vector fitting and state-space acceleration are NOT implemented.

## Mathematical verification fixture

No vessel: six independent spring-restrained mathematical oscillators.
M=diag(1,1,1,20,20,20), A_inf=0.6 M, D=0.8 M, lambda=1.2/s,
C=M diag(0.8,0.9,1.1,0.75,0.9,0.6)². Define

`K=D exp(-lambda t); B=D lambda/(lambda²+omega²); A=A_inf-D/(lambda²+omega²)`.

This pair follows from Khat=D/(lambda+i omega), so i omega Khat gives exactly the
FD added-mass correction and damping. Water density/depth are explicit scenario
context, not factors used to disguise oscillator coefficients as hull data.
All modes are spring-restrained (including surge/sway/yaw); this is deliberately
not the hydrostatics of a freely floating ship. Headings are identical by design.

## Mount/antenna integration

Hydro integration runs at 20 ms. A C2 quintic Hermite trajectory matches xi,
xi_dot and xi_ddot at every hydro knot. At each 2 ms antenna RK stage, the adapter
evaluates that trajectory and converts Euler rates/accelerations to body angular
rates/accelerations analytically. Translational acceleration includes the frame
transport term. No finite-difference IMU acceleration and no second vessel solve.
The accepted vessel state is synchronized exactly; antenna states remain RK4 states.
The engine must call `sample_and_control` on every tick before `project`, as the
existing SimulationEngine does. This adapter is single-run, not thread-safe.

v0.2 mount, coupled AZ/EL plant, electrical motor state equations, gearbox,
PID gains, sensor seeds, current/speed limits and pointing remain unchanged.
There is no torque-to-current shortcut. Wind acts on the antenna; vessel F_other=0.
Antenna reaction is logged, not fed back. Demo reference point must be body origin;
nonzero reference points fail rather than silently applying the old mount offset.
The upstream model is linear small-motion; downstream exact Euler kinematics do
not add missing nonlinear seakeeping physics.

## Verification and outputs

Independent 1DOF oscillator RAO: relative tolerance 1e-14. Spectral integral:
independent scalar-channel calculation. Kernel: known exponential transform,
symmetry/finite/t=0/decay and zero equilibrium. Off-diagonal coordinate covariance
tests ensure full matrix solves are used. Regular FD/TD: 300 s, discard 150 s,
amplitude tolerance 2%, phase .02 rad. Irregular: 2048 s, discard 128 s, seed42,
128 components, RMS tolerance 5%. Convergence: dt=.02/.01/.005 s over 60 s;
translation .001 m, rotation .0001 rad, acceleration .005 m/s²/.001 rad/s².
All limits are in `verification.THRESHOLDS`, fixed before runs.

Three synthetic sea states are (Hs,Tp)=(.3 m,5 s),(1 m,7 s),(2 m,9 s).
The coupled 20 s records include startup and MUST NOT be interpreted as steady
sea-state statistics. Resonance placement means no forced monotonicity gate.
Log frequency columns are the peak 2pi/Tp; full component frequencies/phases are
in wave_components.csv. Applied radiation/restoring loads are negative of the
resisting terms saved by the solver. metadata.json lists units and frames.
Seventeen numbered PNGs, numerical JSON evidence, full matrices NPZ and CSV logs
are produced only under outputs/hydrodynamic_seakeeping_demo.

## Provenance levels

- Level 0: synthetic integration fixture (retained v0.1/v0.2).
- Level 1: user RAO motion playback (product interface category; not implemented).
- Level 2: imported coefficient FD/spectral engine (implemented).
- Level 3: Cummins memory engine (implemented, shipped data synthetic).
- Level 4: internal BEM/potential-flow solver (future interfaces only).
- Level 5: measured calibrated twin (not implemented or validated).

Fidelity is independent of evidence: a Level3 calculation with synthetic coefficients
is still SYNTHETIC. Future evidence badges are SYNTHETIC, BENCHMARK VERIFIED,
SOLVER-BASED, MEASURED-CALIBRATED, EXPERIMENTALLY VALIDATED; they require appropriate
evidence, not automatic promotion from a metadata source string. This milestone
never emits “Digital Twin Validated”.

## Sources and public benchmark decision

[Cummins original report in MIT archive](https://dome.mit.edu/handle/1721.3/49049?show=full)
and [WEC-Sim theory](https://wec-sim.github.io/WEC-Sim/main/theory/theory.html)
were checked for the impulse-response and complex excitation conventions.
[WEC-Sim tutorials](https://wec-sim.github.io/WEC-Sim/main/user/tutorials.html)
provide public RM3 two-body point-absorber data and OSWEC constrained device examples.
These are valid public candidates, not missing data. RM3 requires multi-body
hydrodynamic coupling, constraint/PTO definitions and normalization/reference
adapters; extracting a diagonal six-DOF block and calling it a ship benchmark
would be misleading. No such adapter/data import was performed here. The
fallback is therefore explicitly SYNTHETIC mathematical verification, not a
publicly benchmark-verified hull. See REFERENCES and INTERNAL_HYDRODYNAMICS_ROADMAP.
