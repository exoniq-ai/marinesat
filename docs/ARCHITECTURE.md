# Technical Architecture

## Milestone 0.4 desktop/application layer

Optional `gui` depends on headless `application`, which adapts the model graph
into the unchanged 0.3 scenario/SimulationEngine. Physics runs in a spawned process
supervised by a thread; Qt polls decimated telemetry, while complete raw CSV is
retained. Quick3D consumes explicit truth transforms; it does not solve dynamics.
See [GUI_ARCHITECTURE.md](GUI_ARCHITECTURE.md), [MODEL_BUILDER.md](MODEL_BUILDER.md),
[PROJECT_FILE_FORMAT.md](PROJECT_FILE_FORMAT.md), [TELEMETRY_API.md](TELEMETRY_API.md)
and [REPLAY_SYSTEM.md](REPLAY_SYSTEM.md). Scientific validation status is unchanged.

## Milestone 0.3 addition

`hydrodynamics.dataset/importers` define one strict canonical boundary for imported
and future internal coefficients. `response` computes interpolation, encounter,
RAO, spectra and excitation; `radiation` implements finite-band kernels and a
cutoff-history Cummins solver. `interfaces` contains future geometry/BEM/memory ports.
`scenarios.hydrodynamic_demo` adapts the computed trajectory to the existing
MovingBaseDemo without modifying its motor/PID/mount source. It is one-way multirate
coupling, not user RAO playback and not the old synthetic harmonic vessel RHS.
`data.hydrodynamic_plots` and the new example produce isolated 0.3 evidence.
See [HYDRODYNAMIC_SEAKEEPING.md](HYDRODYNAMIC_SEAKEEPING.md) for limits and execution.

## Milestone 0.2 implementation addition

The v0.1 scenario and scalar-axis plant remain available unchanged. A new
`MovingBaseMechanism` builds COM kinematics/Jacobians and full coupled inertia from
immutable rigid-body definitions. `CoupledAntennaPlant` solves joint acceleration
and electrical motor derivatives together; explicitly geared rotor bodies replace
duplicate reflected scalar inertias. `MovingBaseDemo` reuses the same vessel,
environment, sensors and PID and supplies noise-free stage-specific mount motion.

The mechanism exposes separate base, gravity, wind and reaction outputs. The
reaction port is assembly-on-vessel wrench at body CG, logged with
`one_way_coupling`; the vessel RHS is unchanged. Current/speed policies implement
the existing voltage-limiter protocol. `moving_base_report` writes to a new output
directory and rejects the v0.1 directory; baseline artifacts are SHA256-checked.
See `MOVING_BASE_ANTENNA_DYNAMICS.md` for derivation and energy/contact semantics.

## 1. Architectural drivers

The design prioritizes traceable physics, replaceable models, deterministic execution, explicit units/frames, and validation. Rendering is not part of the physics core. The same model must be usable from a command line, a future GUI, a batch calibration job, or hardware-in-the-loop adapter.

## 2. Critical findings from requirements analysis

1. **A spectrum is not a load model.** PM/JONSWAP defines wave-energy density. Converting it to six-axis vessel force requires frequency- and direction-dependent excitation coefficients, diffraction/radiation analysis, measured transfer functions, or a clearly limited surrogate.
2. **The requested initial motor equations contain two inertias.** Motor rotor inertia and antenna/load inertia must not both integrate the same shaft speed independently. Their coupling needs an explicit gearbox/shaft formulation or a documented rigid-shaft equivalent.
3. **Euler angles are unsuitable as the only internal attitude state.** The external state can expose roll-pitch-yaw, while integration should permit quaternions to avoid the pitch singularity.
4. **NED dynamics and orbital geometry need different Earth representations.** Local vessel dynamics may use a tangent NED frame; GEO line-of-sight should be formed in ECEF using a declared Earth model and then rotated to NED.
5. **Current changes relative velocity and Coriolis terms.** It is not generally an independent additive force. The vessel API must support relative velocity and, where needed, current-acceleration terms.
6. **Determinism is an architectural feature.** Random seed, solver, time grid, component rates, initial state, configuration, and software version must accompany each result.
7. **A digital twin is not established by architecture alone.** Identification, calibration, hold-out validation, uncertainty, and measured data provenance are required.

## 3. Layers and dependency rule

Dependencies point downward only:

```text
applications/examples
        |
scenario + simulation orchestration
        |
component interfaces and coupled physical models
        |
math + typed state/configuration + units
```

- `math` contains stateless numerical operations and imports no domain component.
- Domain packages may use `math` and shared core types, but not the simulation engine.
- `core` owns time and scheduling, not domain equations.
- `scenarios` assembles objects through dependency injection.
- `data` observes immutable snapshots/events and must not alter simulation state.
- `digital_twin` consumes model and measurement outputs through stable data contracts; it does not leak pandas objects into the real-time step API.
- `rf` consumes geometry and environmental observables without controlling mechanics.

Circular imports are prohibited. Cross-component interaction occurs through typed ports and explicit state snapshots.

## 4. Component contract

The initial implementation should converge on a small protocol rather than one inheritance hierarchy:

```python
class DynamicComponent(Protocol):
    def derivatives(self, t: float, state: Array, inputs: Inputs) -> Array: ...

class DiscreteComponent(Protocol):
    sample_period_s: float
    def update(self, t: float, inputs: Inputs) -> Outputs: ...
```

Configuration objects are immutable Pydantic models. Runtime states are lightweight typed dataclasses/NumPy arrays. Inputs and outputs carry semantic names, frame metadata where relevant, and SI units in names or schemas. Algebraic outputs are computed from a supplied state; they do not silently advance time.

The exact API is intentionally not frozen before the first coordinate and solver prototypes. This avoids creating empty abstract classes that later constrain the physics incorrectly.

## 5. Planned package responsibilities

- `core`: master clock, fixed-step engine, future integer-tick multi-rate scheduler, integrator adapters, state registry, run metadata.
- `math`: SO(3), quaternion/Euler conversions, skew matrices, geodetic/ECEF/NED transforms, numerical guards.
- `environment`: deterministic realizations of waves, wind, gusts, and current; separate field and load interfaces.
- `vessel`: parameter schema, rigid-body/added-mass assembly, hydrostatics, damping, kinematics, and 6-DOF dynamics.
- `antenna`: serial-axis kinematics and axis load dynamics; replaceable friction, gearbox, limits, and flexibility.
- `motors`: electrical/mechanical actuator models with current, torque, power, and saturation outputs.
- `sensors`: truth sampling followed by error, delay, sampling, quantization, saturation, and dropout stages.
- `satellite`: orbit-provider interface; GEO is the first provider. Pointing uses vectors, not angle subtraction.
- `control`: controller protocol, PID first; anti-windup and command limits are part of the contract.
- `rf`: antenna pattern/pointing loss and link-budget services, initially optional.
- `digital_twin`: timestamped import, alignment, residuals, parameter estimation, calibration, and held-out validation.
- `data`: column schema, metadata manifest, streaming logger, CSV first and HDF5 later.

## 6. Simulation execution

Milestone 0.1 uses a fixed base step and deterministic component order:

1. Evaluate environment fields at `t`.
2. Sample due sensors from the current truth state.
3. Run due guidance/controllers from available measurements.
4. Form actuator commands, limits, and loads.
5. Evaluate coupled derivatives from a consistent state snapshot.
6. Integrate continuous states to `t + dt`.
7. Derive pointing/RF observables and log the committed state.

No component may call another component's `step()` recursively. The engine resolves the dataflow. Algebraic loops must be exposed and solved explicitly.

For future multi-rate execution, time is represented by an integer tick. Every sample period must be an integer multiple of the selected base tick, or the configuration is rejected. A later scheduler may add rate-transition buffers and interpolation without changing component physics.

## 7. Numerical strategy

- Begin with RK4 for non-stiff coupled mechanics and a sufficiently small step chosen by convergence testing.
- Treat the DC electrical time constant `L/R` as a stiffness warning; use a smaller electrical substep or a stiff solver adapter when necessary.
- Never form a matrix inverse explicitly in production equations; solve linear systems.
- Normalize direction vectors before dot products and clamp dot products to `[-1, 1]` before `acos`.
- Monitor rotation orthogonality, quaternion norm, energy/passivity checks where applicable, state finiteness, saturation, and solver failures.

## 8. Configuration and provenance

Scenario configuration is versioned and validated before a run. Each output receives a manifest containing configuration hash, seed, time step/rates, package version, coordinate convention, solver tolerances, source/quality tag for every parameter set, and warnings for placeholders.

Parameter quality tags are: `synthetic`, `estimated`, `manufacturer`, `measured`, and `validated`. Synthetic data must never be exported without that label.

## 9. Extensibility decisions

- `WaveSpectrum` is separate from `WaveRealization` and `WaveLoadModel`.
- `OrbitProvider` separates GEO geometry from future TLE/SGP4 propagation.
- `AxisPlant` is composed from motor, transmission, friction, and load rather than subclassed by motor type.
- Sensor imperfections are composable stages.
- PLANNED (NOT IMPLEMENTED): RF lock as a state machine with hysteresis/time qualification. The current code reports only a GEOMETRIC pointing lock against a stated criterion.
- Cummins radiation memory can later enter as a convolution/state-space subsystem through the vessel load port.

## 10. Out of scope for preparation phase

The preparation phase originally excluded executable equations. The subsequent Milestone 0.1 now implements the core described in `MATHEMATICAL_MODEL.md`; GUI, 3D, live hardware, optimization and real-system validation remain outside its implemented scope.

## 11. Implemented orchestration contract

`core.simulation_engine.SimulationEngine` accepts a `SimulationSystem` protocol. Scenario composition owns domain dependencies, samples sensors/controllers at integer ticks, evaluates stage-consistent derivatives and projects hard stops after each accepted RK4 step. Rows describe the committed state at t and the command held over [t,t+dt); the t=0 and final rows are included. The final command is logged but not integrated beyond the requested endpoint.
