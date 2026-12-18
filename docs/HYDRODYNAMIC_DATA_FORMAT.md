# Canonical hydrodynamic data format

The `HydrodynamicDataset` constructor is the validation boundary. Arrays are
copied and made read-only. No object/pickle arrays are accepted by NPZ import.

## Arrays

- frequency_rad_s: [Nw], finite, nonnegative, strictly increasing, Nw>=2.
- heading_rad: [Nh], finite, strictly increasing, [0,2pi), Nh>=1.
- rigid_body_mass_matrix: [6,6], symmetric positive definite.
- added_mass: [Nw,6,6] or [Nh,Nw,6,6], finite symmetric, M+A positive definite.
- radiation_damping: same two alternatives, symmetric positive semidefinite.
- excitation_force_complex: [Nh,Nw,6], finite complex, per metre of wave amplitude.
- hydrostatic_restoring: [6,6], symmetric positive semidefinite; zero free modes allowed.
- infinite_added_mass: optional [6,6], symmetric through M+A_inf validation; effective
  M+A_inf positive definite. REQUIRED for Cummins, optional for FD-only use.

Negative eigenvalues of A alone are not automatically rejected. Symmetry uses
rtol1e-9/atol1e-10; semidefinite checks allow scale-relative 1e-10 roundoff.
Strict positive definiteness requires all eigenvalues >0. These are numerical
sanity checks, not experimental validation or an imported-coefficient passivity proof.

## Required metadata

`HydroMetadata` forbids unknown fields and nonfinite numeric values. Required keys:
source, source_reference, solver_name, solver_version, date, vessel, case_name,
scale, coordinate_frame, dof_order, units, phase_convention, heading_convention,
frequency_basis, reference_point_m, water_density_kg_m3, water_depth_m,
vessel_speed_m_s, periodic_headings, uncertainty. Optional conversions/notes.
Source is synthetic/benchmark/manufacturer/solver_generated/measured/estimated/validated.
Nonempty reference/solver/vessel/date strings are mandatory; strings are recorded
assertions, not independently authenticated or parsed bibliographic evidence.
Scale, density and finite water depth must be positive; infinite depth is the
literal string `infinite` (not a nonfinite JSON number). Speed is nonnegative.
Uncertainty is an extensible JSON metadata mapping, not an implemented probability model.

Canonical literal conventions:

```text
coordinate_frame = forward_starboard_down
dof_order = [surge, sway, heave, roll, pitch, yaw]
units = SI_m_rad_N_Nm_generalized
phase_convention = exp(+iwt)
heading_convention = propagation_toward_clockwise_from_forward
frequency_basis = encounter
```

Reference point must be the same for all arrays and mass/restoring definitions.
Reference translation is NOT implemented; do not combine CG inertia with origin
hydrodynamics without applying the correct generalized transformations externally.

Generalized coordinate units q=[m,m,m,rad,rad,rad], wrench units f=[N,N,N,Nm,Nm,Nm].
Matrix entry M_ij and A_ij has units f_i s²/q_j, B_ij f_i s/q_j, C_ij f_i/q_j.
Excitation units f_i/m. Translation RAO=m/m, rotation RAO=rad/m. Density of the
one-sided angular-frequency wave spectrum is m²/(rad/s).

## NPZ

One `.npz` contains the named arrays and scalar Unicode `metadata_json`.
No A_inf key means FD-only. Unknown NPZ keys are rejected. Use save_npz/load_npz;
metadata_json is validated by HydroMetadata, then all arrays by the constructor.

## CSV

A `.csv` plus same-stem `.json` sidecar. CSV columns EXACTLY:
`array,flat_index,real,imag`. Flat index is zero-based C-order; every element of
every declared array must appear exactly once. Real arrays require imag=0.
The JSON sidecar contains `metadata` and `shapes` mapping array names to dimensions.
Duplicate/out-of-range elements, missing entries, unknown arrays, nonfinite data,
wrong DOFs/shapes and missing critical metadata fail. This generic long format is
intended for interchange/debugging; NPZ is recommended for large frequency matrices.

## Explicit source conversion

`convert_source` requires source_frame, frequency_unit, angle_unit and
phase_convention. It supports forward/port/up -> forward/starboard/down via
P=diag(1,-1,-1); axial vectors use det(P)P, generalized Q=blockdiag(P,det(P)P).
Matrices transform Q M Q^T, wrenches Q X, reference point P r; port headings negate,
wrap and sort, including heading-dependent matrix/force slices. Hz multiplies
by 2pi; heading/phase degrees multiply by pi/180. exp(-iwt) coefficients conjugate.
Magnitude/phase pairs have final axis2 and nonnegative magnitude. Every operation
is explicitly recorded in metadata.conversions. The caller supplies propagation
toward headings measured about the source +z axis; FROM headings need an adapter.

Dimensional SI/rad coefficient units must already be declared. The angle-unit
option does not convert per-degree generalized coefficients or source RAOs.
No density, gravity, length-scale or solver normalization is guessed. Unsupported
frames/units/conventions fail. Input arrays must already be in canonical DOF order;
a proprietary DOF reorder requires an adapter. No silent source-file auto-detection.
