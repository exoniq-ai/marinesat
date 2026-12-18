# Hydrodynamic import guide

## Prerequisites for real data

Obtain one body's dimensional M_RB, A(w), B(w), complex X(w,beta), C and preferably
A_inf, all at the same reference point, speed, depth, draft/loading and model scale.
Record solver name/version, original files, source reference, date, water density,
frame/signs, DOF ordering, temporal phase and heading convention. Missing inputs
are errors, not defaults to be estimated from wave height or vessel length.

For FD-only work A_inf can be absent. Cummins needs B at zero, a sufficiently
resolved/wide band and explicit A_inf. A/B/A_inf must represent one causal
radiation model: successful import alone does not establish that relationship.

## Python workflow

```python
from marine_sat_sim.hydrodynamics.importers import load_npz, load_csv, save_npz
from marine_sat_sim.hydrodynamics.response import rao
dataset = load_npz('my_canonical_case.npz')
response, condition = rao(dataset, omega_encounter=1.0, heading=0.0)
print(abs(response), condition)
```

The shipped `outputs/hydrodynamic_seakeeping_demo/synthetic_oscillators.npz` is a
format example, NOT a vessel template. Do not rename it to a real vessel and use
its parameters. `save_csv(dataset, 'case.csv')` produces the sidecar and full
long-form layout; `load_csv` validates all elements. Use a user-specified output
path, never the preserved 0.1/0.2 folders.

For supported source conventions call `convert_source` with all source options
explicit, then `save_npz`. Units of generalized coefficient entries must first be
dimensional SI/rad. Unsupported normalization/DOF ordering/reference translations
require a reviewed adapter. The current generic importer is not a proprietary
WAMIT/AQWA/OrcaWave/VERES/Nemoh parser.

## Checks before simulation

1. Inspect dataset.summary(): reference point, ranges, dimensions and source.
2. Ensure all wave encounter frequencies lie within the data band; no extrapolation.
3. Verify an exact-grid value and frame signs against the original export.
4. Inspect A/B/X/RAO magnitude and phase; review condition numbers near resonance.
5. Check B transform band and cutoff convergence, and FD/TD regular-wave agreement.
6. Compare long-record RMS against spectrum using the same phases and weights.
7. Only then connect mount geometry referenced to the dataset origin.

The included antenna adapter is intentionally restricted to zero speed/heading
and body-origin hydrodynamics. Nonzero reference points or headings are rejected
until an explicit transform adapter is supplied. The FD API supports relative
heading interpolation separately. Finite-depth wave transport is not implemented.

## Public data and future adapters

[Capytaine export documentation](https://capytaine.org/stable/user_manual/export_output.html)
describes WAMIT-format exports and normalization. [WEC-Sim advanced features](https://wec-sim.github.io/WEC-Sim/dev/user/advanced_features.html)
describes BEMIO hydrodynamic arrays. Do not infer dimensional scale from filenames.
RM3 public two-body data is a future adapter candidate, not imported in this run.
An adapter must preserve cross-body terms and constrained coordinates before
claiming reproduction of its benchmark. External data licensing/provenance must
be checked before redistribution. No public dataset is bundled here.
