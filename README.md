# MarineSat

MarineSat is a Python package for simulation studies of shipborne satellite-antenna pointing. It assembles the
whole chain in one time-domain simulation: irregular waves, six-degree-of-freedom vessel response with radiation
memory, a two-axis pedestal on a moving base with DC drives, inertial and encoder sensors, exchangeable
controllers, and geostationary or SGP4-propagated targets. Typed project files, seeded batch experiments with
replicate statistics and hashed run records make studies repeatable. A graphical interface is optional.

Vessel data are synthetic and no hardware validation is claimed. MarineSat is a research tool, not a certified
trainer and not a design tool for a particular vessel or antenna.

## Functions

- **Vessel and environment.** Unidirectional irregular waves with reproducible phases, steady wind and, in advanced
  mode, a gust model. Hydrodynamic datasets (added mass, damping, excitation) can be imported from NumPy, CSV and
  Marine Systems Simulator files; this release executes only the shipped synthetic six-oscillator dataset.
- **Pedestal, drives and sensors.** Azimuth–elevation pedestal as a rigid-body tree on a moving base, with rotor
  inertias, gravity, wind drag, friction, gearing, DC motors with voltage, current and speed limits and travel
  stops. Inertial unit, axis encoders and current sensors with seeded noise and bias.
- **Targets.** A geostationary satellite at a chosen longitude, a LEO satellite propagated by SGP4 from a two-line
  element set, or a constellation with a keep-while-visible hand-over rule.
- **Controllers.** One PID loop per axis as the baseline. The advanced mode offers thirteen controller families
  behind a common interface (PID variants, LQR/LQI, disturbance observer, ADRC, computed torque, sliding mode,
  super-twisting, MPC, ideal upper bound) and aided attitude estimators.
- **Experiments and records.** Scenarios, parameter sweeps, seed policies with common random numbers, metrics over
  an analysis window, mean and Student-t 95% confidence interval over replicate wave seeds, paired comparison.
  Every run stores its project, seed, input and configuration hashes and SHA-256 digests of its files.

## Installation

Python 3.12 or newer is required. The package has been developed and run on Windows 11; Linux and macOS have not
been tested.

```
git clone https://github.com/exoniq-ai/marinesat.git
cd marinesat
python -m venv .venv
.venv\Scripts\activate
pip install ".[gui,dev]"
```

`pip install .` installs the package, with its data files, into the environment. For development (edits take effect
without reinstalling, and the tests run from the checkout) use an editable installation instead:

```
pip install -e ".[gui,dev]"
```

Component, satellite and visual asset registries are read from `src/marine_sat_sim/resources/`, which is installed
with the package. Leave out `gui` for headless use and `dev` if you do not run the tests (the tests need the
repository checkout).

The dependency ranges install the newest releases. To install the versions with which the reference results were
produced, add `-c constraints-reference.txt` to the `pip install` line. Stored hashes of computed values and the run
fingerprints of the advanced mode are tied to the NumPy version (2.3.5 in the reference environment).

## Use

**Interface.** Start it with `marinesat` (or `python -m marine_sat_sim.gui.main`), open a project or keep the
default, check the Validation panel and press Run. Saved runs can be replayed without solving again. See
`docs/GUI_USER_GUIDE.md`. The "current validation state" block of the Validation panel shows figures that were
recorded during development (source `FALLBACK_DECLARED_CONSTANTS`); it is not a test of your installation. Run the
test suite for that (see Tests).

**Batch experiment.** The script below compares two proportional gains over four wave seeds with common random
numbers (eight runs). The `__main__` guard is required because every run executes in a spawned process.

```python
from marine_sat_sim.experiments.models import *
from marine_sat_sim.experiments.store import Store
from marine_sat_sim.experiments.runner import BatchRunner

if __name__ == '__main__':
    experiment = ExperimentDefinition(
        scenarios=[ScenarioDefinition(hs_m=1.5, tp_s=6.5, duration_s=20.0,
                                      satellite_longitude_deg=50.0)],
        sweeps=[ParameterSweep(path='pid.Kp', values=[60.0, 120.0])],
        seed_policy=SeedPolicy(mode='REPLICATES', base=2026, count=4),
        analysis_window=AnalysisWindow(start_s=2.0, end_s=20.0))
    store = Store.create('runs', experiment)   # 2 gains x 4 seeds = 8 runs
    runner = BatchRunner(store); runner.start(); runner.thread.join()
```

`Store.create` writes the frozen definition to `runs/<experiment id>/experiment.json` and one folder per run to
`runs/<experiment id>/runs/<run id>/`. A finished run folder holds `manifest.json` (seed, hashes, status),
`metrics.json` and `payload/RUN-<time stamp>-<id>/` with the 500 Hz telemetry (`results.csv`), `metadata.json` and
`evidence_manifest.json`. A run takes about 8–25 s of wall-clock time per simulated second on a four-core
desktop computer, depending on how many runs share it.

**Bit-identical repetition.** A run with the same seed repeats its raw telemetry bit for bit on the same NumPy
version and with the same number of linear-algebra (BLAS) threads. The thread count changes the summation order
inside NumPy, so with the default of one thread per core the last bits differ between machines. To fix it, set
`OPENBLAS_NUM_THREADS=1` (and `OMP_NUM_THREADS=1`, `MKL_NUM_THREADS=1`) before Python starts; the run processes
inherit the setting. The script of the article examples does this itself.

**Examples of the SoftwareX article.** `examples/softwarex/` holds the script that produces the four illustrative
examples of the article (geostationary tracking, a replicated gain experiment, a controller and estimator comparison
in the advanced mode, a LEO pass), the figure script and
the run summaries of the published results. See `examples/softwarex/README.md`.

## Tests

```
python -X utf8 -m pytest -q
```

Run the suite from the repository root in an environment installed with the `gui` and `dev` extras. In a fresh
environment installed with `-c constraints-reference.txt`, this repository state gives 2639 passed, 63 skipped and
0 failed (about 20 to 60 minutes on a desktop computer); the skipped cases need development records, pictures,
an external renderer, the third-party vessel model or third-party vessel data, which are not distributed. With other NumPy versions a few more cases are skipped. See
`tests/README.md`.

## Repository layout

| Path | Content |
| --- | --- |
| `src/marine_sat_sim/` | the package (26 sub-packages) |
| `tests/` | pytest suite and its reference data |
| `examples/softwarex/` | examples, figure script and result summaries of the SoftwareX article |
| `examples/` | development and acceptance scripts (see `examples/README.md`) |
| `src/marine_sat_sim/resources/` | component library, satellite element sets, reference and visual assets |
| `veriler/acquired/mss/` | pinned MIT files of the Marine Systems Simulator; the S175 ShipX data and `FDIRadMod.m` are not distributed |
| `docs/` | design notes written during development |
| `launcher/` | Windows launcher scripts |

## Limitations

- The third-party vessel model used during development is not distributed with this repository; the
  interface draws a simple generic hull instead, as in Fig. 2 of the article. Simulation results do not depend on the visual model.
- Vessel hydrodynamics are synthetic and coupling is one-way (the antenna does not act back on the vessel).
- Scenarios of the experiment interface are limited to a significant wave height of 4 m and 120 s per run.
- Radio-frequency modelling is limited to a free-space path loss, logged only when a carrier frequency is set
  (not by default); there is no antenna pattern or link budget.
- The geostationary target is a point fixed in the Earth frame; the SGP4 frame conversion uses sidereal time only.
- Azimuth travel is limited to ±180° and the baseline PID law does not unwrap azimuth, so a commanded azimuth that
  crosses the stop causes long-way slews.
- The shipped two-line element sets are dated (September 2026); replace them for other epochs. Element sets:
  18th Space Defense Squadron, USSPACECOM, via Space-Track.org (see `THIRD_PARTY_NOTICES.md`).
- The interface offers a fixed model template, and a general command-line runner for project files is not yet
  provided.
- The catalogue pictures of the component panel are not part of the repository; the interface shows a placeholder
  in their place (see `THIRD_PARTY_NOTICES.md`).

## Licence

Copyright (C) 2026 EXONIQ Bilişim Teknolojileri Elektronik Ticaret Limited Şirketi (EXONIQ, https://exon-iq.com).

As declared by the author, all original MarineSat source code, algorithms, architecture, intellectual property and
commercial rights belong to EXONIQ.
Authorship of the accompanying article (see `CITATION.cff`) is separate from this ownership.

MarineSat is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
License, version 3, as published by the Free Software Foundation (SPDX: GPL-3.0-only). It is distributed in the
hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
FITNESS FOR A PARTICULAR PURPOSE. See `LICENSE.txt`.

A commercial licence for uses that the GPL does not allow is planned by EXONIQ (none has been granted yet)
(https://exon-iq.com; licensing and intellectual-property enquiries: licensing@exon-iq.com).

The commercial licence does not cover third-party components. Third-party material distributed with the repository
keeps its own licence; see `THIRD_PARTY_NOTICES.md`. In particular, the optional graphical interface uses Qt Quick 3D,
which Qt provides only under GPL-3.0 or a Qt commercial licence, so a closed or commercial distribution of the
interface needs its own Qt licence.

The earlier snapshot of the physics core archived on Zenodo (10.5281/zenodo.24305339) was released under the MIT
licence and remains under MIT.

## Citation

Please cite the software and the accompanying article; `CITATION.cff` holds the current reference. Release 1.0.0 is
archived at Zenodo: https://doi.org/10.5281/zenodo.25452742. All versions: https://doi.org/10.5281/zenodo.25452741
(the version DOI of release 1.0.1 is added when the record exists).

## Support

Questions and bug reports: the issue tracker of the repository, or marinesat@exon-iq.com for technical support and general enquiries. Code contributions are not
accepted at this time; see `CONTRIBUTING.md`.
