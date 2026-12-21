# Illustrative examples of the MarineSat SoftwareX manuscript

Everything in Section 3 of the manuscript (text numbers, Figs. 3–5; Example 4 has no figure) comes from the files in this folder.
All runs are **synthetic**: the vessel is the six-oscillator hydrodynamic fixture shipped with the package, not a hull, and nothing here is a physically validated result.

## Files

| File | Purpose |
| --- | --- |
| `softwarex_examples.py` | Runs the examples through the experiment interface (`ExperimentDefinition`, `Store`, `BatchRunner`); Example 4 also calls the headless advanced entry point (`drive_design.experiment.run_spec_advanced`, `spec_from_project`) and the `advanced.*` modules |
| `collect_results.py` | Copies the small result files of finished runs into `results/` |
| `results/<example>/summary.json` | Metrics, replicate statistics, paired comparison and provenance of each example |
| `results/<example>/experiment.json`, `manifest.json` | The frozen experiment definition and the experiment manifest written by the software |
| `results/<example>/telemetry_50Hz.csv` | Plotted channels of the single-run examples, every 10th raw sample (the raw telemetry is 500 Hz) |
| `make_figures.py` | Draws Figs. 3–5 from `results/` and writes `numbers.json`, from which the manuscript text is filled |
| `step_refinement_check.py` | Step-refinement check of Examples 1 and 3 (vessel and antenna steps divided by 4); reference output in `results/step_refinement/` |

## Reproducing

MarineSat must be importable (`pip install -e .` in the source tree, Python 3.12 or newer). `RUNS` is any empty folder for the raw experiment stores (about 60 MB per 60 s run).

```
python softwarex_examples.py geo        --out RUNS
python softwarex_examples.py experiment --out RUNS --hs 0.5 --tp 5.5
python softwarex_examples.py experiment --out RUNS --hs 1.5 --tp 6.5
python softwarex_examples.py experiment --out RUNS --hs 2.5 --tp 7.5
python softwarex_examples.py leo        --out RUNS --start 2026-09-14T11:29:35+00:00 --tag rising
python softwarex_examples.py leo        --out RUNS --start 2026-09-14T11:31:40+00:00 --tag zenith
python softwarex_examples.py advanced   --out RUNS --jobs 4
python collect_results.py RUNS
python make_figures.py
```

Cost: about 8–25 s of wall-clock time per simulated second on a four-core desktop computer, depending on how many runs share it. With all six commands running at once, the 60 s runs took 12 minutes and each gain experiment (8 runs of 20 s) 21 minutes. The commands are independent and can run in parallel. Example 4 (`advanced`, 5 arms by 4 seeds of 20 s, 400 simulated seconds, four simultaneous runs) took 773 s (12.9 min), about 150 s per run (the rerun with the corrected script took 801 s, 13.4 min; the final rerun on 16 December, which produced the published `results/ex4_advanced` while the other five commands ran on the same computer, took 1011 s, 16.9 min); `--duration`, `--replicates`, `--family` and `--skip-ideal` shorten or change it.

Bit-identical results: `softwarex_examples.py` sets `OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS` and `MKL_NUM_THREADS` to 1 unless they are already set, and records the values in `summary.json` (`blas_threads`). The number of linear-algebra threads changes the summation order inside NumPy. With one thread, NumPy 2.3.5 and the seeds above, the raw 500 Hz telemetry repeats the published runs of Examples 1 to 3 bit for bit (its SHA-256 is in `summary.json`, `runs[].telemetry_sha256`). With the default of one thread per core the last bits of the vessel motion differ from the first time step on, and the run metrics then differ by up to about 0.3 % (peak values; pointing-error RMS by about 0.001 %, motor RMS by up to 0.005 %). The values printed in the article for Examples 1 to 3 did not change on a four-core computer; Example 4 was run only with one thread, and its repeatability with the default thread count was not tested (its baseline arm equals Example 2 at Kp 60 in every metric, and its telemetry digests differ because a different CSV writer is used).

## Step-refinement check

The project fixes the vessel (Cummins) step at 0.02 s and the antenna Runge-Kutta step at 0.002 s, so the check is made by a script (`step_refinement_check.py`) that rebuilds the scenario of a published example as `application.service.build_scenario` does, divides both steps by a factor (the step of the project is set with `Project.model_copy(update=...)`, which skips the schema check), keeps the sensor and controller period (0.01 s), the seeds and the analysis window, and evaluates the published metrics with `experiments.metrics.evaluate`. The run at the published steps reproduces every published metric of the example exactly (`step_refinement_check.py compare` states it in the output); the refined run uses 0.005 s and 0.0005 s (factor 4).

```
python step_refinement_check.py run geo    --factor 1 --work WORK
python step_refinement_check.py run geo    --factor 4 --work WORK
python step_refinement_check.py compare geo --work WORK
python step_refinement_check.py run zenith --factor 1 --work WORK
python step_refinement_check.py run zenith --factor 4 --work WORK
python step_refinement_check.py compare zenith --work WORK
```

The four `run` commands are independent; with all four running at once on an eight-core computer (one BLAS thread each) the published steps took 8.4 and 8.8 minutes and the refined steps 29 and 31 minutes. `WORK` holds the raw channel arrays (19 and 27 MB for the refined runs). `compare` writes `results/step_refinement/step_refinement_<example>_x4.json`, the recorded reference output, with the reference and refined value and the relative change of every published metric, the run times and the environment.

| Example | Quantities | Maximum relative change at factor 4 |
| --- | --- | --- |
| 1 `ex1_geo` | pointing-error RMS, 95th percentile and peak; roll, pitch, yaw and heave RMS and peak (the eleven quantities of the original check, as quoted in the article) | 1.57 x 10^-4 (pointing-error peak) |
| 1 `ex1_geo` | the other published metrics (motor, controller error, energy) | up to 2.8 x 10^-3 (azimuth motor current peak); voltage peaks 2.0 x 10^-3 |
| 3 `ex3_leo_zenith` | culmination, peak required and commanded azimuth rate, speed-limit fraction, pointing-error RMS before and after the first speed-limit hit, long-way fraction, elevation-stop fraction and times (50 Hz samples, as in `make_figures.py`) | 6.1 x 10^-4 (elevation-stop fraction); times unchanged |
| 3 `ex3_leo_zenith` | the other published metrics | up to 6.9 x 10^-3 (elevation motor voltage peak) |

The rates of the zenith pass are differences of consecutive samples (`principal_rate` in the scenario, 0.0005 s instead of 0.002 s apart), so a part of their change is the finer difference interval. The check varies the steps only; it is not a validation of the model.

## Settings

| Example | Target | Sea state (Hs, Tp) | Seeds | Duration | Analysis window |
| --- | --- | --- | --- | --- | --- |
| 1 `ex1_geo` | geostationary, 50° E | 1.5 m, 6.5 s | 2026 | 60 s | 2–60 s |
| 2 `ex2_*` | geostationary, 50° E | 0.5 m, 5.5 s; 1.5 m, 6.5 s; 2.5 m, 7.5 s | 2026–2029 for both gains (common random numbers) | 20 s | 2–20 s |
| 3 `ex3_leo_rising`, `ex3_leo_zenith` | Iridium 165, SGP4, element set in the repository (`src/marine_sat_sim/resources/assets/orbit-sgp4`) | 1.5 m, 6.5 s | 2026 | 60 s | 2–60 s |
| 4 `ex4_advanced` | geostationary, 50° E | 1.5 m, 6.5 s | 2026–2029 for all five arms | 20 s | 2–20 s |

Common to all: default project (two-axis pedestal, PID gains 60, 12, 12), steady wind 6 m/s, observer at 36° N, 30° E. Example 2 sweeps `pid.Kp` over 60 and 120. Example 4 runs the advanced mode at Kp 60 with five arms (baseline filter, aided extended Kalman filter or true attitude, each with the PID or an LQI law, except true attitude with PID only): `results/ex4_advanced/summary.json` holds the per-arm statistics and the paired differences against the baseline arm; the baseline arm equals Example 2 at Kp 60. The comparison is a demonstration of the experiment tools, not a ranking: the arms share wave and sensor realizations, but the PID keeps its untuned library gains while the LQI law is derived from the plant model, the aided filter receives simulated GNSS velocity and heading that the baseline filter does not, and the values depend on the 2 s settling window and the target geometry.

Example 4 records, for each run in `summary.json`, the fingerprint of the advanced run identity (`runs[].identity`, from `identity.fingerprint` of the run metadata; it differs between arms and seeds) and the advanced specification of the arm (`runs[].advanced_spec`); `configuration_hash` is the same in all arms because it covers the project, not the advanced specification. The arms run in separate processes, so the experiment folder holds `experiment.json`, `manifest.json`, `summary.json` and the raw runs below `runs/<arm>_seed<seed>/`, and no queued run records; it is not a store that the interface or `BatchRunner` can open. The servo-error channels are wrapped to ±180°, and a batch that exceeds the time limit (8 h) is terminated and reported as an error (the worker processes are stopped through the private `_processes` field of `ProcessPoolExecutor`; this time-limit path was not exercised).

## Recorded environment of the published results

Windows 11, Python 3.12.14, NumPy 2.3.5, one BLAS thread, release 1.0.1 source tree at commit 4dc7170, installed non-editably (`pip install .`, from outside the repository) in an environment built with `constraints-reference.txt`. The source-tree SHA-256 recorded in each `summary.json` (`provenance.source.sha256`, `4a53508b…`, computed by `source_tree_hash()` of the package over the files of `src/marine_sat_sim`) is that of commit 4dc7170 and identical in all examples. Later commits of release 1.0.1 (c5ab273, 48da9b9 up to 63d66a3) changed only the display shader code (`gui/assets/shaders/fish.vert`, `gui/assets/shaders/ocean_gpu.frag`, `visualization/ocean_surface.hlsl`, the HLSL string in `visualization/antenna_unreal.py`), the path resolution of two tests, and added `step_refinement_check.py` with its reference outputs; the source-tree SHA-256 of the final release tree is therefore `24f6a5b4…` (it differs from `4a53508b…` only through `antenna_unreal.py`, the one changed file that the hash covers). The example script loads none of the changed code: an import trace of `softwarex_examples.py geo` (2 s), with the package taken from the final tree, imports no module of `gui` and neither `visualization.antenna_unreal` nor `visualization.presentation_frame` (of `visualization` only `wind_instrument`). The recorded results are therefore unchanged, and the examples were not rerun on the final tree. The results were made on 21 December 2026 and are bit-identical to those of release 1.0.0 (source-tree SHA-256 `9ed188de…`, 20 December 2026): the SHA-256 of the raw telemetry of all 47 runs, every metric, statistic and paired difference, and the asset fingerprints are the same; only the source-tree digest (release 1.0.1 adds `locations.py` and moves the data files), version labels, identifiers, time stamps and wall-clock times differ. The results of release 1.0.0 were made on 20 December 2026, after the element sets in `data/assets/orbit-sgp4` were replaced by the identical-epoch Space-Track records (see `THIRD_PARTY_NOTICES.md`), which changed the asset fingerprints recorded in the runs. Raw telemetry, metrics, statistics and paired differences are bit-identical in all 47 runs to the runs of 16 December 2026 described below; only asset fingerprints, digests, identifiers, time stamps and wall-clock times differ.

An earlier set of the same runs, made on the development tree (version string `0.1.0.dev0`, source-tree SHA-256 `763b1ca6…`; the code differs only in `__init__.py`, which holds the version), gave bit-identical raw telemetry and identical metrics in all 27 runs (1 + 3 × 8 + 2). Only version labels, digests, identifiers, time stamps and wall-clock times differ. A set made on 15 December 2026 (source-tree SHA-256 `c8e73b57…`), before a one-line fix in the interface module `gui/viewport.py` that no example uses, was repeated on the code of 16 December (`79f2dd9d…`): raw telemetry, metrics, statistics and paired differences are bit-identical in all 47 runs (27 of Examples 1 to 3 and 20 of Example 4); only the source-tree digest, identifiers, time stamps and wall-clock times differ. After these runs, four interface modules (`gui/viewport.py`, `gui/main.py`, `visualization/watch.py`, `visualization/startup_view.py`) were changed so that the interface draws a generic hull, and names it in the display, when the third-party vessel model, which is not distributed, is absent; the released source tree therefore has the SHA-256 `9ed188de…`. The example script loads none of these modules; the results were repeated on the released tree on 20 December 2026, as stated above.
