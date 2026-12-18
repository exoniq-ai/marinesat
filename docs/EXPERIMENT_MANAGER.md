# Experiment Manager (0.5)

This is simulator software, not an automated paper-writing system. Research questions are metadata only. The workspace compiles immutable experiment definitions into the existing solver, preserves raw results, and computes traceable statistics.

Launch `./launch_marinesat.ps1`, open the example project, then **Experiments → New experiment**. The eight tabs expose general metadata, a frozen baseline, scenarios, parameter sweeps, seeds, output selection, metrics/window and a count review. Creating an experiment does not start it. **Start / resume missing** starts queued work.

The current backend supports one isolated worker at a time. Pause queue lets the current run finish. Cancel pending preserves the active run; Cancel active + pending requests cooperative termination and keeps partial data. Completed results are never overwritten. Failed/cancelled/interrupted runs require explicit Retry, which creates a new UUID. Reproduce also creates a new UUID.

Run queue/results are sortable and text-filterable. Run detail shows the full manifest and metrics. Experiment plots support scatter, line, quartile boxes, 95% mean error bars and sampled response maps. A line requires X to uniquely identify each configuration. Response maps do not interpolate missing cases. Time-series overlay supports at most four selected completed runs. Ensemble statistics list contributing run IDs.

Use Open to select `experiment.json`; Clone to revise. If the current project has been saved, new experiment folders are stored below its `experiments/` folder and a relative reference is added to the project. Save the project afterwards. For an unsaved project, the default location is `outputs/experiments/`. Opening a project does not automatically execute or resume its experiments.

CSV/MAT export creates a new snapshot folder, in a background thread. Original full raw logs stay intact. HDF5 is not exposed: its optional dependency and round-trip gate remain pending.

Scientific status remains **SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING**. Visual fidelity is OPEN.
