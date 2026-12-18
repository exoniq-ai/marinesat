# Experiment export

Export creates a new snapshot directory; an existing destination is rejected. Files include `run_table.csv`, `parameters.csv`, `metrics.csv`, `ensemble_statistics.csv`, `metadata.json`, `experiment_summary.md`, selected full-resolution per-run telemetry CSV and `experiment.mat`. Supplying a comparison definition through the API additionally exports comparison JSON/CSV. CSV missing metric values are empty with explicit N/A status, never fabricated zeros.

MAT contents: `metadata_json`, `run_table_json`, `metrics_json`, `ensemble_json`, `units_json`, and a `runs` struct. Each run contains UUID, time, a numeric telemetry matrix, ordered channel names, ordered units and its full manifest JSON. The matrix's first column is time; it is retained explicitly for easy round-trip checking. JSON preserves nested/versioned metadata without lossy MATLAB field-name transformations. MATLAB `jsondecode` reads these metadata fields directly.

All run records, including failures, appear in the run table. Only successful runs have complete numeric telemetry in the export; no missing-run interpolation occurs. Selected output channels limit snapshot telemetry, not the original raw logger. Unknown selected channels cause an export error rather than being silently omitted.

Automated SciPy `loadmat` round-trips compare every exported selected numeric telemetry value and metadata. No actual MATLAB application execution is claimed. Existing run-level MAT/CSV exports remain available unchanged.

HDF5: optional implementation hook exists, but `h5py` is not installed in the current environment and the HDF5 round-trip gate is **PENDING**. It is not exposed as a supported GUI feature. Required CSV/MAT support does not depend on it.
