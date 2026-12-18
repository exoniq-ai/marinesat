# Reproducibility

Open an experiment, select a completed row, and choose Reproduce selected. A new queued UUID references the original run ID and retains its frozen executable project and seed. Start uses the same existing solver service. Completion compares all numeric columns and all samples against the original raw log: IDENTICAL for zero difference, WITHIN TOLERANCE for maximum absolute difference <= 1e-14, otherwise DIFFERENT. Shapes and input hashes must match. Original files are never overwritten.

Reproduction is deterministic under the same executable/library/platform behavior; this does not certify cross-platform bitwise identity. Model and application versions are recorded, but a historical Python environment is not automatically recreated. Archive the source and dependencies alongside datasets if long-term reproduction is required.

Common-random-number configurations share the wave seed. Within each group duplicate seeds are explicitly detected and excluded from independent ensemble sample counts. Reproductions are not extra independent Monte Carlo samples. GUI paired comparison selects original runs to avoid duplicate-seed ambiguity; the lower-level comparison API rejects ambiguous repeated seeds.

Automated tests compare batch raw output with the interactive `SimulationController` output exactly, test store reopen/resume, preserve terminal manifest hashes across retries, and verify reproduction without replacing the original data.
