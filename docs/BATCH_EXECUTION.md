# Batch execution

`BatchRunner` supervises a sequential queue in a Python thread. Each run calls the same `SimulationController` and isolated `spawn` physics process as interactive execution. No Qt viewport, plot or alternate solver is created by the runner. A script's top-level imports can still increase spawn startup cost; benchmarks include that cost.

States: QUEUED → PREPARING → RUNNING → COMPLETED / FAILED / CANCELLED. A run left PREPARING/RUNNING after its previous writer exits becomes INTERRUPTED on the next batch start and needs explicit retry. QUEUED can be cancelled directly. Terminal records cannot transition back to QUEUED.

An operating-system advisory writer lock prevents two batch runners from executing the same experiment simultaneously, and releases on process death. Queue pause/resume and cancel are synchronized; the existing worker checks cancellation between preparation and solver steps. An in-progress NumPy preparation call is not preempted. Application close requests cancellation and waits for safe termination before permitting close.

Resume skips completed and other terminal records. Explicit retry/reproduction appends a new record; original manifests, partial raw files and errors remain available. The experiment definition is frozen from creation, not just after its first successful run.

Parallel workers 2/4/Auto are deliberately not exposed. Full raw telemetry memory is bounded by one current run (project maximum 120 s), not by the entire batch; completed metrics are small. The supervisor still reads manifests to update queue state, so very large queues are not an optimized database workload.

Performance evidence is in `outputs/milestone_0_5/batch_performance.json`: measured wall/simulated seconds, throughput and OS peak resident memory for parent and isolated workers. These are short software demonstrations, not steady-state physics or long-run throughput claims.
