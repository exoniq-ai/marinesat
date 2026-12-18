# Project format (.msatproj), schema version 1

Foundation Phase-1 adds optional `asset_composition` (default null). It stores
typed exact-version asset references and existing instance/definition links.
Old files remain readable without rewriting; absent composition is excluded
from scientific hashes. The existing atomic save path is reused. A nonempty
composition is a draft, not a runnable model: execution is rejected until a
verified adapter exists. Older executables may reject this additive field.

Plain UTF-8 JSON; no pickle or arbitrary object execution. Top-level keys:
schema_version, name, graph, duration_s, dt_s, scenario, plot_layout, display.
Graph has components and connections. Component: id/type/label/parameters/position.
Connection: source/source_port/target/target_port. Parameters are values; typed
units/bounds/provenance definitions come from the authoritative versioned registry.

Schema version and unknown fields are rejected by Pydantic; graph validation
checks IDs, types, parameter sets, finite bounds, read-only constraints and port
compatibility. Save validates, writes a unique sibling temporary file and atomically
replaces the selected project. Open validates before replacing current state.
Unsaved changes show `*`; New/Open/Close prompt Save/Discard/Cancel. No autosave
is enabled. Project position, display camera/overlays and extra plot signal list
round-trip. Window docking geometry itself is session-local in 0.4.

Projects are portable for the supported built-in fixture: no absolute data path
or external dataset is silently embedded. Future external resources need an
explicit portable manifest/checksum policy. A project is not a result file.

Every run gets a UTC time + UUID-suffix Run ID and a unique directory. Metadata
contains project and parameter/provenance snapshots, seed, model/solver versions,
dt/duration, git commit (null if unavailable), runtime, column units, wave
components, run state, row count, wall time and unmodified physical-validation
status. Altering a project does not alter previous run snapshots.
