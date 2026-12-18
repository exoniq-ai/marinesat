# Model Builder

## 0.4.1 visual refinement

The example uses a five-column engineering layout with explicit feedback routing.
Auto Layout moves nodes without changing parameters, IDs, connections or executable
topology. It is disabled during a run. Loaded hand-positioned files are not
silently rearranged. F/Fit updates the scene bounds, so no outer nodes are clipped.

Connections use Manhattan A* routing around expanded node rectangles. Automated
tests check every segment of all 23 default routes against every node interior.
Shared segments and edge crossings can still occur; **crossings are not junctions**.
If a dragged/overlapping configuration has no route, no deceptive line is drawn
through a component; Auto Layout can restore the supported template presentation.
Solid edges represent plant/environment/data dependencies; dashed edges represent
control/measurement/target paths. Circle input and square output ports and tooltips
supplement color; typed-port compatibility remains the source of truth.

The project-owned SVG category/type icons are documented in ASSET_PROVENANCE.md.
Friendly parameter names, help and display-unit mappings live in
`application.presentation`, not per-widget string substitutions.

## Graph semantics

The Graphics View canvas edits `ModelGraph`, not a disconnected diagram. Nodes
store stable IDs/types/labels/positions/parameter values; connections name typed
input/output ports. Default template has 21 components and 23 connections.
Graph connections represent configured subsystem dependencies, including the
sampled control feedback loop, NOT a general executable block diagram language.

Select a node to inspect properties; drag to move; wheel zoom; hold Space and
drag to pan; F fits all; Delete removes selected nodes and their connections.
Rubber-band selection supports multiple nodes. Right-click a node to connect
a compatible output or disconnect it. Double-click a library entry to add a node.
Unavailable Current/GNSS/LEO/RF/EKF/MPC/Fault entries report a clear error.

The compiler accepts exactly one of each supported template component and its
documented dependency topology. Removing/reconnecting/adding components changes
the saved graph, and invalid execution is rejected. Duplicate/disconnected graphs
can be edited and saved but cannot silently run the original topology. Restore
the example or reconnect required ports before Run. This boundary intentionally
avoids silently ignoring a visual graph or rewriting verified physics.

Editable: Ocean Hs/Tp/gamma/component count/seed, steady-wind speed, GEO longitude,
duration. All changes are validated without clamping and apply to the NEXT run.
Motor R/L/Kt/Ke/J/B/ratio/voltage limits, PID gains/rate and mechanical fixture
parameters are visible with units but read-only. Vessel mass/inertia describe
mathematical oscillators, not an inferred real hull. Nonzero heading/speed and
general imported dataset selection remain outside this adapter's supported scope.

Each authoritative Parameter defines name, default/value type, SI/display unit,
bounds, editable flag, description, category and provenance. Project JSON cannot
override a read-only scientific parameter or invent a parameter unnoticed.
