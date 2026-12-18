# Visualization versus physics

The dependency direction is physics truth → telemetry → visualization. There is
no reverse dependency from the renderer, diagram or display settings to forces,
solver steps, controller output, sensor noise or logged values.

## Physics-derived

Surge/sway/heave, roll/pitch/yaw, actual AZ/EL, target directions, motor currents,
pointing error and every raw Data/CSV/MAT value come from the existing solver or
saved replay. NED-to-render mapping and joint signs remain in `application.scene`.
Detailed geometry does not imply measured mechanism or vessel parameters.

## Physics-synchronized

Ocean vertices and normals use the recorded amplitudes, frequencies, phases,
heading and exact displayed row timestamp. There is no elapsed-wall-time ocean
animation when replay is paused. Camera follow uses reference translation only.
The replay clock selects saved samples, never invents dynamics between them.

## Visual approximations

The generic hull, deckhouse, antenna dimensions and fittings are illustrations.
The mean-level mesh placement is Y=0 with hull below/above it; there is no silent
heave or roll correction. Far-field mesh interpolation, material roughness,
elevation tint, sky, lighting and shadows are presentation approximations.
Foam is a visualization effect and is not a wave-breaking CFD model. No wake
force, ocean optics validation, hull flooding or hydrostatic fit is implied.

Degrees in Analysis and the inspector are **display conversions**. Raw rows,
exports and model parameters remain SI. The original GUI test now compares the
same raw roll value after explicit rad→deg conversion with the same 1e-14
absolute tolerance. No original physics assertion or tolerance was weakened.

## Pure UI decoration and settings

Theme colors, original SVG icons, model-node positions/routes, crosshairs,
camera presets, HUD and vector visibility are UI. `Project.display` stores
quality, shadows, foam and overlay preferences separately from `graph.parameters`.
LOW/MEDIUM/HIGH never change the 2 ms integration step or full-resolution log.
Project schema remains version 1; old projects/replays remain readable. Old
hand-positioned diagrams are not silently moved: Auto Layout is an explicit action.

## Regression boundary

The frozen deterministic .2 s project is solved before and after changes. The
comparison requires exact equality of all 101 rows/all channels, and SHA-256
equality of every old 0.1/0.2/0.3/0.4 output artifact. See
`outputs/gui_milestone_0_4_1/physics_regression_report.json`.

The unchanged status is SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL
VALIDATION PENDING. RF, LEO, MPC, BEM, HIL and new scientific models are not added.
