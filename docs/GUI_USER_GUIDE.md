# MarineSat Engineering Simulator — quick user guide

## Launch

From the project directory:

```powershell
.\.venv\Scripts\python.exe -X utf8 -m pip install -e ".[gui]"
.\.venv\Scripts\python.exe -X utf8 -m marine_sat_sim.gui.main
```

After dependencies are installed, `./launch_marinesat.ps1` is a convenience launcher.
No browser is needed. Native Qt graphics drivers are required for Quick3D.
Standalone executable packaging has not been performed.

## First project

Choose **Open Example — Hydrodynamic GEO Antenna** on Welcome, or File -> New.
Model Builder shows the actual supported configuration graph. Click JONSWAP Sea,
change Significant Wave Height (Hs) [m] or Peak Period (Tp) [s], and press Apply parameters. Invalid values show an
error; values are never silently clipped. Inspect Vessel, AZ Motor, EL Motor and
PID similarly. Those backend fixture parameters are intentionally read-only.
Select GEO Satellite, edit GEO Longitude [deg] and Apply. Only GEO is implemented.

Set end time [s] in the toolbar (multiple of .02s, maximum120s). Press Run.
The worker first prepares the Cummins trajectory, then advances the unchanged
antenna engine. View 3D Simulator or Analysis while it runs. Presentation1x tries
wall-clock pacing; MAX runs offline as fast as available compute. If compute is
slower, simulation falls behind; dt and raw data are not altered.

Pause/Resume preserve the solver state; Stop saves partial results; Reset clears
the displayed run after the worker has stopped. Project editing is disabled while
active. Closing a running application requests a safe stop; close again when done.

## 3D

Actual ship pose and actual antenna angles drive the scene. Amber indicates GEO
target direction, cyan actual boresight. Satellite direction is not orbital scale.
Camera presets: Perspective/Bow/Stern/Port/Starboard/Top/Antenna Close-Up/Follow Vessel. Left-drag
orbits, right/middle-drag pans, wheel zooms. Engineering overlays can be toggled.
The generic vessel is NOT the geometry of a physically validated ship.
Ocean uses the exact recorded wave realization with analytical normals and near/far
mesh detail, not CFD. RF NOT IMPLEMENTED is intentional.

LOW/MEDIUM/HIGH affect visual mesh/shadows/foam only. Display controls independently
toggle HUD, shadows, visual foam, axes, boresight, target, wave/wind arrows and mount.
Actual boresight is solid cyan; target is dashed amber and NOT TO ORBITAL SCALE.
Axes use render X=north/forward, Y=up, Z=east/starboard; body/pedestal axes are local.
Foam is a visualization effect and is not a wave-breaking CFD model.

Full screen enlarges the 3D view; Escape restores the application. Capture exports
the current native framebuffer as PNG. Choose HUD/vector visibility before capture;
use full screen for a larger image. HUD-free publications must include a caption
stating the synthetic, physically unvalidated status.

View → Synthetic sea replays opens Light (.3 m / 5 s), Moderate (1 m / 7 s) and
Rougher (2 m / 9 s) prepared 20 s saved cases. These have correct per-case metadata
under `outputs/gui_milestone_0_4_1/visual_demos`; no simulation is fabricated on load.
The accompanying .msatproj files can be opened to run those parameter settings.

Model Builder → Auto Layout rearranges nodes only, never physics connections.
Existing saved positions remain unchanged until this action is used.

## Analysis and raw data

0.4.1 displays vessel attitude and AZ/EL in degrees; angular speed is deg/s when
added through the Signal Browser. Current stays A, torque N·m and voltage V.
Raw Data and CSV/MAT exports remain SI (radians). Automatic SI prefixes are disabled.
Dashed amber curves are targets; actual AZ/EL is solid cyan. Hover for crosshair
and nearest recorded curve values. Autoscale fits the data; existing mouse pan/zoom
and plot export remain available. Display conversion does not edit simulation data.

Analysis defaults to attitude, heave, AZ/EL target versus actual, motor currents,
torque and pointing error. PyQtGraph supplies pan/zoom/context tools. Autoscale,
Pause display, Clear display and PNG image export are available. Display controls
do not stop physics or erase raw results. Double-click any Signal Browser channel
to add a plot. Data tab shows units and all raw rows; select a channel and Add data
column to expand the table. No multi-run comparison or advanced filtering yet.

Export -> CSV writes data plus metadata; Export -> MATLAB MAT writes tested
grouped structures. New run folders under outputs/gui_milestone_0_4_1/runs remain readable
from Python/MATLAB without opening the GUI. No Simulink integration is claimed.

## Save/open and replay

Save produces inspectable `.msatproj` JSON. Save As chooses another file. Reopen
restores parameters, graph layout/connections, extra plots and display settings.
`*` means unsaved; closing asks what to do. There is no automatic overwrite autosave.
Welcome/File -> Replay CSV accepts the existing
outputs/hydrodynamic_seakeeping_demo/results.csv. Use Run/Pause/Resume/Stop and the
bottom timeline. The replay uses recorded data, not a new physics calculation.

## Validation and troubleshooting

Validation shows loaded 0.3 acceptance evidence with its scope. Edited parameters
are NOT automatically reverified; all physical validation remains pending.
Disconnected/duplicate graphs cannot run in the fixed-topology0.4 adapter. Restore
the example or reconnect ports. Unsupported components explain their status.
Messages shows INFO/WARNING/ERROR; failed solver runs retain traceback.txt.
If Quick3D cannot initialize on a target machine, report its Qt/graphics error;
do not treat a blank/mock viewport as a passed application.
