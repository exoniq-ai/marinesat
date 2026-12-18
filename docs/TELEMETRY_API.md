# Telemetry and engineering exports

SimulationEngine observations are mapped by `application.service.telemetry`.
All original numeric/bool channels are retained. Added held controller commands
come from the scenario; controller error is held target minus measured encoder.
Motor current/voltage/torque/speed remain original physics-engine observations.
Pointing remains the original antenna/GEO vector geometry result, not a UI angle
subtraction. There is no RF lock calculation or fake LOCKED indicator.

Flat, unit-bearing CSV keys preserve 0.3 interoperability. Semantic groups are
environment, vessel, mount, antenna, motor_az, motor_el, controller, satellite,
sensors. The Signal Browser derives its tree from available channels; double-click
adds a curve. Data shows full-resolution rows and supports adding selected columns.
Analysis receives at most about 1800 display points per signal; original samples
remain in CSV and the full data store. Pausing/clearing plots never deletes research data.

Every run writes `results.csv` and `metadata.json` in its Run-ID directory.
CSV Export writes all supplied rows and a same-stem `.metadata.json` sidecar.
MATLAB Export uses scipy.io.savemat and is round-trip tested with loadmat. MAT
structures: time; environment/vessel/mount/antenna/motor_az/motor_el/controller/
satellite/sensors as available; metadata.json holds the complete JSON manifest.
Field names are existing ASCII underscore channel identifiers, MATLAB-safe and
below the long-field-name limit. No Simulink integration is claimed.

The initial application keeps full rows in memory (duration capped120s) while
streaming raw CSV from the physics process. HDF5 and external streaming storage
are future extensions; no HDF5 option is presented as functional.
