"""ADVANCED ENGINEERING MODE (additive, explicitly selected, labelled; outside the protected scientific core).

HISTORICAL mode stays the default and its code path is untouched (application/service.SimulationController,
drive_design.experiment.run_spec). Modules:
  mode.py          AdvancedSpec / resolve (provenance-tagged, fail closed)
  motor_models.py  fidelity classification, record adapters, ETD1 / CURRENT_CLAMP / QS / torque source
  drivetrain.py    apply_advanced: per-axis motors, drives, gears, rotor inertia, controllers, encoders, control-tick hooks
  engine.py        SubsteppedEngine (n = 1 is the core engine bit-exactly)
  runner.py        AdvancedSimulationController, worker, run_spec_advanced (headless)
  fingerprint.py   advanced_identity, model_mode
  provenance.py    provenance-preserving executable parameter edits
  metrics.py       per-axis metrics, historical numerical-validity guard
  estimator.py, control.py  (Agent E) attitude estimator and axis control hooks
  sensor_aid.py    simulated GNSS / heading aid for SENSOR_AIDED_CF (RESEARCH / SYNTHETIC AID, headless)
  realistic_aid.py GNSS-velocity + heading measurement models and error-state EKF for REALISTIC_AIDED_EKF (RESEARCH / SYNTHETIC AID)
Submodules are imported lazily (no import side effects here).
"""
MODEL_MODE = 'ADVANCED ENGINEERING MODE'
