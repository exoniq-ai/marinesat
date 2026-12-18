"""ANTENNA DRIVE SIZING — engineering design layer on top of the protected scientific fixture.

Additive and outside the scientific core. It never changes the baseline scenario; a candidate
drivetrain enters a run only through the existing, protected physics-edit mechanisms:
EngineeringConfiguration.role_overrides (az_motor / el_motor / controller, physical validity
only) and the gearbox.ratio system override (5–20). The baseline (synthetic research
configuration) stays reproducible; its poor high-wind performance is valid evidence.

Every number is tagged MODELLED (from the run / the fixture), DERIVED (formula + inputs),
ASSUMED (design choice, labelled) or UNKNOWN (no manufacturer data; never invented).
SIMULATION-BASED ENGINEERING DESIGN RESULT under the stated model assumptions — not a physical
validation of any real antenna, wind or sea performance.
"""
