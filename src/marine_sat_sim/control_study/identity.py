"""Controller ids and versions for the opt-in study.

These strings are the version labels written into each case record.
They are not gains and they are not fingerprints.
"""

EXISTING_PID = 'existing_pid'
EXISTING_PID_VERSION = 'existing_pid.baseline'
DISCRETE_LQR = 'discrete_lqr_kalman'
DISCRETE_LQR_VERSION = 'discrete_lqr_kalman.1'

_VERSIONS = {
    EXISTING_PID: EXISTING_PID_VERSION,
    DISCRETE_LQR: DISCRETE_LQR_VERSION,
}


def controller_version(controller_id: str) -> str:
    """Return the package version string for a controller id."""
    try:
        return _VERSIONS[controller_id]
    except KeyError as exc:
        raise ValueError(f'Unknown controller {controller_id}') from exc
