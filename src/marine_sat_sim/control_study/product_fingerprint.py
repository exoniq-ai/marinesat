"""Frozen default-project identity for this research extension.

The hex is the value of ``import_project(new_project()).scientific_fingerprint``
recorded before this package existed. The benchmark refuses to run if it moves.
"""

DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT = (
    '69e93f51b23581cfcf06b3cd553890630eaf9dc956b77611aaa093281dcd3b4a'
)


def assert_default_fingerprint_unchanged() -> str:
    """Return the live default fingerprint, or raise if the product identity moved."""
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.engineering.importer import import_project
    actual = import_project(new_project()).scientific_fingerprint
    if actual != DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT:
        raise AssertionError(
            'Default project scientific fingerprint changed: '
            f'{actual} != {DEFAULT_PROJECT_SCIENTIFIC_FINGERPRINT}')
    return actual
