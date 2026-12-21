"""Locations of the data files shipped inside the package and of the writable workspace."""
import os
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent


def resource_root() -> Path:
    """Folder with the bundled ``assets/`` and ``component_library/`` (same place in editable and regular installs)."""
    return PACKAGE_ROOT / 'resources'


def workspace_root() -> Path:
    """Folder for ``outputs/`` and ``launcher/logs/``: ``MARINESAT_WORKSPACE``, else the source checkout, else the working directory."""
    configured = os.environ.get('MARINESAT_WORKSPACE')
    if configured:
        return Path(configured).expanduser().resolve()
    checkout = PACKAGE_ROOT.parents[1]
    if (checkout / 'pyproject.toml').is_file() and (checkout / 'src' / 'marine_sat_sim').is_dir():
        return checkout
    return Path.cwd()
