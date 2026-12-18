"""Independent Unreal antenna presentation persisted inside Project.display."""
from marine_sat_sim.visualization.antenna_runtime import IDS, NEW_ID, LEGACY_ID, IDENTITY, resolve

DISPLAY_KEY = 'unreal_visual_antenna_asset_id'
RADOME_KEY = 'unreal_antenna_radome_visible'


def selected_visual(project):
    return resolve(project.display.get(DISPLAY_KEY))


def set_visual(project, value):
    selected = resolve(value)
    project.display[DISPLAY_KEY] = selected
    return selected


def radome_visible(project):
    value = project.display.get(RADOME_KEY, True)
    return value if isinstance(value, bool) else True


def set_radome(project, visible):
    if not isinstance(visible, bool):
        raise ValueError('Radome presentation requires a boolean')
    project.display[RADOME_KEY] = visible


def catalog():
    return {LEGACY_ID: 'Legacy modular antenna V2 (retained)', NEW_ID: IDENTITY}
