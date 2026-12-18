"""Independent Unreal satellite presentation persisted inside Project.display."""
from marine_sat_sim.visualization.satellite_runtime import GEO_ID, IDS, LEO_ID, resolve, resolve_mode, LOCAL_MODE

DISPLAY_KEY = 'unreal_visual_satellite_asset_id'
MODE_KEY = 'unreal_space_view_mode'


def selected_visual(project):
    return resolve(project.display.get(DISPLAY_KEY))


def set_visual(project, value):
    selected = resolve(value)
    project.display[DISPLAY_KEY] = selected
    return selected


def selected_mode(project):
    return resolve_mode(project.display.get(MODE_KEY, LOCAL_MODE))


def set_mode(project, value):
    selected = resolve_mode(value)
    project.display[MODE_KEY] = selected
    return selected


def catalog():
    return {
        GEO_ID: 'GENERIC_GEO_COMMUNICATIONS_SATELLITE_UNREAL_VISUAL_V1',
        LEO_ID: 'GENERIC_LEO_COMMUNICATIONS_SATELLITE_UNREAL_VISUAL_V1',
    }


def known(value):
    return resolve(value) in IDS
